// KFT compact MAVLink items: a loss-free, smaller way to carry two MAVLink messages over the radio telemetry link.
//
//   RC_CHANNELS (65)  what Mission Planner "Radio Calibration" reads   54 bytes -> 7..20 bytes, and only when a channel changes
//   PARAM_VALUE (22)  the parameter list that is downloaded on connect  37 bytes -> about 15 bytes
//
// The receiver (RX) packs the messages it reads from the flight controller, the transmitter (TX) unpacks them again into
// ordinary MAVLink frames for the USB-C COM port.  Mission Planner sees normal MAVLink; every field is identical
// (time_boot_ms of RC_CHANNELS is the transmitter clock, sequence numbers are the transmitter's).
//
// Stream layout (the same byte stream that already carries raw MAVLink frames, RX -> TX):
//     0xFD / 0xFE ...                    a raw MAVLink 2 / 1 frame           (as before)
//     0xF1|0xF2|0xF3  len  body[len]  chk   a compact item  (chk = 0xA5 xor all bytes before it)
//
// This header has no hardware dependency: it is compiled for the STM32 firmware AND on a PC for the self-test
// (tools/pk_selftest.cpp), which checks every rebuilt frame against pymavlink.
#ifndef KFT_MAV_PACK_H
#define KFT_MAV_PACK_H

#include <stdint.h>
#include <string.h>

namespace kftpk {

enum : uint8_t { MARK_CTX = 0xF1, MARK_RC = 0xF2, MARK_PRM = 0xF3 };
enum { MAXITEM = 64 };                       // longest compact item including mark, length and checksum
enum { RC_N = 18 };                          // RC_CHANNELS carries 18 channels
static const uint8_t CRC_EXTRA_RC = 118;     // RC_CHANNELS
static const uint8_t CRC_EXTRA_PARAM = 220;  // PARAM_VALUE

static inline uint16_t x25(uint16_t crc, uint8_t b)
{
    uint8_t t = b ^ (uint8_t)(crc & 0xFF);
    t ^= (uint8_t)(t << 4);
    return (uint16_t)((crc >> 8) ^ ((uint16_t)t << 8) ^ ((uint16_t)t << 3) ^ (t >> 4));
}

// ---- MAVLink frame builder (v1 or v2, unsigned) -------------------------------------------------------------------
static inline uint16_t buildFrame(uint8_t *out, bool v1, uint8_t seq, uint8_t sys, uint8_t comp, uint32_t msgid,
                                  const uint8_t *pl, uint8_t plen, uint8_t crcExtra)
{
    uint16_t n;
    if (v1)
    {
        out[0] = 0xFE; out[1] = plen; out[2] = seq; out[3] = sys; out[4] = comp; out[5] = (uint8_t)msgid;
        memcpy(out + 6, pl, plen);
        n = (uint16_t)(6 + plen);
    }
    else
    {
        out[0] = 0xFD; out[1] = plen; out[2] = 0; out[3] = 0; out[4] = seq; out[5] = sys; out[6] = comp;
        out[7] = (uint8_t)msgid; out[8] = (uint8_t)(msgid >> 8); out[9] = (uint8_t)(msgid >> 16);
        memcpy(out + 10, pl, plen);
        n = (uint16_t)(10 + plen);
    }
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 1; i < n; i++) crc = x25(crc, out[i]);
    crc = x25(crc, crcExtra);
    out[n] = (uint8_t)(crc & 0xFF);
    out[n + 1] = (uint8_t)(crc >> 8);
    return (uint16_t)(n + 2);
}

// ---- small helpers -------------------------------------------------------------------------------------------------
static inline uint8_t chkOf(const uint8_t *p, uint8_t n)
{
    uint8_t c = 0xA5;
    for (uint8_t i = 0; i < n; i++) c ^= p[i];
    return c;
}
// out[2..] already holds the body; fills mark, length, checksum; returns the item length
static inline uint8_t seal(uint8_t *out, uint8_t mark, uint8_t bodyLen)
{
    out[0] = mark; out[1] = bodyLen;
    out[2 + bodyLen] = chkOf(out, (uint8_t)(2 + bodyLen));
    return (uint8_t)(3 + bodyLen);
}
static inline uint8_t putVar(uint8_t *o, int32_t d)             // zig-zag varint, 1..3 bytes for |d| <= 65535
{
    uint32_t z = ((uint32_t)d << 1) ^ (d < 0 ? 0xFFFFFFFFu : 0u);
    uint8_t n = 0;
    do { uint8_t b = (uint8_t)(z & 0x7F); z >>= 7; if (z) b |= 0x80; o[n++] = b; } while (z);
    return n;
}
static inline int getVar(const uint8_t *p, const uint8_t *end, int32_t *d)
{
    uint32_t z = 0; int sh = 0, n = 0;
    for (;;)
    {
        if (p + n >= end || sh > 14) return -1;
        uint8_t b = p[n++];
        z |= (uint32_t)(b & 0x7F) << sh;
        if (!(b & 0x80)) break;
        sh += 7;
    }
    *d = (int32_t)(z >> 1) ^ -(int32_t)(z & 1);
    return n;
}

// =====================================================================================================================
//  Encoder  (receiver side)
// =====================================================================================================================
struct Enc
{
    uint16_t rc[RC_N];            // RC values as the transmitter side holds them after the items sent so far
    uint8_t rcCnt, rcRssi;
    char lastName[16];            // PARAM_VALUE name chain
    uint8_t lastLen;
    uint16_t prevIdx, prevCnt;
    bool prmChain;
    uint8_t sinceKey;             // items since the last self-contained parameter item

    void reset() { memset(this, 0, sizeof(*this)); }

    // session context: ids of the flight controller and MAVLink version (the transmitter needs it to rebuild frames)
    uint8_t ctx(uint8_t *out, uint8_t sys, uint8_t comp, bool v1)
    {
        out[2] = sys; out[3] = comp; out[4] = v1 ? 1 : 0;
        return seal(out, MARK_CTX, 3);
    }

    // RC item.  key = "full frame": the receiver of the item starts again from all-zero state.
    // Without key only channels that moved by at least minDiff are sent.  force = emit an (empty) keep-alive when nothing moved.
    // Returns the item length, or 0 when nothing needs to be sent.
    uint8_t rcItem(uint8_t *out, const uint16_t *ch, uint8_t cnt, uint8_t rssi, bool key, bool force, int minDiff = 2)
    {
        const uint16_t *base = key ? zeros() : rc;
        uint32_t mask = 0;
        for (int i = 0; i < RC_N; i++)
        {
            int d = (int)ch[i] - (int)base[i];
            if (key ? (d != 0) : (d >= minDiff || d <= -minDiff)) mask |= (1u << i);
        }
        bool meta = key || cnt != rcCnt || rssi != rcRssi;
        if (!mask && !meta && !force) return 0;
        uint8_t *b = out + 2;
        uint8_t n = 0;
        b[n++] = (uint8_t)((key ? 1 : 0) | (meta ? 2 : 0));
        b[n++] = (uint8_t)(mask & 0xFF); b[n++] = (uint8_t)((mask >> 8) & 0xFF); b[n++] = (uint8_t)((mask >> 16) & 0xFF);
        if (meta) { b[n++] = cnt; b[n++] = rssi; }
        uint16_t nrc[RC_N];
        memcpy(nrc, base, sizeof(nrc));
        for (int i = 0; i < RC_N; i++)
            if (mask & (1u << i)) { n = (uint8_t)(n + putVar(b + n, (int32_t)ch[i] - (int32_t)base[i])); nrc[i] = ch[i]; }
        memcpy(rc, nrc, sizeof(rc));
        rcCnt = cnt; rcRssi = rssi;
        return seal(out, MARK_RC, n);
    }

    // PARAM_VALUE item from the 25-byte MAVLink payload.  Returns 0 when this parameter cannot be packed (send it raw).
    uint8_t prmItem(uint8_t *out, const uint8_t *pl)
    {
        uint16_t cnt = (uint16_t)(pl[4] | (pl[5] << 8)), idx = (uint16_t)(pl[6] | (pl[7] << 8));
        const uint8_t *id = pl + 8;
        uint8_t type = pl[24];
        uint8_t len = 0;
        while (len < 16 && id[len]) len++;
        if (len == 0 || type > 15) return 0;
        for (uint8_t i = len; i < 16; i++) if (id[i]) return 0;
        bool key = !prmChain || idx != (uint16_t)(prevIdx + 1) || cnt != prevCnt || sinceKey >= 63;
        uint8_t pre = 0;
        if (!key)
            while (pre + 1 < len && pre < 15 && pre < lastLen && lastName[pre] == (char)id[pre]) pre++;
        uint8_t suf = (uint8_t)(len - pre);
        uint8_t *b = out + 2;
        uint8_t n = 0;
        b[n++] = (uint8_t)((key ? 1 : 0) | (type << 4));
        if (key) { b[n++] = (uint8_t)(idx & 0xFF); b[n++] = (uint8_t)(idx >> 8); b[n++] = (uint8_t)(cnt & 0xFF); b[n++] = (uint8_t)(cnt >> 8); }
        b[n++] = (uint8_t)((pre << 4) | (suf - 1));
        memcpy(b + n, id + pre, suf); n = (uint8_t)(n + suf);
        memcpy(b + n, pl, 4); n = (uint8_t)(n + 4);
        memset(lastName, 0, sizeof(lastName));
        memcpy(lastName, id, len);
        lastLen = len; prevIdx = idx; prevCnt = cnt; prmChain = true;
        sinceKey = key ? 0 : (uint8_t)(sinceKey + 1);
        return seal(out, MARK_PRM, n);
    }

private:
    static const uint16_t *zeros() { static const uint16_t z[RC_N] = {0}; return z; }
};

// =====================================================================================================================
//  Decoder  (transmitter side)
// =====================================================================================================================
struct Dec
{
    bool ctxOk, v1, rcOk, prmOk;
    uint8_t sys, comp, seq;
    uint16_t rc[RC_N];
    uint8_t rcCnt, rcRssi;
    char lastName[16];
    uint8_t lastLen;
    uint16_t prevIdx, prevCnt;
    uint32_t nCtx, nRc, nPrm, nErr, nSkip, bytesIn, bytesOut;

    Dec() { memset(this, 0, sizeof(*this)); }
    void reset()                                    // statistics are kept
    {
        uint32_t c = nCtx, r = nRc, p = nPrm, e = nErr, s = nSkip, bi = bytesIn, bo = bytesOut;
        memset(this, 0, sizeof(*this));
        nCtx = c; nRc = r; nPrm = p; nErr = e; nSkip = s; bytesIn = bi; bytesOut = bo;
    }

    // One complete item (mark .. checksum).  Writes a rebuilt MAVLink frame to out (>= 60 bytes).
    // Returns the frame length, 0 = nothing to emit (context item, or skipped because a key frame is still missing), -1 = damaged.
    int item(const uint8_t *it, uint16_t n, uint8_t *out, uint32_t timeMs)
    {
        if (n < 3 || (uint16_t)(it[1] + 3) != n || it[n - 1] != chkOf(it, (uint8_t)(n - 1))) { nErr++; rcOk = prmOk = false; return -1; }
        const uint8_t *b = it + 2, *e = it + n - 1;
        uint8_t blen = it[1];
        bytesIn += n;
        if (it[0] == MARK_CTX)
        {
            if (blen < 3) { nErr++; return -1; }
            sys = b[0]; comp = b[1]; v1 = (b[2] & 1) != 0; ctxOk = true; nCtx++;
            return 0;
        }
        if (!ctxOk) { nSkip++; return 0; }
        if (it[0] == MARK_RC)
        {
            if (blen < 4) { nErr++; rcOk = false; return -1; }
            uint8_t fl = b[0];
            uint32_t mask = (uint32_t)b[1] | ((uint32_t)b[2] << 8) | ((uint32_t)b[3] << 16);
            const uint8_t *p = b + 4;
            bool key = (fl & 1) != 0;
            if (!key && !rcOk) { nSkip++; return 0; }
            uint16_t nrc[RC_N];
            uint8_t ncnt = rcCnt, nrssi = rcRssi;
            if (key) { memset(nrc, 0, sizeof(nrc)); ncnt = 0; nrssi = 0; } else memcpy(nrc, rc, sizeof(nrc));
            if (fl & 2) { if (p + 2 > e) { nErr++; rcOk = false; return -1; } ncnt = p[0]; nrssi = p[1]; p += 2; }
            for (int i = 0; i < RC_N; i++)
            {
                if (!(mask & (1u << i))) continue;
                int32_t d;
                int k = getVar(p, e, &d);
                if (k < 0) { nErr++; rcOk = false; return -1; }
                p += k;
                int32_t v = (int32_t)nrc[i] + d;
                if (v < 0 || v > 65535) { nErr++; rcOk = false; return -1; }
                nrc[i] = (uint16_t)v;
            }
            if (p != e) { nErr++; rcOk = false; return -1; }
            memcpy(rc, nrc, sizeof(rc)); rcCnt = ncnt; rcRssi = nrssi; rcOk = true;
            uint8_t pl[42];
            pl[0] = (uint8_t)timeMs; pl[1] = (uint8_t)(timeMs >> 8); pl[2] = (uint8_t)(timeMs >> 16); pl[3] = (uint8_t)(timeMs >> 24);
            for (int i = 0; i < RC_N; i++) { pl[4 + 2 * i] = (uint8_t)(rc[i] & 0xFF); pl[5 + 2 * i] = (uint8_t)(rc[i] >> 8); }
            pl[40] = rcCnt; pl[41] = rcRssi;
            nRc++;
            uint16_t m = buildFrame(out, v1, seq++, sys, comp, 65, pl, 42, CRC_EXTRA_RC);
            bytesOut += m;
            return m;
        }
        if (it[0] == MARK_PRM)
        {
            if (blen < 7) { nErr++; prmOk = false; return -1; }
            uint8_t fl = b[0];
            bool key = (fl & 1) != 0;
            uint8_t type = (uint8_t)(fl >> 4);
            if (!key && !prmOk) { nSkip++; return 0; }
            const uint8_t *p = b + 1;
            uint16_t idx, cnt;
            if (key) { if (p + 4 > e) { nErr++; prmOk = false; return -1; } idx = (uint16_t)(p[0] | (p[1] << 8)); cnt = (uint16_t)(p[2] | (p[3] << 8)); p += 4; }
            else { idx = (uint16_t)(prevIdx + 1); cnt = prevCnt; }
            if (p >= e) { nErr++; prmOk = false; return -1; }
            uint8_t pre = (uint8_t)(p[0] >> 4), suf = (uint8_t)((p[0] & 0x0F) + 1);
            p++;
            if (pre > lastLen && !key) { nErr++; prmOk = false; return -1; }
            if (key && pre != 0) { nErr++; prmOk = false; return -1; }
            if (pre + suf > 16 || p + suf + 4 != e) { nErr++; prmOk = false; return -1; }
            char nm[16];
            memset(nm, 0, sizeof(nm));
            memcpy(nm, lastName, pre);
            memcpy(nm + pre, p, suf);
            p += suf;
            uint8_t pl[25];
            memcpy(pl, p, 4);
            pl[4] = (uint8_t)(cnt & 0xFF); pl[5] = (uint8_t)(cnt >> 8);
            pl[6] = (uint8_t)(idx & 0xFF); pl[7] = (uint8_t)(idx >> 8);
            memcpy(pl + 8, nm, 16);
            pl[24] = type;
            memcpy(lastName, nm, 16); lastLen = (uint8_t)(pre + suf); prevIdx = idx; prevCnt = cnt; prmOk = true;
            nPrm++;
            uint16_t m = buildFrame(out, v1, seq++, sys, comp, 22, pl, 25, CRC_EXTRA_PARAM);
            bytesOut += m;
            return m;
        }
        nErr++;
        return -1;
    }
};

// =====================================================================================================================
//  Splitter: cuts the incoming byte stream into whole MAVLink frames and whole compact items
// =====================================================================================================================
struct Splitter
{
    uint8_t buf[300];
    uint16_t len, need;

    void reset() { len = 0; need = 0; }

    // 0 = not complete yet, 1 = a raw MAVLink frame is in buf[0..len), 2 = a compact item is in buf[0..len)
    // After 1 or 2 the caller uses buf/len and then calls done().  Bytes outside a frame / item are skipped.
    int feed(uint8_t b)
    {
        if (len == 0)
        {
            if (b == 0xFD || b == 0xFE || (b >= MARK_CTX && b <= MARK_PRM)) { buf[0] = b; len = 1; need = 0; }
            return 0;
        }
        buf[len++] = b;
        bool item = buf[0] >= MARK_CTX && buf[0] <= MARK_PRM;
        if (len == 2)
        {
            if (item) need = (uint16_t)(buf[1] + 3);
            else need = (buf[0] == 0xFD) ? (uint16_t)(12 + buf[1]) : (uint16_t)(8 + buf[1]);
            if (item && need > MAXITEM) { len = 0; need = 0; return 0; }
        }
        else if (len == 3 && buf[0] == 0xFD && (buf[2] & 1)) need = (uint16_t)(need + 13);   // signed frame
        if (need && len >= need) return item ? 2 : 1;
        if (len >= sizeof(buf)) { len = 0; need = 0; }
        return 0;
    }
    void done() { len = 0; need = 0; }
};

}   // namespace kftpk

#endif
