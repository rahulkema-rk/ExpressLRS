// KFT receiver: decides which flight-controller MAVLink data goes into the radio telemetry link next.
//
// The radio carries only about 600 bytes per second (250 Hz packets, telemetry 1:2, 5 bytes per telemetry packet),
// the flight controller can send 5000 bytes per second.  This scheduler shares the radio like this (highest first):
//     1. urgent frames          heartbeat, command acks, status texts, mission items            (small queue)
//     2. session context        flight controller ids, every 2 s                                (4 bytes)
//     3. RC channels            what Mission Planner Radio Calibration reads: a compact item as soon as a channel
//                               moved (at most every 70 ms), a keep-alive every second, a full frame every 5 s
//     4. parameters             PARAM_VALUE as compact items (about 15 bytes instead of 37), in order, nothing dropped
//     5. telemetry streams      the newest frame of each message type; the message type that is the most overdue
//                               compared with its own interval goes first (Update 31: the oldest went first, which
//                               gave RC_CHANNELS the same share as 25 unimportant message types)
// legacy = true switches back to the Update 31 behaviour (raw frames, old intervals) for comparison.
//
// No hardware dependency: this file is also compiled on a PC for tools/pk_selftest.cpp.
#ifndef KFT_MAV_SCHED_H
#define KFT_MAV_SCHED_H

#include <stdint.h>
#include <string.h>
#include "KftMavPack.h"

namespace kftsched {

template <uint32_t N> struct FrameQ
{
    uint8_t buf[N];
    uint32_t head, tail, used, count;
    bool push(const uint8_t *f, uint16_t n)
    {
        if (used + n + 2 > N) return false;
        put(n & 0xFF); put(n >> 8);
        for (uint16_t i = 0; i < n; i++) put(f[i]);
        used += n + 2; count++;
        return true;
    }
    uint16_t pop(uint8_t *dst)
    {
        if (!count) return 0;
        uint16_t n = (uint16_t)(buf[tail] | (buf[(tail + 1) % N] << 8));
        tail = (tail + 2) % N;
        for (uint16_t i = 0; i < n; i++) { dst[i] = buf[tail]; tail = (tail + 1) % N; }
        used -= n + 2; count--;
        return n;
    }
    void clear() { head = tail = used = count = 0; }
private:
    void put(uint8_t b) { buf[head] = b; head = (head + 1) % N; }
};

struct Slot { uint8_t len; uint8_t d[104]; bool pend; bool used; uint32_t id; uint32_t lastMs; };

static inline uint32_t msgId(const uint8_t *f) { return (f[0] == 0xFD) ? (uint32_t)(f[7] | (f[8] << 8) | (f[9] << 16)) : (uint32_t)f[5]; }

static inline bool urgent(uint32_t id)
{
    switch (id)
    {
    case 77: case 253: case 148: case 39: case 40: case 41: case 42: case 43: case 44: case 45: case 46: case 47:
    case 51: case 52: case 53: case 54: case 55: return true;
    default: return false;
    }
}
static inline uint32_t intervalLegacy(uint32_t id)             // Update 31
{
    switch (id)
    {
    case 65: return 250; case 30: return 400; case 1: return 1000; case 24: return 1000;
    default: return 800;
    }
}
static inline uint32_t intervalNew(uint32_t id)                // Update 32: what Mission Planner shows live gets a short interval, the rest a long one
{
    switch (id)
    {
    case 65: return 250;                       // only used when RC arrives in a form that cannot be packed
    case 30: return 400;                       // ATTITUDE (artificial horizon)
    case 33: return 600;                       // GLOBAL_POSITION_INT
    case 74: return 800;                       // VFR_HUD
    case 1: case 24: return 1000;              // SYS_STATUS, GPS_RAW_INT
    case 36: case 62: return 1500;             // SERVO_OUTPUT_RAW, NAV_CONTROLLER_OUTPUT
    case 42: case 147: case 193: return 2000;  // MISSION_CURRENT, BATTERY_STATUS, EKF_STATUS_REPORT
    default: return 4000;
    }
}

// Paced parameter download.  Mission Planner asks for the whole list (PARAM_REQUEST_LIST).  Letting the flight controller push all
// ~1500 parameters at 57600 baud would overflow any buffer here, so the receiver asks for them by index, only as fast as the radio
// can carry them.  Update 31 asked for one parameter at a time and waited for the answer (about 25 per second at best, the radio
// idled in between).  Update 32 keeps `window` requests in flight.
struct Pacer
{
    bool active, got, failed, finished;
    uint16_t next, req, count;          // next = first parameter not yet received, req = next index to request, count = from the flight controller
    uint32_t reqMs, progressMs, started, done;
    uint8_t window;                     // requests in flight: 1 = Update 31, 3 = Update 32
    uint8_t qbMax;                      // do not request while this many parameters are still waiting for the radio
    uint16_t retryMs;                   // nothing arrived this long after the last request: ask again from the first missing one
    enum Act { A_NONE, A_REQ, A_LIST };

    void configure(bool legacy) { window = legacy ? 1 : 3; qbMax = legacy ? 8 : 16; retryMs = legacy ? 500 : 600; }
    void start(uint32_t now)
    {
        if (active) return;                                             // Mission Planner repeats its request: already running
        // a download that was interrupted a moment ago continues where it stopped; anything else starts at parameter 0
        if (finished || next >= count || now - progressMs > 60000) { next = 0; count = 0xFFFF; }
        finished = false; active = true; got = false; started = progressMs = now; done = 0; req = next;
    }
    // call repeatedly until A_NONE.  A_REQ: send PARAM_REQUEST_READ for *idx.  A_LIST: the flight controller does not answer single
    // requests: ask it for the whole list itself (it sends everything, nothing is paced any more).
    Act tick(uint32_t now, bool connected, uint32_t qbCount, uint16_t *idx)
    {
        if (!active) return A_NONE;
        if (!connected) { active = false; return A_NONE; }
        if (!got && now - started > 3000) { failed = true; active = false; return A_LIST; }
        if (now - progressMs > 8000) { active = false; return A_NONE; }       // stalled: Mission Planner will ask again
        if (req > next && now - reqMs > retryMs) req = next;
        uint16_t limit = (count == 0xFFFF) ? (uint16_t)(next + 1) : count;     // count unknown: one at a time until the first answer
        if (req < (uint16_t)(next + window) && req < limit && qbCount < qbMax) { *idx = req++; reqMs = now; return A_REQ; }
        return A_NONE;
    }
    void onParam(uint16_t idx, uint16_t cnt, uint32_t now)
    {
        if (!active) return;
        count = cnt;
        if (idx == next)
        {
            got = true; next++; progressMs = now;
            if (next >= count) { active = false; finished = true; done = now; }
        }
    }
};

struct Sched
{
    FrameQ<1536> qa;                // urgent
    FrameQ<44000> qb;               // parameters
    Slot slot[64];                  // newest frame per message type
    kftpk::Enc enc;

    bool legacy;                    // false (zero) = Update 32 behaviour
    uint8_t sys, comp;              // flight controller ids, 0 = not known yet
    bool v1;                        // flight controller sends MAVLink 1

    bool ctxSent;
    uint32_t ctxMs;
    // RC lane
    uint16_t rcCur[kftpk::RC_N];
    uint8_t rcCnt, rcRssi;
    bool rcHave, rcDirty, rcKeyed;
    uint32_t rcRecvMs, rcSendMs, rcKeyMs;
    // flight controller input
    uint32_t lastHbMs, lastRcMs, rcFrames;
    Pacer px;
    // statistics
    uint32_t dropA, dropB, dropC, nRcItems, nPrmItems, nPrmRaw, savedBytes;

    void reset()                    // link lost: everything waiting is stale
    {
        qa.clear(); qb.clear();
        for (int i = 0; i < 64; i++) slot[i].pend = false;
        enc.reset();
        ctxSent = false; rcHave = rcDirty = rcKeyed = false;
    }
    void setIds(uint8_t s, uint8_t c, bool ver1)
    {
        if (s != sys || c != comp || ver1 != v1) { sys = s; comp = c; v1 = ver1; ctxSent = false; enc.reset(); rcKeyed = false; }
    }

    // A whole frame read from the flight controller (CRC not checked: it is forwarded as it came).
    void fromFc(const uint8_t *f, uint16_t n, uint32_t now)
    {
        uint32_t id = msgId(f);
        if (id == 65) { lastRcMs = now; rcFrames++; }
        if (id == 0)                                       // heartbeat: at most one per 900 ms
        {
            if (!sys)
            {
                uint8_t sy = (f[0] == 0xFD) ? f[5] : f[3], co = (f[0] == 0xFD) ? f[6] : f[4];
                const uint8_t *p = (f[0] == 0xFD) ? f + 10 : f + 6;
                if (f[1] >= 5 && co == 1 && p[4] != 6 && p[4] != 18) setIds(sy, co, f[0] == 0xFE);   // autopilot, not a GCS / companion
            }
            if (now - lastHbMs < 900) return;
            lastHbMs = now;
        }
        else if (id == 22)
        {
            const uint8_t *p = (f[0] == 0xFD) ? f + 10 : f + 6;
            if (f[1] >= 8) px.onParam((uint16_t)(p[6] | (p[7] << 8)), (uint16_t)(p[4] | (p[5] << 8)), now);
        }
        push(f, n, id, now);
    }

    // frame from the flight controller, sorted into its queue
    void push(const uint8_t *f, uint16_t n, uint32_t id, uint32_t now)
    {
        if (id == 0) { if (!qa.push(f, n)) dropA++; }
        else if (id == 22) { if (!qb.push(f, n)) dropB++; }
        else if (urgent(id)) { if (!qa.push(f, n)) dropA++; }
        else if (id == 65 && !legacy && rcCapture(f, n, now)) { }
        else
        {
            int si = -1;
            for (int i = 0; i < 64; i++) { if (slot[i].used && slot[i].id == id) { si = i; break; } }
            if (si < 0) for (int i = 0; i < 64; i++) { if (!slot[i].used) { si = i; slot[i].used = true; slot[i].id = id; slot[i].pend = false; slot[i].lastMs = 0; break; } }
            if (si < 0) { dropC++; return; }
            Slot &sl = slot[si];
            if (n > sizeof(sl.d)) { dropC++; return; }
            if (sl.pend) dropC++;                  // an older frame of this type was never sent: replaced by the newer one
            memcpy(sl.d, f, n); sl.len = (uint8_t)n; sl.id = id; sl.pend = true;
        }
    }

    // next piece for the radio (a raw frame or a compact item) -> out (>= 300 bytes); 0 = nothing due
    uint16_t next(uint32_t now, uint8_t *out)
    {
        if (qa.count) return qa.pop(out);
        if (!legacy && sys)
        {
            if (!ctxSent || now - ctxMs >= 2000) { ctxSent = true; ctxMs = now; return enc.ctx(out, sys, comp, v1); }
            uint16_t n = rcDue(now, out);
            if (n) return n;
        }
        if (qb.count) return popParam(out);
        return pickStream(now, out);
    }

private:
    bool rcCapture(const uint8_t *f, uint16_t n, uint32_t now)
    {
        if (!sys || !ctxSent) return false;                     // not announced yet: ids unknown
        bool v2 = f[0] == 0xFD;
        if (v2 == v1) return false;                             // version differs from the announced one
        if (v2 && (f[2] != 0 || f[3] != 0)) return false;       // signed / special frame: forward raw
        if (f[1] > 42 || n != (uint16_t)(f[1] + (v2 ? 12 : 8))) return false;
        uint8_t pl[42];
        memset(pl, 0, sizeof(pl));
        memcpy(pl, f + (v2 ? 10 : 6), f[1]);
        for (int i = 0; i < kftpk::RC_N; i++) rcCur[i] = (uint16_t)(pl[4 + 2 * i] | (pl[5 + 2 * i] << 8));
        rcCnt = pl[40]; rcRssi = pl[41];
        rcHave = true; rcDirty = true; rcRecvMs = now;
        return true;
    }
    uint16_t rcDue(uint32_t now, uint8_t *out)
    {
        if (!rcHave || now - rcRecvMs > 3000) return 0;         // flight controller stopped sending RC: do not invent keep-alives
        bool key = !rcKeyed || now - rcKeyMs >= 5000;
        bool force = false;
        if (!key)
        {
            uint32_t since = now - rcSendMs;
            if (rcDirty) { if (since < 70) return 0; }
            else if (since >= 1000) force = true;
            else return 0;
        }
        uint8_t n = enc.rcItem(out, rcCur, rcCnt, rcRssi, key, force);
        rcDirty = false;
        if (!n) return 0;
        rcSendMs = now;
        if (key) { rcKeyed = true; rcKeyMs = now; }
        nRcItems++;
        return n;
    }
    uint16_t popParam(uint8_t *out)
    {
        uint16_t n = qb.pop(out);
        if (!legacy && ctxSent && n == (uint16_t)(v1 ? 33 : 37) && out[1] == 25 && out[0] == (v1 ? 0xFE : 0xFD) && (v1 || (out[2] == 0 && out[3] == 0)))
        {
            uint8_t it[kftpk::MAXITEM];
            uint8_t m = enc.prmItem(it, out + (v1 ? 6 : 10));
            if (m) { memcpy(out, it, m); nPrmItems++; savedBytes += n - m; return m; }
        }
        nPrmRaw++;
        return n;
    }
    uint16_t pickStream(uint32_t now, uint8_t *out)
    {
        int best = -1; uint32_t bestScore = 0;
        for (int i = 0; i < 64; i++)
        {
            if (!slot[i].used || !slot[i].pend) continue;
            uint32_t age = now - slot[i].lastMs;
            uint32_t iv = legacy ? intervalLegacy(slot[i].id) : intervalNew(slot[i].id);
            if (age < iv) continue;
            uint32_t score = legacy ? age : (age > 0xFFFFFF ? 0xFFFFFFu : age) * 64u / iv;     // new: most overdue relative to its own interval
            if (best < 0 || score > bestScore) { best = i; bestScore = score; }
        }
        if (best < 0) return 0;
        uint16_t n = slot[best].len;
        memcpy(out, slot[best].d, n);
        slot[best].pend = false; slot[best].lastMs = now;
        return n;
    }
};

}   // namespace kftsched

#endif
