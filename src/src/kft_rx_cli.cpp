#include "KftRxCli.h"

#if defined(TARGET_RX_KFT_F405)

#include <Arduino.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "rxtx_common.h"
#include "CRSF.h"
#include "config.h"
#include "common.h"
#include "KftConsole.h"
#include "KftChat.h"
#include "KftSbus.h"
#include "rx-serial/SerialMavlink.h"

extern "C" volatile uint8_t kft_clock_status;

static bool streamOn = false;
static bool streamRaw = false;
static bool eventsOn = true;
static uint32_t rebootAtMs = 0;     // 0 = none; set by the proto command
static char line[48];
static uint8_t linePos = 0;

static void pr(const char *fmt, ...)
{
    static char buf[700];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    if (n > (int)sizeof(buf) - 1) n = sizeof(buf) - 1;
    kftUartQueue(buf, n);
}

// default channel names (same as the transmitter default map: sticks CH1-4, switches e f g h = CH5-8, buttons a b c d = CH9-12)
static const char *chName(int i)
{
    static const char *const n[16] = {"ail","ele","thr","rud","e","f","g","h","a","b","c","d","","","",""};
    return n[i & 15];
}

// print a long text in pieces (pr() holds only 700 bytes; the selftest block is longer and used to be cut off)
static void prBig(const char *t)
{
    while (*t)
    {
        int n = 0, last = 0;
        while (t[n] && n < 380) { if (t[n] == '\n') last = n + 1; n++; }
        if (t[n] && last) n = last;
        kftUartQueue(t, n);
        t += n;
        kftUartPoll();
    }
}

static const char *stateName()
{
    switch (connectionState)
    {
    case connected: return "CONNECTED";
    case tentative: return "tentative (locking on)";
    case disconnected: return "NO LINK (listening for the transmitter)";
    case radioFailed: return "RADIO FAILED (E28 not answering)";
    case hardwareUndefined: return "hardware undefined";
    default: return "other";
    }
}

static const char *protoName()
{
    switch (config.GetSerialProtocol())
    {
    case PROTOCOL_CRSF: return "CRSF";
    case PROTOCOL_INVERTED_CRSF: return "CRSF inverted";
    case PROTOCOL_SBUS: return "SBUS (standard inverted, no inverter needed)";
    case PROTOCOL_INVERTED_SBUS: return "SBUS non-inverted (UART level)";
    case PROTOCOL_SUMD: return "SUMD";
    default: return "other";
    }
}

static int rssiDbm() { return -(int)CRSF::LinkStatistics.uplink_RSSI_1; }

static void printStatus()
{
    uint32_t hz = 1000000UL / ExpressLRS_currAirRate_Modparams->interval;
    uint32_t up = millis() / 1000;
    pr("ELRS 3.5.0-kft  target KFT_RX_2400_F405   uptime %lu s\r\n", (unsigned long)up);
    pr("clock : status=%u (1=HSE ok) SYSCLK=%lu Hz\r\n", (unsigned)kft_clock_status, (unsigned long)SystemCoreClock);
    pr("link  : %s%s\r\n", stateName(), InBindingMode ? "   [BINDING MODE]" : "");
    pr("bound : %s   UID %02X:%02X:%02X:%02X:%02X:%02X\r\n", config.GetIsBound() ? "yes" : "no", UID[0], UID[1], UID[2], UID[3], UID[4], UID[5]);
    pr("radio : rate %lu Hz   LQ %u %%   RSSI %d dBm   SNR %d\r\n", (unsigned long)hz, (unsigned)CRSF::LinkStatistics.uplink_Link_quality, rssiDbm(), (int)CRSF::LinkStatistics.uplink_SNR);
    pr("radio rf: rx-irq %lu  bad-crc %lu  accepted %lu  (rx-irq stays 0 = nothing heard at all)\r\n", (unsigned long)kftCnt[KFT_C_IRQ_RX], (unsigned long)kftCnt[KFT_C_BADCRC], (unsigned long)kftCnt[KFT_C_PKT_OK]);
    if (config.GetSerialProtocol() == PROTOCOL_SBUS || config.GetSerialProtocol() == PROTOCOL_INVERTED_SBUS)
        pr("serial: %s on H2 pin 3 = PA2 (100000 baud 8E2). Type  sbus  for frame counters\r\n", protoName());
    else
        pr("serial: %s on H2  (PA2 = RX board TX -> flight controller RX, PA3 = from FC TX)\r\n", protoName());
}

// Listen for 3 s and report radio energy + raw IRQ flags, WITHOUT relying on the DIO1 interrupt.
static void rfScan()
{
    int minR = 127, maxR = -127; long sumR = 0; int n = 0;
    uint16_t irqSeen = 0; int dioHigh = 0, preamble = 0, rxdone = 0, syncOk = 0;
    pr("%s", "listening 3 s ... keep the transmitter powered, 1-2 m away\r\n");
    kftPollPause = true;
    uint32_t t0 = millis();
    while (millis() - t0 < 3000)
    {
        int r = (int)Radio.GetRssiInst(SX12XX_Radio_1);
        uint16_t irq = Radio.GetIrqStatus(SX12XX_Radio_1);
        if (r < minR) minR = r; if (r > maxR) maxR = r; sumR += r; n++;
        irqSeen |= irq;
        if (irq & 0x8000) preamble++;
        if (irq & 0x0002) rxdone++;
        if (irq & 0x0004) syncOk++;
        if (digitalRead(GPIO_PIN_DIO1)) dioHigh++;
        kftUartPoll();
        delayMicroseconds(1500);
    }
    pr("samples %d | RSSI inst dBm: min %d  max %d  avg %d\r\n", n, minR, maxR, n ? (int)(sumR / n) : 0);
    kftPollPause = false;
    pr("IRQ flags seen 0x%04X | preamble-detect %d  sync-valid %d  rx-done %d | DIO1 pin high %d times\r\n", irqSeen, preamble, syncOk, rxdone, dioHigh);
    pr("RX_EN PB8=%d TX_EN PB9=%d BUSY(not used)=%d\r\n", (int)digitalRead(GPIO_PIN_RX_ENABLE), (int)digitalRead(GPIO_PIN_TX_ENABLE), KFT_BUSY_LEVEL());
    pr("%s", "reading: RSSI around -100 and no flags = nothing received; max above about -80 = energy from the TX is arriving;\r\n"
             "flags set but DIO1 never high = DIO1 wire (PC15) problem; no energy at all = RX_EN wire/antenna/TX side.\r\n");
}

static void printHelp()
{
    pr("%s", "commands:\r\n");
    pr("%s", "  status         link state, bound?, UID, rate, LQ, RSSI\r\n");
    pr("%s", "  chat           chat with the transmitter (then just type text; chat off or /exit to leave).  say <text> sends one message\r\n");
    pr("%s", "  proto [crsf|sbus|sbus-n]  show / set the serial output of H2 (sbus = standard inverted SBUS, no inverter needed)\r\n");
    pr("%s", "  sbus [selftest] [map on|off] [sticks hold|live] [test on|off] [watch on|off]  SBUS counters / last frame; map = PWM 1051-1551-1951; watch = print SBUS output changes\r\n");
    pr("%s", "  stream on|raw|off  on = line only when a channel CHANGES (quiet); raw = all channels 5 times a second; any key stops\r\n");
    pr("%s", "  events on|off  print a line when CH5-CH16 change (default on; sticks CH1-4 not printed)\r\n");
    pr("%s", "  cw             30 s test carrier at 2440 MHz (then reboot)\r\n");
    pr("%s", "  rssi           listen on 2440 MHz and print signal strength (then reboot)\r\n");
    pr("%s", "  rf             E28 radio self-test result + live BUSY/DIO1/TX_EN/RX_EN levels\r\n");
    pr("%s", "  rfscan         listen 3 s: radio energy (RSSI) and raw interrupt flags, bypassing DIO1\r\n");
    pr("%s", "  boot           show the start-up messages again\r\n");
    pr("%s", "  bind           enter binding mode (same as 3 quick power cycles)\r\n");
    pr("%s", "  mav [on|off|baud N]  MAVLink bridge: flight-controller TELEM port <-> radio <-> transmitter USB-C COM port (uses THIS console UART, console is off while it runs)\r\n");
    pr("%s", "  reboot         reset the MCU\r\n");
}


// =====================================================================================================
//  MAVLink bridge (flight-controller TELEM port <-> radio link <-> transmitter USB-C COM port)
//   FC TELEM TX -> RX console header PA10, FC TELEM RX <- PA9, GND.  While the bridge runs the console is OFF
//   (a console line inside the MAVLink stream would corrupt it).  Every boot the console stays open for 6 s:
//   type  mav off  in that window to get the console back for good.
//
//   The radio carries only about 600 bytes per second, the flight controller can send 5000+, so frames are sorted:
//     A  urgent    heartbeat (1/s), command acks, status texts, mission items   -> small queue, sent first
//     B  parameters (PARAM_VALUE)                                               -> 44 KB queue, nothing is dropped,
//                                                                                  the whole list is delivered at link speed
//     C  telemetry streams (attitude, RC channels, GPS ...)                    -> only the newest frame of each message
//                                                                                  type, at most every 250..1000 ms
//   Whole frames only, so the stream never breaks in the middle of a message.
// =====================================================================================================
static const uint32_t MAV_BAUDS[8] = {57600, 115200, 230400, 460800, 9600, 19200, 38400, 4800};
static bool mavPending = false, mavActive = false;
static uint32_t mavWindowEnd = 0, mavWinBytes = 0;
static uint32_t mavFcFrames = 0, mavFromFc = 0, mavToFc = 0, mavFramesUp = 0, mavDropA = 0, mavDropB = 0, mavDropC = 0, mavLastDown = 0;
static uint8_t rsStage = 0;
static void mavChatReply();
static uint8_t mavFrame[300];
static uint16_t mavFrameLen = 0, mavFrameNeed = 0;
static uint8_t mavOn() { return config.GetKftMav() & 1; }
static uint32_t mavBaud() { return MAV_BAUDS[(config.GetKftMav() >> 1) & 7]; }

template <uint32_t N> struct FrameQ
{
    uint8_t buf[N];
    uint32_t head = 0, tail = 0, used = 0, count = 0;
    bool push(const uint8_t *f, uint16_t n)
    {
        if (used + n + 2 > N) return false;
        put(n & 0xFF); put(n >> 8);
        for (uint16_t i = 0; i < n; i++) put(f[i]);
        used += n + 2; count++;
        return true;
    }
    uint16_t peek() const { return count ? (uint16_t)(buf[tail] | (buf[(tail + 1) % N] << 8)) : 0; }
    uint16_t pop(uint8_t *dst)
    {
        if (!count) return 0;
        uint16_t n = peek();
        tail = (tail + 2) % N;
        for (uint16_t i = 0; i < n; i++) { dst[i] = buf[tail]; tail = (tail + 1) % N; }
        used -= n + 2; count--;
        return n;
    }
    void clear() { head = tail = used = count = 0; }
private:
    void put(uint8_t b) { buf[head] = b; head = (head + 1) % N; }
};
static FrameQ<1536> mavQa;       // urgent
static FrameQ<44000> mavQb;      // parameters (the paced download keeps it short; the size is the safety net if the flight controller floods)
struct MavSlot { uint8_t len; uint8_t d[104]; bool pend; bool used; uint32_t id; uint32_t lastMs; };
static MavSlot mavSlot[64];      // newest frame per message type
static uint32_t mavLastHb = 0;

static uint32_t mavMsgId(const uint8_t *f) { return (f[0] == 0xFD) ? (uint32_t)(f[7] | (f[8] << 8) | (f[9] << 16)) : (uint32_t)f[5]; }
static bool mavUrgent(uint32_t id)
{
    switch (id)
    {
    case 77: case 253: case 148: case 39: case 40: case 41: case 42: case 43: case 44: case 45: case 46: case 47:
    case 51: case 52: case 53: case 54: case 55: return true;
    default: return false;
    }
}
static uint32_t mavInterval(uint32_t id)
{
    switch (id)
    {
    case 65: return 250;      // RC_CHANNELS (Mission Planner Radio Calibration)
    case 30: return 400;      // ATTITUDE
    case 1:  return 1000;     // SYS_STATUS
    case 24: return 1000;     // GPS_RAW_INT
    default: return 800;
    }
}


// ---- frames this receiver sends to the flight controller itself ---------------------------------------------
static uint16_t x25(uint16_t crc, uint8_t b) { uint8_t t = b ^ (uint8_t)(crc & 0xFF); t ^= (uint8_t)(t << 4); return (uint16_t)((crc >> 8) ^ ((uint16_t)t << 8) ^ ((uint16_t)t << 3) ^ (t >> 4)); }
static uint8_t mavSeqOut = 0;
static uint8_t fcSys = 0, fcComp = 0;                                  // learned from the flight controller heartbeat
static uint32_t mavLastRc = 0, mavLastStreamReq = 0, mavRcFrames = 0;
// MAVLink 1 frame from "ground station" 255/190 to the flight controller
static void mavToFcFrame(uint8_t msgid, const uint8_t *pl, uint8_t len, uint8_t extra)
{
    uint8_t f[40];
    f[0] = 0xFE; f[1] = len; f[2] = mavSeqOut++; f[3] = 255; f[4] = 190; f[5] = msgid;
    memcpy(f + 6, pl, len);
    uint16_t crc = 0xFFFF;
    for (int i = 1; i < 6 + len; i++) crc = x25(crc, f[i]);
    crc = x25(crc, extra);
    f[6 + len] = (uint8_t)(crc & 0xFF); f[7 + len] = (uint8_t)(crc >> 8);
    kftUartRaw(f, 8 + len);
    mavToFc += 8 + len;
}
static void mavReqStream(uint8_t stream, uint16_t hz)                  // REQUEST_DATA_STREAM (66)
{
    uint8_t pl[6] = { (uint8_t)(hz & 0xFF), (uint8_t)(hz >> 8), fcSys, fcComp, stream, 1 };
    mavToFcFrame(66, pl, 6, 148);
}
static void mavReqParamIdx(uint16_t idx)                               // PARAM_REQUEST_READ (20) by index
{
    uint8_t pl[20] = { (uint8_t)(idx & 0xFF), (uint8_t)(idx >> 8), fcSys, fcComp };
    memset(pl + 4, 0, 16);
    mavToFcFrame(20, pl, 20, 214);
}

// Paced parameter download.  Mission Planner asks for the whole list (PARAM_REQUEST_LIST).  Letting the flight
// controller push all ~1500 parameters at 57600 baud would overflow any buffer here (the radio takes ~16 per second),
// so the receiver asks for them one by one, only as fast as the radio can carry them.  Nothing is lost, nothing is
// re-requested.  Mission Planner sees the same PARAM_VALUE frames in the same order.
static bool pxActive = false, pxAwait = false, pxGot = false, pxFailed = false, pxFinished = false;
static uint16_t pxNext = 0, pxCount = 0xFFFF;
static uint32_t pxReqMs = 0, pxProgressMs = 0, pxStarted = 0, pxDone = 0;
static void pxStart()
{
    if (pxActive) return;                                              // Mission Planner repeats its request: already running
    uint32_t now = millis();
    // a download that was interrupted a moment ago continues where it stopped; anything else starts at parameter 0
    if (pxFinished || pxNext >= pxCount || now - pxProgressMs > 60000) { pxNext = 0; pxCount = 0xFFFF; }
    pxFinished = false; pxActive = true; pxAwait = false; pxGot = false; pxStarted = pxProgressMs = now; pxDone = 0;
}
static void pxTick()
{
    if (!pxActive) return;
    uint32_t now = millis();
    if (connectionState != connected) { pxActive = false; return; }
    if (!pxGot && now - pxStarted > 3000)
    {
        // the flight controller does not answer single-parameter requests: give up the paced download for good and let
        // the flight controller send the whole list itself, exactly as Update 24 did
        pxFailed = true; pxActive = false;
        uint8_t pl[2] = { fcSys, fcComp };
        mavToFcFrame(21, pl, 2, 159);
        return;
    }
    if (now - pxProgressMs > 8000) { pxActive = false; return; }       // stalled: Mission Planner will ask again
    if (pxAwait && now - pxReqMs < 500) return;                        // waiting for the answer to the last request
    if (mavQb.count >= 8) return;                                      // radio still busy with earlier parameters
    mavReqParamIdx(pxNext);
    pxAwait = true; pxReqMs = now;
}
static void pxOnParam(const uint8_t *f)                                // a PARAM_VALUE came from the flight controller
{
    const uint8_t *p = (f[0] == 0xFD) ? f + 10 : f + 6;
    uint8_t plen = f[1];
    if (plen < 8) return;
    uint16_t cnt = (uint16_t)(p[4] | (p[5] << 8)), idx = (uint16_t)(p[6] | (p[7] << 8));
    if (!pxActive) return;
    pxCount = cnt;
    if (idx == pxNext)
    {
        pxGot = true; pxNext++; pxAwait = false; pxProgressMs = millis();
        if (pxNext >= pxCount) { pxActive = false; pxFinished = true; pxDone = millis(); }
    }
}
// make sure the flight controller streams RC_CHANNELS (Mission Planner Radio Calibration) even if the request of
// Mission Planner was lost on the way.  A real request, the same one a ground station sends.
static void mavAutoStreams()
{
    if (!fcSys || connectionState != connected) return;
    uint32_t now = millis();
    bool rcSilent = (mavLastRc == 0) || (now - mavLastRc > 4000);
    if (rcSilent && (mavLastStreamReq == 0 || now - mavLastStreamReq > 6000))
    {
        mavLastStreamReq = now;
        mavReqStream(3, 4);       // RC_CHANNELS (also servo outputs)
        mavReqStream(10, 2);      // attitude
        mavReqStream(2, 1);       // SYS_STATUS
    }
}

static void mavSendFrame(const uint8_t *f, uint16_t n)
{
    if (connectionState != connected) return;
    uint32_t id = mavMsgId(f), now = millis();
    if (id == 65) { mavLastRc = now; mavRcFrames++; }
    if (id == 0)                                       // heartbeat: at most one per 900 ms
    {
        if (!fcSys)
        {
            uint8_t sy = (f[0] == 0xFD) ? f[5] : f[3], co = (f[0] == 0xFD) ? f[6] : f[4];
            const uint8_t *p = (f[0] == 0xFD) ? f + 10 : f + 6;
            if (f[1] >= 5 && co == 1 && p[4] != 6 && p[4] != 18) { fcSys = sy; fcComp = co; }    // autopilot, not a GCS / companion
        }
        if (now - mavLastHb < 900) return;
        mavLastHb = now;
        if (!mavQa.push(f, n)) mavDropA++;
    }
    else if (id == 22) { pxOnParam(f); if (!mavQb.push(f, n)) mavDropB++; }
    else if (mavUrgent(id)) { if (!mavQa.push(f, n)) mavDropA++; }
    else
    {
        int si = -1;
        for (int i = 0; i < 64; i++) { if (mavSlot[i].used && mavSlot[i].id == id) { si = i; break; } }
        if (si < 0) for (int i = 0; i < 64; i++) { if (!mavSlot[i].used) { si = i; mavSlot[i].used = true; mavSlot[i].id = id; mavSlot[i].pend = false; mavSlot[i].lastMs = 0; break; } }
        if (si < 0) { mavDropC++; return; }
        MavSlot &sl = mavSlot[si];
        if (n > sizeof(sl.d)) { mavDropC++; return; }
        if (sl.pend) mavDropC++;                       // an older frame of this type was never sent: replaced by the newer one
        memcpy(sl.d, f, n); sl.len = (uint8_t)n; sl.id = id; sl.pend = true;
    }
}

static void mavFeed(uint8_t b)
{
    mavFromFc++;
    if (mavFrameLen == 0)
    {
        if (b == 0xFD || b == 0xFE) { mavFrame[0] = b; mavFrameLen = 1; mavFrameNeed = 0; }
        return;                                   // anything else outside a frame is skipped
    }
    mavFrame[mavFrameLen++] = b;
    if (mavFrameLen == 2)                         // length byte known
    {
        uint16_t len = mavFrame[1];
        mavFrameNeed = (mavFrame[0] == 0xFD) ? (uint16_t)(12 + len) : (uint16_t)(8 + len);   // MAVLink2 / MAVLink1
    }
    else if (mavFrameLen == 3 && mavFrame[0] == 0xFD && (mavFrame[2] & 1)) mavFrameNeed += 13;   // signed frame
    if (mavFrameNeed && mavFrameLen >= mavFrameNeed)
    {
        mavFcFrames++;
        mavSendFrame(mavFrame, mavFrameLen);
        mavFrameLen = 0;
    }
    else if (mavFrameLen >= sizeof(mavFrame)) mavFrameLen = 0;
}

// move the next frame (urgent, then parameters, then the oldest due stream frame) into the radio telemetry FIFO.
// Only a little is kept in the FIFO so that an urgent frame never waits behind a long backlog.
static void mavSchedule()
{
    if (connectionState != connected) { mavQa.clear(); mavQb.clear(); for (auto &sl : mavSlot) sl.pend = false; pxActive = false; mavLastRc = 0; mavLastStreamReq = 0; return; }
    uint32_t now = millis();
    uint8_t tmp[300];
    while (mavlinkInputBuffer.size() < 70)
    {
        uint16_t n = 0;
        if (mavQa.count) n = mavQa.pop(tmp);
        else if (mavQb.count) n = mavQb.pop(tmp);
        else
        {
            int best = -1; uint32_t bestAge = 0;
            for (int i = 0; i < 64; i++)
            {
                if (!mavSlot[i].used || !mavSlot[i].pend) continue;
                uint32_t age = now - mavSlot[i].lastMs;
                if (age >= mavInterval(mavSlot[i].id) && (best < 0 || age > bestAge)) { best = i; bestAge = age; }
            }
            if (best < 0) break;
            n = mavSlot[best].len; memcpy(tmp, mavSlot[best].d, n);
            mavSlot[best].pend = false; mavSlot[best].lastMs = now;
        }
        if (!n) break;
        mavlinkInputBuffer.atomicPushBytes(tmp, n);
        mavFramesUp++;
    }
}

static void mavStart()
{
    pr("\r\nMAVLink bridge starting at %lu baud. Console is now OFF. (To see what the flight controller sends, stay in the console and type  mav sniff  - or, with the bridge running, type  mav rx  on the TRANSMITTER console.)\r\n",
       (unsigned long)mavBaud());
    for (int i = 0; i < 30; i++) { kftUartPoll(); delay(3); }
    mavPending = false;
    mavActive = true;
    kftUartMute(true);
    kftUartSetBaud(mavBaud());
}

// bytes from the transmitter (Mission Planner) -> flight controller.  Whole frames; a request for the complete
// parameter list is answered by the paced download above instead of being forwarded.
static uint8_t upF[300];
static uint16_t upLen = 0, upNeed = 0;
static uint32_t upLastMs = 0;
static void upComplete()
{
    uint32_t id = mavMsgId(upF);
    if (id == 21 && fcSys && !pxFailed) { pxStart(); return; }
    kftUartRaw(upF, upLen);
    mavToFc += upLen;
}
static void upByte(uint8_t b)
{
    if (upLen == 0)
    {
        if (b == 0xFD || b == 0xFE) { upF[0] = b; upLen = 1; upNeed = 0; upLastMs = millis(); }
        else { kftUartRaw(&b, 1); mavToFc++; }
        return;
    }
    upF[upLen++] = b; upLastMs = millis();
    if (upLen == 2) upNeed = (upF[0] == 0xFD) ? (uint16_t)(12 + upF[1]) : (uint16_t)(8 + upF[1]);
    else if (upLen == 3 && upF[0] == 0xFD && (upF[2] & 1)) upNeed += 13;
    if (upNeed && upLen >= upNeed) { upComplete(); upLen = 0; }
    else if (upLen >= sizeof(upF)) { kftUartRaw(upF, upLen); mavToFc += upLen; upLen = 0; }
}

static void mavChatServe();
static void mavPoll()
{
    int c;
    uint16_t guard = 0;
    while ((c = kftUartRead()) >= 0 && guard++ < 400) mavFeed((uint8_t)c);
    mavSchedule();
    pxTick();
    mavAutoStreams();
    mavChatServe();
    for (int r = 0; r < 4; r++)
    {
        uint16_t sz = mavlinkOutputBuffer.size();
        if (sz == 0) break;
        uint8_t tmp[64];
        if (sz > sizeof(tmp)) sz = sizeof(tmp);
        mavlinkOutputBuffer.lock();
        mavlinkOutputBuffer.popBytes(tmp, sz);
        mavlinkOutputBuffer.unlock();
        for (uint16_t i = 0; i < sz; i++) upByte(tmp[i]);
        mavLastDown = millis();
    }
    if (upLen && millis() - upLastMs > 500) { kftUartRaw(upF, upLen); mavToFc += upLen; upLen = 0; }   // half frame that never finished
    kftUartPoll();
}


// ---- mav sniff: listen on PA10 at the MAVLink baud for 10 s, console stays alive, result printed afterwards ----
static bool sniffOn = false;
static uint32_t sniffEnd = 0, sniffBytes = 0, sniffStarts = 0, sniffFrames = 0, sniffHb = 0, sniffHbOk = 0;
static uint8_t sniffSys = 0, sniffComp = 0, sniffType = 0, sf[300];
static uint16_t sniffLen = 0, sniffNeed = 0;
static void sniffByte(uint8_t b)
{
    sniffBytes++;
    if (sniffLen == 0)
    {
        if (b == 0xFD || b == 0xFE) { sf[0] = b; sniffLen = 1; sniffNeed = 0; sniffStarts++; }
        return;
    }
    sf[sniffLen++] = b;
    if (sniffLen == 2) sniffNeed = (sf[0] == 0xFD) ? (uint16_t)(12 + sf[1]) : (uint16_t)(8 + sf[1]);
    else if (sniffLen == 3 && sf[0] == 0xFD && (sf[2] & 1)) sniffNeed += 13;
    if (sniffNeed && sniffLen >= sniffNeed)
    {
        sniffFrames++;
        if (mavMsgId(sf) == 0)                                   // heartbeat: check the CRC (crc_extra 50) = proof that it is real MAVLink
        {
            sniffHb++;
            int hdr = (sf[0] == 0xFD) ? 10 : 6, len = sf[1];
            uint16_t crc = 0xFFFF;
            for (int i = 1; i < hdr + len; i++) crc = x25(crc, sf[i]);
            crc = x25(crc, 50);
            if (crc == (uint16_t)(sf[hdr + len] | (sf[hdr + len + 1] << 8)))
            {
                sniffHbOk++;
                sniffSys = (sf[0] == 0xFD) ? sf[5] : sf[3]; sniffComp = (sf[0] == 0xFD) ? sf[6] : sf[4]; sniffType = sf[hdr + 4];
            }
        }
        sniffLen = 0;
    }
    else if (sniffLen >= sizeof(sf)) sniffLen = 0;
}
static bool sniffWait = false;
static uint32_t sniffWaitEnd = 0, sniffBaud = 57600;
static void sniffStart(uint32_t baud)
{
    pr("Sniff starts in 10 s, then listens 10 s on PA10 at %lu baud (the console is silent while it listens; the result is printed on PA9 afterwards).\r\n"
       "  NOW: remove the USB-TTL converter wire that goes to PA10 (keep the converter wire from PA9 and GND), and connect the flight controller TELEM TX to PA10. Flight controller powered and booted.\r\n", (unsigned long)baud);
    sniffBaud = baud; sniffWait = true; sniffWaitEnd = millis() + 10000;
}
static void sniffBegin()
{
    sniffWait = false;
    for (int i = 0; i < 40; i++) { kftUartPoll(); delay(3); }
    sniffBytes = sniffStarts = sniffFrames = sniffHb = sniffHbOk = 0; sniffLen = 0; sniffSys = sniffComp = sniffType = 0;
    kftUartMute(true);
    kftUartSetBaud(sniffBaud);
    sniffOn = true; sniffEnd = millis() + 10000;
}
static void sniffPoll()
{
    int c; uint16_t g = 0;
    while ((c = kftUartRead()) >= 0 && g++ < 400) sniffByte((uint8_t)c);
    if ((int32_t)(millis() - sniffEnd) < 0) return;
    sniffOn = false;
    kftUartSetBaud(115200);
    kftUartMute(false);
    pr("\r\nSNIFF RESULT: %lu bytes, %lu frame starts, %lu complete MAVLink frames, %lu heartbeats (%lu with a correct CRC)\r\n",
       (unsigned long)sniffBytes, (unsigned long)sniffStarts, (unsigned long)sniffFrames, (unsigned long)sniffHb, (unsigned long)sniffHbOk);
    if (sniffHbOk) pr("  PASS: the flight controller talks MAVLink to this receiver: system id %u, component %u, vehicle type %u. The wires and the baud are right.\r\n", (unsigned)sniffSys, (unsigned)sniffComp, (unsigned)sniffType);
    else if (sniffBytes == 0) pr("  FAIL: not a single byte arrived on PA10. Causes in order: (1) flight controller not powered / not yet booted (wait 20 s and repeat), (2) TX and RX wires not crossed (FC TELEM TX must go to receiver PA10, FC TELEM RX to PA9), (3) a USB-TTL converter is still connected to PA10, (4) the flight controller port is not MAVLink: SERIALx_PROTOCOL must be 2, (5) no common GND.\r\n");
    else pr("  FAIL: bytes arrive but no valid MAVLink heartbeat. Most likely the baud is different: SERIALx_BAUD 57 = 57600 (receiver default). Try  mav sniff 115200  (and SERIALx_BAUD 115), or another value.\r\n");
}

// ---- remote status: the transmitter console asks  mav rx  and the receiver answers with short chat lines, even while the bridge runs ----
static void mavChatReply()
{
    if (!rsStage) return;
    char line[48];
    switch (rsStage)
    {
    case 1: snprintf(line, sizeof(line), "RX Update 31 bridge %s %lu", mavActive ? "RUNNING" : (mavOn() ? "on,wait" : "OFF"), (unsigned long)mavBaud()); break;
    case 2: snprintf(line, sizeof(line), "from FC %lu B %lu frames", (unsigned long)mavFromFc, (unsigned long)mavFcFrames); break;
    case 3: snprintf(line, sizeof(line), "FC id %u/%u RC frames %lu", (unsigned)fcSys, (unsigned)fcComp, (unsigned long)mavRcFrames); break;
    case 4: snprintf(line, sizeof(line), "to FC %lu B, up frames %lu", (unsigned long)mavToFc, (unsigned long)mavFramesUp); break;
    default: snprintf(line, sizeof(line), "params %s %u/%u", pxFailed ? "raw" : (pxActive ? "run" : (pxFinished ? "done" : "idle")), (unsigned)pxNext, (unsigned)(pxCount == 0xFFFF ? 0 : pxCount)); break;
    }
    if (kftChatSubmit(line) == KFT_CHAT_OK) { rsStage++; if (rsStage > 5) rsStage = 0; }
}
static void mavChatServe()
{
    char msg[40];
    while (kftChatTakeIn(msg, sizeof(msg))) { if (!strcmp(msg, "?mav")) rsStage = 1; }
    kftChatTakeEvent();
    mavChatReply();
}

static void mavCommand(const char *arg, const char *arg2)
{
    if (!arg)
    {
        pr("KFT firmware: Update 31\r\n");
        pr("MAVLink bridge: %s, baud %lu, now %s\r\n", mavOn() ? "ON (saved)" : "OFF", (unsigned long)mavBaud(), mavActive ? "RUNNING" : (mavPending ? "starting after the 6 s window" : "not running (console mode)"));
        pr("  from flight controller %lu bytes, frames sent to the radio %lu, dropped: urgent %lu, parameters %lu, replaced stream frames %lu, written to flight controller %lu bytes\r\n",
           (unsigned long)mavFromFc, (unsigned long)mavFramesUp, (unsigned long)mavDropA, (unsigned long)mavDropB, (unsigned long)mavDropC, (unsigned long)mavToFc);
        pr("  flight controller id %u/%u, RC_CHANNELS frames %lu, parameter download: %s (next %u of %u)\r\n", (unsigned)fcSys, (unsigned)fcComp, (unsigned long)mavRcFrames,
           pxFailed ? "paced mode failed -> flight controller sends the list itself" : (pxActive ? "running" : (pxFinished ? "finished" : "idle")), (unsigned)pxNext, (unsigned)(pxCount == 0xFFFF ? 0 : pxCount));
        pr("  link %s. Usage: mav sniff [baud] | mav on | mav off | mav baud 4800|9600|19200|38400|57600|115200|230400|460800  (saved to flash, then the board reboots)\r\n", connectionState == connected ? "CONNECTED" : "not connected");
    }
    else if (!strcmp(arg, "sniff"))
    {
        if (mavActive) pr("the bridge is running: the console is off. Use  mav rx  on the transmitter console instead.\r\n");
        else sniffStart(arg2 ? (uint32_t)strtoul(arg2, nullptr, 10) : mavBaud());
    }
    else if (!strcmp(arg, "on") || !strcmp(arg, "off"))
    {
        bool on = !strcmp(arg, "on");
        config.SetKftMav((config.GetKftMav() & 0x0E) | (on ? 1 : 0));
        mavPending = false;
        rebootAtMs = millis() + 1500;
        pr("MAVLink bridge %s. Saved. Rebooting in about 2 s...\r\n", on ? "ON: after the reboot the console stays open for 6 s, then this UART carries MAVLink only (type  mav off  inside that window to undo)" : "OFF: normal console");
    }
    else if (!strcmp(arg, "baud") && arg2)
    {
        int idx = -1; unsigned long b = strtoul(arg2, nullptr, 10);
        for (int i = 0; i < 8; i++) if (MAV_BAUDS[i] == b) idx = i;
        if (idx < 0) pr("baud must be 4800, 9600, 19200, 38400, 57600, 115200, 230400 or 460800\r\n");
        else { config.SetKftMav((uint8_t)((config.GetKftMav() & 1) | (idx << 1))); rebootAtMs = millis() + 1500; pr("MAVLink baud %lu saved (set SERIALx_BAUD on the flight controller to match: 4, 9, 19, 38, 57, 115, 230 or 460). Rebooting...\r\n", b); }
    }
    else pr("usage: mav | mav sniff [baud] | mav on | mav off | mav baud <4800|9600|19200|38400|57600|115200|230400|460800>\r\n");
}

static void handleCmd(char *s)
{
    char *cmd = strtok(s, " \r\n");
    char *arg = strtok(nullptr, " \r\n");
    if (!cmd) return;
    if (!strcmp(cmd, "help") || !strcmp(cmd, "?")) printHelp();
    else if (!strcmp(cmd, "status")) printStatus();
    else if (!strcmp(cmd, "stream"))
    {
        streamOn = arg && (!strcmp(arg, "on") || !strcmp(arg, "raw"));
        streamRaw = arg && !strcmp(arg, "raw");
        if (!streamOn) pr("stream off\r\n");
        else if (streamRaw) pr("stream RAW: all 16 channels 5 times a second (any key stops)\r\n");
        else pr("stream on: a line is printed ONLY when a channel changes. Nothing printed = nothing moved. Any key stops.\r\n");
    }
    else if (!strcmp(cmd, "events")) { eventsOn = !(arg && !strcmp(arg, "off")); pr("events %s\r\n", eventsOn ? "on" : "off"); }
    else if (!strcmp(cmd, "cw")) { pr("transmitting a test carrier at 2440 MHz for 30 s (ELRS paused)...\r\n"); kftRfCw(30000); pr("carrier off. type reboot to return to normal operation\r\n"); }
    else if (!strcmp(cmd, "rssi")) { static char rb2[300]; kftRfRssi(rb2, sizeof(rb2)); pr("%s", rb2); }
    else if (!strcmp(cmd, "rf")) { static char rb[900]; kftRfReport(rb, sizeof(rb)); pr("%s", rb); }
    else if (!strcmp(cmd, "rfscan")) rfScan();
    else if (!strcmp(cmd, "boot")) { const char *t = kftBootLogText(); size_t l = strlen(t); for (size_t i = 0; i < l; i += 400) pr("%.400s", t + i); }
    else if (!strcmp(cmd, "bind")) { pr("entering binding mode - start binding on the transmitter\r\n"); EnterBindingModeSafely(); }
    else if (!strcmp(cmd, "reboot")) { pr("rebooting\r\n"); for (int i = 0; i < 40; i++) { kftUartPoll(); delay(5); } NVIC_SystemReset(); }
    else if (!strcmp(cmd, "proto"))
    {
        if (!arg) { pr("serial output: %s\r\n   proto crsf    CRSF (default, 420000 baud)\r\n   proto sbus    standard INVERTED SBUS on PA2 - connect straight to the flight controller SBUS pin, no inverter\r\n   proto sbus-n  SBUS without inversion (plain UART level, for a logic analyser / FC with its own inversion setting)\r\n", protoName()); }
        else if (!strcmp(arg, "crsf") || !strcmp(arg, "sbus") || !strcmp(arg, "sbus-n"))
        {
            config.SetSerialProtocol(!strcmp(arg, "sbus") ? PROTOCOL_SBUS : (!strcmp(arg, "sbus-n") ? PROTOCOL_INVERTED_SBUS : PROTOCOL_CRSF));
            rebootAtMs = millis() + 1500;     // the main loop writes the setting to flash first, then we reboot
            pr("serial output set to %s. Saving and rebooting in about 2 s...\r\n", !strcmp(arg, "sbus") ? "SBUS (standard inverted, 100000 baud 8E2, PA2 / H2 pin 3, no inverter needed)" : (!strcmp(arg, "sbus-n") ? "SBUS NON-inverted (UART level, PA2)" : "CRSF"));
        }
        else pr("usage: proto [crsf|sbus|sbus-n]\r\n");
    }
    else if (!strcmp(cmd, "sbus"))
    {
        if (config.GetSerialProtocol() != PROTOCOL_SBUS) pr("SBUS is not selected (now: %s). Type  proto sbus  (standard inverted) to select it.\r\n", protoName());
        else if (arg && !strcmp(arg, "map")) { char *a2 = strtok(nullptr, " \r\n"); bool on = !(a2 && !strcmp(a2, "off")); kftSbusSetMap(on); pr("sbus scaling %s\r\n", on ? "ON: low/mid/high = PWM 1051 / 1551 / 1951 as ArduPilot reads it" : "OFF: raw values"); }
        else if (arg && !strcmp(arg, "sticks")) { char *a2 = strtok(nullptr, " \r\n"); bool hold = a2 && !strcmp(a2, "hold"); kftSbusSetSticksHold(hold); pr("SBUS CH1-4 %s\r\n", hold ? "FROZEN at mid 1551 (test: if Mission Planner is calm now, the wandering comes from the transmitter sticks)" : "live again"); }
        else if (arg && !strcmp(arg, "selftest")) { static char stb[1300]; kftSbusSelfTest(stb, sizeof(stb)); prBig(stb); }
        else if (arg && !strcmp(arg, "test")) { char *a2 = strtok(nullptr, " \r\n"); bool on = a2 && !strcmp(a2, "on"); kftSbusSetTest(on); pr("sbus test pattern %s\r\n", on ? "ON: all 16 channels fixed at mid 1551, the transmitter is ignored. If Mission Planner STILL moves, the cause is the flight controller side (protocol detection / ground / wiring), not the radio data" : "off: live channels again"); }
        else if (arg && !strcmp(arg, "watch")) { char *a2 = strtok(nullptr, " \r\n"); bool on = a2 && !strcmp(a2, "on"); kftSbusSetWatch(on); pr("sbus watch %s\r\n", on ? "ON: a line is printed whenever an SBUS output channel really changes" : "off"); }
        else { static char sb[1100]; kftSbusReport(sb, sizeof(sb)); prBig(sb); }
    }
    else if (!strcmp(cmd, "mav")) mavCommand(arg, strtok(nullptr, " \r\n"));
    else if (!strcmp(cmd, "chat")) { /* handled in handleLine */ }
    else pr("unknown command, type help  (to chat with the transmitter: type  chat  then your text, or  say <text>)\r\n");
}

static bool chatMode = false;

static void chatSend(const char *text)
{
    int r = kftChatSubmit(text);
    if (r == KFT_CHAT_OK) pr("  [sending to TX ...]\r\n");
    else if (r == KFT_CHAT_NOLINK) pr("  [not sent: link is not CONNECTED]\r\n");
    else if (r == KFT_CHAT_BUSY) pr("  [not sent: previous message is still on its way, wait a moment]\r\n");
    else pr("  [nothing to send]\r\n");
}

static void handleLine(char *s)
{
    char raw[48];
    strncpy(raw, s, sizeof(raw) - 1); raw[sizeof(raw) - 1] = 0;
    if (chatMode)
    {
        if (!strcmp(raw, "chat off")) { chatMode = false; pr("chat mode off (commands again)\r\n"); return; }
        if (raw[0] == '/')
        {
            if (!strcmp(raw, "/exit") || !strcmp(raw, "/q") || !strcmp(raw, "/chat off")) { chatMode = false; pr("chat mode off (commands again)\r\n"); return; }
            handleCmd(raw + 1);
            return;
        }
        chatSend(raw);
        return;
    }
    if (!strncmp(raw, "say ", 4)) { chatSend(raw + 4); return; }
    if (!strcmp(raw, "chat") || !strcmp(raw, "chat on"))
    {
        chatMode = true;
        pr("CHAT MODE with the transmitter: type a message + Enter (max %d characters). /exit leaves, /status etc. run commands.\r\n", KFT_CHAT_MAX);
        return;
    }
    if (!strcmp(raw, "chat off")) { chatMode = false; pr("chat mode off\r\n"); return; }
    handleCmd(s);
}

static void chatPoll()
{
    char msg[KFT_CHAT_MAX + 1];
    while (kftChatTakeIn(msg, sizeof(msg)))
    {
        if (!strcmp(msg, "?mav")) { rsStage = 1; continue; }                 // transmitter asks for the bridge status: answered below, not printed
        pr("\r\n[%lus] TX> %s\r\n> ", (unsigned long)(millis() / 1000), msg);
        if (linePos) kftUartQueue(line, linePos);
    }
    mavChatReply();
    int e = kftChatTakeEvent();
    if (e == KFT_CHATEV_DELIVERED) pr("\r\n  [delivered to TX]\r\n> ");
    else if (e == KFT_CHATEV_FAILED) pr("\r\n  [NOT delivered: no answer from TX in 20 s]\r\n> ");
}

void kftRxCliReady()
{
    kftUartBegin("RX");
    kftBootLogf("RX ready: %s, bound=%s, UID %02X:%02X:%02X:%02X:%02X:%02X\r\n",
                protoName(), config.GetIsBound() ? "yes" : "no", UID[0], UID[1], UID[2], UID[3], UID[4], UID[5]);
    if (config.GetSerialProtocol() == PROTOCOL_SBUS || config.GetSerialProtocol() == PROTOCOL_INVERTED_SBUS)
    {
        if (config.GetSerialProtocol() == PROTOCOL_SBUS)
            kftBootLogf("flight-controller serial: STANDARD INVERTED SBUS, 100000 baud 8E2, on H2 pin3 = PA2, 3.3 V, generated by TIM2+DMA - no external inverter needed\r\n");
        else
            kftBootLogf("flight-controller serial: SBUS NON-inverted (UART level), 100000 baud 8E2, on H2 pin3 = PA2\r\n");
    }
    else
        kftBootLogf("flight-controller serial: H2 pin3 = PA2 (RX board TX), pin2 = PA3 (RX board RX), 420000 baud for CRSF\r\n");
    if (mavOn())
    {
        kftBootLogf("MAVLink bridge is ON (baud %lu): this console closes in 6 s and the UART carries MAVLink. To keep the console type:  mav off\r\n", (unsigned long)mavBaud());
        mavPending = true;
        mavWindowEnd = millis() + 6000;
    }
    kftBootLogf("type help (press Enter first)\r\n> ");
}

// glitch-free copy of the received channels (median of 3 samples taken 5 ms apart) for the console views
static uint16_t chF[16];
static void deglitchUpdate(uint32_t now)
{
    static uint32_t next = 0;
    static uint16_t h[16][3];
    static uint8_t cnt = 0;
    if (now < next) return;
    next = now + 5;
    for (int i = 0; i < 16; i++)
    {
        h[i][2] = h[i][1]; h[i][1] = h[i][0]; h[i][0] = (uint16_t)ChannelData[i];
        uint16_t a = h[i][0], b = h[i][1], c = h[i][2];
        chF[i] = (cnt < 2) ? a : ((a > b) ? ((b > c) ? b : ((a > c) ? c : a)) : ((a > c) ? a : ((b > c) ? c : b)));
    }
    if (cnt < 2) cnt++;
}

void kftRxCliPoll()
{
    kftRadioPoll();
    if (rebootAtMs && (int32_t)(millis() - rebootAtMs) >= 0 && !config.IsModified())
    {
        for (int i = 0; i < 40; i++) { kftUartPoll(); delay(5); }
        NVIC_SystemReset();
    }
    if (mavPending && (int32_t)(millis() - mavWindowEnd) >= 0) mavStart();
    if (mavActive) { mavPoll(); return; }
    if (sniffWait && (int32_t)(millis() - sniffWaitEnd) >= 0) sniffBegin();
    if (sniffOn) { sniffPoll(); return; }
    if (!mavOn())      // bridge off: throw away any MAVLink bytes the transmitter sent to this receiver
    {
        uint8_t d[32];
        while (mavlinkOutputBuffer.size()) { mavlinkOutputBuffer.lock(); uint16_t n = mavlinkOutputBuffer.size(); if (n > sizeof(d)) n = sizeof(d); mavlinkOutputBuffer.popBytes(d, n); mavlinkOutputBuffer.unlock(); }
    }
    chatPoll();
    int c;
    while ((c = kftUartRead()) >= 0)
    {
        if (mavPending) mavWinBytes++;
        kftUartNoteInput();
        if (streamOn)   // any key stops the live stream
        {
            streamOn = false; linePos = 0;
            pr("\r\nstream off (key pressed)\r\n> ");
            continue;
        }
        if (c == '\r' || c == '\n')
        {
            kftUartQueue("\r\n", 2);
            if (linePos > 0) { line[linePos] = 0; linePos = 0; handleLine(line); }
            pr("> ");
        }
        else if (c == 8 || c == 127) { if (linePos > 0) { linePos--; kftUartQueue("\b \b", 3); } }
        else if (linePos < sizeof(line) - 1 && c >= 32 && c < 127) { line[linePos++] = (char)c; char ch = (char)c; kftUartQueue(&ch, 1); }
    }

    deglitchUpdate(millis());
    if (config.GetSerialProtocol() == PROTOCOL_SBUS)
    {
        int sc, so, sn;
        while (kftSbusPollChange(&sc, &so, &sn))
        {
            if (so < 0) pr("SBUS CH%d UNSTABLE: changes by itself >5 times in 2 s - lines muted until it is quiet (floating transmitter stick?)\r\n", sc);
            else pr("SBUS EVENT CH%d  %d -> %d us\r\n", sc, so, sn);
        }
    }
    {
        static uint16_t last[16];
        static uint32_t lastT[16];
        static bool haveBase = false;
        static uint32_t connAt = 0;
        if (!eventsOn || streamOn || connectionState != connected) haveBase = false;           // re-learn the starting values after every (re)connect
        else
        {
            uint32_t tnow = millis();
            if (!haveBase) { connAt = tnow; haveBase = true; }
            if (tnow - connAt < 3000)                                              // first 3 s: channels are still arriving, learn silently
                for (int i = 0; i < 16; i++) { last[i] = CRSF_to_US(chF[i]); lastT[i] = tnow; }
            // switches / buttons (CH5..CH16) always; the four stick channels (CH1..CH4) only while chat is on,
            // at most one line per channel every 400 ms so a moving stick does not flood the screen
            for (int i = chatMode ? 0 : 4; i < 16; i++)
            {
                uint16_t v = CRSF_to_US(chF[i]);
                int d = (int)v - (int)last[i];
                if (last[i] <= 900) { last[i] = v; lastT[i] = tnow; continue; }          // channel had not been received yet (881): learn silently
                if ((d >= 60 || d <= -60) && (i >= 4 || (tnow - lastT[i]) >= 400))
                {
                    pr("RX EVENT CH%d  %u -> %u us\r\n", i + 1, (unsigned)last[i], (unsigned)v);
                    last[i] = v; lastT[i] = tnow;
                }
            }
        }
    }

    static uint32_t nextStream = 0;
    uint32_t now = millis();
    if (streamOn && streamRaw && now >= nextStream)
    {
        nextStream = now + 200;
        pr("[%lus] %s LQ %u%% RSSI %d |", (unsigned long)(now / 1000), (connectionState == connected) ? "LINK" : "no-link",
           (unsigned)CRSF::LinkStatistics.uplink_Link_quality, rssiDbm());
        for (int i = 0; i < 16; i++) pr(" %u", (unsigned)CRSF_to_US(ChannelData[i]));
        pr("\r\n");
    }
    else if (streamOn && !streamRaw)
    {
        static uint16_t lastP[16];
        static uint32_t lastT[16], winT[16], quietT[16];
        static int8_t lastDir[16];
        static uint8_t rev[16];
        static bool mute[16], baseOk = false, lastConn = false;
        bool conn = (connectionState == connected);
        if (conn != lastConn) { lastConn = conn; pr("LINK %s\r\n", conn ? "CONNECTED" : "LOST (no link)"); baseOk = false; }
        if (!conn) baseOk = false;
        if (conn && !baseOk) { for (int i = 0; i < 16; i++) { lastP[i] = CRSF_to_US(chF[i]); lastDir[i] = 0; rev[i] = 0; mute[i] = false; } baseOk = true; }
        if (conn)
            for (int i = 0; i < 16; i++)
            {
                uint16_t u = CRSF_to_US(chF[i]);
                int d = (int)u - (int)lastP[i];
                bool big = (d >= 20 || d <= -20);
                if (mute[i]) { if (big) { lastP[i] = u; quietT[i] = now; } else if (now - quietT[i] > 3000) { mute[i] = false; rev[i] = 0; } continue; }
                if (!big || (now - lastT[i]) < 150) continue;
                int8_t dir = d > 0 ? 1 : -1;
                if (now - winT[i] > 2000) { winT[i] = now; rev[i] = 0; }
                if (lastDir[i] != 0 && dir != lastDir[i]) rev[i]++;
                lastDir[i] = dir;
                if (rev[i] >= 4 && i < 4) { pr("CH%-2d %-3s UNSTABLE - jumping by itself (transmitter stick floating?). Muted until quiet.\r\n", i + 1, chName(i)); mute[i] = true; quietT[i] = now; lastP[i] = u; continue; }
                pr("CH%-2d %-3s %4u -> %4u us\r\n", i + 1, chName(i), (unsigned)lastP[i], (unsigned)u);
                lastP[i] = u; lastT[i] = now;
            }
    }
    kftUartPoll();
}

#endif
