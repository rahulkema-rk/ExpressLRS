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
#include "stubborn_sender.h"
#include "KftMavSched.h"

extern "C" volatile uint8_t kft_clock_status;

// ---- board differences (F405 receiver vs H743 receiver V2, Update 33) ----
#if defined(KFT_RX_MAV_ON_H2)
#define MAV_WRITE(p, n) kftMavPortWrite((const uint8_t *)(p), (n))    // H2 pins 3/2 (PA2/PA3), console stays alive
#define MAV_READ()      kftMavPortRead()
#define KFT_TARGET_NAME "KFT_RX_H743 (STM32H743VGT6, RX V2)"
#else
#define MAV_WRITE(p, n) kftUartRaw((p), (n))                         // the console UART PA9/PA10 itself
#define MAV_READ()      kftUartRead()
#define KFT_TARGET_NAME "KFT_RX_2400_F405"
#endif
#if !defined(KFT_TXT_SBUS_PIN)
#define KFT_TXT_SBUS_PIN   "H2 pin 3 = PA2"
#define KFT_TXT_CRSF_PINS  "H2 (PA2 = RX board TX -> flight controller RX, PA3 = from FC TX)"
#define KFT_TXT_MAV_PINS   "console UART: PA9 -> FC TELEM RX, PA10 <- FC TELEM TX"
#endif
extern StubbornSender TelemetrySender;      // rx_main.cpp: the radio telemetry sender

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
static bool mavActive = false;
static uint8_t mavOn();

static void printStatus()
{
    uint32_t hz = 1000000UL / ExpressLRS_currAirRate_Modparams->interval;
    uint32_t up = millis() / 1000;
    pr("ELRS 3.5.0-kft  target " KFT_TARGET_NAME "   KFT Update 33b   uptime %lu s\r\n", (unsigned long)up);
    pr("clock : status=%u (1=HSE ok) SYSCLK=%lu Hz\r\n", (unsigned)kft_clock_status, (unsigned long)SystemCoreClock);
    pr("link  : %s%s\r\n", stateName(), InBindingMode ? "   [BINDING MODE]" : "");
    pr("bound : %s   UID %02X:%02X:%02X:%02X:%02X:%02X\r\n", config.GetIsBound() ? "yes" : "no", UID[0], UID[1], UID[2], UID[3], UID[4], UID[5]);
    pr("radio : rate %lu Hz   LQ %u %%   RSSI %d dBm   SNR %d\r\n", (unsigned long)hz, (unsigned)CRSF::LinkStatistics.uplink_Link_quality, rssiDbm(), (int)CRSF::LinkStatistics.uplink_SNR);
    pr("radio rf: rx-irq %lu  bad-crc %lu  accepted %lu  (rx-irq stays 0 = nothing heard at all)\r\n", (unsigned long)kftCnt[KFT_C_IRQ_RX], (unsigned long)kftCnt[KFT_C_BADCRC], (unsigned long)kftCnt[KFT_C_PKT_OK]);
    if (config.GetSerialProtocol() == PROTOCOL_SBUS || config.GetSerialProtocol() == PROTOCOL_INVERTED_SBUS)
        pr("serial: %s on " KFT_TXT_SBUS_PIN " (100000 baud 8E2). Type  sbus  for frame counters\r\n", protoName());
    else
        pr("serial: %s on " KFT_TXT_CRSF_PINS "\r\n", protoName());
#if defined(KFT_RX_MAV_ON_H2)
    pr("mavlink bridge: %s on " KFT_TXT_MAV_PINS "\r\n", mavActive ? "RUNNING" : (mavOn() ? "ON (needs proto sbus)" : "off"));
#endif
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
#if defined(KFT_MCU_H743)
    pr("RF1: RX_EN PB8=%d TX_EN PB9=%d BUSY PE0=%d\r\n", (int)digitalRead(GPIO_PIN_RX_ENABLE), (int)digitalRead(GPIO_PIN_TX_ENABLE), KFT_BUSY_LEVEL());
    pr("%s", "reading: RSSI around -100 and no flags = nothing received; max above about -80 = energy from the TX is arriving;\r\n"
             "flags set but DIO1 never high = DIO1 track (RF1: PB5) problem; no energy at all = RX_EN track/antenna/TX side.\r\n");
#else
    pr("RX_EN PB8=%d TX_EN PB9=%d BUSY(not used)=%d\r\n", (int)digitalRead(GPIO_PIN_RX_ENABLE), (int)digitalRead(GPIO_PIN_TX_ENABLE), KFT_BUSY_LEVEL());
    pr("%s", "reading: RSSI around -100 and no flags = nothing received; max above about -80 = energy from the TX is arriving;\r\n"
             "flags set but DIO1 never high = DIO1 wire (PC15) problem; no energy at all = RX_EN wire/antenna/TX side.\r\n");
#endif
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
    pr("%s", "  radio [diversity|gemini]  two-module receive mode (default diversity)\r\n");
    pr("%s", "  cw [1|2]       30 s test carrier at 2440 MHz from RF module 1 (default) or 2 (then reboot)\r\n");
    pr("%s", "  rssi [1|2]     listen on 2440 MHz with RF module 1 or 2 and print signal strength (then reboot)\r\n");
    pr("%s", "  rf             E28 radio self-test result + live BUSY/DIO1/TX_EN/RX_EN levels\r\n");
    pr("%s", "  rfscan         listen 3 s: radio energy (RSSI) and raw interrupt flags, bypassing DIO1\r\n");
    pr("%s", "  boot           show the start-up messages again\r\n");
    pr("%s", "  bind           enter binding mode (same as 3 quick power cycles)\r\n");
#if defined(KFT_RX_MAV_ON_H2)
    pr("%s", "  mav [on|off|baud N|sniff]  MAVLink bridge: FC TELEM port on H2 pins 2/3 <-> radio <-> transmitter USB-C COM port (console stays on)\r\n");
#else
    pr("%s", "  mav [on|off|baud N]  MAVLink bridge: flight-controller TELEM port <-> radio <-> transmitter USB-C COM port (uses THIS console UART, console is off while it runs)\r\n");
#endif
    pr("%s", "  reboot         reset the MCU\r\n");
}


// =====================================================================================================
//  MAVLink bridge (flight-controller TELEM port <-> radio link <-> transmitter USB-C COM port)
//   FC TELEM TX -> RX console header PA10, FC TELEM RX <- PA9, GND.  While the bridge runs the console is OFF
//   (a console line inside the MAVLink stream would corrupt it).  Every boot the console stays open for 6 s:
//   type  mav off  in that window to get the console back for good.
//
//   Update 32: see KftMavSched.h.  RC channels and parameters travel as compact items (rebuilt into normal MAVLink frames
//   by the transmitter), RC_CHANNELS gets its own lane, the parameter download keeps 3 requests in flight.
//   (The text below describes the queues that still exist.)
//   The radio carries only about 600 bytes per second, the flight controller can send 5000+, so frames are sorted:
//     A  urgent    heartbeat (1/s), command acks, status texts, mission items   -> small queue, sent first
//     B  parameters (PARAM_VALUE)                                               -> 44 KB queue, nothing is dropped,
//                                                                                  the whole list is delivered at link speed
//     C  telemetry streams (attitude, RC channels, GPS ...)                    -> only the newest frame of each message
//                                                                                  type, at most every 250..1000 ms
//   Whole frames only, so the stream never breaks in the middle of a message.
// =====================================================================================================
static const uint32_t MAV_BAUDS[8] = {57600, 115200, 230400, 460800, 9600, 19200, 38400, 4800};
static bool mavPending = false;
static uint32_t mavWindowEnd = 0, mavWinBytes = 0;
static uint32_t mavFcFrames = 0, mavFromFc = 0, mavToFc = 0, mavFramesUp = 0, mavLastDown = 0;
static uint8_t rsStage = 0;
static void mavChatReply();
static uint8_t mavFrame[300];
static uint16_t mavFrameLen = 0, mavFrameNeed = 0;
static uint8_t mavOn() { return config.GetKftMav() & 1; }
static uint32_t mavBaud() { return MAV_BAUDS[(config.GetKftMav() >> 1) & 7]; }

static kftsched::Sched S;        // queues, RC lane, compact items, parameter pacer (all zero at start)
static uint32_t mavLastStreamReq = 0;
static uint32_t mavMsgId(const uint8_t *f) { return kftsched::msgId(f); }
static void mavConfigure(bool legacy) { S.legacy = legacy; S.px.configure(legacy); S.reset(); S.px.active = false; }


// ---- frames this receiver sends to the flight controller itself ---------------------------------------------
static uint16_t x25(uint16_t crc, uint8_t b) { uint8_t t = b ^ (uint8_t)(crc & 0xFF); t ^= (uint8_t)(t << 4); return (uint16_t)((crc >> 8) ^ ((uint16_t)t << 8) ^ ((uint16_t)t << 3) ^ (t >> 4)); }
static uint8_t mavSeqOut = 0;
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
    MAV_WRITE(f, 8 + len);
    mavToFc += 8 + len;
}
static void mavReqStream(uint8_t stream, uint16_t hz)                  // REQUEST_DATA_STREAM (66)
{
    uint8_t pl[6] = { (uint8_t)(hz & 0xFF), (uint8_t)(hz >> 8), S.sys, S.comp, stream, 1 };
    mavToFcFrame(66, pl, 6, 148);
}
static void mavReqParamIdx(uint16_t idx)                               // PARAM_REQUEST_READ (20) by index
{
    uint8_t pl[20] = { (uint8_t)(idx & 0xFF), (uint8_t)(idx >> 8), S.sys, S.comp };
    memset(pl + 4, 0, 16);
    mavToFcFrame(20, pl, 20, 214);
}

// Paced parameter download (KftMavSched.h, Pacer): Mission Planner asks for the whole list (PARAM_REQUEST_LIST); the receiver asks the
// flight controller for the parameters by index, 3 requests in flight, only as fast as the radio can carry them.
static void pxStart() { S.px.start(millis()); }
static void pxTick()
{
    uint32_t now = millis();
    uint16_t idx;
    for (int k = 0; k < 4; k++)
    {
        kftsched::Pacer::Act a = S.px.tick(now, connectionState == connected, S.qb.count, &idx);
        if (a == kftsched::Pacer::A_REQ) mavReqParamIdx(idx);
        else if (a == kftsched::Pacer::A_LIST)       // the flight controller does not answer single requests: it sends the whole list itself
        {
            uint8_t pl[2] = { S.sys, S.comp };
            mavToFcFrame(21, pl, 2, 159);
            break;
        }
        else break;
    }
}
// make sure the flight controller streams RC_CHANNELS (Mission Planner Radio Calibration) even if the request of
// Mission Planner was lost on the way.  A real request, the same one a ground station sends.
static void mavAutoStreams()
{
    if (!S.sys || connectionState != connected) return;
    uint32_t now = millis();
    bool rcSilent = (S.lastRcMs == 0) || (now - S.lastRcMs > 4000);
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
    S.fromFc(f, n, millis());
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

// Move the next pieces (urgent frames, compact items, parameters, stream frames) into the radio telemetry FIFO.
// Update 32: when the radio sender is idle and the FIFO empty, a short chunk (about 40 bytes) is composed right now, so the newest RC
// values go out instead of values that waited behind 70 bytes.  Legacy (Update 31) keeps the FIFO filled to 70 bytes.
static void mavSchedule()
{
    if (connectionState != connected) { S.reset(); S.px.active = false; S.lastRcMs = 0; mavLastStreamReq = 0; return; }
    uint32_t now = millis();
    uint8_t tmp[300];
    if (!S.legacy && (TelemetrySender.IsActive() || mavlinkInputBuffer.size() != 0)) return;
    uint32_t target = S.legacy ? 70 : 40;
    while (mavlinkInputBuffer.size() < target)
    {
        uint16_t n = S.next(now, tmp);
        if (!n) break;
        mavlinkInputBuffer.atomicPushBytes(tmp, n);
        mavFramesUp++;
    }
}

static void mavStart()
{
    mavConfigure(false);
#if defined(KFT_RX_MAV_ON_H2)
    mavPending = false;
    if (config.GetSerialProtocol() != PROTOCOL_SBUS && config.GetSerialProtocol() != PROTOCOL_INVERTED_SBUS)
    {
        pr("\r\nMAVLink bridge NOT started: H2 pins 2/3 are used by %s. Type  proto sbus  (SBUS then goes to H2 pin 1) to free them.\r\n> ", protoName());
        return;
    }
    kftMavPortBegin(mavBaud());
    mavActive = true;
    pr("\r\nMAVLink bridge RUNNING at %lu baud on " KFT_TXT_MAV_PINS ". This console stays on.\r\n> ", (unsigned long)mavBaud());
    return;
#endif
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
    if (id == 21 && S.sys && !S.px.failed) { pxStart(); return; }
    MAV_WRITE(upF, upLen);
    mavToFc += upLen;
}
static void upByte(uint8_t b)
{
    if (upLen == 0)
    {
        if (b == 0xFD || b == 0xFE) { upF[0] = b; upLen = 1; upNeed = 0; upLastMs = millis(); }
        else { MAV_WRITE(&b, 1); mavToFc++; }
        return;
    }
    upF[upLen++] = b; upLastMs = millis();
    if (upLen == 2) upNeed = (upF[0] == 0xFD) ? (uint16_t)(12 + upF[1]) : (uint16_t)(8 + upF[1]);
    else if (upLen == 3 && upF[0] == 0xFD && (upF[2] & 1)) upNeed += 13;
    if (upNeed && upLen >= upNeed) { upComplete(); upLen = 0; }
    else if (upLen >= sizeof(upF)) { MAV_WRITE(upF, upLen); mavToFc += upLen; upLen = 0; }
}

static void mavChatServe();
static void mavPoll()
{
    int c;
    uint16_t guard = 0;
    while ((c = MAV_READ()) >= 0 && guard++ < 400) mavFeed((uint8_t)c);
    mavSchedule();
    pxTick();
    mavAutoStreams();
#if !defined(KFT_RX_MAV_ON_H2)
    mavChatServe();          // (H743: the console keeps running, chatPoll() answers the transmitter instead)
#endif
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
    if (upLen && millis() - upLastMs > 500) { MAV_WRITE(upF, upLen); mavToFc += upLen; upLen = 0; }   // half frame that never finished
#if defined(KFT_RX_MAV_ON_H2)
    kftMavPortPoll();
#endif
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
#if defined(KFT_RX_MAV_ON_H2)
    if (config.GetSerialProtocol() != PROTOCOL_SBUS && config.GetSerialProtocol() != PROTOCOL_INVERTED_SBUS)
    { pr("sniff needs H2 pins 2/3 free: type  proto sbus  first (now %s)\r\n", protoName()); return; }
    pr("Sniff: listening 10 s on H2 pin 2 (PA3, from the flight-controller TELEM TX) at %lu baud. The console stays on; the result follows.\r\n", (unsigned long)baud);
    sniffBaud = baud; sniffWait = true; sniffWaitEnd = millis();
    return;
#endif
    pr("Sniff starts in 10 s, then listens 10 s on PA10 at %lu baud (the console is silent while it listens; the result is printed on PA9 afterwards).\r\n"
       "  NOW: remove the USB-TTL converter wire that goes to PA10 (keep the converter wire from PA9 and GND), and connect the flight controller TELEM TX to PA10. Flight controller powered and booted.\r\n", (unsigned long)baud);
    sniffBaud = baud; sniffWait = true; sniffWaitEnd = millis() + 10000;
}
static void sniffBegin()
{
    sniffWait = false;
    for (int i = 0; i < 40; i++) { kftUartPoll(); delay(3); }
    sniffBytes = sniffStarts = sniffFrames = sniffHb = sniffHbOk = 0; sniffLen = 0; sniffSys = sniffComp = sniffType = 0;
#if defined(KFT_RX_MAV_ON_H2)
    kftMavPortBegin(sniffBaud);
#else
    kftUartMute(true);
    kftUartSetBaud(sniffBaud);
#endif
    sniffOn = true; sniffEnd = millis() + 10000;
}
static void sniffPoll()
{
    int c; uint16_t g = 0;
    while ((c = MAV_READ()) >= 0 && g++ < 400) sniffByte((uint8_t)c);
    if ((int32_t)(millis() - sniffEnd) < 0) return;
    sniffOn = false;
#if defined(KFT_RX_MAV_ON_H2)
    kftMavPortEnd();
#else
    kftUartSetBaud(115200);
    kftUartMute(false);
#endif
    pr("\r\nSNIFF RESULT: %lu bytes, %lu frame starts, %lu complete MAVLink frames, %lu heartbeats (%lu with a correct CRC)\r\n",
       (unsigned long)sniffBytes, (unsigned long)sniffStarts, (unsigned long)sniffFrames, (unsigned long)sniffHb, (unsigned long)sniffHbOk);
    if (sniffHbOk) pr("  PASS: the flight controller talks MAVLink to this receiver: system id %u, component %u, vehicle type %u. The wires and the baud are right.\r\n", (unsigned)sniffSys, (unsigned)sniffComp, (unsigned)sniffType);
#if defined(KFT_RX_MAV_ON_H2)
    else if (sniffBytes == 0) pr("  FAIL: not a single byte arrived on H2 pin 2 (PA3). Causes in order: (1) flight controller not powered / not yet booted (wait 20 s and repeat), (2) TX and RX not crossed (FC TELEM TX must go to H2 pin 2, FC TELEM RX to H2 pin 3), (3) the flight controller port is not MAVLink: SERIALx_PROTOCOL must be 2, (4) no common GND (H2 pin 4).\r\n");
#endif
#if !defined(KFT_RX_MAV_ON_H2)
    else if (sniffBytes == 0) pr("  FAIL: not a single byte arrived on PA10. Causes in order: (1) flight controller not powered / not yet booted (wait 20 s and repeat), (2) TX and RX wires not crossed (FC TELEM TX must go to receiver PA10, FC TELEM RX to PA9), (3) a USB-TTL converter is still connected to PA10, (4) the flight controller port is not MAVLink: SERIALx_PROTOCOL must be 2, (5) no common GND.\r\n");
#endif
    else pr("  FAIL: bytes arrive but no valid MAVLink heartbeat. Most likely the baud is different: SERIALx_BAUD 57 = 57600 (receiver default). Try  mav sniff 115200  (and SERIALx_BAUD 115), or another value.\r\n");
}

// ---- remote status: the transmitter console asks  mav rx  and the receiver answers with short chat lines, even while the bridge runs ----
static void mavChatReply()
{
    if (!rsStage) return;
    char line[48];
    switch (rsStage)
    {
    case 1: snprintf(line, sizeof(line), "RX U33b bridge %s %lu", mavActive ? "RUNNING" : (mavOn() ? "on,wait" : "OFF"), (unsigned long)mavBaud()); break;
    case 2: snprintf(line, sizeof(line), "from FC %lu B %lu frames", (unsigned long)mavFromFc, (unsigned long)mavFcFrames); break;
    case 3: snprintf(line, sizeof(line), "FC id %u/%u RC frames %lu", (unsigned)S.sys, (unsigned)S.comp, (unsigned long)S.rcFrames); break;
    case 4: snprintf(line, sizeof(line), "to FC %lu B, up frames %lu", (unsigned long)mavToFc, (unsigned long)mavFramesUp); break;
    case 5: snprintf(line, sizeof(line), "params %s %u/%u", S.px.failed ? "raw" : (S.px.active ? "run" : (S.px.finished ? "done" : "idle")), (unsigned)S.px.next, (unsigned)(S.px.count == 0xFFFF ? 0 : S.px.count)); break;
    default: snprintf(line, sizeof(line), "%s R%lu P%lu S%lu", S.legacy ? "legacy" : "compact", (unsigned long)S.nRcItems, (unsigned long)S.nPrmItems, (unsigned long)(S.savedBytes / 1000)); break;
    }
    if (kftChatSubmit(line) == KFT_CHAT_OK) { rsStage++; if (rsStage > 6) rsStage = 0; }
}
static void mavChatServe()
{
    char msg[40];
    while (kftChatTakeIn(msg, sizeof(msg))) { if (!strcmp(msg, "?mav")) rsStage = 1; else if (!strcmp(msg, "?pk0")) mavConfigure(false); else if (!strcmp(msg, "?pk1")) mavConfigure(true); }
    kftChatTakeEvent();
    mavChatReply();
}

static void mavCommand(const char *arg, const char *arg2)
{
    if (!arg)
    {
        pr("KFT firmware: Update 33b (" KFT_TARGET_NAME ")\r\n");
        pr("MAVLink bridge: %s, baud %lu, now %s\r\n", mavOn() ? "ON (saved)" : "OFF", (unsigned long)mavBaud(), mavActive ? "RUNNING" : (mavPending ? "starting after the 6 s window" : "not running (console mode)"));
        pr("  from flight controller %lu bytes, frames sent to the radio %lu, dropped: urgent %lu, parameters %lu, replaced stream frames %lu, written to flight controller %lu bytes\r\n",
           (unsigned long)mavFromFc, (unsigned long)mavFramesUp, (unsigned long)S.dropA, (unsigned long)S.dropB, (unsigned long)S.dropC, (unsigned long)mavToFc);
        pr("  flight controller id %u/%u, RC_CHANNELS frames %lu, parameter download: %s (next %u of %u)\r\n", (unsigned)S.sys, (unsigned)S.comp, (unsigned long)S.rcFrames,
           S.px.failed ? "paced mode failed -> flight controller sends the list itself" : (S.px.active ? "running" : (S.px.finished ? "finished" : "idle")), (unsigned)S.px.next, (unsigned)(S.px.count == 0xFFFF ? 0 : S.px.count));
        pr("  mode %s: RC items %lu, parameter items %lu (saved %lu bytes), raw parameters %lu\r\n", S.legacy ? "LEGACY (Update 31 style)" : "COMPACT", (unsigned long)S.nRcItems, (unsigned long)S.nPrmItems, (unsigned long)S.savedBytes, (unsigned long)S.nPrmRaw);
        pr("  link %s. Usage: mav sniff [baud] | mav on | mav off | mav baud 4800|9600|19200|38400|57600|115200|230400|460800  (saved to flash, then the board reboots)\r\n", connectionState == connected ? "CONNECTED" : "not connected");
    }
    else if (!strcmp(arg, "sniff"))
    {
        if (mavActive) pr("the bridge is running (it owns the flight-controller port). Use  mav rx  on the transmitter console instead.\r\n");
        else sniffStart(arg2 ? (uint32_t)strtoul(arg2, nullptr, 10) : mavBaud());
    }
    else if (!strcmp(arg, "compact")) { bool off = arg2 && !strcmp(arg2, "off"); mavConfigure(off); pr("compact items %s (until the next reboot)\r\n", off ? "OFF: Update 31 style raw frames" : "ON"); }
    else if (!strcmp(arg, "on") || !strcmp(arg, "off"))
    {
        bool on = !strcmp(arg, "on");
        config.SetKftMav((config.GetKftMav() & 0x0E) | (on ? 1 : 0));
        mavPending = false;
        rebootAtMs = millis() + 1500;
#if defined(KFT_RX_MAV_ON_H2)
        pr("MAVLink bridge %s. Saved. Rebooting in about 2 s...\r\n", on ? "ON: after the reboot it runs on " KFT_TXT_MAV_PINS " (needs proto sbus); this console stays on" : "OFF");
#else
        pr("MAVLink bridge %s. Saved. Rebooting in about 2 s...\r\n", on ? "ON: after the reboot the console stays open for 6 s, then this UART carries MAVLink only (type  mav off  inside that window to undo)" : "OFF: normal console");
#endif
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
    else if (!strcmp(cmd, "cw")) { uint8_t r = (arg && arg[0] == '2') ? 2 : 1; pr("transmitting a test carrier at 2440 MHz from RF module %u for 30 s (ELRS paused)...\r\n", (unsigned)r); kftRfCw(30000, r); pr("carrier off. type reboot to return to normal operation\r\n"); }
    else if (!strcmp(cmd, "rssi")) { static char rb2[300]; kftRfRssi(rb2, sizeof(rb2), (arg && arg[0] == '2') ? 2 : 1); pr("%s", rb2); }
    else if (!strcmp(cmd, "rf")) { static char rb[900]; kftRfReport(rb, sizeof(rb)); pr("%s", rb); }
    else if (!strcmp(cmd, "rfscan")) rfScan();
    else if (!strcmp(cmd, "boot")) { const char *t = kftBootLogText(); size_t l = strlen(t); for (size_t i = 0; i < l; i += 400) pr("%.400s", t + i); }
    else if (!strcmp(cmd, "bind")) { pr("entering binding mode - start binding on the transmitter\r\n"); EnterBindingModeSafely(); }
    else if (!strcmp(cmd, "reboot")) { pr("rebooting\r\n"); for (int i = 0; i < 40; i++) { kftUartPoll(); delay(5); } NVIC_SystemReset(); }
    else if (!strcmp(cmd, "proto"))
    {
        if (!arg) { pr("serial output: %s\r\n   proto crsf    CRSF, 420000 baud on " KFT_TXT_CRSF_PINS "\r\n   proto sbus    standard INVERTED SBUS on " KFT_TXT_SBUS_PIN " (default) - connect straight to the flight controller SBUS / RC IN pin, no inverter\r\n   proto sbus-n  SBUS without inversion (plain UART level, for a logic analyser / FC with its own inversion setting)\r\n", protoName()); }
        else if (!strcmp(arg, "crsf") || !strcmp(arg, "sbus") || !strcmp(arg, "sbus-n"))
        {
            config.SetSerialProtocol(!strcmp(arg, "sbus") ? PROTOCOL_SBUS : (!strcmp(arg, "sbus-n") ? PROTOCOL_INVERTED_SBUS : PROTOCOL_CRSF));
            rebootAtMs = millis() + 1500;     // the main loop writes the setting to flash first, then we reboot
            pr("serial output set to %s. Saving and rebooting in about 2 s...\r\n", !strcmp(arg, "sbus") ? "SBUS (standard inverted, 100000 baud 8E2, " KFT_TXT_SBUS_PIN ", no inverter needed)" : (!strcmp(arg, "sbus-n") ? "SBUS NON-inverted (UART level, " KFT_TXT_SBUS_PIN ")" : "CRSF (" KFT_TXT_CRSF_PINS ")"));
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
    else if (!strcmp(cmd, "radio"))
    {
        // two-module receiver: diversity = both modules on the same frequency (best packet wins),
        // gemini = module 2 listens on the second (Gemini) frequency - use with  radio gemini  on the transmitter
        if (!isDualRadio()) pr("radio: single-radio build - only RF module 1 is used\r\n");
        else if (arg && (!strcmp(arg, "diversity") || !strcmp(arg, "gemini")))
        {
            config.SetAntennaMode(!strcmp(arg, "gemini") ? 1 : 0);
            rebootAtMs = millis() + 1500;
            pr("radio mode -> %s. Saving and rebooting in about 2 s...\r\n", arg);
        }
        else pr("radio mode: %s (both RF modules receive)\r\n  usage: radio diversity | gemini\r\n", config.GetAntennaMode() ? "gemini" : "diversity");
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
        if (!strcmp(msg, "?mav")) { rsStage = 1; continue; }
        if (!strcmp(msg, "?pk0")) { mavConfigure(false); continue; }
        if (!strcmp(msg, "?pk1")) { mavConfigure(true); continue; }                 // transmitter asks for the bridge status: answered below, not printed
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
            kftBootLogf("flight-controller serial: STANDARD INVERTED SBUS, 100000 baud 8E2, on " KFT_TXT_SBUS_PIN ", 3.3 V - no external inverter needed\r\n");
        else
            kftBootLogf("flight-controller serial: SBUS NON-inverted (UART level), 100000 baud 8E2, on " KFT_TXT_SBUS_PIN "\r\n");
    }
    else
        kftBootLogf("flight-controller serial: CRSF 420000 baud on " KFT_TXT_CRSF_PINS "\r\n");
#if defined(KFT_RX_MAV_ON_H2)
    if (mavOn())
    {
        kftBootLogf("MAVLink bridge is ON (baud %lu) on " KFT_TXT_MAV_PINS ", starts in 1 s. This console stays on.\r\n", (unsigned long)mavBaud());
        mavPending = true;
        mavWindowEnd = millis() + 1000;
    }
    else kftBootLogf("MAVLink bridge is off (type  mav on  to use " KFT_TXT_MAV_PINS ")\r\n");
    if (false)
#else
    if (mavOn())
#endif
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
#if defined(KFT_RX_MAV_ON_H2)
    if (mavActive) mavPoll();             // own UART on H2: the console below keeps running
#else
    if (mavActive) { mavPoll(); return; }
#endif
    if (sniffWait && (int32_t)(millis() - sniffWaitEnd) >= 0) sniffBegin();
#if defined(KFT_RX_MAV_ON_H2)
    if (sniffOn) sniffPoll();             // own UART on H2: console keeps running
#else
    if (sniffOn) { sniffPoll(); return; }
#endif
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
