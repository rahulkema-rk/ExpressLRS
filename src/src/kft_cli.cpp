#include "KftCli.h"

#if defined(TARGET_TX) && defined(TARGET_ANALOG_HANDSET)

#include <Arduino.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "common.h"
#include "config.h"
#include "POWERMGNT.h"
#include "crsf_protocol.h"
#include "logging.h"

extern "C" volatile uint8_t kft_clock_status;
extern "C" volatile uint32_t kft_hse_measured_hz;

#if defined(USBCON) && defined(USBD_USE_CDC)
#define KFT_HAS_USB_CLI 1
#endif

static bool streamOn = false;
static char line[48];
static uint8_t linePos = 0;

#if defined(KFT_HAS_USB_CLI)

// The core's CDC transmit queue is only 128 bytes, so anything longer than ~127 bytes (e.g. `help`)
// can never be written in one go.  Output is therefore collected in a ring buffer and drained
// from kftCliPoll() as the USB queue empties.  Nothing here ever blocks.
static char txRing[2048];
static uint16_t txHead = 0, txTail = 0;      // head = next write, tail = next read

static inline uint16_t ringUsed() { return (uint16_t)((txHead + sizeof(txRing) - txTail) % sizeof(txRing)); }

static void ringPush(const char *p, int n)
{
    if (n >= (int)(sizeof(txRing) - ringUsed())) return;      // no room: drop the whole message
    for (int i = 0; i < n; i++) { txRing[txHead] = p[i]; txHead = (txHead + 1) % sizeof(txRing); }
}

static void ringFlush()
{
    while (txTail != txHead)
    {
        int avail = SerialUSB.availableForWrite();
        if (avail <= 0) break;
        uint16_t chunk = (txHead > txTail) ? (txHead - txTail) : (sizeof(txRing) - txTail);
        if (chunk > (uint16_t)avail) chunk = (uint16_t)avail;
        size_t w = SerialUSB.write((const uint8_t *)&txRing[txTail], chunk);
        if (w == 0) break;                                    // host not taking data right now
        txTail = (txTail + w) % sizeof(txRing);
    }
}

void kftCliPrint(const char *fmt, ...)
{
    if (!SerialUSB.dtr()) return;                              // nobody listening
    static char buf[1024];                                     // static: keep the stack small
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    if (n > (int)sizeof(buf) - 1) n = sizeof(buf) - 1;
    ringPush(buf, n);
}

void kftCliBegin()
{
    SerialUSB.begin();
    SerialUSB.dtr(false);   // do not require DTR: some terminals (and Windows tools) never raise it
}

bool kftCliStreamEnabled() { return streamOn; }

static const char *stateName()
{
    switch (connectionState)
    {
    case connected: return "CONNECTED";
    case tentative: return "tentative";
    case awaitingModelId: return "awaitingModelId";
    case disconnected: return "NO-LINK (transmitting, waiting for RX)";
    case noCrossfire: return "starting";
    case radioFailed: return "RADIO FAILED (SX1281 not found - check SPI/RF power)";
    case hardwareUndefined: return "hardware undefined";
    default: return "other";
    }
}

static void printRates()
{
    kftCliPrint("idx  rate_Hz  interval_us\r\n");
    for (uint8_t i = 0; i < RATE_MAX; i++)
    {
        expresslrs_mod_settings_s *m = get_elrs_airRateConfig(i);
        kftCliPrint(" %2u  %6lu  %6ld%s\r\n", i, (unsigned long)(1000000L / m->interval), (long)m->interval,
                    (i == config.GetRate()) ? "   <== current" : "");
    }
}

static void printStatus()
{
    uint32_t hz = 1000000UL / ExpressLRS_currAirRate_Modparams->interval;
    kftCliPrint("ELRS %s  target KFT_T12  ver %s\r\n", "3.5.0-kft", (const char *)"3.5.0");
    kftCliPrint("clock: status=%u (1=HSE ok 2=no HSE 3=HSE!=HSE_VALUE) HSE measured=%lu Hz SYSCLK=%lu Hz\r\n",
                (unsigned)kft_clock_status, (unsigned long)kft_hse_measured_hz, (unsigned long)SystemCoreClock);
    kftCliPrint("link : %s\r\n", stateName());
    kftCliPrint("rate : idx %u (%lu Hz)   tlm ratio enum %u   power enum %u (min %u max %u)\r\n",
                config.GetRate(), (unsigned long)hz, config.GetTlm(), config.GetPower(),
                (unsigned)POWERMGNT::getMinPower(), (unsigned)POWERMGNT::getMaxPower());
    kftCliPrint("UID  : %02X:%02X:%02X:%02X:%02X:%02X\r\n", UID[0], UID[1], UID[2], UID[3], UID[4], UID[5]);
    kftCliPrint("armed: %s (CH5)\r\n", CRSF_to_BIT(ChannelData[4]) ? "YES" : "no");
}

static void printHelp()
{
    kftCliPrint("%s", "commands:\r\n");
    kftCliPrint("%s", "  status            clock / link / rate / power / UID\r\n");
    kftCliPrint("%s", "  stream on|off     live stick+switch+button values and link stats (5 Hz)\r\n");
    kftCliPrint("%s", "  rates             list packet rates (index, Hz)\r\n");
    kftCliPrint("%s", "  rate <idx>        set packet rate\r\n");
    kftCliPrint("%s", "  tlm <0-9>         telemetry ratio enum (0=std 1=off 2=1:128 .. 8=1:2 9=disarmed)\r\n");
    kftCliPrint("%s", "  power <idx>       set power level index (see status for min/max enum)\r\n");
    kftCliPrint("%s", "  map                show input -> channel table (cfg)\r\n");
    kftCliPrint("%s", "  map <in> <ch>      send input on channel 1-16.  in = ail ele thr rud e f g h a b c d\r\n");
    kftCliPrint("%s", "  btn <a-d> momentary|toggle   button behaviour (toggle = press flips, stays latched)\r\n");
    kftCliPrint("%s", "  inv <in> on|off    reverse a stick/switch, or invert a button\r\n");
    kftCliPrint("%s", "  cfg save|reset     store / restore the above (survives power-off)\r\n");
    kftCliPrint("%s", "  cal start         begin stick calibration (move BOTH sticks to every extreme, throttle full range)\r\n");
    kftCliPrint("%s", "  cal save          release sticks (centred, throttle low) then save to flash\r\n");
    kftCliPrint("%s", "  cal show|reset    show / erase saved calibration\r\n");
    kftCliPrint("%s", "  bind              enter binding mode\r\n");
    kftCliPrint("%s", "  reboot            reset the MCU\r\n");
}

static void handleLine(char *s)
{
    char *cmd = strtok(s, " \r\n");
    char *arg = strtok(nullptr, " \r\n");
    if (!cmd) return;

    if (!strcmp(cmd, "help") || !strcmp(cmd, "?")) printHelp();
    else if (!strcmp(cmd, "status")) printStatus();
    else if (!strcmp(cmd, "stream")) { streamOn = arg && !strcmp(arg, "on"); kftCliPrint("stream %s\r\n", streamOn ? "on" : "off"); }
    else if (!strcmp(cmd, "rates")) printRates();
    else if (!strcmp(cmd, "rate") && arg)
    {
        int v = atoi(arg);
        if (v >= 0 && v < RATE_MAX) { config.SetRate(v); kftCliPrint("rate -> %d (saving, link will resync, ~1-2 s)\r\n", v); }
        else kftCliPrint("rate index 0..%d\r\n", RATE_MAX - 1);
    }
    else if (!strcmp(cmd, "tlm") && arg)
    {
        int v = atoi(arg);
        if (v >= 0 && v <= 9) { config.SetTlm((expresslrs_tlm_ratio_e)v); kftCliPrint("tlm -> %d\r\n", v); }
        else kftCliPrint("tlm 0..9\r\n");
    }
    else if (!strcmp(cmd, "power") && arg)
    {
        int v = atoi(arg);
        v = constrain(v, (int)POWERMGNT::getMinPower(), (int)POWERMGNT::getMaxPower());
        config.SetPower((PowerLevels_e)v);
        kftCliPrint("power enum -> %d (min %u max %u)\r\n", v, (unsigned)POWERMGNT::getMinPower(), (unsigned)POWERMGNT::getMaxPower());
    }
    else if (!strcmp(cmd, "cal"))
    {
        if (!arg || !strcmp(arg, "show")) kftCalShow();
        else if (!strcmp(arg, "start"))
        {
            if (kftCalStart()) kftCliPrint("CAL MODE: outputs are neutral. Move both gimbals to ALL extremes (full circles), throttle min..max, then RELEASE the sticks (throttle at minimum) and type: cal save\r\n");
            else kftCliPrint("refused: CH5 (arm) is high - disarm first\r\n");
        }
        else if (!strcmp(arg, "save"))
        {
            kftCliPrint("saving... (MCU pauses ~1-2 s)\r\n");
            int r = kftCalSave();
            if (r == 0) { kftCliPrint("calibration saved\r\n"); kftCalShow(); }
            else if (r == 1) kftCliPrint("not in cal mode - type: cal start\r\n");
            else if (r == 2) kftCliPrint("rejected: not enough travel on at least one axis, or centre not released. Type cal start and repeat.\r\n");
            else kftCliPrint("FLASH WRITE ERROR\r\n");
        }
        else if (!strcmp(arg, "reset")) { kftCliPrint(kftCalReset() ? "saved calibration erased - reboot to use defaults\r\n" : "flash error\r\n"); }
        else kftCliPrint("cal start|save|show|reset\r\n");
    }
    else if (!strcmp(cmd, "map"))
    {
        char *a2 = strtok(nullptr, " \r\n");
        if (!arg) kftCfgShow();
        else if (!a2) kftCliPrint("usage: map <in> <ch>   (in = ail ele thr rud e f g h a b c d)\r\n");
        else
        {
            int r = kftCfgSetChannel(arg, atoi(a2));
            if (r == 1) kftCliPrint("unknown input '%s' (ail ele thr rud e f g h a b c d)\r\n", arg);
            else if (r == 2) kftCliPrint("channel must be 1..16\r\n");
            else
            {
                kftCliPrint("%s -> CH%d  (not saved yet: type  cfg save)\r\n", arg, atoi(a2));
                const char *c = kftCfgChannelClash(arg);
                if (c) kftCliPrint("warning: '%s' is on the same channel - the later input in the list wins\r\n", c);
            }
        }
    }
    else if (!strcmp(cmd, "btn"))
    {
        char *a2 = strtok(nullptr, " \r\n");
        int r = (arg && a2) ? kftCfgSetButtonMode(arg, a2) : 3;
        if (r == 0) kftCliPrint("button %s -> %s  (not saved yet: type  cfg save)\r\n", arg, a2);
        else kftCliPrint("usage: btn <a|b|c|d> momentary|toggle\r\n");
    }
    else if (!strcmp(cmd, "inv"))
    {
        char *a2 = strtok(nullptr, " \r\n");
        int r = (arg && a2) ? kftCfgSetInvert(arg, !strcmp(a2, "on")) : 3;
        if (r == 0) kftCliPrint("invert %s = %s  (not saved yet: type  cfg save)\r\n", arg, a2);
        else kftCliPrint("usage: inv <in> on|off\r\n");
    }
    else if (!strcmp(cmd, "cfg"))
    {
        if (!arg || !strcmp(arg, "show")) kftCfgShow();
        else if (!strcmp(arg, "save") || !strcmp(arg, "reset"))
        {
            bool sv = !strcmp(arg, "save");
            kftCliPrint("%s... (MCU pauses ~1-2 s)\r\n", sv ? "saving" : "restoring defaults");
            int r = sv ? kftCfgSave() : kftCfgReset();
            if (r == 0) kftCliPrint(sv ? "saved\r\n" : "defaults restored and saved\r\n");
            else if (r == 1) kftCliPrint("refused: CH5 (arm) is high - disarm first\r\n");
            else kftCliPrint("FLASH WRITE ERROR\r\n");
        }
        else kftCliPrint("cfg show|save|reset\r\n");
    }
    else if (!strcmp(cmd, "bind")) { kftCliPrint("entering bind mode (put the RX in bind mode now)\r\n"); EnterBindingModeSafely(); }
    else if (!strcmp(cmd, "reboot")) { kftCliPrint("rebooting\r\n"); for (int i = 0; i < 20; i++) { ringFlush(); delay(5); } NVIC_SystemReset(); }
    else kftCliPrint("unknown command, type help\r\n");
}

void kftCliPoll()
{
    static bool lastDtr = false;
    bool dtr = SerialUSB.dtr();
    if (dtr && !lastDtr)
        kftCliPrint("\r\nKFT T12 console ready (ELRS 3.5.0-kft) - type help\r\n> ");
    if (!dtr) txTail = txHead;                                 // drop stale output
    lastDtr = dtr;

    while (SerialUSB.available() > 0)
    {
        int c = SerialUSB.read();
        if (c < 0) break;
        if (c == '\r' || c == '\n')
        {
            if (linePos > 0) { line[linePos] = 0; linePos = 0; handleLine(line); kftCliPrint("> "); }
        }
        else if (linePos < sizeof(line) - 1)
        {
            line[linePos++] = (char)c;
        }
    }
    ringFlush();
}

#else // built without USB CDC: no-op console

void kftCliPrint(const char *, ...) {}
void kftCliBegin() {}
void kftCliPoll() {}
bool kftCliStreamEnabled() { return false; }

#endif
#endif
