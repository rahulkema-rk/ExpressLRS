#include "AnalogHandset.h"

#if defined(TARGET_TX) && defined(TARGET_ANALOG_HANDSET)

#include "common.h"
#include "crsf_protocol.h"
#include "logging.h"
#include "KftCli.h"
#include "OTA.h"
#if defined(STM32H7xx)
#include "stm32h7xx_hal.h"
#else
#include "stm32f4xx_hal.h"
#endif

extern "C" volatile uint8_t kft_clock_status;
extern "C" volatile uint32_t kft_hse_measured_hz;

// ---------------------------------------------------------------------------
//  Tunables (override with -D in platformio env if needed)
// ---------------------------------------------------------------------------
#ifndef KFT_SAMPLE_INTERVAL_US
#define KFT_SAMPLE_INTERVAL_US 1000      // stick sampling period (1 kHz)
#endif
#ifndef KFT_CONNECT_DELAY_MS
#define KFT_CONNECT_DELAY_MS 1500        // time after boot before "handset connected"
#endif
// pin names come from the target header (KFT_NAME_*); the F405 T12 names are the defaults
#if !defined(KFT_NAME_SW_E_P1)
#define KFT_NAME_STICK_RX "PA1"
#define KFT_NAME_STICK_RY "PA2"
#define KFT_NAME_STICK_LX "PA3"
#define KFT_NAME_STICK_LY "PC4"
#define KFT_NAME_SW_E_P1  "PB0"
#define KFT_NAME_SW_E_P2  "PB1"
#define KFT_NAME_SW_F_P1  "PD2"
#define KFT_NAME_SW_F_P2  "PC12"
#define KFT_NAME_SW_G_P1  "PB12"
#define KFT_NAME_SW_G_P2  "PB13"
#define KFT_NAME_SW_H_P1  "PB14"
#define KFT_NAME_SW_H_P2  "PB15"
#define KFT_NAME_BTN_A    "PC6"
#define KFT_NAME_BTN_B    "PC7"
#define KFT_NAME_BTN_C    "PC8"
#define KFT_NAME_BTN_D    "PC9"
#define KFT_NAME_BUTTON   "PC10"
#endif

#ifndef KFT_ADC_BITS
#define KFT_ADC_BITS 12
#endif
// Default calibration (raw 12-bit ADC counts). Auto-centre at boot + auto-range
// while in use refine these at run time. Use the _DEBUG build to read raw values.
#ifndef KFT_ADC_MIN_DEFAULT
#define KFT_ADC_MIN_DEFAULT 400
#endif
#ifndef KFT_ADC_MAX_DEFAULT
#define KFT_ADC_MAX_DEFAULT 3700
#endif
#ifndef KFT_ADC_CENTER_DEFAULT
#define KFT_ADC_CENTER_DEFAULT 2048
#endif
#ifndef KFT_DEADBAND
#define KFT_DEADBAND 60                  // raw counts around centre treated as centre
#endif
// Set to 1 to reverse an axis (check direction with the _DEBUG build first)
#ifndef KFT_INV_RIGHT_X
#define KFT_INV_RIGHT_X 0
#endif
#ifndef KFT_INV_RIGHT_Y
#define KFT_INV_RIGHT_Y 0
#endif
#ifndef KFT_INV_LEFT_X
#define KFT_INV_LEFT_X 0
#endif
#ifndef KFT_INV_LEFT_Y
#define KFT_INV_LEFT_Y 0
#endif
// Swap the physical up/down sense of the 3-position switches
#ifndef KFT_INV_SWITCHES
#define KFT_INV_SWITCHES 0
#endif

static constexpr uint16_t CH_LOW  = CRSF_CHANNEL_VALUE_MIN;   // 172
static constexpr uint16_t CH_MID  = CRSF_CHANNEL_VALUE_MID;   // 992
static constexpr uint16_t CH_HIGH = CRSF_CHANNEL_VALUE_MAX;   // 1811

// ---------------------------------------------------------------------------
//  Stick handling
// ---------------------------------------------------------------------------
struct Stick
{
    uint8_t pin;
    bool invert;
    bool sprung;        // true: centre-sprung (roll/pitch/yaw) - false: throttle (linear)
    int32_t filt16;     // filtered raw value, <<4 fixed point
    int32_t minRaw;
    int32_t centerRaw;
    int32_t maxRaw;
};

enum { ST_RX, ST_RY, ST_LX, ST_LY, ST_COUNT };

static Stick sticks[ST_COUNT] = {
    { (uint8_t)KFT_PIN_STICK_RIGHT_X, KFT_INV_RIGHT_X, true,  0, KFT_ADC_MIN_DEFAULT, KFT_ADC_CENTER_DEFAULT, KFT_ADC_MAX_DEFAULT },
    { (uint8_t)KFT_PIN_STICK_RIGHT_Y, KFT_INV_RIGHT_Y, true,  0, KFT_ADC_MIN_DEFAULT, KFT_ADC_CENTER_DEFAULT, KFT_ADC_MAX_DEFAULT },
    { (uint8_t)KFT_PIN_STICK_LEFT_X,  KFT_INV_LEFT_X,  true,  0, KFT_ADC_MIN_DEFAULT, KFT_ADC_CENTER_DEFAULT, KFT_ADC_MAX_DEFAULT },
    { (uint8_t)KFT_PIN_STICK_LEFT_Y,  KFT_INV_LEFT_Y,  false, 0, KFT_ADC_MIN_DEFAULT, KFT_ADC_CENTER_DEFAULT, KFT_ADC_MAX_DEFAULT },
};

static int32_t readRaw(const Stick &s)
{
    // the first conversion after switching ADC channel still carries charge of the previous channel
    // ("ghosting" between neighbouring sticks) - throw it away, then average 4 conversions
    (void)analogRead(s.pin);
    int32_t acc = 0;
    for (int i = 0; i < 4; i++) acc += analogRead(s.pin);
    return acc >> 2;
}

static uint16_t scaleStick(const Stick &s)
{
    int32_t raw = (s.filt16 + 8) >> 4;
    int32_t out;

    if (s.sprung)
    {
        if (raw > s.centerRaw - KFT_DEADBAND && raw < s.centerRaw + KFT_DEADBAND)
        {
            out = CH_MID;
        }
        else if (raw < s.centerRaw)
        {
            int32_t span = s.centerRaw - KFT_DEADBAND - s.minRaw;
            if (span < 100) span = 100;
            int32_t d = (s.centerRaw - KFT_DEADBAND) - raw;           // 0..span
            out = CH_MID - (d * (CH_MID - CH_LOW)) / span;
        }
        else
        {
            int32_t span = s.maxRaw - (s.centerRaw + KFT_DEADBAND);
            if (span < 100) span = 100;
            int32_t d = raw - (s.centerRaw + KFT_DEADBAND);
            out = CH_MID + (d * (CH_HIGH - CH_MID)) / span;
        }
    }
    else
    {
        int32_t span = s.maxRaw - s.minRaw;
        if (span < 200) span = 200;
        out = CH_LOW + ((raw - s.minRaw) * (CH_HIGH - CH_LOW)) / span;
    }

    if (out < CH_LOW) out = CH_LOW;
    if (out > CH_HIGH) out = CH_HIGH;
    if (s.invert)
    {
        if (!s.sprung)
        {
            out = (CH_LOW + CH_HIGH) - out;                                   // linear axis: exact ends
        }
        else if (out > CH_MID)
        {
            out = CH_MID - ((out - CH_MID) * (CH_MID - CH_LOW)) / (CH_HIGH - CH_MID);   // keep centre + both ends exact
        }
        else
        {
            out = CH_MID + ((CH_MID - out) * (CH_HIGH - CH_MID)) / (CH_MID - CH_LOW);
        }
    }
    return (uint16_t)out;
}

// ---------------------------------------------------------------------------
//  Runtime configuration: what the PILOT can change without re-flashing.
//  Every physical control is a generic input that is sent on a channel; the pilot (or
//  integrator) decides which channel it is and how a button behaves.  What the channel then
//  DOES (spray, emergency, mode change, ...) is configured in the receiver / flight controller.
// ---------------------------------------------------------------------------
enum { IN_AIL, IN_ELE, IN_THR, IN_RUD, IN_SWE, IN_SWF, IN_SWG, IN_SWH, IN_BTA, IN_BTB, IN_BTC, IN_BTD, IN_COUNT };
static const char *const inName[IN_COUNT]  = { "ail", "ele", "thr", "rud", "e", "f", "g", "h", "a", "b", "c", "d" };
static const char *const inLabel[IN_COUNT] = { "right stick X (aileron)", "right stick Y (elevator)", "left stick Y (throttle)",
                                                "left stick X (rudder)", "switch E", "switch F", "switch G", "switch H",
                                                "button A", "button B", "button C", "button D" };
static const uint8_t stickInput[ST_COUNT] = { IN_AIL, IN_ELE, IN_RUD, IN_THR };   // ST_RX, ST_RY, ST_LX, ST_LY

struct KftCfg
{
    uint8_t  chan[IN_COUNT];   // output channel 1..16 of each input
    uint8_t  toggle[4];        // buttons A..D: 0 = momentary, 1 = toggle (press = flip, stays latched)
    uint16_t invMask;          // bit per input: reverse direction (switch/stick) or logic (button)
};
static KftCfg cfg;

static void cfgDefaults()
{
    static const uint8_t d[IN_COUNT] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12 };
    memcpy(cfg.chan, d, sizeof(d));
    memset(cfg.toggle, 0, sizeof(cfg.toggle));
    cfg.invMask = 0;
    if (KFT_INV_RIGHT_X) cfg.invMask |= 1u << IN_AIL;
    if (KFT_INV_RIGHT_Y) cfg.invMask |= 1u << IN_ELE;
    if (KFT_INV_LEFT_Y)  cfg.invMask |= 1u << IN_THR;
    if (KFT_INV_LEFT_X)  cfg.invMask |= 1u << IN_RUD;
    if (KFT_INV_SWITCHES) for (int i = 0; i < 4; i++) cfg.invMask |= 1u << (IN_SWE + i);
}

static void cfgApplyToSticks()
{
    for (int i = 0; i < ST_COUNT; i++) sticks[i].invert = (cfg.invMask >> stickInput[i]) & 1u;
}

static bool cfgValid(const KftCfg &c)
{
    for (int i = 0; i < IN_COUNT; i++) if (c.chan[i] < 1 || c.chan[i] > CRSF_NUM_CHANNELS) return false;
    for (int i = 0; i < 4; i++) if (c.toggle[i] > 1) return false;
    return c.invMask < 0x10000u;        // bits 0-11 invert, bits 12-15 = stick 0-3 disabled ("use <in> off")
}

// ---------------------------------------------------------------------------
//  Persistent settings : flash sector 10 (0x080C0000, 128 KB).
//  - survives re-flashing the firmware (st-flash / DFU only erase the sectors they write)
//  - ELRS settings live in sector 11, firmware in sectors 0-4
//  - written only by the console commands "cal save" / "cfg save" (flash erase stalls the MCU ~1-2 s)
// ---------------------------------------------------------------------------
#if defined(STM32H7xx)
// H743 (1 MB): flash bank 2 sector 2 = 0x08140000 (ELRS settings use bank 2 sector 3, the firmware stays in bank 1)
#define KFT_CAL_ADDR      0x08140000UL
#else
#define KFT_CAL_ADDR      0x080C0000UL
#endif
#define KFT_CAL_MAGIC     0x4B465443UL   // 'KFTC'
#define KFT_CAL_VERSION   2UL

struct CalBlobV1                       // written by firmware revision 1 (calibration only) - still readable
{
    uint32_t magic;
    uint32_t version;
    int16_t  minv[ST_COUNT];
    int16_t  cen[ST_COUNT];
    int16_t  maxv[ST_COUNT];
    uint32_t crc;
};

struct SettingsBlob
{
    uint32_t magic;
    uint32_t version;
    uint32_t calPresent;               // 1 = min/cen/max below are a real calibration
    int16_t  minv[ST_COUNT];
    int16_t  cen[ST_COUNT];
    int16_t  maxv[ST_COUNT];
    uint8_t  chan[IN_COUNT];
    uint8_t  toggle[4];
    uint16_t invMask;
    uint16_t pad;
    uint32_t crc;
};
static_assert(sizeof(SettingsBlob) % 4 == 0, "blob must be word-sized");

static uint32_t blobCrc(const void *p, unsigned bytes)
{
    const uint32_t *w = (const uint32_t *)p;
    uint32_t c = 0x5A5AA5A5UL;
    for (unsigned i = 0; i < (bytes / 4) - 1; i++)
        c = ((c << 5) | (c >> 27)) ^ w[i];
    return c;
}

static bool calFromFlash = false;
static bool calActive = false;
static int32_t calMin[ST_COUNT], calMax[ST_COUNT];

static bool calSetValid(const int16_t *mn, const int16_t *ce, const int16_t *mx)
{
    for (int i = 0; i < ST_COUNT; i++)
    {
        if (mn[i] < 0 || mx[i] > 4095) return false;
        if (mx[i] - mn[i] < 1500) return false;
        if (ce[i] <= mn[i] || ce[i] >= mx[i]) return false;
    }
    return true;
}

static void calApply(const int16_t *mn, const int16_t *ce, const int16_t *mx)
{
    for (int i = 0; i < ST_COUNT; i++)
    {
        sticks[i].minRaw = mn[i];
        sticks[i].centerRaw = ce[i];
        sticks[i].maxRaw = mx[i];
    }
    calFromFlash = true;
}

static void settingsLoad()
{
    SettingsBlob b;
    memcpy(&b, (const void *)KFT_CAL_ADDR, sizeof(b));
    if (b.magic == KFT_CAL_MAGIC && b.version == KFT_CAL_VERSION && b.crc == blobCrc(&b, sizeof(b)))
    {
        KftCfg c;
        memcpy(c.chan, b.chan, sizeof(c.chan));
        memcpy(c.toggle, b.toggle, sizeof(c.toggle));
        c.invMask = b.invMask;
        if (cfgValid(c)) cfg = c;
        if (b.calPresent == 1 && calSetValid(b.minv, b.cen, b.maxv)) calApply(b.minv, b.cen, b.maxv);
        return;
    }
    CalBlobV1 o;
    memcpy(&o, (const void *)KFT_CAL_ADDR, sizeof(o));
    if (o.magic == KFT_CAL_MAGIC && o.version == 1 && o.crc == blobCrc(&o, sizeof(o)) && calSetValid(o.minv, o.cen, o.maxv))
        calApply(o.minv, o.cen, o.maxv);
}

static void blobFill(SettingsBlob &b, bool haveCal, const int16_t *mn, const int16_t *ce, const int16_t *mx)
{
    memset(&b, 0, sizeof(b));
    b.magic = KFT_CAL_MAGIC;
    b.version = KFT_CAL_VERSION;
    b.calPresent = haveCal ? 1 : 0;
    if (haveCal)
        for (int i = 0; i < ST_COUNT; i++) { b.minv[i] = mn[i]; b.cen[i] = ce[i]; b.maxv[i] = mx[i]; }
    memcpy(b.chan, cfg.chan, sizeof(b.chan));
    memcpy(b.toggle, cfg.toggle, sizeof(b.toggle));
    b.invMask = cfg.invMask;
    b.crc = blobCrc(&b, sizeof(b));
}

#if defined(STM32H7xx)
static bool flashWriteBlob(const SettingsBlob &b)
{
    // the H7 programs 32-byte flash words; pad the blob with 0xFF
    alignas(32) uint8_t buf[((sizeof(SettingsBlob) + 31) / 32) * 32];
    memset(buf, 0xFF, sizeof(buf));
    memcpy(buf, &b, sizeof(b));
    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG_BANK2(FLASH_FLAG_ALL_ERRORS_BANK2);
    FLASH_EraseInitTypeDef er = {};
    er.TypeErase = FLASH_TYPEERASE_SECTORS;
    er.Banks = FLASH_BANK_2;
    er.Sector = FLASH_SECTOR_2;
    er.NbSectors = 1;
    er.VoltageRange = FLASH_VOLTAGE_RANGE_3;
    uint32_t err = 0;
    bool ok = (HAL_FLASHEx_Erase(&er, &err) == HAL_OK);
    for (unsigned i = 0; ok && i < sizeof(buf); i += 32)
        ok = (HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD, KFT_CAL_ADDR + i, (uint32_t)(uintptr_t)(buf + i)) == HAL_OK);
    HAL_FLASH_Lock();
    SCB_InvalidateDCache_by_Addr((uint32_t *)KFT_CAL_ADDR, sizeof(buf));   // later reads must see the new data, not the cache
    return ok;
}
#else
static bool flashWriteBlob(const SettingsBlob &b)
{
    HAL_FLASH_Unlock();
    FLASH_EraseInitTypeDef er = {};
    er.TypeErase = FLASH_TYPEERASE_SECTORS;
    er.Sector = FLASH_SECTOR_10;
    er.NbSectors = 1;
    er.VoltageRange = FLASH_VOLTAGE_RANGE_3;
    uint32_t err = 0;
    bool ok = (HAL_FLASHEx_Erase(&er, &err) == HAL_OK);
    const uint32_t *w = (const uint32_t *)&b;
    for (unsigned i = 0; ok && i < sizeof(b) / 4; i++)
        ok = (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, KFT_CAL_ADDR + 4 * i, w[i]) == HAL_OK);
    HAL_FLASH_Lock();
    return ok;
}

#endif

// write the current settings plus the calibration currently in use (if it is a real one)
static bool settingsSaveCurrent()
{
    int16_t mn[ST_COUNT], ce[ST_COUNT], mx[ST_COUNT];
    for (int i = 0; i < ST_COUNT; i++)
    {
        mn[i] = (int16_t)sticks[i].minRaw; ce[i] = (int16_t)sticks[i].centerRaw; mx[i] = (int16_t)sticks[i].maxRaw;
    }
    SettingsBlob b;
    blobFill(b, calFromFlash && calSetValid(mn, ce, mx), mn, ce, mx);
    return flashWriteBlob(b);
}

static int32_t stickNow(int i) { return (sticks[i].filt16 + 8) >> 4; }

bool kftCalStart()
{
    if (CRSF_to_BIT(ChannelData[4])) return false;     // never while armed (CH5 high)
    for (int i = 0; i < ST_COUNT; i++) calMin[i] = calMax[i] = stickNow(i);
    calActive = true;
    return true;
}

bool kftCalActive() { return calActive; }

// returns 0 = ok, 1 = not started, 2 = travel too small / centre invalid, 3 = flash error
int kftCalSave()
{
    if (!calActive) return 1;
    int16_t mn[ST_COUNT], ce[ST_COUNT], mx[ST_COUNT];
    for (int i = 0; i < ST_COUNT; i++)
    {
        int32_t lo = calMin[i] + 40;                 // small inward margin so full
        int32_t hi = calMax[i] - 40;                 // deflection reaches full output
        int32_t cen = sticks[i].sprung ? stickNow(i) : (lo + hi) / 2;
        if (hi - lo < 1500 || cen <= lo + 200 || cen >= hi - 200) return 2;
        mn[i] = (int16_t)lo; ce[i] = (int16_t)cen; mx[i] = (int16_t)hi;
    }
    SettingsBlob b;
    blobFill(b, true, mn, ce, mx);
    if (!flashWriteBlob(b)) return 3;
    calApply(mn, ce, mx);
    calActive = false;
    return 0;
}

bool kftCalReset()
{
    calFromFlash = false;                            // keep the channel settings, drop the calibration
    return settingsSaveCurrent();                    // takes effect at next boot (defaults + auto-centre)
}

// ---- channel / button configuration (console) ----
static int findInput(const char *n)
{
    for (int i = 0; i < IN_COUNT; i++) if (!strcasecmp(n, inName[i])) return i;
    return -1;
}

// 0 ok, 1 unknown input, 2 channel out of range
int kftCfgSetChannel(const char *name, int ch)
{
    int i = findInput(name);
    if (i < 0) return 1;
    if (ch < 1 || ch > CRSF_NUM_CHANNELS) return 2;
    cfg.chan[i] = (uint8_t)ch;
    return 0;
}

// 0 ok, 1 not a button, 2 bad mode
int kftCfgSetButtonMode(const char *name, const char *mode)
{
    int i = findInput(name);
    if (i < IN_BTA) return 1;
    uint8_t m;
    if (!strcasecmp(mode, "momentary") || !strcasecmp(mode, "push")) m = 0;
    else if (!strcasecmp(mode, "toggle") || !strcasecmp(mode, "latch")) m = 1;
    else return 2;
    cfg.toggle[i - IN_BTA] = m;
    return 0;
}

// 0 ok, 1 unknown input
int kftCfgSetInvert(const char *name, bool on)
{
    int i = findInput(name);
    if (i < 0) return 1;
    if (on) cfg.invMask |= (1u << i); else cfg.invMask &= ~(1u << i);
    cfgApplyToSticks();
    return 0;
}

static uint8_t autoOffMask = 0;       // sticks found unstable at boot (bit = input index AIL..RUD)
// switch a STICK input off (output stays at neutral) - for a stick that is not connected / floating. 0 ok, 1 unknown, 2 not a stick
int kftCfgSetUse(const char *name, bool on)
{
    int i = findInput(name);
    if (i < 0) return 1;
    if (i > IN_RUD) return 2;
    if (on) { cfg.invMask &= ~(1u << (12 + i)); autoOffMask &= ~(1u << i); } else cfg.invMask |= (1u << (12 + i));
    return 0;
}

static int32_t rawLo[ST_COUNT] = { 4095, 4095, 4095, 4095 }, rawHi[ST_COUNT] = { 0, 0, 0, 0 };
// prints the spread of the raw ADC readings since the previous call, then starts a new measurement
void kftStickTest()
{
    static const char *const nm[ST_COUNT] = { "right X (ail, " KFT_NAME_STICK_RX ")", "right Y (ele, " KFT_NAME_STICK_RY ")", "left X  (rud, " KFT_NAME_STICK_LX ")", "left Y  (thr, " KFT_NAME_STICK_LY ")" };
    kftCliPrint("raw ADC spread since the last  sticktest  (hands OFF the sticks; 0..4095):\r\n");
    for (int i = 0; i < ST_COUNT; i++)
    {
        int32_t lo = rawLo[i], hi = rawHi[i];
        if (hi < lo) { kftCliPrint("  %s : no data yet - wait a few seconds and type sticktest again\r\n", nm[i]); continue; }
        int d = (int)(hi - lo);
        const char *v = d <= 12 ? "steady - OK" : d <= 40 ? "small noise" : "WANDERING - floating pin / no pot / bad ground";
        kftCliPrint("  %s : min %4ld max %4ld spread %3d  %s%s\r\n", nm[i], (long)lo, (long)hi, d, v,
                    (((cfg.invMask >> (12 + stickInput[i])) & 1u) || ((autoOffMask >> stickInput[i]) & 1u)) ? "   [OUTPUT OFF]" : "");
        rawLo[i] = 4095; rawHi[i] = 0;
    }
    kftCliPrint("spread 40 or more with hands off = that input is not a clean joystick signal (see: use <in> off)\r\n");
}

// returns the name of another input that uses the same channel, or nullptr
const char *kftCfgChannelClash(const char *name)
{
    int i = findInput(name);
    if (i < 0) return nullptr;
    for (int j = 0; j < IN_COUNT; j++) if (j != i && cfg.chan[j] == cfg.chan[i]) return inName[j];
    return nullptr;
}

// 0 ok, 1 refused (armed), 3 flash error
int kftCfgSave()
{
    if (CRSF_to_BIT(ChannelData[4])) return 1;
    return settingsSaveCurrent() ? 0 : 3;
}

int kftCfgReset()
{
    if (CRSF_to_BIT(ChannelData[4])) return 1;
    cfgDefaults();
    cfgApplyToSticks();
    return settingsSaveCurrent() ? 0 : 3;
}

void kftCalShow()
{
    static const char *nm[ST_COUNT] = { "right X (aileron)", "right Y (elevator)", "left  X (rudder)", "left  Y (throttle)" };
    kftCliPrint("calibration source: %s%s\r\n", calFromFlash ? "saved in flash" : "defaults + auto-centre",
                calActive ? "   [CAL MODE ACTIVE - move sticks to all extremes]" : "");
    for (int i = 0; i < ST_COUNT; i++)
        kftCliPrint("  %-24s min %4ld  centre %4ld  max %4ld   now %4ld%s\r\n", nm[i],
                    (long)(calActive ? calMin[i] : sticks[i].minRaw), (long)sticks[i].centerRaw,
                    (long)(calActive ? calMax[i] : sticks[i].maxRaw), (long)stickNow(i),
                    calActive ? "  (observed)" : "");
}

// ---------------------------------------------------------------------------
//  3-position switches  (two inputs each, middle pin to GND, active low)
// ---------------------------------------------------------------------------
struct Switch3 { uint8_t p1; uint8_t p2; };
static const Switch3 switches[4] = {
    { (uint8_t)KFT_PIN_SW_E_P1, (uint8_t)KFT_PIN_SW_E_P2 },
    { (uint8_t)KFT_PIN_SW_F_P1, (uint8_t)KFT_PIN_SW_F_P2 },
    { (uint8_t)KFT_PIN_SW_G_P1, (uint8_t)KFT_PIN_SW_G_P2 },
    { (uint8_t)KFT_PIN_SW_H_P1, (uint8_t)KFT_PIN_SW_H_P2 },
};

static uint16_t readSwitch(const Switch3 &sw, bool inv)
{
    bool a = (digitalRead(sw.p1) == LOW);
    bool b = (digitalRead(sw.p2) == LOW);
    if (a == b) return CH_MID;         // none (centre) - or both (fault) -> centre
    if (inv) return a ? CH_HIGH : CH_LOW;
    return a ? CH_LOW : CH_HIGH;
}

// ---------------------------------------------------------------------------
//  Push buttons A..D with 20 ms debounce, LED mirror
// ---------------------------------------------------------------------------
struct Btn { uint8_t pin; uint8_t led; bool state; bool lastRaw; uint32_t changedMs; bool latched; bool out; };
static Btn btns[4] = {
    { (uint8_t)KFT_PIN_BTN_A, (uint8_t)KFT_PIN_LED_A, false, false, 0 },
    { (uint8_t)KFT_PIN_BTN_B, (uint8_t)KFT_PIN_LED_B, false, false, 0 },
    { (uint8_t)KFT_PIN_BTN_C, (uint8_t)KFT_PIN_LED_C, false, false, 0 },
    { (uint8_t)KFT_PIN_BTN_D, (uint8_t)KFT_PIN_LED_D, false, false, 0 },
};

static uint16_t inputValue[IN_COUNT];       // last value of each input before channel placement

void kftCfgShow()
{
    kftCliPrint("input  description                 channel  mode        invert  now\r\n");
    for (int i = 0; i < IN_COUNT; i++)
    {
        const char *mode = (i >= IN_BTA) ? (cfg.toggle[i - IN_BTA] ? "toggle" : "momentary") : "-";
        kftCliPrint("%-5s  %-26s  CH%-2u    %-10s  %-3s    %4u\r\n", inName[i], inLabel[i], cfg.chan[i], mode,
                    ((cfg.invMask >> i) & 1u) ? "yes" : "no", inputValue[i]);
    }
    kftCliPrint("CH5 is ELRS's arm channel (telemetry ratio / safety). Unused channels: CH3 and CH9-12 rest low, the rest centre.\r\n");
}

// ---------------------------------------------------------------------------
//  Bench-test helpers (console):  pins | pins watch on|off | led <name> on|off|auto | beep
//  These work on the RAW pin level, independent of the channel mapping, so every wire of the
//  board can be proven on its own.
// ---------------------------------------------------------------------------
struct TestPin { uint8_t pin; const char *name; const char *label; };
static const TestPin testPins[] = {
    { (uint8_t)KFT_PIN_SW_E_P1, KFT_NAME_SW_E_P1, "SW E pos 1" }, { (uint8_t)KFT_PIN_SW_E_P2, KFT_NAME_SW_E_P2, "SW E pos 2" },
    { (uint8_t)KFT_PIN_SW_F_P1, KFT_NAME_SW_F_P1, "SW F pos 1" }, { (uint8_t)KFT_PIN_SW_F_P2, KFT_NAME_SW_F_P2, "SW F pos 2" },
    { (uint8_t)KFT_PIN_SW_G_P1, KFT_NAME_SW_G_P1, "SW G pos 1" }, { (uint8_t)KFT_PIN_SW_G_P2, KFT_NAME_SW_G_P2, "SW G pos 2" },
    { (uint8_t)KFT_PIN_SW_H_P1, KFT_NAME_SW_H_P1, "SW H pos 1" }, { (uint8_t)KFT_PIN_SW_H_P2, KFT_NAME_SW_H_P2, "SW H pos 2" },
    { (uint8_t)KFT_PIN_BTN_A,   KFT_NAME_BTN_A,   "button A" },   { (uint8_t)KFT_PIN_BTN_B,   KFT_NAME_BTN_B,   "button B" },
    { (uint8_t)KFT_PIN_BTN_C,   KFT_NAME_BTN_C,   "button C" },   { (uint8_t)KFT_PIN_BTN_D,   KFT_NAME_BTN_D,   "button D" },
    { (uint8_t)GPIO_PIN_BUTTON, KFT_NAME_BUTTON,  "Button_WIFI (bind button)" },
};
static constexpr int TEST_PINS = sizeof(testPins) / sizeof(testPins[0]);
static bool pinWatch = false;
static uint8_t ptLevel[TEST_PINS];
static uint8_t ptCount[TEST_PINS];

void kftPinWatch(bool on)
{
    pinWatch = on;
    for (int i = 0; i < TEST_PINS; i++) { ptLevel[i] = digitalRead(testPins[i].pin); ptCount[i] = 0; }
}

static void pinWatchPoll()                  // called every 1 ms; 10 ms debounce
{
    if (!pinWatch) return;
    for (int i = 0; i < TEST_PINS; i++)
    {
        uint8_t v = digitalRead(testPins[i].pin);
        if (v == ptLevel[i]) { ptCount[i] = 0; continue; }
        if (++ptCount[i] >= 10)
        {
            ptLevel[i] = v; ptCount[i] = 0;
            kftCliPrint("PIN %-5s (%s) -> %s\r\n", testPins[i].name, testPins[i].label, v ? "HIGH (open)" : "LOW (closed to GND)");
        }
    }
}

void kftPinsShow()
{
    kftCliPrint("digital inputs (1 = HIGH/open, 0 = LOW/closed to GND):\r\n");
    for (int i = 0; i < TEST_PINS; i++)
        kftCliPrint("  %-5s %-26s = %d\r\n", testPins[i].name, testPins[i].label, digitalRead(testPins[i].pin));
    kftCliPrint("analog (0..4095): " KFT_NAME_STICK_RX " right X = %ld   " KFT_NAME_STICK_RY " right Y = %ld   " KFT_NAME_STICK_LX " left X = %ld   " KFT_NAME_STICK_LY " left Y = %ld\r\n",
                (long)stickNow(ST_RX), (long)stickNow(ST_RY), (long)stickNow(ST_LX), (long)stickNow(ST_LY));
}

static int8_t outOverride[6] = { -1, -1, -1, -1, -1, -1 };    // led A,B,C,D,wifi,power : -1 auto, 0 off, 1 on
static const char *const outName[6] = { "a", "b", "c", "d", "wifi", "power" };

// 0 ok, 1 unknown LED, 2 bad state
int kftLedTest(const char *name, const char *state)
{
    int k = -1;
    for (int i = 0; i < 6; i++) if (!strcasecmp(name, outName[i])) k = i;
    if (k < 0) return 1;
    int8_t v;
    if (!strcasecmp(state, "on")) v = 1;
    else if (!strcasecmp(state, "off")) v = 0;
    else if (!strcasecmp(state, "auto")) v = -1;
    else return 2;
    outOverride[k] = v;
    return 0;
}

void kftBeep(int ms)
{
#if defined(GPIO_PIN_BUZZER)
    if (ms < 20) ms = 20;
    if (ms > 2000) ms = 2000;
    tone(GPIO_PIN_BUZZER, 2700, ms);
#endif
}

static uint8_t lastLQ = 0, lastRssi = 0;

void AnalogHandset::sendTelemetryToTX(uint8_t *data)
{
    // data = CRSF frame [addr][len][type][payload...]; type 0x14 = link statistics
    if (data && data[2] == CRSF_FRAMETYPE_LINK_STATISTICS)
    {
        lastRssi = data[3];   // uplink RSSI ant1 (positive = -dBm)
        lastLQ = data[5];     // uplink link quality %
    }
}

// ---------------------------------------------------------------------------
void AnalogHandset::Begin()
{
    analogReadResolution(KFT_ADC_BITS);

    cfgDefaults();
    for (auto &s : sticks) pinMode(s.pin, INPUT_ANALOG);
    pinMode(KFT_PIN_LED_WIFI, OUTPUT);
    digitalWrite(KFT_PIN_LED_WIFI, LOW);
    for (auto &sw : switches)
    {
        pinMode(sw.p1, INPUT_PULLUP);
        pinMode(sw.p2, INPUT_PULLUP);
    }
    for (auto &b : btns)
    {
        pinMode(b.pin, INPUT_PULLUP);
        pinMode(b.led, OUTPUT);
        digitalWrite(b.led, LOW);
    }

    settingsLoad();
    cfgApplyToSticks();

    // Auto-centre: assume the three spring-centred sticks are released at power-on
    // (skipped when a saved calibration exists).
    // Reject obviously wrong centres (stick held) and keep the default instead.
    for (auto &s : sticks)
    {
        int32_t acc = 0;
        for (int i = 0; i < 32; i++) acc += readRaw(s);
        int32_t avg = acc / 32;
        s.filt16 = avg << 4;
        if (s.sprung && !calFromFlash)
        {
            if (avg > 1448 && avg < 2648) s.centerRaw = avg;   // within +-600 counts of mid-scale
            s.minRaw = s.centerRaw - (KFT_ADC_CENTER_DEFAULT - KFT_ADC_MIN_DEFAULT);
            s.maxRaw = s.centerRaw + (KFT_ADC_MAX_DEFAULT - KFT_ADC_CENTER_DEFAULT);
        }
    }

    for (uint8_t i = 0; i < CRSF_NUM_CHANNELS; i++) ChannelData[i] = CH_MID;
    ChannelData[2] = CH_LOW;                    // throttle low until first sample
    for (uint8_t i = 8; i < 12; i++) ChannelData[i] = CH_LOW;

    kftCliBegin();
    // stability check: a stick whose ADC wanders at power-on (not connected / floating) is switched off, so it can
    // never send random values. "use <stick> on" re-enables it.
    {
        int32_t lo[ST_COUNT], hi[ST_COUNT];
        for (int i = 0; i < ST_COUNT; i++) { lo[i] = 4095; hi[i] = 0; }
        for (int n = 0; n < 40; n++)
        {
            for (int i = 0; i < ST_COUNT; i++) { int32_t r = readRaw(sticks[i]); if (r < lo[i]) lo[i] = r; if (r > hi[i]) hi[i] = r; }
            delay(5);
        }
        static const char *const nm[ST_COUNT] = { "ail (right X, " KFT_NAME_STICK_RX ")", "ele (right Y, " KFT_NAME_STICK_RY ")", "rud (left X, " KFT_NAME_STICK_LX ")", "thr (left Y, " KFT_NAME_STICK_LY ")" };
        for (int i = 0; i < ST_COUNT; i++)
            if (hi[i] - lo[i] > 80)
            {
                autoOffMask |= 1u << stickInput[i];
                kftCliPrint("STICK %s UNSTABLE at power-on (spread %d): output kept neutral. Check wiring, then type  use %s on\r\n",
                            nm[i], (int)(hi[i] - lo[i]), inName[stickInput[i]]);
            }
    }
    beginMs = millis();
    lastSampleUs = micros();
    started = true;
    DBGLN("AnalogHandset started");
    DBGLN("CLOCK status=%u (1=HSE ok, 2=no HSE->HSI, 3=HSE!=HSE_VALUE->HSI) measured HSE=%lu Hz SYSCLK=%lu Hz",
          (unsigned)kft_clock_status, (unsigned long)kft_hse_measured_hz, (unsigned long)SystemCoreClock);
}

void AnalogHandset::End()
{
    started = false;
}

// What the RECEIVER will output for a transmitter value: the radio packet quantises the channels (CH1-4 10 bit,
// CH5 ONE bit, CH6-12 7 bit, CH13-16 not sent in the 8 byte packet). `stream on` prints this value, so the transmitter and
// receiver consoles show the same numbers.
static uint16_t otaView(int idx, uint16_t v)
{
    if (v < CRSF_CHANNEL_VALUE_MIN) v = CRSF_CHANNEL_VALUE_MIN;
    if (v > CRSF_CHANNEL_VALUE_MAX) v = CRSF_CHANNEL_VALUE_MAX;
    if (OtaIsFullRes)
    {
        if (idx == 4 && OtaSwitchModeCurrent != smHybridOr16ch) return BIT_to_CRSF(CRSF_to_BIT(v));
        return (uint16_t)((v >> 1) << 1);
    }
    if (idx < 4) return UINT10_to_CRSF(CRSF_to_UINT10(v));
    if (idx == 4) return BIT_to_CRSF(CRSF_to_BIT(v));
    if (OtaSwitchModeCurrent == smWideOr8ch)
    {
        if (idx > 11) return CRSF_CHANNEL_VALUE_MID;
        bool every = (ExpressLRS_currTlmDenom > 1) && (ExpressLRS_currTlmDenom < 8);
        return N_to_CRSF(CRSF_to_N(v, every ? 64 : 128), every ? 63 : 127);
    }
    if (idx == 11) return N_to_CRSF(CRSF_to_N(v, 16), 15);
    if (idx <= 10) return SWITCH3b_to_CRSF(CRSF_to_SWITCH3b(v));
    return CRSF_CHANNEL_VALUE_MID;
}

// `stream on`: print ONLY when a channel really changes (>= 20 us), at most one line per channel every 150 ms.
// A channel that reverses direction 4 times within 2 s is reported once as unstable and then muted until it is quiet for 3 s.
static void quietStream(uint32_t now)
{
    static uint16_t lastP[16];
    static uint32_t lastT[16], quietT[16], winT[16];
    static int8_t lastDir[16];
    static uint8_t rev[16];
    static bool mute[16], init = false, lastConn = false;
    if (!init)
    {
        init = true;
        for (int i = 0; i < 16; i++) { lastP[i] = CRSF_to_US(otaView(i, ChannelData[i])); lastDir[i] = 0; }
    }
    bool conn = (connectionState == connected);
    if (conn != lastConn) { lastConn = conn; kftCliPrint("LINK %s\r\n", conn ? "CONNECTED" : "LOST (no link)"); }
    for (int ch = 0; ch < 16; ch++)
    {
        const char *who = nullptr;
        for (int in = 0; in < IN_COUNT; in++) if (cfg.chan[in] == ch + 1) who = inName[in];
        if (!who) continue;
        uint16_t u = CRSF_to_US(otaView(ch, ChannelData[ch]));
        int d = (int)u - (int)lastP[ch];
        bool big = (d >= 20 || d <= -20);
        if (mute[ch])
        {
            if (big) { lastP[ch] = u; quietT[ch] = now; }
            else if (now - quietT[ch] > 3000) { mute[ch] = false; rev[ch] = 0; }
            continue;
        }
        if (!big || (now - lastT[ch]) < 150) continue;
        int8_t dir = d > 0 ? 1 : -1;
        if (now - winT[ch] > 2000) { winT[ch] = now; rev[ch] = 0; }
        if (lastDir[ch] != 0 && dir != lastDir[ch]) rev[ch]++;
        lastDir[ch] = dir;
        if (rev[ch] >= 4 && ch < 4)
        {
            kftCliPrint("CH%u (%s) UNSTABLE - jumping around by itself (floating / unconnected stick?). Muted until quiet. Try: sticktest, use %s off\r\n", ch + 1, who, who);
            mute[ch] = true; quietT[ch] = now; lastP[ch] = u;
            continue;
        }
        kftCliPrint("CH%-2u %-3s %4u -> %4u us\r\n", ch + 1, who, (unsigned)lastP[ch], (unsigned)u);
        lastP[ch] = u; lastT[ch] = now;
    }
}

void AnalogHandset::sampleAll()
{
    // --- sticks ---
    for (auto &s : sticks)
    {
        int32_t raw = readRaw(s);
        { int k = (int)(&s - sticks); if (raw < rawLo[k]) rawLo[k] = raw; if (raw > rawHi[k]) rawHi[k] = raw; }
        s.filt16 += ((raw << 4) - s.filt16) >> 2;          // 1/4 low-pass
        int32_t f = (s.filt16 + 8) >> 4;
        // auto-range: widen the calibrated travel when the stick goes further
        if (f < s.minRaw && f > 5)    s.minRaw = f;
        if (f > s.maxRaw && f < 4090) s.maxRaw = f;
    }
    if (calActive)
    {
        for (int i = 0; i < ST_COUNT; i++)
        {
            int32_t f = stickNow(i);
            if (f < calMin[i]) calMin[i] = f;
            if (f > calMax[i]) calMax[i] = f;
        }
    }
    // --- gather every input as a CRSF value ---
    uint16_t *v = inputValue;
    if (calActive)
    {
        v[IN_AIL] = CH_MID; v[IN_ELE] = CH_MID; v[IN_THR] = CH_LOW; v[IN_RUD] = CH_MID;   // neutral while calibrating
    }
    else
    {
        for (int i = 0; i < ST_COUNT; i++)
        {
            int in = stickInput[i];
            v[in] = (((cfg.invMask >> (12 + in)) & 1u) || ((autoOffMask >> in) & 1u)) ? (in == IN_THR ? CH_LOW : CH_MID) : scaleStick(sticks[i]);   // disabled stick = neutral
        }
    }

    for (int i = 0; i < 4; i++) v[IN_SWE + i] = readSwitch(switches[i], (cfg.invMask >> (IN_SWE + i)) & 1u);

    uint32_t now = millis();
    for (int i = 0; i < 4; i++)
    {
        bool raw = (digitalRead(btns[i].pin) == LOW);
        if (raw != btns[i].lastRaw)
        {
            btns[i].lastRaw = raw;
            btns[i].changedMs = now;
        }
        else if ((now - btns[i].changedMs) >= 20 && raw != btns[i].state)
        {
            btns[i].state = raw;
            if (raw) btns[i].latched = !btns[i].latched;          // press edge (used in toggle mode)
        }
        bool eff = cfg.toggle[i] ? btns[i].latched : btns[i].state;
        if ((cfg.invMask >> (IN_BTA + i)) & 1u) eff = !eff;
        btns[i].out = eff;
        v[IN_BTA + i] = eff ? CH_HIGH : CH_LOW;
    }

    // --- place the inputs on their channels ---
    // Build the whole channel set in a LOCAL array and copy it over in one go. (Update 18 and older wrote the
    // "nobody drives this channel" defaults into ChannelData first and the real values after: the 250 Hz radio
    // interrupt could land in between and send CH3 = low, CH4/CH5-8 = mid, CH9-12 = low for one packet. The receiver
    // showed that as channels jumping by themselves while the transmitter console showed nothing.)
    uint32_t outCh[CRSF_NUM_CHANNELS];
    for (int ch = 0; ch < CRSF_NUM_CHANNELS; ch++)
        outCh[ch] = (ch == 2 || (ch >= 8 && ch < 12)) ? CH_LOW : CH_MID;         // value of a channel nobody drives
    for (int in = 0; in < IN_COUNT; in++) outCh[cfg.chan[in] - 1] = v[in];
    for (int ch = 0; ch < CRSF_NUM_CHANNELS; ch++) ChannelData[ch] = outCh[ch];

    // --- console event messages: print only when a switch / button changes ---
    static bool evInit = false;
    static uint16_t lastSw[4];
    static bool lastBtn[4];
    if (!evInit)
    {
        evInit = true;
        for (int i = 0; i < 4; i++) { lastSw[i] = v[IN_SWE + i]; lastBtn[i] = btns[i].out; }
    }
    else
    {
        for (int i = 0; i < 4; i++)
        {
            if (v[IN_SWE + i] != lastSw[i])
            {
                lastSw[i] = v[IN_SWE + i];
                kftCliPrint("EVENT SW %c (CH%u) -> %s\r\n", 'E' + i, cfg.chan[IN_SWE + i],
                            lastSw[i] < 500 ? "LOW" : (lastSw[i] > 1500 ? "HIGH" : "MID"));
                if (cfg.chan[IN_SWE + i] == 5 && lastSw[i] >= 500 && lastSw[i] <= 1500)
                    kftCliPrint("NOTE: CH5 is a ONE-BIT channel in the radio packet (LOW/HIGH only). MID arrives as LOW. "
                                "Put 3-position switches on CH6 or higher: map %c 6 (then cfg save)\r\n", 'e' + i);
            }
            if (btns[i].out != lastBtn[i])
            {
                lastBtn[i] = btns[i].out;
                bool t = cfg.toggle[i];
                kftCliPrint("EVENT BTN %c (CH%u) %s\r\n", 'A' + i, cfg.chan[IN_BTA + i],
                            lastBtn[i] ? (t ? "ON (latched)" : "PRESSED") : (t ? "OFF" : "released"));
            }
        }
    }
}

void AnalogHandset::updateLeds()
{
    for (int i = 0; i < 4; i++)
        digitalWrite(btns[i].led, (outOverride[i] >= 0 ? outOverride[i] : btns[i].out) ? HIGH : LOW);
    digitalWrite(KFT_PIN_LED_WIFI, (outOverride[4] >= 0 ? outOverride[4] : (int)InBindingMode) ? HIGH : LOW);   // "LED_WIFI" = bind-mode indicator
    if (outOverride[5] >= 0) digitalWrite(GPIO_PIN_LED, outOverride[5] ? HIGH : LOW);                           // "Power_LED" manual test
}

void AnalogHandset::handleInput()
{
    if (!started) return;
    kftCliPoll();

    uint32_t nowUs = micros();
    if ((uint32_t)(nowUs - lastSampleUs) >= KFT_SAMPLE_INTERVAL_US)
    {
        lastSampleUs = nowUs;
        sampleAll();
        pinWatchPoll();
        updateLeds();
        RCdataLastRecv = micros();
        if (RCdataCallback) RCdataCallback();

        if (kftCliChatActive())
        {
            // while chatting, also announce stick movements (switches/buttons already print EVENT lines)
            static uint16_t lastCh[ST_COUNT];
            static uint32_t lastT[ST_COUNT];
            static bool haveBase = false;
            uint32_t tn = millis();
            for (int i = 0; i < ST_COUNT; i++)
            {
                uint8_t ch = cfg.chan[stickInput[i]];
                uint16_t v = ChannelData[ch - 1];
                if (!haveBase) { lastCh[i] = v; lastT[i] = tn; continue; }
                int d = (int)v - (int)lastCh[i];
                if ((d >= 50 || d <= -50) && (tn - lastT[i]) >= 400)
                {
                    kftCliPrint("EVENT STICK %s (CH%u) -> %u us\r\n", inName[stickInput[i]], (unsigned)ch, (unsigned)CRSF_to_US(v));
                    lastCh[i] = v; lastT[i] = tn;
                }
            }
            haveBase = true;
        }
        {
            static uint32_t lastStream = 0;
            uint32_t ms = millis();
            if (kftCliStreamEnabled() && !kftCliStreamRaw()) quietStream(ms);
            else if (kftCliStreamEnabled() && (ms - lastStream) >= 200)
            {
                lastStream = ms;
                kftCliPrint("RAW rx:%4d ry:%4d lx:%4d ly:%4d | CH1-16 %4u %4u %4u %4u %4u %4u %4u %4u %4u %4u %4u %4u %4u %4u %4u %4u | LQ:%u RSSI:%d dBm\r\n",
                      (int)((sticks[ST_RX].filt16 + 8) >> 4), (int)((sticks[ST_RY].filt16 + 8) >> 4),
                      (int)((sticks[ST_LX].filt16 + 8) >> 4), (int)((sticks[ST_LY].filt16 + 8) >> 4),
                      ChannelData[0], ChannelData[1], ChannelData[2], ChannelData[3],
                      ChannelData[4], ChannelData[5], ChannelData[6], ChannelData[7],
                      ChannelData[8], ChannelData[9], ChannelData[10], ChannelData[11],
                      ChannelData[12], ChannelData[13], ChannelData[14], ChannelData[15],
                      lastLQ, (int)(int8_t)lastRssi);
            }
        }
#if defined(KFT_STICK_DEBUG)
        static uint32_t lastDump = 0;
        uint32_t ms = millis();
        if (ms - lastDump >= 200)
        {
            lastDump = ms;
            DBGLN("RAW RX:%d RY:%d LX:%d LY:%d | CH %u %u %u %u | SW %u %u %u %u | BTN %u%u%u%u",
                  (int)((sticks[ST_RX].filt16 + 8) >> 4), (int)((sticks[ST_RY].filt16 + 8) >> 4),
                  (int)((sticks[ST_LX].filt16 + 8) >> 4), (int)((sticks[ST_LY].filt16 + 8) >> 4),
                  ChannelData[0], ChannelData[1], ChannelData[2], ChannelData[3],
                  ChannelData[4], ChannelData[5], ChannelData[6], ChannelData[7],
                  btns[0].state, btns[1].state, btns[2].state, btns[3].state);
        }
#endif
    }

    // Behave like a CRSF handset that has just been plugged in: after a short
    // start-up delay report "connected" and a model-id update so that ELRS leaves
    // the awaitingModelId state and starts transmitting.
    if (!controllerConnected && (millis() - beginMs) >= KFT_CONNECT_DELAY_MS)
    {
        controllerConnected = true;
        if (connected) connected();
        if (RecvModelUpdate) RecvModelUpdate();
    }
}

#endif
