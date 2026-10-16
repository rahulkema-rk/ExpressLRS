#include "KftConsole.h"

#if defined(TARGET_TX_KFT_T12) || defined(TARGET_RX_KFT_F405)

#include <Arduino.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "targets.h"
#include "common.h"
#include "SX1280_Regs.h"
#include "SX1280_hal.h"
#include "RFAMP_hal.h"
#include "hwTimer.h"

extern "C" volatile uint8_t kft_clock_status;
extern "C" volatile uint32_t kft_hse_measured_hz;
extern SX1280Hal hal;                           // defined in SX1280.cpp
extern RFAMP_hal RFAMP;                         // defined in SX1280.cpp

// The TX *_DEBUG build lets ELRS own USART1 (PA9/PA10) for its own log output.
#if defined(TARGET_RX_KFT_F405) || (!defined(DEBUG_LOG) && !defined(DEBUG_LOG_VERBOSE))
#define KFT_UART_ENABLED 1
#endif

static char bootLog[1400];
static uint16_t bootLen = 0;

static bool radioChecked = false, radioInitOk = false;
static uint16_t radioRev = 0;

const char *kftBootLogText() { return bootLog; }

const char *kftResetCauseText()
{
    static const char *txt = nullptr;
    static char buf[48];
    if (txt) return txt;
    uint32_t csr = RCC->CSR;
    RCC->CSR |= RCC_CSR_RMVF;                   // clear the flags for the next boot
    if (csr & RCC_CSR_IWDGRSTF) txt = "independent watchdog";
    else if (csr & RCC_CSR_WWDGRSTF) txt = "window watchdog";
    else if (csr & RCC_CSR_SFTRSTF) txt = "software reset (reboot command)";
    else if (csr & RCC_CSR_PORRSTF) txt = "power-on";
    else if (csr & RCC_CSR_BORRSTF) txt = "brown-out";
    else if (csr & RCC_CSR_PINRSTF) txt = "reset pin / button";
    else { snprintf(buf, sizeof(buf), "unknown (CSR=0x%08lX)", (unsigned long)csr); txt = buf; }
    return txt;
}

#if defined(KFT_UART_ENABLED)

static HardwareSerial kftUart(PA10, PA9);       // RX, TX  (USART1)
static bool uartUp = false;
static bool userTyped = false;
static bool uartMuted = false;
static char uRing[2048];
static uint16_t uHead = 0, uTail = 0;

static uint16_t uUsed() { return (uint16_t)((uHead + sizeof(uRing) - uTail) % sizeof(uRing)); }

bool kftUartActive() { return uartUp; }

static void uPush(const char *p, int n)
{
    if (n >= (int)(sizeof(uRing) - uUsed())) return;
    for (int i = 0; i < n; i++) { uRing[uHead] = p[i]; uHead = (uHead + 1) % sizeof(uRing); }
}

void kftUartQueue(const char *p, int n)
{
    if (!uartUp || uartMuted) return;
    uPush(p, n);
}

void kftUartMute(bool on) { uartMuted = on; }
void kftUartRaw(const uint8_t *p, int n) { if (uartUp) uPush((const char *)p, n); }
void kftUartSetBaud(uint32_t baud) { if (uartUp) { kftUart.flush(); kftUart.end(); kftUart.begin(baud); } }

static void uFlush()
{
    while (uTail != uHead)
    {
        int avail = kftUart.availableForWrite();
        if (avail <= 0) break;
        uint16_t chunk = (uHead > uTail) ? (uHead - uTail) : (sizeof(uRing) - uTail);
        if (chunk > (uint16_t)avail) chunk = (uint16_t)avail;
        size_t w = kftUart.write((const uint8_t *)&uRing[uTail], chunk);
        if (w == 0) break;
        uTail = (uTail + w) % sizeof(uRing);
    }
}

void kftUartNoteInput() { userTyped = true; }
int kftUartRead() { return uartUp ? kftUart.read() : -1; }

void kftUartPoll()
{
    if (!uartUp) return;
    uFlush();
    if (uartMuted) return;
    // Heartbeat for the first minute so an empty terminal can never be mistaken for a dead board.
    static uint32_t next = 5000;
    uint32_t now = millis();
    if (!userTyped && now < 65000UL && now >= next)
    {
        next = now + 5000;
        char b[64];
        int n = snprintf(b, sizeof(b), "[%2lu s] alive - press Enter, type help\r\n", (unsigned long)(now / 1000));
        kftUartQueue(b, n);
    }
}

#else   // UART disabled in this build

bool kftUartActive() { return false; }
void kftUartQueue(const char *, int) {}
void kftUartPoll() {}
int kftUartRead() { return -1; }
void kftUartNoteInput() {}
void kftUartMute(bool) {}
void kftUartRaw(const uint8_t *, int) {}
void kftUartSetBaud(uint32_t) {}

#endif

void kftBootLogf(const char *fmt, ...)
{
    char b[200];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(b, sizeof(b), fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    if (n > (int)sizeof(b) - 1) n = sizeof(b) - 1;
    if (bootLen + n < sizeof(bootLog) - 1) { memcpy(bootLog + bootLen, b, n); bootLen += n; bootLog[bootLen] = 0; }
    kftUartQueue(b, n);
#if defined(KFT_UART_ENABLED)
    if (uartUp) uFlush();
#endif
}

void kftUartBegin(const char *role)
{
#if defined(KFT_UART_ENABLED)
    if (uartUp) return;
    kftUart.begin(115200);
    uartUp = true;
#endif
    kftBootLogf("\r\n\r\n=== KFT %s boot (ELRS 3.5.0-kft) ===\r\n", role);
    kftBootLogf("STM32 UART OK  (115200 8N1, PA9 = TX, PA10 = RX)\r\n");
    kftBootLogf("reset cause: %s\r\n", kftResetCauseText());
    const char *cs = (kft_clock_status == 1) ? "HSE crystal OK" : (kft_clock_status == 2) ? "HSE missing - running from HSI" : (kft_clock_status == 3) ? "HSE frequency wrong - running from HSI" : "unknown";
    kftBootLogf("clock: %s, HSE measured %lu Hz, SYSCLK %lu Hz\r\n", cs, (unsigned long)kft_hse_measured_hz, (unsigned long)SystemCoreClock);
}

volatile uint32_t kftCnt[KFT_C_COUNT];
static uint16_t radioReads[8];

static bool revStable = false;                 // 8 reads in a row gave the same value
static bool revValid(uint16_t r) { return r != 0 && r != 0xFFFF && revStable; }   // radio answers consistently

void kftRadioBootCheck(bool beginOk)
{
#if defined(TARGET_TX_KFT_T12)
    kftUartBegin("TX");                         // make sure the boot banner comes first
#else
    kftUartBegin("RX");
#endif
    radioInitOk = beginOk;
    uint16_t first = 0; revStable = true;
    for (int i = 0; i < 8; i++)
    {
        uint16_t r = (uint16_t)((hal.ReadRegister(REG_LR_FIRMWARE_VERSION_MSB, SX12XX_Radio_1) << 8) |
                                hal.ReadRegister(REG_LR_FIRMWARE_VERSION_MSB + 1, SX12XX_Radio_1));
        if (i == 0) first = r; else if (r != first) revStable = false;
        radioReads[i] = r;
    }
    radioRev = first;
    radioChecked = true;
    bool spiOk = revValid(radioRev);
    kftBootLogf("E28 RESET: NRESET pulsed on PC13\r\n");
    kftBootLogf("E28 SPI TEST: chip revision 0x%04X -> %s\r\n", radioRev,
                spiOk ? (radioRev == 0xA9B7 ? "PASS (radio answered, 0xA9B7 = normal SX1281)" : "PASS (stable answer, but not the usual 0xA9B7 - judge by the packet counters)") : "FAIL (no answer or unstable reads - check 3V3, GND, NSS PA4, SCK PA5, MISO PA6, MOSI PA7, NRESET PC13)");
    kftBootLogf("E28 8 reads: %04X %04X %04X %04X %04X %04X %04X %04X -> %s\r\n", radioReads[0], radioReads[1], radioReads[2], radioReads[3], radioReads[4], radioReads[5], radioReads[6], radioReads[7], revStable ? "stable" : "UNSTABLE");
    kftBootLogf("E28 INIT: %s\r\n", beginOk ? "PASS" : "FAIL");
    kftBootLogf("E28 pins: BUSY(not used)=%d DIO1 PC15(untrusted)=%d | PA enables TX_EN PB9=%d RX_EN PB8=%d\r\n",
                KFT_BUSY_LEVEL(), (int)digitalRead(GPIO_PIN_DIO1),
                (int)digitalRead(GPIO_PIN_TX_ENABLE), (int)digitalRead(GPIO_PIN_RX_ENABLE));
}


// ---- over-the-air hardware tests ------------------------------------------------------------
static const uint32_t KFT_TEST_FREQ_REG = (uint32_t)(2440000000.0 / FREQ_STEP);   // 2440 MHz

void kftRfCw(uint32_t ms)
{
    kftPollPause = true;
    hwTimer::stop();
    uint8_t zero = 0;
    hal.WriteCommand(SX1280_RADIO_SET_STANDBY, &zero, 1, SX12XX_Radio_All);
    Radio.SetFrequencyReg(KFT_TEST_FREQ_REG);
    Radio.SetOutputPower(-17);                       // same as power level 0 (10 mW class)
    RFAMP.TXenable(SX12XX_Radio_All);
    uint8_t dummy = 0;
    hal.WriteCommand(SX1280_RADIO_SET_TXCONTINUOUSWAVE, &dummy, 0, SX12XX_Radio_All);
    uint32_t t0 = millis();
    while (millis() - t0 < ms) { kftUartPoll(); delay(10); }
    hal.WriteCommand(SX1280_RADIO_SET_STANDBY, &zero, 1, SX12XX_Radio_All);
}

void kftRfRssi(char *buf, size_t n)
{
    kftPollPause = true;
    hwTimer::stop();
    uint8_t zero = 0;
    hal.WriteCommand(SX1280_RADIO_SET_STANDBY, &zero, 1, SX12XX_Radio_All);
    Radio.SetFrequencyReg(KFT_TEST_FREQ_REG);
    Radio.RXnb();
    delay(30);
    int mn = 0, mx = -200, sum = 0;
    const int N = 40;
    for (int i = 0; i < N; i++)
    {
        int r = Radio.GetRssiInst(SX12XX_Radio_1);
        if (r < mn) mn = r;
        if (r > mx) mx = r;
        sum += r;
        delay(25);
    }
    snprintf(buf, n, "rssi @2440 MHz : min %d  avg %d  max %d dBm (%d samples)\r\n"
                     "  ~ -85..-70 = quiet band, radio listening;  stronger than about -60 = a carrier / strong signal nearby\r\n"
                     "  type reboot to return to normal operation\r\n", mn, sum / N, mx, N);
}

// DIO1 (PC15) edge interrupts proved unreliable on the KFT boards, so the radio IRQ is also
// serviced from a 10 kHz timer tick (<=100 us latency, same NVIC priority as EXTI so the two
// can never pre-empt each other). If the EXTI works, the tick simply finds nothing pending.
static HardwareTimer *kftPollTim = nullptr;

volatile bool kftPollPause = false;
static volatile bool kftPollBusy = false;

// The DIO1 and BUSY pins cannot be trusted on these boards (both read the same stuck level), so the radio
// interrupt status is read over SPI every 100 us. Same NVIC priority (14) as the ELRS hwTimer ISR, so a poll can never interrupt a hop/arm command or vice versa.
static void kftPollTick()
{
    if (kftPollBusy || kftPollPause) return;
    kftPollBusy = true;
    uint32_t before = kftCnt[KFT_C_IRQ_RX] + kftCnt[KFT_C_TXDONE];
    SX1280Driver::KftPollIrq();
    if (kftCnt[KFT_C_IRQ_RX] + kftCnt[KFT_C_TXDONE] != before) kftCnt[KFT_C_POLLHIT]++;
    kftPollBusy = false;
}

void kftRadioPoll()
{
    // called from the main loop: just starts the timer the first time, nothing else
    if (kftPollTim) return;
    kftPollTim = new HardwareTimer(TIM7);
    kftPollTim->setOverflow(10000, HERTZ_FORMAT);
    kftPollTim->setInterruptPriority(14, 0);   // same level as the ELRS hwTimer (TIM1): the two can never nest
    kftPollTim->attachInterrupt(kftPollTick);
    kftPollTim->resume();
}

void kftRfReport(char *buf, size_t n)
{
    int w = 0;
    if (!radioChecked) { snprintf(buf, n, "radio not checked yet\r\n"); return; }
    bool spiOk = revValid(radioRev);
    w += snprintf(buf + w, n - w, "radio at boot : SPI chip revision 0x%04X -> %s, init %s\r\n", radioRev, spiOk ? "PASS" : "FAIL", radioInitOk ? "PASS" : "FAIL");
    w += snprintf(buf + w, n - w, "live pins     : BUSY(not used)=%d  DIO1 PC15(untrusted)=%d  TX_EN PB9=%d  RX_EN PB8=%d\r\n",
                  KFT_BUSY_LEVEL(), (int)digitalRead(GPIO_PIN_DIO1),
                  (int)digitalRead(GPIO_PIN_TX_ENABLE), (int)digitalRead(GPIO_PIN_RX_ENABLE));
    w += snprintf(buf + w, n - w, "packets       : rx-irq %lu  bad-crc %lu  accepted %lu  tx-done %lu\r\n",
                  (unsigned long)kftCnt[KFT_C_IRQ_RX], (unsigned long)kftCnt[KFT_C_BADCRC],
                  (unsigned long)kftCnt[KFT_C_PKT_OK], (unsigned long)kftCnt[KFT_C_TXDONE]);
    w += snprintf(buf + w, n - w, "polled irq    : %lu (radio events caught by the 10 kHz SPI poll; normal and expected now)  RCC_BDCR=0x%08lX\r\n",
                  (unsigned long)kftCnt[KFT_C_POLLHIT], (unsigned long)RCC->BDCR);
    w += snprintf(buf + w, n - w, "busy pin      : not used (timed delays); BUSY level shown as -1.  timeouts counted: %lu\r\n", (unsigned long)kftCnt[KFT_C_BUSYTO]);
    w += snprintf(buf + w, n - w, "note          : TX_EN/RX_EN switch quickly while the radio runs; use a scope to see them toggle.\r\n");
    w += snprintf(buf + w, n - w, "                BUSY/DIO1 pins are not used (see UPDATE9 notes). To repeat the SPI test, type reboot.\r\n");
}

#endif
