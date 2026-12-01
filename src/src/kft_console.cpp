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

#if !defined(KFT_TXT_RF1_PINS)
#define KFT_TXT_RF1_PINS  "NSS PA4, NRESET PC13, DIO1 PC15, TX_EN PB9, RX_EN PB8"
#define KFT_TXT_SPI_PINS  "SCK PA5, MISO PA6, MOSI PA7"
#endif

static char bootLog[2048];          // Update 33: room for the two-radio boot lines
static uint16_t bootLen = 0;

static bool radioChecked = false, radioInitOk = false;
static uint16_t radioRev = 0;
static uint16_t radioRev2 = 0;          // H743 boards: second radio (U13)
static bool radioStable2 = false;

const char *kftBootLogText() { return bootLog; }

const char *kftResetCauseText()
{
    static const char *txt = nullptr;
    static char buf[48];
    if (txt) return txt;
#if defined(STM32H7xx)
    uint32_t csr = RCC->RSR;
    RCC->RSR |= RCC_RSR_RMVF;                   // clear the flags for the next boot
    if (csr & RCC_RSR_IWDG1RSTF) txt = "independent watchdog";
    else if (csr & RCC_RSR_WWDG1RSTF) txt = "window watchdog";
    else if (csr & RCC_RSR_SFTRSTF) txt = "software reset (reboot command)";
    else if (csr & RCC_RSR_PORRSTF) txt = "power-on";
    else if (csr & RCC_RSR_BORRSTF) txt = "brown-out";
    else if (csr & RCC_RSR_PINRSTF) txt = "reset pin / button";
    else { snprintf(buf, sizeof(buf), "unknown (RSR=0x%08lX)", (unsigned long)csr); txt = buf; }
#else
    uint32_t csr = RCC->CSR;
    RCC->CSR |= RCC_CSR_RMVF;                   // clear the flags for the next boot
    if (csr & RCC_CSR_IWDGRSTF) txt = "independent watchdog";
    else if (csr & RCC_CSR_WWDGRSTF) txt = "window watchdog";
    else if (csr & RCC_CSR_SFTRSTF) txt = "software reset (reboot command)";
    else if (csr & RCC_CSR_PORRSTF) txt = "power-on";
    else if (csr & RCC_CSR_BORRSTF) txt = "brown-out";
    else if (csr & RCC_CSR_PINRSTF) txt = "reset pin / button";
    else { snprintf(buf, sizeof(buf), "unknown (CSR=0x%08lX)", (unsigned long)csr); txt = buf; }
#endif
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

#if defined(KFT_RX_MAV_ON_H2)
// ---- MAVLink port on header H2 (H743 receiver): PA2 = TX to FC TELEM RX, PA3 = RX from FC TELEM TX ----
static HardwareSerial kftMavUart(KFT_MAV_RX_PIN, KFT_MAV_TX_PIN);   // RX, TX (USART2)
static bool mavUp = false;
static uint8_t mRing[2048];
static uint16_t mHead = 0, mTail = 0;
static uint16_t mUsed() { return (uint16_t)((mHead + sizeof(mRing) - mTail) % sizeof(mRing)); }
void kftMavPortBegin(uint32_t baud) { if (mavUp) kftMavUart.end(); kftMavUart.begin(baud); mavUp = true; mHead = mTail = 0; }
void kftMavPortEnd() { if (mavUp) { kftMavUart.flush(); kftMavUart.end(); } mavUp = false; }
int kftMavPortRead() { return mavUp ? kftMavUart.read() : -1; }
void kftMavPortWrite(const uint8_t *p, int n)
{
    if (!mavUp || n >= (int)(sizeof(mRing) - mUsed())) return;      // full: drop the whole frame (never half a frame)
    for (int i = 0; i < n; i++) { mRing[mHead] = p[i]; mHead = (mHead + 1) % sizeof(mRing); }
    kftMavPortPoll();
}
void kftMavPortPoll()
{
    while (mavUp && mTail != mHead)
    {
        int avail = kftMavUart.availableForWrite();
        if (avail <= 0) break;
        uint16_t chunk = (mHead > mTail) ? (mHead - mTail) : (sizeof(mRing) - mTail);
        if (chunk > (uint16_t)avail) chunk = (uint16_t)avail;
        size_t w = kftMavUart.write(&mRing[mTail], chunk);
        if (w == 0) break;
        mTail = (mTail + w) % sizeof(mRing);
    }
}
#else
void kftMavPortBegin(uint32_t) {}
void kftMavPortEnd() {}
int kftMavPortRead() { return -1; }
void kftMavPortWrite(const uint8_t *, int) {}
void kftMavPortPoll() {}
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
#if !defined(KFT_MCU_H743)
    kftBootLogf("MCU: STM32F405RGT7 (KFT F405 board), firmware KFT Update 33b\r\n");
#endif
#if defined(KFT_MCU_H743)
    kftBootLogf("MCU: STM32H743VGT6 (KFT V2 board), firmware KFT Update 33b\r\n");
#endif
    kftBootLogf("reset cause: %s\r\n", kftResetCauseText());
    const char *cs = (kft_clock_status == 1) ? "HSE crystal OK" : (kft_clock_status == 2) ? "HSE missing - running from HSI" : (kft_clock_status == 3) ? "HSE frequency wrong - running from HSI" : "unknown";
#if defined(KFT_MCU_H743)
    kftBootLogf("clock: %s (8 MHz crystal U26), SYSCLK %lu Hz (expected 400000000)\r\n", cs, (unsigned long)SystemCoreClock);
#else
    kftBootLogf("clock: %s, HSE measured %lu Hz, SYSCLK %lu Hz\r\n", cs, (unsigned long)kft_hse_measured_hz, (unsigned long)SystemCoreClock);
#endif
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
#if defined(KFT_MCU_H743)
    kftBootLogf("RF1 (U2) RESET: NRESET pulsed on PB7\r\n");
    kftBootLogf("RF1 (U2) SPI TEST: chip revision 0x%04X -> %s\r\n", radioRev,
                spiOk ? (radioRev == 0xA9B7 ? "PASS (radio answered, 0xA9B7 = normal SX1281)" : "PASS (stable answer, but not the usual 0xA9B7 - judge by the packet counters)") : "FAIL (no answer or unstable reads - check 3V3_Radio1, GND, " KFT_TXT_SPI_PINS ", " KFT_TXT_RF1_PINS ")");
    kftBootLogf("RF1 8 reads: %04X %04X %04X %04X %04X %04X %04X %04X -> %s\r\n", radioReads[0], radioReads[1], radioReads[2], radioReads[3], radioReads[4], radioReads[5], radioReads[6], radioReads[7], revStable ? "stable" : "UNSTABLE");
    if (GPIO_PIN_NSS_2 != UNDEF_PIN)
    {
        uint16_t r2[8]; bool st2 = true;
        for (int i = 0; i < 8; i++)
        {
            r2[i] = (uint16_t)((hal.ReadRegister(REG_LR_FIRMWARE_VERSION_MSB, SX12XX_Radio_2) << 8) |
                               hal.ReadRegister(REG_LR_FIRMWARE_VERSION_MSB + 1, SX12XX_Radio_2));
            if (r2[i] != r2[0]) st2 = false;
        }
        radioRev2 = r2[0]; radioStable2 = st2;
        bool ok2 = st2 && r2[0] != 0 && r2[0] != 0xFFFF;
        kftBootLogf("RF2 (U13) SPI TEST: chip revision 0x%04X -> %s\r\n", r2[0],
                    ok2 ? "PASS" : "FAIL (no answer or unstable reads - check 3V3_Radio2, GND, " KFT_TXT_RF2_PINS "; if U13 is not fitted build the _SINGLE_RADIO env)");
    }
    else kftBootLogf("RF2 (U13): not used in this build (KFT_SINGLE_RADIO)\r\n");
    kftBootLogf("RADIO INIT (ELRS): %s\r\n", beginOk ? "PASS" : "FAIL (ELRS needs every configured radio to answer)");
    kftBootLogf("RF1 pins: BUSY PE0=%d DIO1 PB5=%d TX_EN PB9=%d RX_EN PB8=%d\r\n",
                KFT_BUSY_LEVEL(), (int)digitalRead(GPIO_PIN_DIO1),
                (int)digitalRead(GPIO_PIN_TX_ENABLE), (int)digitalRead(GPIO_PIN_RX_ENABLE));
    if (GPIO_PIN_NSS_2 != UNDEF_PIN)
        kftBootLogf("RF2 pins: BUSY PC5=%d DIO1 PB0=%d TX_EN PC4=%d RX_EN PB1=%d\r\n",
                    (int)digitalRead(GPIO_PIN_BUSY_2), (int)digitalRead(GPIO_PIN_DIO1_2),
                    (int)digitalRead(GPIO_PIN_TX_ENABLE_2), (int)digitalRead(GPIO_PIN_RX_ENABLE_2));
#else
    kftBootLogf("E28 RESET: NRESET pulsed on PC13\r\n");
    kftBootLogf("E28 SPI TEST: chip revision 0x%04X -> %s\r\n", radioRev,
                spiOk ? (radioRev == 0xA9B7 ? "PASS (radio answered, 0xA9B7 = normal SX1281)" : "PASS (stable answer, but not the usual 0xA9B7 - judge by the packet counters)") : "FAIL (no answer or unstable reads - check 3V3, GND, NSS PA4, SCK PA5, MISO PA6, MOSI PA7, NRESET PC13)");
    kftBootLogf("E28 8 reads: %04X %04X %04X %04X %04X %04X %04X %04X -> %s\r\n", radioReads[0], radioReads[1], radioReads[2], radioReads[3], radioReads[4], radioReads[5], radioReads[6], radioReads[7], revStable ? "stable" : "UNSTABLE");
    kftBootLogf("E28 INIT: %s\r\n", beginOk ? "PASS" : "FAIL");
    kftBootLogf("E28 pins: BUSY(not used)=%d DIO1 PC15(untrusted)=%d | PA enables TX_EN PB9=%d RX_EN PB8=%d\r\n",
                KFT_BUSY_LEVEL(), (int)digitalRead(GPIO_PIN_DIO1),
                (int)digitalRead(GPIO_PIN_TX_ENABLE), (int)digitalRead(GPIO_PIN_RX_ENABLE));
#endif
}


// ---- over-the-air hardware tests ------------------------------------------------------------
static const uint32_t KFT_TEST_FREQ_REG = (uint32_t)(2440000000.0 / FREQ_STEP);   // 2440 MHz

void kftRfCw(uint32_t ms, uint8_t radio)
{
    kftPollPause = true;
    hwTimer::stop();
    uint8_t zero = 0;
    SX12XX_Radio_Number_t rn = (radio == 2 && GPIO_PIN_NSS_2 != UNDEF_PIN) ? SX12XX_Radio_2 : SX12XX_Radio_1;
    hal.WriteCommand(SX1280_RADIO_SET_STANDBY, &zero, 1, SX12XX_Radio_All);
    Radio.SetFrequencyReg(KFT_TEST_FREQ_REG);
    Radio.SetOutputPower(-17);                       // same as power level 0 (10 mW class)
    RFAMP.TXenable(rn);                              // PA of the chosen module only (TX_EN high, RX_EN low)
    uint8_t dummy = 0;
    hal.WriteCommand(SX1280_RADIO_SET_TXCONTINUOUSWAVE, &dummy, 0, rn);
    uint32_t t0 = millis();
    while (millis() - t0 < ms) { kftUartPoll(); delay(10); }
    hal.WriteCommand(SX1280_RADIO_SET_STANDBY, &zero, 1, SX12XX_Radio_All);
}

void kftRfRssi(char *buf, size_t n, uint8_t radio)
{
    SX12XX_Radio_Number_t rn = (radio == 2 && GPIO_PIN_NSS_2 != UNDEF_PIN) ? SX12XX_Radio_2 : SX12XX_Radio_1;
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
        int r = Radio.GetRssiInst(rn);
        if (r < mn) mn = r;
        if (r > mx) mx = r;
        sum += r;
        delay(25);
    }
    snprintf(buf, n, "rssi @2440 MHz (RF%u) : min %d  avg %d  max %d dBm (%d samples)\r\n"
                     "  ~ -85..-70 = quiet band, radio listening;  stronger than about -60 = a carrier / strong signal nearby\r\n"
                     "  type reboot to return to normal operation\r\n", (unsigned)(rn == SX12XX_Radio_2 ? 2 : 1), mn, sum / N, mx, N);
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
#if defined(KFT_MCU_H743) && !defined(KFT_RADIO_POLL)
    // H743 boards: BUSY and DIO1 of both radios are on proper GPIOs, so stock ELRS interrupts are used.
    // The 10 kHz SPI poll of the F405 boards would collide with the DIO1 interrupt on the shared SPI bus.
    return;
#endif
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
#if defined(KFT_MCU_H743)
    w += snprintf(buf + w, n - w, "RF1 (U2)  at boot : chip revision 0x%04X -> %s\r\n", radioRev, spiOk ? "PASS" : "FAIL");
    if (GPIO_PIN_NSS_2 != UNDEF_PIN)
        w += snprintf(buf + w, n - w, "RF2 (U13) at boot : chip revision 0x%04X -> %s\r\n", radioRev2, (radioStable2 && radioRev2 != 0 && radioRev2 != 0xFFFF) ? "PASS" : "FAIL");
    else
        w += snprintf(buf + w, n - w, "RF2 (U13)         : not used (single-radio build)\r\n");
    w += snprintf(buf + w, n - w, "ELRS radio init   : %s\r\n", radioInitOk ? "PASS" : "FAIL");
    w += snprintf(buf + w, n - w, "RF1 live pins     : BUSY PE0=%d  DIO1 PB5=%d  TX_EN PB9=%d  RX_EN PB8=%d\r\n",
                  KFT_BUSY_LEVEL(), (int)digitalRead(GPIO_PIN_DIO1), (int)digitalRead(GPIO_PIN_TX_ENABLE), (int)digitalRead(GPIO_PIN_RX_ENABLE));
    if (GPIO_PIN_NSS_2 != UNDEF_PIN)
        w += snprintf(buf + w, n - w, "RF2 live pins     : BUSY PC5=%d  DIO1 PB0=%d  TX_EN PC4=%d  RX_EN PB1=%d\r\n",
                      (int)digitalRead(GPIO_PIN_BUSY_2), (int)digitalRead(GPIO_PIN_DIO1_2), (int)digitalRead(GPIO_PIN_TX_ENABLE_2), (int)digitalRead(GPIO_PIN_RX_ENABLE_2));
    w += snprintf(buf + w, n - w, "packets           : rx-irq %lu  bad-crc %lu  accepted %lu  tx-done %lu\r\n",
                  (unsigned long)kftCnt[KFT_C_IRQ_RX], (unsigned long)kftCnt[KFT_C_BADCRC],
                  (unsigned long)kftCnt[KFT_C_PKT_OK], (unsigned long)kftCnt[KFT_C_TXDONE]);
    w += snprintf(buf + w, n - w, "busy timeouts     : %lu (BUSY stayed high > 1 ms; should stay 0)\r\n", (unsigned long)kftCnt[KFT_C_BUSYTO]);
    w += snprintf(buf + w, n - w, "note              : DIO1/BUSY interrupts are used directly (no 10 kHz poll on the H743 board).\r\n");
    (void)w;
    return;
#endif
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
