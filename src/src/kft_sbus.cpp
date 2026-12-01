#include "KftSbus.h"

#if defined(TARGET_RX_KFT_F405)

#if !defined(KFT_TXT_SBUS_PIN)
#define KFT_TXT_SBUS_PIN "H2 pin 3 = PA2"
#endif
#include <stdio.h>
#include <string.h>
#if !defined(KFT_MCU_H743)
#include "stm32f4xx.h"
#endif

// PA2 = TIM2_CH3 (AF1).  TIM2 runs at 100 kHz overflow; every update event DMA1 stream 1 (channel 3 = TIM2_UP)
// copies the next word into GPIOA->BSRR (see below).
static uint8_t   levels[KFT_SBUS_BITS];
static uint8_t   frame[KFT_SBUS_FRAME_BYTES];
static uint8_t   lastFrame[KFT_SBUS_FRAME_BYTES];
static uint8_t   fill = 0;
static bool      ready = false, active = false;
static uint32_t  startMs = 0, framesSent = 0, framesSkipped = 0, timClk = 0;
static uint16_t  arrHigh = 0;
static bool      sticksHold = false, testOn = false, rawNext = false;
static uint16_t  gh[16][3];
static uint8_t   gcount = 0;
static uint32_t  evWin[16], evLast[16];
static uint8_t   evCnt[16];
static bool      evMute[16], evMuteMsg[16];
static bool      mapOn = true, watchOn = false, havePrev = false;
static uint16_t  outPrev[16];
static uint16_t  pendNew[16];
static uint16_t  pendOld[16];
static bool      pend[16];
static uint32_t  lastRep[16];

// scale to 1050/1550/1950, hold values whose change is below the noise gate, queue real changes for "sbus watch"
static void conditionFrame()
{
    uint16_t ch[16];
    kftSbusUnpack(frame, ch);
    // glitch filter: median of the last three frames (a one-packet glitch never reaches the flight controller)
    for (int i = 0; i < 16; i++)
    {
        gh[i][2] = gh[i][1]; gh[i][1] = gh[i][0]; gh[i][0] = ch[i];
        if (gcount >= 2)
        {
            uint16_t a = gh[i][0], b = gh[i][1], c3 = gh[i][2];
            ch[i] = (a > b) ? ((b > c3) ? b : ((a > c3) ? c3 : a)) : ((a > c3) ? a : ((b > c3) ? c3 : b));
        }
    }
    if (gcount < 2) gcount++;
    if (testOn)                                   // fixed pattern: every channel mid, independent of the transmitter
    {
        for (int i = 0; i < 16; i++) { ch[i] = kftSbusMapValue(992, mapOn); outPrev[i] = ch[i]; }
        havePrev = true;
        kftSbusPack(frame, ch);
        return;
    }
    for (int i = 0; i < 16; i++)
    {
        uint16_t sv = kftSbusMapValue((sticksHold && i < 4) ? 992 : ch[i], mapOn);
        int gate = (i < 4) ? KFT_SBUS_GATE_STICK : KFT_SBUS_GATE;
        if (havePrev)
        {
            int d = (int)sv - (int)outPrev[i];
            if (d < gate && d > -gate) sv = outPrev[i];
            else if (watchOn)
            {
                if (!pend[i]) pendOld[i] = outPrev[i];
                pend[i] = true; pendNew[i] = sv;
            }
        }
        outPrev[i] = sv;
        ch[i] = sv;
    }
    havePrev = true;
    kftSbusPack(frame, ch);
}

bool kftSbusPollChange(int *c, int *oldUs, int *newUs)
{
    uint32_t now = millis();
    for (int i = 0; i < 16; i++)
    {
        if (evMute[i])
        {
            if (pend[i]) { pend[i] = false; evLast[i] = now; }
            else if (now - evLast[i] > 3000) { evMute[i] = false; evCnt[i] = 0; }
            continue;
        }
        if (pend[i] && (now - lastRep[i]) >= 200)
        {
            if (now - evWin[i] > 2000) { evWin[i] = now; evCnt[i] = 0; }
            if (++evCnt[i] >= 6)
            {
                evMute[i] = true; evLast[i] = now; pend[i] = false;
                *c = i + 1; *oldUs = -1; *newUs = -1; return true;      // one-time "unstable" message
            }
            *c = i + 1; *oldUs = kftSbusToUs(pendOld[i]); *newUs = kftSbusToUs(pendNew[i]);
            pend[i] = false; lastRep[i] = now;
            return true;
        }
    }
    return false;
}
void kftSbusSetSticksHold(bool on) { sticksHold = on; havePrev = false; }
void kftSbusSetTest(bool on) { testOn = on; havePrev = false; }
void kftSbusSetMap(bool on) { mapOn = on; havePrev = false; }
void kftSbusSetWatch(bool on) { watchOn = on; for (int i = 0; i < 16; i++) pend[i] = false; }

#if defined(KFT_MCU_H743)
// ---------------------------------------------------------------------------------------------------------
// H743 receiver (Update 33): SBUS on PB10 (H2 pin 1) = USART3 TX, 100000 baud 8E2.  The H743 USART can invert its
// TX line itself (CR2.TXINV), so a normal UART write produces standard inverted SBUS (idle LOW) - no timer/DMA trick.
// "sbus-n" (non-inverted, UART level) simply leaves TXINV off.
// ---------------------------------------------------------------------------------------------------------
static HardwareSerial sbusUart(PB11, KFT_SBUS_PIN);         // RX pin unused (PB11 not connected), TX = PB10
static bool sbusInvert = true;
#define SBUS_GPIO   GPIOB
#define SBUS_BIT    10

static bool txBusy()
{
    // bytes still waiting in the Arduino TX buffer, or the last byte still shifting out
    return (sbusUart.availableForWrite() < (SERIAL_TX_BUFFER_SIZE - 1)) || !(KFT_SBUS_USART->ISR & USART_ISR_TC);
}

static void finishIfDone()
{
    if (active && !txBusy()) active = false;
    if (active && (millis() - startMs) > 10) active = false;  // never stay "busy" forever
}

void kftSbusBegin(bool invert)
{
    sbusInvert = invert;
    sbusUart.begin(100000, SERIAL_8E2);
    KFT_SBUS_USART->CR1 &= ~USART_CR1_UE;
    if (invert) KFT_SBUS_USART->CR2 |= USART_CR2_TXINV; else KFT_SBUS_USART->CR2 &= ~USART_CR2_TXINV;
    KFT_SBUS_USART->CR1 |= USART_CR1_UE;
    timClk = HAL_RCC_GetPCLK1Freq();                         // USART3 kernel clock (D2PCLK1)
    arrHigh = 0;
    ready = true;
}

static void startFrame()
{
    if (!rawNext) conditionFrame();
    rawNext = false;
    memcpy(lastFrame, frame, sizeof(frame));
    sbusUart.write(frame, KFT_SBUS_FRAME_BYTES);
    startMs = millis();
    active = true;
    framesSent++;
}
#else
// PA2 = TIM2_CH3 (AF1).  TIM2 raises an update event every 10 us (= one SBUS bit); on every update event DMA1 stream 1
// (channel 3 = TIM2_UP) copies the next 16-bit word into TIM2->CCR3.  PWM mode 1: CCR3 = 0 -> pin LOW,
// CCR3 = ARR+1 -> pin HIGH.  (DMA1 can only reach APB1 peripherals, NOT the GPIO registers - so the compare
// register is the thing we write, not GPIO BSRR.)  The timer is hardware-reset before every frame: a stale DMA
// request left over from the previous frame used to make the first transfer fire at once, the whole frame came out
// one bit early and the 'start bit' was only a 0.27 us spike (sbus selftest of Update 20 reported exactly that).
static uint16_t  ccr[KFT_SBUS_BITS];
static uint32_t  timPer = 840;

static void idleLow()
{
    TIM2->CR1 &= ~TIM_CR1_CEN;
    TIM2->DIER &= ~TIM_DIER_UDE;
    TIM2->CCMR2 = (TIM2->CCMR2 & ~(TIM_CCMR2_OC3M | TIM_CCMR2_OC3PE)) | (4u << TIM_CCMR2_OC3M_Pos);   // force inactive = LOW
    TIM2->CCR3 = 0;
}

static void finishIfDone()
{
    if (!active) return;
    bool dmaDone = !(DMA1_Stream1->CR & DMA_SxCR_EN);
    if (dmaDone || (millis() - startMs) > 10)
    {
        DMA1_Stream1->CR &= ~DMA_SxCR_EN;
        idleLow();
        active = false;
    }
}

void kftSbusBegin(bool)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_DMA1EN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    (void)RCC->APB1ENR;

    // PA2: alternate function 1 (TIM2_CH3), push-pull, fast, no pull
    GPIOA->MODER   = (GPIOA->MODER   & ~(3u << 4)) | (2u << 4);
    GPIOA->OTYPER &= ~(1u << 2);
    GPIOA->OSPEEDR = (GPIOA->OSPEEDR & ~(3u << 4)) | (2u << 4);
    GPIOA->PUPDR  &= ~(3u << 4);
    GPIOA->AFR[0]  = (GPIOA->AFR[0]  & ~(0xFu << 8)) | (1u << 8);

    // timer clock = 2 x PCLK1 when the APB1 prescaler is not 1
    uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
    timClk = ((RCC->CFGR & RCC_CFGR_PPRE1) >= RCC_CFGR_PPRE1_DIV2) ? pclk1 * 2 : pclk1;
    timPer = (timClk + 50000) / 100000;                     // timer ticks per SBUS bit (10 us)
    arrHigh = (uint16_t)timPer;                              // CCR >= ARR+1 -> output always high
    TIM2->CR1  = 0;
    TIM2->PSC  = 0;
    TIM2->ARR  = timPer - 1;
    TIM2->CCER = TIM_CCER_CC3E;
    idleLow();
    ready = true;
}

static void startFrame()
{
    if (!rawNext) conditionFrame();
    rawNext = false;
    memcpy(lastFrame, frame, sizeof(frame));
    kftSbusEncodeLevels(frame, KFT_SBUS_FRAME_BYTES, levels);
    for (uint16_t i = 0; i < KFT_SBUS_BITS; i++) ccr[i] = levels[i] ? arrHigh : 0;

    idleLow();
    DMA1_Stream1->CR &= ~DMA_SxCR_EN;
    while (DMA1_Stream1->CR & DMA_SxCR_EN) {}
    // hardware reset of TIM2 = no stale update flag / DMA request can survive from the previous frame
    RCC->APB1RSTR |= RCC_APB1RSTR_TIM2RST;
    RCC->APB1RSTR &= ~RCC_APB1RSTR_TIM2RST;
    TIM2->PSC   = 0;
    TIM2->ARR   = timPer - 1;
    TIM2->CCMR2 = (6u << TIM_CCMR2_OC3M_Pos);                // PWM mode 1, no preload
    TIM2->CCR3  = ccr[0];                                    // first bit (start bit, pin HIGH)
    TIM2->EGR   = TIM_EGR_UG;                                // load ARR (no DMA request: UDE is still 0, output still disabled)
    TIM2->SR    = 0;

    DMA1->LIFCR = DMA_LIFCR_CFEIF1 | DMA_LIFCR_CDMEIF1 | DMA_LIFCR_CTEIF1 | DMA_LIFCR_CHTIF1 | DMA_LIFCR_CTCIF1;
    DMA1_Stream1->PAR  = (uint32_t)&TIM2->CCR3;
    DMA1_Stream1->M0AR = (uint32_t)&ccr[1];
    DMA1_Stream1->NDTR = KFT_SBUS_BITS - 1;
    DMA1_Stream1->FCR  = 0;
    DMA1_Stream1->CR   = (3u << DMA_SxCR_CHSEL_Pos) | (2u << DMA_SxCR_PL_Pos) | (1u << DMA_SxCR_MSIZE_Pos) |
                         (1u << DMA_SxCR_PSIZE_Pos) | DMA_SxCR_MINC | (1u << DMA_SxCR_DIR_Pos);   // mem -> periph, 16 bit
    DMA1_Stream1->CR |= DMA_SxCR_EN;
    TIM2->DIER  = TIM_DIER_UDE;
    TIM2->CCER  = TIM_CCER_CC3E;                             // pin goes HIGH now (start bit) ...
    TIM2->CR1   = TIM_CR1_CEN;                               // ... and the first update event comes exactly 10 us later
    startMs = millis();
    active = true;
    framesSent++;
}

#endif

namespace {
class SbusPort : public Stream
{
public:
    int available() override { return 0; }
    int read() override { return -1; }
    int peek() override { return -1; }
    void flush() override {}
    int availableForWrite() override
    {
        finishIfDone();
        return (ready && !active) ? 64 : 0;
    }
    size_t write(uint8_t b) override
    {
        if (!ready) return 1;
        finishIfDone();
        if (active) { if (fill == 0) framesSkipped++; return 1; }
        frame[fill++] = b;
        if (fill == KFT_SBUS_FRAME_BYTES) { fill = 0; startFrame(); }
        return 1;
    }
    size_t write(const uint8_t *buf, size_t n) override
    {
        for (size_t i = 0; i < n; i++) write(buf[i]);
        return n;
    }
};
}

Stream &kftSbusPort()
{
    static SbusPort port;
    return port;
}

void kftSbusReport(char *out, size_t cap)
{
    int n = snprintf(out, cap,
#if defined(KFT_MCU_H743)
        "sbus output : %s SBUS, 100000 baud 8E2, on " KFT_TXT_SBUS_PIN " (USART3, inversion done inside the STM32H743 - no inverter needed)\r\n"
        "uart clock  : %lu Hz (%u)\r\n"
#else
        "sbus output : standard inverted SBUS, 100000 baud 8E2, idle LOW, on PA2 (H2 pin 3), generated by TIM2+DMA1 (no inverter needed)\r\n"
        "timer clock : %lu Hz  ticks per bit %u (exactly 100 kHz when 840)\r\n"
#endif
        "frames      : sent %lu   skipped (line busy) %lu\r\n"
        "scaling     : %s   noise gate %d units (5 us), sticks %d (15 us)   CH1-4 %s   watch %s   test pattern %s\r\n",
#if defined(KFT_MCU_H743)
        sbusInvert ? "standard inverted (idle LOW)" : "NON-inverted (UART level, idle HIGH)",
#endif
        (unsigned long)timClk, (unsigned)arrHigh, (unsigned long)framesSent, (unsigned long)framesSkipped,
        mapOn ? "ON  low/mid/high -> PWM 1051 / 1551 / 1951" : "OFF (raw CRSF values)", KFT_SBUS_GATE, KFT_SBUS_GATE_STICK, sticksHold ? "FROZEN at mid" : "live", watchOn ? "on" : "off", testOn ? "ON (all channels fixed at mid)" : "off");
    if (n < 0 || (size_t)n >= cap) return;
    if (framesSent == 0) { snprintf(out + n, cap - n, "last frame   : none yet (SBUS frames start when the link is CONNECTED)\r\n"); return; }
    uint16_t ch[16];
    kftSbusUnpack(lastFrame, ch);
    n += snprintf(out + n, cap - n, "last frame   : %02X |", lastFrame[0]);
    for (int i = 1; i < 24 && (size_t)n < cap - 8; i++) n += snprintf(out + n, cap - n, " %02X", lastFrame[i]);
    if ((size_t)n < cap - 40) n += snprintf(out + n, cap - n, " | flags %02X end %02X\r\nchannels us  :", lastFrame[23], lastFrame[24]);
    for (int i = 0; i < 16 && (size_t)n < cap - 8; i++)
    {
        n += snprintf(out + n, cap - n, " %d", kftSbusToUs(ch[i]));
    }
    if ((size_t)n < cap - 3) snprintf(out + n, cap - n, "\r\n");
}


// ------------------------------------------------------------------------------------------------------
// Self-test: sends one known test frame and reads the REAL voltage on PA2 back (GPIO input register) with the
// CPU cycle counter, then decodes it as inverted 8E2 SBUS. No scope needed. Interrupts are off for ~5 ms.
void kftSbusSelfTest(char *out, size_t cap)
{
    if (!ready) { snprintf(out, cap, "SBUS is not selected (type proto sbus first)\r\n"); return; }
    uint32_t t0 = millis();
    while (active && (millis() - t0) < 30) finishIfDone();
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    uint16_t want[16];
    for (int i = 0; i < 16; i++) want[i] = 200 + i * 100;
    uint8_t f[KFT_SBUS_FRAME_BYTES]; memset(f, 0, sizeof(f)); f[0] = 0x0F;
    kftSbusPack(f, want);

    static uint32_t cyc[400]; static uint8_t lv[400];
    int n = 0;
#if defined(KFT_MCU_H743)
    if (!sbusInvert) { snprintf(out, cap, "selftest checks the standard (inverted) SBUS only - type  proto sbus  first\r\n"); return; }
    sbusUart.flush();
    uint8_t idle = (SBUS_GPIO->IDR >> SBUS_BIT) & 1, last = idle;
#else
    uint8_t idle = (GPIOA->IDR >> 2) & 1, last = idle;
#endif
    uint32_t lim = (SystemCoreClock / 1000) * 5;
    __disable_irq();
    memcpy(frame, f, sizeof(f)); rawNext = true;
    uint32_t s0 = DWT->CYCCNT;
#if defined(KFT_MCU_H743)
    // interrupts are off, so the bytes are written straight into the USART data register here
    memcpy(lastFrame, frame, sizeof(frame)); rawNext = false; framesSent++;
    int sent = 0;
    while ((DWT->CYCCNT - s0) < lim)
    {
        if (sent < KFT_SBUS_FRAME_BYTES && (KFT_SBUS_USART->ISR & USART_ISR_TXE_TXFNF)) KFT_SBUS_USART->TDR = f[sent++];
        uint8_t v = (SBUS_GPIO->IDR >> SBUS_BIT) & 1;
        if (v != last) { if (n < 400) { cyc[n] = DWT->CYCCNT - s0; lv[n] = v; n++; } last = v; }
    }
#else
    startFrame();
    while ((DWT->CYCCNT - s0) < lim)
    {
        uint8_t v = (GPIOA->IDR >> 2) & 1;
        if (v != last) { if (n < 400) { cyc[n] = DWT->CYCCNT - s0; lv[n] = v; n++; } last = v; }
    }
#endif
    __enable_irq();
    t0 = millis();
    while (active && (millis() - t0) < 30) finishIfDone();

    int len = snprintf(out, cap, "SELFTEST: one test frame sent, the real voltage on the SBUS pin (" KFT_TXT_SBUS_PIN ") was read back.\r\n"
                                 "  idle level before the frame : %s\r\n  transitions seen            : %d\r\n", idle ? "HIGH  (WRONG: should be LOW; something pulls the pin up)" : "LOW (correct)", n);
    if (n == 0)
    {
        snprintf(out + len, cap - len, "  RESULT: FAIL - the pin never changed. The UART output does not reach the pin (firmware) or an external load holds it. Check nothing else is wired to the SBUS pin (" KFT_TXT_SBUS_PIN ").\r\n");
        return;
    }
    uint32_t minw = 0xFFFFFFFF;
    for (int i = 1; i < n; i++) { uint32_t d = cyc[i] - cyc[i - 1]; if (d < minw) minw = d; }
    uint32_t us100 = (uint32_t)(((uint64_t)minw * 100ull) / (SystemCoreClock / 1000000u));
    len += snprintf(out + len, cap - len, "  shortest pulse              : %lu.%02lu us (expected 10.00 = 100000 baud)\r\n", (unsigned long)(us100 / 100), (unsigned long)(us100 % 100));
    {   // first pulse widths in 0.1 us: a good frame starts 100 (start bit) then multiples of 100
        len += snprintf(out + len, cap - len, "  first pulses (0.1 us units) :");
        for (int i = 1; i < n && i < 9; i++) len += snprintf(out + len, cap - len, " %lu", (unsigned long)(((uint64_t)(cyc[i] - cyc[i - 1]) * 10ull) / (SystemCoreClock / 1000000u)));
        len += snprintf(out + len, cap - len, "  (want about 100 or 200...)\r\n");
    }
    uint32_t tb = SystemCoreClock / 100000;
    uint32_t e0 = cyc[0];
    auto levelAt = [&](uint32_t t) -> uint8_t { uint8_t l = idle; for (int i = 0; i < n && cyc[i] <= t; i++) l = lv[i]; return l; };
    uint8_t bytes[KFT_SBUS_FRAME_BYTES]; int serr = 0, perr = 0, terr = 0;
    for (int b = 0; b < KFT_SBUS_FRAME_BYTES; b++)
    {
        int k0 = b * 12;
        if (levelAt(e0 + (uint32_t)(k0 * tb + tb / 2)) != 1) serr++;
        uint8_t v = 0, par = 0;
        for (int i = 0; i < 8; i++) { uint8_t bit = !levelAt(e0 + (uint32_t)((k0 + 1 + i) * tb + tb / 2)); v |= bit << i; par ^= bit; }
        uint8_t pbit = !levelAt(e0 + (uint32_t)((k0 + 9) * tb + tb / 2));
        if (pbit != par) perr++;
        if (levelAt(e0 + (uint32_t)((k0 + 10) * tb + tb / 2)) != 0) terr++;
        if (levelAt(e0 + (uint32_t)((k0 + 11) * tb + tb / 2)) != 0) terr++;
        bytes[b] = v;
    }
    uint16_t got[16]; kftSbusUnpack(bytes, got);
    bool same = true; for (int i = 0; i < 16; i++) if (got[i] != want[i]) same = false;
    bool ok = (bytes[0] == 0x0F) && (bytes[24] == 0) && !serr && !perr && !terr && same;
    len += snprintf(out + len, cap - len, "  decoded 25 bytes            : start-bit errors %d, parity errors %d, stop-bit errors %d\r\n"
                                          "  header 0x%02X (want 0F), footer 0x%02X (want 00), 16 channels %s\r\n",
                    serr, perr, terr, bytes[0], bytes[24], same ? "decoded back EXACTLY as sent" : "DIFFER from what was sent");
    if (ok) snprintf(out + len, cap - len, "  RESULT: PASS - " KFT_TXT_SBUS_PIN " carries a correct standard inverted SBUS frame (100000 baud, 8E2). If Mission Planner still shows nothing, the problem is on the flight-controller side (wrong pad, protocol/inversion setting, ground).\r\n");
    else snprintf(out + len, cap - len, "  RESULT: FAIL - the waveform on " KFT_TXT_SBUS_PIN " is not a correct SBUS frame (see the numbers above). Send me this whole block.\r\n");
}

#endif
