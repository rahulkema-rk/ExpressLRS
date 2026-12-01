// KFT receiver: standard (inverted) SBUS output WITHOUT an external inverter.
//   F405 board: PA2 (H2 pin 3), timer+DMA bit stream (below).   H743 board (Update 33): PB10 (H2 pin 1), USART3 with TXINV.
//
// The STM32F405 UART cannot invert its TX line, so the SBUS frame is turned into a bit stream in software
// and played out on PA2 by timer TIM2 + DMA1 (stream 1, channel 3): one DMA transfer per bit, 100000 bit/s,
// no CPU load while the 25-byte frame (3 ms) goes out.  Frame format: 100000 baud, 8 data bits, even parity,
// 2 stop bits, line idle LOW (= standard Futaba SBUS levels, 3.3 V).
#pragma once
#include <stdint.h>
#include <stddef.h>

#define KFT_SBUS_FRAME_BYTES 25
#define KFT_SBUS_BITS        (KFT_SBUS_FRAME_BYTES * 12)     // start + 8 data + parity + 2 stop per byte

// Pure function (no hardware): line level of every bit of an inverted 8E2 frame.  1 = pin HIGH, 0 = pin LOW.
// UART level: start 0, data LSB first, even parity, stop 1 1.  SBUS line level = NOT(UART level).
static inline uint16_t kftSbusEncodeLevels(const uint8_t *bytes, uint8_t n, uint8_t *levels)
{
    uint16_t k = 0;
    for (uint8_t i = 0; i < n; i++)
    {
        uint8_t b = bytes[i], ones = 0;
        levels[k++] = 1;                                     // start bit (UART 0 -> pin high)
        for (uint8_t j = 0; j < 8; j++)
        {
            uint8_t bit = (b >> j) & 1;
            ones += bit;
            levels[k++] = bit ? 0 : 1;                       // data bit, inverted
        }
        levels[k++] = (ones & 1) ? 0 : 1;                    // even parity bit (UART parity = ones&1), inverted
        levels[k++] = 0;                                     // stop bit 1 (UART 1 -> pin low)
        levels[k++] = 0;                                     // stop bit 2
    }
    return k;
}

// ---- output conditioning (pure functions, no hardware) ----
// ArduPilot reads an SBUS value v as  PWM = v * 5/8 + 875.  The transmitter sends CRSF values 172 / 992 / 1811
// (low / mid / high).  We re-map them so that ArduPilot / Mission Planner sees PWM 1050 / 1550 / 1950.
#define KFT_SBUS_PWM_MIN 1051
#define KFT_SBUS_PWM_MID 1551
#define KFT_SBUS_PWM_MAX 1951
#define KFT_SBUS_GATE_STICK 24    // CH1-4 (analog sticks): 15 us
#define KFT_SBUS_LO 191   // CRSF value of 1000 us (what the TX sends for "low")
#define KFT_SBUS_HI 1792  // CRSF value of 2000 us
#define KFT_SBUS_GATE    8        // SBUS units (= 5 us): smaller changes are treated as noise and not output

// CRSF 11-bit value (172..1811, 992 = centre; below 100 = "never received") -> SBUS 11-bit value
static inline uint16_t kftSbusMapValue(uint16_t v, bool mapOn)
{
    if (v < 100) v = 992;                                    // channel never received (CH13..16): centre
    if (!mapOn) return v;
    if (v < KFT_SBUS_LO) v = KFT_SBUS_LO;
    if (v > KFT_SBUS_HI) v = KFT_SBUS_HI;
    int pwm = (v <= 992) ? KFT_SBUS_PWM_MIN + ((int)(v - KFT_SBUS_LO) * (KFT_SBUS_PWM_MID - KFT_SBUS_PWM_MIN)) / (992 - KFT_SBUS_LO)
                         : KFT_SBUS_PWM_MID + ((int)(v - 992) * (KFT_SBUS_PWM_MAX - KFT_SBUS_PWM_MID)) / (KFT_SBUS_HI - 992);
    return (uint16_t)(((pwm - 875) * 8 + 2) / 5);
}
static inline int kftSbusToUs(uint16_t sv) { return (int)(sv * 5 / 8 + 875); }

// frame bytes 1..22 hold 16 x 11 bit, LSB first
static inline void kftSbusUnpack(const uint8_t *frame, uint16_t *ch)
{
    uint32_t acc = 0; int bits = 0, idx = 1;
    for (int i = 0; i < 16; i++)
    {
        while (bits < 11) { acc |= (uint32_t)frame[idx++] << bits; bits += 8; }
        ch[i] = acc & 0x7FF; acc >>= 11; bits -= 11;
    }
}
static inline void kftSbusPack(uint8_t *frame, const uint16_t *ch)
{
    uint32_t acc = 0; int bits = 0, idx = 1;
    for (int i = 0; i < 16; i++)
    {
        acc |= (uint32_t)(ch[i] & 0x7FF) << bits; bits += 11;
        while (bits >= 8) { frame[idx++] = acc & 0xFF; acc >>= 8; bits -= 8; }
    }
}

#if defined(TARGET_RX_KFT_F405)
#include <Arduino.h>
bool kftSbusPollChange(int *ch, int *oldUs, int *newUs);     // next output change (SBUS watch), false if none
void kftSbusSetMap(bool on);
void kftSbusSetWatch(bool on);
void kftSbusSelfTest(char *out, size_t cap);   // reads PA2 back while one test frame is sent
void kftSbusSetTest(bool on);         // fixed all-mid pattern (isolates ArduPilot / wiring from the radio data)
void kftSbusSetSticksHold(bool on);   // CH1-4 frozen at mid (isolation test)
Stream &kftSbusPort();                                       // the Stream object SerialSBUS writes its frames to
void kftSbusBegin(bool invert = true);                       // F405: PA2/TIM2/DMA1 (always inverted).  H743: USART3 on PB10, TXINV = invert
void kftSbusReport(char *out, size_t cap);                   // counters + last frame decoded to microseconds
#endif
