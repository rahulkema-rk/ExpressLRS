#pragma once
// =============================================================================
//  KFT shared console services (TX and RX boards)
//   * UART console on USART1 : PA9 = TX (STM32 -> adapter RX), PA10 = RX, 115200 8N1.
//     Works with any 3.3 V USB-TTL adapter (FTDI, CH340, CP2102) and Tera Term / PuTTY.
//   * Boot log: start-up messages are printed immediately AND remembered, so the `boot`
//     command can show them again later.
//   * E28 / SX1281 radio self-check (SPI chip-revision read) run once after Radio.Begin().
//  Everything is non-blocking.  Not built into the TX *_DEBUG env (ELRS logging owns USART1 there).
// =============================================================================
#include <stdint.h>
#include <stddef.h>

void kftUartBegin(const char *role);            // idempotent; role = "TX" or "RX"
bool kftUartActive();
void kftUartQueue(const char *p, int n);        // queue raw bytes for the UART (drops if full)
void kftUartPoll();                             // flush queue, heartbeat (call every loop)
int  kftUartRead();                             // next received byte or -1
void kftUartNoteInput();                        // user typed something: stop heartbeat
void kftUartMute(bool on);                      // on = all console text is dropped (the UART carries MAVLink instead)
void kftUartRaw(const uint8_t *p, int n);       // queue raw bytes even while muted (MAVLink bridge)
void kftUartSetBaud(uint32_t baud);             // re-open the UART with another baud rate

void kftBootLogf(const char *fmt, ...);         // print now + remember
const char *kftBootLogText();                   // everything remembered so far

void kftRadioBootCheck(bool beginOk);           // call right after Radio.Begin()
void kftRfReport(char *buf, size_t n);          // text for the `rf` command
const char *kftResetCauseText();
void kftRadioPoll();                            // call every main-loop pass: services radio IRQs if DIO1 is high

// Radio packet counters (diagnostics, shown by `rf` / `status`).  Incremented in the radio ISRs.
enum { KFT_C_IRQ_RX = 0,   // RX-done interrupts (any packet incl. CRC errors)
       KFT_C_BADCRC,       // radio reported CRC / timeout error
       KFT_C_PKT_OK,       // packets accepted
       KFT_C_TXDONE,       // transmit-done interrupts
       KFT_C_POLLHIT,      // radio IRQs that only the polling fallback caught (DIO1 interrupt missed them)
       KFT_C_BUSYTO,       // times the E28 BUSY line stayed high > 1 ms (BUSY wire stuck/loaded)
       KFT_C_COUNT };
extern volatile uint32_t kftCnt[KFT_C_COUNT];
extern volatile bool kftPollPause;   // true = timer poll stands aside (rfscan / rssi / cw own the radio)
#define KFT_BUSY_LEVEL() ((GPIO_PIN_BUSY == UNDEF_PIN) ? -1 : (int)digitalRead(GPIO_PIN_BUSY))

// Over-the-air hardware tests (both boards).  Both stop the normal ELRS radio activity: type `reboot` afterwards.
void kftRfCw(uint32_t ms, uint8_t radio = 1);  // blocking: unmodulated 2440 MHz carrier for ms milliseconds (radio 1 or 2)
void kftRfRssi(char *buf, size_t n, uint8_t radio = 1);   // blocking ~1.2 s: listen on 2440 MHz, report instantaneous RSSI

// H743 receiver (KFT_RX_MAV_ON_H2): the MAVLink bridge has its own UART on header H2 (PA2 TX / PA3 RX, USART2),
// so the console on PA9/PA10 stays usable while the bridge runs.  Non-blocking, 2 KB transmit ring.
void kftMavPortBegin(uint32_t baud);
void kftMavPortEnd();
int  kftMavPortRead();
void kftMavPortWrite(const uint8_t *p, int n);
void kftMavPortPoll();
