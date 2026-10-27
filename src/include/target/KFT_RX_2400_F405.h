// =============================================================================
//  KFT RX - STM32F405RGT7 + E28-2G4M27SX (SX1281 + 27 dBm PA) - ExpressLRS 3.5.0 RX target
//  Pin map taken from the receiver schematic "RECIEVER_SCHEMATIC" (STM32F405RGT7 block, U2 RF module).
// =============================================================================
#ifndef DEVICE_NAME
#define DEVICE_NAME "KFT 2400 RX"
#endif

#define TARGET_RX_KFT_F405      1

// Crystal U26 is 8 MHz -> HSE_VALUE=8000000 in kft_rx.ini (clock code shared with the TX board).

// ---------------------------------------------------------------------------
//  2.4 GHz radio module U2 (E28-2G4M27SX) on SPI1 - same pins as the KFT T12 transmitter
// ---------------------------------------------------------------------------
#define GPIO_PIN_NSS            PA4     // CS_RF1      (U2 pin 6)
#define GPIO_PIN_MOSI           PA7     // MOSI_RF     (U2 pin 4)
#define GPIO_PIN_MISO           PA6     // MISO_RF     (U2 pin 3)
#define GPIO_PIN_SCK            PA5     // SCK_RF      (U2 pin 5)
#define GPIO_PIN_RST            PC13    // NRESET_RF1  (U2 pin 11)
// BUSY / DIO1 wiring options (default = the PC14/PC15 pins of the carrier PCB, which are NOT usable on the KFT STM32 core
// module because a 32.768 kHz crystal sits on them: BUSY and DIO1 then read the same stuck level).
//   default                      : BUSY not used (ELRS timed delays) + radio flags polled over SPI every 100 us   -> works as-is
//   -D KFT_PC14_PC15_FREE        : use real BUSY=PC14 and DIO1=PC15 (after the 32.768 kHz crystal is removed)
//   -D KFT_BUSY_DIO1_ON_PB6_PB5  : flying wires E28 BUSY -> PB6 and E28 DIO1 -> PB5 (the pins your TX_DONE / RX_DONE test used
//                                  were BUSY=PB8, DIO1=PB5; PB8 is RX_EN here, so BUSY goes to PB6)
#if defined(KFT_BUSY_DIO1_ON_PB6_PB5)
#define GPIO_PIN_BUSY           PB6
#define GPIO_PIN_DIO1           PB5
#elif defined(KFT_PC14_PC15_FREE)
#define GPIO_PIN_BUSY           PC14
#define GPIO_PIN_DIO1           PC15
#else
#define GPIO_PIN_BUSY           UNDEF_PIN
#define GPIO_PIN_DIO1           PC15
#endif

// !! HARDWARE NOTE: on the receiver schematic the nets TXEN_RF1 (U2 pin 9, TX_EN) and RXEN_RF1  -  DONE
// !! (U2 pin 8, RX_EN) are NOT connected to any STM32 pin (PB8/PB9 are marked "no connect").    -  DONE 
// !! The E28-2G4M27SX needs both driven (PA / LNA enable, active high).  Fix on the PCB: wire   -  DONE
// !! PB9 -> U2 pin 9 (TX_EN) and PB8 -> U2 pin 8 (RX_EN).  The firmware already drives these pins. - DONE
#define GPIO_PIN_TX_ENABLE      PB9     // TXEN_RF1    (U2 pin 9)
#define GPIO_PIN_RX_ENABLE      PB8     // RXEN_RF1    (U2 pin 8)

// ---------------------------------------------------------------------------
//  Flight-controller serial (CRSF) on header H2 "TELEMETRY": pin 2 = PA3 (net USART1_RX), pin 3 = PA2 (net USART1_TX).
//  (Despite the net names these two pins are USART2 on the F405.)  Receiver TX -> FC RX = PA2.
//  PB10 (net SBUS, H2 pin 1) is NOT used: the schematic has no inverter and ELRS on STM32F4 has no
//  hardware signal inversion, so true (inverted) SBUS is not available - use CRSF.
// ---------------------------------------------------------------------------
#define GPIO_PIN_RCSIGNAL_RX    PA3
#define GPIO_PIN_RCSIGNAL_TX    PA2

// No MCU-controlled LED or button exists on this board (LED15 = BOOT0 indicator, LED16 = 3V3 power).
// Spare UART on H1 (PC6 / PC7, nets USART2_TX / USART2_RX, really USART6) and USB (PA11/PA12) are unused.
//
// Binding methods on the receiver (all three work together):
//   1. Binding phrase: the same -DMY_BINDING_PHRASE line in user_defines.txt in both builds (no bind step).
//   2. Power-cycle the receiver 3 times, each time on for less than 2 s (stock ELRS, bound receivers only).
//   3. BIND PAD: short H1 net PC6 to H1 net PC7 with a jumper wire for 1.5 s (the receiver drives PC7 low,
//      PC6 is read with its pull-up).  Stock ELRS button logic: hold 1.5 s = bind, hold 12 s = reset the
//      saved config.  The button is ignored while the link is connected.
//   Console: the "bind" command also works (kft_rx_cli.cpp).
#define GPIO_PIN_BUTTON         PC6     // H1: bind pad, input with pull-up, pressed = LOW
#define GPIO_BUTTON_INVERTED    false
#define KFT_RX_BIND_GND_PIN     PC7     // H1: driven LOW by initVariant() - the other half of the pad

// ---------------------------------------------------------------------------
//  Output power (telemetry uplink)  --  *** ESTIMATE, MEASURE BEFORE USE ***
//  Datasheet: SX1281 at 0 dBm -> about 27 dBm out of the E28-2G4M27SX.  Values below assume roughly
//  27 dB gain (nominal 10 / 25 / 50 / 100 mW).  Default is the lowest level.
// ---------------------------------------------------------------------------
#define MinPower                PWR_10mW
#define HighPower               PWR_50mW
#define MaxPower                PWR_100mW
#define DefaultPower            PWR_10mW
#define POWER_OUTPUT_VALUES     {-17, -14, -11, -8}
