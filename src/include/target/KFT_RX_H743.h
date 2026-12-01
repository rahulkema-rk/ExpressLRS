// =============================================================================
//  KFT RX V2 - STM32H743VGT6 + 2 x E28-2G4M27SX (SX1281 + PA) - ExpressLRS 3.5.0 RX target   (Update 33)
//  Pin map taken from schematic "SCH_T12_RECIEVER_V2_2026-11-27" (U10 = STM32H743VGT6TR,
//  U2 = RF module 1, U13 = RF module 2, H1 = USB + spare UART, H2 = TELEMETRY header).
// =============================================================================
#ifndef DEVICE_NAME
#define DEVICE_NAME "KFT RX V2 2400"
#endif

#define TARGET_RX_KFT_F405      1   // KFT receiver family flag (console, chat, SBUS, MAVLink bridge) - name kept from the F405 board
#define KFT_MCU_H743            1   // STM32H743 board (Update 33)
#define KFT_RX_MAV_ON_H2        1   // MAVLink bridge uses H2 pins 2/3 (USART2), the console UART PA9/PA10 stays free

// Crystal U26 = 8 MHz -> HSE_VALUE=8000000 in kft_rx.ini.  SYSCLK 400 MHz (hal_kft_h743.cpp).

// ---------------------------------------------------------------------------
//  Two radio modules on SPI1 - identical wiring to the T12 V2 transmitter
// ---------------------------------------------------------------------------
#define GPIO_PIN_SCK            PA5     // SCK_RF
#define GPIO_PIN_MISO           PA6     // MISO_RF
#define GPIO_PIN_MOSI           PA7     // MOSI_RF

#define GPIO_PIN_NSS            PE3     // CS_RF1      (U2 pin 6)
#define GPIO_PIN_BUSY           PE0     // BUSY_RF1    (U2 pin 12)
#define GPIO_PIN_DIO1           PB5     // DIO1_RF1    (U2 pin 13) - schematic wire goes to pin 91 = PB5 (Update 33b fix; 33/33a wrongly used PB4)
#define GPIO_PIN_RST            PB7     // NRESET_RF1  (U2 pin 11)
#define GPIO_PIN_TX_ENABLE      PB9     // TXEN_RF1    (U2 pin 9)
#define GPIO_PIN_RX_ENABLE      PB8     // RXEN_RF1    (U2 pin 8)

#if !defined(KFT_SINGLE_RADIO)
#define GPIO_PIN_NSS_2          PA4     // CS_RF2      (U13 pin 6)
#define GPIO_PIN_BUSY_2         PC5     // BUSY_RF2    (U13 pin 12)
#define GPIO_PIN_DIO1_2         PB0     // DIO1_RF2    (U13 pin 13)
#define GPIO_PIN_RST_2          PB2     // NRESET_RF2  (U13 pin 11)
#define GPIO_PIN_TX_ENABLE_2    PC4     // TXEN_RF2    (U13 pin 9)
#define GPIO_PIN_RX_ENABLE_2    PB1     // RXEN_RF2    (U13 pin 8)
#endif

#define KFT_TXT_RF1_PINS  "NSS PE3, BUSY PE0, DIO1 PB5, NRESET PB7, TX_EN PB9, RX_EN PB8"
#define KFT_TXT_RF2_PINS  "NSS PA4, BUSY PC5, DIO1 PB0, NRESET PB2, TX_EN PC4, RX_EN PB1"
#define KFT_TXT_SPI_PINS  "SCK PA5, MISO PA6, MOSI PA7"

// ---------------------------------------------------------------------------
//  Header H2 "TELEMETRY":  pin 1 = SBUS (PB10), pin 2 = USART1_RX net (PA3), pin 3 = USART1_TX net (PA2), 5V, GND
//  (despite the net names PA2/PA3 are USART2 and PB10 is USART3 on the H743).
//   * CRSF mode : PA2 = receiver TX -> FC RX, PA3 = receiver RX <- FC TX, 420000 baud (stock ELRS serial).
//   * SBUS mode (default): SBUS on PB10 by USART3 with the H743's built-in TX inversion (no inverter needed);
//                          PA2/PA3 then carry the KFT MAVLink bridge to the flight-controller TELEM port.
// ---------------------------------------------------------------------------
#define GPIO_PIN_RCSIGNAL_RX    PA3
#define GPIO_PIN_RCSIGNAL_TX    PA2
#define KFT_SBUS_PIN            PB10
#define KFT_SBUS_USART          USART3
#define KFT_MAV_RX_PIN          PA3     // from flight-controller TELEM TX
#define KFT_MAV_TX_PIN          PA2     // to   flight-controller TELEM RX

#define KFT_TXT_SBUS_PIN   "H2 pin 1 = PB10"
#define KFT_TXT_CRSF_PINS  "H2 pin 3 = PA2 (RX board TX -> FC RX), H2 pin 2 = PA3 (RX board RX <- FC TX)"
#define KFT_TXT_MAV_PINS   "H2 pin 3 = PA2 (-> FC TELEM RX), H2 pin 2 = PA3 (<- FC TELEM TX)"

// Console: USART1, PA9 = STM32_TX (pad "TX"), PA10 = STM32_RX (pad "RX"), 115200 8N1, 3.3 V USB-TTL adapter.

// ---------------------------------------------------------------------------
//  No MCU LED / button on this board (LED15 = BOOT0 indicator, LED16 = 3V3 power, SW8 = BOOT0 switch).
//  Bind pad: H1 pin 5 (USART2_TX net = PC6) to H1 pin 4 (USART2_RX net = PC7) with a jumper for 1.5 s.
//  (PC6/PC7 are USART6 on the H743; the UART is not used.)
//  Binding methods: same binding phrase in both builds / 3 short power cycles / bind pad / console "bind".
// ---------------------------------------------------------------------------
#define GPIO_PIN_BUTTON         PC6     // H1: bind pad, input with pull-up, pressed = LOW
#define GPIO_BUTTON_INVERTED    false
#define KFT_RX_BIND_GND_PIN     PC7     // H1: driven LOW by initVariant() - the other half of the pad
// H1 pins 1/2 = USB D+/D- (PA12/PA11) are not used by this firmware (DFU flashing uses them through the ROM bootloader).

// ---------------------------------------------------------------------------
//  Output power (telemetry uplink)  --  *** ESTIMATE, MEASURE BEFORE USE ***
// ---------------------------------------------------------------------------
#define MinPower                PWR_10mW
#define HighPower               PWR_50mW
#define MaxPower                PWR_100mW
#define DefaultPower            PWR_10mW
#define POWER_OUTPUT_VALUES     {-17, -14, -11, -8}
