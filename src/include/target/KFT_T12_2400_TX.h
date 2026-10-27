// =============================================================================
//  KFT T12 - STM32F405RGT7 + E28-2G4M27SX (SX1281 + 27 dBm PA) - ExpressLRS 3.5.0 TX target
//  Pin map taken from the FINAL schematic "SCH_Schematic2_2026-10-08"
//  (STM32F405RGT7 block, U9 / RF module U2).
// =============================================================================
#ifndef DEVICE_NAME
#define DEVICE_NAME "KFT T12 2.4GHz"
#endif

#define TARGET_TX_KFT_T12       1
#define TARGET_ANALOG_HANDSET   1   // sticks/switches are read locally (no CRSF radio)

// Crystal U26 on PH0/PH1 is 8 MHz (printed on the schematic) -> HSE_VALUE=8000000 in kft_t12.ini.

// ---------------------------------------------------------------------------
//  2.4 GHz radio module U2 (SX1280/81 module, 16-pin ELRS-style pinout) on SPI1
//  The RF 3V3 LDO (U1) is always on - there is no RF power-enable pin any more.
// ---------------------------------------------------------------------------
#define GPIO_PIN_NSS            PA4     // CS_RF1      (U2 pin 6  NSS)
#define GPIO_PIN_MOSI           PA7     // MOSI_RF     (U2 pin 4  MOSI)
#define GPIO_PIN_MISO           PA6     // MISO_RF     (U2 pin 3  MISO)
#define GPIO_PIN_SCK            PA5     // SCK_RF      (U2 pin 5  SCK)
#define GPIO_PIN_RST            PC13    // NRESET_RF1  (U2 pin 11)  (PC13/14/15: low-drive RTC-domain pins, fine for static/slow signals)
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
#define GPIO_PIN_TX_ENABLE      PB9     // TXEN_RF1    (U2 pin 9)
#define GPIO_PIN_RX_ENABLE      PB8     // RXEN_RF1    (U2 pin 8)
// U2 DIO2 / DIO3 are not connected.

// ---------------------------------------------------------------------------
//  CRSF handset UART is NOT used (sticks are analog).  These two defines exist only
//  because CRSFHandset.cpp still instantiates a static HardwareSerial object.  The
//  port is NEVER opened, so PC6/PC7 stay free for the push buttons (USART6 pins are
//  chosen only because they are valid UART pins on the F405).
// ---------------------------------------------------------------------------
#define GPIO_PIN_RCSIGNAL_RX    PC7
#define GPIO_PIN_RCSIGNAL_TX    PC6

// Debug / log UART = USART1 on header H3 (pin 4 = STM32_TX = PA9, pin 6 = STM32_RX = PA10), 460800 baud 8N1.
// Only opened in the _DEBUG build (-DDEBUG_LOG) so production firmware leaves PA9/PA10 idle.
// (The USB-C virtual COM port console works in ALL builds and needs no adapter.)
#if defined(DEBUG_LOG) || defined(DEBUG_LOG_VERBOSE)
#define GPIO_PIN_DEBUG_TX       PA9
#define GPIO_PIN_DEBUG_RX       PA10
#endif

// ---------------------------------------------------------------------------
//  User I/O
// ---------------------------------------------------------------------------
// ELRS built-in button : "Button_WIFI" (PC10), active-low to GND
//   3 quick presses = enter BIND mode ; long press = cycle TX power
#define GPIO_PIN_BUTTON         PC10
#define GPIO_BUTTON_INVERTED    false   // idle HIGH (internal pull-up), pressed LOW

// "Power_LED" LED6 (PC11, active HIGH through 330R) = ELRS link-status LED
#define GPIO_PIN_LED            PC11
#define GPIO_LED_RED_INVERTED   false

// Buzzer (PC5 -> Q1 MOSFET gate, active HIGH, 2.7 kHz magnetic buzzer with flyback diode D1)
#define GPIO_PIN_BUZZER         PC5

// ---- Used by AnalogHandset.cpp (not by stock ELRS) -------------------------
// Gimbals (ADC)           Right X=PA1  Right Y=PA2  Left X=PA3  Left Y=PC4
#define KFT_PIN_STICK_RIGHT_X   PA1
#define KFT_PIN_STICK_RIGHT_Y   PA2
#define KFT_PIN_STICK_LEFT_X    PA3
#define KFT_PIN_STICK_LEFT_Y    PC4

// 3-position switches, two inputs each, middle pin to GND (active LOW)
#define KFT_PIN_SW_E_P1         PB0
#define KFT_PIN_SW_E_P2         PB1
#define KFT_PIN_SW_F_P1         PD2
#define KFT_PIN_SW_F_P2         PC12
#define KFT_PIN_SW_G_P1         PB12
#define KFT_PIN_SW_G_P2         PB13
#define KFT_PIN_SW_H_P1         PB14
#define KFT_PIN_SW_H_P2         PB15

// Push buttons A..D (active LOW) and their LEDs (active HIGH)
#define KFT_PIN_BTN_A           PC6 // single press 1 second pwm 1950, press for 3 second  1500  applies for all buttons 
#define KFT_PIN_BTN_B           PC7
#define KFT_PIN_BTN_C           PC8
#define KFT_PIN_BTN_D           PC9
#define KFT_PIN_LED_A           PB4
#define KFT_PIN_LED_B           PC0
#define KFT_PIN_LED_C           PC1
#define KFT_PIN_LED_D           PC2
#define KFT_PIN_LED_WIFI        PC3     // LED5 "LED_WIFI" - lit while the TX is in bind mode

// Pins on the board that this firmware deliberately does NOT use:
//   PA0  KEY (power key net of the IP5306 charger - leave alone)
//   PB5/PB6/PB7  Bluetooth header H2 (STATE, USART1 RX/TX net names)      PB10/PB11  ESP32_RX/ESP32_TX
//   PB2, PB3, PA8, PA15  not connected (marked X on the schematic)
// !! H3 debug header: the schematic wires net STM32_SWCLK to PA13 and STM32_SWDIO to PA14, i.e. the
// !! two SWD signals are SWAPPED relative to the chip.  See docs: cross the two ST-Link leads or use DFU.

// ---------------------------------------------------------------------------
//  Output power  --  *** ESTIMATE, MEASURE BEFORE FLYING ***
//  E28-2G4M27SX datasheet: SX1281 set to 0 dBm gives about 27 dBm out of the module (about 27 dB gain,
//  saturating).  The values below assume that gain: nominal 10 / 25 / 50 / 100 mW.  Default = lowest.
//  Measure the real output with a power meter + attenuator and adjust.  Keep within local regulation.
// ---------------------------------------------------------------------------
#define MinPower                PWR_10mW
#define HighPower               PWR_50mW
#define MaxPower                PWR_100mW
#define DefaultPower            PWR_10mW
#define POWER_OUTPUT_VALUES     {-17, -14, -11, -8}    // 10 / 25 / 50 / 100 mW (nominal, unmeasured)

// No fan, no display, no gyro, no VTX on this board
