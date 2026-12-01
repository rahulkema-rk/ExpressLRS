// =============================================================================
//  KFT T12 V2 - STM32H743VGT6 + 2 x E28-2G4M27SX (SX1281 + PA) - ExpressLRS 3.5.0 TX target   (Update 33)
//  Pin map taken from schematic "SCH_STM32H743VGT6TR_V2_2026-11-27" (U10 = STM32H743VGT6TR,
//  U2 = RF module 1, U13 = RF module 2, USB-C = native USB, USB-B = CP2102N -> USART1).
// =============================================================================
#ifndef DEVICE_NAME
#define DEVICE_NAME "KFT T12 V2 2.4GHz"
#endif

#define TARGET_TX_KFT_T12       1   // KFT transmitter family (console, chat, MAVLink bridge, analog handset)
#define KFT_MCU_H743            1   // STM32H743 board (Update 33): clock, SBUS, flash layout, pin texts
#define TARGET_ANALOG_HANDSET   1   // sticks/switches are read locally (no CRSF radio)

// Crystal U26 on PH0/PH1 = 8 MHz -> HSE_VALUE=8000000 in kft_t12.ini.  SYSCLK 400 MHz (hal_kft_h743.cpp).

// ---------------------------------------------------------------------------
//  Two 2.4 GHz radio modules on SPI1 (shared SCK/MISO/MOSI, own CS/BUSY/DIO1/RESET/TX_EN/RX_EN)
//  BUSY and DIO1 are on ordinary GPIOs on this board, so ELRS uses them normally (no polling work-around).
// ---------------------------------------------------------------------------
#define GPIO_PIN_SCK            PA5     // SCK_RF   (U2 pin 5, U13 pin 5)
#define GPIO_PIN_MISO           PA6     // MISO_RF  (U2 pin 3, U13 pin 3)
#define GPIO_PIN_MOSI           PA7     // MOSI_RF  (U2 pin 4, U13 pin 4)

// RF module 1 (U2)
#define GPIO_PIN_NSS            PE3     // CS_RF1      (U2 pin 6)
#define GPIO_PIN_BUSY           PE0     // BUSY_RF1    (U2 pin 12)
#define GPIO_PIN_DIO1           PB5     // DIO1_RF1    (U2 pin 13) - schematic wire goes to pin 91 = PB5 (Update 33b fix; 33/33a wrongly used PB4)
#define GPIO_PIN_RST            PB7     // NRESET_RF1  (U2 pin 11)
#define GPIO_PIN_TX_ENABLE      PB9     // TXEN_RF1    (U2 pin 9)
#define GPIO_PIN_RX_ENABLE      PB8     // RXEN_RF1    (U2 pin 8)

// RF module 2 (U13).  Build with -D KFT_SINGLE_RADIO when U13 is not fitted (ELRS refuses to start if a
// configured radio does not answer).
#if !defined(KFT_SINGLE_RADIO)
#define GPIO_PIN_NSS_2          PA4     // CS_RF2      (U13 pin 6)
#define GPIO_PIN_BUSY_2         PC5     // BUSY_RF2    (U13 pin 12)
#define GPIO_PIN_DIO1_2         PB0     // DIO1_RF2    (U13 pin 13)
#define GPIO_PIN_RST_2          PB2     // NRESET_RF2  (U13 pin 11)
#define GPIO_PIN_TX_ENABLE_2    PC4     // TXEN_RF2    (U13 pin 9)
#define GPIO_PIN_RX_ENABLE_2    PB1     // RXEN_RF2    (U13 pin 8)
#endif
// DIO2 / DIO3 of both modules are not connected.

// text used by the console (boot check, rf command)
#define KFT_TXT_RF1_PINS  "NSS PE3, BUSY PE0, DIO1 PB5, NRESET PB7, TX_EN PB9, RX_EN PB8"
#define KFT_TXT_RF2_PINS  "NSS PA4, BUSY PC5, DIO1 PB0, NRESET PB2, TX_EN PC4, RX_EN PB1"
#define KFT_TXT_SPI_PINS  "SCK PA5, MISO PA6, MOSI PA7"

// ---------------------------------------------------------------------------
//  CRSF handset UART is NOT used (sticks are analog).  CRSFHandset.cpp still instantiates a
//  HardwareSerial object, so two valid USART pins are named here.  The port is NEVER opened.
//  PB10/PB11 (USART3) go to the Bluetooth header H2, which this firmware does not use.
// ---------------------------------------------------------------------------
#define GPIO_PIN_RCSIGNAL_RX    PB11
#define GPIO_PIN_RCSIGNAL_TX    PB10

// UART console = USART1: PA9 = STM32_TX, PA10 = STM32_RX.  On this board they go to the CP2102N USB-UART
// bridge (U6, USB-B connector) - plug a USB cable into the USB-B socket and open the COM port at 115200.
// The *_DEBUG build gives USART1 to the ELRS log instead.
#if defined(DEBUG_LOG) || defined(DEBUG_LOG_VERBOSE)
#define GPIO_PIN_DEBUG_TX       PA9
#define GPIO_PIN_DEBUG_RX       PA10
#endif

// ---------------------------------------------------------------------------
//  User I/O
// ---------------------------------------------------------------------------
// ELRS button: "Button_WIFI" SW20 on PE1, active LOW (internal pull-up).  3 quick presses = bind, long press = power.
#define GPIO_PIN_BUTTON         PE1
#define GPIO_BUTTON_INVERTED    false

// "Power_LED" LED22 on PC11, active HIGH (330R) = ELRS link-status LED
#define GPIO_PIN_LED            PC11
#define GPIO_LED_RED_INVERTED   false

// Buzzer: BUZZER net on PD13 -> Q4 gate (active HIGH), 2.7 kHz buzzer from 5.1V_CTRL
#define GPIO_PIN_BUZZER         PD13

// ---- Used by AnalogHandset.cpp (not by stock ELRS) -------------------------
// Gimbals (ADC1/2):  Right X = PA0   Right Y = PA1   Left X = PA2   Left Y = PA3
#define KFT_PIN_STICK_RIGHT_X   PA0     // JOY_R_X (CN2)
#define KFT_PIN_STICK_RIGHT_Y   PA1     // JOY_R_Y (CN2)
#define KFT_PIN_STICK_LEFT_X    PA2     // JOY_L_X (CN3)
#define KFT_PIN_STICK_LEFT_Y    PA3     // JOY_L_Y (CN3)

// 3-position switches, two inputs each, common pin to GND (active LOW)
#define KFT_PIN_SW_E_P1         PD7
#define KFT_PIN_SW_E_P2         PD6
#define KFT_PIN_SW_F_P1         PE11
#define KFT_PIN_SW_F_P2         PE12
#define KFT_PIN_SW_G_P1         PD0
#define KFT_PIN_SW_G_P2         PD1
#define KFT_PIN_SW_H_P1         PE14
#define KFT_PIN_SW_H_P2         PE13

// Push buttons A..D (active LOW, SW21..SW24) and their LEDs (active HIGH, LED23..LED26)
#define KFT_PIN_BTN_A           PD9     // single press 1 second pwm 1950, press for 3 second  1500  applies for all buttons
#define KFT_PIN_BTN_B           PD10
#define KFT_PIN_BTN_C           PD11
#define KFT_PIN_BTN_D           PD12
#define KFT_PIN_LED_A           PE7
#define KFT_PIN_LED_B           PE8
#define KFT_PIN_LED_C           PE9
#define KFT_PIN_LED_D           PE10
#define KFT_PIN_LED_WIFI        PC12    // LED21 "LED_WIFI" - lit while the TX is in bind mode

// pin names printed by the console tests (keep in the same order as the defines above)
#define KFT_NAME_STICK_RX "PA0"
#define KFT_NAME_STICK_RY "PA1"
#define KFT_NAME_STICK_LX "PA2"
#define KFT_NAME_STICK_LY "PA3"
#define KFT_NAME_SW_E_P1  "PD7"
#define KFT_NAME_SW_E_P2  "PD6"
#define KFT_NAME_SW_F_P1  "PE11"
#define KFT_NAME_SW_F_P2  "PE12"
#define KFT_NAME_SW_G_P1  "PD0"
#define KFT_NAME_SW_G_P2  "PD1"
#define KFT_NAME_SW_H_P1  "PE14"
#define KFT_NAME_SW_H_P2  "PE13"
#define KFT_NAME_BTN_A    "PD9"
#define KFT_NAME_BTN_B    "PD10"
#define KFT_NAME_BTN_C    "PD11"
#define KFT_NAME_BTN_D    "PD12"
#define KFT_NAME_BUTTON   "PE1"

// Pins on the board that this firmware deliberately does NOT use:
//   PE15 STATE_BLUETOOTH, PB10/PB11 Bluetooth UART (H2, JDY-33)        - free for a later update
//   ATtiny1614 (U15) does power on/off, battery LEDs BI_1..BI_4 and battery sensing on its own; no wire to the STM32.
//   BOOT0 (pin 94): SW8 to 3V3, R27 4.7k to GND, LED15 shows BOOT0 high.
//   SWD: PA13 = STM32_SWDIO, PA14 = STM32_SWCLK (header U4: 1 VCC_3V3, 2 NRST, 3 SWDIO, 4 SWCLK, 5/6 GND) - correct on V2.

// ---------------------------------------------------------------------------
//  Output power  --  *** ESTIMATE, MEASURE BEFORE FLYING ***  (same modules and values as the F405 T12)
// ---------------------------------------------------------------------------
#define MinPower                PWR_10mW
#define HighPower               PWR_50mW
#define MaxPower                PWR_100mW
#define DefaultPower            PWR_10mW
#define POWER_OUTPUT_VALUES     {-17, -14, -11, -8}    // 10 / 25 / 50 / 100 mW (nominal, unmeasured)

// No fan, no display, no gyro, no VTX on this board
