// =============================================================================
//  KFT T12 V2 / KFT RX V2 (STM32H743VGT6) low-level init                      (Update 33)
//   * replaces hal_stm32.cpp (RAM-code copy used by F1/F3/L4 targets)
//   * SystemClock_Config(): 400 MHz from the 8 MHz crystal U26 (voltage scale 1, valid on
//     every silicon revision of the H743), safety net to the internal 64 MHz HSI if the crystal
//     does not start.  USB 48 MHz comes from PLL3 (crystal accurate); HSI48 on the fallback.
//   * initVariant(): LEDs / buzzer off (TX), bind-pad ground (RX), before setup()
//
//  Clock tree (crystal OK):
//    PLL1: 8 MHz / 4 = 2 MHz x 400 = 800 MHz VCO -> P/2 = 400 MHz SYSCLK, Q/8 = 100 MHz (SPI1/2/3 kernel clock)
//    AHB 200 MHz, APB1/2/3/4 100 MHz (timers 200 MHz), flash 2 wait states
//    PLL2: 2 MHz x 80 = 160 MHz VCO -> P/2 = 80 MHz ADC clock (same value as the Arduino default)
//    PLL3: 2 MHz x 192 = 384 MHz VCO -> Q/8 = 48 MHz USB
// =============================================================================
#if (defined(TARGET_TX_KFT_T12) || defined(TARGET_RX_KFT_F405)) && defined(KFT_MCU_H743)

#include <Arduino.h>
#include "stm32h7xx_hal.h"
#include "targets.h"

static_assert((HSE_VALUE % 2000000U) == 0U && HSE_VALUE >= 4000000U && HSE_VALUE <= 32000000U,
              "HSE_VALUE must be an even number of MHz between 4 and 32");

// 0 = not run, 1 = running from HSE crystal, 2 = HSE missing -> HSI (same meaning as on the F405 boards)
extern "C" volatile uint8_t kft_clock_status = 0;
extern "C" volatile uint32_t kft_hse_measured_hz = 0;   // H743: HSE_VALUE when the crystal started, else 0

static bool kft_pll_config(bool useHse)
{
    const uint32_t srcMhz = useHse ? (HSE_VALUE / 1000000U) : 64U;
    RCC_OscInitTypeDef osc = {};
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSI48 | (useHse ? RCC_OSCILLATORTYPE_HSE : RCC_OSCILLATORTYPE_HSI);
    osc.HSI48State = RCC_HSI48_ON;
    if (useHse) osc.HSEState = RCC_HSE_ON;
    else { osc.HSIState = RCC_HSI_DIV1; osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT; }
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = useHse ? RCC_PLLSOURCE_HSE : RCC_PLLSOURCE_HSI;
    osc.PLL.PLLM = srcMhz / 2U;                 // 2 MHz PLL input
    osc.PLL.PLLN = 400;                         // 800 MHz VCO
    osc.PLL.PLLP = 2;                           // 400 MHz SYSCLK
    osc.PLL.PLLQ = 8;                           // 100 MHz SPI kernel clock
    osc.PLL.PLLR = 2;
    osc.PLL.PLLRGE = RCC_PLL1VCIRANGE_1;        // 2..4 MHz input
    osc.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;        // 192..960 MHz VCO
    osc.PLL.PLLFRACN = 0;
    return HAL_RCC_OscConfig(&osc) == HAL_OK;
}

static void kft_periph_clocks(bool useHse)
{
    const uint32_t srcMhz = useHse ? (HSE_VALUE / 1000000U) : 64U;
    RCC_PeriphCLKInitTypeDef p = {};
    p.PeriphClockSelection = RCC_PERIPHCLK_USB | RCC_PERIPHCLK_ADC | RCC_PERIPHCLK_USART16 |
                             RCC_PERIPHCLK_USART234578 | RCC_PERIPHCLK_SPI123 | RCC_PERIPHCLK_I2C123;
    p.PLL2.PLL2M = srcMhz / 2U;  p.PLL2.PLL2N = 80;  p.PLL2.PLL2P = 2;  p.PLL2.PLL2Q = 2;  p.PLL2.PLL2R = 2;
    p.PLL2.PLL2RGE = RCC_PLL2VCIRANGE_1;  p.PLL2.PLL2VCOSEL = RCC_PLL2VCOMEDIUM;  p.PLL2.PLL2FRACN = 0;
    p.PLL3.PLL3M = srcMhz / 2U;  p.PLL3.PLL3N = 192; p.PLL3.PLL3P = 2;  p.PLL3.PLL3Q = 8;  p.PLL3.PLL3R = 2;
    p.PLL3.PLL3RGE = RCC_PLL3VCIRANGE_1;  p.PLL3.PLL3VCOSEL = RCC_PLL3VCOMEDIUM;  p.PLL3.PLL3FRACN = 0;
    p.AdcClockSelection = RCC_ADCCLKSOURCE_PLL2;
    p.UsbClockSelection = useHse ? RCC_USBCLKSOURCE_PLL3 : RCC_USBCLKSOURCE_HSI48;
    p.Usart16ClockSelection = RCC_USART16CLKSOURCE_D2PCLK2;
    p.Usart234578ClockSelection = RCC_USART234578CLKSOURCE_D2PCLK1;
    p.Spi123ClockSelection = RCC_SPI123CLKSOURCE_PLL;
    p.I2c123ClockSelection = RCC_I2C123CLKSOURCE_D2PCLK1;
    if (HAL_RCCEx_PeriphCLKConfig(&p) != HAL_OK) Error_Handler();
}

// Overrides the WEAK default of the Arduino STM32 core variant (that one runs from HSI at 480 MHz / VOS0).
extern "C" void SystemClock_Config(void)
{
    HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
    while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

    bool hse = false;
#if !defined(KFT_CLOCK_HSI_ONLY)
    hse = kft_pll_config(true);                 // HAL gives up after HSE_STARTUP_TIMEOUT (100 ms) if the crystal is dead
#endif
    if (hse)
    {
        kft_clock_status = 1;
        kft_hse_measured_hz = HSE_VALUE;
    }
    else
    {
        kft_clock_status = 2;
        kft_hse_measured_hz = 0;
        __HAL_RCC_HSE_CONFIG(RCC_HSE_OFF);
        if (!kft_pll_config(false)) Error_Handler();
    }

    RCC_ClkInitTypeDef clk = {};
    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2 |
                    RCC_CLOCKTYPE_D3PCLK1 | RCC_CLOCKTYPE_D1PCLK1;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.SYSCLKDivider = RCC_SYSCLK_DIV1;        // 400 MHz core
    clk.AHBCLKDivider = RCC_HCLK_DIV2;          // 200 MHz AXI/AHB
    clk.APB3CLKDivider = RCC_APB3_DIV2;         // 100 MHz
    clk.APB1CLKDivider = RCC_APB1_DIV2;         // 100 MHz (timers 200 MHz)
    clk.APB2CLKDivider = RCC_APB2_DIV2;         // 100 MHz (timers 200 MHz)
    clk.APB4CLKDivider = RCC_APB4_DIV2;         // 100 MHz
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) != HAL_OK) Error_Handler();

    kft_periph_clocks(hse);
    HAL_PWREx_EnableUSBVoltageDetector();
}

#if defined(TARGET_RX_KFT_F405)
// rx_main.cpp (reset_into_bootloader) writes an "ELRS bootloader" request into a RAM block named _bootloader_data.
// This board uses the ST ROM bootloader, so the block is just a spare 128 bytes of RAM (see hal_kft_t12.cpp).
volatile uint32_t _bootloader_data[32] __attribute__((used));
#endif

// Called by the Arduino STM32 core before setup().
extern "C" void __attribute__((used)) initVariant(void)
{
#if defined(TARGET_TX_KFT_T12)
    pinMode(GPIO_PIN_LED, OUTPUT);
    digitalWrite(GPIO_PIN_LED, LOW);
    pinMode(KFT_PIN_LED_A, OUTPUT); digitalWrite(KFT_PIN_LED_A, LOW);
    pinMode(KFT_PIN_LED_B, OUTPUT); digitalWrite(KFT_PIN_LED_B, LOW);
    pinMode(KFT_PIN_LED_C, OUTPUT); digitalWrite(KFT_PIN_LED_C, LOW);
    pinMode(KFT_PIN_LED_D, OUTPUT); digitalWrite(KFT_PIN_LED_D, LOW);
    pinMode(KFT_PIN_LED_WIFI, OUTPUT); digitalWrite(KFT_PIN_LED_WIFI, LOW);
    pinMode(GPIO_PIN_BUZZER, OUTPUT);
    digitalWrite(GPIO_PIN_BUZZER, LOW);
#endif
    // both radio chip-selects HIGH (deselected) from the very start, so neither module sees stray SPI clocks
    pinMode(GPIO_PIN_NSS, OUTPUT); digitalWrite(GPIO_PIN_NSS, HIGH);
    if (GPIO_PIN_NSS_2 != UNDEF_PIN) { pinMode(GPIO_PIN_NSS_2, OUTPUT); digitalWrite(GPIO_PIN_NSS_2, HIGH); }
#if defined(TARGET_RX_KFT_F405) && defined(KFT_RX_BIND_GND_PIN)
    pinMode(KFT_RX_BIND_GND_PIN, OUTPUT);
    digitalWrite(KFT_RX_BIND_GND_PIN, LOW);
#endif
}

#endif
