// =============================================================================
//  KFT T12 (STM32F405) low-level init
//   * replaces hal_stm32.cpp (RAM-code copy used by F1/F3/L4 targets) - the F4
//     runs ISRs from flash quickly (ART accelerator) and has no .ram_code section
//   * initVariant(): puts LEDs / buzzer in a known (off) state before setup()
//   * SystemClock_Config(): 168 MHz from the HSE crystal, with a safety net
//
//  The generic Arduino F405 variant runs from the internal HSI RC oscillator
//  (~1 % accuracy). ELRS needs a crystal-accurate timebase, so this file uses the
//  crystal.  The schematic does not print the crystal frequency, so the firmware
//  MEASURES the crystal against HSI (TIM11 capture of HSE_RTC) and only uses it when
//  it matches HSE_VALUE (+-3 %).  Otherwise it falls back to HSI/168 MHz and records
//  that in kft_clock_status so the _DEBUG build can print it.  Never overclocks.
// =============================================================================
#if (defined(TARGET_TX_KFT_T12) || defined(TARGET_RX_KFT_F405)) && !defined(KFT_MCU_H743)   // H743 boards: hal_kft_h743.cpp

#include <Arduino.h>
#include "stm32f4xx_hal.h"
#include "targets.h"

static_assert((HSE_VALUE % 1000000U) == 0U && HSE_VALUE >= 4000000U && HSE_VALUE <= 26000000U,
              "HSE_VALUE must be a whole number of MHz between 4 and 26");


// 0 = not run, 1 = running from HSE crystal, 2 = HSE missing -> HSI,
// 3 = HSE present but frequency != HSE_VALUE -> HSI
extern "C" volatile uint8_t kft_clock_status = 0;
extern "C" volatile uint32_t kft_hse_measured_hz = 0;

// Returns measured HSE frequency in Hz, or 0 if HSE did not start / no capture.
static uint32_t kft_measure_hse(void)
{
    // 1. start the crystal oscillator
    __HAL_RCC_HSE_CONFIG(RCC_HSE_ON);
    uint32_t t0 = HAL_GetTick();
    while (__HAL_RCC_GET_FLAG(RCC_FLAG_HSERDY) == RESET)
    {
        if ((HAL_GetTick() - t0) > 100U)
        {
            __HAL_RCC_HSE_CONFIG(RCC_HSE_OFF);
            return 0;
        }
    }

    // 2. HSE/8 -> HSE_RTC -> TIM11 channel 1 (TI1_RMP = 0b10), capture every 8th edge
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_RTCPRE) | (8UL << RCC_CFGR_RTCPRE_Pos);
    __HAL_RCC_TIM11_CLK_ENABLE();
    TIM11->CR1  = 0;
    TIM11->PSC  = 0;
    TIM11->ARR  = 0xFFFF;
    TIM11->OR   = (0x2UL << TIM_OR_TI1_RMP_Pos);
    TIM11->CCMR1 = (1UL << 0) | (3UL << 2);      // CC1S=01 (TI1), IC1PSC=0b11 (/8)
    TIM11->CCER = TIM_CCER_CC1E;                 // rising edge
    TIM11->EGR  = TIM_EGR_UG;
    TIM11->SR   = 0;
    TIM11->CR1  = TIM_CR1_CEN;

    // timer clock = HSI 16 MHz (still the system clock at this point)
    uint16_t first = 0, last = 0;
    bool ok = true;
    for (int i = 0; i <= 64 && ok; i++)
    {
        uint32_t guard = 4000000UL;
        while (!(TIM11->SR & TIM_SR_CC1IF) && --guard) { }
        if (!guard) { ok = false; break; }
        uint16_t c = (uint16_t)TIM11->CCR1;      // reading clears CC1IF
        if (i == 0) first = c;
        last = c;
    }

    TIM11->CR1 = 0;
    TIM11->OR  = 0;
    __HAL_RCC_TIM11_CLK_DISABLE();
    RCC->CFGR &= ~RCC_CFGR_RTCPRE;

    uint16_t ticks = (uint16_t)(last - first);   // 64 captures = 4096 HSE cycles
    if (!ok || ticks == 0) return 0;
    return (uint32_t)((4096ULL * 16000000ULL) / ticks);
}

static void kft_clock_tail(void)
{
    RCC_ClkInitTypeDef clk = {};
    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV4;     // 42 MHz
    clk.APB2CLKDivider = RCC_HCLK_DIV2;     // 84 MHz
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_5) != HAL_OK) Error_Handler();
}

static bool kft_pll_from_hse(void)
{
    RCC_OscInitTypeDef osc = {};
    constexpr uint32_t mhz = HSE_VALUE / 1000000U;
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState = RCC_HSE_ON;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM = (mhz % 2U == 0U) ? (mhz / 2U) : mhz;        // PLL input 2 MHz (or 1 MHz)
    osc.PLL.PLLN = (mhz % 2U == 0U) ? 168U : 336U;             // VCO 336 MHz
    osc.PLL.PLLP = RCC_PLLP_DIV2;                              // SYSCLK 168 MHz
    osc.PLL.PLLQ = 7;                                          // 48 MHz
    return HAL_RCC_OscConfig(&osc) == HAL_OK;
}

static void kft_pll_from_hsi(void)
{
    RCC_OscInitTypeDef osc = {};
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    osc.HSIState = RCC_HSI_ON;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSI;
    osc.PLL.PLLM = 8;
    osc.PLL.PLLN = 168;
    osc.PLL.PLLP = RCC_PLLP_DIV2;
    osc.PLL.PLLQ = 7;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();
}

// Overrides the WEAK default in the Arduino STM32 core variant (called before setup()).
extern "C" void SystemClock_Config(void)
{
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

#if defined(KFT_CLOCK_HSI_ONLY)
    kft_clock_status = 2;
    kft_pll_from_hsi();
#else
    uint32_t hz = kft_measure_hse();
    kft_hse_measured_hz = hz;
    if (hz == 0)
    {
        kft_clock_status = 2;                 // crystal did not start
        kft_pll_from_hsi();
    }
    else
    {
        uint32_t lo = (uint32_t)((uint64_t)HSE_VALUE * 97ULL / 100ULL);
        uint32_t hi = (uint32_t)((uint64_t)HSE_VALUE * 103ULL / 100ULL);
        if (hz >= lo && hz <= hi && kft_pll_from_hse())
        {
            kft_clock_status = 1;             // good: 168 MHz from the crystal
        }
        else
        {
            kft_clock_status = 3;             // wrong crystal value -> safe fallback
            __HAL_RCC_HSE_CONFIG(RCC_HSE_OFF);
            kft_pll_from_hsi();
        }
    }
#endif
    kft_clock_tail();
}

#if defined(TARGET_RX_KFT_F405)
// rx_main.cpp (reset_into_bootloader) writes an "ELRS bootloader" request into a RAM block named
// _bootloader_data.  Stock STM32 RX targets get it from a custom linker script at the top of RAM.
// This board uses the ST ROM bootloader (no ELRS bootloader), so the block is just a spare 128 bytes
// of RAM: the request is written, nothing reads it, and the MCU simply restarts.
volatile uint32_t _bootloader_data[32] __attribute__((used));
#endif

// Called by the Arduino STM32 core before setup().
//  TX board: LEDs and buzzer off.   RX board: nothing to do (no MCU-driven LEDs).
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
#if defined(TARGET_RX_KFT_F405) && defined(KFT_RX_BIND_GND_PIN)
    // Bind pad: the receiver itself provides the "ground" half, so a plain jumper between
    // PC6 and PC7 on header H1 is enough.  PC7 is an output held LOW (a jumper to PC6 pulls PC6 low).
    pinMode(KFT_RX_BIND_GND_PIN, OUTPUT);
    digitalWrite(KFT_RX_BIND_GND_PIN, LOW);
#endif
}

#endif
