/*
 * CAN node (STM32H503RBT6) - HAL init, OTA boot check, watchdog, clock, GPIO, then hand over to ThreadX.
 */
#include "main.h"
#include "tx_api.h"
#include "ota.h"
#include "wdg.h"
#include "node_board.h"

static void SystemClock_Config(void);
static void GPIO_Init(void);

int main(void)
{
    HAL_Init();               /* SysTick at 1 kHz from the reset clock (HSI 32 MHz) */
    ota_boot_check();         /* trial-boot counting / rollback to the previous image (may reset) */
    node_fault_boot();        /* did the last run crash? how many times in a row? (app safe mode) */
    wdg_init();               /* IWDG ~2 s, refreshed by the wdg thread once the kernel runs */
    SystemClock_Config();     /* 250 MHz from HSE; HAL re-arms SysTick at 1 kHz */
    GPIO_Init();

    tx_kernel_enter();        /* never returns */

    for (;;) {
    }
}

/*
 * SYSCLK = 250 MHz from the 25 MHz HSE crystal:
 *   25 MHz / M5 = 5 MHz (VCI range 4-8 MHz) * N100 = 500 MHz VCO (wide) / P2 = 250 MHz.
 * 250 MHz needs voltage scale 0, 5 flash wait states, and WRHIGHFREQ = 2 (RM0492).
 */
static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);
    while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {
    }

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState       = RCC_HSE_ON;
    osc.PLL.PLLState   = RCC_PLL_ON;
    osc.PLL.PLLSource  = RCC_PLL1_SOURCE_HSE;
    osc.PLL.PLLM       = 5;
    osc.PLL.PLLN       = 100;
    osc.PLL.PLLP       = 2;
    osc.PLL.PLLQ       = 2;
    osc.PLL.PLLR       = 2;
    osc.PLL.PLLRGE     = RCC_PLL1_VCIRANGE_2;
    osc.PLL.PLLVCOSEL  = RCC_PLL1_VCORANGE_WIDE;
    osc.PLL.PLLFRACN   = 0;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        Error_Handler();
    }

    clk.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                       | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2 | RCC_CLOCKTYPE_PCLK3;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV1;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    clk.APB3CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_5) != HAL_OK) {
        Error_Handler();
    }

    __HAL_FLASH_SET_PROGRAM_DELAY(FLASH_PROGRAMMING_DELAY_2);

    /* Instruction cache: big win when running from flash at 250 MHz. */
    HAL_ICACHE_ConfigAssociativityMode(ICACHE_1WAY);
    HAL_ICACHE_Enable();
}

static void GPIO_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    LED_STATUS_CLK_ENABLE();
    HAL_GPIO_WritePin(LED_STATUS_PORT, LED_STATUS_PIN, GPIO_PIN_RESET);

    gpio.Pin   = LED_STATUS_PIN;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LED_STATUS_PORT, &gpio);
}

/*
 * Fatal error: interrupts off, fast-blink the status LED with a busy loop
 * (no SysTick or ThreadX dependence) so a dead clock is visible on the board.
 */
void Error_Handler(void)
{
    __disable_irq();
    LED_STATUS_CLK_ENABLE();
    const uint32_t pos = (uint32_t)__builtin_ctz(LED_STATUS_PIN);
    LED_STATUS_PORT->MODER = (LED_STATUS_PORT->MODER & ~(3UL << (pos * 2U))) | (1UL << (pos * 2U));
    for (;;) {
        LED_STATUS_PORT->ODR ^= LED_STATUS_PIN;
        for (volatile uint32_t i = 0; i < 200000; i++) {
        }
    }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file;
    (void)line;
    Error_Handler();
}
#endif
