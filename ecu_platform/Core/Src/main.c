/*
 * Electronic Control Unit (STM32H563RIT6) - MPU, HAL init, clock, GPIO, then hand over to ThreadX.
 * The MPU makes the RO/OTP system area (UID, calibration) non-cacheable; see MPU_Config().
 */
#include "main.h"
#include "ota.h"
#include "tx_api.h"

static void MPU_Config(void);
static void SystemClock_Config(void);
static void GPIO_Init(void);

int main(void)
{
    MPU_Config();
    HAL_Init();               /* SysTick at 1 kHz from the reset clock (HSI 32 MHz) */
    ota_boot_early();         /* OTA boot state / rollback (may reset) and the IWDG (16 s): see ota.h */
    SystemClock_Config();     /* 250 MHz from HSE; HAL re-arms SysTick at 1 kHz */
    GPIO_Init();

    tx_kernel_enter();        /* never returns */

    for (;;) {
    }
}

/*
 * ST: the RO/OTP system area at 0x08FFF800.. (UID, flash size, package, TS/VREFINT calibration) must be
 * non-cacheable, otherwise reading it raises a BusFault. Region 0 covers 0x08FFF000-0x08FFFFFF (base and
 * limit are 32-byte aligned; the limit is inclusive of its last 32-byte block), read-only, no execute.
 */
static void MPU_Config(void)
{
    MPU_Attributes_InitTypeDef attr = {0};
    MPU_Region_InitTypeDef region = {0};

    HAL_MPU_Disable();

    attr.Number     = MPU_ATTRIBUTES_NUMBER0;
    attr.Attributes = MPU_NOT_CACHEABLE;
    HAL_MPU_ConfigMemoryAttributes(&attr);

    region.Enable           = MPU_REGION_ENABLE;
    region.Number           = MPU_REGION_NUMBER0;
    region.BaseAddress      = 0x08FFF000UL;
    region.LimitAddress     = 0x08FFFFFFUL;
    region.AttributesIndex  = MPU_ATTRIBUTES_NUMBER0;
    region.AccessPermission = MPU_REGION_ALL_RO;
    region.DisableExec      = MPU_INSTRUCTION_ACCESS_DISABLE;
    region.IsShareable      = MPU_ACCESS_NOT_SHAREABLE;
    HAL_MPU_ConfigRegion(&region);

    HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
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
    osc.PLL.PLLQ       = 5;     /* PLL1Q = 100 MHz: SDMMC1 kernel clock (see below) */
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

    /*
     * SDMMC1 kernel clock = PLL1Q = 500 / 5 = 100 MHz (reset default source is already PLL1Q, but its
     * output is disabled until a peripheral selection enables it; this selects it explicitly).
     * SPI1 (SD card) also takes PLL1Q explicitly. Anything else later put on PLL1Q (SPI2/3, RNG, SAI,
     * FDCAN kernel clocks) shares this 100 MHz.
     */
    RCC_PeriphCLKInitTypeDef pclk = {0};
    pclk.PeriphClockSelection = RCC_PERIPHCLK_SDMMC1 | RCC_PERIPHCLK_SPI1;
    pclk.Sdmmc1ClockSelection = RCC_SDMMC1CLKSOURCE_PLL1Q;
    pclk.Spi1ClockSelection   = RCC_SPI1CLKSOURCE_PLL1Q;
    if (HAL_RCCEx_PeriphCLKConfig(&pclk) != HAL_OK) {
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

    /* D2 is the Ethernet link LED (driven by eth_if.c): start off. */
    LED_AUX_CLK_ENABLE();
    HAL_GPIO_WritePin(LED_AUX_PORT, LED_AUX_PIN, GPIO_PIN_RESET);
    gpio.Pin = LED_AUX_PIN;
    HAL_GPIO_Init(LED_AUX_PORT, &gpio);

    /* SD chip select (PB6): write ODR high before switching to output so CS never glitches low. */
    SD_CS_CLK_ENABLE();
    HAL_GPIO_WritePin(SD_CS_PORT, SD_CS_PIN, GPIO_PIN_SET);
    gpio.Pin = SD_CS_PIN;
    HAL_GPIO_Init(SD_CS_PORT, &gpio);

    /* Radio RESET_N (PA9): write ODR high before switching to output so it never glitches low at boot. */
    RADIO_GPIOA_CLK_ENABLE();
    HAL_GPIO_WritePin(RADIO_RESET_PORT, RADIO_RESET_PIN, GPIO_PIN_SET);
    gpio.Pin = RADIO_RESET_PIN;
    HAL_GPIO_Init(RADIO_RESET_PORT, &gpio);

    /* Radio BUSY (module output) and WAKEUP_IN (external pull-up): plain inputs. */
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pin  = RADIO_BUSY_PIN | RADIO_WAKEUP_PIN;
    HAL_GPIO_Init(RADIO_BUSY_PORT, &gpio);
    gpio.Mode = GPIO_MODE_OUTPUT_PP;

    /* PHY nRST: drive low before switching to output; the Ethernet thread releases it. */
    ETH_PHY_RST_CLK_ENABLE();
    HAL_GPIO_WritePin(ETH_PHY_RST_PORT, ETH_PHY_RST_PIN, GPIO_PIN_RESET);
    gpio.Pin = ETH_PHY_RST_PIN;
    HAL_GPIO_Init(ETH_PHY_RST_PORT, &gpio);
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
