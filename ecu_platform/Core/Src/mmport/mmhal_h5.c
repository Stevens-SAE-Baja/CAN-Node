/*
 * Copyright 2021-2025 Morse Micro
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Adapted for the STM32H563 ECU from the MM-IoT-SDK platform shims mm_shims/mmhal_core.c and mm_shims/mmhal_os.c
 * (deep-sleep vetoes, hardware RNG, ISR state, reset). This board never sleeps, so the sleep hooks are no-ops.
 */
#include "main.h"
#include "mmhal_core.h"
#include "mmhal_os.h"
#include "mmosal.h"
#include <string.h>

#define RNG_MAX_ATTEMPTS 100U

static RNG_HandleTypeDef hrng;
static struct mmosal_mutex *rng_mutex;
static volatile uint32_t deep_sleep_vetos;
static volatile int rng_ready;

/* HAL hook: the RNG bus clock (the kernel clock is selected in mmhal_random_init). */
void HAL_RNG_MspInit(RNG_HandleTypeDef *h)
{
    (void)h;
    __HAL_RCC_RNG_CLK_ENABLE();
}

/* The H5 RNG needs its kernel clock: run it from HSI48 (a real TRNG is required for WPA3-SAE). */
void mmhal_random_init(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_PeriphCLKInitTypeDef pclk = {0};

    if (rng_ready) {
        return;
    }
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSI48;
    osc.HSI48State     = RCC_HSI48_ON;
    osc.PLL.PLLState   = RCC_PLL_NONE;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        Error_Handler();
    }
    pclk.PeriphClockSelection = RCC_PERIPHCLK_RNG;
    pclk.RngClockSelection    = RCC_RNGCLKSOURCE_HSI48;
    if (HAL_RCCEx_PeriphCLKConfig(&pclk) != HAL_OK) {
        Error_Handler();
    }
    hrng.Instance = RNG;
    hrng.Init.ClockErrorDetection = RNG_CED_ENABLE;
    if (HAL_RNG_Init(&hrng) != HAL_OK) {
        Error_Handler();
    }
    rng_mutex = mmosal_mutex_create("rng");
    MMOSAL_ASSERT(rng_mutex != NULL);
    rng_ready = 1;
}

uint32_t mmhal_random_u32(uint32_t min, uint32_t max)
{
    uint32_t rndm = 0;
    HAL_StatusTypeDef status = HAL_ERROR;

    if (!rng_ready) {
        mmhal_random_init();
    }
    for (uint32_t i = 0; i < RNG_MAX_ATTEMPTS; i++) {
        (void)mmosal_mutex_get(rng_mutex, UINT32_MAX);
        status = HAL_RNG_GenerateRandomNumber(&hrng, &rndm);
        (void)mmosal_mutex_release(rng_mutex);
        if (status == HAL_OK) {
            break;
        }
    }
    MMOSAL_ASSERT(status == HAL_OK);

    /* Caution: not uniformly distributed unless the range is the full 32 bits (as in the SDK shim). */
    if (min == 0U && max == UINT32_MAX) {
        return rndm;
    }
    return rndm % (max - min + 1U) + min;
}

void mmhal_set_deep_sleep_veto(uint8_t veto_id)
{
    MMOSAL_ASSERT(veto_id < 32U);
    mmosal_task_enter_critical();
    deep_sleep_vetos |= 1UL << veto_id;
    mmosal_task_exit_critical();
}

void mmhal_clear_deep_sleep_veto(uint8_t veto_id)
{
    MMOSAL_ASSERT(veto_id < 32U);
    mmosal_task_enter_critical();
    deep_sleep_vetos &= ~(1UL << veto_id);
    mmosal_task_exit_critical();
}

uint32_t mmhal_get_deep_sleep_veto(void)
{
    return deep_sleep_vetos;
}

void mmhal_early_init(void)
{
}

void mmhal_init(void)
{
    mmhal_random_init();
}

void mmhal_reset(void)
{
    NVIC_SystemReset();
}

enum mmhal_isr_state mmhal_get_isr_state(void)
{
    return (__get_IPSR() != 0U) ? MMHAL_IN_ISR : MMHAL_NOT_IN_ISR;
}

enum mmhal_sleep_state mmhal_sleep_prepare(uint32_t expected_idle_time_ms)
{
    (void)expected_idle_time_ms;
    return MMHAL_SLEEP_DISABLED;
}

uint32_t mmhal_sleep(enum mmhal_sleep_state sleep_state, uint32_t expected_idle_time_ms)
{
    (void)sleep_state;
    (void)expected_idle_time_ms;
    return 0;
}

void mmhal_sleep_abort(enum mmhal_sleep_state sleep_state)
{
    (void)sleep_state;
}

void mmhal_sleep_cleanup(void)
{
}
