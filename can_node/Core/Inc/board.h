/*
 * CAN node board pin map (STM32H503RBT6, LQFP-64).
 * Source: electrical/can_node/mcu.kicad_sch.
 */
#ifndef BOARD_H
#define BOARD_H

#include "stm32h5xx_hal.h"

/* D2 status LED (red), PC12 / pin 53, active high through R4 330R. */
#define LED_STATUS_PORT          GPIOC
#define LED_STATUS_PIN           GPIO_PIN_12
#define LED_STATUS_CLK_ENABLE()  __HAL_RCC_GPIOC_CLK_ENABLE()

/* Y1: 25 MHz crystal on PH0 / PH1 (HSE_VALUE in stm32h5xx_hal_conf.h). */

#endif /* BOARD_H */
