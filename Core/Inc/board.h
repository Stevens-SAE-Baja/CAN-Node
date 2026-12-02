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

/* UART (node_uart_*) on USART1, header J4 pins 7/8 (also PIN_CS0 / PIN_CS1).
 * PB6 = USART1_TX (AF7), PB7 = USART1_RX (AF7). No external pull-ups. */
#define UART_PORT                  GPIOB
#define UART_TX_PIN                GPIO_PIN_6
#define UART_RX_PIN                GPIO_PIN_7
#define UART_AF                    GPIO_AF7_USART1
#define UART_GPIO_CLK_ENABLE()     __HAL_RCC_GPIOB_CLK_ENABLE()

/* I2C (node_i2c_*) on I2C2, header J5: PB13 = SDA, PB10 = SCL (AF4). 4.7 k pull-ups to 3V3 on the board (no internal
 * pull-ups). */
#define I2C_PORT                   GPIOB
#define I2C_SCL_PIN                GPIO_PIN_10
#define I2C_SDA_PIN                GPIO_PIN_13
#define I2C_AF                     GPIO_AF4_I2C2
#define I2C_GPIO_CLK_ENABLE()      __HAL_RCC_GPIOB_CLK_ENABLE()

/* Header J4 pins 4..9 are PB3..PB8: PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CS0, PIN_CS1, PIN_CS2 (harness/Src/node_pins.c).
 * PB4 is JTAG NJTRST at reset and is used as GPIO; SWD only needs PA13 / PA14. */

/* Y1: 25 MHz crystal on PH0 / PH1 (HSE_VALUE in stm32h5xx_hal_conf.h). */

#endif /* BOARD_H */
