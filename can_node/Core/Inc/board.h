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

/* GPS receiver (Adafruit Ultimate GPS, MTK3339) on USART1, header J4 pins 7/8 (originally labelled SPI CS0/CS1).
 * PB6 = USART1_TX (AF7) -> GPS RX, PB7 = USART1_RX (AF7) <- GPS TX. No external pull-ups. */
#define GPS_UART_PORT              GPIOB
#define GPS_UART_TX_PIN            GPIO_PIN_6
#define GPS_UART_RX_PIN            GPIO_PIN_7
#define GPS_UART_AF                GPIO_AF7_USART1
#define GPS_UART_GPIO_CLK_ENABLE() __HAL_RCC_GPIOB_CLK_ENABLE()

/* IMU (BNO086 breakout, I2C mode, PS0/PS1 low) on header J5: I2C2, PB13 = SDA, PB10 = SCL (AF4). 4.7 k pull-ups to
 * 3V3 on the board (no internal pull-ups). Header J4 pins 4-6 are SPI1-capable (PB3..PB5), but pins 5/6 carry the IMU
 * RST / INT wires; there is no WAKE wire (PS0 low, I2C mode). */
#define IMU_I2C_PORT               GPIOB
#define IMU_I2C_SCL_PIN            GPIO_PIN_10
#define IMU_I2C_SDA_PIN            GPIO_PIN_13
#define IMU_I2C_AF                 GPIO_AF4_I2C2
#define IMU_I2C_GPIO_CLK_ENABLE()  __HAL_RCC_GPIOB_CLK_ENABLE()

/* BNO086 RST (active low, 10 k pull-up on the breakout) = header J4 pin 5 = PB4 (JTAG NJTRST at reset, used as GPIO;
 * SWD only needs PA13 / PA14). BNO086 INT (active low, asserted while the sensor has data) = J4 pin 6 = PB5, EXTI5. */
#define IMU_RST_PORT               GPIOB
#define IMU_RST_PIN                GPIO_PIN_4
#define IMU_INT_PORT               GPIOB
#define IMU_INT_PIN                GPIO_PIN_5
#define IMU_INT_IRQn               EXTI5_IRQn

/* Y1: 25 MHz crystal on PH0 / PH1 (HSE_VALUE in stm32h5xx_hal_conf.h). */

#endif /* BOARD_H */
