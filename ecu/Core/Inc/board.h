/*
 * Electronic Control Unit board pin map (STM32H563RIT6, LQFP-64).
 * Source: electrical/central_telemetry_computer/mcu.kicad_sch (netlist).
 */
#ifndef BOARD_H
#define BOARD_H

#include "stm32h5xx_hal.h"

/* D1 status LED (red), PC7 / pin 38, active high; cathode to GND through R14 330R. */
#define LED_STATUS_PORT          GPIOC
#define LED_STATUS_PIN           GPIO_PIN_7
#define LED_STATUS_CLK_ENABLE()  __HAL_RCC_GPIOC_CLK_ENABLE()

/*
 * D2 (red), PC8 / pin 39, active high; cathode to GND through R22 330R.
 * Ethernet link LED: on = link up (driven by eth_if.c).
 */
#define LED_AUX_PORT             GPIOC
#define LED_AUX_PIN              GPIO_PIN_8
#define LED_AUX_CLK_ENABLE()     __HAL_RCC_GPIOC_CLK_ENABLE()

/*
 * Ethernet: LAN8742A PHY over RMII, all MCU pins AF11. The PHY has its own 25 MHz crystal (Y2) and
 * supplies the 50 MHz REF_CLK to the MCU (nINTSEL strapped low by R66 -> pin 14 is REFCLKO).
 * Straps: MODE[2:0] = 111 (all capable, autoneg on; R54-R56 pull-ups on RXD0/RXD1/CRS_DV),
 * PHYAD0 = 0 (RXER pulled low by R63) -> MDIO address 0.
 */
#define ETH_GPIO_AF              GPIO_AF11_ETH

#define ETH_REF_CLK_PORT         GPIOA      /* PA1: PHY REFCLKO (pin 14), 50 MHz input */
#define ETH_REF_CLK_PIN          GPIO_PIN_1
#define ETH_MDIO_PORT            GPIOA      /* PA2: PHY MDIO (R57 10k pull-up) */
#define ETH_MDIO_PIN             GPIO_PIN_2
#define ETH_MDC_PORT             GPIOC      /* PC1: PHY MDC */
#define ETH_MDC_PIN              GPIO_PIN_1
#define ETH_CRS_DV_PORT          GPIOA      /* PA7: PHY CRS_DV */
#define ETH_CRS_DV_PIN           GPIO_PIN_7
#define ETH_RXD0_PORT            GPIOC      /* PC4: PHY RXD0 */
#define ETH_RXD0_PIN             GPIO_PIN_4
#define ETH_RXD1_PORT            GPIOC      /* PC5: PHY RXD1 */
#define ETH_RXD1_PIN             GPIO_PIN_5
#define ETH_TX_EN_PORT           GPIOA      /* PA5: PHY TXEN */
#define ETH_TX_EN_PIN            GPIO_PIN_5
#define ETH_TXD0_PORT            GPIOB      /* PB12: PHY TXD0 */
#define ETH_TXD0_PIN             GPIO_PIN_12
#define ETH_TXD1_PORT            GPIOB      /* PB15: PHY TXD1 */
#define ETH_TXD1_PIN             GPIO_PIN_15

/* PC6: PHY nRST, active low, plain GPIO. R6 10k pull-down holds the PHY in reset until firmware drives it high. */
#define ETH_PHY_RST_PORT         GPIOC
#define ETH_PHY_RST_PIN          GPIO_PIN_6
#define ETH_PHY_RST_CLK_ENABLE() __HAL_RCC_GPIOC_CLK_ENABLE()

#define ETH_PHY_ADDR             0U

/*
 * Radio (U4 FGH100M, Morse Micro MM6108 Wi-Fi HaLow) over SDIO on SDMMC1, all SDMMC pins AF12.
 * Each line has a 0R series resistor and a 47k pull-up to the module VDD_IO (3.3 V), so no MCU pulls.
 * D0 is PB13 (not PC8: that is the D2 link LED).
 */
#define RADIO_SDMMC_AF           GPIO_AF12_SDMMC1

#define RADIO_SDMMC_CK_PORT      GPIOC      /* PC12 */
#define RADIO_SDMMC_CK_PIN       GPIO_PIN_12
#define RADIO_SDMMC_CMD_PORT     GPIOD      /* PD2 */
#define RADIO_SDMMC_CMD_PIN      GPIO_PIN_2
#define RADIO_SDMMC_D0_PORT      GPIOB      /* PB13 */
#define RADIO_SDMMC_D0_PIN       GPIO_PIN_13
#define RADIO_SDMMC_D1_PORT      GPIOC      /* PC9 */
#define RADIO_SDMMC_D1_PIN       GPIO_PIN_9
#define RADIO_SDMMC_D2_PORT      GPIOC      /* PC10 */
#define RADIO_SDMMC_D2_PIN       GPIO_PIN_10
#define RADIO_SDMMC_D3_PORT      GPIOC      /* PC11 */
#define RADIO_SDMMC_D3_PIN       GPIO_PIN_11

/*
 * PA9: module RESET_N, active low, through R16 1k into C17 2.2uF, R25 220k pull-up to VDD_IO.
 * The module leaves reset by itself ~0.5 s after power-up; drive low >= 20 ms to reset deterministically.
 */
#define RADIO_RESET_PORT         GPIOA
#define RADIO_RESET_PIN          GPIO_PIN_9
#define RADIO_GPIOA_CLK_ENABLE() __HAL_RCC_GPIOA_CLK_ENABLE()

/* PA8: module BUSY, output from the module (10k pull-down) -> input, no pull. */
#define RADIO_BUSY_PORT          GPIOA
#define RADIO_BUSY_PIN           GPIO_PIN_8

/* PA10: module WAKEUP_IN, 10k pull-up to VBAT_RF -> input, no pull (module stays awake). */
#define RADIO_WAKEUP_PORT        GPIOA
#define RADIO_WAKEUP_PIN         GPIO_PIN_10

/*
 * SD card (J1) on SPI1, all pins AF5. 10k pull-ups on CS/MOSI/MISO, no card-detect pin.
 * PB3/PB4 reset as JTAG pins; AF5 overrides that (only SWD is used).
 */
#define SD_SPI_AF                GPIO_AF5_SPI1

#define SD_SCK_PORT              GPIOB      /* PB3 */
#define SD_SCK_PIN               GPIO_PIN_3
#define SD_MISO_PORT             GPIOB      /* PB4 */
#define SD_MISO_PIN              GPIO_PIN_4
#define SD_MOSI_PORT             GPIOB      /* PB5 */
#define SD_MOSI_PIN              GPIO_PIN_5

/* PB6: chip select, plain GPIO output, idle high. */
#define SD_CS_PORT               GPIOB
#define SD_CS_PIN                GPIO_PIN_6
#define SD_CS_CLK_ENABLE()       __HAL_RCC_GPIOB_CLK_ENABLE()

/* Y1: 25 MHz crystal on PH0 / PH1 (HSE_VALUE in stm32h5xx_hal_conf.h). */

#endif /* BOARD_H */
