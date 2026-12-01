/*
 * Minimal LAN8742A PHY driver over the HAL MDIO accessors: identify, reset, start autonegotiation, read link.
 * Blocking; call from a ThreadX thread (lan8742_init sleeps between reset polls).
 */
#ifndef LAN8742_H
#define LAN8742_H

#include "stm32h5xx_hal.h"

#define LAN8742_OK               0
#define LAN8742_ERR_MDIO        (-1)    /* HAL MDIO read/write failed */
#define LAN8742_ERR_ID          (-2)    /* PHY ID mismatch (not a LAN8742A at this address) */
#define LAN8742_ERR_RESET       (-3)    /* soft reset bit did not clear in time */

/* PHY registers */
#define LAN8742_BCR              0U     /* basic control */
#define LAN8742_BSR              1U     /* basic status */
#define LAN8742_PHYID1           2U
#define LAN8742_PHYID2           3U
#define LAN8742_PSCSR            31U    /* special control/status */

#define LAN8742_BCR_RESET        (1UL << 15)
#define LAN8742_BCR_AN_ENABLE    (1UL << 12)
#define LAN8742_BCR_AN_RESTART   (1UL << 9)
#define LAN8742_BSR_LINK         (1UL << 2)     /* latching low */
#define LAN8742_PSCSR_AUTODONE   (1UL << 12)
#define LAN8742_PSCSR_SPEED_MSK  (7UL << 2)
#define LAN8742_PSCSR_10HD       (1UL << 2)
#define LAN8742_PSCSR_10FD       (5UL << 2)
#define LAN8742_PSCSR_100HD      (2UL << 2)
#define LAN8742_PSCSR_100FD      (6UL << 2)

enum lan8742_link {
    LAN8742_LINK_DOWN = 0,
    LAN8742_LINK_10_HALF,
    LAN8742_LINK_10_FULL,
    LAN8742_LINK_100_HALF,
    LAN8742_LINK_100_FULL,
};

/* Returns LAN8742_OK or a negative LAN8742_ERR_*; *phy_id = (ID1 << 16) | ID2 even on ID mismatch. */
int lan8742_init(ETH_HandleTypeDef *heth, uint32_t addr, uint32_t *phy_id);

/* Returns enum lan8742_link, or a negative LAN8742_ERR_*. */
int lan8742_get_link(ETH_HandleTypeDef *heth, uint32_t addr);

#endif /* LAN8742_H */
