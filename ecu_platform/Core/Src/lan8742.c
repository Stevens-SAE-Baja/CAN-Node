/*
 * Minimal LAN8742A PHY driver (see lan8742.h).
 */
#include "lan8742.h"
#include "tx_api.h"

#define LAN8742_ID1              0x0007U
#define LAN8742_ID2_MASK         0xFFF0U
#define LAN8742_ID2_VALUE        0xC130U
#define LAN8742_RESET_TIMEOUT_MS 500U

static int phy_read(ETH_HandleTypeDef *heth, uint32_t addr, uint32_t reg, uint32_t *val)
{
    return (HAL_ETH_ReadPHYRegister(heth, addr, reg, val) == HAL_OK) ? 0 : LAN8742_ERR_MDIO;
}

int lan8742_init(ETH_HandleTypeDef *heth, uint32_t addr, uint32_t *phy_id)
{
    uint32_t id1, id2, bcr;

    if (phy_read(heth, addr, LAN8742_PHYID1, &id1) != 0 ||
        phy_read(heth, addr, LAN8742_PHYID2, &id2) != 0) {
        return LAN8742_ERR_MDIO;
    }
    id1 &= 0xFFFFU;
    id2 &= 0xFFFFU;
    *phy_id = (id1 << 16) | id2;
    if (id1 != LAN8742_ID1 || (id2 & LAN8742_ID2_MASK) != LAN8742_ID2_VALUE) {
        return LAN8742_ERR_ID;
    }

    if (HAL_ETH_WritePHYRegister(heth, addr, LAN8742_BCR, LAN8742_BCR_RESET) != HAL_OK) {
        return LAN8742_ERR_MDIO;
    }
    for (uint32_t waited = 0;; waited++) {
        if (phy_read(heth, addr, LAN8742_BCR, &bcr) != 0) {
            return LAN8742_ERR_MDIO;
        }
        if ((bcr & LAN8742_BCR_RESET) == 0U) {
            break;
        }
        if (waited >= LAN8742_RESET_TIMEOUT_MS) {
            return LAN8742_ERR_RESET;
        }
        tx_thread_sleep(1);
    }

    if (HAL_ETH_WritePHYRegister(heth, addr, LAN8742_BCR,
                                 LAN8742_BCR_AN_ENABLE | LAN8742_BCR_AN_RESTART) != HAL_OK) {
        return LAN8742_ERR_MDIO;
    }
    return LAN8742_OK;
}

int lan8742_get_link(ETH_HandleTypeDef *heth, uint32_t addr)
{
    uint32_t bsr, pscsr;

    /* Link status latches low: the first read returns (and clears) a past drop. */
    if (phy_read(heth, addr, LAN8742_BSR, &bsr) != 0 ||
        phy_read(heth, addr, LAN8742_BSR, &bsr) != 0) {
        return LAN8742_ERR_MDIO;
    }
    if ((bsr & LAN8742_BSR_LINK) == 0U) {
        return LAN8742_LINK_DOWN;
    }
    if (phy_read(heth, addr, LAN8742_PSCSR, &pscsr) != 0) {
        return LAN8742_ERR_MDIO;
    }
    if ((pscsr & LAN8742_PSCSR_AUTODONE) == 0U) {
        return LAN8742_LINK_DOWN;
    }

    switch (pscsr & LAN8742_PSCSR_SPEED_MSK) {
    case LAN8742_PSCSR_10HD:  return LAN8742_LINK_10_HALF;
    case LAN8742_PSCSR_10FD:  return LAN8742_LINK_10_FULL;
    case LAN8742_PSCSR_100HD: return LAN8742_LINK_100_HALF;
    case LAN8742_PSCSR_100FD: return LAN8742_LINK_100_FULL;
    default:                  return LAN8742_LINK_DOWN;
    }
}
