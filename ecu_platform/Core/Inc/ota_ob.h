/*
 * Option-byte launch register sequence for the SWAP_BANK commit (ota_hw.c). A header so a host test can compile the
 * exact same code against a fake FLASH register block (ota_host_tests/obseq_test). always_inline: it is used from a
 * RAM function and must not call into flash. Needs FLASH_TypeDef/FLASH_* bit macros (CMSIS or the host fake).
 *
 * The staged value sits in OPTSR_PRG. OPTSTART in OPTCR is ignored while OPTCR.OPTLOCK is set (HAL_FLASH_OB_Lock
 * sets it), so the keys are written again here. Returns 1 when OPTSR_CUR.SWAP_BANK matches OPTSR_PRG afterwards.
 */
#ifndef OTA_OB_H
#define OTA_OB_H

#define OTA_OB_KEY1     0x08192A3BU
#define OTA_OB_KEY2     0x4C5D6E7FU
#define OTA_NS_KEY1     0x45670123U
#define OTA_NS_KEY2     0xCDEF89ABU

/* Register access hooks: a host test overrides them to model the silicon (key sequences, OPTLOCK). */
#ifndef OTA_OB_WR
#define OTA_OB_WR(f, reg, v)    ((f)->reg = (v))
#define OTA_OB_RD(f, reg)       ((f)->reg)
#endif

__attribute__((always_inline)) static inline int ota_ob_launch(FLASH_TypeDef *f)
{
    if ((OTA_OB_RD(f, NSCR) & FLASH_CR_LOCK) != 0U) {
        OTA_OB_WR(f, NSKEYR, OTA_NS_KEY1);
        OTA_OB_WR(f, NSKEYR, OTA_NS_KEY2);
    }
    if ((OTA_OB_RD(f, OPTCR) & FLASH_OPTCR_OPTLOCK) != 0U) {
        OTA_OB_WR(f, OPTKEYR, OTA_OB_KEY1);
        OTA_OB_WR(f, OPTKEYR, OTA_OB_KEY2);
    }
    OTA_OB_WR(f, OPTCR, OTA_OB_RD(f, OPTCR) | FLASH_OPTCR_OPTSTART);
    while ((OTA_OB_RD(f, NSSR) & (FLASH_SR_BSY | FLASH_SR_WBNE | FLASH_SR_DBNE)) != 0U) {
    }
    return ((OTA_OB_RD(f, OPTSR_PRG) ^ OTA_OB_RD(f, OPTSR_CUR)) & FLASH_OPTSR_SWAP_BANK) == 0U;
}

#endif
