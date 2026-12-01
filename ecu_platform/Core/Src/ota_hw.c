/*
 * OTA on the STM32H563: the ota_port.h shim (HAL flash driver, option bytes, TAMP backup registers, IWDG, ThreadX lock
 * and time) and the low-priority OTA thread that runs ota_worker_step() (ota.c).
 *
 * ---- Flash layout / bank swap ----
 * The running image always executes from logical 0x08000000 and the inactive bank is always at logical 0x08100000,
 * whatever FLASH_OPTSR.SWAP_BANK says: SWAP_BANK exchanges which physical bank is mapped at which logical address.
 * Programming is by (logical) address and needs no bank knowledge. ERASING is different: FLASH_NSCR.BKSEL selects the
 * PHYSICAL bank and ignores SWAP_BANK; ST's HAL does not compensate (FLASH_Erase_Sector just copies Banks into BKSEL).
 * Sources: ST's SVD description of FLASH_NSCR/SECCR BKSEL ("The bit selects physical bank, SWAP_BANK setting is
 * ignored", as shown in the stm32h5 PAC docs), ST's FLASH_EraseProgram example GetBank() (swap set: address below 1 MB
 * -> FLASH_BANK_2), NuttX issue 16417 (erase by logical bank after a swap hit the running image). The RM0481 text
 * itself could not be read here; CONFIRMED ON SILICON 2026-11-20 (H503 bench test, same FLASH IP: SWAP_BANK=1, erase
 * with BKSEL=0 cleared the bank at logical 0x0801xxxx). ota.c still verifies the choice at run time before erasing
 * anything else (marker programmed in sector 101 of the inactive window, erased with this BKSEL, must disappear;
 * sector 101 lies beyond the running image so a wrong guess is harmless); INFO reports bksel_mode (1 = physical as
 * assumed, 2 = logical fallback was needed, OTA_E_BKSEL = both failed).
 *
 * ---- Option byte sequence ----
 * ota_port_swap_toggle(): HAL_FLASH_OB_Unlock, HAL_FLASHEx_OBProgram(OB_USER_SWAP_BANK) (writes FLASH_OPTSR_PRG),
 * read-back check, HAL_FLASH_OB_Lock (sets OPTCR.OPTLOCK) and HAL_FLASH_Lock; only the PRG register is staged.
 * ota_port_reset() then runs ob_launch_and_reset() from RAM with interrupts off (flash code could be the other bank
 * once the swap takes effect): ota_ob_launch() (ota_ob.h) re-writes the NSKEYR/OPTKEYR keys if the locks are set
 * (OPTSTART is ignored while OPTLOCK is set; this was the bug found on the bench), sets OPTSTART and waits for
 * BSY/WBNE/DBNE. OPTSR_CUR shows the new SWAP_BANK immediately, the bank mapping changes at the reset that follows
 * (SYSRESETREQ). If OPTSR_CUR still differs from PRG after the launch the reset happens anyway (the boot word then
 * treats it as an interrupted commit) and TAMP BKP2R is set to OTA_SWAPFAIL_MAGIC; INFO flags bit 1 reports it.
 */
#include "main.h"
#include "ota.h"
#include "ota_port.h"
#include "ota_ob.h"
#include "tx_api.h"

#define OTA_THREAD_STACK_SIZE   8192U           /* mbedTLS ECDSA runs here */
#define OTA_THREAD_PRIORITY     20U             /* below every other thread */
#define OTA_IDLE_SLEEP_MS       10U
#define WDG_RELOAD              2000U           /* LSI 32 kHz / 256 = 125 Hz: 16 s */

static TX_MUTEX ota_mutex;
static TX_THREAD ota_thread;
static ULONG ota_thread_stack[OTA_THREAD_STACK_SIZE / sizeof(ULONG)];
static IWDG_HandleTypeDef hiwdg;

extern uint32_t _sidata, _sdata, _edata;

uint32_t ota_port_now_ms(void)
{
    return HAL_GetTick();
}

void ota_port_lock(void)
{
    (void)tx_mutex_get(&ota_mutex, TX_WAIT_FOREVER);
}

void ota_port_unlock(void)
{
    (void)tx_mutex_put(&ota_mutex);
}

void ota_port_yield(void)
{
    tx_thread_sleep(1);
}

int ota_port_exec_ok(void)
{
    uint32_t pc = (uint32_t)(uintptr_t)&ota_port_exec_ok;

    return pc >= 0x08000000UL && pc < OTA_INACTIVE_BASE;
}

uint32_t ota_port_running_image_end(void)
{
    return (uint32_t)(uintptr_t)&_sidata + ((uint32_t)(uintptr_t)&_edata - (uint32_t)(uintptr_t)&_sdata);
}

int ota_port_swap_get(void)
{
    return (FLASH->OPTSR_CUR & FLASH_OPTSR_SWAP_BANK) != 0U;
}

/*
 * HAL bank (FLASH_BANK_1 -> BKSEL 0, FLASH_BANK_2 -> BKSEL 1) for the bank mapped at logical 0x08100000.
 * mode 1 (physical BKSEL, see the file comment): SWAP_BANK = 0: physical bank 2 is at 0x08100000 -> BANK_2;
 *                                                SWAP_BANK = 1: physical bank 1 is at 0x08100000 -> BANK_1.
 * mode 2 (fallback if BKSEL turned out to be logical): always BANK_2.
 */
static uint32_t inactive_bksel_bank(uint32_t mode)
{
    if (mode == 2U) {
        return FLASH_BANK_2;
    }
    return ota_port_swap_get() ? FLASH_BANK_1 : FLASH_BANK_2;
}

int ota_port_erase_sector(uint32_t sector, uint32_t bksel_mode)
{
    FLASH_EraseInitTypeDef er = {0};
    uint32_t err = 0;
    int rc = -1;

    if (sector >= OTA_SLOT_SECTORS || (bksel_mode != 1U && bksel_mode != 2U) || !ota_port_exec_ok()) {
        return -1;                              /* never the MM6108 store sectors 102..127 */
    }
    er.TypeErase = FLASH_TYPEERASE_SECTORS;
    er.Banks = inactive_bksel_bank(bksel_mode);
    er.Sector = sector;
    er.NbSectors = 1;
    if (HAL_FLASH_Unlock() == HAL_OK) {
        rc = (HAL_FLASHEx_Erase(&er, &err) == HAL_OK) ? 0 : -1;
        (void)HAL_FLASH_Lock();
    }
    (void)HAL_ICACHE_Invalidate();
    return rc;
}

int ota_port_program(uint32_t offset, const uint8_t *data, uint32_t len)
{
    int rc = 0;

    if ((offset % 16U) != 0U || (len % 16U) != 0U || offset + len > OTA_SLOT_SIZE || !ota_port_exec_ok() ||
        HAL_FLASH_Unlock() != HAL_OK) {
        return -1;
    }
    for (uint32_t i = 0; i < len && rc == 0; i += 16U) {
        uint32_t q[4];
        int blank = 1;

        for (uint32_t k = 0; k < 16U; k++) {
            blank &= (data[i + k] == 0xFFU);
        }
        if (blank) {
            continue;                           /* erased flash already reads 0xFF; never program a quad-word twice */
        }
        for (uint32_t k = 0; k < 4U; k++) {
            q[k] = (uint32_t)data[i + 4U * k] | ((uint32_t)data[i + 4U * k + 1U] << 8) |
                   ((uint32_t)data[i + 4U * k + 2U] << 16) | ((uint32_t)data[i + 4U * k + 3U] << 24);
        }
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_QUADWORD, OTA_INACTIVE_BASE + offset + i, (uint32_t)(uintptr_t)q) !=
            HAL_OK) {
            rc = -1;
        }
    }
    (void)HAL_FLASH_Lock();
    (void)HAL_ICACHE_Invalidate();
    return rc;
}

const uint8_t *ota_port_slot_read(void)
{
    (void)HAL_ICACHE_Invalidate();              /* the cache may hold stale contents of the inactive bank */
    return (const uint8_t *)OTA_INACTIVE_BASE;
}

int ota_port_swap_toggle(void)
{
    FLASH_OBProgramInitTypeDef ob = {0};
    int want = !ota_port_swap_get();
    int rc = -1;

    ob.OptionType = OPTIONBYTE_USER;
    ob.USERType = OB_USER_SWAP_BANK;
    ob.USERConfig = want ? OB_SWAP_BANK_ENABLE : OB_SWAP_BANK_DISABLE;
    if (HAL_FLASH_Unlock() == HAL_OK) {
        if (HAL_FLASH_OB_Unlock() == HAL_OK) {
            if (HAL_FLASHEx_OBProgram(&ob) == HAL_OK &&
                ((FLASH->OPTSR_PRG & FLASH_OPTSR_SWAP_BANK) != 0U) == (want != 0)) {
                rc = 0;
            }
            (void)HAL_FLASH_OB_Lock();
        }
        (void)HAL_FLASH_Lock();
    }
    return rc;
}

/* Runs from RAM (.data, copied by the startup code): launch the staged option bytes, then reset. */
__attribute__((section(".RamFunc"), noinline, long_call)) static void ob_launch_and_reset(void)
{
    __disable_irq();
    TAMP->BKP2R = ota_ob_launch(FLASH) ? 0U : OTA_SWAPFAIL_MAGIC;
    __DSB();
    SCB->AIRCR = (0x5FAUL << SCB_AIRCR_VECTKEY_Pos) | (SCB->AIRCR & SCB_AIRCR_PRIGROUP_Msk) | SCB_AIRCR_SYSRESETREQ_Msk;
    __DSB();
    for (;;) {
    }
}

static void bkp_enable(void);

void ota_port_reset(void)
{
    if (((FLASH->OPTSR_PRG ^ FLASH->OPTSR_CUR) & FLASH_OPTSR_SWAP_BANK) != 0U) {
        bkp_enable();                           /* ob_launch_and_reset() writes TAMP directly */
        ob_launch_and_reset();
    }
    __DSB();
    NVIC_SystemReset();
}

/* ---- boot state words in TAMP backup registers (survive resets, not power loss) ---- */

static void bkp_enable(void)
{
    SET_BIT(RCC->APB3ENR, RCC_APB3ENR_RTCAPBEN);
    (void)READ_BIT(RCC->APB3ENR, RCC_APB3ENR_RTCAPBEN);
    HAL_PWR_EnableBkUpAccess();
}

uint32_t ota_port_bkp_get(int idx)
{
    bkp_enable();
    return (&TAMP->BKP0R)[idx];
}

void ota_port_bkp_set(int idx, uint32_t v)
{
    bkp_enable();
    (&TAMP->BKP0R)[idx] = v;
}

/* ---- IWDG ---- */

void ota_port_wdg_start(void)
{
    __HAL_DBGMCU_FREEZE_IWDG();                 /* stopped while a debugger halts the core (BMP flashing, gdb) */
    hiwdg.Instance = IWDG;
    hiwdg.Init.Prescaler = IWDG_PRESCALER_256;
    hiwdg.Init.Reload = WDG_RELOAD;
    hiwdg.Init.Window = IWDG_WINDOW_DISABLE;
    hiwdg.Init.EWI = 0;
    if (HAL_IWDG_Init(&hiwdg) != HAL_OK) {
        Error_Handler();
    }
}

void ota_port_wdg_kick(void)
{
    (void)HAL_IWDG_Refresh(&hiwdg);
}

/* ---- thread ---- */

static void ota_thread_entry(ULONG arg)
{
    (void)arg;
    for (;;) {
        if (ota_worker_step()) {
            tx_thread_sleep(1);
        } else {
            tx_thread_sleep(OTA_IDLE_SLEEP_MS * TX_TIMER_TICKS_PER_SECOND / 1000UL);
        }
    }
}

void ota_create(void)
{
    if (tx_mutex_create(&ota_mutex, "ota", TX_INHERIT) != TX_SUCCESS ||
        tx_thread_create(&ota_thread, "ota", ota_thread_entry, 0, ota_thread_stack, sizeof(ota_thread_stack),
                         OTA_THREAD_PRIORITY, OTA_THREAD_PRIORITY, TX_NO_TIME_SLICE, TX_AUTO_START) != TX_SUCCESS) {
        Error_Handler();
    }
}
