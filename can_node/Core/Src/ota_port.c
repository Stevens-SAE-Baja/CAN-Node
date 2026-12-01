/*
 * CAN OTA firmware update, target side: the ota_hw.h shim on the STM32H503 (HAL flash + option bytes, TAMP backup
 * register, FDCAN TX through can_if.c, ThreadX time) and the "ota" thread that feeds received frames to ota.c.
 *
 * ---- Flash layout / bank swap ----
 * The running image always executes from logical 0x08000000 and the inactive bank is always at logical 0x08010000,
 * whatever the SWAP_BANK option bit (FLASH_OPTSR_SWAP_BANK) says: SWAP_BANK = 1 exchanges which physical bank is
 * mapped at which logical address. Programming is by (logical) address, so it needs no bank knowledge. Erasing
 * is different: FLASH_NSCR.BKSEL selects the PHYSICAL bank and ignores SWAP_BANK (RM0481 FLASH_NSCR BKSEL, STM32H5;
 * the H503 FLASH block is the same IP; ST's SVD text: "The bit selects physical bank, SWAP_BANK setting is
 * ignored"; ST's HAL does not compensate, see FLASH_Erase_Sector). This is a known pitfall (NuttX issue 16417: erase
 * after swap hit the running image). Hence inactive_bksel_bank().
 * Confirmed on silicon 2026-11-20 (H503 bench test: SWAP_BANK=1, BKSEL=0 erased the bank at logical 0x0801xxxx).
 *
 * ---- Option byte sequence (SWAP_BANK) ----
 * HAL_FLASH_OB_Unlock (OPTKEYR keys), HAL_FLASHEx_OBProgram (writes FLASH_OPTSR_PRG), HAL_FLASH_OB_Launch (sets
 * OPTSTART, waits BSY) and only then HAL_FLASH_OB_Lock (launching before locking is required: OPTSTART is ignored while
 * OPTLOCK is set, the bug the ECU hit on the bench). The new value is loaded into FLASH_OPTSR_CUR at the next system
 * reset, which ota.c issues after the CAN reply.
 */
#include "ota.h"
#include "ota_hw.h"
#include "can_if.h"
#include "wdg.h"
#include "main.h"
#include "tx_api.h"

#ifndef CAN_NODE_ID
#define CAN_NODE_ID             0U      /* set by CMake NODE_ID */
#endif

#define OTA_THREAD_STACK_SIZE   1024U
#define OTA_THREAD_PRIORITY     8U              /* above the can / led / gps / imu threads */
#define OTA_RX_QUEUE_LEN        32U             /* 32 frames = one 256 byte block */
#define OTA_POLL_MS             100U
#define OTA_FLASH_LOGICAL_INACT 0x08010000UL
#define OTA_FLASH_LOGICAL_RUN   0x08000000UL

#define MS_TO_TICKS(ms)  ((ULONG)(((ms) * TX_TIMER_TICKS_PER_SECOND) / 1000UL))

/* Image end (.bin size) from the linker script: .data is the last section stored in flash. */
extern uint32_t _sidata, _sdata, _edata;

struct ota_rx_frame {
    uint16_t id;
    uint8_t  dlc;
    uint8_t  pad;
    uint8_t  d[8];
};

static struct ota_rx_frame rxq[OTA_RX_QUEUE_LEN];
static volatile uint32_t rxq_head;              /* written by the ISR */
static volatile uint32_t rxq_tail;              /* written by the thread */
static volatile uint32_t rx_dropped;
static TX_SEMAPHORE rx_sem;
static TX_THREAD ota_thread;
static ULONG ota_thread_stack[OTA_THREAD_STACK_SIZE / sizeof(ULONG)];

/* ---- ISR side ---- */

void ota_port_rx_isr(uint32_t id, uint32_t dlc, const uint8_t *d)
{
    uint32_t head = rxq_head;
    uint32_t next = (head + 1U) % OTA_RX_QUEUE_LEN;

    if (next == rxq_tail) {
        rx_dropped++;
        return;
    }
    rxq[head].id = (uint16_t)id;
    rxq[head].dlc = (uint8_t)dlc;
    for (uint32_t i = 0; i < 8U; i++) {
        rxq[head].d[i] = d[i];
    }
    rxq_head = next;
    (void)tx_semaphore_ceiling_put(&rx_sem, 1);
}

/* ---- ota_hw.h: time, CAN ---- */

uint32_t ota_hw_now_ms(void)
{
    ULONG t = tx_time_get();

    return (uint32_t)(t / TX_TIMER_TICKS_PER_SECOND) * 1000U +
           (uint32_t)(t % TX_TIMER_TICKS_PER_SECOND) * 1000U / TX_TIMER_TICKS_PER_SECOND;
}

void ota_hw_yield(void)
{
    tx_thread_sleep(1);
}

int ota_hw_can_send(uint32_t id, const uint8_t d[8])
{
    return can_if_send(id, d);
}

void ota_hw_tx_flush(void)
{
    for (uint32_t i = 0; i < 50U && !can_if_tx_idle(); i++) {
        tx_thread_sleep(1);
    }
}

/* ---- ota_hw.h: flash ---- */

const uint8_t *ota_hw_running_base(void)
{
    return (const uint8_t *)OTA_FLASH_LOGICAL_RUN;
}

uint32_t ota_hw_running_size(void)
{
    return (uint32_t)(uintptr_t)&_sidata + ((uint32_t)(uintptr_t)&_edata - (uint32_t)(uintptr_t)&_sdata) -
           (uint32_t)OTA_FLASH_LOGICAL_RUN;
}

const uint8_t *ota_hw_inactive_base(void)
{
    return (const uint8_t *)OTA_FLASH_LOGICAL_INACT;
}

int ota_hw_exec_below_inactive(void)
{
    return (uint32_t)(uintptr_t)&ota_hw_exec_below_inactive < OTA_FLASH_LOGICAL_INACT;
}

int ota_hw_get_swap(void)
{
    return (FLASH->OPTSR_CUR & FLASH_OPTSR_SWAP_BANK) != 0U;
}

/*
 * HAL bank (FLASH_BANK_1 -> BKSEL = 0, FLASH_BANK_2 -> BKSEL = 1) of the PHYSICAL bank that is currently mapped at
 * logical 0x08010000. BKSEL is physical and independent of SWAP_BANK (RM0481 FLASH_NSCR, see the file comment):
 *   SWAP_BANK = 0: physical bank 1 at 0x08000000, physical bank 2 at 0x08010000 -> erase BANK_2 (BKSEL = 1)
 *   SWAP_BANK = 1: physical bank 2 at 0x08000000, physical bank 1 at 0x08010000 -> erase BANK_1 (BKSEL = 0)
 * (BKSEL = physical confirmed on silicon 2026-11-20, H503 bench test.)
 */
static uint32_t inactive_bksel_bank(void)
{
    return ota_hw_get_swap() ? FLASH_BANK_1 : FLASH_BANK_2;
}

int ota_hw_erase_sector(uint32_t sector)
{
    FLASH_EraseInitTypeDef er = {0};
    uint32_t err = 0;
    int rc = -1;

    if (sector >= (OTA_HW_BANK_SIZE / OTA_HW_SECTOR_SIZE) || !ota_hw_exec_below_inactive()) {
        return -1;
    }
    er.TypeErase = FLASH_TYPEERASE_SECTORS;
    er.Banks = inactive_bksel_bank();
    er.Sector = sector;
    er.NbSectors = 1;
    if (HAL_FLASH_Unlock() == HAL_OK) {
        rc = (HAL_FLASHEx_Erase(&er, &err) == HAL_OK) ? 0 : -1;
        (void)HAL_FLASH_Lock();
    }
    (void)HAL_ICACHE_Invalidate();          /* the cache may hold the old contents of the inactive bank */
    return rc;
}

int ota_hw_program(uint32_t off, const uint8_t *data, uint32_t len)
{
    int rc = 0;

    if ((off % OTA_HW_QW_SIZE) != 0U || (len % OTA_HW_QW_SIZE) != 0U || off + len > OTA_HW_BANK_SIZE ||
        !ota_hw_exec_below_inactive() || HAL_FLASH_Unlock() != HAL_OK) {
        return -1;
    }
    for (uint32_t i = 0; i < len && rc == 0; i += OTA_HW_QW_SIZE) {
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_QUADWORD, OTA_FLASH_LOGICAL_INACT + off + i,
                              (uint32_t)(uintptr_t)&data[i]) != HAL_OK) {
            rc = -1;
        }
    }
    (void)HAL_FLASH_Lock();
    (void)HAL_ICACHE_Invalidate();
    return rc;
}

int ota_hw_set_swap(int swap)
{
    FLASH_OBProgramInitTypeDef ob = {0};
    int rc = -1;

    ob.OptionType = OPTIONBYTE_USER;
    ob.USERType = OB_USER_SWAP_BANK;
    ob.USERConfig = swap ? OB_SWAP_BANK_ENABLE : OB_SWAP_BANK_DISABLE;
    if (HAL_FLASH_OB_Unlock() == HAL_OK) {
        if (HAL_FLASHEx_OBProgram(&ob) == HAL_OK && HAL_FLASH_OB_Launch() == HAL_OK &&
            ((FLASH->OPTSR_PRG & FLASH_OPTSR_SWAP_BANK) != 0U) == (swap != 0)) {
            rc = 0;
        }
        (void)HAL_FLASH_OB_Lock();
    }
    return rc;
}

/* ---- ota_hw.h: boot state word in TAMP backup register 0 ---- */

static void bkp_enable(void)
{
    SET_BIT(RCC->APB3ENR, RCC_APB3ENR_RTCAPBEN);
    (void)READ_BIT(RCC->APB3ENR, RCC_APB3ENR_RTCAPBEN);
    HAL_PWR_EnableBkUpAccess();
}

uint32_t ota_hw_bkp_get(void)
{
    bkp_enable();
    return TAMP->BKP0R;
}

void ota_hw_bkp_set(uint32_t v)
{
    bkp_enable();
    TAMP->BKP0R = v;
}

void ota_hw_reset(void)
{
    __DSB();
    NVIC_SystemReset();
}

/* ---- thread ---- */

static void ota_thread_entry(ULONG arg)
{
    (void)arg;
    ota_init(CAN_NODE_ID);
    for (;;) {
        (void)tx_semaphore_get(&rx_sem, MS_TO_TICKS(OTA_POLL_MS));
        while (rxq_tail != rxq_head) {
            struct ota_rx_frame f = rxq[rxq_tail];

            rxq_tail = (rxq_tail + 1U) % OTA_RX_QUEUE_LEN;
            ota_on_frame(f.id, f.dlc, f.d);
            wdg_alive(WDG_OTA);
        }
        ota_poll();
        wdg_alive(WDG_OTA);
    }
}

void ota_port_create(void)
{
    if (tx_semaphore_create(&rx_sem, "ota_rx", 0) != TX_SUCCESS ||
        tx_thread_create(&ota_thread, "ota", ota_thread_entry, 0,
                         ota_thread_stack, sizeof(ota_thread_stack),
                         OTA_THREAD_PRIORITY, OTA_THREAD_PRIORITY,
                         TX_NO_TIME_SLICE, TX_AUTO_START) != TX_SUCCESS) {
        Error_Handler();
    }
}
