/*
 * Vehicle ECU FDCAN1 glue (see can_if.h). PA11 = FDCAN1_RX, PA12 = FDCAN1_TX (AF9) to a TCAN332 transceiver (no
 * standby pin). The ISR never calls ThreadX services; it writes a single-producer / single-consumer ring (ISR writes
 * head, thread writes tail) that the CAN thread drains.
 */
#include "can_if.h"
#include "nodes.h"
#include "ota_relay.h"
#include "tx_api.h"

#define CAN_THREAD_STACK_SIZE   2048U
#define CAN_THREAD_PRIORITY     9U

#define CAN_IRQ_PRIORITY        5U
#define RX_RING_SIZE            64U     /* power of two; 16 nodes x 5 frames in one ~10 ms burst, drained every 1 ms */

#define MS_TO_TICKS(ms)  ((ULONG)(((ms) * TX_TIMER_TICKS_PER_SECOND) / 1000UL))

struct rx_item {
    uint32_t id;
    uint8_t  len;
    uint8_t  data[8];
};

volatile struct can_status g_can_status = { .magic = CAN_STATUS_MAGIC };

static FDCAN_HandleTypeDef hfdcan;

static struct rx_item rx_ring[RX_RING_SIZE];
static volatile uint8_t ring_head;          /* written by the ISR */
static volatile uint8_t ring_tail;          /* written by the thread */

static volatile uint8_t can_running;        /* set once HAL_FDCAN_Start succeeded */

static TX_THREAD can_thread;
static ULONG can_thread_stack[CAN_THREAD_STACK_SIZE / sizeof(ULONG)];

void HAL_FDCAN_MspInit(FDCAN_HandleTypeDef *h)
{
    if (h->Instance == FDCAN1) {
        GPIO_InitTypeDef gpio = {0};

        __HAL_RCC_FDCAN_CLK_ENABLE();
        __HAL_RCC_GPIOA_CLK_ENABLE();
        gpio.Pin = GPIO_PIN_11 | GPIO_PIN_12;
        gpio.Mode = GPIO_MODE_AF_PP;
        gpio.Pull = GPIO_NOPULL;
        gpio.Speed = GPIO_SPEED_FREQ_LOW;
        gpio.Alternate = GPIO_AF9_FDCAN1;
        HAL_GPIO_Init(GPIOA, &gpio);
    }
}

/* ---- RX interrupt ---- */

static void isr_frame(const FDCAN_RxHeaderTypeDef *hdr, const uint8_t *d)
{
    uint32_t n = can_proto_dlc_bytes(hdr->DataLength);
    uint8_t head = ring_head;
    uint8_t next = (uint8_t)((head + 1U) & (RX_RING_SIZE - 1U));

    g_can_status.rx_count++;
    if (n > 8U || next == ring_tail) {
        g_can_status.ring_drops++;
        return;
    }
    rx_ring[head].id = hdr->Identifier;
    rx_ring[head].len = (uint8_t)n;
    for (uint32_t i = 0; i < n; i++) {
        rx_ring[head].data[i] = d[i];
    }
    __DMB();
    ring_head = next;
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *h, uint32_t its)
{
    (void)h;
    if ((its & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) != 0U) {
        g_can_status.fifo_lost++;
    }
    while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan, FDCAN_RX_FIFO0) != 0U) {
        FDCAN_RxHeaderTypeDef hdr;
        uint8_t d[64];

        if (HAL_FDCAN_GetRxMessage(&hfdcan, FDCAN_RX_FIFO0, &hdr, d) != HAL_OK) {
            break;
        }
        isr_frame(&hdr, d);
    }
}

void FDCAN1_IT0_IRQHandler(void)
{
    HAL_FDCAN_IRQHandler(&hfdcan);
}

/* ---- configuration ---- */

static uint32_t can_init(void)
{
    RCC_PeriphCLKInitTypeDef pclk = {0};
    FDCAN_FilterTypeDef flt = {0};

    pclk.PeriphClockSelection = RCC_PERIPHCLK_FDCAN;
    pclk.FdcanClockSelection = RCC_FDCANCLKSOURCE_HSE;
    if (HAL_RCCEx_PeriphCLKConfig(&pclk) != HAL_OK) {
        return CAN_INIT_ERR_CLOCK;
    }

    hfdcan.Instance = FDCAN1;
    hfdcan.Init.ClockDivider = FDCAN_CLOCK_DIV1;
    hfdcan.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
    hfdcan.Init.Mode = FDCAN_MODE_NORMAL;
    hfdcan.Init.AutoRetransmission = ENABLE;
    hfdcan.Init.TransmitPause = DISABLE;
    hfdcan.Init.ProtocolException = DISABLE;
    hfdcan.Init.NominalPrescaler = CAN_PROTO_NOM_PRESCALER;
    hfdcan.Init.NominalSyncJumpWidth = CAN_PROTO_NOM_SJW;
    hfdcan.Init.NominalTimeSeg1 = CAN_PROTO_NOM_TSEG1;
    hfdcan.Init.NominalTimeSeg2 = CAN_PROTO_NOM_TSEG2;
    hfdcan.Init.DataPrescaler = 1;                  /* unused in classic mode, but must be valid */
    hfdcan.Init.DataSyncJumpWidth = 1;
    hfdcan.Init.DataTimeSeg1 = 1;
    hfdcan.Init.DataTimeSeg2 = 1;
    hfdcan.Init.StdFiltersNbr = 2;
    hfdcan.Init.ExtFiltersNbr = 0;
    hfdcan.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
    if (HAL_FDCAN_Init(&hfdcan) != HAL_OK) {
        return CAN_INIT_ERR_HAL;
    }

    /* 0x200 mask 0x700: node data IDs 0x200..0x2FF (common/Inc/can_proto.h "Node data") */
    flt.IdType = FDCAN_STANDARD_ID;
    flt.FilterIndex = 0;
    flt.FilterType = FDCAN_FILTER_MASK;
    flt.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    flt.FilterID1 = CAN_ID_DATA_BASE;
    flt.FilterID2 = CAN_ID_DATA_MASK;
    if (HAL_FDCAN_ConfigFilter(&hfdcan, &flt) != HAL_OK) {
        return CAN_INIT_ERR_FILTER;
    }
    /* 0x680 mask 0x7F0: OTA relay replies of nodes 0..15 (0x680 | node) */
    flt.FilterIndex = 1;
    flt.FilterID1 = CAN_ID_OTA_REPLY_BASE;
    flt.FilterID2 = 0x7F0U;
    if (HAL_FDCAN_ConfigFilter(&hfdcan, &flt) != HAL_OK) {
        return CAN_INIT_ERR_FILTER;
    }
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REJECT,
                                     FDCAN_FILTER_REJECT) != HAL_OK) {
        return CAN_INIT_ERR_GLOBAL;
    }

    HAL_NVIC_SetPriority(FDCAN1_IT0_IRQn, CAN_IRQ_PRIORITY, 0);
    HAL_NVIC_EnableIRQ(FDCAN1_IT0_IRQn);
    if (HAL_FDCAN_ActivateNotification(&hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST,
                                       0U) != HAL_OK) {
        return CAN_INIT_ERR_IT;
    }
    if (HAL_FDCAN_Start(&hfdcan) != HAL_OK) {
        return CAN_INIT_ERR_START;
    }
    can_running = 1;
    return CAN_INIT_OK;
}

/* ---- transmit (OTA relay) ---- */

/* Queue one classic 8 byte frame. Thread context only (never from an ISR); the FIFO put is serialised with interrupts
 * off for a few cycles, so any number of threads may call it. 0 = queued, -1 = FIFO full or CAN not running. */
int can_if_tx(uint32_t id, const uint8_t d[8])
{
    FDCAN_TxHeaderTypeDef hdr = {0};
    int rc = 0;

    if (!can_running) {
        return -1;
    }
    hdr.Identifier = id;
    hdr.IdType = FDCAN_STANDARD_ID;
    hdr.TxFrameType = FDCAN_DATA_FRAME;
    hdr.DataLength = FDCAN_DLC_BYTES_8;
    hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    hdr.BitRateSwitch = FDCAN_BRS_OFF;
    hdr.FDFormat = FDCAN_CLASSIC_CAN;
    hdr.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    hdr.MessageMarker = 0;

    TX_INTERRUPT_SAVE_AREA
    TX_DISABLE
    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan) == 0U ||
        HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan, &hdr, d) != HAL_OK) {
        rc = -1;
    }
    TX_RESTORE
    if (rc == 0) {
        g_can_status.tx_count++;
    } else {
        g_can_status.tx_full++;
    }
    return rc;
}

/* Cancel every pending transmit request (all three FIFO elements): nobody acknowledged them. */
void can_if_tx_abort(void)
{
    if (can_running) {
        (void)HAL_FDCAN_AbortTxRequest(&hfdcan, FDCAN_TX_BUFFER0 | FDCAN_TX_BUFFER1 | FDCAN_TX_BUFFER2);
    }
}

/* ---- thread-side RX handling ---- */

static void handle_rx(const struct rx_item *it)
{
    if ((it->id & 0x7F0U) == CAN_ID_OTA_REPLY_BASE) {       /* node reply to an OTA relay command */
        if (it->len == CAN_OTA_DLC) {
            ota_relay_on_frame(it->id & 0xFU, it->data);
        }
        return;
    }
    if (!can_is_data_id(it->id)) {
        return;                     /* the filters only pass data IDs and OTA replies */
    }
    if (it->len == CAN_DATA_DLC) {
        nodes_rx(it->id, it->data, (uint32_t)tx_time_get());
    } else {
        nodes_count_bad();
    }
}

/* Drain the ring, capture PSR/ECR, do bus-off recovery. Thread context only. */
static void can_poll(void)
{
    static uint32_t was_bus_off;
    uint32_t psr;

    while (ring_tail != ring_head) {
        struct rx_item it;
        uint8_t tail = ring_tail;

        __DMB();
        it = rx_ring[tail];
        ring_tail = (uint8_t)((tail + 1U) & (RX_RING_SIZE - 1U));
        handle_rx(&it);
    }

    /* Bus-off: clearing INIT starts the 129 x 11 recessive bit recovery. */
    psr = FDCAN1->PSR;
    if ((psr & FDCAN_PSR_BO) != 0U) {
        if (!was_bus_off) {
            was_bus_off = 1;
            g_can_status.bus_off_count++;
        }
        CLEAR_BIT(FDCAN1->CCCR, FDCAN_CCCR_INIT);
    } else {
        was_bus_off = 0;
    }
    g_can_status.psr = psr;
    g_can_status.ecr = FDCAN1->ECR;
}

static void can_thread_entry(ULONG arg)
{
    (void)arg;
    g_can_status.init_result = can_init();
    if (g_can_status.init_result != CAN_INIT_OK) {
        for (;;) {
            tx_thread_sleep(MS_TO_TICKS(1000U));
        }
    }

    for (;;) {
        can_poll();
        tx_thread_sleep(1);
    }
}

void can_if_create(void)
{
    if (tx_thread_create(&can_thread, "can", can_thread_entry, 0,
                         can_thread_stack, sizeof(can_thread_stack),
                         CAN_THREAD_PRIORITY, CAN_THREAD_PRIORITY,
                         TX_NO_TIME_SLICE, TX_AUTO_START) != TX_SUCCESS) {
        Error_Handler();
    }
}
