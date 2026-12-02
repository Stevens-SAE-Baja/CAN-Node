/*
 * CAN node FDCAN1 glue (see can_if.h). HSE (25 MHz) kernel clock, fixed classic 500 kbit/s timing from
 * common/Inc/can_proto.h. RX: one standard dual filter (OTA command 0x600|node and OTA data 0x640|node, see
 * "Over-the-air firmware update" in can_proto.h) into RX FIFO0, whose interrupt copies those frames into the ota
 * thread's queue (ota_port.c); plus up to NODE_CAN_LISTEN_MAX exact IDs the app asked for (node_can_listen), as four
 * more dual filters into RX FIFO1 (interrupt on line 0 too) and from there to the app (node_board.c). Everything
 * else is rejected.
 * PA11 = FDCAN1_RX, PA12 = FDCAN1_TX (AF9) to a TCAN332 transceiver (no standby pin).
 *
 * Everything the node sends (heartbeat, telemetry, app channels, see common/Inc/can_proto.h) goes through one slot
 * per CAN_DATA_* type holding the latest value: a newer value replaces one that has not gone out yet. The can
 * thread puts the heartbeat there; the app thread puts telemetry (node_telemetry_send, type 1..9) and app channels
 * (node_can_send_*, type 0xA..0xF) with can_if_put(). Each 1 ms loop pass the can thread queues the lowest due slot
 * (HB, then telemetry, then app channels) while the TX FIFO has a free element, so a group of 4 frames never
 * overflows the 3 element FIFO. A slot is due again TELEMETRY_MIN_GAP_MS (telemetry) or NODE_CAN_MIN_GAP_MS (app
 * channel) after its last frame. A full FIFO drops the frame (data_tx_fail). What is sent and when is decided by the
 * app (apps/telemetry_node does it for GPS and IMU); the heartbeat claims CAN_CAP_GPS / CAN_CAP_IMU only after the
 * first frame of that group went out.
 */
#include "can_if.h"
#include "ota_port.h"
#include "wdg.h"
#include "tx_api.h"
#include "node_api.h"
#include "node_board.h"

#ifndef CAN_NODE_ID
#define CAN_NODE_ID             0U      /* set by CMake NODE_ID */
#endif
#if CAN_NODE_ID > 15
#error "CAN_NODE_ID must be 0..15"
#endif

#define CAN_THREAD_STACK_SIZE   2048U
#define CAN_THREAD_PRIORITY     9U
#define CAN_RX_IRQ_PRIORITY     6U
#define LISTEN_FILTERS          (NODE_CAN_LISTEN_MAX / 2U)      /* dual filters, after the OTA one at index 0 */

#define TELEMETRY_MIN_GAP_MS    5U
#define SLOTS                   (CAN_DATA_USER_LAST + 1U)

#define MS_TO_TICKS(ms)  ((ULONG)(((ms) * TX_TIMER_TICKS_PER_SECOND) / 1000UL))

volatile struct can_node_status g_can_node = { .magic = CAN_NODE_STATUS_MAGIC };

static FDCAN_HandleTypeDef hfdcan;

/* sending: the latest value of each type; the can thread sends it when due (written from the app thread too) */
static struct {
    uint8_t  data[8];
    uint8_t  dirty;                         /* written and not sent yet */
    uint8_t  sent_once;
    uint32_t last_ms;                       /* when it was last sent */
} slot[SLOTS];
static uint8_t data_hb_seq;
static uint8_t data_caps = CAN_CAP_USER;    /* the heartbeat's capabilities, grows as groups are sent */

/* node_can_listen() table: grows only, so filters that are not used yet stay zero = disabled */
static volatile uint32_t listen_id[NODE_CAN_LISTEN_MAX];
static volatile uint32_t listen_count;
static uint32_t listen_applied;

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

static uint32_t uptime_ms(void)
{
    ULONG t = tx_time_get();

    return (uint32_t)(t / TX_TIMER_TICKS_PER_SECOND) * 1000U +
           (uint32_t)(t % TX_TIMER_TICKS_PER_SECOND) * 1000U / TX_TIMER_TICKS_PER_SECOND;
}

/* Queue one classic 8-byte frame, (thread context only). */
static int tx_queue(uint32_t id, const uint8_t *d)
{
    FDCAN_TxHeaderTypeDef hdr = {0};

    hdr.Identifier = id;
    hdr.IdType = FDCAN_STANDARD_ID;
    hdr.TxFrameType = FDCAN_DATA_FRAME;
    hdr.DataLength = FDCAN_DLC_BYTES_8;
    hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    hdr.BitRateSwitch = FDCAN_BRS_OFF;
    hdr.FDFormat = FDCAN_CLASSIC_CAN;
    hdr.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    hdr.MessageMarker = 0;

    /* The can thread (node data) and the ota thread (replies) both queue frames: serialise the FIFO put. */
    TX_INTERRUPT_SAVE_AREA
    int rc = 0;

    TX_DISABLE
    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan) == 0U ||
        HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan, &hdr, d) != HAL_OK) {
        rc = -1;
    }
    TX_RESTORE
    return rc;
}

/* OTA replies (ota thread): 0 = queued, -1 = TX FIFO full or CAN not started. */
int can_if_send(uint32_t id, const uint8_t d[8])
{
    return tx_queue(id, d);
}

int can_if_tx_idle(void)
{
    return HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan) == 3U;     /* all 3 FIFO elements free */
}

/* 1 if the CAN controller initialised and is not bus-off (node health, see wdg.c). */
int can_if_healthy(void)
{
    return g_can_node.init_result == CAN_INIT_OK && (FDCAN1->PSR & FDCAN_PSR_BO) == 0U;
}

/* RX FIFO0 interrupt: OTA frames only (the two hardware filters), queued for the ota thread. */
void FDCAN1_IT0_IRQHandler(void)
{
    HAL_FDCAN_IRQHandler(&hfdcan);
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *h, uint32_t RxFifo0ITs)
{
    FDCAN_RxHeaderTypeDef hdr;
    uint8_t d[8];

    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U) {
        return;
    }
    while (HAL_FDCAN_GetRxFifoFillLevel(h, FDCAN_RX_FIFO0) != 0U &&
           HAL_FDCAN_GetRxMessage(h, FDCAN_RX_FIFO0, &hdr, d) == HAL_OK) {
        if (hdr.IdType == FDCAN_STANDARD_ID) {
            ota_port_rx_isr(hdr.Identifier, can_proto_dlc_bytes(hdr.DataLength), d);
        }
    }
}

/* RX FIFO1 interrupt: the app's node_can_listen() messages, handed to the app thread (node_board.c). */
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *h, uint32_t RxFifo1ITs)
{
    FDCAN_RxHeaderTypeDef hdr;
    uint8_t d[8];

    if ((RxFifo1ITs & FDCAN_IT_RX_FIFO1_NEW_MESSAGE) == 0U) {
        return;
    }
    while (HAL_FDCAN_GetRxFifoFillLevel(h, FDCAN_RX_FIFO1) != 0U &&
           HAL_FDCAN_GetRxMessage(h, FDCAN_RX_FIFO1, &hdr, d) == HAL_OK) {
        if (hdr.IdType == FDCAN_STANDARD_ID) {
            node_board_can_rx_isr(hdr.Identifier, can_proto_dlc_bytes(hdr.DataLength), d);
        }
    }
}

/* Called from the app thread; the can thread writes the filter elements (it owns the controller). */
bool can_if_listen_add(uint32_t id)
{
    TX_INTERRUPT_SAVE_AREA
    bool ok = true;

    TX_DISABLE
    uint32_t n = listen_count;

    for (uint32_t i = 0; i < n; i++) {
        if (listen_id[i] == id) {
            TX_RESTORE
            return true;
        }
    }
    if (n < NODE_CAN_LISTEN_MAX) {
        listen_id[n] = id;
        listen_count = n + 1U;
    } else {
        ok = false;
    }
    TX_RESTORE
    return ok;
}

/* Write the listen table into filter elements 1..4 (two IDs each; an odd one is paired with itself). Legal while the
 * controller runs: HAL_FDCAN_ConfigFilter accepts state READY or BUSY, and each element is one 32 bit write. */
static void listen_apply(void)
{
    uint32_t n = listen_count;

    for (uint32_t i = 0; i < n; i += 2U) {
        FDCAN_FilterTypeDef flt = {0};

        flt.IdType = FDCAN_STANDARD_ID;
        flt.FilterIndex = 1U + i / 2U;
        flt.FilterType = FDCAN_FILTER_DUAL;
        flt.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
        flt.FilterID1 = listen_id[i];
        flt.FilterID2 = (i + 1U < n) ? listen_id[i + 1U] : listen_id[i];
        (void)HAL_FDCAN_ConfigFilter(&hfdcan, &flt);
    }
    listen_applied = n;
}

 /* ---- sending ---- */

/* Any thread: the latest value for a type; it goes out when due. */
void can_if_put(uint32_t type, const uint8_t d[8])
{
    TX_INTERRUPT_SAVE_AREA

    if (type >= SLOTS) {
        return;
    }
    TX_DISABLE
    for (uint32_t i = 0; i < 8U; i++) {
        slot[type].data[i] = d[i];
    }
    slot[type].dirty = 1;
    TX_RESTORE
}

static void hb_put(void)
{
    uint8_t d[8] = {0};

    can_proto_put_u32le(&d[0], uptime_ms());
    d[4] = data_caps;
    d[5] = CAN_DATA_PROTO_VER;
    d[6] = data_hb_seq++;
    can_if_put(CAN_DATA_HB, d);
}

/* Count what went out, and remember which groups this node really sends. */
static void sent_ok(uint32_t type)
{
    if (type >= CAN_DATA_USER_FIRST) {
        g_can_node.app_tx++;
        return;
    }
    g_can_node.data_tx++;
    if (type == CAN_DATA_HB) {
        g_can_node.hb_count++;
    } else if (type <= CAN_DATA_GPS_TIME) {
        data_caps |= CAN_CAP_GPS;
    } else {
        data_caps |= CAN_CAP_IMU;
    }
    if (type == CAN_DATA_GPS_STAT) {
        g_can_node.gps_groups++;
    } else if (type == CAN_DATA_IMU_ACCEL) {
        g_can_node.imu_groups++;
    }
}

/* Queue the lowest due slot if the TX FIFO has room. */
static void data_send_one(void)
{
    uint8_t d[8];
    uint32_t now = uptime_ms();

    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan) == 0U) {
        return;
    }
    for (uint32_t type = 0; type < SLOTS; type++) {
        uint32_t gap = (type < CAN_DATA_USER_FIRST) ? TELEMETRY_MIN_GAP_MS : NODE_CAN_MIN_GAP_MS;
        TX_INTERRUPT_SAVE_AREA
        int due;

        TX_DISABLE
        due = slot[type].dirty && (!slot[type].sent_once || (now - slot[type].last_ms) >= gap);
        if (due) {
            for (uint32_t i = 0; i < 8U; i++) {
                d[i] = slot[type].data[i];
            }
            slot[type].dirty = 0;
        }
        TX_RESTORE
        if (due) {
            slot[type].sent_once = 1;
            slot[type].last_ms = now;
            if (tx_queue(can_data_id(type, CAN_NODE_ID), d) == 0) {
                sent_ok(type);
            } else {
                g_can_node.data_tx_fail++;
            }
            return;
        }
    }
}

/* ---- configuration ---- */

static uint32_t can_init(void)
{
    RCC_PeriphCLKInitTypeDef pclk = {0};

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
    hfdcan.Init.DataPrescaler = 1;                  /* unused (classic), but must be valid */
    hfdcan.Init.DataSyncJumpWidth = 4;
    hfdcan.Init.DataTimeSeg1 = 15;
    hfdcan.Init.DataTimeSeg2 = 4;
    hfdcan.Init.StdFiltersNbr = 1U + LISTEN_FILTERS;    /* OTA command + data, then the app's listen IDs */
    hfdcan.Init.ExtFiltersNbr = 0;
    hfdcan.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
    if (HAL_FDCAN_Init(&hfdcan) != HAL_OK) {
        return CAN_INIT_ERR_HAL;
    }
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REJECT,
                                     FDCAN_FILTER_REJECT) != HAL_OK) {
        return CAN_INIT_ERR_GLOBAL;
    }
    {
        FDCAN_FilterTypeDef flt = {0};

        flt.IdType = FDCAN_STANDARD_ID;
        flt.FilterIndex = 0;
        flt.FilterType = FDCAN_FILTER_DUAL;         /* matches ID1 or ID2 exactly */
        flt.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
        flt.FilterID1 = can_ota_cmd_id(CAN_NODE_ID);
        flt.FilterID2 = can_ota_data_id(CAN_NODE_ID);
        if (HAL_FDCAN_ConfigFilter(&hfdcan, &flt) != HAL_OK) {
            return CAN_INIT_ERR_FILTER;
        }
    }
    /* ILS is 0 after reset: both RX FIFO interrupts are on line 0 (FDCAN1_IT0). The unused filter elements are
     * zero (HAL_FDCAN_Init clears the message RAM) = disabled. */
    if (HAL_FDCAN_ActivateNotification(&hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO1_NEW_MESSAGE, 0) !=
        HAL_OK) {
        return CAN_INIT_ERR_FILTER;
    }
    HAL_NVIC_SetPriority(FDCAN1_IT0_IRQn, CAN_RX_IRQ_PRIORITY, 0);
    HAL_NVIC_EnableIRQ(FDCAN1_IT0_IRQn);
    if (HAL_FDCAN_Start(&hfdcan) != HAL_OK) {
        return CAN_INIT_ERR_START;
    }
    return CAN_INIT_OK;
}

static void can_thread_entry(ULONG arg)
{
    ULONG next_hb;
    uint32_t was_bus_off = 0;

    (void)arg;
    g_can_node.init_result = can_init();
    if (g_can_node.init_result != CAN_INIT_OK) {
        for (;;) {
            tx_thread_sleep(MS_TO_TICKS(1000U));
        }
    }

    g_can_node.node_id = CAN_NODE_ID;
    next_hb = tx_time_get();                        /* first heartbeat right away */
    for (;;) {
        uint32_t psr;

        wdg_alive(WDG_CAN);
        if ((LONG)(tx_time_get() - next_hb) >= 0) {
            next_hb += MS_TO_TICKS(CAN_DATA_HB_MS);
            hb_put();
        }
        data_send_one();
        if (listen_applied != listen_count) {
            listen_apply();
        }

        /* Bus-off: clearing INIT starts the 129 x 11 recessive bit recovery. */
        psr = FDCAN1->PSR;
        g_can_node.psr = psr;
        if ((psr & FDCAN_PSR_BO) != 0U) {
            if (!was_bus_off) {
                was_bus_off = 1;
                g_can_node.bus_off_count++;
            }
            CLEAR_BIT(FDCAN1->CCCR, FDCAN_CCCR_INIT);
        } else {
            was_bus_off = 0;
        }
        g_can_node.ecr = FDCAN1->ECR;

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
