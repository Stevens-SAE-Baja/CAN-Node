/*
 * CAN node FDCAN1 glue (see can_if.h). HSE (25 MHz) kernel clock, fixed classic 500 kbit/s timing from
 * common/Inc/can_proto.h. RX: exactly two standard filters (OTA command 0x600|node and OTA data 0x640|node, see
 * "Over-the-air firmware update" in can_proto.h) into RX FIFO0; everything else is rejected. The RX interrupt
 * copies those frames into the ota thread's queue (ota_port.c).
 * PA11 = FDCAN1_RX, PA12 = FDCAN1_TX (AF9) to a TCAN332 transceiver (no standby pin).
 *
 * Node data (heartbeat, GPS, IMU, see common/Inc/can_proto.h) is sent by the can thread. Frames are built when
 * due, marked in data_pending and queued one per 1 ms loop pass while the TX FIFO has a free element, so a group
 * of 4 frames never overflows the 3 element FIFO. A full FIFO drops the frame (data_tx_fail). The lowest pending
 * type goes first (HB, GPS, then IMU), so the IMU frames (4 x IMU_RATE_HZ per second, at most 400 of the 1000
 * passes per second) cannot starve the heartbeat or GPS; a still pending IMU frame is simply rebuilt with the
 * newer sample at the next period.
 */
#include "can_if.h"
#include "gps.h"
#include "imu.h"
#include "ota_port.h"
#include "wdg.h"
#include "tx_api.h"

#ifndef CAN_NODE_ID
#define CAN_NODE_ID             0U      /* set by CMake NODE_ID */
#endif
#if CAN_NODE_ID > 15
#error "CAN_NODE_ID must be 0..15"
#endif

#define CAN_THREAD_STACK_SIZE   2048U
#define CAN_THREAD_PRIORITY     9U
#define CAN_RX_IRQ_PRIORITY     6U

#define MS_TO_TICKS(ms)  ((ULONG)(((ms) * TX_TIMER_TICKS_PER_SECOND) / 1000UL))

volatile struct can_node_status g_can_node = { .magic = CAN_NODE_STATUS_MAGIC };

static FDCAN_HandleTypeDef hfdcan;

/* node data scheduling (thread only); one pending bit per CAN_DATA_* type */
static uint32_t data_pending;
static uint32_t data_last_group_ms;
static uint32_t data_last_rmc;
static uint8_t  data_hb_seq;
static struct gps_fix_snapshot data_snap;
#if CAN_NODE_IMU
static struct imu_snapshot data_imu;
static ULONG data_next_imu;                 /* tick of the next IMU sample frames / IMU_STAT */
static ULONG data_next_imu_stat;
#endif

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
    hfdcan.Init.StdFiltersNbr = 1;                  /* one dual-ID filter: OTA command + OTA data */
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
    if (HAL_FDCAN_ActivateNotification(&hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK) {
        return CAN_INIT_ERR_FILTER;
    }
    HAL_NVIC_SetPriority(FDCAN1_IT0_IRQn, CAN_RX_IRQ_PRIORITY, 0);
    HAL_NVIC_EnableIRQ(FDCAN1_IT0_IRQn);
    if (HAL_FDCAN_Start(&hfdcan) != HAL_OK) {
        return CAN_INIT_ERR_START;
    }
    return CAN_INIT_OK;
}

static uint8_t sat8(uint32_t v)
{
    return (v > 255U) ? 255U : (uint8_t)v;
}

/* ---- node data (thread context) ---- */

#define DATA_BIT(type)      (1UL << (type))
#define DATA_GPS_BITS       (DATA_BIT(CAN_DATA_GPS_POS) | DATA_BIT(CAN_DATA_GPS_VEL) | \
                             DATA_BIT(CAN_DATA_GPS_STAT) | DATA_BIT(CAN_DATA_GPS_TIME))
#define DATA_LAST_TYPE      (CAN_NODE_IMU ? CAN_DATA_IMU_STAT : CAN_DATA_GPS_TIME)
#define IMU_PERIOD_MS       (1000U / IMU_RATE_HZ)

static uint32_t sat_u16(uint32_t v)
{
    return (v > 0xFFFFU) ? 0xFFFFU : v;
}

#if CAN_NODE_IMU
/* IMU ACCEL / LINACC / GYRO share a layout: x, y, z int16 LE, accuracy, sample sequence. */
static void imu_put_vec(uint8_t *d, const int16_t v[3], uint32_t acc, uint32_t count)
{
    for (uint32_t k = 0; k < 3U; k++) {
        can_proto_put_u16le(&d[2U * k], (uint16_t)v[k]);
    }
    d[6] = (uint8_t)(acc & 3U);
    d[7] = (uint8_t)count;
}
#endif

/* Fill the 8 byte payload for a due node data frame of this type. */
static void data_build(uint32_t type, uint8_t *d)
{
    const struct gps_fix_snapshot *g = &data_snap;

    for (uint32_t i = 0; i < CAN_DATA_DLC; i++) {
        d[i] = 0;
    }
    switch (type) {
    case CAN_DATA_HB:
        can_proto_put_u32le(&d[0], uptime_ms());
        d[4] = CAN_CAP_GPS | (CAN_NODE_IMU ? CAN_CAP_IMU : 0U);
        d[5] = CAN_DATA_PROTO_VER;
        d[6] = data_hb_seq++;
        break;
    case CAN_DATA_GPS_POS:
        can_proto_put_u32le(&d[0], (uint32_t)g->lat_e7);
        can_proto_put_u32le(&d[4], (uint32_t)g->lon_e7);
        break;
    case CAN_DATA_GPS_VEL: {
        uint32_t cmps = (g->speed_mmps > 0) ? (uint32_t)g->speed_mmps / 10U : 0U;

        can_proto_put_u32le(&d[0], (uint32_t)g->alt_cm);
        can_proto_put_u16le(&d[4], sat_u16(cmps));
        can_proto_put_u16le(&d[6], sat_u16(g->course_x100));
        break;
    }
    case CAN_DATA_GPS_STAT: {
        uint32_t q = (g->fix_quality > CAN_GPS_STAT_QUAL_MASK) ? CAN_GPS_STAT_QUAL_MASK : g->fix_quality;

        d[0] = (uint8_t)((g->fix_valid ? CAN_GPS_STAT_FIX_VALID : 0U) | (q << CAN_GPS_STAT_QUAL_SHIFT));
        d[1] = sat8(g->satellites);
        can_proto_put_u16le(&d[2], sat_u16(g->hdop_x100));
        can_proto_put_u32le(&d[4], g->have_fix_ever ? (uint32_t)(uptime_ms() - g->last_fix_ms)
                                                     : CAN_GPS_FIX_AGE_NEVER);
        break;
    }
    case CAN_DATA_GPS_TIME: {
        uint32_t hms = g->utc_hhmmss;
        uint32_t ms = (hms / 10000U) * 3600000U + ((hms / 100U) % 100U) * 60000U + (hms % 100U) * 1000U +
                      g->utc_ms;
        uint32_t dmy = g->date_ddmmyy;
        uint32_t day = dmy / 10000U, mon = (dmy / 100U) % 100U, yr = dmy % 100U;

        if (day < 1U || day > 31U || mon < 1U || mon > 12U) {
            day = mon = yr = 0;
        }
        can_proto_put_u32le(&d[0], ms);
        d[4] = (uint8_t)day;
        d[5] = (uint8_t)mon;
        d[6] = (uint8_t)yr;
        break;
    }
#if CAN_NODE_IMU
    case CAN_DATA_IMU_ACCEL:
        imu_put_vec(d, data_imu.accel, data_imu.accel_acc, data_imu.accel_count);
        break;
    case CAN_DATA_IMU_LINACC:
        imu_put_vec(d, data_imu.lin, data_imu.lin_acc, data_imu.lin_count);
        break;
    case CAN_DATA_IMU_GYRO:
        imu_put_vec(d, data_imu.gyro, data_imu.gyro_acc, data_imu.gyro_count);
        break;
    case CAN_DATA_IMU_QUAT:
        for (uint32_t k = 0; k < 4U; k++) {
            can_proto_put_u16le(&d[2U * k], (uint16_t)data_imu.quat[k]);
        }
        break;
    case CAN_DATA_IMU_STAT:
        d[0] = (uint8_t)data_imu.state;
        d[1] = (uint8_t)(data_imu.quat_acc & 3U);
        can_proto_put_u16le(&d[2], sat_u16(data_imu.heading_acc_x100));
        d[4] = sat8(data_imu.resets);
        d[5] = sat8(data_imu.i2c_errors);
        d[6] = (uint8_t)IMU_RATE_HZ;
        break;
#endif
    default:
        break;
    }
}

/* Decide what is due: heartbeat every CAN_DATA_HB_MS, a GPS group per new RMC (or at least every 1 s, STAT + TIME). */
static void data_schedule(ULONG *next_hb)
{
    uint32_t now = uptime_ms();

    if ((LONG)(tx_time_get() - *next_hb) >= 0) {
        *next_hb += MS_TO_TICKS(CAN_DATA_HB_MS);
        data_pending |= DATA_BIT(CAN_DATA_HB);
    }

    if ((data_pending & DATA_GPS_BITS) == 0U) {
        uint32_t rmc = g_gps.rmc_count;
        int fresh = (rmc != data_last_rmc);

        if (fresh || (now - data_last_group_ms) >= CAN_DATA_GPS_MAX_GAP_MS) {
            gps_get_snapshot(&data_snap);
            data_last_rmc = data_snap.rmc_count;
            data_last_group_ms = now;
            data_pending |= DATA_BIT(CAN_DATA_GPS_STAT) | DATA_BIT(CAN_DATA_GPS_TIME);
            if (fresh && data_snap.have_fix_ever) {
                data_pending |= DATA_BIT(CAN_DATA_GPS_POS) | DATA_BIT(CAN_DATA_GPS_VEL);
            }
            g_can_node.gps_groups++;
        }
    }
}

#if CAN_NODE_IMU
/* IMU: the four sample frames every IMU_PERIOD_MS while RUNNING (each once it has a sample), IMU_STAT every 1 s. */
static void data_schedule_imu(void)
{
    int sample_due = ((LONG)(tx_time_get() - data_next_imu) >= 0);
    int stat_due = ((LONG)(tx_time_get() - data_next_imu_stat) >= 0);

    if (!sample_due && !stat_due) {
        return;
    }
    imu_get_snapshot(&data_imu);
    if (sample_due) {
        data_next_imu += MS_TO_TICKS(IMU_PERIOD_MS);
        if ((LONG)(tx_time_get() - data_next_imu) >= 0) {
            data_next_imu = tx_time_get() + MS_TO_TICKS(IMU_PERIOD_MS);     /* fell behind: resync */
        }
        if (data_imu.state == IMU_STATE_RUNNING) {
            if (data_imu.accel_count != 0U) {
                data_pending |= DATA_BIT(CAN_DATA_IMU_ACCEL);
            }
            if (data_imu.lin_count != 0U) {
                data_pending |= DATA_BIT(CAN_DATA_IMU_LINACC);
            }
            if (data_imu.gyro_count != 0U) {
                data_pending |= DATA_BIT(CAN_DATA_IMU_GYRO);
            }
            if (data_imu.quat_count != 0U) {
                data_pending |= DATA_BIT(CAN_DATA_IMU_QUAT);
            }
            g_can_node.imu_groups++;
        }
    }
    if (stat_due) {
        data_next_imu_stat += MS_TO_TICKS(CAN_DATA_IMU_STAT_MS);
        data_pending |= DATA_BIT(CAN_DATA_IMU_STAT);
    }
}
#endif

/* Queue the lowest pending frame (HB, POS, VEL, STAT, TIME, then IMU order) if the TX FIFO has room. */
static void data_send_one(void)
{
    uint8_t d[CAN_DATA_DLC];

    if (data_pending == 0U || HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan) == 0U) {
        return;
    }
    for (uint32_t type = 0; type <= DATA_LAST_TYPE; type++) {
        if ((data_pending & DATA_BIT(type)) != 0U) {
            data_pending &= ~DATA_BIT(type);
            data_build(type, d);
            if (tx_queue(can_data_id(type, CAN_NODE_ID), d) == 0) {
                g_can_node.data_tx++;
                if (type == CAN_DATA_HB) {
                    g_can_node.hb_count++;
                }
            } else {
                g_can_node.data_tx_fail++;
            }
            return;
        }
    }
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
    data_last_rmc = g_gps.rmc_count;
    data_last_group_ms = uptime_ms();
#if CAN_NODE_IMU
    data_next_imu = data_next_imu_stat = tx_time_get();
#endif
    for (;;) {
        uint32_t psr;

        wdg_alive(WDG_CAN);
        data_schedule(&next_hb);
#if CAN_NODE_IMU
        data_schedule_imu();
#endif
        data_send_one();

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
