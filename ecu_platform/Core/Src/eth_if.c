/*
 * Ethernet glue: ETH MAC/DMA over RMII with a LAN8742A PHY, plus the "eth" ThreadX thread.
 *
 * The PHY generates the 50 MHz REF_CLK, so it must be out of reset before HAL_ETH_Init() (whose MAC
 * software reset needs that clock). The thread does that first, then brings up MAC and PHY and polls
 * link state; received frames are handed to the bridge.
 *
 * STM32H5 has no data cache on internal SRAM, so DMA descriptors and buffers need no MPU region and
 * no cache maintenance.
 */
#include "eth_if.h"
#include "lan8742.h"
#include "bridge.h"
#include "tx_api.h"

#define ETH_THREAD_STACK_SIZE   4096U       /* the bridge path calls mmwlan TX from this thread */
#define ETH_THREAD_PRIORITY     8U
#define ETH_LINK_POLL_MS        250U
#define ETH_PHY_RST_ASSERT_MS   2U
#define ETH_PHY_RST_RELEASE_MS  50U     /* PHY crystal + PLL + REF_CLK settle */
#define ETH_TX_TIMEOUT_MS       20U

#define ETH_FRAME_BUF_SIZE      1536U
#define ETH_RX_POOL_COUNT       (2U * ETH_RX_DESC_CNT)

#define MS_TO_TICKS(ms)  ((ULONG)(((ms) * TX_TIMER_TICKS_PER_SECOND) / 1000UL))

ETH_HandleTypeDef heth;

volatile struct eth_status g_eth_status = { .magic = ETH_STATUS_MAGIC };

static TX_THREAD eth_thread;
static ULONG eth_thread_stack[ETH_THREAD_STACK_SIZE / sizeof(ULONG)];
static TX_SEMAPHORE rx_sem;
static TX_MUTEX tx_mutex;           /* eth_if_send() is called from several threads when bridging */

static uint8_t eth_mac[6];

static ETH_DMADescTypeDef tx_desc[ETH_TX_DESC_CNT] __attribute__((aligned(32)));
static ETH_DMADescTypeDef rx_desc[ETH_RX_DESC_CNT] __attribute__((aligned(32)));

/* Single TX buffer, guarded by tx_mutex: one frame at a time. */
static uint8_t tx_buf[ETH_FRAME_BUF_SIZE] __attribute__((aligned(32)));

/*
 * RX buffer pool: free-list stack. Only the eth thread touches it (HAL_ETH_ReadData and Start/Stop,
 * which call the allocate/link callbacks, run there), so it needs no locking.
 */
static uint8_t rx_pool[ETH_RX_POOL_COUNT][ETH_FRAME_BUF_SIZE] __attribute__((aligned(32)));
static uint8_t *rx_free[ETH_RX_POOL_COUNT];
static uint32_t rx_free_count;
static uint16_t rx_frame_len;       /* length of the frame being linked/returned by ReadData */

static int link_started;            /* MAC/DMA running (eth thread only) */

static void rx_pool_init(void)
{
    for (uint32_t i = 0; i < ETH_RX_POOL_COUNT; i++) {
        rx_free[i] = rx_pool[i];
    }
    rx_free_count = ETH_RX_POOL_COUNT;
}

static void rx_pool_put(uint8_t *buff)
{
    if (buff != NULL && rx_free_count < ETH_RX_POOL_COUNT) {
        rx_free[rx_free_count++] = buff;
    }
}

const uint8_t *eth_if_mac(void)
{
    return eth_mac;
}

/* Locally administered unicast MAC: 0x02 then 5 bytes of a 64-bit FNV-1a hash of the 96-bit UID. */
static void mac_from_uid(void)
{
    const uint32_t uid_w[3] = { HAL_GetUIDw0(), HAL_GetUIDw1(), HAL_GetUIDw2() };
    uint64_t h = 0xCBF29CE484222325ULL;

    for (uint32_t i = 0; i < 12U; i++) {
        h ^= (uint8_t)(uid_w[i / 4U] >> (8U * (i % 4U)));
        h *= 0x100000001B3ULL;
    }
    eth_mac[0] = 0x02U;
    for (uint32_t i = 0; i < 5U; i++) {
        eth_mac[1U + i] = (uint8_t)(h >> (8U * i));
    }
    g_eth_status.mac_hi = ((uint32_t)eth_mac[0] << 8) | eth_mac[1];
    g_eth_status.mac_lo = ((uint32_t)eth_mac[2] << 24) | ((uint32_t)eth_mac[3] << 16)
                        | ((uint32_t)eth_mac[4] << 8) | eth_mac[5];
}

int eth_if_send(const uint8_t *frame, uint16_t len)
{
    ETH_BufferTypeDef b;
    ETH_TxPacketConfigTypeDef cfg = {0};

    if (!link_started || frame == NULL || len == 0U || len > ETH_FRAME_BUF_SIZE) {
        g_eth_status.tx_errors++;
        return -1;
    }
    (void)tx_mutex_get(&tx_mutex, TX_WAIT_FOREVER);
    if (!link_started) {
        (void)tx_mutex_put(&tx_mutex);
        g_eth_status.tx_errors++;
        return -1;
    }
    for (uint16_t i = 0; i < len; i++) {
        tx_buf[i] = frame[i];
    }

    b.buffer = tx_buf;
    b.len    = len;
    b.next   = NULL;

    cfg.Attributes = ETH_TX_PACKETS_FEATURES_CRCPAD;
    cfg.CRCPadCtrl = ETH_CRC_PAD_INSERT;
    cfg.Length     = len;
    cfg.TxBuffer   = &b;
    cfg.pData      = tx_buf;        /* unused by blocking HAL_ETH_Transmit (only the _IT variant reads it) */

    /* Blocking HAL_ETH_Transmit does not copy pData into CurrentPacketAddress (only _IT does), so
     * the descriptor would record a NULL PacketAddress and ReleaseTxPacket would skip it without
     * decrementing BuffersInUse: the counter grows per frame and Release becomes O(frames sent). */
    heth.TxDescList.CurrentPacketAddress = (uint32_t *)tx_buf;

    if (HAL_ETH_Transmit(&heth, &cfg, ETH_TX_TIMEOUT_MS) != HAL_OK) {
        g_eth_status.tx_errors++;
        (void)HAL_ETH_ReleaseTxPacket(&heth);
        (void)tx_mutex_put(&tx_mutex);
        return -1;
    }
    (void)HAL_ETH_ReleaseTxPacket(&heth);
    g_eth_status.tx_frames++;
    (void)tx_mutex_put(&tx_mutex);
    return 0;
}

static void drain_rx(void)
{
    void *p = NULL;

    while (HAL_ETH_ReadData(&heth, &p) == HAL_OK && p != NULL) {
        if (rx_frame_len > 0U && rx_frame_len <= ETH_FRAME_BUF_SIZE) {
            g_eth_status.rx_frames++;
            bridge_eth_input((const uint8_t *)p, rx_frame_len);
        } else {
            g_eth_status.rx_dropped++;
        }
        rx_pool_put((uint8_t *)p);
        p = NULL;
    }
}

/* D2 (LED_AUX) shows the Ethernet link (on = link up). */
static void led_aux_link_write(int on)
{
    HAL_GPIO_WritePin(LED_AUX_PORT, LED_AUX_PIN, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void link_set(int link)
{
    ETH_MACConfigTypeDef mac;

    if (link_started) {
        (void)HAL_ETH_Stop_IT(&heth);
        link_started = 0;
        /* A half-linked frame (stopped mid-reception) would otherwise leak its buffer. */
        if (heth.RxDescList.pRxStart != NULL) {
            rx_pool_put((uint8_t *)heth.RxDescList.pRxStart);
            heth.RxDescList.pRxStart = NULL;
        }
        led_aux_link_write(0);
        g_eth_status.link_up = 0;
        g_eth_status.speed_mbps = 0;
        g_eth_status.full_duplex = 0;
        bridge_eth_link_down();
    }
    if (link == LAN8742_LINK_DOWN) {
        return;
    }

    const int fast = (link == LAN8742_LINK_100_HALF || link == LAN8742_LINK_100_FULL);
    const int full = (link == LAN8742_LINK_10_FULL || link == LAN8742_LINK_100_FULL);

    (void)HAL_ETH_GetMACConfig(&heth, &mac);
    mac.Speed      = fast ? ETH_SPEED_100M : ETH_SPEED_10M;
    mac.DuplexMode = full ? ETH_FULLDUPLEX_MODE : ETH_HALFDUPLEX_MODE;
    /* This ECU is an L2 bridge: forwarded frames must keep their original source MAC. The HAL default
     * (ETH_SOURCEADDRESS_REPLACE_ADDR0) makes the MAC overwrite every TX source with our own MAC. */
    mac.SourceAddrControl = ETH_SOURCEADDRESS_DISABLE;
    (void)HAL_ETH_SetMACConfig(&heth, &mac);

    if (HAL_ETH_Start_IT(&heth) != HAL_OK) {
        g_eth_status.eth_errors++;
        return;
    }
    link_started = 1;
    led_aux_link_write(1);
    g_eth_status.link_up = 1;
    g_eth_status.speed_mbps = fast ? 100U : 10U;
    g_eth_status.full_duplex = full ? 1U : 0U;
    g_eth_status.link_changes++;
    bridge_eth_link_up();
}

/* Bring-up failed: leave a status code for SWD and idle; the rest of the ECU keeps running. */
static void park(void)
{
    for (;;) {
        tx_thread_sleep(MS_TO_TICKS(1000));
    }
}

static void eth_thread_entry(ULONG arg)
{
    (void)arg;

    /* PHY out of reset: it already sits low (main.c); hold, release, wait for its clock. */
    HAL_GPIO_WritePin(ETH_PHY_RST_PORT, ETH_PHY_RST_PIN, GPIO_PIN_RESET);
    tx_thread_sleep(MS_TO_TICKS(ETH_PHY_RST_ASSERT_MS));
    HAL_GPIO_WritePin(ETH_PHY_RST_PORT, ETH_PHY_RST_PIN, GPIO_PIN_SET);
    tx_thread_sleep(MS_TO_TICKS(ETH_PHY_RST_RELEASE_MS));

    mac_from_uid();
    rx_pool_init();

    heth.Instance            = ETH;
    heth.Init.MACAddr        = eth_mac;
    heth.Init.MediaInterface = HAL_ETH_RMII_MODE;
    heth.Init.TxDesc         = tx_desc;
    heth.Init.RxDesc         = rx_desc;
    heth.Init.RxBuffLen      = ETH_FRAME_BUF_SIZE;
    if (HAL_ETH_Init(&heth) != HAL_OK) {
        g_eth_status.init_result = (uint32_t)ETH_INIT_ERR_HAL;
        park();
    }

    /*
     * MAC packet filter: HAL_ETH_Init leaves MACPFR at its reset value (0): perfect match on our
     * unicast address (MACA0), broadcast passed, multicast filtered, not promiscuous. That is what
     * ARP and ping need. The bridge needs to see everything (promiscuous).
     */
    {
        ETH_MACFilterConfigTypeDef filt;

        if (HAL_ETH_GetMACFilterConfig(&heth, &filt) == HAL_OK) {
            filt.PromiscuousMode = ENABLE;
            filt.PassAllMulticast = ENABLE;
            (void)HAL_ETH_SetMACFilterConfig(&heth, &filt);
        }
    }

    int rc = lan8742_init(&heth, ETH_PHY_ADDR, (uint32_t *)&g_eth_status.phy_id);
    if (rc != LAN8742_OK) {
        g_eth_status.init_result = (uint32_t)ETH_INIT_ERR_PHY;
        g_eth_status.phy_result = (uint32_t)rc;
        park();
    }
    g_eth_status.init_result = (uint32_t)ETH_INIT_OK;

    int cur_link = LAN8742_LINK_DOWN;
    ULONG next_poll = tx_time_get();

    for (;;) {
        ULONG now = tx_time_get();

        if ((LONG)(now - next_poll) >= 0) {
            int link = lan8742_get_link(&heth, ETH_PHY_ADDR);
            if (link >= 0 && link != cur_link) {
                link_set(link);
                cur_link = link_started ? link : LAN8742_LINK_DOWN;
            }
            next_poll = tx_time_get() + MS_TO_TICKS(ETH_LINK_POLL_MS);
            now = tx_time_get();
        }

        (void)tx_semaphore_get(&rx_sem, next_poll - now);
        if (link_started) {
            drain_rx();
        }
    }
}

void eth_if_create(void)
{
    if (tx_semaphore_create(&rx_sem, "eth_rx", 0) != TX_SUCCESS ||
        tx_mutex_create(&tx_mutex, "eth_tx", TX_INHERIT) != TX_SUCCESS) {
        Error_Handler();
    }
    if (tx_thread_create(&eth_thread, "eth", eth_thread_entry, 0,
                         eth_thread_stack, sizeof(eth_thread_stack),
                         ETH_THREAD_PRIORITY, ETH_THREAD_PRIORITY,
                         TX_NO_TIME_SLICE, TX_AUTO_START) != TX_SUCCESS) {
        Error_Handler();
    }
}

/* ---- HAL hooks (USE_HAL_ETH_REGISTER_CALLBACKS is 0: override the weak functions) ---- */

void HAL_ETH_MspInit(ETH_HandleTypeDef *h)
{
    static const struct { GPIO_TypeDef *port; uint32_t pin; } pins[] = {
        { ETH_REF_CLK_PORT, ETH_REF_CLK_PIN },
        { ETH_MDIO_PORT,    ETH_MDIO_PIN },
        { ETH_MDC_PORT,     ETH_MDC_PIN },
        { ETH_CRS_DV_PORT,  ETH_CRS_DV_PIN },
        { ETH_RXD0_PORT,    ETH_RXD0_PIN },
        { ETH_RXD1_PORT,    ETH_RXD1_PIN },
        { ETH_TX_EN_PORT,   ETH_TX_EN_PIN },
        { ETH_TXD0_PORT,    ETH_TXD0_PIN },
        { ETH_TXD1_PORT,    ETH_TXD1_PIN },
    };
    GPIO_InitTypeDef gpio = {0};

    (void)h;

    /* RMII must be selected in SBS before the ETH clocks are enabled. */
    __HAL_RCC_SBS_CLK_ENABLE();
    HAL_SBS_ETHInterfaceSelect(SBS_ETH_RMII);

    __HAL_RCC_ETH_CLK_ENABLE();
    __HAL_RCC_ETHTX_CLK_ENABLE();
    __HAL_RCC_ETHRX_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = ETH_GPIO_AF;
    for (uint32_t i = 0; i < sizeof(pins) / sizeof(pins[0]); i++) {
        gpio.Pin = pins[i].pin;
        HAL_GPIO_Init(pins[i].port, &gpio);
    }

    /* Priority 5: below SysTick (4) so the ThreadX tick is never delayed by Ethernet. */
    HAL_NVIC_SetPriority(ETH_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(ETH_IRQn);
}

void HAL_ETH_RxAllocateCallback(uint8_t **buff)
{
    *buff = (rx_free_count > 0U) ? rx_free[--rx_free_count] : NULL;
}

void HAL_ETH_RxLinkCallback(void **pStart, void **pEnd, uint8_t *buff, uint16_t Length)
{
    if (*pStart == NULL) {
        *pStart = buff;
        *pEnd   = buff;
        rx_frame_len = Length;
    } else {
        /* Frame spans two buffers: cannot happen with 1536-byte buffers; drop it. */
        rx_pool_put(buff);
        rx_frame_len = 0;
    }
}

void HAL_ETH_TxFreeCallback(uint32_t *buff)
{
    (void)buff;     /* static TX buffer, nothing to free */
}

void HAL_ETH_RxCpltCallback(ETH_HandleTypeDef *h)
{
    (void)h;
    (void)tx_semaphore_ceiling_put(&rx_sem, 1);
}

void HAL_ETH_ErrorCallback(ETH_HandleTypeDef *h)
{
    g_eth_status.eth_errors++;
    g_eth_status.last_dma_error = HAL_ETH_GetDMAError(h);
}
