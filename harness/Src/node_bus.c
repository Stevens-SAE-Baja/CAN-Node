/*
 * I2C (I2C2, header J5) and the UART (USART1, PIN_CS0 / PIN_CS1) of the app API, with the HAL.
 * Every I2C call, every UART write and every SPI transfer (node_pins.c) holds its own TX_INHERIT mutex, so the app
 * thread and the app's tasks can share a bus without further care.
 */
#include "main.h"
#include "node_api.h"
#include "node_board.h"
#include "tx_api.h"

/* ---- I2C ---- */

#define I2C_TIMEOUT_MS          150U            /* a device may stretch the clock for tens of ms */
#define I2C_SCL_RELEASE_MS      200U            /* wait this long for a stretching device before clocking the bus out */
#define I2C_RECOVER_PULSES      16U
#define I2C_WARN_GAP_MS         1000U

/*
 * I2C timing. Kernel clock = PCLK1 = 250 MHz (tI2CCLK = 4 ns). PRESC = 9: tPRESC = 10 / 250 MHz = 40 ns.
 *   Fast mode 400 kHz (I2C_TIMING_FM = 0x90961324):
 *     SCLL  = 0x24 = 36: tLOW  = (36 + 1) * 40 ns = 1.48 us  (>= 1.3 us)
 *     SCLH  = 0x13 = 19: tHIGH = (19 + 1) * 40 ns = 0.80 us  (>= 0.6 us)
 *     SCL period = 2.28 us + rise / fall (about 0.3 us with 4.7 k) + 2..3 tI2CCLK sync + analog filter
 *                = about 2.7 us, i.e. about 370 kHz (never above 400 kHz)
 *     SCLDEL = 9: tSU;DAT = (9 + 1) * 40 ns = 400 ns  (>= tr(max 300 ns) + 100 ns data setup, ST AN4235 formula)
 *     SDADEL = 6: 6 * 40 ns = 240 ns, so tHD;DAT >= tf(max 300 ns) - tAF(min 50 ns) - 3 * 4 ns holds, and
 *                 tVD;DAT = 240 + tAF(max 260) + 4 * 4 = about 0.52 us (<= 0.9 us)
 *   Standard mode 100 kHz (I2C_TIMING_SM = 0x90F6687C, same PRESC 9):
 *     SCLL = 0x7C: tLOW = 125 * 40 ns = 5.0 us (>= 4.7); SCLH = 0x68: tHIGH = 105 * 40 ns = 4.2 us (>= 4.0);
 *     SCLDEL = 15 (640 ns; tr is 0.2 us with 4.7 k), SDADEL = 6. Period = about 9.7 us.
 * Analog filter on, digital filter off, clock stretching on (NOSTRETCH off): some sensors stretch SCL.
 */
#define I2C_TIMING_FM           0x90961324UL
#define I2C_TIMING_SM           0x90F6687CUL

static TX_MUTEX i2c_mutex;
static I2C_HandleTypeDef hi2c;
static uint32_t i2c_timing;                     /* 0 until node_i2c_begin() */
static bool i2c_inited;                         /* HAL_I2C_Init() succeeded and the peripheral is on */
static bool i2c_log = true;                     /* "no answer" lines */
static bool i2c_nobegin_warned;
static bool i2c_warned;
static uint32_t i2c_warn_ms;
static enum node_i2c_error i2c_err[1U + NODE_TASKS_MAX];       /* per thread: the last call of that thread */

void HAL_I2C_MspInit(I2C_HandleTypeDef *h)
{
    if (h->Instance == I2C2) {
        GPIO_InitTypeDef gpio = {0};

        __HAL_RCC_I2C2_CLK_ENABLE();
        I2C_GPIO_CLK_ENABLE();
        gpio.Pin = I2C_SCL_PIN | I2C_SDA_PIN;
        gpio.Mode = GPIO_MODE_AF_OD;
        gpio.Pull = GPIO_NOPULL;                /* pull-ups are on the board */
        gpio.Speed = GPIO_SPEED_FREQ_LOW;
        gpio.Alternate = I2C_AF;
        HAL_GPIO_Init(I2C_PORT, &gpio);
    }
}

void HAL_I2C_MspDeInit(I2C_HandleTypeDef *h)
{
    if (h->Instance == I2C2) {
        __HAL_RCC_I2C2_FORCE_RESET();
        __HAL_RCC_I2C2_RELEASE_RESET();
        __HAL_RCC_I2C2_CLK_DISABLE();
        HAL_GPIO_DeInit(I2C_PORT, I2C_SCL_PIN | I2C_SDA_PIN);
    }
}

static void delay_us(uint32_t us)
{
    node_delay_cycles(us * (SystemCoreClock / 1000000U));
}

/* At most one I2C complaint per second. */
static bool i2c_may_warn(void)
{
    if (i2c_warned && (uint32_t)(node_millis() - i2c_warn_ms) < I2C_WARN_GAP_MS) {
        return false;
    }
    i2c_warned = true;
    i2c_warn_ms = node_millis();
    return true;
}

static bool i2c_setup(void)
{
    RCC_PeriphCLKInitTypeDef pclk = {0};

    pclk.PeriphClockSelection = RCC_PERIPHCLK_I2C2;
    pclk.I2c2ClockSelection = RCC_I2C2CLKSOURCE_PCLK1;
    if (HAL_RCCEx_PeriphCLKConfig(&pclk) != HAL_OK) {
        return false;
    }
    hi2c.Instance = I2C2;
    hi2c.Init.Timing = i2c_timing;
    hi2c.Init.OwnAddress1 = 0;
    hi2c.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c.Init.OwnAddress2 = 0;
    hi2c.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
    hi2c.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c) != HAL_OK ||
        HAL_I2CEx_ConfigAnalogFilter(&hi2c, I2C_ANALOGFILTER_ENABLE) != HAL_OK ||
        HAL_I2CEx_ConfigDigitalFilter(&hi2c, 0) != HAL_OK) {
        return false;
    }
    i2c_inited = true;
    return true;
}

static bool scl_is_high(void)
{
    return HAL_GPIO_ReadPin(I2C_PORT, I2C_SCL_PIN) == GPIO_PIN_SET;
}

/* Sleep (so the rest of the node runs) until SCL reads high: the device has finished stretching. */
static void wait_scl_high(uint32_t ms)
{
    uint32_t t0 = node_millis();

    while (!scl_is_high() && (uint32_t)(node_millis() - t0) < ms) {
        node_sleep_ms(1U);
    }
}

/* SCL high with the device allowed to stretch it (bit-banged, bounded to about 10 ms). */
static void scl_release(void)
{
    HAL_GPIO_WritePin(I2C_PORT, I2C_SCL_PIN, GPIO_PIN_SET);
    for (uint32_t i = 0; i < 2000U && !scl_is_high(); i++) {
        delay_us(5);
    }
}

/*
 * (Re)start the bus and free it if it is stuck. First let a clock-stretching device finish (SCL high, up to
 * I2C_SCL_RELEASE_MS), then peripheral off, SCL / SDA as open-drain GPIO, clock SCL until SDA is high (at most
 * I2C_RECOVER_PULSES), a proper STOP, peripheral on; if it still shows BUSY it is reset through RCC and set up again.
 */
static bool i2c_recover(void)
{
    GPIO_InitTypeDef gpio = {0};
    bool was_inited = i2c_inited;
    bool ok;

    if (i2c_inited) {
        wait_scl_high(I2C_SCL_RELEASE_MS);      /* the pins are on AF4 and readable */
        (void)HAL_I2C_DeInit(&hi2c);
        i2c_inited = false;
    }
    I2C_GPIO_CLK_ENABLE();
    HAL_GPIO_WritePin(I2C_PORT, I2C_SCL_PIN | I2C_SDA_PIN, GPIO_PIN_SET);
    gpio.Pin = I2C_SCL_PIN | I2C_SDA_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(I2C_PORT, &gpio);
    if (!was_inited) {                          /* first start or after a failed setup: pins were analog until now */
        wait_scl_high(I2C_SCL_RELEASE_MS);
    }
    delay_us(5);

    for (uint32_t i = 0; i < I2C_RECOVER_PULSES; i++) {
        if (HAL_GPIO_ReadPin(I2C_PORT, I2C_SDA_PIN) == GPIO_PIN_SET && i > 0U) {
            break;
        }
        HAL_GPIO_WritePin(I2C_PORT, I2C_SCL_PIN, GPIO_PIN_RESET);
        delay_us(5);
        scl_release();
        delay_us(5);                            /* a full high period before sampling SDA */
        if (HAL_GPIO_ReadPin(I2C_PORT, I2C_SDA_PIN) == GPIO_PIN_SET) {
            break;
        }
    }
    /* STOP: SCL low, SDA low, SCL high, SDA high */
    HAL_GPIO_WritePin(I2C_PORT, I2C_SCL_PIN, GPIO_PIN_RESET);
    delay_us(5);
    HAL_GPIO_WritePin(I2C_PORT, I2C_SDA_PIN, GPIO_PIN_RESET);
    delay_us(5);
    scl_release();
    delay_us(5);
    HAL_GPIO_WritePin(I2C_PORT, I2C_SDA_PIN, GPIO_PIN_SET);
    delay_us(5);

    ok = i2c_setup();                           /* MspInit puts the pins back on AF4 */
    if (ok && (I2C2->ISR & I2C_ISR_BUSY) != 0U) {
        (void)HAL_I2C_DeInit(&hi2c);
        i2c_inited = false;
        __HAL_RCC_I2C2_FORCE_RESET();
        __HAL_RCC_I2C2_RELEASE_RESET();
        ok = i2c_setup();
    }
    return ok;
}

bool node_i2c_begin(uint32_t hz)
{
    bool ok;

    if (hz != 100000U && hz != 400000U) {
        node_log("node_i2c_begin: hz must be 100000 or 400000");
        return false;
    }
    (void)tx_mutex_get(&i2c_mutex, TX_WAIT_FOREVER);
    i2c_timing = (hz == 400000U) ? I2C_TIMING_FM : I2C_TIMING_SM;
    ok = i2c_recover();
    (void)tx_mutex_put(&i2c_mutex);
    if (!ok) {
        node_log("I2C: could not start the bus");
    }
    i2c_err[node_thread_slot()] = ok ? NODE_I2C_OK : NODE_I2C_BUS_ERROR;
    return ok;
}

/* Check the arguments and take the bus. On true the caller must end with i2c_leave(). */
static bool i2c_enter(uint8_t addr, size_t len)
{
    uint32_t slot = node_thread_slot();

    i2c_err[slot] = NODE_I2C_BUS_ERROR;
    if (i2c_timing == 0U) {
        if (!i2c_nobegin_warned) {
            i2c_nobegin_warned = true;
            node_log("I2C: call node_i2c_begin() first");
        }
        return false;
    }
    if (addr > 0x7FU || len > 0xFFFFU) {
        if (i2c_may_warn()) {
            node_log("I2C: the address is 7 bits (0..0x7F) and at most 65535 bytes at a time");
        }
        return false;
    }
    (void)tx_mutex_get(&i2c_mutex, TX_WAIT_FOREVER);
    if (!i2c_inited && !i2c_recover()) {        /* an earlier recovery could not restart the peripheral */
        (void)tx_mutex_put(&i2c_mutex);
        return false;
    }
    return true;
}

/* A NACK just means nobody is there; anything else leaves the bus in doubt, so reset it. Gives the bus back. */
static bool i2c_leave(HAL_StatusTypeDef rc, uint8_t addr)
{
    enum node_i2c_error e = NODE_I2C_OK;

    if (rc != HAL_OK) {
        uint32_t err = hi2c.ErrorCode;

        if (rc == HAL_ERROR && (err & HAL_I2C_ERROR_AF) != 0U && (err & ~HAL_I2C_ERROR_AF) == 0U) {
            e = NODE_I2C_NO_ANSWER;
            if (i2c_log && i2c_may_warn()) {
                node_log("I2C: no answer from address 0x%02x", (unsigned)addr);
            }
        } else {
            e = NODE_I2C_BUS_ERROR;
            if (i2c_may_warn()) {
                node_log("I2C: bus error talking to 0x%02x, bus reset", (unsigned)addr);
            }
            (void)i2c_recover();
        }
    }
    i2c_err[node_thread_slot()] = e;
    (void)tx_mutex_put(&i2c_mutex);
    return e == NODE_I2C_OK;
}

bool node_i2c_write(uint8_t addr, const uint8_t *data, size_t len)
{
    HAL_StatusTypeDef rc;

    if (!i2c_enter(addr, len)) {
        return false;
    }
    if (len == 0U) {                            /* address only: is anybody there? */
        rc = HAL_I2C_IsDeviceReady(&hi2c, (uint16_t)(addr << 1), 1, I2C_TIMEOUT_MS);
    } else {
        rc = HAL_I2C_Master_Transmit(&hi2c, (uint16_t)(addr << 1), (uint8_t *)(uintptr_t)data, (uint16_t)len,
                                     I2C_TIMEOUT_MS);
    }
    return i2c_leave(rc, addr);
}

bool node_i2c_read(uint8_t addr, uint8_t *data, size_t len)
{
    if (len == 0U || !i2c_enter(addr, len)) {
        return false;
    }
    return i2c_leave(HAL_I2C_Master_Receive(&hi2c, (uint16_t)(addr << 1), data, (uint16_t)len, I2C_TIMEOUT_MS),
                     addr);
}

bool node_i2c_write_reg(uint8_t addr, uint8_t reg, uint8_t value)
{
    uint8_t buf[2] = { reg, value };

    return node_i2c_write(addr, buf, sizeof(buf));
}

bool node_i2c_read_regs(uint8_t addr, uint8_t first_reg, uint8_t *data, size_t len)
{
    if (len == 0U || !i2c_enter(addr, len)) {
        return false;
    }
    return i2c_leave(HAL_I2C_Mem_Read(&hi2c, (uint16_t)(addr << 1), first_reg, I2C_MEMADD_SIZE_8BIT, data,
                                      (uint16_t)len, I2C_TIMEOUT_MS), addr);
}

enum node_i2c_error node_i2c_last_error(void)
{
    return i2c_err[node_thread_slot()];
}

void node_i2c_log_errors(bool on)
{
    i2c_log = on;
}

/* ---- UART: USART1, 8N1, interrupt driven receive into a ring ---- */

#define UART_BAUD_MIN           1200U
#define UART_BAUD_MAX           921600U
#define UART_IRQ_PRIORITY       6U
#define UART_RING_SIZE          512U            /* power of two */

static TX_MUTEX uart_mutex;
static UART_HandleTypeDef huart;
static bool uart_ready;
static bool uart_nobegin_warned;
static uint32_t uart_baud;

static uint8_t rx_ring[UART_RING_SIZE];
static volatile uint16_t ring_head;             /* written by the interrupt */
static volatile uint16_t ring_tail;             /* written by node_uart_read() */
static volatile uint32_t uart_lost;             /* bytes lost (ring full, overrun) or damaged (framing, noise) */

void HAL_UART_MspInit(UART_HandleTypeDef *h)
{
    if (h->Instance == USART1) {
        GPIO_InitTypeDef gpio = {0};

        __HAL_RCC_USART1_CLK_ENABLE();
        UART_GPIO_CLK_ENABLE();

        gpio.Pin = UART_TX_PIN;
        gpio.Mode = GPIO_MODE_AF_PP;
        gpio.Pull = GPIO_NOPULL;
        gpio.Speed = GPIO_SPEED_FREQ_LOW;
        gpio.Alternate = UART_AF;
        HAL_GPIO_Init(UART_PORT, &gpio);

        gpio.Pin = UART_RX_PIN;                 /* the line idles high: keeps it defined if the device is unplugged */
        gpio.Pull = GPIO_PULLUP;
        HAL_GPIO_Init(UART_PORT, &gpio);
    }
}

/* The interrupt only moves bytes: it never calls ThreadX. */
void USART1_IRQHandler(void)
{
    uint32_t isr = USART1->ISR;
    uint32_t err = isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE);

    if (err != 0U) {
        uint32_t icr = 0;

        if ((err & USART_ISR_ORE) != 0U) {
            icr |= USART_ICR_ORECF;
            uart_lost++;
        }
        if ((err & USART_ISR_FE) != 0U) {
            icr |= USART_ICR_FECF;
            uart_lost++;
        }
        if ((err & USART_ISR_NE) != 0U) {
            icr |= USART_ICR_NECF;
            uart_lost++;
        }
        if ((err & USART_ISR_PE) != 0U) {
            icr |= USART_ICR_PECF;
        }
        USART1->ICR = icr;
    }

    while ((USART1->ISR & USART_ISR_RXNE_RXFNE) != 0U) {
        uint8_t b = (uint8_t)USART1->RDR;       /* reading RDR clears RXNE */
        uint16_t head = ring_head;
        uint16_t next = (uint16_t)((head + 1U) & (UART_RING_SIZE - 1U));

        if (next == ring_tail) {
            uart_lost++;
            continue;
        }
        rx_ring[head] = b;
        __DMB();                                /* the byte must be written before the reader sees the new head */
        ring_head = next;
    }
}

static bool uart_start(uint32_t baud)
{
    RCC_PeriphCLKInitTypeDef pclk = {0};

    if (uart_ready) {                           /* begin again: new baud rate */
        HAL_NVIC_DisableIRQ(USART1_IRQn);
        (void)HAL_UART_DeInit(&huart);
        uart_ready = false;
    }
    ring_head = 0;
    ring_tail = 0;

    pclk.PeriphClockSelection = RCC_PERIPHCLK_USART1;
    pclk.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK2;
    if (HAL_RCCEx_PeriphCLKConfig(&pclk) != HAL_OK) {
        return false;
    }
    huart.Instance = USART1;
    huart.Init.BaudRate = baud;
    huart.Init.WordLength = UART_WORDLENGTH_8B;
    huart.Init.StopBits = UART_STOPBITS_1;
    huart.Init.Parity = UART_PARITY_NONE;
    huart.Init.Mode = UART_MODE_TX_RX;
    huart.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart.Init.OverSampling = UART_OVERSAMPLING_16;
    huart.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    huart.Init.ClockPrescaler = UART_PRESCALER_DIV1;
    if (HAL_UART_Init(&huart) != HAL_OK || HAL_UARTEx_DisableFifoMode(&huart) != HAL_OK) {
        return false;
    }
    HAL_NVIC_SetPriority(USART1_IRQn, UART_IRQ_PRIORITY, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    SET_BIT(USART1->CR3, USART_CR3_EIE);
    SET_BIT(USART1->CR1, USART_CR1_RXNEIE_RXFNEIE);
    uart_ready = true;
    uart_baud = baud;
    return true;
}

bool node_uart_begin(uint32_t baud)
{
    bool ok;

    if (baud < UART_BAUD_MIN || baud > UART_BAUD_MAX) {
        node_log("node_uart_begin: baud must be %u..%u", (unsigned)UART_BAUD_MIN, (unsigned)UART_BAUD_MAX);
        return false;
    }
    if (!node_pin_claim(PIN_CS0, PIN_UART) || !node_pin_claim(PIN_CS1, PIN_UART)) {
        return false;
    }
    (void)tx_mutex_get(&uart_mutex, TX_WAIT_FOREVER);
    ok = uart_start(baud);
    (void)tx_mutex_put(&uart_mutex);
    if (!ok) {
        node_log("UART: could not start");
    }
    return ok;
}

bool node_uart_write(const void *data, size_t len)
{
    const uint8_t *p = data;
    bool ok = true;

    if (!uart_ready) {
        if (!uart_nobegin_warned) {
            uart_nobegin_warned = true;
            node_log("UART: call node_uart_begin() first");
        }
        return false;
    }
    (void)tx_mutex_get(&uart_mutex, TX_WAIT_FOREVER);
    while (ok && len > 0U) {
        uint32_t n = (len > 0xFFFFU) ? 0xFFFFU : (uint32_t)len;
        uint32_t timeout_ms = n * 11000U / uart_baud + 20U;     /* 10 bits per byte plus 10 % and a margin */

        ok = HAL_UART_Transmit(&huart, (uint8_t *)(uintptr_t)p, (uint16_t)n, timeout_ms) == HAL_OK;
        p += n;
        len -= n;
    }
    (void)tx_mutex_put(&uart_mutex);
    if (!ok) {
        node_log("UART: sending timed out");
    }
    return ok;
}

size_t node_uart_read(void *data, size_t max)
{
    uint8_t *d = data;
    size_t n = 0;

    while (n < max && ring_tail != ring_head) {
        uint16_t tail = ring_tail;

        __DMB();                                /* read the byte only after seeing the new head */
        d[n++] = rx_ring[tail];
        __DMB();                                /* ... and finish reading it before the slot is given back */
        ring_tail = (uint16_t)((tail + 1U) & (UART_RING_SIZE - 1U));
    }
    return n;
}

uint32_t node_uart_errors(void)
{
    return uart_lost;
}

void node_bus_create(void)
{
    if (tx_mutex_create(&i2c_mutex, "i2c", TX_INHERIT) != TX_SUCCESS ||
        tx_mutex_create(&uart_mutex, "uart", TX_INHERIT) != TX_SUCCESS) {
        Error_Handler();
    }
}
