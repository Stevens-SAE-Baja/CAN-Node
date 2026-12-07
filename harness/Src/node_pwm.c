/*
 * Hardware PWM on the J4 pins (node_pwm_begin, node_pwm_write in harness/Inc/node_api.h). Direct register access, no
 * HAL timer driver (it would cost flash).
 *
 * Which pin is which timer channel (STM32H503 datasheet DS14053, alternate function tables):
 *   PIN_MISO PB4 TIM1_CH2 AF14     PIN_CS1 PB7 TIM1_CH1 AF14      (TIM1: 16 bit, advanced: BDTR.MOE must be set)
 *   PIN_MOSI PB5 TIM3_CH2 AF2      PIN_CS0 PB6 TIM3_CH3 AF2       (TIM3: 16 bit)
 *   PIN_CS2  PB8 LPTIM2_CH1 AF14                                  (LPTIM2: 16 bit, prescaler 1..128)
 *   PIN_SCK  PB3: no PWM
 * Pins of one timer share its period, so they share one frequency.
 *
 * Clocks: SYSCLK = HCLK = 250 MHz and the APB1 / APB2 dividers are 1 (Core/Src/main.c), so TIM1 and TIM3 count the
 * APB clock, 250 MHz (with a divider of 1 the timer clock equals PCLK, whatever RCC_CFGR1.TIMPRE says). LPTIM2 gets
 * its kernel clock from RCC_CCIPR2.LPTIM2SEL, set here to PCLK1 (also 250 MHz).
 *
 * Period: steps = ARR + 1 counts, as many as fit in 16 bits (at most 65535, so that "CCR = steps" (always high) fits
 * the 16 bit compare register). The prescaler is the smallest that lets the period fit: more steps, finer duty.
 *
 * TIM1 / TIM3: PWM mode 1 (high while CNT < CCR), CCR and ARR are preloaded (ARPE, OCxPE), so a new duty takes effect
 * at the next update event and the pulse is never cut short. CCR = 0 is always low, CCR = steps is always high.
 *
 * LPTIM2: PWM mode (CFGR.WAVE = 0), output polarity CCMR1.CC1P = 0 ("active high": the output is low until the
 * counter reaches CCR1 and is high from there to the end of the period), so the high time is steps - CCR1 counts. The
 * LPTIM compare register is only writable while enabled and each write has to finish (CMP1OK) before the next, so
 * the registers are not preloaded (PRELOAD = 0) and a write waits for CMP1OK (about 3 timer clocks, a few
 * microseconds). Duty 0 and 1 are held as a steady output level (the pin is switched from the timer to the GPIO
 * output register), so they are exact whatever the timer does at the edges of its range.
 *
 * The port has no lock: like the other pin calls, use a pin from one thread. The shared GPIO registers are changed
 * with interrupts off (the other pin calls change them too).
 */
#include "main.h"
#include "node_api.h"
#include "node_board.h"
#include "tx_api.h"

#define PWM_HZ_MAX          100000U
#define PWM_HZ_MIN          1U
#define LPTIM_HZ_MIN        30U                 /* 250 MHz / (128 * 65535), rounded up */
#define STEPS_MAX           65535U              /* ARR + 1 */
#define LPTIM_PRESC_MAX     128U
#define LPTIM_WAIT_US       100U
#define PIN_PORT            GPIOB

enum pwm_timer { PT_TIM1, PT_TIM3, PT_LPTIM2, PT_COUNT, PT_NONE = 0xFF };

static const struct {
    uint8_t timer;                              /* enum pwm_timer */
    uint8_t channel;                            /* 1..4 */
    uint8_t af;
} pwm_map[NODE_PIN_COUNT] = {
    [PIN_SCK]  = { PT_NONE,   0, 0 },
    [PIN_MISO] = { PT_TIM1,   2, 14 },
    [PIN_MOSI] = { PT_TIM3,   2, 2 },
    [PIN_CS0]  = { PT_TIM3,   3, 2 },
    [PIN_CS1]  = { PT_TIM1,   1, 14 },
    [PIN_CS2]  = { PT_LPTIM2, 1, 14 },
};

static struct {
    uint32_t hz;                                /* what node_pwm_begin() was given */
    uint32_t steps;                             /* ARR + 1 */
    uint32_t pins;                              /* bit per pin that runs on this timer */
} tim[PT_COUNT];

static struct {
    bool     on;
    bool     in_af;                             /* the pin belongs to the timer (else it is held at `level`) */
    uint32_t ccr;                               /* the last value written to the compare register */
} pw[NODE_PIN_COUNT];

static uint32_t warned;                         /* bit per pin: "node_pwm_begin() first" was logged */

static TIM_TypeDef *tim_base(uint32_t t)
{
    return (t == PT_TIM1) ? TIM1 : TIM3;
}

static volatile uint32_t *ccr_reg(TIM_TypeDef *t, uint32_t ch)
{
    switch (ch) {
    case 1:  return &t->CCR1;
    case 2:  return &t->CCR2;
    case 3:  return &t->CCR3;
    default: return &t->CCR4;
    }
}

/* ---- the GPIO bits of one pin ---- */

struct gpio_bits {
    uint32_t moder, otyper, ospeedr, pupdr, afr, odr;
};

static struct gpio_bits gpio_save(uint32_t bit)
{
    struct gpio_bits g;

    g.moder = (PIN_PORT->MODER >> (2U * bit)) & 3U;
    g.otyper = (PIN_PORT->OTYPER >> bit) & 1U;
    g.ospeedr = (PIN_PORT->OSPEEDR >> (2U * bit)) & 3U;
    g.pupdr = (PIN_PORT->PUPDR >> (2U * bit)) & 3U;
    g.afr = (PIN_PORT->AFR[bit >> 3] >> (4U * (bit & 7U))) & 0xFU;
    g.odr = (PIN_PORT->ODR >> bit) & 1U;
    return g;
}

#define SET_FIELD(reg, shift, width_mask, v) \
    ((reg) = ((reg) & ~((uint32_t)(width_mask) << (shift))) | ((uint32_t)(v) << (shift)))

/* Put the saved bits back (the output level first, so the pin does not jump when it becomes an output again). */
static void gpio_restore(uint32_t bit, const struct gpio_bits *g)
{
    TX_INTERRUPT_SAVE_AREA

    TX_DISABLE
    PIN_PORT->BSRR = g->odr ? (1UL << bit) : (1UL << (bit + 16U));
    SET_FIELD(PIN_PORT->AFR[bit >> 3], 4U * (bit & 7U), 0xFU, g->afr);
    SET_FIELD(PIN_PORT->OTYPER, bit, 1U, g->otyper);
    SET_FIELD(PIN_PORT->OSPEEDR, 2U * bit, 3U, g->ospeedr);
    SET_FIELD(PIN_PORT->PUPDR, 2U * bit, 3U, g->pupdr);
    SET_FIELD(PIN_PORT->MODER, 2U * bit, 3U, g->moder);
    TX_RESTORE
}

/* The pin is driven by its timer (alternate function, push-pull, no pull). The output level is low first. */
static void gpio_to_timer(uint32_t bit, uint32_t af)
{
    TX_INTERRUPT_SAVE_AREA

    TX_DISABLE
    __HAL_RCC_GPIOB_CLK_ENABLE();
    SET_FIELD(PIN_PORT->AFR[bit >> 3], 4U * (bit & 7U), 0xFU, af);
    SET_FIELD(PIN_PORT->OTYPER, bit, 1U, 0U);
    SET_FIELD(PIN_PORT->OSPEEDR, 2U * bit, 3U, 2U);     /* high speed: clean edges at 100 kHz */
    SET_FIELD(PIN_PORT->PUPDR, 2U * bit, 3U, 0U);
    SET_FIELD(PIN_PORT->MODER, 2U * bit, 3U, 2U);       /* alternate function */
    TX_RESTORE
}

/* The pin is a plain output at a steady level (the level is written before the mode, so there is no glitch). */
static void gpio_hold(uint32_t bit, bool high)
{
    TX_INTERRUPT_SAVE_AREA

    TX_DISABLE
    __HAL_RCC_GPIOB_CLK_ENABLE();
    PIN_PORT->BSRR = high ? (1UL << bit) : (1UL << (bit + 16U));
    SET_FIELD(PIN_PORT->OTYPER, bit, 1U, 0U);
    SET_FIELD(PIN_PORT->OSPEEDR, 2U * bit, 3U, 2U);
    SET_FIELD(PIN_PORT->PUPDR, 2U * bit, 3U, 0U);
    SET_FIELD(PIN_PORT->MODER, 2U * bit, 3U, 1U);       /* general purpose output */
    TX_RESTORE
}

/* ---- timers ---- */

static uint32_t tim_clock(uint32_t t)
{
    uint32_t pclk = (t == PT_TIM1) ? HAL_RCC_GetPCLK2Freq() : HAL_RCC_GetPCLK1Freq();

    /* With an APB divider of 1 the timer clock is the APB clock; with a bigger one it is twice (TIMPRE = 0). */
    return (t == PT_LPTIM2 || pclk == HAL_RCC_GetHCLKFreq()) ? pclk : 2U * pclk;
}

/* Prescaler divider (1..65536) and steps (2..65535) for a frequency: the smallest divider whose period fits. */
static void tim_plan(uint32_t clk, uint32_t hz, uint32_t *div, uint32_t *steps)
{
    uint32_t total = (clk + hz / 2U) / hz;              /* clock counts in one period */
    uint32_t d = (total + STEPS_MAX - 1U) / STEPS_MAX;
    uint32_t n;

    if (d == 0U) {
        d = 1U;
    }
    n = (total + d / 2U) / d;
    *div = d;
    *steps = (n > STEPS_MAX) ? STEPS_MAX : ((n < 2U) ? 2U : n);
}

/* The same for LPTIM2: the divider is a power of two 1..128. false = the period is too long even with 128. */
static bool lptim_plan(uint32_t clk, uint32_t hz, uint32_t *presc_bits, uint32_t *steps)
{
    uint32_t total = (clk + hz / 2U) / hz;

    for (uint32_t bits = 0; bits < 8U; bits++) {
        uint32_t d = 1UL << bits;
        uint32_t n = (total + d / 2U) / d;

        if (n <= STEPS_MAX) {
            *presc_bits = bits;
            *steps = (n < 2U) ? 2U : n;
            return true;
        }
    }
    return false;
}

static void tim_start(uint32_t t, uint32_t hz, uint32_t div, uint32_t steps)
{
    TIM_TypeDef *tm = tim_base(t);

    if (t == PT_TIM1) {
        __HAL_RCC_TIM1_CLK_ENABLE();
    } else {
        __HAL_RCC_TIM3_CLK_ENABLE();
    }
    tm->CR1 = 0;                                        /* stopped, no preload while we set it up */
    tm->CCER = 0;
    tm->CCMR1 = 0;
    tm->CCMR2 = 0;
    tm->CCR1 = 0;
    tm->CCR2 = 0;
    tm->CCR3 = 0;
    tm->CCR4 = 0;
    tm->PSC = div - 1U;
    tm->ARR = steps - 1U;
    tm->CR1 = TIM_CR1_ARPE;                             /* ARR preloaded too */
    tm->EGR = TIM_EGR_UG;                               /* load PSC and ARR now, counter to 0 */
    tim[t].hz = hz;
    tim[t].steps = steps;
}

/* Channel in PWM mode 1 with preload, output enabled, duty 0 (CCR = 0 reached by the UG above or a fresh channel). */
static void tim_channel(uint32_t t, uint32_t ch)
{
    TIM_TypeDef *tm = tim_base(t);
    volatile uint32_t *ccmr = (ch <= 2U) ? &tm->CCMR1 : &tm->CCMR2;
    uint32_t sh = (ch == 2U || ch == 4U) ? 8U : 0U;
    uint32_t mask = (TIM_CCMR1_CC1S | TIM_CCMR1_OC1M | TIM_CCMR1_OC1PE) << sh;
    uint32_t val = (TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1PE) << sh;     /* 110 = PWM mode 1 */

    *ccmr = (*ccmr & ~mask) | val;
    tm->CCER |= TIM_CCER_CC1E << (4U * (ch - 1U));      /* active high (CCxP = 0), output on */
    if (t == PT_TIM1) {
        tm->BDTR |= TIM_BDTR_MOE;                       /* advanced timer: no output without the main output enable */
    }
    tm->CR1 |= TIM_CR1_CEN;
}

static bool lptim_wait(uint32_t flag)
{
    uint32_t t0 = DWT->CYCCNT;
    uint32_t limit = (SystemCoreClock / 1000000U) * LPTIM_WAIT_US;

    while ((LPTIM2->ISR & flag) == 0U) {
        if ((uint32_t)(DWT->CYCCNT - t0) > limit) {
            return false;
        }
    }
    return true;
}

static bool lptim_start(uint32_t hz, uint32_t presc_bits, uint32_t steps)
{
    __HAL_RCC_LPTIM2_CLK_ENABLE();
    __HAL_RCC_LPTIM2_CONFIG(RCC_LPTIM2CLKSOURCE_PCLK1);         /* kernel clock = PCLK1 = 250 MHz, set explicitly */
    LPTIM2->CR = 0;                                             /* disabled: CFGR and CCMR1 can be written */
    LPTIM2->CFGR = presc_bits << LPTIM_CFGR_PRESC_Pos;          /* internal clock, PWM (WAVE = 0), no preload */
    LPTIM2->CCMR1 = LPTIM_CCMR1_CC1E;                           /* channel 1 an output, CC1P = 0 (active high) */
    LPTIM2->CR = LPTIM_CR_ENABLE;
    LPTIM2->ICR = LPTIM_ICR_ARROKCF | LPTIM_ICR_CMP1OKCF;
    LPTIM2->ARR = steps - 1U;
    if (!lptim_wait(LPTIM_ISR_ARROK)) {
        LPTIM2->CR = 0;
        return false;
    }
    LPTIM2->CCR1 = steps;                                       /* never reaches the compare: low (the pin is held low) */
    if (!lptim_wait(LPTIM_ISR_CMP1OK)) {
        LPTIM2->CR = 0;
        return false;
    }
    LPTIM2->CR = LPTIM_CR_ENABLE | LPTIM_CR_CNTSTRT;
    tim[PT_LPTIM2].hz = hz;
    tim[PT_LPTIM2].steps = steps;
    return true;
}

/* ---- API ---- */

bool node_pwm_begin(enum node_pin pin, uint32_t hz)
{
    uint32_t t, bit, div = 1U, steps = 0U, hz_min;
    bool fresh;                                         /* the timer is not running yet (or only this pin uses it) */
    bool claimed_now;
    struct gpio_bits saved;

    if ((uint32_t)pin >= NODE_PIN_COUNT) {
        node_log("bad pin number %u", (unsigned)pin);
        return false;
    }
    t = pwm_map[pin].timer;
    if (t == PT_NONE) {
        node_log("%s has no PWM: use PIN_MISO, PIN_MOSI, PIN_CS0, PIN_CS1 or PIN_CS2", node_pin_name(pin));
        return false;
    }
    hz_min = (t == PT_LPTIM2) ? LPTIM_HZ_MIN : PWM_HZ_MIN;
    if (hz < hz_min || hz > PWM_HZ_MAX) {
        node_log("node_pwm_begin: %s needs hz %u..%u", node_pin_name(pin), (unsigned)hz_min, (unsigned)PWM_HZ_MAX);
        return false;
    }
    if (pw[pin].on && tim[t].hz == hz) {
        return true;                                    /* again, the same: nothing to do */
    }
    for (uint32_t p = 0; p < NODE_PIN_COUNT; p++) {     /* another pin of this timer decides the frequency */
        if (p != (uint32_t)pin && pwm_map[p].timer == t && pw[p].on && tim[t].hz != hz) {
            node_log("%s shares a timer with %s, which runs at %u Hz: use the same frequency", node_pin_name(pin),
                     node_pin_name((enum node_pin)p), (unsigned)tim[t].hz);
            return false;
        }
    }
    claimed_now = (pw[pin].on == false);
    if (!node_pin_claim(pin, PIN_PWM)) {
        return false;
    }

    bit = 3U + (uint32_t)pin;                           /* PB3..PB8 */
    saved = gpio_save(bit);
    fresh = (tim[t].pins & ~(1UL << pin)) == 0U;

    if (t == PT_LPTIM2) {
        uint32_t bits;

        if (!lptim_plan(tim_clock(t), hz, &bits, &steps) || !lptim_start(hz, bits, steps)) {
            node_log("node_pwm_begin: %s: the timer did not start", node_pin_name(pin));
            gpio_restore(bit, &saved);
            if (claimed_now) {
                node_pin_release(pin, PIN_PWM);
            }
            return false;
        }
        gpio_hold(bit, false);                          /* duty 0: low; node_pwm_write() hands the pin to the timer */
        pw[pin].in_af = false;
    } else {
        if (fresh) {
            tim_plan(tim_clock(t), hz, &div, &steps);
            tim_start(t, hz, div, steps);
        }
        tim_channel(t, pwm_map[pin].channel);
        gpio_to_timer(bit, pwm_map[pin].af);
        pw[pin].in_af = true;
    }
    pw[pin].on = true;
    pw[pin].ccr = 0;
    tim[t].pins |= 1UL << pin;
    return true;
}

bool node_pwm_write(enum node_pin pin, float duty)
{
    uint32_t t, steps, ccr;

    if ((uint32_t)pin >= NODE_PIN_COUNT || !pw[pin].on) {
        if ((uint32_t)pin < NODE_PIN_COUNT && (warned & (1UL << pin)) == 0U) {
            warned |= 1UL << pin;
            node_log("%s: node_pwm_begin() first", node_pin_name(pin));
        }
        return false;
    }
    t = pwm_map[pin].timer;
    steps = tim[t].steps;
    if (!(duty > 0.0f)) {                               /* also NaN */
        duty = 0.0f;
    } else if (duty > 1.0f) {
        duty = 1.0f;
    }

    if (t != PT_LPTIM2) {
        ccr = (duty >= 1.0f) ? steps : (uint32_t)(duty * (float)steps + 0.5f);
        if (ccr != pw[pin].ccr) {
            *ccr_reg(tim_base(t), pwm_map[pin].channel) = ccr;
            pw[pin].ccr = ccr;
        }
        return true;
    }

    /* LPTIM2: 0 and 1 are steady levels; in between the timer drives the pin and CCR1 = steps - high counts. */
    if (duty <= 0.0f || duty >= 1.0f) {
        gpio_hold(3U + (uint32_t)pin, duty >= 1.0f);
        pw[pin].in_af = false;
        return true;
    }
    {
        uint32_t high = (uint32_t)(duty * (float)steps + 0.5f);

        high = (high < 1U) ? 1U : ((high > steps - 1U) ? steps - 1U : high);
        ccr = steps - high;
    }
    if (ccr != pw[pin].ccr) {
        LPTIM2->ICR = LPTIM_ICR_CMP1OKCF;
        LPTIM2->CCR1 = ccr;
        if (!lptim_wait(LPTIM_ISR_CMP1OK)) {
            return false;
        }
        pw[pin].ccr = ccr;
    }
    if (!pw[pin].in_af) {
        gpio_to_timer(3U + (uint32_t)pin, pwm_map[pin].af);
        pw[pin].in_af = true;
    }
    return true;
}
