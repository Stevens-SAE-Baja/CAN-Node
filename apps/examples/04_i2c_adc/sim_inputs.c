/* Simulator only: a small ADS1115 model and a brake pressure that rises from 1 s to 2 s, holds, and drops at 3 s. */
#include "sim.h"

static uint32_t now_ms, busy_until_ms;
static uint16_t config = 0x8583;
static uint8_t pointer;

void sim_every_ms(uint32_t ms)
{
    now_ms = ms;
}

static int16_t conversion(void)
{
    float bar = 0.0f;                   /* pressure over time */

    if (now_ms >= 1000U && now_ms < 2000U) {
        bar = (float)(now_ms - 1000U) * 0.06f;
    } else if (now_ms >= 2000U && now_ms < 3000U) {
        bar = 60.0f;
    }
    float adc_v = (0.5f + bar * 0.04f) * (20.0f / 30.0f);   /* sensor voltage through the divider */
    return (int16_t)(adc_v / (4.096f / 32768.0f));
}

bool sim_i2c(uint8_t addr, const uint8_t *tx, size_t ntx, uint8_t *rx, size_t nrx)
{
    if (addr != 0x48U) {
        return false;
    }
    if (ntx >= 1U) {
        pointer = tx[0] & 3U;
    }
    if (ntx >= 3U && pointer == 1U) {
        config = (uint16_t)((tx[1] << 8) | tx[2]);
        if ((config & 0x8000U) != 0U) {
            busy_until_ms = now_ms + 8U;                   /* 128 SPS */
        }
    }
    if (nrx >= 2U) {
        uint16_t value = (pointer == 0U) ? (uint16_t)conversion() : (uint16_t)((config & 0x7FFFU) |
                         (now_ms >= busy_until_ms ? 0x8000U : 0U));
        rx[0] = (uint8_t)(value >> 8);
        rx[1] = (uint8_t)value;
    }
    return true;
}
