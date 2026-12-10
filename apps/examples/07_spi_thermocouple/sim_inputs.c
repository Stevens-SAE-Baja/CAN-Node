/* Simulator only: a MAX31855. The probe warms up from -20 C by 20 C a second, the chip sits at -3.5 C, and the probe
 * wire is open from 3 s to 4 s. */
#include <math.h>
#include "sim.h"

static uint32_t now_ms;

void sim_every_ms(uint32_t ms)
{
    now_ms = ms;
}

bool sim_spi(enum node_pin cs, const uint8_t *tx, uint8_t *rx, size_t len)
{
    (void)tx;
    if (cs != PIN_CS2) {
        return false;
    }
    bool open_wire = now_ms >= 3000U && now_ms < 4000U;
    uint32_t probe = (uint32_t)lroundf((-20.0f + 20.0f * (float)now_ms / 1000.0f) / 0.25f) & 0x3FFFU;
    uint32_t chip = (uint32_t)lroundf(-3.5f / 0.0625f) & 0xFFFU;
    uint32_t word = (probe << 18) | (open_wire ? (1UL << 16) : 0U) | (chip << 4) | (open_wire ? 1U : 0U);

    for (size_t i = 0; i < len && i < 4U; i++) {
        rx[i] = (uint8_t)(word >> (24U - 8U * i));
    }
    return true;
}
