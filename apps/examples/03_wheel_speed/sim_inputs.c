/* Simulator only: the wheel is still for 0.5 s, then speeds up by 50 Hz per second (about 14 km/h per second). */
#include "sim.h"

float sim_pulse_hz(enum node_pin pin, uint32_t ms)
{
    if (pin != PIN_SCK || ms < 500U) {
        return 0.0f;
    }
    return (float)(ms - 500U) / 20.0f;  /* +50 Hz per second */
}
