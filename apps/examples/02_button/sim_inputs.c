/* Simulator only: press at 1.0 s and release at 2.5 s, with a few ms of contact bounce each time. */
#include "sim.h"

bool sim_pin(enum node_pin pin, uint32_t ms)
{
    bool pressed;

    if (pin != PIN_CS2) {
        return true;
    }
    if ((ms >= 1000U && ms < 1006U) || (ms >= 2500U && ms < 2506U)) {
        pressed = (ms & 1U) != 0U;      /* bouncing */
    } else {
        pressed = ms >= 1006U && ms < 2500U;
    }
    return !pressed;
}
