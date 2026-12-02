/* Simulator only: pretend node 1 sends its speed every 50 ms, rising 10 km/h per second, and falls silent at 4 s. */
#include <string.h>

#include "sim.h"

void sim_every_ms(uint32_t ms)
{
    if (ms % 50U == 0U && ms < 4000U) {
        float data_f[2] = { (float)ms / 100.0f, 0.0f };
        uint8_t data[8];

        memcpy(data, data_f, sizeof(data));             /* the PC is little endian too, like the node */
        sim_can_inject(1, 0, data);
    }
}
