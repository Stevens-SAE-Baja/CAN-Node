/* Simulator only: pretend node 1 sends its speed every 50 ms, rising 10 km/h per second, and falls silent at 4 s. */
#include <string.h>

#include "sim.h"
#include "../03_wheel_speed/wheel_channel.h"

void sim_every_ms(uint32_t ms)
{
    if (ms % 50U == 0U && ms < 4000U) {
        float data_f[WHEEL_FIELD_COUNT] = { [WHEEL_SPEED] = (float)ms / 100.0f };     /* the table says: two floats */
        uint8_t data[8];

        memcpy(data, data_f, sizeof(data));             /* the PC is little endian too, like the node */
        sim_can_inject(1, WHEEL_CHANNEL, data);
    }
}
