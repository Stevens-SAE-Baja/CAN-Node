/*
 * Simulator only: the vehicle sends speed commands, and a small motor model follows the PWM.
 *   0.5 s .. 2.0 s   speed ramps from 0 to 1, a command every 50 ms
 *   2.0 s .. 2.5 s   speed -0.5 (reverse)
 *   2.5 s on         no commands at all: the app stops the motor at 3.0 s (500 ms timeout)
 *   4.0 s .. 4.5 s   speed 0.3 again, then silence
 */
#include <string.h>
#include "sim.h"

bool sim_command(uint32_t ms, struct node_command *cmd)
{
    float speed;

    if (ms % 50U != 0U) {
        return false;                           /* one command every 50 ms, at most */
    }
    if (ms >= 500U && ms < 2000U) {
        speed = (float)(ms - 500U) / 1500.0f;
    } else if (ms >= 2000U && ms < 2500U) {
        speed = -0.5f;
    } else if (ms >= 4000U && ms < 4500U) {
        speed = 0.3f;
    } else {
        return false;
    }
    cmd->channel = 0;
    memcpy(cmd->data, &speed, sizeof(speed));   /* one F32 field, little endian */
    return true;
}

/* The motor: net duty (IN1 minus IN2) pulls its speed with a time constant of 200 ms. Printed twice a second. */
void sim_every_ms(uint32_t ms)
{
    static float rpm;
    float target = 3000.0f * (sim_pwm_duty(PIN_CS2) - sim_pwm_duty(PIN_CS1));

    rpm += (target - rpm) / 200.0f;
    if (ms % 500U == 0U) {
        node_log("motor model: IN1 %.2f, IN2 %.2f, %.0f rpm", (double)sim_pwm_duty(PIN_CS2),
                 (double)sim_pwm_duty(PIN_CS1), (double)rpm);
    }
}
