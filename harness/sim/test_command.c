/*
 * Test of node commands and PWM in the simulator (run by "./node check", not an app). Node id 5. The commands:
 * channel 3 at 100 ms and 300 ms, channel 16 (not a command channel, dropped) at 200 ms. The expected log is in the
 * "node" tool (check_sim_command).
 */
#include <string.h>
#include "node_api.h"
#include "sim.h"

bool sim_command(uint32_t ms, struct node_command *cmd)
{
    if (ms == 100U || ms == 300U) {
        cmd->channel = 3;
        for (uint32_t i = 0; i < 8U; i++) {
            cmd->data[i] = (uint8_t)(ms / 100U + i);
        }
        return true;
    }
    if (ms == 200U) {
        cmd->channel = 16;
        return true;
    }
    return false;
}

void user_on_command(const struct node_command *cmd)
{
    node_log("command ch %u first %u last %u age %u", (unsigned)cmd->channel, (unsigned)cmd->data[0],
             (unsigned)cmd->data[7], (unsigned)node_command_age_ms(cmd->channel));
}

void user_setup(void)
{
    node_log("age before: ch3 %u ch15 %u ch16 %u", (unsigned)node_command_age_ms(3), (unsigned)node_command_age_ms(15),
             (unsigned)node_command_age_ms(16));
    /* One call at a time: the order in which a call's arguments are evaluated is not defined. */
    int sck = node_pwm_begin(PIN_SCK, 1000);
    int cs0 = node_pwm_begin(PIN_CS0, 1000);
    int mosi_other = node_pwm_begin(PIN_MOSI, 2000);
    int mosi = node_pwm_begin(PIN_MOSI, 1000);
    int cs2_slow = node_pwm_begin(PIN_CS2, 10);
    int cs2 = node_pwm_begin(PIN_CS2, 20000);
    int miso_fast = node_pwm_begin(PIN_MISO, 100001);

    node_log("pwm: sck %d cs0 %d mosi-other-hz %d mosi %d cs2-slow %d cs2 %d miso-fast %d", sck, cs0, mosi_other, mosi,
             cs2_slow, cs2, miso_fast);
    int again = node_pwm_begin(PIN_CS0, 1000);
    int other_timer = node_pwm_begin(PIN_CS1, 500);
    int gpio = node_pin_mode(PIN_CS0, NODE_OUTPUT);
    int spi = node_spi_begin(PIN_CS1, 100000, 0);
    int write_sck = node_pwm_write(PIN_SCK, 0.5f);

    node_log("pwm: again %d other-timer %d gpio %d spi %d write-sck %d", again, other_timer, gpio, spi, write_sck);
    int wrote = node_pwm_write(PIN_CS0, 2.0f);

    node_log("duty: %d %.2f", wrote, (double)sim_pwm_duty(PIN_CS0));
    node_pwm_write(PIN_CS0, -1.0f);
    node_log("duty low: %.2f", (double)sim_pwm_duty(PIN_CS0));
    node_pwm_write(PIN_CS0, 0.0f / 0.0f);
    node_log("duty nan: %.2f", (double)sim_pwm_duty(PIN_CS0));
    node_pwm_write(PIN_CS0, 0.25f);
    node_log("duty quarter: %.2f, cs1 %.2f, sck %.2f", (double)sim_pwm_duty(PIN_CS0), (double)sim_pwm_duty(PIN_CS1),
             (double)sim_pwm_duty(PIN_SCK));
}

void user_loop(void)
{
    uint32_t now = node_millis();

    if (now == 250U || now == 350U) {
        node_log("age at %u: ch3 %u ch4 %u", (unsigned)now, (unsigned)node_command_age_ms(3),
                 (unsigned)node_command_age_ms(4));
    }
}
