/*
 * 08_pwm_command: a DC motor on a DRV8871 driver, driven by commands from the vehicle.
 * Wire the driver's IN1 to PIN_CS2 (J4 pin 9) and IN2 to PIN_CS1 (J4 pin 8). The node makes a 20 kHz PWM on them.
 * Command channel 0 carries one float, "speed", from -1 (full reverse) to 1 (full forward). Send it from the vehicle
 * ECU with its `cmd` service (see GUIDE.md, "Commands from the vehicle"). If no command comes for 500 ms, the motor
 * stops: a motor must never keep running because a radio link was lost. Channel 0 "motor" tells the vehicle the
 * speed that is applied and the age of the last command.
 *
 * DRV8871: IN1 PWM and IN2 low = forward. IN1 low and IN2 PWM = reverse. Both low = coast (the motor spins down
 * freely). Both high = brake. This app only uses the first three.
 */
#include "node_api.h"

#define IN1_PIN         PIN_CS2         /* PB8, timer LPTIM2 */
#define IN2_PIN         PIN_CS1         /* PB7, timer TIM1 */
#define PWM_HZ          20000U
#define CMD_CHANNEL     0U              /* the command channel the vehicle sends the speed on */
#define MOTOR_CHANNEL   0U              /* our own data channel: the speed we apply and the command age */
#define TIMEOUT_MS      500U            /* no command for this long: stop */
#define SEND_PERIOD_MS  100U

/* The layout of the command: one F32 field. The sender packs its 8 bytes the same way (a float, little endian). */
static const struct node_field speed_cmd[] = {
    { "speed", "", NODE_F32, 0 },
};

static const struct node_field motor_fields[] = {
    { "speed", "",   NODE_F32, 0 },     /* what the motor gets now, -1..1 */
    { "age",   "ms", NODE_U16, 0 },     /* time since the last command, 65535 = none yet or longer than that */
};

static float commanded;                 /* the last speed the vehicle asked for */
static float applied;                   /* what the pins do now */
static bool stopped_by_timeout;
static uint32_t last_send_ms;

/* Called once per command, in the same thread as user_loop(): plain variables are safe. */
void user_on_command(const struct node_command *cmd)
{
    if (cmd->channel == CMD_CHANNEL) {
        float s = (float)node_get(speed_cmd, 1, cmd->data, 0);

        if (!(s > -1.0f)) {             /* also NaN: a damaged command must not start the motor */
            s = (s < -1.0f) ? -1.0f : 0.0f;
        }
        commanded = (s > 1.0f) ? 1.0f : s;
    }
}

/* Forward: IN2 low, PWM on IN1. Reverse: the other way round. Zero: both low (coast). */
static void drive(float speed)
{
    if (speed > 0.0f) {
        node_pwm_write(IN2_PIN, 0.0f);          /* switch the other side off first: never both on */
        node_pwm_write(IN1_PIN, speed);
    } else {
        node_pwm_write(IN1_PIN, 0.0f);
        node_pwm_write(IN2_PIN, -speed);
    }
    applied = speed;
}

void user_setup(void)
{
    node_channel(MOTOR_CHANNEL, "motor", motor_fields, 2);
    node_pwm_begin(IN1_PIN, PWM_HZ);            /* both outputs start low: the motor is off */
    node_pwm_begin(IN2_PIN, PWM_HZ);
}

void user_loop(void)
{
    uint32_t age = node_command_age_ms(CMD_CHANNEL);        /* UINT32_MAX before the first command */
    bool alive = age <= TIMEOUT_MS;

    drive(alive ? commanded : 0.0f);                        /* the deadman: no commands, no motion */
    if (!alive && !stopped_by_timeout && commanded != 0.0f) {
        stopped_by_timeout = true;
        node_log("no command for %u ms: motor stopped", (unsigned)TIMEOUT_MS);
    } else if (alive) {
        stopped_by_timeout = false;
    }

    if (node_millis() - last_send_ms >= SEND_PERIOD_MS) {
        last_send_ms += SEND_PERIOD_MS;
        node_send(MOTOR_CHANNEL, applied, (age > 65535U) ? 65535.0 : (double)age);
    }
}
