/*
 * 02_button: a debounced push button on PIN_CS2.
 * Wire it between PIN_CS2 (J4 pin 9) and GND (J4 pin 10).
 *
 * The pull-up holds the pin high; pressing the button pulls it low. Contacts bounce for a few ms, so a new
 * level counts only after it stayed the same for DEBOUNCE_MS. Sends the state on every change and once a second.
 * Channel 0 "button": pressed = 1 or 0.
 */
#include "node_api.h"

#define BUTTON_PIN  PIN_CS2
#define DEBOUNCE_MS 20U
#define REPEAT_MS   1000U

static const struct node_field button_fields[] = {
    { "pressed", "", NODE_U8, 0 },
};

static bool raw_pressed;                /* what the pin says right now */
static bool pressed;                    /* the debounced state */
static uint32_t raw_changed_ms;
static uint32_t last_send_ms;

static bool read_button_pressed(void)
{
    return !node_pin_read(BUTTON_PIN);  /* low = pressed */
}

static void send_state(uint32_t now_ms)
{
    node_send(0, pressed ? 1 : 0);                  /* 1 pressed, 0 released */
    node_led(pressed);
    last_send_ms = now_ms;
}

void user_setup(void)
{
    node_channel(0, "button", button_fields, 1);
    node_pin_mode(BUTTON_PIN, NODE_INPUT_PULLUP);
}

void user_loop(void)
{
    uint32_t now_ms = node_millis();
    bool now_pressed = read_button_pressed();

    if (now_pressed != raw_pressed) {
        raw_pressed = now_pressed;
        raw_changed_ms = now_ms;        /* it moved: start timing again */
    }
    if (raw_pressed != pressed && now_ms - raw_changed_ms >= DEBOUNCE_MS) {
        pressed = raw_pressed;
        send_state(now_ms);
        node_log("button %s", pressed ? "pressed" : "released");
    } else if (now_ms - last_send_ms >= REPEAT_MS) {
        send_state(now_ms);
    }
}
