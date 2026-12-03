/*
 * 07_spi_thermocouple: read a MAX31855 thermocouple chip over SPI four times a second.
 * Wiring on J4: SCK to SCK, MISO to SO, PIN_CS2 to CS (the chip only talks, so MOSI stays free).
 * This is your own driver: the chip's protocol, written in the app with node_spi_* calls. The firmware knows no chips.
 * Channel 0 "thermo": the thermocouple temperature and the chip (cold junction) temperature in deg C. The chip counts
 * in steps of 0.25 and 0.0625 deg C, so 16-bit integers with exactly that scale send them without losing anything.
 */
#include "node_api.h"

#define CHIP_CS      PIN_CS2
static const struct node_field thermo_fields[] = {
    { "probe", "deg C", NODE_I16, 0.25f },
    { "chip",  "deg C", NODE_I16, 0.0625f },
};

#define FAULT_BIT    (1UL << 16)        /* the chip reports a problem; bits 2..0 say which */

/* One 32-bit word, most significant byte first: [31:18] thermocouple in 0.25 C, [15:4] chip in 0.0625 C. */
static bool read_chip(float *probe_c, float *chip_c)
{
    static bool was_fault;
    uint8_t raw[4];

    if (!node_spi_transfer(CHIP_CS, NULL, raw, sizeof(raw))) {
        return false;
    }
    uint32_t word = ((uint32_t)raw[0] << 24) | ((uint32_t)raw[1] << 16) | ((uint32_t)raw[2] << 8) | raw[3];

    if (word & FAULT_BIT) {
        if (!was_fault) {               /* say it once when it starts, not four times a second */
            node_log("thermocouple fault: %s%s%s", (word & 1U) ? "open wire " : "", (word & 2U) ? "short to GND " : "",
                     (word & 4U) ? "short to VCC" : "");
        }
        was_fault = true;
        return false;
    }
    was_fault = false;
    int32_t probe = (int32_t)(word >> 18);              /* 14 bits, two's complement */
    int32_t chip = (int32_t)((word >> 4) & 0xFFFU);     /* 12 bits, two's complement */

    probe = (probe >= 0x2000) ? probe - 0x4000 : probe;
    chip = (chip >= 0x800) ? chip - 0x1000 : chip;
    *probe_c = (float)probe * 0.25f;
    *chip_c = (float)chip * 0.0625f;
    return true;
}

void user_setup(void)
{
    node_channel(0, "thermo", thermo_fields, 2);
    node_spi_begin(CHIP_CS, 1000000, 0);        /* mode 0: the chip needs a clock below 5 MHz */
}

void user_loop(void)
{
    float probe_c, chip_c;

    if (read_chip(&probe_c, &chip_c)) {
        node_send(0, probe_c, chip_c);
        node_log("probe %.2f C, chip %.2f C", probe_c, chip_c);
    }
}
