/*
 * 04_i2c_adc: read a brake pressure sensor through an ADS1115 I2C ADC.
 * The sensor gives 0.5 V = 0 bar to 4.5 V = 100 bar. The ADC sits at I2C address 0x48.
 * The node has no analog inputs. Wiring (J5: 1 3V3, 2 SDA, 3 SCL, 4 GND), ADS1115 powered from 3.3 V, ADDR to GND:
 *     sensor out --[10k]--+--[20k]-- GND        The ADC must never see more than 3.3 V, and the sensor
 *                         +-- AIN0              gives up to 4.5 V. The divider makes that 3.0 V.
 * Channel 0 "brake": pressure in bar and the sensor voltage in V.
 */
#include "node_api.h"

#define ADS_ADDR           0x48
#define ADS_REG_CONVERSION 0x00         /* pointer register values */
#define ADS_REG_CONFIG     0x01
/* Config 0xC383: OS=1 start one conversion | MUX=100 AIN0 vs GND | PGA=001 +-4.096 V | MODE=1 single shot |
 * DR=100 128 samples/s | comparator off (COMP_QUE=11). Conversion done when OS reads 1 in the config register. */
#define ADS_CONFIG_HI      0xC3
#define ADS_CONFIG_LO      0x83
#define ADS_VOLTS_PER_LSB  (4.096f / 32768.0f)   /* 16 bit signed, +-4.096 V full scale */
#define ADS_TIMEOUT_MS     20U          /* a conversion takes 7.8 ms */
#define DIVIDER_RATIO      (20.0f / (10.0f + 20.0f))
#define SENSOR_ZERO_V      0.5f
#define SENSOR_BAR_PER_V   (100.0f / 4.0f)

static const struct node_field brake_fields[] = {
    { "pressure", "bar", NODE_F32, 0 },
    { "voltage",  "V",   NODE_F32, 0 },
};

static bool ads_read_volts(float *volts)
{
    const uint8_t start[3] = { ADS_REG_CONFIG, ADS_CONFIG_HI, ADS_CONFIG_LO };
    uint8_t reg[2];
    uint32_t start_ms = node_millis();

    if (!node_i2c_write(ADS_ADDR, start, sizeof(start))) {
        return false;
    }
    do {                                /* wait until the ADC says it is done */
        node_sleep_ms(2);
        if (!node_i2c_read_regs(ADS_ADDR, ADS_REG_CONFIG, reg, 2) || node_millis() - start_ms > ADS_TIMEOUT_MS) {
            return false;
        }
    } while ((reg[0] & 0x80) == 0);
    if (!node_i2c_read_regs(ADS_ADDR, ADS_REG_CONVERSION, reg, 2)) {
        return false;
    }
    *volts = (int16_t)((reg[0] << 8) | reg[1]) * ADS_VOLTS_PER_LSB;    /* most significant byte first */
    return true;
}

void user_setup(void)
{
    node_channel(0, "brake", brake_fields, 2);
    node_i2c_begin(100000);
}

void user_loop(void)
{
    float adc_v;

    if (ads_read_volts(&adc_v)) {
        float sensor_v = adc_v / DIVIDER_RATIO;
        node_send(0, (sensor_v - SENSOR_ZERO_V) * SENSOR_BAR_PER_V, sensor_v);
    }
}
