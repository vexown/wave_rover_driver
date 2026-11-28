/******************************************************************************
 * @file ups_battery.c
 * @brief Reads the battery of the Waveshare UPS Module 3S through its INA219.
 *        See ups_battery.h.
 ******************************************************************************/

/*******************************************************************************/
/*                                INCLUDES                                     */
/*******************************************************************************/
#include "ups_battery.h"

#include <stdlib.h>
#include "esp_log.h"
#include "driver/i2c_master.h"
#include "i2c_manager.h"

/*******************************************************************************/
/*                                  MACROS                                     */
/*******************************************************************************/
#define TAG "UPS_BATTERY"

/* [DS] and [SCH] are the references listed in ups_battery.h.
 * INA219 registers ([DS] 8.6.1, Table 2). All are 16 bit, sent most significant byte first ([DS] 8.5.5.2). */
#define INA219_REG_CONFIG           0x00
#define INA219_REG_SHUNT_VOLTAGE    0x01
#define INA219_REG_BUS_VOLTAGE      0x02

/* Configuration register ([DS] 8.6.2.1, Figure 19, Table 3):
 *  - BRNG (bit 13) = 0: bus voltage range 16 V. Calculated: a full 3S pack is 3 x 4.2 V = 12.6 V,
 *    which fits, and 16 V is the smaller of the two ranges.
 *  - PG (bits 12-11) = 11: shunt voltage range +-320 mV, the largest one ([DS] Table 4). Calculated:
 *    with the fitted 0.01 ohm shunt that is +-32 A, above the about 9.6 A of all four wheel motors at
 *    stall (4 x 2.4 A, motor rating from the robot's hardware list). With the original 0.1 ohm shunt
 *    even this range ended at 3.2 A.
 *  - BADC (bits 10-7) and SADC (bits 6-3) = 1111: average 128 samples, 68.10 ms per result
 *    ([DS] Table 5). Pragmatic choice: the longest averaging available, to smooth out the ripple
 *    of the motors' PWM. It costs nothing here, because the values are read only once per second.
 *    A short peak beyond the measuring range lowers the average without setting at_limit, so
 *    at_limit only catches currents that stay over the limit.
 *  - MODE (bits 2-0) = 111: shunt and bus voltage, continuous ([DS] Table 6).
 * The chip is set up once, when it first answers. If the UPS is powered off and on while this
 * board stays powered (only possible with USB connected), the chip goes back to its power-on
 * default 0x399F ([DS] Table 2): 32 V range, +-320 mV, 12-bit single samples, continuous. The
 * values stay correct, only the averaging is lost until the next reboot. */
#define INA219_CONFIG_BRNG_16V              (0x0U << 13)
#define INA219_CONFIG_PGA_320MV             (0x3U << 11)
#define INA219_CONFIG_BADC_128_SAMPLES      (0xFU << 7)
#define INA219_CONFIG_SADC_128_SAMPLES      (0xFU << 3)
#define INA219_CONFIG_MODE_SHUNT_BUS_CONT   (0x7U)
#define INA219_CONFIG   (INA219_CONFIG_BRNG_16V | INA219_CONFIG_PGA_320MV | INA219_CONFIG_BADC_128_SAMPLES | \
                         INA219_CONFIG_SADC_128_SAMPLES | INA219_CONFIG_MODE_SHUNT_BUS_CONT)

/* Shunt voltage register: two's complement, 10 uV per count. At PGA = /8 it stops at +-32000 (+-320 mV),
 * beyond that it keeps reading 32000 ([DS] 8.6.3.1, Table 7). */
#define INA219_SHUNT_LSB_UV         10
#define INA219_SHUNT_FULL_SCALE     32000
/* at_limit from 99 % of full scale. Pragmatic guess, not calculated: the averaged value reaches exactly
 * 32000 only if every one of the 128 samples was at the limit, so the threshold is set a little below. */
#define INA219_SHUNT_LIMIT          (INA219_SHUNT_FULL_SCALE * 99 / 100)

/* Bus voltage register: value in bits 15-3, 4 mV per count ([DS] 8.6.3.2, Figure 24). Bit 0 (OVF)
 * only concerns the current and power registers, which are not used here, so it is ignored. */
#define INA219_BUS_LSB_MV           4
#define INA219_BUS_SHIFT            3

/* I2C clock for this chip: 400 kHz. Chosen to match the OLED and IMU on the same bus; the INA219 allows up
 * to 2.56 MHz ([DS] 7.6). The extra cable to the UPS board adds capacitance to the whole bus; on the
 * robot 400 kHz still worked with it (2026-11-29: UPS readings, OLED and IMU all working). Not measured
 * on a scope. If transfers start to fail, for example with a longer cable, try 100 kHz
 * (I2C_MANAGER_DEFAULT_FREQ in i2c_manager.h for the whole bus). */
#define UPS_BATTERY_I2C_SPEED_HZ    400000

/* How long one probe, register read or write may take before it gives up: 50 ms. This includes waiting
 * for the bus while another task uses it (ESP-IDF v5.4 i2c_master.c takes the bus lock with the same
 * timeout). A chip that is not connected does not use it up: the missing acknowledge returns at once.
 * Calculated normal times: a register read at 400 kHz is about 5 bytes x 9 bits = 0.1 ms; the longest
 * wait for the bus is a full OLED refresh, 128 x 32 / 8 = 512 bytes x 9 bits at 400 kHz = about 12 ms.
 * The 50 ms itself is a pragmatic choice with margin above that: so it only runs out when the bus is
 * stuck, and then it costs the status task 50 ms of its 1 s period (the motors are driven by another
 * task). Anything from about 20 to 100 ms would do. */
#define UPS_BATTERY_I2C_TIMEOUT_MS  50

/*******************************************************************************/
/*                     STATIC FUNCTION DECLARATIONS                            */
/*******************************************************************************/
static esp_err_t ina219_write_reg(uint8_t reg, uint16_t value);
static esp_err_t ina219_read_reg(uint8_t reg, uint16_t *value);

/*******************************************************************************/
/*                             STATIC VARIABLES                                */
/*******************************************************************************/
/* The ESP32 is the I2C master; the INA219 is a slave ([DS] 8.5.5.2). In ESP-IDF's names,
 * "i2c_master_" is the driver for the ESP32's master role, and a "dev" handle is that driver's
 * handle for talking to one slave on the bus. */
static i2c_master_bus_handle_t i2c_bus = NULL;
static i2c_master_dev_handle_t ina219_dev = NULL;

/* The INA219 has answered and is set up. Cleared when a transfer fails, so that it is looked for
 * again with i2c_master_probe(), which (unlike a normal transfer) logs nothing when nobody answers. */
static bool ina219_ready = false;

/*******************************************************************************/
/*                     GLOBAL FUNCTION DEFINITIONS                             */
/*******************************************************************************/
esp_err_t ups_battery_init(void)
{
    esp_err_t err = i2c_manager_get_bus_handle(&i2c_bus);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to get I2C bus handle: %s", esp_err_to_name(err));
        return err;
    }

    i2c_device_config_t dev_cfg =
    {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = UPS_BATTERY_I2C_ADDR,
        .scl_speed_hz    = UPS_BATTERY_I2C_SPEED_HZ,
    };
    err = i2c_master_bus_add_device(i2c_bus, &dev_cfg, &ina219_dev);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to add INA219 to I2C bus: %s", esp_err_to_name(err));
        ina219_dev = NULL;
        return err;
    }

    return ESP_OK;
}

esp_err_t ups_battery_read(ups_battery_reading_t *reading)
{
    if (reading == NULL) return ESP_ERR_INVALID_ARG;
    if (ina219_dev == NULL) return ESP_ERR_INVALID_STATE;

    esp_err_t err = ESP_OK;

    if (!ina219_ready)
    {
        /* Returns ESP_ERR_NOT_FOUND when nobody answers at the address */
        err = i2c_master_probe(i2c_bus, UPS_BATTERY_I2C_ADDR, UPS_BATTERY_I2C_TIMEOUT_MS);
        if (err != ESP_OK) return err;

        err = ina219_write_reg(INA219_REG_CONFIG, INA219_CONFIG);
        if (err != ESP_OK)
        {
            ESP_LOGW(TAG, "INA219 found but setting it up failed: %s", esp_err_to_name(err));
            return err;
        }

        ina219_ready = true;
        ESP_LOGI(TAG, "INA219 found and set up, shunt %d mOhm", UPS_BATTERY_SHUNT_MILLIOHM);
    }

    uint16_t shunt_raw = 0;
    uint16_t bus_raw = 0;
    err = ina219_read_reg(INA219_REG_SHUNT_VOLTAGE, &shunt_raw);
    if (err == ESP_OK)
    {
        err = ina219_read_reg(INA219_REG_BUS_VOLTAGE, &bus_raw);
    }
    if (err != ESP_OK)
    {
        ESP_LOGW(TAG, "Reading INA219 failed: %s", esp_err_to_name(err));
        ina219_ready = false;
        return err;
    }

    /* The shunt register is signed (two's complement, [DS] 8.6.3.1).
     * Current = shunt voltage / shunt resistance (uV / mOhm = mA).
     *   - Cast shunt_raw (uint16_t) to int16_t to interpret the 16-bit reading as signed.
     *     Values <= INT16_MAX are unchanged (C17 6.3.1.3 p1; same representation in both
     *     types, C17 6.2.5 p9). Values > INT16_MAX are implementation-defined (C17 6.3.1.3 p3).
     *     GCC, the ESP-IDF compiler, defines them: "For conversion to a type of width N, the
     *     value is reduced modulo 2^N to be within range of the type; no signal is raised"
     *     (GCC 14.2.0 manual, 4.5 "Integers"). With N = 16 that gives the two's-complement
     *     value, e.g. 0x8300 = 33536 -> 33536 - 65536 = -32000 (-320 mV, [DS] 8.6.3.1).
     *   - Implicitly convert (sign-extend) to int32_t for the calculation below; the value
     *     is unchanged (C17 6.3.1.3 p1). int32_t makes the products below (up to
     *     32000 x 10 = 320000) work in at least 32 bits. Promotion to int alone would not
     *     guarantee that: C only requires int to reach 32767 (C17 5.2.4.2.1), even though
     *     int is 32 bits on the ESP32.
     * C17 = WG14 N2176 (C17 ballot draft); this file is built with -std=gnu17. */
    int32_t shunt_counts = (int16_t)shunt_raw;

    /* Current: the chip reports V(IN+) - V(IN-) ([DS] 7.5). IN- is on the battery side of R27 and IN+ on
     * the module side (see the wiring in ups_battery.h). While discharging, current flows out of the
     * battery from IN- to IN+, so IN- is the higher one and the reading is negative. The minus sign
     * turns that into the convention of this driver: positive = discharging.
     * Checked on the robot, 2026-11-29: "discharging" with the charger unplugged, "charging" with it
     * plugged in, so the board is wired as [SCH] shows. */
    int32_t current_ma = -shunt_counts * INA219_SHUNT_LSB_UV / UPS_BATTERY_SHUNT_MILLIOHM;

    /* Battery voltage: the bus voltage is measured at IN- ([DS] 8.5, 9.2.2), which is on the battery side
     * of R27, so the shunt's own drop is already not included and nothing needs to be added.
     * This is still not the cells' resting voltage. Under load it is lower by the cells' internal
     * resistance and by the parts between the cells and the measuring points: the protection switches
     * (U3/U4, U1/U2/U5/U6 in [SCH]) and the protection's current sense resistors (R20/R21 in [SCH]).
     * For judging the state of charge, a reading taken while the robot is idle is the one to trust. */
    int32_t voltage_mv = (int32_t)(bus_raw >> INA219_BUS_SHIFT) * INA219_BUS_LSB_MV;

    reading->voltage_mv = voltage_mv;
    reading->current_ma = current_ma;
    reading->power_mw   = (int32_t)((int64_t)voltage_mv * current_ma / 1000);   // Power leaving (or entering) the battery, shunt loss included
    reading->at_limit   = abs(shunt_counts) >= INA219_SHUNT_LIMIT;

    return ESP_OK;
}

/*******************************************************************************/
/*                     STATIC FUNCTION DEFINITIONS                             */
/*******************************************************************************/
static esp_err_t ina219_write_reg(uint8_t reg, uint16_t value)
{
    uint8_t buf[3] = { reg, (uint8_t)(value >> 8), (uint8_t)(value & 0xFF) };
    return i2c_master_transmit(ina219_dev, buf, sizeof(buf), UPS_BATTERY_I2C_TIMEOUT_MS);
}

static esp_err_t ina219_read_reg(uint8_t reg, uint16_t *value)
{
    uint8_t buf[2] = { 0 };
    esp_err_t err = i2c_master_transmit_receive(ina219_dev, &reg, 1, buf, sizeof(buf), UPS_BATTERY_I2C_TIMEOUT_MS);
    if (err == ESP_OK)
    {
        *value = (uint16_t)((buf[0] << 8) | buf[1]);
    }
    return err;
}
