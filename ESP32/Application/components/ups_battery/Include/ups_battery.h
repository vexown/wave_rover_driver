/******************************************************************************
 * @file ups_battery.h
 * @brief Reads the battery of the Waveshare UPS Module 3S through its INA219.
 *
 * The UPS module powers everything on the robot except the arm: this board,
 * the motor controller and, through the external H-bridges, the wheel motors.
 * Its INA219 sits across a shunt (R27 on the UPS board) between the battery and
 * the rest of the module, so it measures the battery itself: its voltage, and
 * its current in both directions (discharging and charging).
 * Wiring in [SCH] (read from the schematic, checked 2026-11-22):
 *   cells (+) -> protection switches U3/U4, U1/U2/U5/U6 -> IN- | R27 | IN+ -> EB+ -> rest of the module
 * So IN- is on the battery side and IN+ on the module side.
 *
 * What the INA219 is: a small current and voltage monitor chip from TI with an
 * I2C interface ([DS] 1, 3, 8.1). Current is measured with a shunt: a resistor
 * of very low, known value in series with the current path. The chip measures
 * the small voltage across it, and Ohm's law gives the current:
 * I = V_shunt / R_shunt. It also measures the voltage of the line itself
 * against ground (the "bus voltage"). Both are converted by its ADC and read
 * as registers over I2C. The chip can also work out current and power itself
 * after a calibration value is written; this driver does not use that and
 * calculates them from the two voltages and the shunt value instead
 * ([DS] 8.5.3), so the shunt value is a single define.
 *
 * The UPS's I2C header (GND, SCL, SDA only) is connected to this board's I2C
 * bus, which it shares with the OLED and the IMU. The UPS's solder jumper J1
 * must be on 3V3, not 5V.
 *
 * References (section, table and figure numbers refer to these exact revisions):
 *  [DS]  TI INA219 datasheet, SBOS448G, revised December 2015
 *  [SCH] Waveshare "UPS Module 3S" schematic, dated 2023/1/12
 *        (wave_rover_hardware repo: Schematics/Waveshare_UPS_Module_3S/Waveshare_UPS_Module_3S.pdf)
 ******************************************************************************/
#ifndef UPS_BATTERY_H
#define UPS_BATTERY_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/*******************************************************************************/
/*                                  MACROS                                     */
/*******************************************************************************/
/* [SCH]: A1 to GND, A0 to 3V3, the same net as the chip's VS supply. In [DS] 8.5.5.1, Table 1 that is
 * 1000001 = 0x41, which matches the "0x41" label next to the chip in [SCH]. */
#define UPS_BATTERY_I2C_ADDR        0x41

/* Value of the shunt R27 on the UPS board, in milliohms. [SCH] gives R27 as 0.1 ohm, 1 %, 2512. On the
 * robot's board it was replaced by an Isabellenhuette SMS-R010-1.0, 0.01 ohm, 2512 (part number from the
 * order; the user soldered it in, 2026-11-29), because the motors draw more than 0.1 ohm can measure.
 * The INA219 reads at most 320 mV across the shunt ([DS] 7.5, PGA = /8), so the largest current it
 * can measure is 320 mV / shunt: 3.2 A with 100 mOhm, 32 A with 10 mOhm. Resolution, calculated:
 * 10 uV per count / 10 mOhm = 1 mA.
 * Change this when the shunt is replaced. */
#define UPS_BATTERY_SHUNT_MILLIOHM  10

/*******************************************************************************/
/*                                DATA TYPES                                   */
/*******************************************************************************/
typedef struct
{
    int32_t voltage_mv;     // Battery voltage, on the battery side of the shunt. Lower under load than at rest
    int32_t current_ma;     // Battery current: positive = discharging, negative = charging
    int32_t power_mw;       // voltage x current, same sign as the current
    bool    at_limit;       // The current is at the end of the measuring range: the real one is at least this big
} ups_battery_reading_t;

/*******************************************************************************/
/*                     GLOBAL FUNCTION DECLARATIONS                            */
/*******************************************************************************/

/**
 * @brief Register the UPS's INA219 on the I2C bus.
 *
 * Does not talk to the chip: the UPS may not be connected or powered yet.
 * ups_battery_read() sets the chip up when it first answers.
 * Call after i2c_manager_init().
 *
 * @return ESP_OK, or the error from getting the bus handle or adding the device.
 */
esp_err_t ups_battery_init(void);

/**
 * @brief Read the battery voltage and current.
 *
 * The values are averages over the INA219's last 68 ms of samples. Takes a few
 * milliseconds of I2C traffic; meant to be called about once per second.
 * Not thread-safe: call it from one task only.
 *
 * @param reading Filled in on success.
 * @return
 *     - ESP_OK on success
 *     - ESP_ERR_INVALID_ARG if reading is NULL
 *     - ESP_ERR_INVALID_STATE if ups_battery_init() has not succeeded
 *     - ESP_ERR_NOT_FOUND if the INA219 does not answer (not connected, or the UPS is off)
 *     - another error code if an I2C transfer failed
 */
esp_err_t ups_battery_read(ups_battery_reading_t *reading);

#ifdef __cplusplus
}
#endif

#endif /* UPS_BATTERY_H */
