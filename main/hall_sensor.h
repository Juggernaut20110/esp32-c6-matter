#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Number of independent door sensors */
#define HALL_SENSOR_NUM_DOORS 2

/**
 * Callback invoked (after debounce) when a door's open/closed state changes.
 *
 * @param door_idx  0 = door 1 (fridge), 1 = door 2 (freezer)
 * @param closed    true  = door closed (magnet detected, sensor >= threshold)
 *                  false = door open
 */
typedef void (*hall_sensor_state_cb_t)(uint8_t door_idx, bool closed);

/**
 * Initialize ADC unit 1, configure channels for both hall effect sensors,
 * enable curve-fitting calibration, and load persisted thresholds from NVS.
 *
 * GPIO pins are set via Kconfig (DOOR1_SENSOR_GPIO / DOOR2_SENSOR_GPIO).
 * Must be called before hall_sensor_set_callback() or hall_sensor_start_polling().
 */
esp_err_t hall_sensor_init(void);

/**
 * Register the state-change callback.
 * Call after hall_sensor_init() and before hall_sensor_start_polling().
 */
void hall_sensor_set_callback(hall_sensor_state_cb_t cb);

/**
 * Start the periodic ADC polling timer (interval = CONFIG_DOOR_POLL_MS).
 * The callback fires only when a state transition has been stable for
 * CONFIG_DOOR_DEBOUNCE_COUNT consecutive reads.
 */
esp_err_t hall_sensor_start_polling(void);

/**
 * Set the closed-detection threshold for one door and persist to NVS.
 *
 * @param door_idx  0 or 1
 * @param mv        Threshold in millivolts (0–3300).
 *                  Door is reported as closed when sensor reading >= mv.
 */
esp_err_t hall_sensor_set_threshold(uint8_t door_idx, uint16_t mv);

/**
 * Return the current in-memory threshold for a door (millivolts).
 */
uint16_t hall_sensor_get_threshold(uint8_t door_idx);

/**
 * Perform a single one-shot ADC read for the given door.
 * Returns the calibrated millivolt value (or raw count if calibration
 * is unavailable).
 *
 * @param door_idx  0 or 1
 * @param mv_out    Output: millivolt reading
 */
esp_err_t hall_sensor_read_mv(uint8_t door_idx, int *mv_out);

/**
 * Return the last debounced door state without re-sampling the ADC.
 *
 * @param door_idx  0 or 1
 * @return true = closed, false = open
 */
bool hall_sensor_get_state(uint8_t door_idx);

#ifdef __cplusplus
}
#endif
