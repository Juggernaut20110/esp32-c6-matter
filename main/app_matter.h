#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Initialize the Matter node with two Contact Sensor endpoints (one per door)
 * and a custom vendor cluster on each endpoint for the threshold attribute.
 *
 * Also registers a door-state-change callback with hall_sensor so that ADC
 * state transitions are automatically reflected in the Matter data model.
 *
 * Must be called after hall_sensor_init() and before esp_matter::start().
 */
esp_err_t app_matter_init(void);

/**
 * Update the BooleanState attribute for one door endpoint.
 * Called from the hall_sensor state-change callback (non-Matter task context).
 * Thread-safe: acquires the chip stack lock before updating.
 *
 * @param door_idx  0 = door 1 (fridge), 1 = door 2 (freezer)
 * @param closed    true = door closed, false = door open
 */
void app_matter_update_door(uint8_t door_idx, bool closed);

/**
 * Write the current NVS threshold values back into the Matter threshold
 * attributes so that a Matter controller sees the correct values immediately
 * after the device starts.  Call once after esp_matter::start().
 */
void app_matter_sync_thresholds(void);

#ifdef __cplusplus
}
#endif
