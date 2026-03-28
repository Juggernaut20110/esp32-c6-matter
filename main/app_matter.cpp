#include "app_matter.h"
#include "hall_sensor.h"

#include <esp_log.h>
#include <esp_matter.h>
#include <esp_matter_endpoint.h>
#include <esp_matter_cluster.h>
#include <esp_matter_attribute.h>
#include <esp_matter_core.h>          /* esp_matter::lock namespace */

/* Chip shell for debug commands */
#include <lib/shell/Engine.h>
#include <lib/shell/streamer.h>

using namespace esp_matter;
using namespace esp_matter::endpoint;
using namespace esp_matter::cluster;
using namespace esp_matter::attribute;

static const char *TAG = "app_matter";

/* -------------------------------------------------------------------------
 * Vendor-specific cluster for per-door threshold configuration.
 *
 * Cluster 0xFC00 (vendor-specific range 0xFC00-0xFFFE per Matter spec).
 * Attribute 0x0000: threshold_mv — uint16, writable, range 0-3300 mV.
 *
 * Home Assistant can read/write this attribute via:
 *   Developer Tools → Services → matter.write_attribute
 *     endpoint_id: 1 (or 2)
 *     cluster_id:  0xFC00
 *     attribute_id: 0x0000
 *     value: <millivolts>
 * ---------------------------------------------------------------------- */
#define DOOR_THRESHOLD_CLUSTER_ID  0xFC00UL
#define THRESHOLD_MV_ATTR_ID       0x0000UL

/* BooleanState cluster and attribute IDs (Matter spec) */
#define BOOLEAN_STATE_CLUSTER_ID   0x00000045UL
#define STATE_VALUE_ATTR_ID        0x00000000UL

/* Endpoint IDs assigned by esp-matter at runtime */
static uint16_t s_ep_ids[HALL_SENSOR_NUM_DOORS] = {0, 0};

/* -------------------------------------------------------------------------
 * Attribute update callback
 * Called by esp-matter before (PRE) and after (POST) an attribute write.
 * ---------------------------------------------------------------------- */
static esp_err_t attribute_update_cb(attribute::callback_type_t type,
                                      uint16_t endpoint_id,
                                      uint32_t cluster_id,
                                      uint32_t attribute_id,
                                      esp_matter_attr_val_t *val,
                                      void *priv_data)
{
    if (cluster_id != DOOR_THRESHOLD_CLUSTER_ID || attribute_id != THRESHOLD_MV_ATTR_ID) {
        return ESP_OK;
    }

    if (type == PRE_UPDATE) {
        /* Validate before accepting the write */
        if (val->type != ESP_MATTER_VAL_TYPE_UINT16) {
            return ESP_ERR_INVALID_ARG;
        }
        if (val->val.u16 > 3300) {
            ESP_LOGW(TAG, "Rejected threshold write: %u mV is out of range (0-3300)",
                     val->val.u16);
            return ESP_ERR_INVALID_ARG;
        }
    } else if (type == POST_UPDATE) {
        /* Identify which door this endpoint belongs to */
        int door_idx = -1;
        for (int i = 0; i < HALL_SENSOR_NUM_DOORS; i++) {
            if (endpoint_id == s_ep_ids[i]) {
                door_idx = i;
                break;
            }
        }
        if (door_idx >= 0) {
            /* Persist to NVS and update in-memory threshold */
            hall_sensor_set_threshold((uint8_t)door_idx, val->val.u16);
            ESP_LOGI(TAG, "Door %d threshold updated to %u mV via Matter",
                     door_idx + 1, val->val.u16);
        }
    }
    return ESP_OK;
}

/* -------------------------------------------------------------------------
 * Door state change callback (registered with hall_sensor)
 * Runs on the esp_timer task — must acquire chip stack lock before calling
 * into the Matter data model.
 * ---------------------------------------------------------------------- */
static void door_state_change_cb(uint8_t door_idx, bool closed)
{
    app_matter_update_door(door_idx, closed);
}

/* -------------------------------------------------------------------------
 * Chip shell commands  ("door" top-level command with sub-commands)
 * ---------------------------------------------------------------------- */
using chip::Shell::streamer_get;
using chip::Shell::streamer_printf;

static CHIP_ERROR cmd_sensor_read(int argc, char **argv)
{
    for (int i = 0; i < HALL_SENSOR_NUM_DOORS; i++) {
        int mv;
        if (hall_sensor_read_mv((uint8_t)i, &mv) == ESP_OK) {
            streamer_printf(streamer_get(), "Door %d: %d mV\r\n", i + 1, mv);
        } else {
            streamer_printf(streamer_get(), "Door %d: read error\r\n", i + 1);
        }
    }
    return CHIP_NO_ERROR;
}

static CHIP_ERROR cmd_door_status(int argc, char **argv)
{
    for (int i = 0; i < HALL_SENSOR_NUM_DOORS; i++) {
        bool closed    = hall_sensor_get_state((uint8_t)i);
        uint16_t thresh = hall_sensor_get_threshold((uint8_t)i);
        streamer_printf(streamer_get(),
                        "Door %d (%s): %s  threshold=%u mV\r\n",
                        i + 1,
                        i == 0 ? "fridge" : "freezer",
                        closed ? "CLOSED" : "OPEN",
                        thresh);
    }
    return CHIP_NO_ERROR;
}

static CHIP_ERROR cmd_threshold(int argc, char **argv)
{
    if (argc < 2) goto usage;

    if (strcmp(argv[0], "get") == 0) {
        int d = atoi(argv[1]) - 1;
        if (d < 0 || d >= HALL_SENSOR_NUM_DOORS) goto bad_door;
        streamer_printf(streamer_get(), "Door %d threshold: %u mV\r\n",
                        d + 1, hall_sensor_get_threshold((uint8_t)d));
        return CHIP_NO_ERROR;
    }

    if (strcmp(argv[0], "set") == 0 && argc >= 3) {
        int d  = atoi(argv[1]) - 1;
        int mv = atoi(argv[2]);
        if (d < 0 || d >= HALL_SENSOR_NUM_DOORS) goto bad_door;
        if (mv < 0 || mv > 3300) {
            streamer_printf(streamer_get(), "Error: threshold must be 0-3300 mV\r\n");
            return CHIP_NO_ERROR;
        }
        hall_sensor_set_threshold((uint8_t)d, (uint16_t)mv);
        /* Mirror to Matter attribute so HA sees the new value */
        esp_matter_attr_val_t val = esp_matter_uint16((uint16_t)mv);
        if (esp_matter::lock::chip_stack_lock(5000) == ESP_OK) {
            attribute::update(s_ep_ids[d], DOOR_THRESHOLD_CLUSTER_ID,
                              THRESHOLD_MV_ATTR_ID, &val);
            esp_matter::lock::chip_stack_unlock();
        }
        streamer_printf(streamer_get(), "Door %d threshold set to %d mV\r\n",
                        d + 1, mv);
        return CHIP_NO_ERROR;
    }

usage:
    streamer_printf(streamer_get(),
        "Usage:\r\n"
        "  door threshold get <1|2>\r\n"
        "  door threshold set <1|2> <mV>\r\n");
    return CHIP_NO_ERROR;
bad_door:
    streamer_printf(streamer_get(), "Error: door number must be 1 or 2\r\n");
    return CHIP_NO_ERROR;
}

static CHIP_ERROR cmd_door_dispatch(int argc, char **argv)
{
    if (argc == 0) goto usage;

    if (strcmp(argv[0], "status")    == 0) return cmd_door_status(argc - 1, argv + 1);
    if (strcmp(argv[0], "sensor")    == 0) return cmd_sensor_read(argc - 1, argv + 1);
    if (strcmp(argv[0], "threshold") == 0) return cmd_threshold(argc - 1, argv + 1);

    streamer_printf(streamer_get(), "Unknown sub-command: %s\r\n", argv[0]);
usage:
    streamer_printf(streamer_get(),
        "door <sub-command>\r\n"
        "  status                      - Show state of both doors\r\n"
        "  sensor                      - Read raw ADC mV values\r\n"
        "  threshold get <1|2>         - Show threshold for door 1 or 2\r\n"
        "  threshold set <1|2> <mV>    - Set + persist threshold (0-3300 mV)\r\n");
    return CHIP_NO_ERROR;
}

static void register_shell_commands(void)
{
    static const chip::Shell::shell_command_t s_cmds[] = {
        { cmd_door_dispatch, "door",
          "Door sensor commands: door <status|sensor|threshold>" },
    };
    chip::Shell::Engine::Root().RegisterCommands(s_cmds, 1);
}

/* -------------------------------------------------------------------------
 * Public API
 * ---------------------------------------------------------------------- */

esp_err_t app_matter_init(void)
{
    /* Create the Matter node */
    node::config_t node_cfg;
    node_t *node = node::create(&node_cfg, attribute_update_cb, NULL);
    if (!node) {
        ESP_LOGE(TAG, "Failed to create Matter node");
        return ESP_FAIL;
    }

    /* Door labels shown in the Matter commissioner / HA UI */
    static const char *door_labels[] = { "Fridge", "Freezer" };

    for (int i = 0; i < HALL_SENSOR_NUM_DOORS; i++) {
        /* --- Contact Sensor endpoint --- */
        contact_sensor::config_t cs_cfg;
        cs_cfg.boolean_state.state_value = false; /* initial: door open */
        endpoint_t *ep = contact_sensor::create(node, &cs_cfg,
                                                 ENDPOINT_FLAG_NONE, NULL);
        if (!ep) {
            ESP_LOGE(TAG, "Failed to create contact sensor endpoint for door %d", i + 1);
            return ESP_FAIL;
        }
        s_ep_ids[i] = endpoint::get_id(ep);
        ESP_LOGI(TAG, "%s door → Matter endpoint %u", door_labels[i], s_ep_ids[i]);

        /* --- Custom threshold cluster --- */
        cluster_t *thr_cluster = cluster::create(ep, DOOR_THRESHOLD_CLUSTER_ID,
                                                   CLUSTER_FLAG_SERVER);
        if (!thr_cluster) {
            ESP_LOGE(TAG, "Failed to create threshold cluster for door %d", i + 1);
            return ESP_FAIL;
        }

        uint16_t default_thresh = hall_sensor_get_threshold((uint8_t)i);
        attribute_t *thr_attr = attribute::create(
            thr_cluster,
            THRESHOLD_MV_ATTR_ID,
            ATTRIBUTE_FLAG_WRITABLE,           /* HA can write this */
            esp_matter_uint16(default_thresh));
        if (!thr_attr) {
            ESP_LOGE(TAG, "Failed to create threshold attribute for door %d", i + 1);
            return ESP_FAIL;
        }
    }

    /* Register hall_sensor state-change callback */
    hall_sensor_set_callback(door_state_change_cb);

    /* Register chip shell "door" command */
    register_shell_commands();

    return ESP_OK;
}

void app_matter_update_door(uint8_t door_idx, bool closed)
{
    if (door_idx >= HALL_SENSOR_NUM_DOORS) return;

    esp_matter_attr_val_t val = esp_matter_bool(closed);

    /* Called from esp_timer task — acquire chip stack lock for thread safety */
    if (esp_matter::lock::chip_stack_lock(5000) == ESP_OK) {
        esp_err_t err = attribute::update(
            s_ep_ids[door_idx],
            BOOLEAN_STATE_CLUSTER_ID,
            STATE_VALUE_ATTR_ID,
            &val);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "attribute::update door %d failed: %s",
                     door_idx + 1, esp_err_to_name(err));
        }
        esp_matter::lock::chip_stack_unlock();
    } else {
        ESP_LOGW(TAG, "Could not acquire chip stack lock for door %d update",
                 door_idx + 1);
    }
}

void app_matter_sync_thresholds(void)
{
    if (esp_matter::lock::chip_stack_lock(5000) != ESP_OK) {
        ESP_LOGW(TAG, "Could not acquire chip stack lock for threshold sync");
        return;
    }
    for (int i = 0; i < HALL_SENSOR_NUM_DOORS; i++) {
        uint16_t thresh = hall_sensor_get_threshold((uint8_t)i);
        esp_matter_attr_val_t val = esp_matter_uint16(thresh);
        attribute::update(s_ep_ids[i], DOOR_THRESHOLD_CLUSTER_ID,
                          THRESHOLD_MV_ATTR_ID, &val);
        ESP_LOGI(TAG, "Synced door %d threshold → Matter: %u mV", i + 1, thresh);
    }
    esp_matter::lock::chip_stack_unlock();
}
