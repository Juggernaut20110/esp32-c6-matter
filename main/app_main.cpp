#include "app_matter.h"
#include "hall_sensor.h"

#include <esp_log.h>
#include <esp_err.h>
#include <nvs_flash.h>
#include <esp_event.h>
#include <esp_netif.h>
#include <esp_matter.h>
#include <platform/ESP32/OpenthreadLauncher.h>
#include <setup_payload/OnboardingCodesUtil.h>

static const char *TAG = "app_main";

static void matter_event_cb(const chip::DeviceLayer::ChipDeviceEvent *event, intptr_t)
{
    if (event->Type == chip::DeviceLayer::DeviceEventType::kServerReady) {
        app_matter_sync_thresholds();
    }
}

/* -------------------------------------------------------------------------
 * app_main — boot sequence
 *
 * No Wi-Fi is initialised: this device operates purely over Thread (802.15.4).
 * BLE is brought up automatically by esp-matter for Matter commissioning and
 * shut down after the device joins a fabric.
 *
 * Boot order (order matters — see plan for rationale):
 *   1. NVS flash init
 *   2. Default event loop
 *   3. Hall effect sensor ADC init + load thresholds from NVS
 *   4. Matter node + Contact Sensor endpoints + custom threshold clusters
 *   5. Set OpenThread platform config (native radio, no border router)
 *   6. Start Matter (OpenThread FTD + BLE commissioning window)
 *   7. Start ADC polling timer
 *   8. Sync NVS thresholds into Matter attributes (deferred to kServerReady event)
 * ---------------------------------------------------------------------- */
extern "C" void app_main(void)
{
    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, " ESP32-C6 Matter Dual Door Sensor");
    ESP_LOGI(TAG, " Door 1: fridge  (GPIO %d)", CONFIG_DOOR1_SENSOR_GPIO);
    ESP_LOGI(TAG, " Door 2: freezer (GPIO %d)", CONFIG_DOOR2_SENSOR_GPIO);
    ESP_LOGI(TAG, "========================================");

    /* 1 — NVS: stores Wi-Fi credentials (unused here), Thread dataset,
     *          Matter fabric data, and per-door thresholds. */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS partition was full or version changed — erasing");
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /* 2 — Default event loop (used by BT, OT, Matter internals) */
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    /* 3 — ADC + hall effect sensor init; loads thresholds from NVS */
    ESP_ERROR_CHECK(hall_sensor_init());

    /* 4 — Matter node, two Contact Sensor endpoints, threshold clusters.
     *      Also registers the hall_sensor state-change callback and the
     *      "door" chip-shell command. */
    ESP_ERROR_CHECK(app_matter_init());

    /* 6 — Start Matter stack.
     *      This starts:
     *        - OpenThread FTD (Thread router capable, 802.15.4)
     *        - BLE advertising for Matter commissioning
     *      After commissioning the commissioner pushes the Thread dataset;
     *      the device joins the Thread mesh and BLE is released. */
    esp_openthread_platform_config_t ot_config = {
        .radio_config = {
            .radio_mode = RADIO_MODE_NATIVE,
        },
        .host_config = {
            .host_connection_mode = HOST_CONNECTION_MODE_NONE,
        },
        .port_config = {
            .storage_partition_name = "nvs",
            .netif_queue_size = 10,
            .task_queue_size = 10,
        },
    };
    ESP_ERROR_CHECK(set_openthread_platform_config(&ot_config));
    ESP_ERROR_CHECK(esp_matter::start(matter_event_cb));
    PrintOnboardingCodes(chip::RendezvousInformationFlag::kBLE);

    /* 7 — Threshold sync happens in matter_event_cb on kServerReady */

    /* 8 — Start periodic ADC polling (interval = CONFIG_DOOR_POLL_MS) */
    ESP_ERROR_CHECK(hall_sensor_start_polling());

    ESP_LOGI(TAG, "Initialisation complete.");
    ESP_LOGI(TAG, "Waiting for Matter commissioning via BLE...");
    ESP_LOGI(TAG, "Use the Matter QR code or manual pairing code to commission.");
    ESP_LOGI(TAG, "Chip shell available on USB serial — type 'door help' for commands.");
}
