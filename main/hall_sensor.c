#include "hall_sensor.h"

#include <string.h>
#include "esp_log.h"
#include "esp_check.h"
#include "esp_timer.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "sdkconfig.h"

static const char *TAG = "hall_sensor";

/* NVS namespace and keys for persisted thresholds */
#define NVS_NAMESPACE   "door_cfg"
#define NVS_KEY_FMT     "thresh_%d"   /* thresh_0, thresh_1 */

/* Internal per-door state */
typedef struct {
    adc_channel_t channel;
    uint16_t      threshold_mv;   /* current closed-detection threshold */
    bool          state;          /* last debounced state: true = closed */
    bool          pending_state;  /* candidate state being debounced */
    uint8_t       debounce_count; /* consecutive reads matching pending_state */
} door_state_t;

static door_state_t          s_doors[HALL_SENSOR_NUM_DOORS];
static adc_oneshot_unit_handle_t s_adc_handle;
static adc_cali_handle_t     s_cali_handle;
static bool                  s_cali_enabled;
static esp_timer_handle_t    s_poll_timer;
static hall_sensor_state_cb_t s_state_cb;

/* -------------------------------------------------------------------------
 * NVS helpers
 * ---------------------------------------------------------------------- */

static uint16_t load_threshold_nvs(int door_idx, uint16_t default_mv)
{
    char key[16];
    snprintf(key, sizeof(key), NVS_KEY_FMT, door_idx);

    nvs_handle_t nvs;
    uint16_t val = default_mv;

    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &nvs) == ESP_OK) {
        uint16_t stored;
        if (nvs_get_u16(nvs, key, &stored) == ESP_OK) {
            val = stored;
            ESP_LOGI(TAG, "Door %d threshold loaded from NVS: %u mV", door_idx + 1, val);
        } else {
            ESP_LOGI(TAG, "Door %d threshold: NVS not set, using default %u mV",
                     door_idx + 1, val);
        }
        nvs_close(nvs);
    }
    return val;
}

static void save_threshold_nvs(int door_idx, uint16_t mv)
{
    char key[16];
    snprintf(key, sizeof(key), NVS_KEY_FMT, door_idx);

    nvs_handle_t nvs;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs) == ESP_OK) {
        nvs_set_u16(nvs, key, mv);
        nvs_commit(nvs);
        nvs_close(nvs);
    } else {
        ESP_LOGW(TAG, "Could not open NVS to save door %d threshold", door_idx + 1);
    }
}

/* -------------------------------------------------------------------------
 * Polling timer callback — runs on esp_timer task
 * ---------------------------------------------------------------------- */

static void poll_callback(void *arg)
{
    for (int i = 0; i < HALL_SENSOR_NUM_DOORS; i++) {
        int raw;
        esp_err_t err = adc_oneshot_read(s_adc_handle, s_doors[i].channel, &raw);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "ADC read error door %d: %s", i + 1, esp_err_to_name(err));
            continue;
        }

        int mv = raw;
        if (s_cali_enabled) {
            adc_cali_raw_to_voltage(s_cali_handle, raw, &mv);
        }

        bool new_state = ((uint16_t)mv >= s_doors[i].threshold_mv);

        /* Debounce: candidate must be stable for DEBOUNCE_COUNT reads */
        if (new_state == s_doors[i].pending_state) {
            if (s_doors[i].debounce_count < CONFIG_DOOR_DEBOUNCE_COUNT) {
                s_doors[i].debounce_count++;
            }
        } else {
            s_doors[i].pending_state  = new_state;
            s_doors[i].debounce_count = 1;
        }

        if (s_doors[i].debounce_count >= CONFIG_DOOR_DEBOUNCE_COUNT &&
            new_state != s_doors[i].state) {
            s_doors[i].state = new_state;
            ESP_LOGI(TAG, "Door %d: %s  (sensor=%d mV, threshold=%u mV)",
                     i + 1, new_state ? "CLOSED" : "OPEN",
                     mv, s_doors[i].threshold_mv);
            if (s_state_cb) {
                s_state_cb((uint8_t)i, new_state);
            }
        }
    }
}

/* -------------------------------------------------------------------------
 * Public API
 * ---------------------------------------------------------------------- */

esp_err_t hall_sensor_init(void)
{
    /* Map Kconfig GPIO numbers to ADC channels */
    const int gpios[HALL_SENSOR_NUM_DOORS] = {
        CONFIG_DOOR1_SENSOR_GPIO,
        CONFIG_DOOR2_SENSOR_GPIO,
    };
    const uint16_t defaults[HALL_SENSOR_NUM_DOORS] = {
        CONFIG_DOOR1_THRESHOLD_MV,
        CONFIG_DOOR2_THRESHOLD_MV,
    };

    for (int i = 0; i < HALL_SENSOR_NUM_DOORS; i++) {
        adc_unit_t unit;
        adc_channel_t channel;
        ESP_RETURN_ON_ERROR(
            adc_oneshot_io_to_channel(gpios[i], &unit, &channel),
            TAG, "GPIO %d is not a valid ADC channel", gpios[i]);
        if (unit != ADC_UNIT_1) {
            ESP_LOGE(TAG,
                     "Door %d GPIO %d is on ADC2. "
                     "Use GPIO 0-6 (ADC1) to avoid conflicts with OpenThread.",
                     i + 1, gpios[i]);
            return ESP_ERR_INVALID_ARG;
        }
        s_doors[i].channel = channel;
    }

    /* Initialise ADC unit 1 */
    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id  = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_RETURN_ON_ERROR(adc_oneshot_new_unit(&unit_cfg, &s_adc_handle),
                        TAG, "adc_oneshot_new_unit failed");

    /* Configure each channel */
    adc_oneshot_chan_cfg_t chan_cfg = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten    = ADC_ATTEN_DB_12,   /* 0-3100 mV input range on 3.3 V */
    };
    for (int i = 0; i < HALL_SENSOR_NUM_DOORS; i++) {
        ESP_RETURN_ON_ERROR(
            adc_oneshot_config_channel(s_adc_handle, s_doors[i].channel, &chan_cfg),
            TAG, "adc_oneshot_config_channel door %d failed", i + 1);
    }

    /* Calibration — ESP32-C6 supports curve-fitting calibration */
    adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id  = ADC_UNIT_1,
        .atten    = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    esp_err_t cali_err = adc_cali_create_scheme_curve_fitting(&cali_cfg, &s_cali_handle);
    if (cali_err == ESP_OK) {
        s_cali_enabled = true;
        ESP_LOGI(TAG, "ADC calibration enabled (curve fitting)");
    } else {
        s_cali_enabled = false;
        ESP_LOGW(TAG, "ADC curve-fitting calibration unavailable (%s), raw counts will be used",
                 esp_err_to_name(cali_err));
    }

    /* Load persisted thresholds (falls back to Kconfig defaults) */
    for (int i = 0; i < HALL_SENSOR_NUM_DOORS; i++) {
        s_doors[i].threshold_mv  = load_threshold_nvs(i, defaults[i]);
        s_doors[i].state         = false; /* assume open until first stable read */
        s_doors[i].pending_state = false;
        s_doors[i].debounce_count = 0;
    }

    ESP_LOGI(TAG,
             "Hall sensors ready. "
             "Door1: GPIO%d ch%d thresh=%umV | Door2: GPIO%d ch%d thresh=%umV",
             gpios[0], (int)s_doors[0].channel, s_doors[0].threshold_mv,
             gpios[1], (int)s_doors[1].channel, s_doors[1].threshold_mv);
    return ESP_OK;
}

void hall_sensor_set_callback(hall_sensor_state_cb_t cb)
{
    s_state_cb = cb;
}

esp_err_t hall_sensor_start_polling(void)
{
    esp_timer_create_args_t args = {
        .callback = poll_callback,
        .arg      = NULL,
        .name     = "hall_poll",
    };
    ESP_RETURN_ON_ERROR(esp_timer_create(&args, &s_poll_timer),
                        TAG, "esp_timer_create failed");
    ESP_RETURN_ON_ERROR(
        esp_timer_start_periodic(s_poll_timer, (uint64_t)CONFIG_DOOR_POLL_MS * 1000),
        TAG, "esp_timer_start_periodic failed");
    ESP_LOGI(TAG, "ADC polling started: %d ms interval, debounce=%d reads (%d ms)",
             CONFIG_DOOR_POLL_MS, CONFIG_DOOR_DEBOUNCE_COUNT,
             CONFIG_DOOR_POLL_MS * CONFIG_DOOR_DEBOUNCE_COUNT);
    return ESP_OK;
}

esp_err_t hall_sensor_set_threshold(uint8_t door_idx, uint16_t mv)
{
    if (door_idx >= HALL_SENSOR_NUM_DOORS) return ESP_ERR_INVALID_ARG;
    if (mv > 3300) return ESP_ERR_INVALID_ARG;

    s_doors[door_idx].threshold_mv = mv;
    save_threshold_nvs(door_idx, mv);
    ESP_LOGI(TAG, "Door %d threshold updated to %u mV", door_idx + 1, mv);
    return ESP_OK;
}

uint16_t hall_sensor_get_threshold(uint8_t door_idx)
{
    if (door_idx >= HALL_SENSOR_NUM_DOORS) return 0;
    return s_doors[door_idx].threshold_mv;
}

esp_err_t hall_sensor_read_mv(uint8_t door_idx, int *mv_out)
{
    if (door_idx >= HALL_SENSOR_NUM_DOORS || !mv_out) return ESP_ERR_INVALID_ARG;

    int raw;
    ESP_RETURN_ON_ERROR(
        adc_oneshot_read(s_adc_handle, s_doors[door_idx].channel, &raw),
        TAG, "adc_oneshot_read door %d failed", door_idx + 1);

    if (s_cali_enabled) {
        return adc_cali_raw_to_voltage(s_cali_handle, raw, mv_out);
    }
    *mv_out = raw;
    return ESP_OK;
}

bool hall_sensor_get_state(uint8_t door_idx)
{
    if (door_idx >= HALL_SENSOR_NUM_DOORS) return false;
    return s_doors[door_idx].state;
}
