#include <stdatomic.h>
#include "speaker.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_bt_api.h"
#include "esp_gap_ble_api.h"
#include "esp_a2dp_api.h"
#include "esp_a2dp_legacy_api.h"
#include "esp_check.h"

#define NAME "Grey Lab Speaker"
#define TAG "speaker"
#define CHECK(fn) ESP_RETURN_ON_ERROR(fn, TAG, #fn)
static atomic_uint bytes;
static esp_ble_adv_params_t params = {
    .adv_int_min = 160, .adv_int_max = 160,
    .adv_type = ADV_TYPE_NONCONN_IND,
    .own_addr_type = BLE_ADDR_TYPE_PUBLIC,
    .channel_map = ADV_CHNL_37,
    .adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
};
// Flags (dual-mode), Complete Local Name. Classic SDP exposes Audio Sink.
static uint8_t ad[] = "\x02\x01\x02\x11\x09" NAME;
_Static_assert(sizeof(ad)-1 == 21, "update name length");

static void ble(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *p)
{
    if (event == ESP_GAP_BLE_ADV_DATA_RAW_SET_COMPLETE_EVT) {
        if (p->adv_data_raw_cmpl.status != ESP_BT_STATUS_SUCCESS) {
            ESP_LOGE(TAG, "advertising data rejected");
            return;
        }
        ESP_ERROR_CHECK_WITHOUT_ABORT(esp_ble_gap_start_advertising(&params));
    } else if (event == ESP_GAP_BLE_ADV_START_COMPLETE_EVT) {
        ESP_LOGI(TAG, "BLE ch37 start status=%d", p->adv_start_cmpl.status);
    }
}

static void gap(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *p)
{
    if (event == ESP_BT_GAP_AUTH_CMPL_EVT)
        ESP_LOGI(TAG, "authentication status=%d", p->auth_cmpl.stat);
}

static void pcm(const uint8_t *data, uint32_t len)
{
    (void)data;
    atomic_fetch_add_explicit(&bytes, len, memory_order_relaxed);
}

uint32_t esperanto_speaker_pcm_bytes(void)
{
    return atomic_load_explicit(&bytes, memory_order_relaxed);
}

static void a2dp(esp_a2d_cb_event_t event, esp_a2d_cb_param_t *p)
{
    switch (event) {
    case ESP_A2D_PROF_STATE_EVT:
        if (p->a2d_prof_stat.init_state == ESP_A2D_INIT_SUCCESS) {
            esp_bt_cod_t cod = {.major = ESP_BT_COD_MAJOR_DEV_AV, .minor = 5,
                .service = ESP_BT_COD_SRVC_RENDERING | ESP_BT_COD_SRVC_AUDIO};
            ESP_ERROR_CHECK_WITHOUT_ABORT(esp_bt_gap_set_cod(cod, ESP_BT_SET_COD_ALL));
            ESP_ERROR_CHECK_WITHOUT_ABORT(esp_bt_gap_set_scan_mode(
                ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE));
            ESP_LOGI(TAG, "A2DP sink ready " NAME);
        }
        break;
    case ESP_A2D_CONNECTION_STATE_EVT:
        ESP_LOGI(TAG, "connection=%d", p->conn_stat.state);
        break;
    case ESP_A2D_AUDIO_CFG_EVT:
        ESP_LOGI(TAG, "codec=%d", p->audio_cfg.mcc.type);
        break;
    case ESP_A2D_AUDIO_STATE_EVT:
        ESP_LOGI(TAG, "audio=%d", p->audio_stat.state);
        break;
    default: break;
    }
}

esp_err_t esperanto_speaker_start(void)
{
    esp_bt_controller_config_t cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    CHECK(esp_bt_controller_init(&cfg));
    CHECK(esp_bt_controller_enable(ESP_BT_MODE_BTDM));
    CHECK(esp_bluedroid_init());
    CHECK(esp_bluedroid_enable());
    CHECK(esp_bt_gap_register_callback(gap));
    CHECK(esp_bt_gap_set_device_name(NAME));
    esp_bt_io_cap_t io = ESP_BT_IO_CAP_NONE;
    CHECK(esp_bt_gap_set_security_param(ESP_BT_SP_IOCAP_MODE, &io, sizeof(io)));
    CHECK(esp_a2d_register_callback(a2dp));
    CHECK(esp_a2d_sink_register_data_callback(pcm));
    CHECK(esp_a2d_sink_init());
    CHECK(esp_ble_gap_register_callback(ble));
    ESP_LOG_BUFFER_HEX(TAG, ad, sizeof(ad)-1);
    CHECK(esp_ble_gap_config_adv_data_raw(ad, sizeof(ad)-1));
    return ESP_OK;
}
