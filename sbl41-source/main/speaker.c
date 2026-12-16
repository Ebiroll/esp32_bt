#include <inttypes.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_bt_api.h"
#include "esp_a2dp_api.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp32_btdm.h"

static const char *TAG = "sbl41";
static const char target[] = CONFIG_SBL_SPEAKER_NAME;
static EventGroupHandle_t events;
static esp_bd_addr_t peer;
static bool found;
enum { READY = 1, STOPPED = 2, CONNECTED = 4, DISCONNECTED = 8 };

static void snapshot(const char *phase)
{
    volatile const btdm_dev_t *r = BTDM_PTR;
    ESP_LOGI(TAG, "%s BTCNTL=%08" PRIx32 " BTVERSION=%08" PRIx32
             " BTINTCNTL=%08" PRIx32 " BTINTSTAT=%08" PRIx32,
             phase, r->BTCNTL, r->BTVERSION.val, r->BTINTCNTL, r->BTINTSTAT);
}

static bool matches(const uint8_t *name, size_t n)
{
    if (!name) return false;
    while (n && !name[n - 1]) --n;
    return n == sizeof(target) - 1 && n && !strncasecmp((const char *)name, target, n);
}

static bool selected(const uint8_t *addr)
{
    return found && !memcmp(addr, peer, sizeof(peer));
}

static void gap(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *p)
{
    switch (event) {
    case ESP_BT_GAP_DISC_RES_EVT:
        for (int i = 0; !found && i < p->disc_res.num_prop; ++i) {
            esp_bt_gap_dev_prop_t *prop = &p->disc_res.prop[i];
            uint8_t *name = NULL;
            uint8_t len = 0;
            if (prop->type == ESP_BT_GAP_DEV_PROP_EIR) {
                name = esp_bt_gap_resolve_eir_data(prop->val, ESP_BT_EIR_TYPE_CMPL_LOCAL_NAME, &len);
            } else if (prop->type == ESP_BT_GAP_DEV_PROP_BDNAME && prop->len > 0) {
                name = prop->val;
                len = prop->len;
            }
            if (matches(name, len)) {
                memcpy(peer, p->disc_res.bda, sizeof(peer));
                found = true;
                ESP_LOGI(TAG, "Found %s", target);
                ESP_ERROR_CHECK_WITHOUT_ABORT(esp_bt_gap_cancel_discovery());
            }
        }
        break;
    case ESP_BT_GAP_DISC_STATE_CHANGED_EVT:
        if (p->disc_st_chg.state == ESP_BT_GAP_DISCOVERY_STOPPED)
            xEventGroupSetBits(events, STOPPED);
        break;
    case ESP_BT_GAP_CFM_REQ_EVT:
        esp_bt_gap_ssp_confirm_reply(p->cfm_req.bda, selected(p->cfm_req.bda));
        break;
    case ESP_BT_GAP_PIN_REQ_EVT: {
        esp_bt_pin_code_t pin = {'0','0','0','0'};
        bool accept = selected(p->pin_req.bda) && !p->pin_req.min_16_digit;
        esp_bt_gap_pin_reply(p->pin_req.bda, accept, accept ? 4 : 0, pin);
        break;
    }
    case ESP_BT_GAP_AUTH_CMPL_EVT:
        ESP_LOGI(TAG, "Authentication status %d", p->auth_cmpl.stat);
        break;
    default: break;
    }
}

static int32_t silence(uint8_t *data, int32_t len)
{
    if (len <= 0) return 0;
    memset(data, 0, len);
    return len;
}

static void a2dp(esp_a2d_cb_event_t event, esp_a2d_cb_param_t *p)
{
    if (event == ESP_A2D_PROF_STATE_EVT && p->a2d_prof_stat.init_state == ESP_A2D_INIT_SUCCESS)
        xEventGroupSetBits(events, READY);
    if (event != ESP_A2D_CONNECTION_STATE_EVT || !selected(p->conn_stat.remote_bda))
        return;
    ESP_LOGI(TAG, "A2DP state %d", p->conn_stat.state);
    if (p->conn_stat.state == ESP_A2D_CONNECTION_STATE_CONNECTED)
        xEventGroupSetBits(events, CONNECTED);
    if (p->conn_stat.state == ESP_A2D_CONNECTION_STATE_DISCONNECTED)
        xEventGroupSetBits(events, DISCONNECTED);
}

void app_main(void)
{
    events = xEventGroupCreate();
    assert(events);
    ESP_ERROR_CHECK(nvs_flash_init());
    snapshot("before");
    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_BLE));
    esp_bt_controller_config_t cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&cfg));
    snapshot("initialized");
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT));
    snapshot("enabled");
    esp_bluedroid_config_t host = BT_BLUEDROID_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bluedroid_init_with_cfg(&host));
    ESP_ERROR_CHECK(esp_bluedroid_enable());
    ESP_ERROR_CHECK(esp_bt_gap_register_callback(gap));
    ESP_ERROR_CHECK(esp_bt_gap_set_device_name("T-Display Audio"));
    esp_bt_io_cap_t io = ESP_BT_IO_CAP_NONE;
    ESP_ERROR_CHECK(esp_bt_gap_set_security_param(ESP_BT_SP_IOCAP_MODE, &io, sizeof(io)));
    ESP_ERROR_CHECK(esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE));
    ESP_ERROR_CHECK(esp_a2d_register_callback(a2dp));
    ESP_ERROR_CHECK(esp_a2d_source_register_data_callback(silence));
    ESP_ERROR_CHECK(esp_a2d_source_init());
    if (!(xEventGroupWaitBits(events, READY, pdTRUE, pdFALSE, pdMS_TO_TICKS(10000)) & READY)) {
        ESP_LOGE(TAG, "A2DP startup timeout");
        return;
    }
    for (;;) {
        found = false;
        xEventGroupClearBits(events, STOPPED | CONNECTED | DISCONNECTED);
        ESP_LOGI(TAG, "Discovering %s", target);
        ESP_ERROR_CHECK(esp_bt_gap_start_discovery(ESP_BT_INQ_MODE_GENERAL_INQUIRY, 8, 0));
        if (!(xEventGroupWaitBits(events, STOPPED, pdTRUE, pdFALSE, pdMS_TO_TICKS(30000)) & STOPPED)) {
            snapshot("inquiry timeout");
            ESP_ERROR_CHECK_WITHOUT_ABORT(esp_bt_gap_cancel_discovery());
            return;
        }
        if (found) {
            ESP_ERROR_CHECK(esp_a2d_source_connect(peer));
            EventBits_t bits = xEventGroupWaitBits(events, CONNECTED | DISCONNECTED,
                                                   pdFALSE, pdFALSE, pdMS_TO_TICKS(25000));
            if (bits & CONNECTED) {
                ESP_LOGI(TAG, "A2DP connected to %s", target);
                snapshot("connected");
                xEventGroupWaitBits(events, DISCONNECTED, pdTRUE, pdFALSE, portMAX_DELAY);
            } else if (!(bits & DISCONNECTED)) {
                ESP_LOGE(TAG, "Connection timeout");
                esp_a2d_source_disconnect(peer);
                return;
            }
        } else {
            ESP_LOGI(TAG, "No matching speaker");
        }
        vTaskDelay(pdMS_TO_TICKS(3000));
    }
}
