#include "ble_beacon.h"
#include "hci.h"
#include "esp_check.h"

static const char *TAG = "beacon";
static QueueHandle_t replies;
static bool ready, active, lab_address;
typedef struct {
    uint16_t opcode;
    uint8_t status;
} completion_t;

static void available(void) {}

static int receive(uint8_t *p, uint16_t len)
{
    if (len >= 7 && p[0] == 4 && p[1] == HCI_COMPLETE_COMMAND_OPCODE && p[2] >= 4) {
        completion_t result = {p[4] | (p[5] << 8), p[6]};
        xQueueSend(replies, &result, 0);
    }
    return 0;
}

static esp_err_t command(uint16_t opcode, const uint8_t *params, uint8_t len)
{
    uint8_t packet[4 + 32] = {H4_TYPE_COMMAND, (uint8_t)opcode, opcode >> 8, len};
    if (len > 32) return ESP_ERR_INVALID_SIZE;
    if (len) memcpy(packet + 4, params, len);
    TickType_t start = xTaskGetTickCount();
    while (!esp_vhci_host_check_send_available()) {
        if (xTaskGetTickCount() - start >= pdMS_TO_TICKS(2000)) return ESP_ERR_TIMEOUT;
        vTaskDelay(1);
    }
    esp_vhci_host_send_packet(packet, 4 + len);
    completion_t result;
    if (!xQueueReceive(replies, &result, pdMS_TO_TICKS(2000))) {
        ready = false; // Late responses cannot safely be reused.
        return ESP_ERR_TIMEOUT;
    }
    if (result.opcode != opcode || result.status) {
        ESP_LOGE(TAG, "expected %04x received %04x status %02x", opcode,
                 result.opcode, result.status);
        return ESP_FAIL;
    }
    return ESP_OK;
}

esp_err_t beacon_init(void)
{
    if (replies || esp_bt_controller_get_status() != ESP_BT_CONTROLLER_STATUS_IDLE)
        return ESP_ERR_INVALID_STATE;
    static esp_vhci_host_callback_t callbacks = {available, receive};
    esp_bt_controller_config_t cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    replies = xQueueCreate(2, sizeof(completion_t));
    if (!replies) return ESP_ERR_NO_MEM;
    ESP_RETURN_ON_ERROR(esp_bt_controller_init(&cfg), TAG, "init");
    ESP_RETURN_ON_ERROR(esp_bt_controller_enable(ESP_BT_MODE_BLE), TAG, "enable");
    ESP_RETURN_ON_ERROR(esp_vhci_host_register_callback(&callbacks), TAG, "VHCI");
    ESP_RETURN_ON_ERROR(command(HCI_RESET, NULL, 0), TAG, "reset");
    ready = true;
    return ESP_OK;
}

esp_err_t beacon_set_lab_addr(void)
{
    // LE Set Random Address, static random D6:3A:7B:52:91:C4, HCI byte order.
    static const uint8_t addr[] = {0xc4, 0x91, 0x52, 0x7b, 0x3a, 0xd6};
    if (!ready || active) return ESP_ERR_INVALID_STATE;
    ESP_RETURN_ON_ERROR(command(0x2005, addr, sizeof(addr)), TAG, "lab address");
    lab_address = true;
    return ESP_OK;
}

esp_err_t beacon_stop(void)
{
    if (!ready) return ESP_ERR_INVALID_STATE;
    if (!active) return ESP_OK;
    uint8_t enable = 0;
    ESP_RETURN_ON_ERROR(command(HCI_BLE_WRITE_ADV_ENABLE, &enable, 1), TAG, "stop");
    active = false;
    return ESP_OK;
}

esp_err_t beacon_start(const uint8_t *data, size_t len, uint8_t map, uint16_t interval)
{
    if (!data || !len || len > 31 || !map || map > 7 ||
        interval < 160 || interval > 0x4000) return ESP_ERR_INVALID_ARG;
    ESP_RETURN_ON_ERROR(beacon_stop(), TAG, "disable before changing data");
    // Equal min/max, ADV_NONCONN_IND, public or lab address, no peer filter.
    uint8_t params[15] = {interval & 255, interval >> 8, interval & 255, interval >> 8,
                          3, lab_address, [13] = map};
    uint8_t ad[32] = {len};
    memcpy(ad + 1, data, len);
    uint8_t enable = 1;
    ESP_RETURN_ON_ERROR(command(HCI_BLE_WRITE_ADV_PARAMS, params, sizeof(params)), TAG, "params");
    ESP_RETURN_ON_ERROR(command(HCI_BLE_WRITE_ADV_DATA, ad, sizeof(ad)), TAG, "data");
    ESP_RETURN_ON_ERROR(command(HCI_BLE_WRITE_ADV_ENABLE, &enable, 1), TAG, "start");
    active = true;
    return ESP_OK;
}

esp_err_t beacon_send_raw_mhz(const uint8_t *ad, size_t len, unsigned mhz, uint16_t interval)
{
    switch (mhz) {
    case 2402: return beacon_start(ad, len, 1, interval);
    case 2426: return beacon_start(ad, len, 2, interval);
    case 2480: return beacon_start(ad, len, 4, interval);
    default: return ESP_ERR_NOT_SUPPORTED;
    }
}
