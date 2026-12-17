// Fixed-channel, non-connectable test beacon for the original M5Stack Grey.
#include <Arduino.h>
#include <BLEDevice.h>
#include <esp_gap_ble_api.h>

// Flags followed by manufacturer data. UUID matches the original example.
// Major 1, minor 37, nominal reference power -59 dBm (uncalibrated).
static uint8_t payload[] = {
    0x02, 0x01, 0x04, 0x1a, 0xff, 0x4c, 0x00, 0x02, 0x15,
    0x87, 0xb9, 0x9b, 0x2c, 0x90, 0xfd, 0x11, 0xe9,
    0xbc, 0x42, 0x52, 0x6a, 0xf7, 0x76, 0x4f, 0x64,
    0x00, 0x01, 0x00, 0x25, 0xc5
};
static_assert(sizeof(payload) == 30, "Unexpected iBeacon payload size");
static esp_ble_adv_params_t params = {};

static void gapEvent(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *result) {
    if (event == ESP_GAP_BLE_ADV_DATA_RAW_SET_COMPLETE_EVT) {
        auto status = result->adv_data_raw_cmpl.status;
        Serial.printf("Raw data complete status=%d\n", status);
        if (status == ESP_BT_STATUS_SUCCESS) {
            esp_err_t err = esp_ble_gap_start_advertising(&params);
            Serial.printf("Advertising request %s\n", esp_err_to_name(err));
        }
    } else if (event == ESP_GAP_BLE_ADV_START_COMPLETE_EVT) {
        Serial.printf("Advertising start complete status=%d (0 means success)\n",
                      result->adv_start_cmpl.status);
    }
}

void setup() {
    Serial.begin(115200);
    params.adv_int_min = params.adv_int_max = 160; // 100 ms plus BLE random delay
    params.adv_type = ADV_TYPE_NONCONN_IND;
    params.own_addr_type = BLE_ADDR_TYPE_PUBLIC;
    params.channel_map = ADV_CHNL_37;
    params.adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY;
    Serial.printf("M5 Grey beacon ch37 2402 MHz map=%02x interval=100 ms\n",
                  params.channel_map);
    BLEDevice::init("M5 Grey beacon");
    BLEDevice::setCustomGapHandler(gapEvent);
    esp_err_t err = esp_ble_gap_config_adv_data_raw(payload, sizeof(payload));
    Serial.printf("Payload request %s\n", esp_err_to_name(err));
}

void loop() {
    delay(1000);
}
