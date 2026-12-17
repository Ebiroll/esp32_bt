// Original ESP32 only. Read-only inspection of build-specific controller RAM.
#include <Arduino.h>
#include <BLEDevice.h>
#include <atomic>
#include <esp_gap_ble_api.h>

static esp_ble_adv_params_t params = {};
static uint8_t payload[31] = {2, 1, 4, 0, 9}; // Flags and Complete Local Name
static uint8_t length;
static std::atomic<int> state{0};
enum {
  LAB_IDLE,
  LAB_ACTIVE,
  LAB_BUSY,
  LAB_STOPPED,
  LAB_CONFIGURED,
  LAB_FAILED
};
static void gap(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *p) {
  switch (event) {
  case ESP_GAP_BLE_ADV_STOP_COMPLETE_EVT:
    state = p->adv_stop_cmpl.status == ESP_BT_STATUS_SUCCESS ? LAB_STOPPED
                                                             : LAB_FAILED;
    break;
  case ESP_GAP_BLE_ADV_DATA_RAW_SET_COMPLETE_EVT:
    state = p->adv_data_raw_cmpl.status == ESP_BT_STATUS_SUCCESS
                ? LAB_CONFIGURED
                : LAB_FAILED;
    break;
  case ESP_GAP_BLE_ADV_START_COMPLETE_EVT:
    state = p->adv_start_cmpl.status == ESP_BT_STATUS_SUCCESS ? LAB_ACTIVE
                                                              : LAB_FAILED;
    break;
  default:
    break;
  }
}
static void request(int map, const char *name) {
  size_t n = strlen(name);
  if (!n || n > sizeof(payload) - 5)
    return;
  payload[3] = n + 1;
  memcpy(payload + 5, name, n);
  length = n + 5;
  params.channel_map = (esp_ble_adv_channel_t)map;
  if (state == LAB_ACTIVE) {
    state = LAB_BUSY;
    if (esp_ble_gap_stop_advertising() != ESP_OK)
      state = LAB_FAILED;
  } else
    state = LAB_STOPPED;
}
static uint32_t read32(uint32_t addr) { return *(volatile uint32_t *)addr; }
static uint32_t image[0xdc0 / 4], elt[12];
static void dump() {
  uint32_t head = read32(0x3ffb80ec);
  bool ok =
      head >= 0x3ffb0000 && head <= 0x40000000 - sizeof(elt) && !(head & 3);
  if (ok)
    for (unsigned i = 0; i < 12; i++)
      elt[i] = read32(head + 4 * i);
  for (unsigned i = 0; i < sizeof(image) / 4; i++)
    image[i] = read32(0x3ffb0000 + 4 * i);
  ok = ok && head == read32(0x3ffb80ec);
  Serial.printf("HEAD %08x", head);
  if (ok)
    for (auto v : elt)
      Serial.printf(" %08x", v);
  Serial.println();
  for (unsigned i = 0; i < sizeof(image) / 4; i += 8) {
    Serial.printf("EM %04x", i * 4);
    for (unsigned j = 0; j < 8; j++)
      Serial.printf(" %08x", image[i + j]);
    Serial.println();
  }
  Serial.println("DONE");
}
// Retain transitions locally. UART printing during an event hides short
// changes.
static void watch() {
  struct Sample {
    uint32_t us, active, cs, ctrl, channel, desc;
  };
  static Sample log[128];
  unsigned n = 0;
  uint32_t start = micros();
  do {
    Sample x = {micros() - start,   read32(0x3ffb8100), read32(0x3ffb03e0),
                read32(0x3ffb03e4), read32(0x3ffb03f0), read32(0x3ffb0620)};
    if (!n || memcmp(&x.active, &log[n - 1].active, 5 * sizeof(uint32_t)))
      log[n++] = x;
  } while (n < 128 && micros() - start < 340000);
  for (unsigned i = 0; i < n; i++) {
    auto x = log[i];
    Serial.printf("W %u %08x %08x %08x %08x %08x\n", x.us, x.active, x.cs,
                  x.ctrl, x.channel, x.desc);
  }
  Serial.println("DONE");
}

void setup() {
  Serial.begin(115200);
  params.adv_int_min = params.adv_int_max = 160;
  params.adv_type = ADV_TYPE_NONCONN_IND;
  params.own_addr_type = BLE_ADDR_TYPE_PUBLIC;
  params.adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY;
  BLEDevice::init("Grey lab");
  BLEDevice::setCustomGapHandler(gap);
  request(1, "Grey-A74");
}
void loop() {
  static int previous = -1;
  int current = state.load();
  if (current != previous) {
    previous = current;
    if (current == LAB_ACTIVE)
      Serial.printf("READY %u %u\n", params.channel_map, length);
    if (current == LAB_FAILED)
      Serial.println("LAB_FAILED");
  }
  if (current == LAB_STOPPED) {
    state = LAB_BUSY;
    if (esp_ble_gap_config_adv_data_raw(payload, length) != ESP_OK)
      state = LAB_FAILED;
  } else if (current == LAB_CONFIGURED) {
    state = LAB_BUSY;
    if (esp_ble_gap_start_advertising(&params) != ESP_OK)
      state = LAB_FAILED;
  } else if (current == LAB_ACTIVE) {
    int c = Serial.read();
    if (c == 'W')
      watch();
    if (c == 'D')
      dump();
    if (c == 'A' || c == 'B' || c == 'C')
      request(params.channel_map, c == 'A'   ? "Grey-A74"
                                  : c == 'B' ? "Grey-B29"
                                             : "Grey-C53-Long");
    if (c == '1' || c == '2' || c == '4' || c == '7')
      request(c - '0', "Grey-A74");
  }
  delay(2);
}
