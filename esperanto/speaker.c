#include <stdatomic.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include <string.h>
#include "speaker.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_bt_api.h"
#include "esp_gap_ble_api.h"
#include "esp_a2dp_api.h"
#include "esp_avrc_api.h"
#include "esp_a2dp_legacy_api.h"
#include "esp_check.h"

#define NAME "Grey Lab Speaker"
#define TAG "speaker"
#define CHECK(fn) ESP_RETURN_ON_ERROR(fn, TAG, #fn)
static atomic_uint bytes, drops;
static atomic_bool awaiting_pcm;
static QueueHandle_t markers;

typedef struct {
    TickType_t tick;
    unsigned length;
    int handle; // -1 for decoded PCM
} marker_t;

static void mark_first(int handle, unsigned length)
{
    marker_t m = {xTaskGetTickCount(), length, handle};
    if (!xQueueSend(markers, &m, 0))
        atomic_fetch_add_explicit(&drops, 1, memory_order_relaxed);
}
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
    if (event == ESP_BT_GAP_ACL_CONN_CMPL_STAT_EVT)
        ESP_LOGI(TAG, "ACL connection status=%d handle=%04x", p->acl_conn_cmpl_stat.stat, p->acl_conn_cmpl_stat.handle);
    if (event == ESP_BT_GAP_ACL_DISCONN_CMPL_STAT_EVT)
        ESP_LOGI(TAG, "ACL disconnected reason=%d handle=%04x", p->acl_disconn_cmpl_stat.reason, p->acl_disconn_cmpl_stat.handle);
    if (event == ESP_BT_GAP_ENC_CHG_EVT)
        ESP_LOGI(TAG, "encryption mode=%d", p->enc_chg.enc_mode);
    if (event == ESP_BT_GAP_AUTH_CMPL_EVT)
        ESP_LOGI(TAG, "authentication status=%d", p->auth_cmpl.stat);
}

static void pcm(const uint8_t *data, uint32_t len)
{
    (void)data;
    if (len && atomic_exchange(&awaiting_pcm, false))
        mark_first(-1, len);
    atomic_fetch_add_explicit(&bytes, len, memory_order_relaxed);
}

uint32_t esperanto_speaker_pcm_bytes(void)
{
    return atomic_load_explicit(&bytes, memory_order_relaxed);
}

static void avrc(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t *p)
{
    if (event == ESP_AVRC_CT_CONNECTION_STATE_EVT)
        ESP_LOGI(TAG, "AVRCP connected=%d", p->conn_stat.connected);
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
        if (p->conn_stat.state == ESP_A2D_CONNECTION_STATE_DISCONNECTED)
            ESP_LOGI(TAG, "A2DP disconnect reason=%d", p->conn_stat.disc_rsn);
        break;
    case ESP_A2D_AUDIO_CFG_EVT:
        ESP_LOGI(TAG, "codec=%d", p->audio_cfg.mcc.type);
        break;
    case ESP_A2D_AUDIO_STATE_EVT:
        atomic_store(&awaiting_pcm, p->audio_stat.state == ESP_A2D_AUDIO_STATE_STARTED);
        ESP_LOGI(TAG, "audio=%d", p->audio_stat.state);
        break;
    default: break;
    }
}

esp_err_t esperanto_speaker_start(void)
{
    if (!markers) markers = xQueueCreate(12, sizeof(marker_t));
    if (!markers) return ESP_ERR_NO_MEM;
    esp_bt_controller_config_t cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    CHECK(esp_bt_controller_init(&cfg));
    CHECK(esp_bt_controller_enable(ESP_BT_MODE_BTDM));
    CHECK(esp_bluedroid_init());
    CHECK(esp_bluedroid_enable());
    CHECK(esp_bt_gap_register_callback(gap));
    CHECK(esp_bt_gap_set_device_name(NAME));
    esp_bt_io_cap_t io = ESP_BT_IO_CAP_NONE;
    CHECK(esp_bt_gap_set_security_param(ESP_BT_SP_IOCAP_MODE, &io, sizeof(io)));
    CHECK(esp_avrc_ct_init());
    CHECK(esp_avrc_ct_register_callback(avrc));
    CHECK(esp_a2d_register_callback(a2dp));
    CHECK(esp_a2d_sink_register_data_callback(pcm));
    CHECK(esp_a2d_sink_init());
    CHECK(esp_ble_gap_register_callback(ble));
    ESP_LOG_BUFFER_HEX(TAG, ad, sizeof(ad)-1);
    CHECK(esp_ble_gap_config_adv_data_raw(ad, sizeof(ad)-1));
    return ESP_OK;
}

// Passive observation on this endpoint only. No raw ACL or key material is queued.
#include "../esp32_btdm.h"
#include <stdio.h>


typedef struct {
    uint8_t size;
    uint8_t data[16];
} status_event_t;

static QueueHandle_t reports;
static esp_vhci_host_callback_t observer;
static int (*forward_rx)(uint8_t *, uint16_t);
static atomic_uint acl_packets, acl_bytes, event_count;

static int observe_rx(uint8_t *p, uint16_t n)
{
    // Controller RX callbacks are serialized. Clear the bit on handle reuse.
    static uint32_t seen[4096 / 32];
    if (n >= 6 && p[0] == 4 && n == 3 + p[2] && p[3] == 0 &&
        (p[1] == 3 || p[1] == 5)) {
        unsigned h = p[4] | ((p[5] & 15u) << 8);
        seen[h / 32] &= ~(1u << (h % 32));
    }
    if (n >= 5 && p[0] == 2 && n == 5 + p[3] + (p[4] << 8)) {
        unsigned h = p[1] | ((p[2] & 15u) << 8);
        uint32_t bit = 1u << (h % 32);
        if (n > 5 && !(seen[h / 32] & bit)) {
            seen[h / 32] |= bit;
            mark_first(h, n - 5);
        }
        atomic_fetch_add_explicit(&acl_packets, 1, memory_order_relaxed);
        atomic_fetch_add_explicit(&acl_bytes, n - 5, memory_order_relaxed);
    } else if (n >= 3 && p[0] == 4 && n == 3 + p[2]) {
        atomic_fetch_add_explicit(&event_count, 1, memory_order_relaxed);
        // Connection, pairing and security metadata only. Never log keys.
        static const uint8_t sizes[256] = {
            [0x03]=14, [0x04]=13, [0x05]=7, [0x06]=6, [0x08]=7,
            [0x12]=11, [0x14]=9, [0x16]=9, [0x17]=9,
            [0x31]=9, [0x32]=12, [0x33]=13, [0x36]=10,
        };
        if (sizes[p[1]] == n || (p[1] == 0x13 && n == 8 && p[3] == 1)) {
            status_event_t e = {.size = n};
            memcpy(e.data, p, n);
            if (!xQueueSend(reports, &e, 0))
                atomic_fetch_add_explicit(&drops, 1, memory_order_relaxed);
        }
    }
    return forward_rx(p, n);
}

esp_err_t __real_esp_vhci_host_register_callback(esp_vhci_host_callback_t *cb);

esp_err_t __wrap_esp_vhci_host_register_callback(esp_vhci_host_callback_t *cb)
{
    if (!cb || !cb->notify_host_recv)
        return __real_esp_vhci_host_register_callback(cb);
    if (!reports) reports = xQueueCreate(32, sizeof(status_event_t));
    if (!reports) return ESP_ERR_NO_MEM;
    observer = *cb;
    forward_rx = cb->notify_host_recv;
    observer.notify_host_recv = observe_rx;
    return __real_esp_vhci_host_register_callback(&observer);
}

void esperanto_speaker_report(void)
{
    static unsigned tick, old_events, old_packets;
    static uint8_t previous[EM_FREQ_BYTES];
    marker_t m;
    while (markers && xQueueReceive(markers, &m, 0)) {
        if (m.handle < 0)
            printf("FIRST_PCM tick=%u hz=%u bytes=%u\n", (unsigned)m.tick,
                   (unsigned)configTICK_RATE_HZ, m.length);
        else
            printf("FIRST_ACL tick=%u hz=%u handle=%04x bytes=%u\n", (unsigned)m.tick,
                   (unsigned)configTICK_RATE_HZ, (unsigned)m.handle, m.length);
    }
    status_event_t e;
    for (unsigned j = 0; j < 32 && reports && xQueueReceive(reports, &e, 0); ++j) {
        char hex[33];
        for (unsigned i = 0; i < e.size; ++i)
            snprintf(hex + i * 2, 3, "%02x", e.data[i]);
        printf("H4 R %s\n", hex);
    }
    uint8_t table[EM_FREQ_BYTES];
    for (unsigned i = 0; i < sizeof(table); ++i) table[i] = EM_FREQ_TABLE[i];
    if (!tick || memcmp(previous, table, sizeof(table))) {
        printf("FREQ ");
        for (unsigned i = 0; i < sizeof(table); ++i) printf("%02x", table[i]);
        putchar('\n');
        memcpy(previous, table, sizeof(table));
    }
    if (++tick % 10) return;
    unsigned events = atomic_load(&event_count), packets = atomic_load(&acl_packets);
    if (events != old_events || packets != old_packets || tick % 100 == 0) {
        printf("OBS t=%u events=%u ACL_RX=%u (+%u) bytes=%u PCM=%u drops=%u\n",
               (unsigned)xTaskGetTickCount(), events, packets, packets-old_packets,
               atomic_load(&acl_bytes), (unsigned)esperanto_speaker_pcm_bytes(), atomic_load(&drops));
        old_events = events;
        old_packets = packets;
    }
}
