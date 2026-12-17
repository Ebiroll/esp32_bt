#include <inttypes.h>
#include <stdatomic.h>
#include "esp_timer.h"
#include "playback.h"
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
enum { READY = 1, STOPPED = 2, CONNECTED = 4, DISCONNECTED = 8, STREAMING = 16 };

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

extern const uint8_t clap_start[] asm("_binary_clap1_start");
extern const uint8_t clap_end[] asm("_binary_clap1_end");
static atomic_uint beats;
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

static int32_t play(uint8_t *data, int32_t len)
{
    static unsigned phase;
    static bool first = true;
    if (len < 0) {
        phase = 0;
        first = true;
        return 0;
    }
    const size_t frames = (clap_end - clap_start) / 2;
    int32_t used = 0;
    while (used + 4 <= len) {
        if (!phase) atomic_fetch_add_explicit(&beats, 1, memory_order_relaxed);
        int16_t v = clap_frame(clap_start, frames, phase, first);
        memcpy(data + used, &v, 2);
        memcpy(data + used + 2, &v, 2);
        used += 4;
        if (++phase == BEAT_FRAMES) {
            phase = 0;
            first = false;
        }
    }
    return used;
}

static void capture(void)
{
    uint16_t freq[40];
    struct em_buf_tx_desc tx[16];
    uint8_t preview[8][3] = {0};
    bool valid[8] = {0};
    volatile const btdm_dev_t *r = BTDM_PTR;
    _Static_assert(sizeof(tx[0]) == 8, "Unexpected descriptor layout");
    int64_t us = esp_timer_get_time();
    /* Keep logging outside the lock. The radio can still update exchange RAM. */
    portENTER_CRITICAL(&mux);
    uint32_t base = r->BLEBASETIMECNT.BASETIMECNT;
    uint32_t mask = r->BTINTCNTL;
    /* Preserve the legacy little-endian word log format for analyze.py. */
    for (unsigned i = 0; i < EM_FREQ_BYTES; ++i)
        ((uint8_t *)freq)[i] = EM_FREQ_TABLE[i];
    memcpy(tx, (const void *)(EM_BASE_ADDR + EM_CLASSIC_PROBE_OFFSET), sizeof(tx));
    for (int i = 0; i < 8; ++i) {
        unsigned off = tx[i].txdataptr; /* candidate only for Classic */
        if (off >= 0x0b82 && off <= 0x2000 - sizeof(preview[i])) {
            memcpy(preview[i], (const void *)(EM_BASE_ADDR + off), sizeof(preview[i]));
            valid[i] = true;
        }
    }
    portEXIT_CRITICAL(&mux);

    printf("\nBTDM us=%" PRId64 " BLEbase=%" PRIu32 " mask=%08" PRIx32 " beats=%u\n",
           us, base, mask, atomic_load_explicit(&beats, memory_order_relaxed));
    for (int i = 0; i < 40; ++i) {
        if (!(i % 10)) printf("freq[%02d] ", i);
        printf("%04x%c", freq[i], i % 10 == 9 ? '\n' : ' ');
    }
    for (int i = 0; i < 16; ++i) {
        printf("tx[%02d] %04x %04x %04x %04x", i, tx[i].txptr,
               tx[i].txheader, tx[i].txdataptr, tx[i].txdle);
        if (i < 8 && valid[i])
            printf(" bytes=%02x %02x %02x", preview[i][0], preview[i][1], preview[i][2]);
        putchar('\n');
    }
}

static void monitor_stream(void)
{
    while (!(xEventGroupGetBits(events) & DISCONNECTED)) {
        if (!(xEventGroupGetBits(events) & STREAMING)) {
            ESP_ERROR_CHECK_WITHOUT_ABORT(esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY));
            xEventGroupWaitBits(events, STREAMING | DISCONNECTED, pdFALSE, pdFALSE,
                                pdMS_TO_TICKS(2000));
            continue;
        }
        TickType_t next = xTaskGetTickCount();
        while ((xEventGroupGetBits(events) & (STREAMING | DISCONNECTED)) == STREAMING) {
            capture();
            vTaskDelayUntil(&next, pdMS_TO_TICKS(5000));
        }
    }
}

static void a2dp(esp_a2d_cb_event_t event, esp_a2d_cb_param_t *p)
{
    if (event == ESP_A2D_MEDIA_CTRL_ACK_EVT &&
        p->media_ctrl_stat.cmd == ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY &&
        p->media_ctrl_stat.status == ESP_A2D_MEDIA_CTRL_ACK_SUCCESS) {
        ESP_ERROR_CHECK_WITHOUT_ABORT(esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_START));
    }
    if (event == ESP_A2D_AUDIO_STATE_EVT) {
        if (p->audio_stat.state == ESP_A2D_AUDIO_STATE_STARTED) {
            ESP_LOGI(TAG, "Streaming clap1 at 120 BPM");
            xEventGroupSetBits(events, STREAMING);
        } else {
            xEventGroupClearBits(events, STREAMING);
        }
    }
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
    ESP_ERROR_CHECK(esp_a2d_source_register_data_callback(play));
    ESP_ERROR_CHECK(esp_a2d_source_init());
    if (!(xEventGroupWaitBits(events, READY, pdTRUE, pdFALSE, pdMS_TO_TICKS(10000)) & READY)) {
        ESP_LOGE(TAG, "A2DP startup timeout");
        return;
    }
    for (;;) {
        found = false;
        xEventGroupClearBits(events, STOPPED | CONNECTED | DISCONNECTED | STREAMING);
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
                monitor_stream();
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
