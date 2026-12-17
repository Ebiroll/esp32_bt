#include "hci.h"
#include "capture.h"

typedef struct { uint16_t len; uint8_t bytes[258]; } frame_t;
static QueueHandle_t events;
static unsigned drops;

static void available(void) {}
static int receive(uint8_t *p, uint16_t n)
{
    frame_t f;
    if (n < 3 || n > sizeof(f.bytes) || p[0] != 4 || p[2]+3 != n) return 0;
    f.len = n;
    memcpy(f.bytes, p, n);
    if (!xQueueSend(events, &f, 0)) __atomic_fetch_add(&drops, 1, __ATOMIC_RELAXED);
    return 0;
}

static void emit(char direction, uint8_t *p, int n)
{
    static const char digits[] = "0123456789abcdef";
    char line[517];
    for (int i=0; i<n; i++) {
        line[2*i] = digits[p[i] >> 4];
        line[2*i+1] = digits[p[i] & 15];
    }
    line[2*n] = 0;
    printf("H4 %c %s\n", direction, line);
}

static void send_cmd(uint8_t *p)
{
    while (!esp_vhci_host_check_send_available()) vTaskDelay(1);
    emit('T', p, p[3]+4);
    esp_vhci_host_send_packet(p, p[3]+4);
}

void esperanto_capture(void)
{
    events = xQueueCreate(24, sizeof(frame_t));
    assert(events);
    static esp_vhci_host_callback_t cb = {available, receive};
    esp_bt_controller_config_t cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&cfg));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_BTDM));
    ESP_ERROR_CHECK(esp_vhci_host_register_callback(&cb));
    // Reset, enable LE Meta and Extended Inquiry Result events, select EIR,
    // passive LE scan with duplicate filtering, then periodic Classic discovery.
    static uint8_t commands[][12] = {
        {1,3,12,0},
        {1,1,12,8,255,255,255,255,255,255,255,0x3f},
        {1,0x45,12,1,2},
        {1,0x0b,0x20,7,0,0x60,0,0x30,0,0,0},
        {1,0x0c,0x20,2,1,1},
        {1,1,4,5,0x33,0x8b,0x9e,8,0}
    };
    int index = 0;
    send_cmd(commands[index]);
    frame_t f;
    for (;;) {
        if (!xQueueReceive(events, &f, pdMS_TO_TICKS(1000))) continue;
        uint8_t *p = f.bytes;
        emit('R', p, f.len);
        if (p[1] == 14 && f.len >= 7 && index < 5) {
            if (p[6]) printf("error %02x status %02x\n", p[4], p[6]);
            send_cmd(commands[++index]);
        } else if (p[1] == 1 && index == 5) {
            printf("drops %u\n", __atomic_load_n(&drops, __ATOMIC_RELAXED));
            vTaskDelay(pdMS_TO_TICKS(400));
            send_cmd(commands[index]);
        }
    }
}
