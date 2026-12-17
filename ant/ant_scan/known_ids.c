#include <stdio.h>
#include "esperanto.h"
#include "nvs_flash.h"

// Match the supplied transmitter. Add other lab device numbers here.
static const uint16_t devices[] = {0xe81e};

static void report(uint8_t *p, size_t len, int8_t rssi, int frequency)
{
    if (len < 17 || crc16(p, 15, 0xffff) != ((p[15] << 8) | p[16])) {
        return;
    }
    printf("id=%02x%02x MHz=%d RSSI=%d CRC OK\n", p[2], p[3], frequency, rssi);
}

void app_main(void)
{
    ESP_ERROR_CHECK(nvs_flash_init());
    init_radio(report);
    set_frequency(2457);
    set_swapping(true);
    set_data_rate(DATARATE_1M);
    for (;;) {
        for (size_t i = 0; i < sizeof(devices) / sizeof(devices[0]); ++i) {
            printf("Listening for %04x\n", devices[i]);
            set_sync_word(0xa6c50000u | devices[i]);
            start_radio(MODE_RX);
            vTaskDelay(pdMS_TO_TICKS(5000));
            if (sizeof(devices) == sizeof(devices[0])) {
                for (;;) vTaskDelay(pdMS_TO_TICKS(1000));
            }
            stop_radio();
            vTaskDelay(pdMS_TO_TICKS(250));
        }
    }
}
