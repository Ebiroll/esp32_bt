#include <stdio.h>
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "ble_beacon.h"

#if CONFIG_IDF_TARGET_ESP32
#include "../../../esp32_btdm.h"
#endif

void app_main(void)
{
    static const uint8_t ad[] = {2, 1, 4, 9, 9, 'G','r','e','y','-','A','7','4'};
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(beacon_init());
    int key = '1';
    for (;;) {
        if (key == 'L') {
            ESP_ERROR_CHECK(beacon_stop());
            ESP_ERROR_CHECK(beacon_set_lab_addr());
            puts("LAB D6:3A:7B:52:91:C4");
        } else if (key >= '1' && key <= '7') {
            int mhz = key == '1' ? 2402 : key == '2' ? 2426 : key == '4' ? 2480 : 0;
            ESP_ERROR_CHECK(mhz ? beacon_send_raw_mhz(ad, sizeof(ad), mhz, 160)
                                : beacon_start(ad, sizeof(ad), key - '0', 160));
            printf("READY %c %u Grey-A74\n", key, (unsigned)sizeof(ad));
#if CONFIG_IDF_TARGET_ESP32
            printf("BLEBDADDRL=%08x\n", (unsigned)*(volatile uint32_t *)0x3ff71224);
        } else if (key == 'F') {
            uint8_t snapshot[EM_FREQ_BYTES];
            for (unsigned i = 0; i < sizeof(snapshot); ++i) snapshot[i] = EM_FREQ_TABLE[i];
            printf("FREQ ");
            for (unsigned i = 0; i < sizeof(snapshot); ++i) printf("%02x", snapshot[i]);
            putchar('\n');
#endif
        } else if (key == '0') {
            ESP_ERROR_CHECK(beacon_stop());
            puts("STOPPED");
        }
        vTaskDelay(pdMS_TO_TICKS(50));
        key = getchar();
        if (key == EOF) clearerr(stdin);
    }
}
