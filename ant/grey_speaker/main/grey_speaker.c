#include "speaker.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>

void grey_rx_probe(void *unused);

void app_main(void)
{
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esperanto_speaker_start());
    BaseType_t ok = xTaskCreatePinnedToCore(grey_rx_probe, "rx_probe", 3072, NULL, 2, NULL, 1);
    ESP_ERROR_CHECK(ok == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(100));
        esperanto_speaker_report();
    }
}
