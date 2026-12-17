#include "speaker.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>

void app_main(void)
{
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esperanto_speaker_start());
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(100));
        esperanto_speaker_report();
    }
}
