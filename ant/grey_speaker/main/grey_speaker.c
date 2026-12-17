#include "speaker.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>

void app_main(void)
{
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esperanto_speaker_start());
    uint32_t previous = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        uint32_t total = esperanto_speaker_pcm_bytes();
        if (total != previous)
            printf("PCM bytes +%u total %u\n", (unsigned)(total-previous), (unsigned)total);
        previous = total;
    }
}
