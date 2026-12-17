#include "nvs_flash.h"
#include "capture.h"

void app_main(void)
{
    ESP_ERROR_CHECK(nvs_flash_init());
    esperanto_capture();
}
