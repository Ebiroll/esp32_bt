#pragma once
#include <stdint.h>
#include "esp_err.h"

// Original ESP32 dual-mode Bluedroid only. Owns the host and controller.
esp_err_t esperanto_speaker_start(void);
uint32_t esperanto_speaker_pcm_bytes(void);
