#pragma once
#include <stdint.h>
#include "esp_err.h"

// Original ESP32 dual-mode Bluedroid only. Owns the host and controller.
esp_err_t esperanto_speaker_start(void);
uint32_t esperanto_speaker_pcm_bytes(void);

// Call periodically from the application task. The Grey example links the
// optional VHCI observer with --wrap=esp_vhci_host_register_callback.
void esperanto_speaker_report(void);
