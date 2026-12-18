#pragma once
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

// Exclusive VHCI owner. Initialize once after NVS, then call from one task.
// Do not combine with init_radio(), Bluedroid or NimBLE.
esp_err_t beacon_init(void);
// Raw AD fields, map bits 0..2 select channels 37..39, interval in 625 us units.
esp_err_t beacon_start(const uint8_t *data, size_t len, uint8_t map, uint16_t interval);
esp_err_t beacon_stop(void);

// Start repeating raw legacy advertising data on one primary channel.
esp_err_t beacon_send_raw_mhz(const uint8_t *ad, size_t len, unsigned mhz, uint16_t interval);

// After init while stopped. Fixed lab address for one test beacon only.
esp_err_t beacon_set_lab_addr(void);
