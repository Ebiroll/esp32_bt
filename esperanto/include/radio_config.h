#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef void (*rx_callback_t)(uint8_t *packet,size_t size, int8_t rssi, int frequency);

/* Available datarates (1Mbps or 2Mbps). */
typedef enum {
    DATARATE_1M = 0,
    DATARATE_2M = 1
} datarate_t;


/* Available radio modes. */
typedef enum {
    MODE_RX = 0,
    MODE_TX = 1,
    MODE_JAMMER = 2
} radio_mode_t;

/* Structure storing information about the radio configuration. */
typedef struct {
    rx_callback_t rx_callback;
    uint32_t sync_word;
    uint32_t frequency;
    bool swapping;
    datarate_t data_rate;
    radio_mode_t mode;
    bool enabled;
} radio_config_t;

extern radio_config_t radio_config;
