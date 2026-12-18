// Original ESP32, IDF 5.5.3 dual-mode controller. Read-only, no payload reads.
#include <stdint.h>
#include <stdio.h>
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define SLOTS 4
#define WORDS 7
#define SAMPLES 48
static volatile const uint16_t (*const ring)[WORDS] =
    (volatile const uint16_t (*)[WORDS])0x3ffb2382;

typedef struct {
    unsigned us, slot;
    uint16_t before, after, status, header;
} edge_t;

void grey_rx_probe(void *unused)
{
    static edge_t samples[SAMPLES];
    uint16_t last[SLOTS];
    for (unsigned i = 0; i < SLOTS; i++) {
        last[i] = ring[i][0];
        printf("RX_INIT slot=%u word=%04x\n", i, last[i]);
    }
    unsigned windows = 0;
    for (;;) {
        unsigned n = 0, missed = 0;
        int64_t start = esp_timer_get_time();
        // Keep UART, timers and RTOS calls out of the inner polling loop.
        do {
            for (unsigned j = 0; j < 256; j++) {
                for (unsigned i = 0; i < SLOTS; i++) {
                    uint16_t w = ring[i][0];
                    if (w == last[i]) continue;
                    if (n < SAMPLES) {
                        uint16_t status = ring[i][1], header = ring[i][2];
                        uint16_t check = ring[i][0];
                        samples[n++] = (edge_t){(unsigned)esp_timer_get_time(), i,
                                                last[i], w, status, header};
                        if (check != w) missed++;
                    } else {
                        missed++;
                    }
                    last[i] = w;
                }
            }
        } while (esp_timer_get_time() - start < 60000);
        for (unsigned j = 0; j < n; j++) {
            edge_t *e = &samples[j];
            printf("RX_EDGE %u %u %04x %04x %04x %04x\n", e->us, e->slot,
                   e->before, e->after, e->status, e->header);
        }
        if (missed || ++windows % 50 == 0)
            printf("RX_WINDOW start=%u edges=%u unstable_or_full=%u\n",
                   (unsigned)start, n, missed);
        vTaskDelay(pdMS_TO_TICKS(40));
    }
}
