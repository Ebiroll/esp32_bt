#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define BEAT_FRAMES (44100 * 60 / 120)

/* The previous clap's tail overlaps the next beat. Leave 12 dB headroom. */
static inline int16_t clap_frame(const uint8_t *pcm, size_t frames, unsigned phase,
                                 bool first)
{
    int sum = 0;
    for (size_t i = phase; i < frames; i += BEAT_FRAMES) {
        sum += (int16_t)(pcm[2*i] | (pcm[2*i+1] << 8));
        if (first) break;
    }
    return sum / 4;
}
