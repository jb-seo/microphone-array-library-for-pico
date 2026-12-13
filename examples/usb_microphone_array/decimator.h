#ifndef DECIMATOR__H
#define DECIMATOR__H

#include <stdbool.h>
#include <stdint.h>

// 2:1 halfband FIR decimator: the microphones are clocked at twice the USB rate
// so their built-in ~0.42 fs filter no longer cuts the 16 kHz stream at 6.8 kHz.
#define DECIMATOR_FACTOR   2
#define DECIMATOR_CHANNELS 7   // microphones; USB channel 8 is unused
#define DECIMATOR_TAPS     103
#define DECIMATOR_PAIRS    26  // non-zero symmetric tap pairs besides the centre

typedef struct {
    // Each sample is stored twice, TAPS apart, so the newest TAPS samples are
    // always contiguous at history[ch][pos].
    int32_t history[DECIMATOR_CHANNELS][2 * DECIMATOR_TAPS];
    uint16_t pos;
    bool odd;
} decimator_t;

void decimator_reset(decimator_t *d);

// Push one input frame of signed, left-justified 32-bit samples. Every second
// call returns true and writes one output frame in the same format to out.
bool decimator_push(decimator_t *d, const int32_t in[DECIMATOR_CHANNELS],
                    int32_t out[DECIMATOR_CHANNELS]);

#endif // DECIMATOR__H
