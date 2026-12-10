#include "voice.h"
#include <string.h>

#include "tables.inc"

enum { FFT = 256, HOP = 128, MAX_FRAMES = VOICE_MAX_SAMPLES / HOP + 1 };
static float real[FFT], imag[FFT];
static int16_t pcm[FFT];
static uint8_t spectrum[MAX_FRAMES][VOICE_BANDS], energy[MAX_FRAMES];
static unsigned samples, frames;

void voice_begin(void) {
    samples = frames = 0;
    memset(pcm, 0, sizeof pcm);
}

/* Four units per octave of power. Inputs are positive normal floats >= 1. */
static uint8_t log_power(float power) {
    uint32_t bits;
    power = 1.0f + power / (FFT * FFT);
    memcpy(&bits, &power, sizeof bits);
    return (uint8_t)(((bits >> 23) - 127) * 4 + ((bits >> 21) & 3));
}

#ifdef VOICE_BOARD_TIMING
#include "cycles.h"
#endif
static void analyze(void) {
#ifdef VOICE_BOARD_TIMING
    uint32_t start = board_cycles();
#endif
    unsigned oldest = samples % FFT;
    for (unsigned i = 0; i < FFT; ++i) {
        real[bit_reverse[i]] = pcm[(oldest + i) % FFT] * window[i];
        imag[bit_reverse[i]] = 0;
    }
    for (unsigned width = 2; width <= FFT; width *= 2) {
        unsigned half = width / 2;
        for (unsigned base = 0; base < FFT; base += width) {
            for (unsigned j = 0; j < half; ++j) {
                unsigned a = base + j, b = a + half, k = j * (FFT / width);
                float r = real[b] * cosine[k] - imag[b] * sine[k];
                float s = imag[b] * cosine[k] + real[b] * sine[k];
                real[b] = real[a] - r;
                imag[b] = imag[a] - s;
                real[a] += r;
                imag[a] += s;
            }
        }
    }
    for (unsigned k = 0; k <= FFT / 2; k++)
        real[k] = real[k] * real[k] + imag[k] * imag[k];
    uint8_t peak = 0;
    for (unsigned b = 0; b < VOICE_BANDS; ++b) {
        float power = 0;
        unsigned bin = first_bin[b];
        for (unsigned j = weight_offset[b]; j < weight_offset[b + 1]; ++j)
            power += real[bin++] * mel_weights[j];
        uint8_t value = log_power(power);
        spectrum[frames][b] = value;
        if (b >= 2 && value > peak)
            peak = value;
    }
    energy[frames++] = peak;
#ifdef VOICE_BOARD_TIMING
    record_frame(board_cycles() - start);
#endif
}

void voice_sample(uint8_t wire) {
    if (samples >= VOICE_MAX_SAMPLES)
        return;
    unsigned u = (uint8_t)~wire;
    int magnitude = (((u & 15) * 8 + 132) << ((u >> 4) & 7)) - 132;
    pcm[samples++ % FFT] = (int16_t)((u & 128) ? -magnitude : magnitude);
    if (samples % HOP == 0)
        analyze();
}

int voice_features(int8_t out[VOICE_INPUTS]) {
    if (samples % HOP && frames < MAX_FRAMES)
        analyze();
    if (frames < 8)
        return 0;
    int peak = 0;
    for (unsigned i = 0; i < frames; ++i)
        if (energy[i] > peak)
            peak = energy[i];
    if (peak < 32)
        return 0;
    // A low percentile per band estimates the microphone/background spectrum.
    int floor[VOICE_BANDS];
    for (unsigned k = 0; k < VOICE_BANDS; ++k) {
        uint8_t hist[128] = {0};
        for (unsigned i = 0; i < frames; ++i)
            hist[spectrum[i][k]]++;
        unsigned count = 0, level = 0;
        while (level < 127 && count + hist[level] <= frames / 6)
            count += hist[level++];
        floor[k] = (int)level;
    }
    unsigned first = 0, last = frames - 1;
    while (energy[first] < peak - 20)
        ++first;
    while (energy[last] < peak - 20)
        --last;
    first = first > 3 ? first - 3 : 0;
    last = last + 7 < frames ? last + 7 : frames - 1;
    if (last - first < 7)
        return 0;
    // Anchor the direction classifier on the second syllable. "Turn" is shared.
    unsigned span = last - first, trough = first + span / 2;
    unsigned low = first + span * 3 / 10, high = first + span * 6 / 10;
    int minimum = 1000;
    for (unsigned i = low; i <= high && i + 1 < frames; ++i) {
        int e = energy[i] + energy[i ? i - 1 : 0] + energy[i + 1];
        if (e < minimum) {
            minimum = e;
            trough = i;
        }
    }
    for (unsigned t = 0; t < VOICE_STEPS + 16; ++t) {
        unsigned suffix = t >= VOICE_STEPS;
        unsigned from = suffix ? trough : first, denom = suffix ? 15 : VOICE_STEPS - 1;
        unsigned position = (suffix ? t - VOICE_STEPS : t) * (last - from), fraction = position % denom;
        unsigned a = from + position / denom, b = a < last ? a + 1 : a;
        for (unsigned k = 0; k < VOICE_BANDS; ++k) {
            int v = (spectrum[a][k] * (denom - fraction) + spectrum[b][k] * fraction) / denom;
            int contrast = v - floor[k];
            v += 20 - (peak + energy[a]) / 2;
            v = (v + contrast - 10);
            out[t * VOICE_BANDS + k] = (int8_t)(v < -48 ? -48 : v > 48 ? 48 : v);
        }
    }
    return 1;
}
