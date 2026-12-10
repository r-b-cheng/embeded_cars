#include "internal.h"
#include <string.h>
#include "tables.inc"
enum {
    FFT = 256,
    HOP = 128,
    POOL = 3,
    MAX_FRAMES = (TEACHER_MAX_SAMPLES + HOP * POOL - 1) / (HOP * POOL)
};
#ifdef PATROL_COMPRESS
#include "audio_workspace.h"
_Static_assert(MAX_FRAMES <= (int)AUDIO_ROWS && TEACHER_BANDS == (int)AUDIO_BANDS && FFT == (int)AUDIO_WINDOW, "audio dimensions");
#else
static float real[FFT], imag[FFT];
static int16_t pcm[FFT];
static uint8_t spectrum[MAX_FRAMES][TEACHER_BANDS], energy[MAX_FRAMES];
#endif
static uint16_t accumulated[TEACHER_BANDS];
static unsigned pending_frames, pending_peak, samples, frames;
static int overflow, sealed;
void teacher_begin(void) {
    samples = frames = pending_peak = pending_frames = 0;
    overflow = sealed = 0;
    memset(pcm, 0, sizeof pcm);
    memset(accumulated, 0, sizeof accumulated);
}
/* Four units per octave of power. Inputs are positive normal floats >= 1. */
static uint8_t log_power(float power) {
    uint32_t bits;
    power = 1.0f + power / (FFT * FFT);
    memcpy(&bits, &power, sizeof bits);
    return (uint8_t)(((bits >> 23) - 127) * 4 + ((bits >> 21) & 3));
}

static uint8_t analyze_row(uint8_t row[TEACHER_BANDS]) {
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
    for (unsigned b = 0; b < TEACHER_BANDS; ++b) {
        float power = 0;
        unsigned bin = first_bin[b];
        for (unsigned j = weight_offset[b]; j < weight_offset[b + 1]; ++j)
            power += real[bin++] * mel_weights[j];
        uint8_t value = log_power(power);
        row[b] = value;
        if (b >= 2 && value > peak)
            peak = value;
    }
    return peak;
}

static void flush_group(void) {
    if (!pending_frames)
        return;
    for (unsigned k = 0; k < TEACHER_BANDS; ++k) {
        spectrum[frames][k] = (accumulated[k] + pending_frames / 2) / pending_frames;
        accumulated[k] = 0;
    }
    energy[frames++] = pending_peak;
    pending_frames = pending_peak = 0;
}
static void pool_row(const uint8_t *row, unsigned peak) {
    for (unsigned k = 0; k < TEACHER_BANDS; ++k)
        accumulated[k] += row[k];
    if (peak > pending_peak)
        pending_peak = peak;
    if (++pending_frames == POOL)
        flush_group();
}
static void analyze_pooled(void) {
    uint8_t row[TEACHER_BANDS];
    uint8_t peak = analyze_row(row);
    pool_row(row, peak);
}

void teacher_sample(uint8_t wire) {
    if (sealed)
        return;
    if (samples >= TEACHER_MAX_SAMPLES) {
        overflow = 1;
        return;
    }
    unsigned u = (uint8_t)~wire;
    int magnitude = (((u & 15) * 8 + 132) << ((u >> 4) & 7)) - 132;
    pcm[samples++ % FFT] = (int16_t)((u & 128) ? -magnitude : magnitude);
    if (samples % HOP == 0)
        analyze_pooled();
}
void teacher_sample_pcm16(int16_t sample) {
    unsigned value = sample < 0 ? (unsigned)(-(int32_t)sample) : (unsigned)sample;
    value = (value > 32635 ? 32635 : value) + 132;
    unsigned exp = 0;
    for (unsigned v = value >> 8; v; v >>= 1)
        ++exp;
    teacher_sample((uint8_t) ~((sample < 0 ? 128u : 0u) | (exp << 4) | ((value >> (exp + 3)) & 15u)));
}
int teacher_descriptor(int8_t out[TEACHER_DIM]) {
    if (overflow || samples < 960)
        return 0;
    if (!sealed) {
        if (samples % HOP)
            analyze_pooled();
        flush_group();
        sealed = 1;
    }
    unsigned top = 0;
    for (unsigned t = 0; t < frames; t++)
        if (energy[t] > top)
            top = energy[t];
    if (top < 32)
        return 0;
    unsigned a = 0, b = frames - 1;
    while (energy[a] + 24u < top)
        ++a;
    while (energy[b] + 24u < top)
        --b;
    a = a ? a - 1 : 0;
    b = b + 2 < frames ? b + 2 : frames - 1;
    if (b - a < 5)
        return 0;
    for (unsigned k = 0; k < TEACHER_BANDS; ++k) {
        uint8_t hist[128] = {0};
        for (unsigned t = 0; t < frames; t++)
            ++hist[spectrum[t][k]];
        unsigned floor = 0, count = 0;
        while (floor < 127 && count + hist[floor] <= frames / 8)
            count += hist[floor++];
        for (unsigned t = 0; t < TEACHER_STEPS; ++t) {
            unsigned pos = t * (b - a), j = a + pos / (TEACHER_STEPS - 1),
                     rem = pos % (TEACHER_STEPS - 1);
            unsigned next = j < b ? j + 1 : j;
            int value = (spectrum[j][k] * (TEACHER_STEPS - 1 - rem) + spectrum[next][k] * rem) /
                        (TEACHER_STEPS - 1);
            int v = 2 * value - (int)floor - (int)(top + energy[j]) / 2 + 10;
            out[t * TEACHER_BANDS + k] = v < -48 ? -48 : v > 48 ? 48 : v;
        }
    }
    return 1;
}

enum TeacherResult teacher_finish(void) {
    if (overflow || samples <= TEACHER_MIN_SAMPLES) {
        sealed = 1;
        return TEACHER_UNKNOWN;
    }
    int8_t out[TEACHER_DIM];
    return teacher_descriptor(out) ? teacher_predict(out) : TEACHER_UNKNOWN;
}
