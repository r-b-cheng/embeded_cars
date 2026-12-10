#ifndef COMPRESS_AUDIO_WORKSPACE_H
#define COMPRESS_AUDIO_WORKSPACE_H
#include <stdint.h>
enum { AUDIO_WINDOW = 256, AUDIO_BANDS = 20, AUDIO_ROWS = 126 };
/* stream.c owns exactly one decoder until finish/cancel. Each begin resets PCM
   and frame counters. Feature rows are written before the new session reads them. */
extern struct AudioWorkspace {
    float real[AUDIO_WINDOW], imag[AUDIO_WINDOW];
    int16_t pcm[AUDIO_WINDOW];
    uint8_t spectrum[AUDIO_ROWS][AUDIO_BANDS], energy[AUDIO_ROWS];
} compress_audio;
#define real compress_audio.real
#define imag compress_audio.imag
#define pcm compress_audio.pcm
#define spectrum compress_audio.spectrum
#define energy compress_audio.energy
#endif
