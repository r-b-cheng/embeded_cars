#ifndef CAR_VOICE_STREAM_H
#define CAR_VOICE_STREAM_H
#include <stdbool.h>
#include <stdint.h>
typedef struct {
    void (*begin)(void);
    void (*sample)(uint8_t);
    int (*finish)(void);
    unsigned min_samples, max_samples;
} AudioDecoder;
void stream_start(const AudioDecoder *decoder);
void stream_cancel(void);
bool stream_active(void);
/* -1 = more, -2 = invalid size; a nonnegative value is the selected model's result. */
int stream_byte(uint8_t value);
#endif
