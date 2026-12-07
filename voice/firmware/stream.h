#ifndef CAR_VOICE_STREAM_H
#define CAR_VOICE_STREAM_H
#include <stdbool.h>
#include <stdint.h>
void stream_start(void);
void stream_cancel(void);
bool stream_active(void);
/* -1 = more, -2 = invalid size; 0..5 = completed recognition. */
int stream_byte(uint8_t value);
#endif
