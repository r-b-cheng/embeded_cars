#include "stream.h"
#ifdef PATROL_TEACHER_KWS
#include "teacher.h"
#define model_begin teacher_begin
#define model_sample teacher_sample
#define model_finish teacher_finish
#define MODEL_MAX_SAMPLES TEACHER_MAX_SAMPLES
#define MODEL_UNKNOWN TEACHER_UNKNOWN
#else
#include "voice.h"
#define model_begin voice_begin
#define model_sample voice_sample
#define model_finish voice_finish
#define MODEL_MAX_SAMPLES VOICE_MAX_SAMPLES
#define MODEL_UNKNOWN UNKNOWN
#endif

enum { IDLE, LENGTH, AUDIO, CHECKSUM };
static unsigned state, left, total, shift;
static uint32_t crc, received;
void stream_cancel(void) { state = IDLE; }
bool stream_active(void) { return state != IDLE; }
void stream_start(void) {
    model_begin();
    state = LENGTH;
    total = received = shift = 0;
    crc = UINT32_MAX;
}
int stream_byte(uint8_t b) {
    if (state == LENGTH) {
        if (total + b > MODEL_MAX_SAMPLES) {
            stream_cancel();
            return -2;
        }
        left = b;
        total += b;
        state = b ? AUDIO : CHECKSUM;
    } else if (state == AUDIO) {
        crc ^= b;
        for (unsigned i = 0; i < 8; ++i)
            crc = (crc >> 1) ^ ((0u - (crc & 1u)) & 0xedb88320u);
        model_sample(b);
        if (!--left)
            state = LENGTH;
    } else if (state == CHECKSUM) {
        received |= (uint32_t)b << shift;
        shift += 8;
        if (shift == 32) {
            stream_cancel();
            return received == ~crc && total >= 960 ? model_finish() : MODEL_UNKNOWN;
        }
    }
    return -1;
}
