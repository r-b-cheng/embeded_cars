#include "stream.h"
static const AudioDecoder *model;

enum { IDLE, LENGTH, AUDIO, CHECKSUM };
static unsigned state, left, total, shift;
static uint32_t crc, received;
void stream_cancel(void) { state = IDLE; }
bool stream_active(void) { return state != IDLE; }
void stream_start(const AudioDecoder *decoder) {
    model = decoder;
    model->begin();
    state = LENGTH;
    total = received = shift = 0;
    crc = UINT32_MAX;
}
int stream_byte(uint8_t b) {
    if (state == LENGTH) {
        if (total + b > model->max_samples) {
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
        model->sample(b);
        if (!--left)
            state = LENGTH;
    } else if (state == CHECKSUM) {
        received |= (uint32_t)b << shift;
        shift += 8;
        if (shift == 32) {
            stream_cancel();
            return received == ~crc && total >= model->min_samples ? model->finish() : 0;
        }
    }
    return -1;
}
