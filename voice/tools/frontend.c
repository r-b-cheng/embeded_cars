#include "../firmware/voice.h"
int extract(const uint8_t *wire, unsigned size, int8_t *features) {
    if (!size || size > VOICE_MAX_SAMPLES)
        return 0;
    voice_begin();
    for (unsigned i = 0; i < size; ++i)
        voice_sample(wire[i]);
    return voice_features(features);
}
