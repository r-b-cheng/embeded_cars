#ifndef CAR_VOICE_H
#define CAR_VOICE_H
#include <stdint.h>
enum {
    VOICE_MAX_SAMPLES = 16000,
    VOICE_BANDS = 20,
    VOICE_STEPS = 24,
    VOICE_INPUTS = VOICE_BANDS * (VOICE_STEPS + 16),
    VOICE_CLASSES = 6
};
enum VoiceLabel { UNKNOWN, STRAIGHT, LEFT90, RIGHT90, REVERSE, STOP };
void voice_begin(void);
void voice_sample(uint8_t mulaw);
int voice_features(int8_t out[VOICE_INPUTS]);
int voice_predict(const int8_t input[VOICE_INPUTS], float *margin);
int voice_scores(const int8_t input[VOICE_INPUTS], float *margin, float *known_gap);
int32_t voice_gate_score(const int8_t input[VOICE_INPUTS]);
int voice_finish(void);
#endif
