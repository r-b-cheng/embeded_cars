#include "voice.h"
#include "weights.inc"
#include "gate_weights.inc"
#include <string.h>

static int8_t activate(int32_t sum, float scale) {
    float x = sum * scale;
    return x <= 0 ? 0 : x >= 127 ? 127 : (int8_t)(x + 0.5f);
}

static int dot(const int8_t *a, const int8_t *b, unsigned n) {
    int sum = 0;
#if defined(__ARM_FEATURE_DSP)
    // All dot products have lengths divisible by four. Widen byte pairs for SMLAD.
    for (unsigned k = 0; k < n; k += 4) {
        uint32_t x, y, xe, ye, xo, yo;
        memcpy(&x, a + k, 4);
        memcpy(&y, b + k, 4);
        __asm__("sxtb16 %0,%1" : "=r"(xe) : "r"(x));
        __asm__("sxtb16 %0,%1" : "=r"(ye) : "r"(y));
        __asm__("sxtb16 %0,%1,ror #8" : "=r"(xo) : "r"(x));
        __asm__("sxtb16 %0,%1,ror #8" : "=r"(yo) : "r"(y));
        __asm__("smlad %0,%1,%2,%0" : "+r"(sum) : "r"(xe), "r"(ye));
        __asm__("smlad %0,%1,%2,%0" : "+r"(sum) : "r"(xo), "r"(yo));
    }
#else
    for (unsigned k = 0; k < n; ++k)
        sum += a[k] * b[k];
#endif
    return sum;
}

int voice_scores(const int8_t input[VOICE_INPUTS], float *margin, float *known_gap) {
    // Zero border supplies SAME padding. Reuse the depthwise row immediately.
    static int8_t first[VOICE_STEPS + 4][32];
    int32_t sums[5];
    for (int j = 0; j < 5; j++)
        sums[j] = b3[j];
    for (int t = 0; t < VOICE_STEPS; t++) {
        int begin = t ? 0 : 1, end = t + 1 == VOICE_STEPS ? 2 : 3;
        for (int h = 0; h < 32; h++) {
            int32_t sum = b0[h] + dot(input + (t + begin - 1) * VOICE_BANDS,
                                      w0 + (3 * h + begin) * VOICE_BANDS, (end - begin) * VOICE_BANDS);
            first[t + 2][h] = activate(sum, s0);
        }
    }
    for (int group = 0; group < 4; group++) {
        int pooled[48] = {0};
        for (int t = group * 6; t < group * 6 + 6; t++) {
            int8_t row[32];
            for (int h = 0; h < 32; h++) {
                int sum = b1[h];
                for (int k = 0; k < 5; k++)
                    sum += first[t + k][h] * w1[5 * h + k];
                row[h] = activate(sum, s1);
            }
            for (int h = 0; h < 48; h++)
                pooled[h] += activate(b2[h] + dot(row, w2 + 32 * h, 32), s2);
        }
        for (int h = 0; h < 48; h++) {
            int value = (pooled[h] + 3) / 6;
            for (int j = 0; j < 5; j++)
                sums[j] += value * w3[j * 192 + group * 48 + h];
        }
    }
    int best = 0;
    float top = -1e30f, second = -1e30f;
    for (int j = 0; j < 5; j++) {
        float s = sums[j] * s3;
        if (s > top) {
            second = top;
            top = s;
            best = j;
        } else if (s > second)
            second = s;
    }
    *margin = top - second;
    *known_gap = top - sums[0] * s3;
    if (best == 2) {
        int8_t h[64];
        for (int j = 0; j < 64; j++)
            h[j] = activate(b4[j] + dot(input + 480, w4 + j * 320, 320), s4);
        float left = (b5[0] + dot(h, w5, 64)) * s5, right = (b5[1] + dot(h, w5 + 64, 64)) * s5;
        float gap = left > right ? left - right : right - left;
        // Independent direction confidence also has to clear the rejection threshold.
        if (gap < *margin)
            *margin = gap;
        return left > right ? LEFT90 : RIGHT90;
    }
    return best < 2 ? best : best + 1;
}

int voice_predict(const int8_t input[VOICE_INPUTS], float *margin) {
    float known_gap;
    return voice_scores(input, margin, &known_gap);
}

/* Pair the 24 whole-phrase frames before a small binary verifier. Its only
   possible effect on the five-class model's result is to veto a command. */
int32_t voice_gate_score(const int8_t input[VOICE_INPUTS]) {
    enum { ROWS = VOICE_STEPS / 2, INPUTS = ROWS * VOICE_BANDS };
    int8_t pairs[INPUTS], hidden[32];
    for (unsigned t = 0; t < ROWS; ++t) {
        const int8_t *row = input + 2 * t * VOICE_BANDS;
        for (unsigned k = 0; k < VOICE_BANDS; ++k)
            pairs[t * VOICE_BANDS + k] = row[k] + row[VOICE_BANDS + k];
    }
    for (unsigned h = 0; h < sizeof hidden; ++h)
        hidden[h] = activate(gate_b[h] + dot(pairs, gate_w + h * INPUTS, INPUTS), gate_scale);
    return dot(hidden, gate_out, sizeof hidden);
}

int voice_finish(void) {
    int8_t input[VOICE_INPUTS];
    float margin, known_gap;
    if (!voice_features(input))
        return UNKNOWN;
    int label = voice_scores(input, &margin, &known_gap);
    float min_known = label == STOP ? stop_known_margin : motion_known_margin;
    if (label == UNKNOWN || margin < reject_margin || known_gap < min_known)
        return UNKNOWN;
    return voice_gate_score(input) >= gate_threshold ? label : UNKNOWN;
}
