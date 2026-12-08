#include "internal.h"
#include "teacher_weights.inc"
#include <string.h>
static int8_t positive(int value, float scale) {
    float x = value * scale;
    return x <= 0 ? 0 : x >= 127 ? 127 : (int8_t)(x + .5f);
}
static int dot(const int8_t *a, const int8_t *b, unsigned n) {
    int sum = 0;
#if defined(__ARM_FEATURE_DSP)
    for (unsigned i = 0; i < n; i += 4) {
        uint32_t x, y, xe, ye, xo, yo;
        memcpy(&x, a + i, 4);
        memcpy(&y, b + i, 4);
        __asm__("sxtb16 %0,%1" : "=r"(xe) : "r"(x));
        __asm__("sxtb16 %0,%1" : "=r"(ye) : "r"(y));
        __asm__("sxtb16 %0,%1,ror #8" : "=r"(xo) : "r"(x));
        __asm__("sxtb16 %0,%1,ror #8" : "=r"(yo) : "r"(y));
        __asm__("smlad %0,%1,%2,%0" : "+r"(sum) : "r"(xe), "r"(ye));
        __asm__("smlad %0,%1,%2,%0" : "+r"(sum) : "r"(xo), "r"(yo));
    }
#else
    for (unsigned i = 0; i < n; i++)
        sum += a[i] * b[i];
#endif
    return sum;
}
void teacher_logits(const int8_t x[TEACHER_DIM], int32_t scores[3]) {
    int8_t pooled[12 * 32], hidden[48];
    for (int g = 0; g < 12; g++) {
        int totals[32] = {0};
        for (int t = g * 4; t < g * 4 + 4; t++) {
            int begin = t == 0, end = t == TEACHER_STEPS - 1 ? 2 : 3;
            for (int h = 0; h < 32; h++)
                totals[h] += positive(tb0[h] + dot(x + 20 * (t + begin - 1), tw0 + 20 * (3 * h + begin),
                                                   20 * (end - begin)),
                                      ts0);
        }
        for (int h = 0; h < 32; h++)
            pooled[g * 32 + h] = (totals[h] + 2) / 4;
    }
    for (int h = 0; h < 48; h++)
        hidden[h] = positive(tb1[h] + dot(pooled, tw1 + 384 * h, 384), ts1);
    for (int k = 0; k < 3; k++)
        scores[k] = tb2[k] + dot(hidden, tw2 + 48 * k, 48);
}

enum TeacherResult teacher_predict(const int8_t x[TEACHER_DIM]) {
    int32_t s[3];
    teacher_logits(x, s);
    int k = s[1] >= s[2] ? 1 : 2, other = 3 - k;
    if (s[k] - s[0] < known_min[k - 1] || s[k] - s[other] < role_gap || s[k] == s[other])
        return TEACHER_UNKNOWN;
    return k == 1 ? TEACHER_MATCH : TEACHING_ASSISTANT_MATCH;
}
