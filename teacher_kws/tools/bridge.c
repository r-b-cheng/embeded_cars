#include "../internal.h"
int describe(const uint8_t *wire, unsigned n, int8_t *out) {
    teacher_begin();
    for (unsigned i = 0; i < n; ++i)
        teacher_sample(wire[i]);
    return teacher_descriptor(out);
}
int recognize(const uint8_t *wire, unsigned n) {
    teacher_begin();
    for (unsigned i = 0; i < n; ++i)
        teacher_sample(wire[i]);
    return teacher_finish();
}
