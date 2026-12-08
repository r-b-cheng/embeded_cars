#include "../internal.h"
/* Dataset construction needs only the frontend before the first fit. */
enum TeacherResult teacher_predict(const int8_t input[TEACHER_DIM]) {
    (void)input;
    return TEACHER_UNKNOWN;
}
