#ifndef TEACHER_KWS_INTERNAL_H
#define TEACHER_KWS_INTERNAL_H
#include "teacher.h"
enum { TEACHER_BANDS = 20, TEACHER_STEPS = 48, TEACHER_DIM = TEACHER_STEPS * TEACHER_BANDS };
int teacher_descriptor(int8_t out[TEACHER_DIM]);
void teacher_logits(const int8_t input[TEACHER_DIM], int32_t logits[3]);
enum TeacherResult teacher_predict(const int8_t input[TEACHER_DIM]);
#endif
