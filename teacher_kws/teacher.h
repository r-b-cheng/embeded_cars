#ifndef TEACHER_KWS_H
#define TEACHER_KWS_H
#include <stdint.h>
enum { TEACHER_SAMPLE_RATE = 8000, TEACHER_MIN_SAMPLES = 16000, TEACHER_MAX_SAMPLES = 40000 };
enum TeacherResult { TEACHER_UNKNOWN = 0, TEACHER_MATCH = 1, TEACHING_ASSISTANT_MATCH = 2 };
/* One single-channel utterance at a time. Begin before adding samples. */
void teacher_begin(void);
void teacher_sample(uint8_t mulaw);
void teacher_sample_pcm16(int16_t sample);
/* The calibrated duration range is (2,5] seconds, including padding.
   Repeated finish calls return the same result until the next begin. */
enum TeacherResult teacher_finish(void);
#endif
