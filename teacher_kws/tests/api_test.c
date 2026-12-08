#include "../teacher.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

static void silence(unsigned n) {
    while (n--)
        teacher_sample(255);
}

int main(int argc, char **argv) {
    /* Optional teacher and assistant PCM16LE recordings, in label order. */
    const unsigned lengths[] = {0, 1, 959, 960, 15999, 16000, 16001, 39999, 40000, 40001, 100000};
    for (unsigned i = 0; i < sizeof lengths / sizeof lengths[0]; ++i) {
        teacher_begin();
        silence(lengths[i]);
        assert(teacher_finish() == TEACHER_UNKNOWN);
        assert(teacher_finish() == TEACHER_UNKNOWN);
    }
    assert(argc <= 3);
    for (int argument = 1; argument < argc; ++argument) {
        enum TeacherResult expected = argument == 1 ? TEACHER_MATCH : TEACHING_ASSISTANT_MATCH;
        FILE *f = fopen(argv[argument], "rb");
        assert(f);
        for (int repeat = 0; repeat < 2; ++repeat) {
            rewind(f);
            teacher_begin();
            int lo, hi;
            while ((lo = fgetc(f)) != EOF) {
                hi = fgetc(f);
                assert(hi != EOF);
                int word = lo | (hi << 8);
                teacher_sample_pcm16((int16_t)(word >= 32768 ? word - 65536 : word));
            }
            if (repeat) {
                silence(TEACHER_MAX_SAMPLES);
                assert(teacher_finish() == TEACHER_UNKNOWN);
            } else {
                assert(teacher_finish() == expected);
                silence(TEACHER_MAX_SAMPLES);
                assert(teacher_finish() == expected);
            }
        }
        fclose(f);
    }
    puts("Two-phrase API lifecycle and input length checks passed.");
    return 0;
}
