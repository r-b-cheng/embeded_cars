/* Accept one utterance as PCM16LE, either from a file or stdin. */
#include "../teacher.h"
#include <stdio.h>
int main(int argc, char **argv) {
    if (argc > 2) {
        fputs("usage: predict-linux [mono-8000hz.pcm]\n", stderr);
        return 2;
    }
    FILE *in = argc == 2 ? fopen(argv[1], "rb") : stdin;
    if (!in) {
        perror("PCM input");
        return 2;
    }
    teacher_begin();
    int low, high;
    while ((low = fgetc(in)) != EOF) {
        if ((high = fgetc(in)) == EOF) {
            fputs("incomplete PCM16 sample\n", stderr);
            return 2;
        }
        int word = low | (high << 8);
        teacher_sample_pcm16((int16_t)(word >= 32768 ? word - 65536 : word));
    }
    if (ferror(in)) {
        perror("PCM input");
        return 2;
    }
    if (argc == 2)
        fclose(in);
    const char *const names[] = {"UNKNOWN", "BEST_TEACHER", "BEST_TEACHING_ASSISTANT"};
    puts(names[teacher_finish()]);
    return 0;
}
