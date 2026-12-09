#include "../teacher.h"
#include <stdint.h>
#define REG(a) (*(volatile uint32_t *)(a))
volatile uint32_t length, command_id, completed, result_label, tail_ticks;
int main(void) {
    REG(0xe000ed88) |= 0x00f00000;
    __asm__ volatile("dsb\nisb" ::: "memory");
    REG(0xe000e014) = 0x00ffffff;
    REG(0xe000e018) = 0;
    REG(0xe000e010) = 5;
    for (;;) {
        unsigned task = command_id;
        if (task == completed)
            continue;
        unsigned n = length;
        const uint8_t *test_audio = (const uint8_t *)0x30000;
        teacher_begin();
        for (unsigned i = 0; i < n; ++i)
            teacher_sample(test_audio[i]);
        uint32_t start = REG(0xe000e018);
        result_label = teacher_finish();
        tail_ticks = (start - REG(0xe000e018)) & 0x00ffffff;
        completed = task;
    }
}
