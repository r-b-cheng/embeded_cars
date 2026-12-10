#ifndef VOICE_BOARD_CYCLES_H
#define VOICE_BOARD_CYCLES_H
#include <stdint.h>
static inline uint32_t board_cycles(void) {
    return *(volatile uint32_t *)0xe0001004;
}
void record_frame(uint32_t elapsed);
#endif
