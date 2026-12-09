#ifndef EGG_DISPLAY_H
#define EGG_DISPLAY_H
#include <stdint.h>
void egg_display_init(void);
void egg_display_tick(uint32_t now);
void egg_display_result(int label);
#endif
