#include <errno.h>
#include <stddef.h>
#include <stdint.h>

/* The patrol protocol links newlib-nano. Bound its heap separately from the stack. */
extern char _voice_heap_start[], _voice_heap_end[];
static intptr_t used;
unsigned voice_heap_high_water;

void *_sbrk(ptrdiff_t increment) {
    intptr_t capacity = (intptr_t)_voice_heap_end - (intptr_t)_voice_heap_start;
    if (increment < -used || increment > capacity - used) {
        errno = ENOMEM;
        return (void *)-1;
    }
    char *previous = _voice_heap_start + used;
    used += increment;
    if ((unsigned)used > voice_heap_high_water)
        voice_heap_high_water = (unsigned)used;
    return previous;
}
