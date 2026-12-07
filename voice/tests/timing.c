#include "protocol.h"
#include "voice.h"
#include <stdint.h>

#include "driverlib/systick.h"
/* Emulated SysTick uses the same 80 MHz reference as the patrol harness. */
extern volatile uint32_t clock_ms;
volatile uint32_t finish_peak_us, frame_peak_us, dispatch_peak_us, finish_calls;
static uint32_t finish_started;
static bool in_command;
int __real_voice_finish(void);
void __real_voice_sample(uint8_t);
static uint32_t micros(void) {
    uint32_t ms, sub;
    do {
        ms = clock_ms;
        sub = SysTickValueGet();
    } while (ms != clock_ms);
    return ms * 1000 + (79999 - sub) / 80;
}
int __wrap_voice_finish(void) {
    uint32_t start = micros();
    finish_started = start;
    in_command = true;
    int k = __real_voice_finish();
    uint32_t elapsed = micros() - start;
    if (elapsed > finish_peak_us)
        finish_peak_us = elapsed;
    ++finish_calls;
    return k;
}
void __wrap_voice_sample(uint8_t b) {
    uint32_t start = micros();
    __real_voice_sample(b);
    uint32_t elapsed = micros() - start;
    if (elapsed > frame_peak_us)
        frame_peak_us = elapsed;
}

void __real_apply_request(Car *, const Request *, uint32_t);
void __wrap_apply_request(Car *car, const Request *r, uint32_t now) {
    __real_apply_request(car, r, now);
    if (in_command) {
        uint32_t elapsed = micros() - finish_started;
        if (elapsed > dispatch_peak_us)
            dispatch_peak_us = elapsed;
        in_command = false;
    }
}
