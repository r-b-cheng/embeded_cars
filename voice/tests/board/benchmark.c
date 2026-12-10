/* The ICDI virtual COM port feeds the production radio parser and controller.
   No actuator pins are configured. Report only after the timed request. */
#include "control.h"
#include "cycles.h"
#include "protocol.h"
#include "radio.h"
#include "radio_uart.h"
#include "voice.h"
#include "inc/hw_memmap.h"
#include "driverlib/fpu.h"
#include "driverlib/gpio.h"
#include "driverlib/interrupt.h"
#include "driverlib/pin_map.h"
#include "driverlib/sysctl.h"
#include "driverlib/systick.h"
#include "driverlib/uart.h"
#include <stdio.h>

static Car car;
static volatile uint32_t ms;
/* One timestamp per byte in the production 512-byte RX ring. The host
   rejects a run if the driver reports any lost bytes. */
static volatile uint32_t rx_times[512];
static unsigned written, consumed;
static uint32_t current_rx, last_audio_rx, tail_rx, classified, delivered;
static uint32_t frame_cycles[VOICE_MAX_SAMPLES / 128 + 1];
static unsigned nframes;
static int label;
static char action;
static bool classified_pending, report_pending;
static uint32_t report_at;

static void tick(void) { ++ms; }
void record_frame(uint32_t elapsed) { frame_cycles[nframes++] = elapsed; }

int32_t __real_UARTCharGetNonBlocking(uint32_t);
int32_t __wrap_UARTCharGetNonBlocking(uint32_t base) {
    int32_t value = __real_UARTCharGetNonBlocking(base);
    if (value >= 0) rx_times[written++ % 512] = board_cycles();
    return value;
}
void __real_radio_byte(char, uint32_t);
void __wrap_radio_byte(char byte, uint32_t now) {
    current_rx = rx_times[consumed++ % 512];
    __real_radio_byte(byte, now);
}
void __real_voice_begin(void);
void __wrap_voice_begin(void) {
    /* A cancelled clip has no result report to drain its partial frame log. */
    nframes = 0;
    report_pending = false;
    __real_voice_begin();
}
void __real_voice_sample(uint8_t);
void __wrap_voice_sample(uint8_t byte) {
    last_audio_rx = current_rx;
    __real_voice_sample(byte);
}
int __real_voice_finish(void);
int __wrap_voice_finish(void) {
    tail_rx = current_rx;
    label = __real_voice_finish();
    classified = board_cycles();
    classified_pending = true;
    return label;
}
void __real_apply_request(Car *, const Request *, uint32_t);
void __wrap_apply_request(Car *vehicle, const Request *request, uint32_t now) {
    uint32_t entry = board_cycles();
    if (classified_pending) {
        delivered = entry;
        action = request->action;
        classified_pending = false;
        report_pending = true;
        report_at = now;
    }
    __real_apply_request(vehicle, request, now);
}
static void put(const char *s) {
    while (*s) UARTCharPut(UART0_BASE, *s++);
}
static void report(void) {
    char line[120];
    snprintf(line, sizeof line, "#RESULT %lu %d %c %c %lu %lu %lu %lu %u\n",
             (unsigned long)SysCtlClockGet(), label, action, car.command, car.uart_errors,
             (unsigned long)(classified - last_audio_rx), (unsigned long)(classified - tail_rx),
             (unsigned long)(delivered - tail_rx), nframes);
    put(line);
    put("#FRAMES");
    for (unsigned i = 0; i < nframes; ++i) {
        snprintf(line, sizeof line, " %lu", (unsigned long)frame_cycles[i]);
        put(line);
    }
    put("\n");
    nframes = 0;
    report_pending = false;
}
int main(void) {
    FPUEnable();
    SysCtlClockSet(SYSCTL_SYSDIV_2_5 | SYSCTL_USE_PLL | SYSCTL_OSC_MAIN | SYSCTL_XTAL_16MHZ);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOA);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_UART0);
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOA) ||
           !SysCtlPeripheralReady(SYSCTL_PERIPH_UART0)) {}
    GPIOPinConfigure(GPIO_PA0_U0RX);
    GPIOPinConfigure(GPIO_PA1_U0TX);
    GPIOPinTypeUART(GPIO_PORTA_BASE, GPIO_PIN_0 | GPIO_PIN_1);
    *(volatile uint32_t *)0xe000edfc |= 1u << 24; /* DEMCR.TRCENA */
    *(volatile uint32_t *)0xe0001000 |= 1;        /* DWT_CTRL.CYCCNTENA */
    radio_uart_init(SysCtlClockGet());
    SysTickPeriodSet(SysCtlClockGet() / 1000);
    SysTickIntRegister(tick);
    SysTickIntEnable();
    SysTickEnable();
    IntMasterEnable();
    car.command = 'S';
    car.sonar_stop_only = true;
    radio_init(&car, NULL);
    put("#VOICE_BOARD_TIMING 1\n");
    for (;;) {
        radio_uart_service(&car, ms);
        if (report_pending && ms - report_at >= 60) report();
    }
}
