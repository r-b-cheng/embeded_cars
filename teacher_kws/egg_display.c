#include <stdbool.h>
#include "egg_display.h"
#include "teacher.h"
#include "inc/hw_memmap.h"
#include "inc/hw_types.h"
#include "driverlib/gpio.h"
#include "driverlib/sysctl.h"
#include "egg_text.inc"

#define CS  GPIO_PIN_1  /* PB1 */
#define DC  GPIO_PIN_6  /* PC6 */
#define RST GPIO_PIN_5  /* PE5 */
#define CLK GPIO_PIN_2  /* PD2; PD0 is strapped to motor PWM PB6 */
#define DIN GPIO_PIN_3  /* PD3 */
enum { WIDTH = 128, HEIGHT = 160, CAPTION_TOP = 40, CAPTION_HEIGHT = 80 };
static unsigned row, init_step;
static uint32_t deadline;
static int caption;

static void byte(uint8_t value) {
    /* Masked APB GPIO writes change only CLK and DIN. SPI mode 0, MSB first. */
    for (unsigned bit = 0; bit < 8; bit++, value <<= 1) {
        HWREG(GPIO_PORTD_BASE + ((CLK | DIN) << 2)) = (value & 0x80) ? DIN : 0;
        HWREG(GPIO_PORTD_BASE + (CLK << 2)) = CLK;
    }
    HWREG(GPIO_PORTD_BASE + (CLK << 2)) = 0;
}

static void begin_command(uint8_t op) {
    GPIOPinWrite(GPIO_PORTB_BASE, CS, 0);
    GPIOPinWrite(GPIO_PORTC_BASE, DC, 0);
    byte(op);
    GPIOPinWrite(GPIO_PORTC_BASE, DC, DC);
}

static void command(uint8_t op, const uint8_t *data, unsigned count) {
    begin_command(op);
    for (unsigned i = 0; i < count; i++) byte(data[i]);
    GPIOPinWrite(GPIO_PORTB_BASE, CS, CS);
}

static void draw_row(unsigned y) {
    const uint8_t xs[] = {0, 2, 0, WIDTH + 1};
    const uint8_t ys[] = {0, y + 1, 0, y + 1};
    command(0x2a, xs, sizeof xs);
    command(0x2b, ys, sizeof ys);
    begin_command(0x2c);
    const uint8_t *bits = 0;
    if (y >= CAPTION_TOP && y < CAPTION_TOP + CAPTION_HEIGHT) {
        if (caption == TEACHER_MATCH) bits = teacher_card[y - CAPTION_TOP];
        if (caption == TEACHING_ASSISTANT_MATCH) bits = assistant_card[y - CAPTION_TOP];
    }
    for (unsigned x = 0; x < WIDTH; x++) {
        uint8_t color = bits && (bits[x / 8] & (0x80u >> (x % 8))) ? 0xff : 0;
        byte(color);
        byte(color);
    }
    GPIOPinWrite(GPIO_PORTB_BASE, CS, CS);
}

void egg_display_init(void) {
    const uint32_t ports[] = {SYSCTL_PERIPH_GPIOB, SYSCTL_PERIPH_GPIOC,
                              SYSCTL_PERIPH_GPIOD, SYSCTL_PERIPH_GPIOE};
    for (unsigned i = 0; i < sizeof ports / sizeof ports[0]; i++) {
        SysCtlPeripheralEnable(ports[i]);
        while (!SysCtlPeripheralReady(ports[i])) {}
    }
    GPIOPinTypeGPIOOutput(GPIO_PORTB_BASE, CS);
    GPIOPinTypeGPIOOutput(GPIO_PORTC_BASE, DC);
    GPIOPinTypeGPIOOutput(GPIO_PORTD_BASE, CLK | DIN);
    GPIOPinTypeGPIOOutput(GPIO_PORTE_BASE, RST);
    GPIOPinWrite(GPIO_PORTB_BASE, CS, CS);
    GPIOPinWrite(GPIO_PORTD_BASE, CLK | DIN, 0);
    GPIOPinWrite(GPIO_PORTE_BASE, RST, 0);
}

void egg_display_result(int label) {
    caption = label;
    row = 0;
}

void egg_display_tick(uint32_t now) {
    /* Reset and sleep-out delays are deadlines, not stalls in the car control loop. */
    if (init_step < 7) {
        if ((int32_t)(now - deadline) < 0) return;
        switch (init_step++) {
        case 0: deadline = now + 10; break;
        case 1: GPIOPinWrite(GPIO_PORTE_BASE, RST, RST); deadline = now + 150; break;
        case 2: command(0x01, 0, 0); deadline = now + 150; break;
        case 3: command(0x11, 0, 0); deadline = now + 150; break;
        case 4:
            command(0x3a, (const uint8_t[]){0x05}, 1);
            command(0x36, (const uint8_t[]){0x00}, 1);
            command(0x13, 0, 0);
            deadline = now + 10;
            break;
        case 5: command(0x29, 0, 0); deadline = now + 20; break;
        case 6: break; /* Display-on settling time has elapsed. */
        }
        return;
    }
    if (row < HEIGHT) draw_row(row++);
}
