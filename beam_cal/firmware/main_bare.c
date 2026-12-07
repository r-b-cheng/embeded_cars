/*
 * beam_cal bare-metal build for this machine (no TivaWare dependency).
 *
 * Register-level TM4C123GH6PM firmware: 16 MHz PIOSC, UART0 on the ICDI
 * virtual COM port, SG90 on PC7/WT1B, HC-SR04 TRIG on PA2 and ECHO on PB2.
 * SysTick is used as a free-running 24-bit down counter for microsecond
 * timing; no interrupts at all. Output format matches firmware/main.c.
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define BIT(n)          (UINT32_C(1) << (n))
#define REG(base, off)  (*(volatile uint32_t *)((base) + (off)))

#define SYSCTL          UINT32_C(0x400FE000)
#define GPIO_A          UINT32_C(0x40004000)
#define GPIO_B          UINT32_C(0x40005000)
#define GPIO_C          UINT32_C(0x40006000)
#define GPIO_F          UINT32_C(0x40025000)
#define WT1             UINT32_C(0x40037000)
#define UART0           UINT32_C(0x4000C000)
#define SYSTICK         UINT32_C(0xE000E010)

#define GPIO_DATA(p, m) REG((p), ((m) << 2))
#define GPIO_DIR(p)     REG((p), 0x400u)
#define GPIO_AFSEL(p)   REG((p), 0x420u)
#define GPIO_PUR(p)     REG((p), 0x510u)
#define GPIO_DEN(p)     REG((p), 0x51Cu)
#define GPIO_AMSEL(p)   REG((p), 0x528u)
#define GPIO_PCTL(p)    REG((p), 0x52Cu)

#define GPIO_CLOCKS     (BIT(0) | BIT(1) | BIT(2) | BIT(5)) /* A, B, C, F */
#define WT1_CLOCK       BIT(1)
#define UART0_CLOCK     BIT(0)

#define TRIG            BIT(2)          /* PA2 */
#define ECHO            BIT(2)          /* PB2 */
#define SIGNAL          BIT(7)          /* PC7 */
#define LED_GREEN       BIT(3)          /* PF3 */

#define TIMER_B_ENABLE  BIT(8)
#define TICKS_PER_US    16u
#define FRAME_LOAD      (20000u * TICKS_PER_US - 1u)
#define TICKS_24        UINT32_C(0x00FFFFFF)

#define ECHO_TIMEOUT_TICKS (30000u * TICKS_PER_US)
#define MIN_ECHO_US     116u
#define MAX_ECHO_US     23320u

#define SERVO_CENTER_US 1500u
#define SERVO_MIN_US    1000u
#define SERVO_MAX_US    2000u

#define MIN_DEG         (-45)
#define MAX_DEG         45
#define STEP_DEG        2
#define SAMPLES_PER_DEG 20
#define PERIOD_MS       70u
#define SETTLE_MS       150u
#define FIRST_SETTLE_MS 500u

static uint32_t sweep_id;

static uint32_t now_ticks(void)
{
    return REG(SYSTICK, 0x08u) & TICKS_24;
}

static uint32_t elapsed_ticks(uint32_t start)
{
    return (start - now_ticks()) & TICKS_24;
}

static void delay_ms(uint32_t ms)
{
    const uint32_t want = ms * 1000u * TICKS_PER_US;
    const uint32_t start = now_ticks();
    while (elapsed_ticks(start) < want) {
    }
}

static void uart_putc(char c)
{
    while ((REG(UART0, 0x018u) & BIT(5)) != 0u) {
    }
    REG(UART0, 0x000u) = (uint32_t)(uint8_t)c;
}

static void put_text(const char *text)
{
    while (*text != '\0') {
        uart_putc(*text++);
    }
}

static void put_line(const char *line)
{
    put_text(line);
    put_text("\r\n");
}

static int uart_getc(void)
{
    if ((REG(UART0, 0x018u) & BIT(4)) != 0u) {
        return -1;
    }
    return (int)(REG(UART0, 0x000u) & 0xFFu);
}

static void pulse_set_us(uint32_t us)
{
    REG(WT1, 0x034u) = FRAME_LOAD - us * TICKS_PER_US;
}

static void servo_set_mdeg(int32_t mdeg)
{
    int32_t pulse = (int32_t)SERVO_CENTER_US + (mdeg * 100) / 9000;
    if (pulse < (int32_t)SERVO_MIN_US) {
        pulse = (int32_t)SERVO_MIN_US;
    }
    if (pulse > (int32_t)SERVO_MAX_US) {
        pulse = (int32_t)SERVO_MAX_US;
    }
    pulse_set_us((uint32_t)pulse);
}

static int echo_level(void)
{
    return (GPIO_DATA(GPIO_B, ECHO) != 0u) ? 1 : 0;
}

static int measure_once(int32_t *distance_mm, uint32_t *echo_us)
{
    *distance_mm = -1;
    *echo_us = 0u;

    if (echo_level()) {
        return 0;
    }

    /* The module on this bench needs a longer high than the 10 us minimum;
     * 1 ms reliably triggers it and still leaves plenty of the 70 ms slot. */
    GPIO_DATA(GPIO_A, TRIG) = TRIG;
    uint32_t start = now_ticks();
    while (elapsed_ticks(start) < 1000u * TICKS_PER_US) {
    }
    GPIO_DATA(GPIO_A, TRIG) = 0u;

    start = now_ticks();
    while (!echo_level()) {
        if (elapsed_ticks(start) > ECHO_TIMEOUT_TICKS) {
            return 0;
        }
    }
    const uint32_t rise = now_ticks();
    while (echo_level()) {
        if (elapsed_ticks(rise) > ECHO_TIMEOUT_TICKS) {
            return 0;
        }
    }
    const uint32_t fall = now_ticks();
    const uint32_t ticks = (rise - fall) & TICKS_24;
    const uint32_t us = ticks / TICKS_PER_US;

    *echo_us = us;
    if (us < MIN_ECHO_US || us > MAX_ECHO_US) {
        return 0;
    }
    /* mm = ticks/16 us * 0.1715 mm/us = ticks * 343 / 32000 */
    *distance_mm = (int32_t)((ticks * 343u + 16000u) / 32000u);
    return 1;
}

static int angle_count(void)
{
    return (MAX_DEG - MIN_DEG) / STEP_DEG + 1;
}

static void print_parameters(void)
{
    char line[128];
    (void)snprintf(line, sizeof line,
                   "# PARAM range=%d..%d step=%d samples=%d period_ms=%u "
                   "settle_ms=%u angles=%d center_us=%d per_deg_us=11.11",
                   MIN_DEG, MAX_DEG, STEP_DEG, SAMPLES_PER_DEG,
                   (unsigned)PERIOD_MS, (unsigned)SETTLE_MS,
                   angle_count(), (int)SERVO_CENTER_US);
    put_line(line);
}

static void run_sweep(void)
{
    char line[96];
    unsigned sample_index = 0u;
    unsigned emitted = 0u;
    bool first = true;

    ++sweep_id;
    (void)snprintf(line, sizeof line, "#START %u 0", (unsigned)sweep_id);
    put_line(line);

    for (int deg = MIN_DEG; deg <= MAX_DEG; deg += STEP_DEG) {
        const int32_t mdeg = (int32_t)deg * 1000;
        servo_set_mdeg(mdeg);
        delay_ms(first ? FIRST_SETTLE_MS : SETTLE_MS);
        first = false;

        for (int k = 0; k < SAMPLES_PER_DEG; ++k) {
            const uint32_t slot = now_ticks();
            int32_t mm = -1;
            uint32_t us = 0u;
            const int valid = measure_once(&mm, &us);

            (void)snprintf(line, sizeof line, "S %u %u %ld %d %lu %ld",
                           (unsigned)sweep_id, sample_index, (long)mdeg,
                           valid, (unsigned long)us, (long)mm);
            put_line(line);
            ++sample_index;
            ++emitted;

            const uint32_t elapsed = elapsed_ticks(slot) / TICKS_PER_US / 1000u;
            if (elapsed < PERIOD_MS) {
                delay_ms(PERIOD_MS - elapsed);
            }
        }
    }

    servo_set_mdeg(0);
    delay_ms(300u);
    (void)snprintf(line, sizeof line, "#END %u 0 %u",
                   (unsigned)sweep_id, emitted);
    put_line(line);
}

static void run_single(void)
{
    char line[96];
    int32_t mm = -1;
    uint32_t us = 0u;
    servo_set_mdeg(0);
    delay_ms(200u);
    const int valid = measure_once(&mm, &us);
    (void)snprintf(line, sizeof line, "S 0 0 0 %d %lu %ld",
                   valid, (unsigned long)us, (long)mm);
    put_line(line);
}

static void run_diag(void)
{
    char line[128];
    for (int i = 0; i < 3; ++i) {
        const int idle = echo_level();
        const uint32_t high_start = now_ticks();
        GPIO_DATA(GPIO_A, TRIG) = TRIG;
        while (elapsed_ticks(high_start) < 1000u * TICKS_PER_US) {
        }
        const uint32_t high_ticks = elapsed_ticks(high_start);
        const int pa2 = (GPIO_DATA(GPIO_A, TRIG) != 0u) ? 1 : 0;
        GPIO_DATA(GPIO_A, TRIG) = 0u;
        const int pa2_lo = (GPIO_DATA(GPIO_A, TRIG) != 0u) ? 1 : 0;

        uint32_t start = now_ticks();
        while (!echo_level()) {
            if (elapsed_ticks(start) > ECHO_TIMEOUT_TICKS) {
                break;
            }
        }
        const int rise = echo_level();
        uint32_t width = 0u;
        if (rise) {
            const uint32_t at_rise = now_ticks();
            const uint32_t at_wait = now_ticks();
            while (echo_level()) {
                if (elapsed_ticks(at_wait) > ECHO_TIMEOUT_TICKS) {
                    break;
                }
            }
            width = (at_rise - now_ticks()) & TICKS_24;
        }
        (void)snprintf(line, sizeof line,
                       "D %d idle=%d pa2=%d pa2_lo=%d high_ticks=%lu rise=%d "
                       "width_ticks=%lu width_us=%lu",
                       i, idle, pa2, pa2_lo, (unsigned long)high_ticks,
                       rise, (unsigned long)width,
                       (unsigned long)(width / TICKS_PER_US));
        put_line(line);
        delay_ms(100u);
    }
}

static void board_init(void)
{
    REG(SYSCTL, 0x608u) |= GPIO_CLOCKS;
    REG(SYSCTL, 0x618u) |= UART0_CLOCK;
    REG(SYSCTL, 0x65Cu) |= WT1_CLOCK;
    while ((REG(SYSCTL, 0xA08u) & GPIO_CLOCKS) != GPIO_CLOCKS) {
    }
    while ((REG(SYSCTL, 0xA18u) & UART0_CLOCK) == 0u) {
    }
    while ((REG(SYSCTL, 0xA5Cu) & WT1_CLOCK) == 0u) {
    }

    /* UART0 PA0/PA1, 115200 8N1 at 16 MHz */
    GPIO_AMSEL(GPIO_A) &= ~(BIT(0) | BIT(1) | TRIG);
    GPIO_AFSEL(GPIO_A) |= BIT(0) | BIT(1);
    GPIO_AFSEL(GPIO_A) &= ~TRIG;
    GPIO_PCTL(GPIO_A) = (GPIO_PCTL(GPIO_A) & ~UINT32_C(0xFF)) | UINT32_C(0x11);
    GPIO_DEN(GPIO_A) |= BIT(0) | BIT(1) | TRIG;
    GPIO_DIR(GPIO_A) |= TRIG;
    GPIO_DATA(GPIO_A, TRIG) = 0u;
    REG(UART0, 0x030u) = 0u;
    REG(UART0, 0x024u) = 8u;             /* IBRD: 16 MHz / (16 * 115200) */
    REG(UART0, 0x028u) = 44u;            /* FBRD: 0.6806 * 64 */
    REG(UART0, 0x02Cu) = 0x70u;          /* 8N1 + FIFO */
    REG(UART0, 0x030u) = 0x301u;         /* UARTEN | TXE | RXE */

    /* HC-SR04 ECHO PB2 input with pull-up */
    GPIO_AMSEL(GPIO_B) &= ~ECHO;
    GPIO_AFSEL(GPIO_B) &= ~ECHO;
    GPIO_DIR(GPIO_B) &= ~ECHO;
    GPIO_PUR(GPIO_B) |= ECHO;
    GPIO_DEN(GPIO_B) |= ECHO;

    /* SG90 PC7 / WT1CCP1 / WT1B */
    GPIO_AMSEL(GPIO_C) &= ~SIGNAL;
    GPIO_AFSEL(GPIO_C) &= ~SIGNAL;
    GPIO_PCTL(GPIO_C) = (GPIO_PCTL(GPIO_C) & ~(UINT32_C(0xF) << 28)) |
                        (UINT32_C(7) << 28);
    GPIO_DATA(GPIO_C, SIGNAL) = 0u;
    GPIO_DIR(GPIO_C) |= SIGNAL;
    GPIO_DEN(GPIO_C) |= SIGNAL;

    /* status LED optional */
    GPIO_AMSEL(GPIO_F) &= ~LED_GREEN;
    GPIO_AFSEL(GPIO_F) &= ~LED_GREEN;
    GPIO_DIR(GPIO_F) |= LED_GREEN;
    GPIO_DEN(GPIO_F) |= LED_GREEN;
    GPIO_DATA(GPIO_F, LED_GREEN) = 0u;

    REG(WT1, 0x00Cu) = 0u;
    REG(WT1, 0x000u) = 4u;               /* split pair */
    REG(WT1, 0x008u) = BIT(10) | BIT(3) | 2u;
    REG(WT1, 0x02Cu) = FRAME_LOAD;
    REG(WT1, 0x03Cu) = 0u;
    REG(WT1, 0x044u) = 0u;
    pulse_set_us(SERVO_CENTER_US);
    GPIO_AFSEL(GPIO_C) |= SIGNAL;
    REG(WT1, 0x00Cu) |= TIMER_B_ENABLE;

    /* SysTick: free-running 24-bit down counter, no interrupt */
    REG(SYSTICK, 0x04u) = TICKS_24;
    REG(SYSTICK, 0x08u) = 0u;
    REG(SYSTICK, 0x00u) = BIT(2) | BIT(0);
}

int main(void)
{
    board_init();
    GPIO_DATA(GPIO_F, LED_GREEN) = LED_GREEN;

    delay_ms(50u);
    put_line("#BEAMCAL 1 firmware=beam_cal_bare");
    put_line("# Output: S <sweep> <sample> <angle_mdeg> <valid> <echo_us> <distance_mm>");
    put_line("# commands: s=sweep  t=single  d=diag  c=center  h=help  ?=parameters");
    print_parameters();
    put_line("#READY");

    char line[32];
    unsigned length = 0u;

    for (;;) {
        const int c = uart_getc();
        if (c < 0) {
            continue;
        }
        if (c == '\r' || c == '\n') {
            line[length] = '\0';
            if (line[0] == 's' || line[0] == 'S') {
                run_sweep();
                put_line("#READY");
            } else if (line[0] == 't' || line[0] == 'T') {
                run_single();
                put_line("#READY");
            } else if (line[0] == 'd' || line[0] == 'D') {
                run_diag();
                put_line("#READY");
            } else if (line[0] == 'c' || line[0] == 'C') {
                servo_set_mdeg(0);
                put_line("#CENTER");
            } else if (line[0] == 'h' || line[0] == 'H') {
                put_line("# commands: s=sweep  t=single  d=diag  c=center  h=help  ?=parameters");
            } else if (line[0] == '?') {
                print_parameters();
            } else if (line[0] != '\0') {
                put_line("#ERR unknown command");
            }
            length = 0u;
        } else if (c == '\b' || c == 0x7f) {
            if (length > 0u) {
                --length;
            }
        } else if (length + 1u < sizeof line) {
            line[length++] = (char)c;
        }
    }
}
