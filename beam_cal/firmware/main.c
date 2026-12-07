/*
 * beam_cal -- SG90 + HC-SR04 波束标定固件（TM4C123G LaunchPad）
 *
 * 功能：收到串口命令 's' 后，从 -45° 到 +45° 以 2° 步进扫描，
 *       每个角度触发 HC-SR04 20 次，间隔 >= 60 ms，
 *       通过板载 DEBUG USB 虚拟串口（UART0，115200 8N1）逐行输出原始样本。
 *
 * 输出（空白分隔，收到 's' 后）：
 *   #START <sweep_id> <now_ms>
 *   S <sweep_id> <sample_index> <angle_mdeg> <valid> <echo_us> <distance_mm>
 *   #END <sweep_id> <now_ms> <sample_count>
 * valid=1 表示回波宽度在 116..23320 us 内；valid=0 时 echo_us=0、distance_mm=-1。
 * 是否「距离正确」由 PC 端结合已知目标距离判定，固件不猜目标。
 *
 * 串口命令：
 *   s  开始一次完整扫描（阻塞执行，约 70 s）
 *   c  舵机回中 1500 us
 *   h  打印帮助
 *   ?  打印当前参数
 *
 * 复用：
 *   wheel_drive/board_tm4c123g.c  Board_Init() -> 80 MHz、UART0、电机 PWM、WTimer0
 *   library/                       clib_port / clib_ultrasonic 触发
 *   servo_sg90/startup.S + ld      启动代码与链接脚本
 *
 * 不注册 ECHO 边沿中断：主循环里直接轮询 PB2，配合 clib_micros() 计时，
 * 避免依赖动态向量表，逻辑更少、更容易在台架上排查。
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "inc/hw_memmap.h"
#include "driverlib/fpu.h"
#include "driverlib/gpio.h"
#include "driverlib/pin_map.h"
#include "driverlib/sysctl.h"
#include "driverlib/timer.h"

#include "board_tm4c123g.h"
#include "clib_port.h"
#include "clib_ultrasonic.h"
#include "wheel.h"

#include "beam_cal_config.h"

#define ECHO_PORT GPIO_PORTB_BASE
#define ECHO_PIN  GPIO_PIN_2

static uint32_t ticks_us;
static uint32_t sweep_id;

static void enable_periph(uint32_t periph)
{
    SysCtlPeripheralEnable(periph);
    while (!SysCtlPeripheralReady(periph)) {
    }
}

static void put_text(const char *text)
{
    (void)clib_uart_write(CLIB_UART_DEBUG, (const uint8_t *)text,
                          (uint16_t)strlen(text));
}

static void put_line(const char *line)
{
    put_text(line);
    put_text("\r\n");
}

/* Use the free-running wide timer, not the SysTick interrupt, so a broken
 * vector table cannot turn a 70 s sweep into an endless delay. */
static void delay_ms(uint32_t ms)
{
    const uint32_t start = clib_micros();
    const uint32_t want = ms * 1000u;
    while ((uint32_t)(clib_micros() - start) < want) {
    }
}

static uint32_t now_ms(void)
{
    return clib_micros() / 1000u;
}

static uint32_t angle_to_pulse(int32_t mdeg)
{
    int32_t pulse = SERVO_US_CENTER + (mdeg * 100) / 9000;
    if (pulse < SERVO_US_MIN) {
        pulse = SERVO_US_MIN;
    }
    if (pulse > SERVO_US_MAX) {
        pulse = SERVO_US_MAX;
    }
    return (uint32_t)pulse;
}

static void servo_set_us(uint32_t us)
{
    TimerMatchSet(WTIMER1_BASE, TIMER_B, (20000u - us) * ticks_us - 1u);
}

static int echo_level(void)
{
    return (GPIOPinRead(ECHO_PORT, ECHO_PIN) != 0) ? 1 : 0;
}

/* 返回 1 表示得到有效回波；0 表示无回波/超时/回波超界。 */
static int measure_once(int32_t *distance_mm, uint32_t *echo_us)
{
    *distance_mm = -1;
    *echo_us = 0u;

    /* ECHO 空闲应为低；持续为高说明模块未就绪或接线异常，直接判无效。 */
    if (echo_level()) {
        return 0;
    }

    (void)clib_ultra_trigger();

    uint32_t start = clib_micros();
    while (!echo_level()) {
        if ((uint32_t)(clib_micros() - start) > BEAMCAL_ECHO_TIMEOUT_US) {
            return 0;
        }
    }
    const uint32_t rise = clib_micros();
    while (echo_level()) {
        if ((uint32_t)(clib_micros() - rise) > BEAMCAL_ECHO_TIMEOUT_US) {
            return 0;
        }
    }
    const uint32_t fall = clib_micros();
    const uint32_t width = fall - rise;

    *echo_us = width;
    if (width < BEAMCAL_MIN_ECHO_US || width > BEAMCAL_MAX_ECHO_US) {
        return 0;
    }
    *distance_mm = (int32_t)clib_echo_us_to_mm(width);
    return 1;
}

static int angle_count(void)
{
    return (BEAMCAL_MAX_DEG - BEAMCAL_MIN_DEG) / BEAMCAL_STEP_DEG + 1;
}

static void print_help(void)
{
    put_line("# beam_cal commands: s=sweep  c=center  h=help  ?=parameters");
}

static void print_parameters(void)
{
    char line[128];
    (void)snprintf(line, sizeof line,
                   "# PARAM range=%d..%d step=%d samples=%d period_ms=%u "
                   "settle_ms=%u angles=%d center_us=%d per_deg_us=11.11",
                   BEAMCAL_MIN_DEG, BEAMCAL_MAX_DEG, BEAMCAL_STEP_DEG,
                   BEAMCAL_SAMPLES_PER_DEG, (unsigned)BEAMCAL_SAMPLE_PERIOD_MS,
                   (unsigned)BEAMCAL_SETTLE_MS, angle_count(), SERVO_US_CENTER);
    put_line(line);
}

static void run_sweep(void)
{
    char line[96];
    unsigned sample_index = 0;
    unsigned emitted = 0;
    bool first = true;

    ++sweep_id;
    const uint32_t started = now_ms();

    (void)snprintf(line, sizeof line, "#START %u %lu",
                   (unsigned)sweep_id, (unsigned long)started);
    put_line(line);

    for (int deg = BEAMCAL_MIN_DEG; deg <= BEAMCAL_MAX_DEG;
         deg += BEAMCAL_STEP_DEG) {
        const int32_t mdeg = (int32_t)deg * 1000;
        servo_set_us(angle_to_pulse(mdeg));
        delay_ms(first ? BEAMCAL_FIRST_SETTLE_MS : BEAMCAL_SETTLE_MS);
        first = false;

        for (int k = 0; k < BEAMCAL_SAMPLES_PER_DEG; ++k) {
            const uint32_t slot = clib_micros();
            int32_t mm = -1;
            uint32_t us = 0u;
            const int valid = measure_once(&mm, &us);

            (void)snprintf(line, sizeof line, "S %u %u %ld %d %lu %ld",
                           (unsigned)sweep_id, sample_index, (long)mdeg,
                           valid, (unsigned long)us, (long)mm);
            put_line(line);
            ++sample_index;
            ++emitted;

            const uint32_t elapsed_ms = (clib_micros() - slot) / 1000u;
            if (elapsed_ms < BEAMCAL_SAMPLE_PERIOD_MS) {
                delay_ms(BEAMCAL_SAMPLE_PERIOD_MS - elapsed_ms);
            }
        }
    }

    servo_set_us(SERVO_US_CENTER);
    delay_ms(300u);

    (void)snprintf(line, sizeof line, "#END %u %lu %u",
                   (unsigned)sweep_id, (unsigned long)now_ms(), emitted);
    put_line(line);
}

static void handle_command(const char *cmd)
{
    if (cmd[0] == '\0') {
        return;
    }
    switch (cmd[0]) {
    case 's':
    case 'S':
        run_sweep();
        put_line("#READY");
        break;
    case 'c':
    case 'C':
        servo_set_us(SERVO_US_CENTER);
        put_line("#CENTER");
        break;
    case 'h':
    case 'H':
        print_help();
        break;
    case '?':
        print_parameters();
        break;
    default:
        put_line("#ERR unknown command");
        break;
    }
}

static void io_init(void)
{
    enable_periph(SYSCTL_PERIPH_GPIOC);
    enable_periph(SYSCTL_PERIPH_WTIMER1);

    ticks_us = SysCtlClockGet() / 1000000u;

    /* SG90: PC7 / WT1CCP1 / Wide Timer 1B，20 ms 帧 */
    GPIOPinConfigure(GPIO_PC7_WT1CCP1);
    GPIOPinTypeTimer(GPIO_PORTC_BASE, GPIO_PIN_7);
    TimerConfigure(WTIMER1_BASE, TIMER_CFG_SPLIT_PAIR | TIMER_CFG_B_PWM);
    TimerLoadSet(WTIMER1_BASE, TIMER_B, 20000u * ticks_us - 1u);
    TimerMatchSet(WTIMER1_BASE, TIMER_B,
                  (20000u - SERVO_US_CENTER) * ticks_us - 1u);
    TimerUpdateMode(WTIMER1_BASE, TIMER_B, TIMER_UP_MATCH_TIMEOUT);
    TimerEnable(WTIMER1_BASE, TIMER_B);
}

int main(void)
{
    FPUEnable();
    Board_Init();                 /* 80 MHz + UART0(115200) + 电机 PWM + WTimer0 */
    (void)Wheel_Init(&g_board_port);   /* 注册 clib port，并让两轮保持停止 */
    (void)Wheel_Stop();
    io_init();
    servo_set_us(SERVO_US_CENTER);

    delay_ms(50u);
    put_line("#BEAMCAL 1 firmware=beam_cal");
    put_line("# Output: S <sweep> <sample> <angle_mdeg> <valid> <echo_us> <distance_mm>");
    print_help();
    print_parameters();
    put_line("#READY");

    char line[32];
    unsigned length = 0u;

    for (;;) {
        uint8_t byte = 0u;
        if (clib_uart_read(CLIB_UART_DEBUG, &byte, 1u) <= 0) {
            continue;
        }
        const char c = (char)byte;
        if (c == '\r' || c == '\n') {
            line[length] = '\0';
            handle_command(line);
            length = 0u;
        } else if (c == '\b' || c == 0x7f) {
            if (length > 0u) {
                --length;
            }
        } else if (length + 1u < sizeof line) {
            line[length++] = c;
        }
    }
}
