/*
 * Standalone chassis rotation test for the patrol car.
 *
 * SW1 starts a fixed sequence (45, -45, 90, -90, 180, -180, 180, 180).
 * Raw gyro Z, fused yaw, wheel travel, target and phase are stored in Flash.
 * After the run, connect USB to a PC and send 'd' on UART0 (115200 8N1) to
 * dump the log as CSV compatible with chassis_cal/tools/analyze_turn.py.
 *
 * Built with the patrol control/sensor drivers and a TivaWare driverlib.
 * Soft-float ABI is used so the prebuilt libdriver.a from a TivaWare mirror
 * can be linked; the 10 ms control loop is fast enough.
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>

#include "inc/hw_memmap.h"
#include "driverlib/fpu.h"
#include "driverlib/gpio.h"
#include "driverlib/flash.h"
#include "driverlib/sysctl.h"

#include "board_tm4c123g.h"
#include "clib_port.h"
#include "wheel.h"
#include "control.h"
#include "sensors.h"

#define LOG_BASE        UINT32_C(0x00030000)
#define LOG_RECORDS     (LOG_BASE + UINT32_C(0x00000400))
#define LOG_REGION_END  UINT32_C(0x0003F800)   /* keep the last 2 KiB event log */
#define LOG_MAGIC       UINT32_C(0x4348534C)   /* "CHSL" */
#define LOG_VERSION     UINT32_C(1)
#define LOG_REC_SIZE    16u
#define LOG_PER_PAGE    64u
#define LOG_PAGE_BYTES  1024u
#define LOG_BUF_RECORDS 512u

#define TEST_PWM        70
#define TURN_TIMEOUT_MS 5200u

typedef struct {
    uint32_t magic, version, rec_size, count, turns, reserved;
} LogHeader;

typedef struct {
    uint32_t t;
    int16_t gz;
    int16_t yaw_ddeg;
    int16_t left_mm10;
    int16_t right_mm10;
    int16_t target;
    uint8_t turn_id;
    uint8_t phase;      /* 0 pre, 1 turn, 2 post */
} LogRecord;

_Static_assert(sizeof(LogRecord) == LOG_REC_SIZE, "log record must be 16 bytes");

static Car car;
static LogRecord log_buf[LOG_BUF_RECORDS];
static unsigned log_count;
static unsigned log_written;
static uint32_t log_addr;
static bool log_ok;

static const int angles[] = { 45, -45, 90, -90, 180, -180, 180, 180 };
#define TURN_COUNT (sizeof angles / sizeof angles[0])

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

static void delay_ms(uint32_t ms)
{
    const uint32_t start = clib_millis();
    while ((uint32_t)(clib_millis() - start) < ms) {
    }
}

static void led_set(bool red, bool blue, bool green)
{
    uint8_t value = 0u;
    if (red) value |= GPIO_PIN_1;
    if (blue) value |= GPIO_PIN_2;
    if (green) value |= GPIO_PIN_3;
    GPIOPinWrite(GPIO_PORTF_BASE, GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3, value);
}

static void led_init(void)
{
    /* Board_Init() enables GPIOA/B/E only; patrol's io_init() enabled GPIOF
     * for the LED/SW1. Without this clock the first PF1/2/3 access is a
     * precise bus fault. */
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOF);
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOF)) {
    }
    GPIOPinTypeGPIOOutput(GPIO_PORTF_BASE, GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3);
    GPIOPinTypeGPIOInput(GPIO_PORTF_BASE, GPIO_PIN_4);
    GPIOPadConfigSet(GPIO_PORTF_BASE, GPIO_PIN_4,
                     GPIO_STRENGTH_2MA, GPIO_PIN_TYPE_STD_WPU);
    led_set(false, false, false);
}

static bool sw1_down(void)
{
    return GPIOPinRead(GPIO_PORTF_BASE, GPIO_PIN_4) == 0;
}

static void update_motors(void)
{
    static int left, right;
    if (left != car.left || right != car.right) {
        left = car.left;
        right = car.right;
        if (left || right) {
            (void)Wheel_Set((int16_t)left, (int16_t)right);
        } else {
            (void)Wheel_Stop();
        }
    }
}

static int uart_getc(void)
{
    uint8_t byte = 0u;
    if (clib_uart_read(CLIB_UART_DEBUG, &byte, 1u) <= 0) {
        return -1;
    }
    return (int)byte;
}

/* ---------------- Flash log ---------------- */

static void log_write_page(const LogRecord *records, unsigned count, uint32_t address)
{
    if (!log_ok) {
        return;
    }
    if (address + LOG_PAGE_BYTES > LOG_REGION_END) {
        log_ok = false;
        return;
    }
    if (FlashErase(address) != 0) {
        log_ok = false;
        return;
    }
    if (count != 0u &&
        FlashProgram((uint32_t *)records, address,
                     (uint32_t)(count * sizeof(LogRecord))) != 0) {
        log_ok = false;
    }
}

static void log_update_header(void)
{
    if (!log_ok) {
        return;
    }
    LogHeader header = { LOG_MAGIC, LOG_VERSION, LOG_REC_SIZE,
                         log_written, TURN_COUNT, 0u };
    if (FlashErase(LOG_BASE) != 0) {
        log_ok = false;
        return;
    }
    if (FlashProgram((uint32_t *)&header, LOG_BASE, sizeof header) != 0) {
        log_ok = false;
    }
}

static void log_begin(void)
{
    log_count = 0u;
    log_written = 0u;
    log_addr = LOG_RECORDS;
    log_ok = true;
    log_update_header();
}

static void log_flush_full(void)
{
    while (log_ok && log_count >= LOG_PER_PAGE) {
        log_write_page(log_buf, LOG_PER_PAGE, log_addr);
        log_addr += LOG_PAGE_BYTES;
        log_written += LOG_PER_PAGE;
        memmove(log_buf, log_buf + LOG_PER_PAGE,
                (log_count - LOG_PER_PAGE) * sizeof(LogRecord));
        log_count -= LOG_PER_PAGE;
    }
}

static void log_finish(void)
{
    if (log_ok && log_count != 0u) {
        log_write_page(log_buf, log_count, log_addr);
        log_written += log_count;
        log_addr += LOG_PAGE_BYTES;
        log_count = 0u;
    }
    log_update_header();
}

static void log_add(uint32_t now, uint8_t phase, uint8_t turn_id, int target)
{
    if (!log_ok || log_count >= LOG_BUF_RECORDS) {
        return;
    }
    LogRecord *r = &log_buf[log_count++];
    r->t = now;
    r->gz = (int16_t)car.imu[5];
    r->yaw_ddeg = (int16_t)lround(car.yaw_deg * 10.0);
    r->left_mm10 = (int16_t)lround(car.wheels[0].mm * 10.0);
    r->right_mm10 = (int16_t)lround(car.wheels[1].mm * 10.0);
    r->target = (int16_t)target;
    r->turn_id = turn_id;
    r->phase = phase;
}

static void log_dump(void)
{
    const LogHeader *header = (const LogHeader *)LOG_BASE;
    if (header->magic != LOG_MAGIC || header->version != LOG_VERSION ||
        header->rec_size != LOG_REC_SIZE) {
        put_line("# no valid chassis log");
        return;
    }
    put_line("pc_time,phase,turn_id,cmd_angle,seq,board_ms,state,heading,x,y,"
             "sonar_front_mm,sonar_left_mm,sonar_right_mm,ax,ay,az,gx,gy,gz,"
             "left_pulses,right_pulses,wheel_left_mm,wheel_right_mm,center_mm,"
             "pwm_left,pwm_right,command,target,imu_stamp,imu_ready,fault,"
             "event_code,request");
    uint32_t count = header->count;
    const uint32_t max_count =
        (LOG_REGION_END - LOG_RECORDS) / (uint32_t)sizeof(LogRecord);
    if (count > max_count) {
        count = max_count;
    }
    for (uint32_t i = 0; i < count; ++i) {
        const LogRecord *r =
            (const LogRecord *)(LOG_RECORDS + i * sizeof(LogRecord));
        const char *phase = r->phase == 0u ? "pre_settle"
                          : r->phase == 1u ? "turn" : "post_settle";
        char line[192];
        /* Integer-only so newlib-nano printf does not need _printf_float.
         * pc_time and wheel_* are in ms/mm; analyze_turn.py casts them. */
        (void)snprintf(line, sizeof line,
            "%lu,%s,%u,%d,0,%lu,%d,%d,0,0,0,0,0,0,0,0,0,0,%d,0,0,%d,%d,"
            "0,0,0,A,%d,%lu,1,0,0,",
            (unsigned long)r->t, phase, (unsigned)r->turn_id, (int)r->target,
            (unsigned long)r->t, r->phase == 1u ? 1 : 0,
            (int)(r->yaw_ddeg / 10), (int)r->gz,
            (int)(r->left_mm10 / 10), (int)(r->right_mm10 / 10),
            (int)r->target, (unsigned long)r->t);
        put_line(line);
    }
    put_line("#END");
}

/* ---------------- test sequence ---------------- */

static void pre_post(uint8_t phase, uint8_t turn_id, int target, unsigned samples)
{
    for (unsigned i = 0; i < samples; ++i) {
        const uint32_t now = clib_millis();
        sensors_sample(&car, now);
        car.last_command = now;
        car_tick(&car, now, false);
        update_motors();
        log_add(now, phase, turn_id, target);
        delay_ms(20u);
    }
}

static bool run_one_turn(uint8_t turn_id, int target)
{
    uint32_t now = clib_millis();
    if (!car_task(&car, 'A', turn_id, target, now)) {
        return false;
    }
    car.motion_pwm = TEST_PWM;
    car.sonar_bypass = true;
    car.fault = 0;
    car.last_command = now;

    uint32_t start = now;
    uint32_t next = now;
    uint32_t last_log = now;
    bool done = false;

    while (1) {
        now = clib_millis();
        if ((int32_t)(now - next) >= 0) {
            next = now + 10u;
            sensors_sample(&car, now);
            car.last_command = now;
            car_tick(&car, now, false);
            update_motors();
            if ((uint32_t)(now - last_log) >= 20u) {
                last_log = now;
                log_add(now, 1u, turn_id, target);
            }
            if (car.state == DONE) {
                done = true;
                break;
            }
            if (car.state == FEEDBACK_FAULT || car.state == OUTPUT_FAULT ||
                car.state == BLOCKED || car.state == NO_RANGE ||
                car.state == LINK_LOST || car.state == BUTTON) {
                break;
            }
            if ((uint32_t)(now - start) > TURN_TIMEOUT_MS) {
                break;
            }
        }
    }

    car_command(&car, 'S', clib_millis());
    (void)Wheel_Stop();
    delay_ms(100u);
    return done;
}

static bool run_sequence(void)
{
    log_begin();
    car_zero_pose(&car);
    car.command = 'S';
    car.sonar_bypass = true;
    car.motion_pwm = 0;
    car.fault = 0;

    bool all_ok = true;
    for (uint8_t i = 0; i < (uint8_t)TURN_COUNT; ++i) {
        const int target = angles[i];
        const uint8_t turn_id = i + 1u;
        led_set(false, true, false);

        (void)car_command(&car, 'S', clib_millis());
        pre_post(0u, turn_id, target, 10u);
        if (!run_one_turn(turn_id, target)) {
            all_ok = false;
        }
        pre_post(2u, turn_id, target, 10u);
        log_flush_full();
        log_update_header();
        if (!log_ok || !all_ok) {
            break;
        }
        delay_ms(300u);
    }

    log_finish();
    car_command(&car, 'S', clib_millis());
    (void)Wheel_Stop();
    if (all_ok && log_ok) {
        led_set(false, false, true);
    } else {
        led_set(true, false, false);
    }
    return all_ok && log_ok;
}

int main(void)
{
    FPUEnable();
    Board_Init();
    (void)Wheel_Init(&g_board_port);
    (void)Wheel_Stop();
    sensors_init();
    led_init();

    car.command = 'S';
    car.sonar_bypass = true;
    car.motion_pwm = 0;
    car.fault = 0;

    put_line("#CHASSIS_TEST 1");
    put_line("# SW1=run sequence, d=dump flash log, h=help");

    /* Wait for the IMU while the car is stationary. */
    led_set(true, false, false);
    uint32_t next = clib_millis();
    while (!car.imu_ready) {
        const uint32_t now = clib_millis();
        if ((int32_t)(now - next) >= 0) {
            next = now + 10u;
            sensors_sample(&car, now);
            car.last_command = now;
            car_tick(&car, now, false);
            update_motors();
        }
    }
    led_set(false, false, true);
    put_line("# imu ready");

    const LogHeader *header = (const LogHeader *)LOG_BASE;
    if (header->magic == LOG_MAGIC) {
        char line[64];
        (void)snprintf(line, sizeof line, "# log records=%lu", (unsigned long)header->count);
        put_line(line);
    }

    bool last_sw1 = false;
    for (;;) {
        const uint32_t now = clib_millis();
        if ((int32_t)(now - next) >= 0) {
            next = now + 10u;
            sensors_sample(&car, now);
            car.last_command = now;
            car_tick(&car, now, false);
            update_motors();
        }

        const int key = uart_getc();
        if (key == 'd' || key == 'D') {
            log_dump();
        } else if (key == 'h' || key == 'H') {
            put_line("# SW1=run sequence, d=dump flash log");
        }

        const bool pressed = sw1_down();
        if (pressed && !last_sw1) {
            put_line("# starting sequence");
            (void)run_sequence();
            put_line("# sequence finished; d=dump");
        }
        last_sw1 = pressed;
    }
}
