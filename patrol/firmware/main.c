#include <stdbool.h>
#include <stdint.h>
#ifdef PATROL_EGG_DISPLAY
#include "egg_display.h"
#endif
#include "inc/hw_memmap.h"
#include "driverlib/sysctl.h"
#include "driverlib/gpio.h"
#include "driverlib/fpu.h"
#include "driverlib/pin_map.h"
#include "driverlib/timer.h"
#include "driverlib/uart.h"
#include "board_tm4c123g.h"
#include "clib_ultrasonic.h"
#include "wheel.h"
#include "radio.h"
#include "sensors.h"
#include "protocol.h"
#include "radio_uart.h"
#ifdef PATROL_COMPRESS
#include "map.h"
#include "nav.h"
#include "stream.h"
#endif

#define SERVO_SETTLE_MS 140u
#define SONAR_REPEAT_MS 65u

extern uint8_t _event_log_start[];
static Journal journal;

static Car car;
static uint32_t ticks_us;
enum { DISARMED, RISE, FALL, COMPLETE };
static volatile unsigned echo_phase;
static volatile uint32_t rise_ticks, width_ticks;

static void echo_edge(void) {
    uint32_t t = TimerValueGet(TIMER0_BASE, TIMER_A);
    GPIOIntClear(GPIO_PORTB_BASE, GPIO_PIN_2);
    bool high = GPIOPinRead(GPIO_PORTB_BASE, GPIO_PIN_2) != 0;
    if (echo_phase == RISE && high) {
        rise_ticks = t;
        echo_phase = FALL;
    } else if (echo_phase == FALL && !high) {
        width_ticks = t - rise_ticks;
        echo_phase = COMPLETE;
    }
}

static void enable(uint32_t id) {
    SysCtlPeripheralEnable(id);
    while (!SysCtlPeripheralReady(id)) {
    }
}

static void servo_point(int sector) {
    static const int pulses[SECTORS] = {1500, 1900, 1100};
    int pulse = pulses[sector];
    if (car.servo_diagnostic) {
        const int angle = car_sonar_target(&car, sector);
        const int side = angle < 0 ? RIGHT : LEFT;
        pulse = pulses[FRONT] + (pulses[side] - pulses[FRONT]) * angle / car_bearing(side);
    }
    TimerMatchSet(WTIMER1_BASE, TIMER_B, (20000 - (unsigned)pulse) * ticks_us - 1);
}

static void servo_output(bool enabled) {
    if (enabled) {
        GPIOPinConfigure(GPIO_PC7_WT1CCP1);
        GPIOPinTypeTimer(GPIO_PORTC_BASE, GPIO_PIN_7);
        TimerEnable(WTIMER1_BASE, TIMER_B);
    } else {
        GPIOPinWrite(GPIO_PORTC_BASE, GPIO_PIN_7, 0);
        GPIOPinTypeGPIOOutput(GPIO_PORTC_BASE, GPIO_PIN_7);
        GPIOPinWrite(GPIO_PORTC_BASE, GPIO_PIN_7, 0);
        TimerDisable(WTIMER1_BASE, TIMER_B);
    }
}

static void io_init(void) {
    enable(SYSCTL_PERIPH_GPIOC);
    enable(SYSCTL_PERIPH_GPIOF);
    enable(SYSCTL_PERIPH_UART1);
    enable(SYSCTL_PERIPH_TIMER0);
    enable(SYSCTL_PERIPH_WTIMER1);
    ticks_us = SysCtlClockGet() / 1000000;
    GPIOPinConfigure(GPIO_PC4_U1RX);
    GPIOPinConfigure(GPIO_PC5_U1TX);
    GPIOPinTypeUART(GPIO_PORTC_BASE, GPIO_PIN_4 | GPIO_PIN_5);
    radio_uart_init(SysCtlClockGet());
    GPIOPinTypeGPIOInput(GPIO_PORTF_BASE, GPIO_PIN_4);
    GPIOPadConfigSet(GPIO_PORTF_BASE, GPIO_PIN_4, GPIO_STRENGTH_2MA, GPIO_PIN_TYPE_STD_WPU);
    TimerConfigure(TIMER0_BASE, TIMER_CFG_PERIODIC_UP);
    TimerLoadSet(TIMER0_BASE, TIMER_A, UINT32_MAX);
    TimerEnable(TIMER0_BASE, TIMER_A);
    GPIOPadConfigSet(GPIO_PORTB_BASE, GPIO_PIN_2, GPIO_STRENGTH_2MA, GPIO_PIN_TYPE_STD);
    GPIOIntTypeSet(GPIO_PORTB_BASE, GPIO_PIN_2, GPIO_BOTH_EDGES);
    GPIOIntRegister(GPIO_PORTB_BASE, echo_edge);
    GPIOIntClear(GPIO_PORTB_BASE, GPIO_PIN_2);
    GPIOIntEnable(GPIO_PORTB_BASE, GPIO_PIN_2);

    TimerConfigure(WTIMER1_BASE, TIMER_CFG_SPLIT_PAIR | TIMER_CFG_B_PWM);
    TimerLoadSet(WTIMER1_BASE, TIMER_B, 20000 * ticks_us - 1);
    servo_point(FRONT);
    TimerUpdateMode(WTIMER1_BASE, TIMER_B, TIMER_UP_MATCH_TIMEOUT);
    servo_output(true);
}

static void scan(uint32_t now) {
    static const int order[] = {FRONT, LEFT, FRONT, RIGHT};
    static unsigned index;
    static uint32_t changed, applied_epoch;
    static bool waiting, servo_off, rechecking, recheck_used;
    if (applied_epoch != car.scan_epoch) {
        applied_epoch = car.scan_epoch;
        waiting = rechecking = recheck_used = false;
        echo_phase = DISARMED;
        index = 0;
        changed = now;
        car.scan_sector = car.servo_mode >= SERVO_CENTER && car.servo_mode <= SERVO_RIGHT
            ? car.servo_mode - SERVO_CENTER : FRONT;
        const bool off = car.servo_mode == SERVO_OFF;
        if (!off)
            servo_point(car.scan_sector);
        if (off != servo_off)
            servo_output(!off);
        servo_off = off;
    }
    if (car.sonar_disabled)
        return;
    const bool automatic = car.servo_mode == SERVO_AUTO;
    /* Keep sampling ahead without shaking the IMU during stationary calibration. */
    const bool hold_at_center = automatic && car.command != 'J' && !car.imu_ready && car.imu_stamp &&
        now - car.imu_stamp <= 1500;
    if (hold_at_center && index != 0) {
        waiting = rechecking = recheck_used = false;
        echo_phase = DISARMED;
        index = 0;
        car.scan_sector = FRONT;
        servo_point(FRONT);
        changed = now;
    }
    if (!waiting && now - changed >= (rechecking ? SONAR_REPEAT_MS : SERVO_SETTLE_MS)) {
        waiting = true;
        changed = now;
        if (!GPIOPinRead(GPIO_PORTB_BASE, GPIO_PIN_2)) {
            echo_phase = RISE;
            clib_ultra_trigger();
        }
    } else if (waiting && (echo_phase == COMPLETE || now - changed >= 30)) {
        uint32_t us = 0;
        int mm = -1;
        if (echo_phase == COMPLETE) {
            us = width_ticks / ticks_us;
            if (us >= 116 && us <= 23320)
                mm = clib_echo_us_to_mm(us);
        }
        echo_phase = DISARMED;
        const bool changed_range = car_measure_echo(&car, car.scan_sector, mm, us, now);
        // Limit extra pings to one per sweep so the other bearings stay fresh.
        rechecking = changed_range && !rechecking && (!automatic || !recheck_used);
        if (rechecking)
            recheck_used = true;
        if (!rechecking && automatic && !hold_at_center) {
            index = (index + 1) % (sizeof order / sizeof *order);
            if (!index)
                recheck_used = false;
            car.scan_sector = order[index];
            servo_point(car.scan_sector);
        }
        changed = now;
        waiting = false;
    }
}

int main(void) {
    car.command = 'S';
    car.sonar_stop_only = true;
    FPUEnable();
    Board_Init();
    Wheel_Init(&g_board_port);
    io_init();
    sensors_init();
    journal_open(&journal, (const volatile Event *)_event_log_start);
    journal_append(&journal, clib_millis(), EV_BOOT);
    radio_init(&car, &journal);
#ifdef PATROL_COMPRESS
    map_open();
#endif
#ifdef PATROL_EGG_DISPLAY
    egg_display_init();
    static const char boot_message[] = "#PATROL_EASTER 1\r\n";
    for (unsigned i = 0; i < sizeof boot_message - 1; ++i)
        UARTCharPut(UART0_BASE, boot_message[i]);
#endif
    uint32_t disconnects = 0, last_block = 0;
    int last_state = IDLE;
    int left = 0, right = 0;
    bool imu_outage = false, imu_outage_logged = false;
    uint32_t imu_outage_at = 0, imu_outage_diag = 0, last_imu_log = 0;
    for (;;) {
        uint32_t now = clib_millis();
        scan(now);
        radio_uart_service(&car, now);
#ifdef PATROL_EGG_DISPLAY
        egg_display_tick(now);
#endif
        if (now - car.last_tick >= 10) {
            bool was_ready = car.imu_ready;
            sensors_sample(&car, now);
            if (was_ready != car.imu_ready) car_trace(&car, now, TR_IMU, car.imu_ready, (int)car.imu_diag);
            car_tick(&car, now, !GPIOPinRead(GPIO_PORTF_BASE, GPIO_PIN_4));
            if (left != car.left || right != car.right) {
                Wheel_Set(car.left, car.right);
                left = car.left;
                right = car.right;
            }
            if (!left && !right) {
                const uint8_t motor_pins = GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7;
                if (GPIOPinRead(GPIO_PORTB_BASE, motor_pins)) {
                    Wheel_Stop();
                    if (GPIOPinRead(GPIO_PORTB_BASE, motor_pins)) {
                        car.state = OUTPUT_FAULT;
                        car.fault = 6;
                        car.command = 'S';
                        if (car.route_status == ROUTE_ACTIVE) car.route_status = ROUTE_ABORTED;
                    }
                }
                if (car.disconnects != disconnects) {
                    journal_append(&journal, now, EV_DISCONNECT);
                    disconnects = car.disconnects;
                }
                if (!imu_outage && !car.imu_ready &&
                    (was_ready || (now >= 2000 && now - car.imu_stamp > 100))) {
                    imu_outage = true;
                    imu_outage_at = now;
                    imu_outage_diag = car.imu_diag;
                } else if (imu_outage && car.imu_ready) {
                    if (imu_outage_logged)
                        journal_append(&journal, now, EV_IMU_RECOVERED | (car.imu_diag << 8));
                    imu_outage = false;
                    imu_outage_logged = false;
                }
                if (imu_outage && !imu_outage_logged && (!last_imu_log || now - last_imu_log >= 30000)) {
                    journal_append(&journal, imu_outage_at, EV_IMU_LOST | (imu_outage_diag << 8));
                    imu_outage_logged = true;
                    last_imu_log = now;
                }
                if (car.state != last_state) {
                    if (car.state == LINK_LOST) journal_append(&journal, now, EV_LEASE);
                    if (car.state == OUTPUT_FAULT) journal_append(&journal, now, EV_OUTPUT);
                    if (car.state == BUTTON) journal_append(&journal, now, EV_BUTTON);
                    if (car.state == FEEDBACK_FAULT) journal_append(&journal, now, EV_FEEDBACK);
                    if (car.state == BLOCKED && (!last_block || now - last_block >= 30000)) {
                        journal_append(&journal, now, EV_BLOCKED);
                        last_block = now;
                    }
                }
            }
            if (car.state != last_state) car_trace(&car, now, TR_CONTROL, car.state, car.fault);
            last_state = car.state;
#ifdef PATROL_COMPRESS
            if (!stream_active()) compress_tick(&car,now);
#endif
        }
    }
}
