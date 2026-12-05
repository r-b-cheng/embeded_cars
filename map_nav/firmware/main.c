/* TM4C123GH6PM production entry. Reuses the tested board and ESP transport.
 * No map arrays, dynamic memory, networking waits or matching on the MCU.
 */
#include <stdbool.h>
#include <stdint.h>
#include "inc/hw_memmap.h"
#include "inc/hw_ints.h"
#include "driverlib/sysctl.h"
#include "driverlib/gpio.h"
#include "driverlib/fpu.h"
#include "driverlib/pin_map.h"
#include "driverlib/timer.h"
#include "driverlib/interrupt.h"
#include "driverlib/watchdog.h"
#include "board_tm4c123g.h"
#include "clib_ultrasonic.h"
#include "wheel.h"
#include "radio.h"
#include "sensors.h"
#include "radio_uart.h"
#include "adapter.h"

extern uint8_t _event_log_start[];
static Car car;
static Journal journal;
static uint32_t ticks_us;
enum { DISARMED, RISE, FALL, COMPLETE };
static volatile unsigned echo_phase;
static volatile uint32_t rise_ticks, width_ticks;
static uint32_t echo_started;
static int32_t old_servo;
static volatile bool watchdog_tripped;

static void echo_edge(void) {
    uint32_t t=TimerValueGet(TIMER0_BASE,TIMER_A);
    GPIOIntClear(GPIO_PORTB_BASE,GPIO_PIN_2);
    bool high=GPIOPinRead(GPIO_PORTB_BASE,GPIO_PIN_2)!=0;
    if(echo_phase==RISE && high){rise_ticks=t;echo_phase=FALL;}
    else if(echo_phase==FALL && !high){width_ticks=t-rise_ticks;echo_phase=COMPLETE;}
}
static void watchdog_stop(void) {
    watchdog_tripped=true;
    Wheel_Stop();
    IntDisable(INT_WATCHDOG); /* Do not clear watchdog: second expiration resets. */
}
static void enable(uint32_t p){SysCtlPeripheralEnable(p);while(!SysCtlPeripheralReady(p)) {}}
static void io_init(void) {
    enable(SYSCTL_PERIPH_GPIOC);enable(SYSCTL_PERIPH_GPIOF);
    enable(SYSCTL_PERIPH_UART1);enable(SYSCTL_PERIPH_TIMER0);enable(SYSCTL_PERIPH_WTIMER1);
    ticks_us=SysCtlClockGet()/1000000;
    GPIOPinConfigure(GPIO_PC4_U1RX);GPIOPinConfigure(GPIO_PC5_U1TX);
    GPIOPinTypeUART(GPIO_PORTC_BASE,GPIO_PIN_4|GPIO_PIN_5);
    radio_uart_init(SysCtlClockGet());
    GPIOPinTypeGPIOInput(GPIO_PORTF_BASE,GPIO_PIN_4);
    GPIOPadConfigSet(GPIO_PORTF_BASE,GPIO_PIN_4,GPIO_STRENGTH_2MA,GPIO_PIN_TYPE_STD_WPU);
    TimerConfigure(TIMER0_BASE,TIMER_CFG_PERIODIC_UP);
    TimerLoadSet(TIMER0_BASE,TIMER_A,UINT32_MAX);TimerEnable(TIMER0_BASE,TIMER_A);
    GPIOPinTypeGPIOInput(GPIO_PORTB_BASE,GPIO_PIN_2);
    GPIOPadConfigSet(GPIO_PORTB_BASE,GPIO_PIN_2,GPIO_STRENGTH_2MA,GPIO_PIN_TYPE_STD);
    GPIOIntTypeSet(GPIO_PORTB_BASE,GPIO_PIN_2,GPIO_BOTH_EDGES);
    GPIOIntRegister(GPIO_PORTB_BASE,echo_edge);
    GPIOIntClear(GPIO_PORTB_BASE,GPIO_PIN_2);GPIOIntEnable(GPIO_PORTB_BASE,GPIO_PIN_2);
    GPIOPinConfigure(GPIO_PC7_WT1CCP1);GPIOPinTypeTimer(GPIO_PORTC_BASE,GPIO_PIN_7);
    TimerConfigure(WTIMER1_BASE,TIMER_CFG_SPLIT_PAIR|TIMER_CFG_B_PWM);
    TimerLoadSet(WTIMER1_BASE,TIMER_B,20000*ticks_us-1);
    TimerMatchSet(WTIMER1_BASE,TIMER_B,(20000-1500)*ticks_us-1);
    TimerUpdateMode(WTIMER1_BASE,TIMER_B,TIMER_UP_MATCH_TIMEOUT);
    TimerEnable(WTIMER1_BASE,TIMER_B);
    enable(SYSCTL_PERIPH_WDOG0);
    WatchdogReloadSet(WATCHDOG0_BASE,SysCtlClockGet()/4);
    WatchdogResetEnable(WATCHDOG0_BASE);
    IntRegister(INT_WATCHDOG,watchdog_stop);IntEnable(INT_WATCHDOG);
    WatchdogEnable(WATCHDOG0_BASE);
}
static void sonar(uint32_t now) {
    Nav *n=&map_nav_vehicle;
    if(n->servo_mdeg!=old_servo){
        echo_phase=DISARMED;
        /* Linear conversion is an initial calibration, restricted to tested 1100..1900 us. */
        uint32_t us=(uint32_t)(1500+n->servo_mdeg*400/35000);
        TimerMatchSet(WTIMER1_BASE,TIMER_B,(20000-us)*ticks_us-1);
        old_servo=n->servo_mdeg;
    }
    if(echo_phase==COMPLETE){
        uint32_t us=width_ticks/ticks_us;echo_phase=DISARMED;
        map_nav_range(&car,now,us>=116&&us<=23320?clib_echo_us_to_mm(us):-1);
    } else if(echo_phase!=DISARMED && now-echo_started>=30){
        echo_phase=DISARMED;map_nav_range(&car,now,-1);
    }
    if(nav_take_trigger(n)){
        echo_phase=DISARMED;GPIOIntClear(GPIO_PORTB_BASE,GPIO_PIN_2);
        if(!GPIOPinRead(GPIO_PORTB_BASE,GPIO_PIN_2)){
            echo_started=now;echo_phase=RISE;clib_ultra_trigger();
        }else map_nav_range(&car,now,-1);
    }
}
static void outputs(void) {
    static int left,right;
    /* Serialize bounded register writes with the watchdog ISR: an ISR stop
       must never be followed by the remainder of an old Wheel_Set call. */
    bool was_masked=IntMasterDisable();
    if(watchdog_tripped)nav_output_fault(&map_nav_vehicle);
    Nav *n=&map_nav_vehicle;
    if(left!=n->pwm[0] || right!=n->pwm[1]){
        Wheel_Set((int16_t)n->pwm[0],(int16_t)n->pwm[1]);left=n->pwm[0];right=n->pwm[1];
    }
    if(!left&&!right){
        uint8_t p=GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_7;
        if(GPIOPinRead(GPIO_PORTB_BASE,p)){
            Wheel_Stop();if(GPIOPinRead(GPIO_PORTB_BASE,p))nav_output_fault(n);
        }
    }
    if(!was_masked)IntMasterEnable();
}
static void watchdog_feed(void) {
    bool was_masked=IntMasterDisable();
    if(!watchdog_tripped)WatchdogIntClear(WATCHDOG0_BASE);
    if(!was_masked)IntMasterEnable();
}
int main(void) {
    FPUEnable();Board_Init();Wheel_Init(&g_board_port);Wheel_Stop();
    map_nav_init(&car,clib_millis());io_init();sensors_init();
    journal_open(&journal,(const volatile Event *)_event_log_start);
    journal_append(&journal,clib_millis(),EV_BOOT);
    radio_init(&car,&journal);
    uint32_t tick=clib_millis();NavFault logged=NAV_OK;
    for(;;){
        uint32_t start=clib_micros(),now=clib_millis();
        /* Button and new STOP requests are applied before potentially slow I2C work. */
        if(!GPIOPinRead(GPIO_PORTF_BASE,GPIO_PIN_4)){
            nav_tick(&map_nav_vehicle,now,true);outputs();
        }
        radio_uart_service(&car,now);outputs();sonar(now);outputs();
        if(now-tick>=10){
            tick=now;sensors_sample(&car,now);
            now=clib_millis();
            map_nav_tick(&car,now,!GPIOPinRead(GPIO_PORTF_BASE,GPIO_PIN_4));
            outputs();sonar(now);
            if(map_nav_vehicle.state==NAV_FAULT && map_nav_vehicle.fault!=logged){
                logged=map_nav_vehicle.fault;
                journal_append(&journal,now,logged==NAV_OUTPUT_FAULT?EV_OUTPUT:
                    logged==NAV_ESTOP?EV_BUTTON:logged==NAV_LINK_LOST?EV_LEASE:EV_FEEDBACK);
            }
            if(map_nav_vehicle.state==NAV_IDLE)logged=NAV_OK;
        }
        uint32_t elapsed=clib_micros()-start;
        if(elapsed>map_nav_max_loop_us)map_nav_max_loop_us=elapsed;
        watchdog_feed();
    }
}
