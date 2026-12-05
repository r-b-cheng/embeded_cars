/* Compile the actual production output/watchdog functions. Unused hardware
 * entry paths are discarded at link time; interrupt ordering is injected. */
#define main unused_firmware_entry
#include "../firmware/main.c"
#undef main
#include <assert.h>
#include <stdio.h>
Nav map_nav_vehicle;
uint32_t map_nav_max_loop_us;
static bool masked,pending,inject,watchdog_enabled=true,stuck_high;
static int motor_left,motor_right;
static unsigned feeds,sets;
bool IntMasterDisable(void){bool old=masked;masked=true;return old;}
bool IntMasterEnable(void){
    bool old=masked;masked=false;
    if(pending&&watchdog_enabled){pending=false;watchdog_stop();}
    return old;
}
void IntDisable(uint32_t irq){assert(irq==INT_WATCHDOG);watchdog_enabled=false;}
void WatchdogIntClear(uint32_t base){assert(base==WATCHDOG0_BASE&&masked);++feeds;}
int Wheel_Set(int16_t left,int16_t right){
    assert(masked);++sets;motor_left=left;
    if(inject){pending=true;inject=false;}
    motor_right=right;return 0;
}
int Wheel_Stop(void){motor_left=motor_right=0;return 0;}
int32_t GPIOPinRead(uint32_t port,uint8_t pins){assert(port==GPIO_PORTB_BASE);return stuck_high?pins:0;}
static void reset_case(void){
    NavConfig c=nav_default_config();assert(nav_init(&map_nav_vehicle,&c,0));
    watchdog_tripped=false;watchdog_enabled=true;masked=pending=inject=stuck_high=false;
    outputs();
}
int main(void){
    reset_case();map_nav_vehicle.pwm[0]=map_nav_vehicle.pwm[1]=40;outputs();
    assert(motor_left==40&&motor_right==40&&!masked);
    // Timeout arrives halfway through a motor register update. It is delivered
    // when the short critical section ends and overrides the COMPLETE update.
    inject=true;map_nav_vehicle.pwm[0]=30;outputs();
    assert(watchdog_tripped&&!watchdog_enabled&&!motor_left&&!motor_right);
    outputs();assert(map_nav_vehicle.output_latched&&map_nav_vehicle.fault==NAV_OUTPUT_FAULT);
    unsigned before=feeds;watchdog_feed();assert(feeds==before);
    // Timeout at the feed boundary still prevents all subsequent feeds.
    reset_case();pending=true;watchdog_feed();assert(watchdog_tripped);
    before=feeds;watchdog_feed();assert(feeds==before);
    // Never accidentally unmask an already-masked calling context.
    reset_case();masked=true;outputs();assert(masked);watchdog_feed();assert(masked);
    masked=false;stuck_high=true;outputs();assert(map_nav_vehicle.output_latched);
    printf("output/watchdog interrupt-ordering checks passed; %u bounded writes\n",sets);
    return 0;
}
