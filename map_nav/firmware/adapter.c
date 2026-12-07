/* Keep the proven ESP transport, flash journal, encoder and I2C interfaces.
 * The patrol controller is NOT linked into map_nav: this adapter owns motion.
 */
#include "adapter.h"
#include "../../patrol/firmware/calibration.h"
#include <math.h>

Nav map_nav_vehicle;
uint32_t map_nav_max_loop_us;
void map_nav_sync(Car *c) {
    Nav *n=&map_nav_vehicle;
    c->x=n->x; c->y=n->y; c->angle=n->yaw;
    c->yaw_deg=n->yaw_total*(180.0f/NAV_PI); c->center_mm=n->travel;
    c->left=n->pwm[0]; c->right=n->pwm[1]; c->last_tick=n->now;
    c->task_id=n->task_id; c->command=n->action; c->target=n->target;
    c->max_tick_ms=n->max_tick_ms; c->fault=n->fault;
    c->state=n->state==NAV_FAULT?FEEDBACK_FAULT:(n->state==NAV_BLOCKED?BLOCKED:
        (n->state==NAV_DONE?DONE:((c->left||c->right)?DRIVING:IDLE)));
    for (unsigned i=0;i<2;i++) {
        c->wheels[i].pulses=n->pulses[i];
        c->wheels[i].speed_mm_s=(int)lroundf(n->speed[i]);
    }
}
void map_nav_init(Car *c,uint32_t now) {
    NavConfig config=nav_default_config();
    config.mm_per_tick[0]=(float)WHEEL_CIRCUMFERENCE_MM/(float)PULSES_PER_WHEEL_REV;
    config.mm_per_tick[1]=(float)RIGHT_WHEEL_CIRCUMFERENCE_MM/(float)RIGHT_PULSES_PER_WHEEL_REV;
    config.track_mm=(float)TRACK_MM;
    if (!nav_init(&map_nav_vehicle,&config,now)) nav_output_fault(&map_nav_vehicle);
    map_nav_sync(c);
}
void car_feedback(Car *c,uint32_t l,uint32_t r,double dyaw_deg,uint32_t now) {
    nav_feedback(&map_nav_vehicle,now,l,r,(float)dyaw_deg*(NAV_PI/180.0f),c->imu_ready,c->imu_stamp);
    map_nav_sync(c);
}
void map_nav_tick(Car *c,uint32_t now,bool button) {
    nav_tick(&map_nav_vehicle,now,button); map_nav_sync(c);
}
void map_nav_range(Car *c,uint32_t now,int32_t mm) {
    nav_range(&map_nav_vehicle,now,mm); map_nav_sync(c);
}
bool car_command(Car *c,char a,uint32_t now) {
    bool ok=nav_command(&map_nav_vehicle,a,0,0,now); map_nav_sync(c); return ok;
}
bool car_task(Car *c,char a,int id,int target,uint32_t now) {
    bool ok=nav_command(&map_nav_vehicle,a,(uint16_t)id,target,now);
    map_nav_sync(c);
    return ok;
}
void car_trace(Car *c,uint32_t now,int kind,int a,int b) {
    c->trace[c->trace_count++%TRACE_CAPACITY]=(Trace){now,kind,a,b};
}
int car_degrees(const Car *c) { return (int)lround(c->angle*180.0/(double)NAV_PI); }
int car_bearing(int sector) { const int a[3]={0,35,-35}; return sector>=0&&sector<3?a[sector]:0; }
void car_measure(Car *c,int sector,int mm,uint32_t now) {
    if (sector<0 || sector>=SECTORS) return;
    c->rays[sector]=(Ray){mm,(int)c->x,(int)c->y,car_degrees(c)+car_bearing(sector),now,true};
}
void car_tick(Car *c,uint32_t now,bool button) { map_nav_tick(c,now,button); }
