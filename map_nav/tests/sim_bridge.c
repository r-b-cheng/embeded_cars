/* Production controller/protocol bridge. Emulator inputs are physical sensor
 * observations, never true position, heading or geometry. Also compiled to ARM. */
#include "adapter.h"
#include "imu_filter.h"
#include "protocol.h"
#include <math.h>
#include <string.h>
static Car vehicle;
static ImuFilter filter;
static char reply[REPLY_SIZE];
void sim_reset(void) {
    memset(&vehicle,0,sizeof vehicle);imu_filter_init(&filter);
    map_nav_init(&vehicle,0);map_nav_max_loop_us=0;
}
int sim_command(const char *line,uint32_t now) {
    Request r;
    if(!parse_request(line,&r)){
        (void)nav_command(&map_nav_vehicle,'!',0,0,now);map_nav_sync(&vehicle);return 0;
    }
    apply_request(&vehicle,&r,now);return 1;
}
void sim_feedback(uint32_t now,uint32_t left,uint32_t right,float gyro_rad_s,int valid) {
    float yaw=0;
    imu_filter_missing(&filter,now);
    if(valid && isfinite(gyro_rad_s)){
        float raw=gyro_rad_s*(131.0f*180.0f/NAV_PI);
        if(raw>32767)raw=32767;
        if(raw<-32768)raw=-32768;
        int16_t a[6]={0,0,16384,0,0,(int16_t)lroundf(raw)};
        bool still=!map_nav_vehicle.pwm[0] && !map_nav_vehicle.pwm[1] &&
            left==map_nav_vehicle.pulses[0] && right==map_nav_vehicle.pulses[1];
        yaw=imu_filter_sample(&filter,now,a,still);
    }
    vehicle.imu_ready=filter.ready;vehicle.imu_stamp=filter.stamp;
    car_feedback(&vehicle,left,right,(double)(yaw*180.0f/NAV_PI),now);
}
void sim_tick(uint32_t now,int button){map_nav_tick(&vehicle,now,button!=0);}
void sim_range(uint32_t now,int mm){map_nav_range(&vehicle,now,mm);}
int sim_trigger(void){return nav_take_trigger(&map_nav_vehicle)?1:0;}
int sim_output(unsigned i){
    switch(i){case 0:return map_nav_vehicle.pwm[0];case 1:return map_nav_vehicle.pwm[1];
    case 2:return map_nav_vehicle.servo_mdeg;case 3:return (int)map_nav_vehicle.state;
    case 4:return (int)map_nav_vehicle.fault;case 5:return (int)filter.accepted;
    default:return 0;}
}
const char *sim_reply(unsigned seq){
    Request r={.seq=seq,.extended=true,.full=true};uint32_t cursor=0;
    telemetry(reply,&vehicle,&r,(Event){0},false,&cursor);return reply;
}
size_t sim_state_bytes(void){return sizeof map_nav_vehicle;}
