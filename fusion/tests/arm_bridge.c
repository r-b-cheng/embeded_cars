#include <string.h>
#include "control.h"
static Car car;
void sim_reset(void) { memset(&car,0,sizeof car); car.command='S';car.imu_ready=true; }
void sim_duty(int left,int right) {
    car.left=left;car.right=right;
    car.command=left<0&&right>0?'L':left>0&&right<0?'R':left>0&&right>0?'F':left<0&&right<0?'B':'S';
    car.motion_pwm=(car.command=='L'||car.command=='R')?70:55;
}
void sim_feedback(unsigned now,unsigned left,unsigned right,int valid,float gyro) {
    car.imu_ready=valid!=0;car.last_command=now;car.imu_stamp=now;
    car.imu_yaw_rate=gyro*100;
    car_feedback(&car,left,right,gyro,now);
}
void sim_observe_one(unsigned now,int sector,int mm) {
    if(sector>=0&&sector<SECTORS)car_measure(&car,sector,mm,now);
}
/* Deliberately simultaneous triple: stress workload, not physical scan cadence. */
void sim_observe(unsigned now) {
    for(int i=0;i<SECTORS;i++)car_measure(&car,i,2000,now);
}
void sim_tick(unsigned now,int button) { car_tick(&car,now,button!=0); }
int sim_output(int i) {
    return i==0?(int)(car.x*1000):i==1?(int)(car.y*1000):(int)(car.yaw_deg*1000);
}
