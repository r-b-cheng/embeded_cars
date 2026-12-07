#include <string.h>
#include "control.h"
static Car car;
void fb_reset(void) { memset(&car,0,sizeof car); car.command='S';car.imu_ready=true; }
void fb_step(unsigned ms,unsigned left,unsigned right,double gyro,int dl,int dr) {
    car.left=dl;car.right=dr;
    car_feedback(&car,left,right,gyro,ms);
}
void fb_pose(double *out) {out[0]=car.x;out[1]=car.y;out[2]=car.yaw_deg;}
