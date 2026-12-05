#include "imu_filter.h"
#include <math.h>
#include <string.h>
void imu_filter_init(ImuFilter *f) { memset(f,0,sizeof *f); }
void imu_filter_missing(ImuFilter *f,uint32_t now) {
    if(!f->have_stamp || now-f->stamp>100u) f->ready=false;
}
float imu_filter_sample(ImuFilter *f,uint32_t now,const int16_t a[6],bool still) {
    uint32_t dt=now-f->stamp;
    if(f->have_stamp && !dt) return 0; /* A cached frame cannot advance calibration. */
    float delta=0.0f;
    if(!f->calibrated) {
        float acceleration=((float)a[0]*a[0]+(float)a[1]*a[1]+(float)a[2]*a[2])/(16384.0f*16384.0f);
        bool acceptable=still && fabsf((float)a[3])<655 && fabsf((float)a[4])<655 &&
            fabsf((float)a[5])<655 && acceleration>0.64f && acceleration<1.44f;
        if(f->accepted>=20u && fabsf((float)a[5]-f->mean)>80.0f) acceptable=false;
        if(acceptable) {
            ++f->accepted;
            float d=(float)a[5]-f->mean;
            f->mean+=d/(float)f->accepted;f->m2+=d*((float)a[5]-f->mean);
            if(f->accepted>=100u) {
                if(f->m2/(float)(f->accepted-1)<1600.0f) { f->bias=f->mean;f->calibrated=true; }
                else { /* A genuinely inconsistent window is discarded, not one lost packet. */
                    f->accepted=0;f->mean=f->m2=0;f->rejected++;
                }
            }
        } else ++f->rejected;
    } else if(f->have_stamp && dt<=100u) {
        delta=((float)a[5]-f->bias)*(0.017453292519943295f/131.0f)*(float)dt/1000.0f;
    }
    f->stamp=now;f->have_stamp=true;f->ready=f->calibrated;
    return delta;
}
