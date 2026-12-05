#include "nav.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>

const int32_t nav_bearings_mdeg[NAV_RAYS] = {-35000,-23000,-12000,0,12000,23000,35000};
static float clampf(float x, float a, float b) { return x<a?a:(x>b?b:x); }
static int signf(float x) { return (x>0.0f)-(x<0.0f); }
static bool active(const Nav *n) {
    return n->state==NAV_PREPARE || n->state==NAV_DRIVE || n->state==NAV_TURN ||
           n->state==NAV_SETTLE || n->state==NAV_SCAN || n->state==NAV_WAIT_RANGE;
}
float nav_wrap(float a) {
    if (!isfinite(a)) return 0.0f;
    a = fmodf(a + NAV_PI, 2.0f*NAV_PI);
    if (a<0.0f) a += 2.0f*NAV_PI;
    return a-NAV_PI;
}
static void zero(Nav *n) {
    n->pwm[0]=n->pwm[1]=0;
    n->integral[0]=n->integral[1]=0.0f;
    n->ramp_speed=0.0f;
}
static void fail(Nav *n, NavFault f) {
    zero(n); n->fault=f; n->state=NAV_FAULT;
    n->range_pending=false; n->trigger=false;
}
static void servo(Nav *n, int32_t mdeg, uint32_t now) {
    if (mdeg!=n->servo_mdeg) {
        /* Target settle deadline = measured travel bound plus 100 ms mechanical settling. */
        uint32_t change=(uint32_t)(mdeg>n->servo_mdeg?mdeg-n->servo_mdeg:n->servo_mdeg-mdeg);
        n->servo_at=now+100u+change/200u;
        n->servo_mdeg=mdeg;
        n->range_pending=false; n->trigger=false;
    }
}
NavConfig nav_default_config(void) {
    return (NavConfig){.mm_per_tick={10.21f,10.21f}, .track_mm=135.0f,
        .full_speed_mm_s=300.0f, .cruise_mm_s=120.0f, .turn_rad_s=0.75f,
        .accel_mm_s2=250.0f, .max_pwm=65.0f, .feedforward_offset=0.0f,
        .kp=0.10f, .ki=0.25f, .heading_kp=2.5f, .stop_floor_mm=180.0f,
        .sensor_x_mm=60.0f, .body_radius_mm=100.0f,
        .imu_timeout_ms=100, .range_timeout_ms=250, .lease_ms=650, .stall_ms=1500};
}
bool nav_init(Nav *n, const NavConfig *c, uint32_t now) {
    if (!n || !c) return false;
    const float v[]={c->mm_per_tick[0],c->mm_per_tick[1],c->track_mm,c->full_speed_mm_s,
        c->cruise_mm_s,c->turn_rad_s,c->accel_mm_s2,c->max_pwm,c->kp,c->ki,c->heading_kp,
        c->stop_floor_mm,c->body_radius_mm};
    for (size_t i=0;i<sizeof v/sizeof *v;i++) if (!isfinite(v[i]) || v[i]<=0) return false;
    if (!isfinite(c->feedforward_offset) || c->feedforward_offset<0 || c->feedforward_offset>=c->max_pwm ||
        !isfinite(c->sensor_x_mm) || fabsf(c->sensor_x_mm)>c->body_radius_mm ||
        c->max_pwm>100 || c->cruise_mm_s>c->full_speed_mm_s ||
        c->imu_timeout_ms<20 || c->imu_timeout_ms>500 || c->range_timeout_ms<60 ||
        c->range_timeout_ms>500 || c->lease_ms<100 || c->lease_ms>1000 ||
        c->stall_ms<500 || c->stall_ms>5000) return false;
    memset(n,0,sizeof *n);
    n->config=*c; n->state=NAV_IDLE; n->action='S'; n->now=now;
    n->last_feedback=n->speed_at=n->lease_at=n->servo_at=now;
    n->range_at=now-80u; n->front_mm=-1;
    for (unsigned i=0;i<NAV_RAYS;i++) n->scan_mm[i]=-1;
    return true;
}
void nav_feedback(Nav *n, uint32_t now, uint32_t left, uint32_t right,
                  float dyaw, bool ready, uint32_t imu_stamp) {
    if (!n) return;
    n->imu_ready=ready;
    uint32_t imu_dt=imu_stamp-n->imu_stamp;
    n->imu_stamp=imu_stamp;
    if (!isfinite(dyaw) || fabsf(dyaw)>0.5f) { fail(n,NAV_IMU_STALE); dyaw=0; }
    if (imu_dt && imu_dt<=n->config.imu_timeout_ms)
        n->yaw_rate=dyaw*1000.0f/(float)imu_dt;
    if (!n->initialized_feedback) {
        n->pulses[0]=n->speed_counts[0]=left;
        n->pulses[1]=n->speed_counts[1]=right;
        n->edge_at[0]=n->edge_at[1]=now;
        n->last_feedback=n->speed_at=now;
        n->initialized_feedback=true;
        return;
    }
    uint32_t counts[2]={left,right};
    float ds[2]={0,0};
    for (unsigned i=0;i<2;i++) {
        uint32_t d=counts[i]-n->pulses[i];
        n->pulses[i]=counts[i];
        if (d>100) { fail(n,NAV_UNEXPECTED_MOTION); continue; }
        if (d) {
            n->edge_at[i]=now;
            if (!n->direction[i]) {
                /* Retain the last drive sign through a bounded coast interval: a
                   slow final encoder transition can arrive after apparent rest.
                   Beyond that interval external pushing has unknown direction. */
                if (n->ticks>10) fail(n,NAV_UNEXPECTED_MOTION);
            } else ds[i]=(float)n->direction[i]*(float)d*n->config.mm_per_tick[i];
        }
        if (!n->pwm[i] && now-n->drive_at[i]>1500u && now-n->edge_at[i]>150u)
            n->direction[i]=0;
    }
    float dc=0.5f*(ds[0]+ds[1]);
    n->x+=dc*cosf(n->yaw+0.5f*dyaw);
    n->y+=dc*sinf(n->yaw+0.5f*dyaw);
    n->travel+=dc;
    n->yaw_total+=dyaw; n->yaw=nav_wrap(n->yaw+dyaw);
    uint32_t window=now-n->speed_at;
    if (window>=200u) {
        for (unsigned i=0;i<2;i++) {
            float measured=(float)(counts[i]-n->speed_counts[i])*n->config.mm_per_tick[i]*1000.0f/(float)window;
            n->speed[i]=0.5f*n->speed[i]+0.5f*measured;
            n->speed_counts[i]=counts[i];
        }
        n->speed_dt=(float)window/1000.0f; n->speed_at=now; n->speed_updated=true;
    }
    n->last_feedback=now;
}
void nav_output_fault(Nav *n) { n->output_latched=true; fail(n,NAV_OUTPUT_FAULT); }
bool nav_command(Nav *n, char a, uint16_t id, int32_t target, uint32_t now) {
    if (!n) return false;
    if (a=='S') {
        zero(n); n->action='S';
        n->range_pending=false; n->trigger=false;
        servo(n,0,now);
        if (!n->output_latched && !n->button) { n->state=NAV_IDLE; n->fault=NAV_OK; }
        n->lease_at=now;
        return true;
    }
    if (n->output_latched || n->button || n->state==NAV_FAULT) return false;
    if ((a!='D' && a!='A' && a!='Q') || !id ||
        (a=='D' && (target<10 || target>1000)) ||
        (a=='A' && (!target || target<-180000 || target>180000)) ||
        (a=='Q' && target)) { fail(n,NAV_BAD_COMMAND); return false; }
    if (id==n->task_id) {
        if (a!=n->action || target!=n->target) { fail(n,NAV_BAD_COMMAND); return false; }
        n->lease_at=now;
        return true; /* Repeated leases never restart a task, including after DONE. */
    }
    if (n->task_id && (int16_t)(id-n->task_id)<=0) { fail(n,NAV_BAD_COMMAND); return false; }
    if (active(n)) { fail(n,NAV_BAD_COMMAND); return false; }
    n->task_id=id; n->action=a; n->target=target;
    n->task_at=n->phase_at=n->lease_at=now;
    n->state=NAV_PREPARE; n->fault=NAV_OK; n->settle_good=0;
    n->task_origin=(a=='A'?n->yaw_total:n->travel);
    n->task_heading=n->yaw; n->task_x=n->x; n->task_y=n->y;
    zero(n); servo(n,0,now);
    return true;
}
static bool front_fresh(const Nav *n, uint32_t now) {
    return n->front_seen && now-n->front_at<=n->config.range_timeout_ms &&
        fabsf(nav_wrap(n->yaw-n->front_yaw))<0.20f &&
        fabsf(n->x-n->front_x)+fabsf(n->y-n->front_y)<100.0f;
}
static float front_remaining(const Nav *n) {
    float moved=hypotf(n->x-n->front_x,n->y-n->front_y);
    return (float)n->front_mm-moved;
}
static bool quiet(const Nav *n, uint32_t now) {
    return now-n->edge_at[0]>=150u && now-n->edge_at[1]>=150u &&
        n->imu_ready && now-n->imu_stamp<=n->config.imu_timeout_ms && fabsf(n->yaw_rate)<0.18f;
}
static void begin_settle(Nav *n, uint32_t now) {
    zero(n); n->state=NAV_SETTLE; n->phase_at=now; n->settle_good=0;
}
static void set_speed(Nav *n, float left, float right, float dt, uint32_t now) {
    float refs[2]={left,right};
    for (unsigned i=0;i<2;i++) {
        float target=fabsf(refs[i]); int sign=signf(refs[i]);
        if (target<1.0f || !sign) { n->pwm[i]=0; n->integral[i]=0; continue; }
        float error=target-n->speed[i];
        float ff=n->config.feedforward_offset+target*100.0f/n->config.full_speed_mm_s;
        float proposed=n->integral[i];
        if (n->speed_updated) proposed=clampf(proposed+n->config.ki*error*n->speed_dt,-30.0f,30.0f);
        float u=ff+n->config.kp*error+proposed;
        if ((u<=n->config.max_pwm && u>=0) || (u>n->config.max_pwm && error<0) || (u<0 && error>0))
            n->integral[i]=proposed;
        u=clampf(ff+n->config.kp*error+n->integral[i],0,n->config.max_pwm);
        /* PWM slew bounds acceleration and avoids abrupt electrical reversal. */
        float old=fabsf((float)n->pwm[i]);
        u=clampf(u,fmaxf(0,old-200.0f*dt),old+100.0f*dt);
        n->pwm[i]=sign*(int32_t)lroundf(u);
        if (n->pwm[i]) { n->direction[i]=sign; n->drive_at[i]=now; }
    }
    n->speed_updated=false;
}
static void schedule_range(Nav *n, uint32_t now) {
    if (n->range_pending && now-n->range_requested_at>=35u)
        nav_range(n,now,-1);
    if (!n->range_pending && !n->trigger && (int32_t)(now-n->servo_at)>=0 && now-n->range_at>=80u) {
        n->trigger=true; n->range_pending=true; n->range_requested_at=now; n->range_at=now;
    }
}
bool nav_take_trigger(Nav *n) { bool t=n->trigger; n->trigger=false; return t; }
void nav_range(Nav *n, uint32_t now, int32_t mm) {
    if (!n || !n->range_pending) return;
    n->range_pending=false; n->trigger=false;
    bool valid=mm>=20 && mm<=4000;
    if (!n->servo_mdeg) {
        if (valid) {
            n->front_seen=true; n->front_mm=mm; n->front_at=now; n->misses=0;
            n->front_x=n->x; n->front_y=n->y; n->front_yaw=n->yaw;
            if ((n->state==NAV_DRIVE || n->state==NAV_TURN) && mm<120) {
                zero(n); n->state=NAV_BLOCKED; n->phase_at=now;
            }
        } else ++n->misses;
    }
    if (n->state==NAV_SCAN && n->scan_index<NAV_RAYS &&
        n->servo_mdeg==nav_bearings_mdeg[n->scan_index]) {
        if (valid && n->scan_valid<3) n->samples[n->scan_valid++]=mm;
        if (++n->scan_attempts>=3) {
            for (unsigned i=0;i<n->scan_valid;i++) for (unsigned j=i+1;j<n->scan_valid;j++)
                if (n->samples[j]<n->samples[i]) { int32_t t=n->samples[i]; n->samples[i]=n->samples[j]; n->samples[j]=t; }
            n->scan_mm[n->scan_index]=n->scan_valid?n->samples[n->scan_valid/2]:-1;
            n->scan_quality[n->scan_index]=(int32_t)n->scan_valid;
            n->scan_index++; n->scan_attempts=n->scan_valid=0;
            servo(n,n->scan_index<NAV_RAYS?nav_bearings_mdeg[n->scan_index]:0,now);
        }
    }
}
void nav_tick(Nav *n, uint32_t now, bool emergency_button) {
    if (!n) return;
    uint32_t elapsed=now-n->now;
    n->now=now; n->button=emergency_button; ++n->ticks;
    if (elapsed>n->max_tick_ms) n->max_tick_ms=elapsed;
    if (emergency_button) fail(n,NAV_ESTOP);
    if (n->output_latched) fail(n,NAV_OUTPUT_FAULT);
    if (active(n)) {
        if (elapsed>60u) fail(n,NAV_SCHEDULER_FAULT);
        else if (now-n->lease_at>n->config.lease_ms) fail(n,NAV_LINK_LOST);
        else if (!n->initialized_feedback || !n->imu_ready || now-n->imu_stamp>n->config.imu_timeout_ms)
            fail(n,NAV_IMU_STALE);
        else if (now-n->task_at>30000u) fail(n,NAV_TASK_TIMEOUT);
    }
    if (n->state==NAV_FAULT) { zero(n); servo(n,0,now); schedule_range(n,now); return; }
    float dt=clampf((float)elapsed/1000.0f,0.0f,0.06f);
    if (n->state==NAV_PREPARE) {
        zero(n);
        if (quiet(n,now)) n->settle_good+=elapsed;
        else n->settle_good=n->settle_good>elapsed?n->settle_good-elapsed:0;
        if (now-n->phase_at>3000u) fail(n,quiet(n,now)?NAV_RANGE_STALE:NAV_NOT_STILL);
        else if (n->settle_good>=150u && now-n->phase_at>=250u) {
            if (n->action=='Q') {
                n->state=NAV_SCAN; n->scan_complete=false; n->scan_id=n->task_id;
                n->scan_stamp=now; n->scan_x=n->x; n->scan_y=n->y; n->scan_yaw=n->yaw;
                n->scan_index=n->scan_attempts=n->scan_valid=0;
                for (unsigned i=0;i<NAV_RAYS;i++) { n->scan_mm[i]=-1; n->scan_quality[i]=0; }
                servo(n,nav_bearings_mdeg[0],now);
            } else if (front_fresh(n,now) || n->action=='A') {
                n->state=n->action=='D'?NAV_DRIVE:NAV_TURN;
                n->phase_at=now; n->edge_at[0]=n->edge_at[1]=now;
            }
        }
    } else if (n->state==NAV_DRIVE || n->state==NAV_TURN || n->state==NAV_WAIT_RANGE) {
        if (n->action=='D' && !front_fresh(n,now)) {
            if (n->state!=NAV_WAIT_RANGE) n->phase_at=now;
            zero(n); n->state=NAV_WAIT_RANGE;
            if (now-n->phase_at>2000u) fail(n,NAV_RANGE_STALE);
        } else {
            n->state=n->action=='D'?NAV_DRIVE:NAV_TURN;
            float velocity=n->config.cruise_mm_s;
            float stop=n->config.stop_floor_mm+velocity*0.15f+velocity*velocity/(2.0f*n->config.accel_mm_s2);
            /* Pure yaw keeps a conservative circular footprint invariant. The host
             * checks that footprint before A. A front no-echo alone must not strand
             * a rotation halfway; fresh close echoes and translational drift still stop. */
            if (n->state==NAV_TURN && hypotf(n->x-n->task_x,n->y-n->task_y)>30.0f) fail(n,NAV_UNEXPECTED_MOTION);
            if (n->state!=NAV_FAULT && front_fresh(n,now) &&
                front_remaining(n)<(n->state==NAV_DRIVE?stop:120.0f)) {
                zero(n); n->state=NAV_BLOCKED; n->phase_at=now;
            } else if(n->state!=NAV_FAULT) {
                for (unsigned i=0;i<2;i++)
                    if (abs(n->pwm[i])>=15 && now-n->edge_at[i]>n->config.stall_ms)
                        fail(n,i==0?NAV_LEFT_STALL:NAV_RIGHT_STALL);
                if (n->state!=NAV_FAULT) {
                    if (n->action=='D') {
                        float remaining=(float)n->target-(n->travel-n->task_origin);
                        float error=nav_wrap(n->task_heading-n->yaw);
                        if (fabsf(error)>0.6f) fail(n,NAV_UNEXPECTED_MOTION);
                        else if (remaining<=5.0f) begin_settle(n,now);
                        else {
                            float wanted=fminf(velocity,fmaxf(45.0f,remaining*1.5f));
                            n->ramp_speed=fminf(wanted,n->ramp_speed+n->config.accel_mm_s2*dt);
                            float w=clampf(n->config.heading_kp*error,-0.5f,0.5f);
                            float differential=clampf(n->config.track_mm*w*0.5f,-n->ramp_speed*0.7f,n->ramp_speed*0.7f);
                            set_speed(n,n->ramp_speed-differential,n->ramp_speed+differential,dt,now);
                        }
                    } else {
                        float remaining=(float)n->target*(NAV_PI/180000.0f)-(n->yaw_total-n->task_origin);
                        if (fabsf(remaining)<0.018f || signf(remaining)!=signf((float)n->target)) begin_settle(n,now);
                        else {
                            float w=signf(remaining)*clampf(2.0f*fabsf(remaining),0.22f,n->config.turn_rad_s);
                            float v=n->config.track_mm*w*0.5f;
                            set_speed(n,-v,v,dt,now);
                        }
                    }
                }
            }
        }
    } else if (n->state==NAV_SETTLE) {
        zero(n);
        if (quiet(n,now)) n->settle_good+=elapsed;
        else n->settle_good=n->settle_good>elapsed?n->settle_good-elapsed:0;
        if (n->settle_good>=200u && now-n->phase_at>=300u) n->state=NAV_DONE;
        else if (now-n->phase_at>3000u) fail(n,quiet(n,now)?NAV_RANGE_STALE:NAV_NOT_STILL);
    } else if (n->state==NAV_SCAN) {
        zero(n);
        if (hypotf(n->x-n->scan_x,n->y-n->scan_y)>15.0f || fabsf(nav_wrap(n->yaw-n->scan_yaw))>0.035f)
            fail(n,NAV_UNEXPECTED_MOTION);
        else if (n->scan_index==NAV_RAYS && (int32_t)(now-n->servo_at)>=0) {
            n->scan_complete=true; n->state=NAV_DONE;
        } else if (now-n->scan_stamp>8000u) fail(n,NAV_TASK_TIMEOUT);
    } else zero(n);
    schedule_range(n,now);
}
