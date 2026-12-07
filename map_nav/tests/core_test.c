#include "adapter.h"
#include "imu_filter.h"
#include "protocol.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static unsigned checks;
#define CHECK(x) do {assert(x); ++checks;}while(0)
static void fresh(Nav *n,uint32_t now,uint32_t l,uint32_t r,float yaw){
    nav_feedback(n,now,l,r,yaw,true,now);
    nav_tick(n,now,false);
    if(nav_take_trigger(n))nav_range(n,now,2000);
}
static void ready_drive(Nav *n,NavConfig *c){
    CHECK(nav_init(n,c,0));
    for(uint32_t t=10;t<=300;t+=10)fresh(n,t,0,0,0);
    CHECK(nav_command(n,'D',1,300,300));
    for(uint32_t t=310;t<=700;t+=10){fresh(n,t,0,0,0);if(t%100==0)nav_command(n,'D',1,300,t);}
    CHECK(n->state==NAV_DRIVE && n->pwm[0]>0);
}
static void fault_regressions(void){
    Nav n;NavConfig c=nav_default_config();
    ready_drive(&n,&c);
    /* A missing I2C frame preserves the last timestamp; only stale feedback stops. */
    for(uint32_t t=710;t<=790;t+=10){nav_feedback(&n,t,0,0,0,true,700);nav_tick(&n,t,false);}
    CHECK(n.state==NAV_DRIVE);
    nav_feedback(&n,810,0,0,0,false,700);nav_tick(&n,810,false);
    CHECK(n.fault==NAV_IMU_STALE && !n.pwm[0] && !n.pwm[1]);
    nav_feedback(&n,820,0,0,0,true,820);nav_tick(&n,820,false);
    CHECK(n.state==NAV_FAULT);CHECK(!nav_command(&n,'D',2,300,820));
    CHECK(nav_command(&n,'S',0,0,820));CHECK(nav_command(&n,'D',2,300,820));
    ready_drive(&n,&c);
    uint32_t last=n.front_at;
    for(uint32_t t=710;t<=1000;t+=10){
        nav_feedback(&n,t,0,0,0,true,t);nav_tick(&n,t,false);
        if(nav_take_trigger(&n))nav_range(&n,t,-1);
        if(t%100==0)nav_command(&n,'D',1,300,t);
    }
    CHECK(n.state==NAV_WAIT_RANGE && !n.pwm[0] && n.front_at==last);
    for(uint32_t t=1010;t<=1200;t+=10){fresh(&n,t,0,0,0);if(t%100==0)nav_command(&n,'D',1,300,t);}
    CHECK(n.state==NAV_DRIVE);
    for(uint32_t t=1210;t<=3500;t+=10){
        nav_feedback(&n,t,0,0,0,true,t);nav_tick(&n,t,false);
        if(nav_take_trigger(&n))nav_range(&n,t,-1);
        if(t%100==0)nav_command(&n,'D',1,300,t);
    }
    CHECK(n.fault==NAV_RANGE_STALE && !n.pwm[1]);
    ready_drive(&n,&c);
    n.range_pending=true;nav_range(&n,710,80);
    CHECK(n.state==NAV_BLOCKED && !n.pwm[0]);
    n.range_pending=false;nav_range(&n,720,3000);CHECK(n.front_mm==80);
    ready_drive(&n,&c);nav_tick(&n,710,true);
    CHECK(n.fault==NAV_ESTOP && !n.pwm[0]);nav_command(&n,'S',0,0,710);
    CHECK(n.state==NAV_FAULT);nav_tick(&n,720,false);nav_command(&n,'S',0,0,720);CHECK(n.state==NAV_IDLE);
    ready_drive(&n,&c);nav_command(&n,'S',0,0,700);
    nav_feedback(&n,1200,1,1,0,true,1200);
    CHECK(n.fault==NAV_OK && n.travel>10); /* final slow pulse after coast */
    nav_feedback(&n,2300,1,1,0,true,2300);nav_feedback(&n,2400,2,2,0,true,2400);
    CHECK(n.fault==NAV_UNEXPECTED_MOTION); /* external push, sign no longer known */
    CHECK(nav_init(&n,&c,0));nav_feedback(&n,10,UINT32_MAX-1u,UINT32_MAX-1u,0,true,10);
    n.direction[0]=n.direction[1]=1;n.drive_at[0]=n.drive_at[1]=20;
    nav_feedback(&n,20,1,1,0,true,20);CHECK(fabsf(n.travel-30.63f)<0.001f);
    ready_drive(&n,&c);
    for(uint32_t t=710;t<=2400;t+=10){
        fresh(&n,t,0,(t-700)/100u,0);
        if(t%100==0)nav_command(&n,'D',1,300,t);
    }
    CHECK(n.fault==NAV_LEFT_STALL && !n.pwm[0] && !n.pwm[1]);
    CHECK(nav_init(&n,&c,0));for(uint32_t t=10;t<=300;t+=10)fresh(&n,t,0,0,0);
    nav_command(&n,'Q',1,0,300);
    for(uint32_t t=310;t<=6000;t+=10){
        nav_feedback(&n,t,0,0,0,true,t);nav_tick(&n,t,false);
        if(nav_take_trigger(&n))nav_range(&n,t,-1);
        if(t%100==0)nav_command(&n,'Q',1,0,t);
    }
    CHECK(n.scan_complete && n.state==NAV_DONE);
    for(unsigned i=0;i<NAV_RAYS;i++)CHECK(n.scan_quality[i]==0 && n.scan_mm[i]==-1);
}
int main(void){
    Nav n;NavConfig c=nav_default_config();CHECK(nav_init(&n,&c,0));
    CHECK(sizeof n<1024);CHECK(!nav_take_trigger(&n));
    c.mm_per_tick[0]=NAN;CHECK(!nav_init(&n,&c,0));c=nav_default_config();
    for(uint32_t t=10;t<=300;t+=10)fresh(&n,t,0,0,0);
    CHECK(nav_command(&n,'D',1,300,300));
    for(uint32_t t=310;t<=900;t+=10){fresh(&n,t,0,0,0);if(t%100==0)CHECK(nav_command(&n,'D',1,300,t));}
    CHECK(n.state==NAV_DRIVE);CHECK(n.pwm[0]>0 && n.pwm[1]>0);
    CHECK(nav_command(&n,'S',0,0,900));CHECK(n.pwm[0]==0 && n.pwm[1]==0);
    CHECK(!nav_command(&n,'D',1,200,900));CHECK(n.fault==NAV_BAD_COMMAND);
    CHECK(nav_command(&n,'S',0,0,900));
    CHECK(nav_command(&n,'D',2,300,900));
    for(uint32_t t=910;t<=1600;t+=10)fresh(&n,t,0,0,0);
    CHECK(n.fault==NAV_LINK_LOST && !n.pwm[0]);
    nav_output_fault(&n);CHECK(nav_command(&n,'S',0,0,1610));CHECK(n.fault==NAV_OUTPUT_FAULT);
    CHECK(!nav_command(&n,'D',3,300,1610));
    CHECK(nav_init(&n,&c,0));for(uint32_t t=10;t<=300;t+=10)fresh(&n,t,0,0,0);
    CHECK(nav_command(&n,'Q',1,0,300));
    for(uint32_t t=310;t<=6000;t+=10){fresh(&n,t,0,0,0);if(t%100==0)nav_command(&n,'Q',1,0,t);}
    CHECK(n.state==NAV_DONE && n.scan_complete);for(unsigned i=0;i<7;i++)CHECK(n.scan_mm[i]==2000&&n.scan_quality[i]==3);
    uint32_t scan=n.scan_id;CHECK(nav_command(&n,'Q',1,0,6000));CHECK(n.scan_id==scan&&n.state==NAV_DONE);
    CHECK(nav_init(&n,&c,0xfffffff0u));fresh(&n,0xfffffffau,0,0,0);fresh(&n,4,0,0,0);CHECK(n.max_tick_ms==10);
    CHECK(nav_command(&n,'D',1,300,4));nav_tick(&n,100,false);CHECK(n.fault==NAV_SCHEDULER_FAULT);
    CHECK(nav_init(&n,&c,0));fresh(&n,10,0,0,0);nav_feedback(&n,20,1000,0,0,true,20);CHECK(n.fault==NAV_UNEXPECTED_MOTION);
    ImuFilter f;imu_filter_init(&f);int16_t a[6]={0,0,16384,0,0,13};
    for(uint32_t i=1;i<=99;i++){
        imu_filter_sample(&f,i*20,a,true);imu_filter_missing(&f,i*20+10);
        if(i%7==0)imu_filter_sample(&f,i*20+1,a,false);
    }
    CHECK(!f.calibrated && f.accepted==99);
    imu_filter_sample(&f,2010,a,true);CHECK(f.calibrated && f.ready);
    float bias=f.bias;imu_filter_missing(&f,2300);CHECK(!f.ready && f.calibrated && f.bias==bias);
    a[5]=144;CHECK(imu_filter_sample(&f,2310,a,false)==0);CHECK(f.ready);
    CHECK(fabsf(imu_filter_sample(&f,2320,a,false)-0.000174533f)<1e-6f);
    unsigned accepted=f.accepted;imu_filter_sample(&f,2320,a,true);CHECK(f.accepted==accepted);
    Request r;
    const char *bad[]={"0 W S","1 N D 0 100","2 N D 1 0","2 N A 1 180001","2 N Q 1 7","-1 N S","65536 N S","0 N S extra","1 N D 1 100000000000000000000000000"};
    for(unsigned i=0;i<sizeof bad/sizeof *bad;i++)CHECK(!parse_request(bad[i],&r));
    CHECK(parse_request("65535 N D 65535 1000",&r));CHECK(r.seq==65535&&r.y==1000);
    CHECK(parse_request("0 N Q 1",&r));CHECK(r.action=='Q');
    Car car={0};map_nav_init(&car,0);char reply[REPLY_SIZE];uint32_t cursor=0;
    int len=telemetry(reply,&car,&r,(Event){0},false,&cursor);CHECK(len>0&&len<REPLY_SIZE);
    unsigned spaces=0;for(int i=0;i<len;i++)if(reply[i]==' ')spaces++;
    CHECK(spaces==49 && reply[len-1]=='\n');
    CHECK(car_task(&car,'D',1,300,10));
    CHECK(car.command=='D' && car.task_id==1 && car.target==300);
    CHECK(car_task(&car,'D',1,300,20));
    CHECK(!car_task(&car,'D',1,400,30));
    CHECK(car.state==FEEDBACK_FAULT && car.fault==NAV_BAD_COMMAND);
    /* Deterministic invalid-input fuzz; no hardware access. */
    uint32_t seed=42;for(unsigned k=0;k<10000;k++){
        char s[80];unsigned length=k%79;
        for(unsigned i=0;i<length;i++){seed=1664525*seed+1013904223;s[i]=(char)(1+seed%126);}
        s[length]=0;(void)parse_request(s,&r);
    }
    fault_regressions();
    printf("%u assertions + 10000 malformed protocol cases passed; Nav=%zu bytes\n",checks,sizeof n);
    return 0;
}
