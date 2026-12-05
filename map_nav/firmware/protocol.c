/* Version N (map_nav v1). Bounded ASCII; deliberately reject old app commands.
 * Transport uses patrol's Request ABI and 896-byte reply capacity.
 */
#include "adapter.h"
#include "../../patrol/firmware/protocol.h"
#include <errno.h>
#include <limits.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static bool integer(const char **at,long lo,long hi,int *out) {
    const char *s=*at;
    if (*s=='-' && lo<0) ++s;
    if (*s<'0'||*s>'9') return false;
    errno=0; char *end; long v=strtol(*at,&end,10);
    if (errno==ERANGE || v<lo || v>hi) return false;
    *out=(int)v; *at=end; return true;
}
bool parse_request(const char *s,Request *r) {
    if (!s || !r || strlen(s)>38) return false;
    *r=(Request){0}; int seq;
    if (!integer(&s,0,65535,&seq) || *s++!=' ' || strncmp(s,"N ",2)) return false;
    s+=2; r->seq=(unsigned)seq; r->extended=r->full=true;
    r->action=*s;
    if (!*s) return false;
    ++s;
    if (r->action=='S') return !*s;
    if (!strchr("DAQ",r->action) || *s++!=' ' || !integer(&s,1,65535,&r->x)) return false;
    if (r->action=='Q') return !*s;
    if (*s++!=' ' || !integer(&s,r->action=='D'?10:-180000,r->action=='D'?1000:180000,&r->y)) return false;
    return r->y!=0 && !*s;
}
void apply_request(Car *c,const Request *r,uint32_t now) {
    (void)nav_command(&map_nav_vehicle,r->action,(uint16_t)r->x,r->y,now);
    map_nav_sync(c);
}
static bool append(char *reply,size_t *used,const char *fmt,...) {
    if (*used>=REPLY_SIZE) return false;
    va_list args; va_start(args,fmt);
    int n=vsnprintf(reply+*used,REPLY_SIZE-*used,fmt,args); va_end(args);
    if (n<0 || (size_t)n>=REPLY_SIZE-*used) return false;
    *used+=(size_t)n; return true;
}
static long rounded(float x) { return (long)lroundf(fminf(1000000000.0f,fmaxf(-1000000000.0f,x))); }
int telemetry(char reply[REPLY_SIZE],const Car *c,const Request *r,Event e,bool failed,uint32_t *cursor) {
    (void)c; (void)cursor;
    const Nav *n=&map_nav_vehicle;
    size_t used=0;
    bool ok=append(reply,&used,"N %u %d %d %lu %u %ld %ld %ld %lu %lu %d %lu %ld %ld %ld",
        r->seq,n->state,n->fault,(unsigned long)n->now,n->task_id,rounded(n->x),rounded(n->y),
        rounded(n->yaw*180000.0f/NAV_PI),(unsigned long)n->pulses[0],(unsigned long)n->pulses[1],
        n->imu_ready,(unsigned long)n->imu_stamp,(long)n->pwm[0],(long)n->pwm[1],rounded(n->travel));
    ok=ok && append(reply,&used," %lu %d %lu %ld %ld %ld %ld %lu %ld %lu %ld %ld %ld %lu %ld %ld %lu",
        (unsigned long)n->scan_id,n->scan_complete,(unsigned long)n->scan_stamp,
        rounded(n->scan_x),rounded(n->scan_y),rounded(n->scan_yaw*180000.0f/NAV_PI),
        (long)n->front_mm,(unsigned long)n->front_at,(long)n->servo_mdeg,(unsigned long)n->max_tick_ms,
        rounded(n->speed[0]),rounded(n->speed[1]),rounded(n->yaw_rate*180000.0f/NAV_PI),
        (unsigned long)n->misses,rounded(n->config.sensor_x_mm),rounded(n->config.body_radius_mm),
        (unsigned long)map_nav_max_loop_us);
    for (unsigned i=0;i<NAV_RAYS;i++) ok=ok && append(reply,&used," %ld",(long)n->scan_mm[i]);
    for (unsigned i=0;i<NAV_RAYS;i++) ok=ok && append(reply,&used," %ld",(long)n->scan_quality[i]);
    ok=ok && append(reply,&used," %lu %lu %d\n",(unsigned long)e.id,(unsigned long)e.code,failed);
    if (!ok) { strcpy(reply,"ERR telemetry\n"); return 14; }
    return (int)used;
}
