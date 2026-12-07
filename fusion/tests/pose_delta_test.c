#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "pose_delta.h"
static void close_to(float a, float b) { assert(fabsf(a-b) < 0.001f); }
int main(void) {
    float p[2];
    pose_delta(10,10,0,0,p); close_to(p[0],10); close_to(p[1],0);
    pose_delta(-10,-10,0,0,p); close_to(p[0],-10);
    pose_delta(-10,10,0,0.3f,p); close_to(p[0],0); close_to(p[1],0);
    pose_delta(-52.1f,41.7f,0,0.785398163f,p);
    assert(p[0] < -4.5f && p[0] > -5.0f && p[1] < -1.8f);
    pose_delta(0,20,0,1.570796327f,p);
    close_to(p[0],20/3.141592654f); close_to(p[1],20/3.141592654f);
    pose_delta(10,10,1.2f,1e-8f,p); assert(isfinite(p[0]) && isfinite(p[1]));
    puts("pose_delta: straight/reverse/pivot/unequal-pivot/arc/small-angle passed");
}
