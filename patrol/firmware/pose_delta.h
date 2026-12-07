#ifndef PATROL_POSE_DELTA_H
#define PATROL_POSE_DELTA_H
#include <math.h>
/* Signed wheel motion projected using the independently measured IMU yaw change.
 * Units: mm, radians. No allocation, global state, sensor fusion or control writes.
 * Counts are distance magnitudes: callers MUST restore direction before calling.
 * Single-channel encoders cannot observe unpowered pushing or lateral slip.
 */
static inline void pose_delta(float left_mm, float right_mm, float yaw_rad,
                              float delta_yaw_rad, float out[2]) {
    const float h = 0.5f * delta_yaw_rad;
    const float sinc = fabsf(h) < 1e-3f ? 1.0f - h*h/6.0f : sinf(h)/h;
    const float travel = 0.5f * (left_mm + right_mm) * sinc;
    const float mid = yaw_rad + h;
    out[0] = travel * cosf(mid);
    out[1] = travel * sinf(mid);
}
#endif
