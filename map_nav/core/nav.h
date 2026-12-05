#ifndef MAP_NAV_CORE_H
#define MAP_NAV_CORE_H
/* Portable, allocation-free real-time controller. mm, seconds, radians.
 * All calls run in the main context. Hardware ISRs only capture inputs.
 * uint32_t timestamps/counters use modulo arithmetic; intervals < 2^31 ms.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define NAV_RAYS 7
#define NAV_PI 3.14159265358979323846f
#define NAV_REPLY_SIZE 896

typedef enum {
    NAV_IDLE, NAV_PREPARE, NAV_DRIVE, NAV_TURN, NAV_SETTLE,
    NAV_SCAN, NAV_DONE, NAV_WAIT_RANGE, NAV_BLOCKED, NAV_FAULT
} NavState;
typedef enum {
    NAV_OK, NAV_IMU_STALE, NAV_LEFT_STALL, NAV_RIGHT_STALL,
    NAV_TASK_TIMEOUT, NAV_BAD_COMMAND, NAV_OUTPUT_FAULT,
    NAV_LINK_LOST, NAV_ESTOP, NAV_RANGE_STALE, NAV_UNEXPECTED_MOTION,
    NAV_SCHEDULER_FAULT, NAV_NOT_STILL
} NavFault;

typedef struct {
    float mm_per_tick[2], track_mm, full_speed_mm_s;
    float cruise_mm_s, turn_rad_s, accel_mm_s2, max_pwm;
    float feedforward_offset, kp, ki, heading_kp;
    float stop_floor_mm, sensor_x_mm, body_radius_mm;
    uint32_t imu_timeout_ms, range_timeout_ms, lease_ms, stall_ms;
} NavConfig;

typedef struct {
    NavConfig config;
    NavState state;
    NavFault fault;
    char action;
    uint16_t task_id;
    int32_t target;
    float x, y, yaw, yaw_total, yaw_rate, travel;
    float task_origin, task_heading, task_x, task_y, ramp_speed;
    float speed[2], integral[2], speed_dt;
    int32_t pwm[2], direction[2];
    uint32_t pulses[2], speed_counts[2], edge_at[2], drive_at[2];
    uint32_t now, last_feedback, imu_stamp, speed_at, task_at, phase_at, lease_at;
    uint32_t max_tick_ms, ticks, range_at, front_at, range_requested_at, servo_at;
    uint32_t scan_stamp, scan_id;
    float front_x, front_y, front_yaw, scan_x, scan_y, scan_yaw;
    int32_t front_mm, servo_mdeg, scan_mm[NAV_RAYS], scan_quality[NAV_RAYS];
    int32_t samples[3];
    uint32_t scan_index, scan_attempts, scan_valid, misses, settle_good;
    bool initialized_feedback, imu_ready, front_seen, range_pending, trigger;
    bool scan_complete, button, output_latched, speed_updated;
} Nav;

extern const int32_t nav_bearings_mdeg[NAV_RAYS];
NavConfig nav_default_config(void);
bool nav_init(Nav *n, const NavConfig *config, uint32_t now);
void nav_feedback(Nav *n, uint32_t now, uint32_t left, uint32_t right,
                  float yaw_delta_rad, bool imu_ready, uint32_t imu_stamp);
bool nav_command(Nav *n, char action, uint16_t task_id, int32_t target, uint32_t now);
void nav_tick(Nav *n, uint32_t now, bool emergency_button);
void nav_range(Nav *n, uint32_t now, int32_t distance_mm);
void nav_output_fault(Nav *n);
float nav_wrap(float angle);
/* One-shot trigger: adapter must consume it and later call nav_range, including -1 on timeout. */
bool nav_take_trigger(Nav *n);
#endif
