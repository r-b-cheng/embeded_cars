#ifndef PATROL_CONTROL_H
#define PATROL_CONTROL_H
#include <stdbool.h>
#include <stdint.h>

enum { FRONT, LEFT, RIGHT, SECTORS };
enum { SONAR_DISPUTE_LIMIT = 2 };
enum { SERVO_AUTO, SERVO_CENTER, SERVO_LEFT, SERVO_RIGHT, SERVO_OFF };
enum { SONAR_OFF, SONAR_FULL, SONAR_STOP_ONLY };
enum { SERVO_DIAGNOSTIC_LIMIT = 35 };
enum { IDLE, DRIVING, BLOCKED, NO_RANGE, LINK_LOST, BUTTON, DONE, FEEDBACK_FAULT, OUTPUT_FAULT };
enum { ROUTE_NONE, ROUTE_LOADING, ROUTE_ACTIVE, ROUTE_DONE, ROUTE_ABORTED, ROUTE_BLOCKED };
enum { ROUTE_WAYPOINTS = 48 };
typedef struct {
    int mm, x, y, heading; /* beam origin in mm, absolute angle in degrees */
    uint32_t stamp;
    bool measured;
} Ray;
typedef struct {
    Ray raw, candidate;
    uint32_t echo_us;
    uint8_t clear_samples, agreeing_samples, disputed_groups;
    bool close_stop;
} SonarReading;
enum { WHEEL_LEFT, WHEEL_RIGHT, WHEELS };
typedef struct {
    uint32_t pulses, window_pulses, silent_ms, driven_at;
    uint32_t last_edge_at;
    bool recent_edge;
    double mm;
    int speed_mm_s, rpm10, sign;
} WheelReading;
enum { TRACE_CAPACITY = 128 };
enum { REVERSE_LIMIT_MM = 300, REVERSE_MAX_PWM = 60 };
enum { TR_COMMAND = 1, TR_CONTROL, TR_IMU, TR_RADIO_RESET, TR_INVALID, TR_UART, TR_LINK,
       TR_DISTANCE_STOP, TR_WALL };
enum { IMU_ISSUE_NONE, IMU_ISSUE_NO_FRAME, IMU_ISSUE_TRANSFER, IMU_ISSUE_BUS_BUSY, IMU_ISSUE_LINES_LOW,
       IMU_ISSUE_BUS_CLEARED, IMU_ISSUE_BUS_CLEAR_FAILED };
typedef struct { uint32_t ms; int kind, a, b; } Trace;
typedef struct {
    uint32_t trace_count;
    Trace trace[TRACE_CAPACITY];
    double x, y, angle;
    bool feedback, imu_ready, task_ended, button_held;
    WheelReading wheels[WHEELS];
    uint32_t speed_stamp, imu_stamp, uart_errors, radio_resets, invalid_requests, max_tick_ms;
    int center_speed, fault, scan_sector;
    double center_mm, window_mm, yaw_deg, task_origin;
    int task_id, target, imu[6];
    uint32_t task_start, disconnects;
    Ray rays[SECTORS];
    uint32_t last_command, last_tick;
    char command;
    int state, left, right, goal_x, goal_y;
    Ray last_valid_rays[SECTORS];
    int motion_pwm;
    bool sonar_bypass, manual_warn_only;
    double motion_heading;
    bool forward_line;
    double line_x, line_y, line_angle;
    uint32_t scan_epoch;
    int servo_mode;
    bool sonar_disabled, sonar_stop_only;
    uint32_t imu_diag, imu_reconfigs, imu_bus_resets;
    double imu_yaw_rate;
    uint32_t turn_quiet_since;
    bool turn_quiet;
    uint32_t last_encoder_motion, distance_cut_at;
    uint32_t odometry_quiet_since;
    double odometry_quiet_yaw;
    bool odometry_quiet, odometry_parked;
    bool distance_cut;
    double heading_integral_trim;
    uint32_t encoder_rises[WHEELS], encoder_same_level_irqs[WHEELS];
    uint32_t link_fault_id, link_fault_ms, link_fault_reason, link_fault_detail;
    double distance_cut_mm;
    uint32_t wall_sample;
    int wall_candidate, wall_direction;
    SonarReading sonar[SECTORS];
    int route[ROUTE_WAYPOINTS][2], route_id, route_status, route_index, route_count, route_pwm;
    uint32_t route_started, route_leg_started;
    int servo_diagnostic_deg;
    bool servo_diagnostic;
} Car;
void car_trace(Car *car, uint32_t now, int kind, int a, int b);
void car_feedback(Car *car, uint32_t left_edges, uint32_t right_edges, double delta_yaw_deg, uint32_t now);
bool car_task(Car *car, char action, int id, int target, uint32_t now);
void car_zero_pose(Car *car);
void car_configure_scan(Car *car, int mode, int sonar_mode);
void car_point_sonar(Car *car, int degrees);
unsigned car_proximity_warnings(const Car *car);
bool car_command(Car *car, char command, uint32_t now);
void car_route_begin(Car *car, int id, int count, int pwm);
void car_route_waypoint(Car *car, int id, int index, int x, int y);
void car_route_start(Car *car, int id, uint32_t now);
void car_tick(Car *car, uint32_t now, bool button);
void car_measure(Car *car, int sector, int mm, uint32_t now);
bool car_measure_echo(Car *car, int sector, int mm, uint32_t echo_us, uint32_t now);
int car_bearing(int sector);
int car_sonar_target(const Car *car, int sector);
double car_heading(const Car *car);
int car_degrees(const Car *car);
#endif
