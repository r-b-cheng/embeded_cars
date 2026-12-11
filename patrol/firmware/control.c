#include "control.h"
#include <math.h>
#include <stdlib.h>
#include "calibration.h"
#include "pose_delta.h"

/* Open-loop estimates: calibrate under load on the actual floor. */
#define FULL_SPEED_MM_S 300.0

#define DUTY 40
#define PI 3.141592653589793
#define LEASE_MS 650u
#define FRONT_MAX_AGE 450u
#define SIDE_MAX_AGE 850u
#define FRONT_STOP_MM 50
#define FRONT_SLOW_MM 100
#define SONAR_RELEASE_MM 70
#define SONAR_CLEAR_SAMPLES 3
#define SONAR_TRACK_AGE_MS 1400u
#define SONAR_STABLE_SAMPLES 3
#define TEST_ECHO_MAX_AGE 750u
#define TEST_STOP_MM 100
#define BYPASS_TASK_LIMIT_MS 5000u
#define HEADING_GAIN 1.25
#define HEADING_INTEGRAL_GAIN 1.0
#define HEADING_MAX_INTEGRAL_TRIM 4.0
#define HEADING_RATE_GAIN 0.22
#define HEADING_MAX_RATE_TRIM 4.0
#define HEADING_MAX_TRIM 12
#define HEADING_MIN_DUTY 20
#define TURN_POSITION_GAIN 2.5
#define TURN_RATE_DAMPING 0.22
#define TURN_COAST_SECONDS 0.060
/* On this chassis, 46% stalled under load. Both floors respect the requested limit. */
#define TURN_START_DUTY 55
#define TURN_MOVING_DUTY 50
#define TURN_QUIET_RATE 4.0
#define TURN_QUIET_MS 120u
#define PARKED_CONFIRM_MS 750u
#define ROLLING_EDGE_WINDOW_MS 250u
#define PARKED_YAW_BAND_DEG 1.5
#define DISTANCE_QUIET_MS 120u
#define DISTANCE_STOP_LEAD_SECONDS 0.065
#define DISTANCE_STOP_MAX_LEAD_MM 18.0
#define DISTANCE_SHORT_LEAD_FRACTION 0.025
#define DISTANCE_STOP_MIN_MM 250
#define LINE_LOOKAHEAD_MM 250.0
#define LINE_MAX_CORRECTION_DEG 12.0
#define LEGACY_SIDE_STOP_MM 160
#define BODY_HALF_WIDTH_MM 75
#define SIDE_STOP_MM 50
#define SIDE_SLOW_MM 100
#define WALL_TRIGGER_MM 130
#define WALL_SINGLE_TARGET_MM 300
#define WALL_ENTER_ERROR_MM 32
#define WALL_SETTLE_ERROR_MM 18
#define WALL_HEADING_LIMIT_DEG 10.0
#define WALL_APPROACH_START_MM 300.0
#define WALL_APPROACH_END_MM 90.0
#define TURN_CLEAR_RADIUS_MM 200

static const int bearing[SECTORS] = {0, 35, -35}; /* measure on fitted horn */

int car_bearing(int sector) { return bearing[sector]; }

int car_sonar_target(const Car *car, int sector) {
    return car->servo_diagnostic ? car->servo_diagnostic_deg : bearing[sector];
}

double car_heading(const Car *car) { return car->angle * 180 / PI; }

int car_degrees(const Car *car) { return (int)lround(car_heading(car)); }

void car_trace(Car *car, uint32_t now, int kind, int a, int b) {
    car->trace[car->trace_count++ % TRACE_CAPACITY] = (Trace){now, kind, a, b};
}

static bool valid_range(int mm) {
    return mm >= 20 && mm <= 4000;
}

static double gap_at_pose(const Car *car, const Ray *ray, int sector) {
    const double scan = (ray->heading - bearing[sector]) * PI / 180;
    const double dx = ray->x - car->x, dy = ray->y - car->y;
    if (sector == FRONT)
        return ray->mm + dx * cos(scan) + dy * sin(scan);
    const double lateral = dy * cos(scan) - dx * sin(scan) + ray->mm * sin(bearing[sector] * PI / 180);
    return (sector == LEFT ? lateral : -lateral) - BODY_HALF_WIDTH_MM;
}

static bool near_obstacle(double gap, int sector) {
    return sector == FRONT ? gap <= FRONT_STOP_MM : gap < SIDE_STOP_MM;
}

static bool comparable(const Ray *older, const Ray *newer) {
    return older->measured && valid_range(older->mm) && newer->stamp - older->stamp <= SONAR_TRACK_AGE_MS &&
        fabs(remainder(newer->heading - older->heading, 360)) <= 12 &&
        abs(newer->x - older->x) <= 120 && abs(newer->y - older->y) <= 120;
}

static bool same_echo(const Ray *older, const Ray *newer) {
    if (!comparable(older, newer))
        return false;
    const double a = older->heading * PI / 180;
    const double predicted = older->mm + (older->x - newer->x) * cos(a) + (older->y - newer->y) * sin(a);
    // Allow beam rotation and modest changes in a nearby wall return.
    const double turn = fabs(remainder(newer->heading - older->heading, 360)) * PI / 180;
    const double tolerance = 100 + older->mm * (0.04 + sin(turn));
    return fabs(newer->mm - predicted) <= tolerance;
}

bool car_measure_echo(Car *car, int sector, int mm, uint32_t echo_us, uint32_t now) {
    SonarReading *reading = &car->sonar[sector];
    const Ray previous = reading->raw;
    if (previous.measured && previous.stamp == now)
        return reading->candidate.measured;
    const Ray sample = {mm, (int)lround(car->x), (int)lround(car->y),
                        car_degrees(car) + car_sonar_target(car, sector), now, true};
    reading->raw = sample;
    reading->echo_us = echo_us;
    if (!valid_range(mm)) {
        reading->candidate = (Ray){0};
        reading->clear_samples = reading->agreeing_samples = 0;
        if (!car->feedback)
            car->rays[sector] = sample;
        return false;
    }
    car->last_valid_rays[sector] = sample;
    Ray *accepted = &car->rays[sector];
    if (!car->feedback || !comparable(accepted, &sample)) {
        *accepted = sample;
        reading->candidate = (Ray){0};
        reading->agreeing_samples = 1;
        reading->disputed_groups = 0;
    } else if (same_echo(accepted, &sample)) {
        *accepted = sample;
        reading->candidate = (Ray){0};
        if (reading->agreeing_samples < SONAR_STABLE_SAMPLES &&
            ++reading->agreeing_samples == SONAR_STABLE_SAMPLES)
            reading->disputed_groups = 0;
    } else if (same_echo(&reading->candidate, &sample)) {
        *accepted = sample;
        reading->candidate = (Ray){0};
        reading->agreeing_samples = 2;
    } else {
        reading->candidate = sample;
        reading->agreeing_samples = 0;
        // Distinct jumps before a stable run leave the beam ambiguous.
        if (reading->disputed_groups < SONAR_DISPUTE_LIMIT)
            ++reading->disputed_groups;
    }

    if (car->feedback && !car->servo_diagnostic) {
        const double gap = gap_at_pose(car, &sample, sector);
        if (near_obstacle(gap, sector)) {
            reading->close_stop = true;
            reading->clear_samples = 0;
        } else if (reading->close_stop) {
            if (gap < SONAR_RELEASE_MM || !same_echo(&previous, &sample))
                reading->clear_samples = 0;
            if (gap >= SONAR_RELEASE_MM && ++reading->clear_samples >= SONAR_CLEAR_SAMPLES)
                reading->close_stop = false;
        }
    }
    return reading->candidate.measured;
}

void car_measure(Car *car, int sector, int mm, uint32_t now) {
    car_measure_echo(car, sector, mm, 0, now);
}

/* Independent of the raw encoder speed: a single optical channel can oscillate
   at a slot boundary while the servo scans. Both wheels rolling together still
   count as coast or a push, even with motor power removed. */
static bool parked_odometry(Car *car, const uint32_t counts[WHEELS], double yaw, uint32_t now) {
    for (unsigned i = 0; i < WHEELS; ++i) {
        WheelReading *wheel = &car->wheels[i];
        if (counts[i] != wheel->pulses) {
            wheel->last_edge_at = now;
            wheel->recent_edge = true;
        } else if (now - wheel->last_edge_at > ROLLING_EDGE_WINDOW_MS) {
            wheel->recent_edge = false;
        }
    }
    if (car->left || car->right || !car->imu_ready || now - car->imu_stamp > 100u ||
        (car->wheels[0].recent_edge && car->wheels[1].recent_edge)) {
        car->odometry_quiet = car->odometry_parked = false;
    } else if (!car->odometry_quiet || fabs(yaw - car->odometry_quiet_yaw) > PARKED_YAW_BAND_DEG) {
        car->odometry_quiet_since = now;
        car->odometry_quiet_yaw = yaw;
        car->odometry_quiet = true;
        car->odometry_parked = false;
    } else if (now - car->odometry_quiet_since >= PARKED_CONFIRM_MS) {
        car->odometry_parked = true;
        car->odometry_quiet_since = now;
        car->odometry_quiet_yaw = yaw;
    }
    return car->odometry_parked;
}

void car_feedback(Car *car, uint32_t left_edges, uint32_t right_edges,
                  double delta_yaw_deg, uint32_t now) {
    const uint32_t counts[] = {left_edges, right_edges};
    const int duty[] = {car->left, car->right};
    static const double rolling_mm_per_rev[] = {
        WHEEL_CIRCUMFERENCE_MM * WHEEL_DISTANCE_SCALE,
        RIGHT_WHEEL_CIRCUMFERENCE_MM * WHEEL_DISTANCE_SCALE
    };
    static const unsigned ppr[] = {PULSES_PER_WHEEL_REV, RIGHT_PULSES_PER_WHEEL_REV};
    uint32_t window = now - car->speed_stamp;
    double delta[WHEELS];
    int observed_sign[WHEELS];
    car->feedback = true;
    const bool parked = parked_odometry(car, counts, car->yaw_deg + delta_yaw_deg, now);
    for (unsigned i = 0; i < WHEELS; ++i) {
        WheelReading *w = &car->wheels[i];
        uint32_t edges = counts[i] - w->pulses;
        delta[i] = parked ? 0.0 : edges * rolling_mm_per_rev[i] / ppr[i];
        w->mm += delta[i];
        w->pulses = counts[i];
        if (edges) {
            w->silent_ms = 0;
            if (!parked) car->last_encoder_motion = now;
        }
        observed_sign[i] = w->sign;
        if (duty[i]) {
            const int requested_sign = duty[i] > 0 ? 1 : -1;
            /* The first interval of a powered reversal is ambiguous while a
               wheel coasts. Drop that interval instead of inventing direction. */
            observed_sign[i] = (w->sign && w->sign != requested_sign) ? 0 : requested_sign;
            w->sign = requested_sign;
            w->driven_at = now;
        } else if (now - w->driven_at > 250) observed_sign[i] = w->sign = 0;
        if (window >= 250) {
            double turns = (counts[i] - w->window_pulses) / (double)ppr[i];
            w->speed_mm_s = (int)lround(turns * rolling_mm_per_rev[i] * 1000 / window);
            w->rpm10 = (int)lround(turns * 600000 / window);
            w->window_pulses = counts[i];
        }
    }
    int ls = car->wheels[0].sign, rs = car->wheels[1].sign;
    /* Opposite commanded directions form a pivot. With a single encoder
       channel per wheel, direction during unpowered pushing is unknown. */
    double center = ls * rs < 0 ? 0 : (delta[0] + delta[1]) / 2;
    car->center_mm += center;
    if (window >= 250) {
        car->center_speed = (int)lround((car->center_mm - car->window_mm) * 1000 / window);
        car->window_mm = car->center_mm;
        car->speed_stamp = now;
    }
    double rotation = delta_yaw_deg * PI / 180;
    /* Keep center_mm's legacy unsigned task-progress semantics. Pose uses
       signed wheel increments, including unequal counter-rotating wheels. */
    if ((observed_sign[0] || delta[0] == 0) &&
        (observed_sign[1] || delta[1] == 0)) {
        float displacement[2];
        pose_delta((float)(observed_sign[0] * delta[0]),
                   (float)(observed_sign[1] * delta[1]),
                   (float)car->angle, (float)rotation, displacement);
        car->x += displacement[0];
        car->y += displacement[1];
    }
    car->yaw_deg += delta_yaw_deg;
    car->angle = remainder(car->angle + rotation, 2 * PI);
}

bool car_task(Car *car, char action, int id, int target, uint32_t now) {
    bool same = car->command == action && car->task_id == id;
    if (same && car->target != target)
        return false;
    if (!car_command(car, action, now))
        return false;
    if (same)
        return true;
    car->state = IDLE;
    car->task_id = id;
    car->target = target;
    car->task_origin = action == 'D' ? car->center_mm : car->yaw_deg;
    car->motion_heading = car->yaw_deg;
    car->heading_integral_trim = 0;
    car->task_start = now;
    car->task_ended = false;
    car->turn_quiet = false;
    car->distance_cut = false;
    car->wall_candidate = car->wall_direction = 0;
    return true;
}

static bool parked(const Car *car) {
    return car->command == 'S' && car->state == IDLE && !car->left && !car->right;
}

void car_route_begin(Car *car, int id, int count, int pwm) {
    if (!parked(car) || !car->sonar_stop_only || count < 1 || count > ROUTE_WAYPOINTS || pwm < 1 || pwm > REVERSE_MAX_PWM)
        return;
    car->route_id = id;
    car->route_status = ROUTE_LOADING;
    car->route_index = 0;
    car->route_count = count;
    car->route_pwm = pwm;
}

void car_route_waypoint(Car *car, int id, int index, int x, int y) {
    if (car->route_status != ROUTE_LOADING || car->route_id != id ||
        index != car->route_index || index >= car->route_count)
        return;
    car->route[index][0] = x;
    car->route[index][1] = y;
    ++car->route_index;
}

static void load_route_leg(Car *car, uint32_t now) {
    car->goal_x = car->route[car->route_index][0];
    car->goal_y = car->route[car->route_index][1];
    car->route_leg_started = now;
}

void car_route_start(Car *car, int id, uint32_t now) {
    if (car->route_status != ROUTE_LOADING || car->route_id != id || car->route_index != car->route_count ||
        !parked(car) || !car->feedback || !car->imu_ready || !car->sonar_stop_only || !car_command(car, 'G', now))
        return;
    car->route_status = ROUTE_ACTIVE;
    car->route_started = now;
    car->route_index = 0;
    car->motion_pwm = car->route_pwm;
    load_route_leg(car, now);
}

static void discard_scan(Car *car) {
    ++car->scan_epoch;
    for (int sector = FRONT; sector < SECTORS; ++sector) {
        car->rays[sector] = (Ray){0};
        car->last_valid_rays[sector] = (Ray){0};
        const bool close_stop = car->sonar[sector].close_stop;
        car->sonar[sector] = (SonarReading){.close_stop = close_stop};
    }
}

void car_zero_pose(Car *car) {
    if (!parked(car))
        return;
    car->forward_line = false;
    car->x = car->y = car->angle = car->yaw_deg = 0;
    discard_scan(car);
}

void car_configure_scan(Car *car, int mode, int sonar_mode) {
    const bool disabled = sonar_mode == SONAR_OFF, stop_only = sonar_mode == SONAR_STOP_ONLY;
    if (!parked(car) || mode < SERVO_AUTO || mode > SERVO_OFF || (mode == SERVO_OFF && !disabled) ||
        (stop_only && mode != SERVO_AUTO))
        return;
    if (!car->servo_diagnostic && car->servo_mode == mode && car->sonar_disabled == disabled &&
        car->sonar_stop_only == stop_only)
        return;
    car->servo_diagnostic = false;
    car->servo_mode = mode;
    car->sonar_disabled = disabled;
    car->sonar_stop_only = stop_only;
    car->scan_sector = mode >= SERVO_CENTER && mode <= SERVO_RIGHT ? mode - SERVO_CENTER : FRONT;
    discard_scan(car);
}

void car_point_sonar(Car *car, int degrees) {
    if (!parked(car) || car->sonar_stop_only || degrees < -SERVO_DIAGNOSTIC_LIMIT || degrees > SERVO_DIAGNOSTIC_LIMIT)
        return;
    if (car->servo_diagnostic && car->servo_diagnostic_deg == degrees)
        return;
    car->servo_diagnostic = true;
    car->servo_diagnostic_deg = degrees;
    car->servo_mode = SERVO_CENTER;
    car->sonar_disabled = false;
    car->scan_sector = FRONT;
    discard_scan(car);
}

bool car_command(Car *car, char command, uint32_t now) {
    if (car->route_status == ROUTE_ACTIVE && command != 'S') return false;
    if (car->state == OUTPUT_FAULT || (car->sonar_stop_only && command == 'J') ||
        (command != 'S' && (car->servo_diagnostic || car->state == BUTTON ||
                            car->state == LINK_LOST || car->state == FEEDBACK_FAULT)))
        return false;
    if ((command != 'S' && command != 'D') ||
        (command == 'S' && car->command == 'D' && !car->task_ended))
        car->forward_line = false;
    if (command == 'S') {
        if (car->route_status == ROUTE_ACTIVE || car->route_status == ROUTE_LOADING)
            car->route_status = ROUTE_ABORTED;
        car->state = car->button_held ? BUTTON : IDLE;
        car->wheels[0].silent_ms = car->wheels[1].silent_ms = 0;
        car->fault = 0;
    }
    if (command != car->command) {
        car_trace(car, now, TR_COMMAND, command, 0);
        car->heading_integral_trim = 0;
        car->wall_candidate = car->wall_direction = 0;
        if (command == 'F' || command == 'B')
            car->motion_heading = car->yaw_deg;
        if (command == 'B') {
            car->task_origin = car->center_mm;
            car->task_start = now;
            car->task_ended = false;
            car->distance_cut = false;
        }
    }
    car->command = command;
    car->last_command = now;
    car->motion_pwm = 0;
    car->sonar_bypass = false;
    car->manual_warn_only = false;
    return true;
}

static bool fresh(const Car *car, const Ray *ray, int sector, uint32_t now, unsigned limit) {
    int angle = car_degrees(car) + bearing[sector] - ray->heading;
    double delta = remainder(angle, 360);
    if (fabs(delta) > (sector == FRONT ? 14 : 25) || fabs(car->x - ray->x) > 100 ||
        fabs(car->y - ray->y) > 100)
        return false;
    return ray->measured && valid_range(ray->mm) && now - ray->stamp <= limit;
}

static void test_forward(Car *car, uint32_t now) {
    if (car->state == BLOCKED)
        return; /* Release the button before retrying after a close echo. */
    for (int i = FRONT; i < SECTORS; ++i) {
        const Ray *ray = &car->last_valid_rays[i];
        if (ray->mm < TEST_STOP_MM && fresh(car, ray, i, now, TEST_ECHO_MAX_AGE)) {
            car->state = BLOCKED;
            return;
        }
    }
    car->state = DRIVING;
    car->left = car->right = DUTY;
}

static void hold_heading(Car *car, int direction, int duty, double integral, uint32_t elapsed,
                         double heading, double offset) {
    const double error = remainder(car->yaw_deg - heading - offset, 360.0);
    const double rate = HEADING_RATE_GAIN * car->imu_yaw_rate;
    const double rate_trim = fmax(-HEADING_MAX_RATE_TRIM, fmin(HEADING_MAX_RATE_TRIM, rate));
    const double forward_balance = direction > 0 ? -FORWARD_LEFT_PWM_TRIM_AT_55 * fmin(1.0, duty / 55.0) : 0;
    const double heading_trim = error * HEADING_GAIN + rate_trim + forward_balance;
    const double limit = fmin(HEADING_MAX_TRIM, duty - HEADING_MIN_DUTY);
    if (limit <= 0)
        return;
    if (elapsed <= 50) {
        const double updated = integral + error * HEADING_INTEGRAL_GAIN * elapsed / 1000.0;
        const double bounded = fmax(-HEADING_MAX_INTEGRAL_TRIM, fmin(HEADING_MAX_INTEGRAL_TRIM, updated));
        const double demand = heading_trim + bounded;
        if (fabs(demand) <= limit || fabs(demand) < fabs(heading_trim + integral))
            integral = bounded;
    }
    car->heading_integral_trim = integral;
    const int trim = (int)lround(fmax(-limit, fmin(limit, heading_trim + integral)));
    int *wheel = trim * direction > 0 ? &car->right : &car->left;
    *wheel -= direction * abs(trim);
}

static double current_gap(const Car *car, const Ray *ray, int sector, uint32_t now) {
    return fresh(car, ray, sector, now, sector == FRONT ? FRONT_MAX_AGE : SIDE_MAX_AGE)
        ? gap_at_pose(car, ray, sector) : INFINITY;
}

/* Live body clearance in mm. A missing echo must not resurrect a stale warning. */
unsigned car_proximity_warnings(const Car *car) {
    unsigned mask = 0;
    if (car->sonar_disabled || car->servo_mode != SERVO_AUTO) return 0;
    for (int i = 0; i < SECTORS; ++i) {
        const Ray *ray = &car->sonar[i].raw;
        // A new echo can arrive between a control tick and a telemetry request.
        uint32_t now = (int32_t)(ray->stamp - car->last_tick) > 0 ? ray->stamp : car->last_tick;
        if (current_gap(car, ray, i, now) <= 30.0) mask |= 1u << i;
    }
    return mask;
}

static double wall_heading_offset(Car *car, uint32_t now, double left, double right, double remaining) {
    const double near = fmin(left, right);
    const double error = isfinite(left) && isfinite(right) ? (left - right) / 2
        : isfinite(left) ? left - WALL_SINGLE_TARGET_MM : WALL_SINGLE_TARGET_MM - right;
    const double fade = fmin(1, (remaining - WALL_APPROACH_END_MM) /
                                  (WALL_APPROACH_START_MM - WALL_APPROACH_END_MM));
    const int direction = error > 0 ? 1 : -1;
    if (car->wall_direction && (fade <= 0 || direction != car->wall_direction ||
                                fabs(error) <= WALL_SETTLE_ERROR_MM)) {
        car_trace(car, now, TR_WALL, 0, (int)lround(near));
        car->wall_direction = 0;
    }
    if (!car->wall_direction) {
        const int sector = direction > 0 ? RIGHT : LEFT;
        if (fade < 0.5 || near > WALL_TRIGGER_MM || fabs(error) < WALL_ENTER_ERROR_MM) {
            car->wall_candidate = 0;
            return 0;
        }
        const uint32_t sample = car->rays[sector].stamp;
        if (car->wall_candidate != direction || car->wall_sample == sample) {
            car->wall_candidate = direction;
            car->wall_sample = sample;
            return 0;
        }
        car->wall_direction = direction;
        car->wall_candidate = 0;
        car_trace(car, now, TR_WALL, direction, (int)lround(near));
    }
    const double bias = fmin(WALL_HEADING_LIMIT_DEG, fabs(error) * 0.07);
    return direction * bias * fade;
}

static bool settle_turn(Car *car, double remaining, int target, uint32_t now) {
    const double tolerance = fmin(1.0, fabs((double)target) / 2.0);
    if (remaining > tolerance) {
        car->turn_quiet = false;
        return false;
    }
    car->state = DRIVING;
    if (fabs(car->imu_yaw_rate) > TURN_QUIET_RATE) {
        car->turn_quiet = false;
    } else if (!car->turn_quiet) {
        car->turn_quiet_since = now;
        car->turn_quiet = true;
    } else if (now - car->turn_quiet_since >= TURN_QUIET_MS) {
        car->state = DONE;
        car->task_ended = true;
    }
    return true;
}

static int turn_duty(int limit, double remaining, double rate_toward_target) {
    if (rate_toward_target > TURN_QUIET_RATE && remaining <= rate_toward_target * TURN_COAST_SECONDS)
        return 0;
    const int minimum = fabs(rate_toward_target) <= TURN_QUIET_RATE ? TURN_START_DUTY : TURN_MOVING_DUTY;
    const double requested = TURN_POSITION_GAIN * remaining - TURN_RATE_DAMPING * rate_toward_target;
    return (int)lround(fmin(limit, fmax(minimum, requested)));
}

static bool settle_distance(Car *car, double remaining, uint32_t now) {
    if (!car->distance_cut) {
        double lead = 0;
        if (car->command == 'D' && abs(car->target) >= DISTANCE_STOP_MIN_MM &&
            now - car->task_start >= 250 && car->center_speed > 0) {
            lead = fmin(DISTANCE_STOP_MAX_LEAD_MM, car->center_speed * DISTANCE_STOP_LEAD_SECONDS);
            // Bound undershoot on short segments on surfaces with little coast.
            if (abs(car->target) < 500)
                lead = fmin(lead, abs(car->target) * DISTANCE_SHORT_LEAD_FRACTION);
        }
        if (remaining > lead)
            return false;
        car->distance_cut = true;
        car->distance_cut_at = now;
        car->distance_cut_mm = car->center_mm;
    }
    car->state = DRIVING;
    if (now - car->distance_cut_at >= DISTANCE_QUIET_MS &&
        now - car->last_encoder_motion >= DISTANCE_QUIET_MS) {
        car->state = DONE;
        car->task_ended = true;
        car_trace(car, now, TR_DISTANCE_STOP, (int)lround(car->distance_cut_mm - car->task_origin),
                  (int)lround(car->center_mm - car->task_origin));
    }
    return true;
}

static void control_tick(Car *car, uint32_t now, bool button) {
    car->button_held = button;
    uint32_t elapsed = now - car->last_tick;
    car->last_tick = now;
    if (!car->feedback) { /* Legacy open-loop simulation. */
        double scale = FULL_SPEED_MM_S * elapsed / 100000.0;
        double distance = (car->right + car->left) * scale / 2;
        double rotation = (car->right - car->left) * scale / TRACK_MM;
        car->x += distance * cos(car->angle + rotation / 2);
        car->y += distance * sin(car->angle + rotation / 2);
        car->angle = remainder(car->angle + rotation, 2 * PI);
    }
    if (elapsed > car->max_tick_ms) car->max_tick_ms = elapsed;
    if (car->left) car->wheels[0].silent_ms += elapsed;
    if (car->right) car->wheels[1].silent_ms += elapsed;
    const bool was_straight = (car->left > 0 && car->right > 0) || (car->left < 0 && car->right < 0);
    const double heading_integral = was_straight ? car->heading_integral_trim : 0;
    if (!was_straight) {
        car->wall_direction = car->wall_candidate = 0;
    }
    car->heading_integral_trim = 0;
    car->left = car->right = 0;
    if (car->state == OUTPUT_FAULT)
        return;
    const bool running_route = car->route_status == ROUTE_ACTIVE;
    if (button || (!running_route && car->command != 'S' && now - car->last_command > LEASE_MS)) {
        car->state = button ? BUTTON : LINK_LOST;
        car->command = 'S';
        car->motion_pwm = 0;
        car->sonar_bypass = false;
        car->manual_warn_only = false;
        return;
    }
    if (car->state == BUTTON || car->state == LINK_LOST || car->state == FEEDBACK_FAULT)
        return;
    if (running_route && (!car->feedback || !car->imu_ready || now - car->route_started > 180000u ||
                          now - car->route_leg_started > 30000u)) {
        car->fault = car->imu_ready ? 4 : 1;
        car->state = FEEDBACK_FAULT;
        return;
    }
    char motion = car->command;
    double turn_remaining = 0, forward_remaining = INFINITY;
    double heading = car->motion_heading;
    if (motion == 'D' && car->forward_line && car->target > 0) {
        // Signed leftward error relative to the original forward ray (millimetres).
        const double lateral = (car->y - car->line_y) * cos(car->line_angle)
                             - (car->x - car->line_x) * sin(car->line_angle);
        const double correction = atan2(lateral, LINE_LOOKAHEAD_MM) * 180.0 / PI;
        heading = car->line_angle * 180.0 / PI -
            fmax(-LINE_MAX_CORRECTION_DEG, fmin(LINE_MAX_CORRECTION_DEG, correction));
    }
    bool testing = motion == 'J';
    const bool reverse = motion == 'B' || (motion == 'D' && car->target < 0);
    if (motion != 'S' && (car->feedback || testing || reverse || car->sonar_bypass)) {
        if (!car->feedback) car->fault = 4;
        else if (!testing && !car->imu_ready) car->fault = 1;
        else if (reverse && ((!car->sonar_bypass && !car->sonar_stop_only) || car->motion_pwm > REVERSE_MAX_PWM)) car->fault = 4;
        else if (car->wheels[0].silent_ms > 1000) car->fault = 2;
        else if (car->wheels[1].silent_ms > 1000) car->fault = 3;
        if (car->fault) {
            car->state = FEEDBACK_FAULT;
            return;
        }
    }
    if (testing) {
        test_forward(car, now);
        return;
    }
    if (motion == 'D' || motion == 'A' || motion == 'B') {
        const bool turn = motion == 'A';
        const int target = motion == 'B' ? REVERSE_LIMIT_MM : car->target;
        double progress = (turn ? car->yaw_deg : car->center_mm) - car->task_origin;
        if (turn && target < 0)
            progress = -progress;
        const double remaining = fabs((double)target) - progress;
        if (car->task_ended) {
            car->state = DONE;
            return;
        }
        uint32_t limit = turn ? 15000u : 5000u + (uint32_t)fabs((double)target) * 50u;
        if (car->sonar_bypass) limit = BYPASS_TASK_LIMIT_MS;
        if (!car->feedback || now - car->task_start > limit || progress < -12) {
            car->fault = progress < -12 ? 5 : 4;
            car->state = FEEDBACK_FAULT;
            return;
        }
        if (turn) {
            if (settle_turn(car, remaining, target, now))
                return;
            turn_remaining = remaining;
        } else {
            if (settle_distance(car, remaining, now))
                return;
            forward_remaining = remaining;
        }
        motion = turn ? (target > 0 ? 'L' : 'R') : reverse ? 'B' : 'F';
    }
    if (motion == 'G') {
        double gx = car->goal_x - car->x, gy = car->goal_y - car->y;
        forward_remaining = hypot(gx, gy);
        if (forward_remaining < 50 && running_route) {
            if (++car->route_index == car->route_count) {
                car->route_status = ROUTE_DONE;
                car->command = 'S';
                car->state = DONE;
            } else {
                load_route_leg(car, now);
                car->state = IDLE;
            }
            return;
        }
        if (forward_remaining < 50)
            motion = 'S';
        else {
            const double error = remainder(atan2(gy, gx) - car->angle, 2 * PI);
            heading = car->yaw_deg + error * 180 / PI;
            motion = fabs(error) > 17 * PI / 180 ? (error > 0 ? 'L' : 'R') : 'F';
        }
    }
    if (motion != 'F' && motion != 'B' && motion != 'L' && motion != 'R') {
        car->state = IDLE;
        return;
    }
    const Ray *r = car->rays;
    const bool forward = motion == 'F';
    const bool retreat = car->sonar_stop_only && reverse;
    const bool manual_turn = car->sonar_stop_only && (motion == 'L' || motion == 'R') && car->command != 'G';
    const int turn_side = motion == 'L' ? LEFT : RIGHT;
    double left_gap = INFINITY, right_gap = INFINITY;
    int duty = car->motion_pwm ? car->motion_pwm : DUTY;
    if (!car->sonar_bypass && (car->feedback || car->sonar_stop_only)) {
        double safe_gap[SECTORS], confirmed_gap[SECTORS];
        for (int i = FRONT; i < SECTORS; ++i) {
            SonarReading *reading = &car->sonar[i];
            const double raw = current_gap(car, &reading->raw, i, now);
            const double confirmed = r[i].measured && r[i].stamp == reading->raw.stamp ? raw
                : current_gap(car, &r[i], i, now);
            confirmed_gap[i] = isfinite(raw) ? confirmed : INFINITY;
            safe_gap[i] = fmin(raw, confirmed);
            // The projected clearance can cross the limit between two pulses.
            if (!reading->close_stop && near_obstacle(safe_gap[i], i)) {
                reading->close_stop = true;
                reading->clear_samples = 0;
            }
            // Front-facing rays cannot see the retreat path. For a commanded turn,
            // keep the latch on the side the nose is turning toward.
            if (!car->manual_warn_only && reading->close_stop && !retreat && (!manual_turn || i == turn_side)) {
                car->state = BLOCKED;
                return;
            }
        }

        if (!car->sonar_stop_only) {
            const bool front_ok = isfinite(confirmed_gap[FRONT]);
            left_gap = confirmed_gap[LEFT];
            right_gap = confirmed_gap[RIGHT];
            const double closest = fmin(safe_gap[LEFT], safe_gap[RIGHT]);
            if (!forward && (safe_gap[FRONT] < TURN_CLEAR_RADIUS_MM ||
                             closest < TURN_CLEAR_RADIUS_MM - BODY_HALF_WIDTH_MM)) {
                car->state = BLOCKED;
                return;
            }
            const bool both_sides = isfinite(left_gap) && isfinite(right_gap);
            const bool unresolved_turn = !forward && (car->sonar[FRONT].candidate.measured ||
                car->sonar[LEFT].candidate.measured || car->sonar[RIGHT].candidate.measured ||
                car->sonar[FRONT].disputed_groups >= SONAR_DISPUTE_LIMIT || car->sonar[LEFT].disputed_groups >= SONAR_DISPUTE_LIMIT ||
                car->sonar[RIGHT].disputed_groups >= SONAR_DISPUTE_LIMIT);
            if (!front_ok || unresolved_turn || (!both_sides && (!forward || !isfinite(fmin(left_gap, right_gap))))) {
                car->state = NO_RANGE;
                return;
            }
            if (forward && (closest < SIDE_SLOW_MM || safe_gap[FRONT] < FRONT_SLOW_MM))
                duty -= (int)fmin(6, duty / 5);
        }
    } else if (!car->sonar_bypass) {
        if (!fresh(car, &r[FRONT], FRONT, now, FRONT_MAX_AGE) ||
            !fresh(car, &r[LEFT], LEFT, now, SIDE_MAX_AGE) ||
            !fresh(car, &r[RIGHT], RIGHT, now, SIDE_MAX_AGE)) {
            car->state = NO_RANGE;
            return;
        }
        if (r[FRONT].mm <= (forward ? FRONT_STOP_MM : 179) ||
            r[LEFT].mm < LEGACY_SIDE_STOP_MM || r[RIGHT].mm < LEGACY_SIDE_STOP_MM ||
            (!forward && r[motion == 'L' ? LEFT : RIGHT].mm < 300)) {
            car->state = BLOCKED;
            return;
        }
    }
    if (car->command == 'A')
        duty = turn_duty(duty, turn_remaining, motion == 'L' ? car->imu_yaw_rate : -car->imu_yaw_rate);
    car->state = DRIVING;
    car->left = motion == 'L' || reverse ? -duty : duty;
    car->right = motion == 'R' || reverse ? -duty : duty;
    if (car->feedback && (forward || reverse)) {
        const int previous_direction = car->wall_direction;
        double offset = 0;

        if (forward && !car->sonar_bypass && !car->sonar_stop_only && car->sonar[LEFT].disputed_groups < SONAR_DISPUTE_LIMIT &&
            car->sonar[RIGHT].disputed_groups < SONAR_DISPUTE_LIMIT)
            offset = wall_heading_offset(car, now, left_gap, right_gap, forward_remaining);
        else
            car->wall_direction = car->wall_candidate = 0;
        const double integral = previous_direction == car->wall_direction ? heading_integral : 0;
        hold_heading(car, reverse ? -1 : 1, duty, integral, elapsed, heading, offset);
    } else if (!car->feedback && forward && !car->sonar_bypass && !car->sonar_stop_only) {
        const int reduction = duty > 10 ? 10 : duty - 1;
        if (r[LEFT].mm < 350 && r[LEFT].mm + 80 < r[RIGHT].mm)
            car->right -= reduction;
        if (r[RIGHT].mm < 350 && r[RIGHT].mm + 80 < r[LEFT].mm)
            car->left -= reduction;
    }
}

void car_tick(Car *car, uint32_t now, bool button) {
    control_tick(car, now, button);
    if (car->route_status == ROUTE_ACTIVE && car->state != DRIVING && car->state != IDLE) {
        car->route_status = car->state == BLOCKED ? ROUTE_BLOCKED : ROUTE_ABORTED;
        car->command = 'S';
        car->motion_pwm = 0;
    }
}
