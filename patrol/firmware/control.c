#include "control.h"
#include <math.h>
#include <stdlib.h>
#include "calibration.h"

/* Open-loop estimates: calibrate under load on the actual floor. */
#define FULL_SPEED_MM_S 300.0

#define DUTY 40
#define PI 3.141592653589793
#define LEASE_MS 650u
#define FRONT_MAX_AGE 450u
#define SIDE_MAX_AGE 850u
#define FRONT_STOP_MM 50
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
#define DISTANCE_QUIET_MS 120u
#define DISTANCE_STOP_LEAD_SECONDS 0.065
#define DISTANCE_STOP_MAX_LEAD_MM 18.0
#define DISTANCE_STOP_MIN_TRIAL_MM 500
#define SIDE_STOP_MM 160
#define FORWARD_SIDE_STOP_MM 220
#define WALL_TRIGGER_MM 280
#define WALL_CLEAR_MM 330
#define WALL_SIDE_DIFFERENCE_MM 90
#define WALL_SHIFT_MM 150
#define WALL_SHIFT_LIMIT_MS 2000u
#define WALL_REARM_MS 900u
#define WALL_HEADING_OFFSET 8

static const int bearing[SECTORS] = {0, 35, -35}; /* measure on fitted horn */

int car_bearing(int sector) { return bearing[sector]; }

double car_heading(const Car *car) { return car->angle * 180 / PI; }

int car_degrees(const Car *car) { return (int)lround(car_heading(car)); }

void car_trace(Car *car, uint32_t now, int kind, int a, int b) {
    car->trace[car->trace_count++ % TRACE_CAPACITY] = (Trace){now, kind, a, b};
}

static bool valid_range(int mm) {
    return mm >= 20 && mm <= 4000;
}

void car_measure(Car *car, int sector, int mm, uint32_t now) {
    car->rays[sector] = (Ray){
        mm,  (int)lround(car->x), (int)lround(car->y), car_degrees(car) + bearing[sector], now,
        true};
    if (valid_range(mm))
        car->last_valid_rays[sector] = car->rays[sector];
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
    car->feedback = true;
    for (unsigned i = 0; i < WHEELS; ++i) {
        WheelReading *w = &car->wheels[i];
        uint32_t edges = counts[i] - w->pulses;
        delta[i] = edges * rolling_mm_per_rev[i] / ppr[i];
        w->mm += delta[i];
        w->pulses = counts[i];
        if (edges) {
            w->silent_ms = 0;
            car->last_encoder_motion = now;
        }
        if (duty[i]) {
            w->sign = duty[i] > 0 ? 1 : -1;
            w->driven_at = now;
        } else if (now - w->driven_at > 250) w->sign = 0;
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
    if (ls && ls == rs) {
        car->x += ls * center * cos(car->angle + rotation / 2);
        car->y += ls * center * sin(car->angle + rotation / 2);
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
    car->wall_latched = false;
    return true;
}

static bool parked(const Car *car) {
    return car->command == 'S' && car->state == IDLE && !car->left && !car->right;
}

static void discard_scan(Car *car) {
    ++car->scan_epoch;
    for (int sector = FRONT; sector < SECTORS; ++sector) {
        car->rays[sector] = (Ray){0};
        car->last_valid_rays[sector] = (Ray){0};
    }
}

void car_zero_pose(Car *car) {
    if (!parked(car))
        return;
    car->x = car->y = car->angle = car->yaw_deg = 0;
    discard_scan(car);
}

void car_configure_scan(Car *car, int mode, bool sonar_enabled) {
    if (!parked(car) || mode < SERVO_AUTO || mode > SERVO_OFF || (mode == SERVO_OFF && sonar_enabled))
        return;
    if (car->servo_mode == mode && car->sonar_disabled == !sonar_enabled)
        return;
    car->servo_mode = mode;
    car->sonar_disabled = !sonar_enabled;
    car->scan_sector = mode >= SERVO_CENTER && mode <= SERVO_RIGHT ? mode - SERVO_CENTER : FRONT;
    discard_scan(car);
}

bool car_command(Car *car, char command, uint32_t now) {
    if (car->state == OUTPUT_FAULT ||
        (command != 'S' && (car->state == BUTTON || car->state == LINK_LOST || car->state == FEEDBACK_FAULT)))
        return false;
    if (command == 'S') {
        car->state = car->button_held ? BUTTON : IDLE;
        car->wheels[0].silent_ms = car->wheels[1].silent_ms = 0;
        car->fault = 0;
    }
    if (command != car->command) {
        car_trace(car, now, TR_COMMAND, command, 0);
        car->heading_integral_trim = 0;
        car->wall_candidate = car->wall_direction = 0;
        car->wall_latched = false;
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

static void hold_heading(Car *car, int direction, int duty, double integral, uint32_t elapsed, int offset) {
    const double error = remainder(car->yaw_deg - car->motion_heading - offset, 360.0);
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

static int wall_heading_offset(Car *car, uint32_t now, double remaining) {
    const Ray *left = &car->rays[LEFT], *right = &car->rays[RIGHT];
    if (car->wall_direction) {
        const Ray *away = car->wall_direction > 0 ? left : right;
        if (car->center_mm - car->wall_start_mm >= WALL_SHIFT_MM ||
            now - car->wall_started >= WALL_SHIFT_LIMIT_MS || away->mm < WALL_TRIGGER_MM) {
            car_trace(car, now, TR_WALL, 0, (int)lround(car->center_mm - car->wall_start_mm));
            car->wall_direction = 0;
        }
    } else if (car->wall_latched) {
        if (left->mm < WALL_CLEAR_MM || right->mm < WALL_CLEAR_MM) {
            car->wall_clear_since = 0;
        } else if (!car->wall_clear_since) {
            car->wall_clear_since = now;
        } else if (now - car->wall_clear_since >= WALL_REARM_MS) {
            car->wall_latched = false;
        }
    } else {
        int direction = 0;
        if (remaining >= WALL_SHIFT_MM + 100) {
            if (left->mm < WALL_TRIGGER_MM && right->mm >= WALL_CLEAR_MM &&
                right->mm - left->mm >= WALL_SIDE_DIFFERENCE_MM)
                direction = -1;
            else if (right->mm < WALL_TRIGGER_MM && left->mm >= WALL_CLEAR_MM &&
                     left->mm - right->mm >= WALL_SIDE_DIFFERENCE_MM)
                direction = 1;
        }
        if (direction) {
            const Ray *near = direction > 0 ? right : left;
            if (car->wall_candidate == direction && car->wall_sample != near->stamp) {
                car->wall_direction = direction;
                car->wall_latched = true;
                car->wall_clear_since = 0;
                car->wall_start_mm = car->center_mm;
                car->wall_started = now;
                car_trace(car, now, TR_WALL, direction, near->mm);
            }
            car->wall_sample = near->stamp;
        }
        car->wall_candidate = direction;
    }
    return car->wall_direction * WALL_HEADING_OFFSET;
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

static bool settle_distance(Car *car, double remaining, uint32_t now, bool forward) {
    if (!car->distance_cut) {
        double lead = 0;
        if (forward && car->target >= DISTANCE_STOP_MIN_TRIAL_MM &&
            now - car->task_start >= 250 && car->center_speed > 0)
            lead = fmin(DISTANCE_STOP_MAX_LEAD_MM, car->center_speed * DISTANCE_STOP_LEAD_SECONDS);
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

void car_tick(Car *car, uint32_t now, bool button) {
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
        car->wall_clear_since = 0;
    }
    car->heading_integral_trim = 0;
    car->left = car->right = 0;
    if (car->state == OUTPUT_FAULT)
        return;
    if (button || (car->command != 'S' && now - car->last_command > LEASE_MS)) {
        car->state = button ? BUTTON : LINK_LOST;
        car->command = 'S';
        car->motion_pwm = 0;
        car->sonar_bypass = false;
        return;
    }
    if (car->state == BUTTON || car->state == LINK_LOST || car->state == FEEDBACK_FAULT)
        return;
    char motion = car->command;
    double turn_remaining = 0;
    bool testing = motion == 'J';
    const bool reverse = motion == 'B' || (motion == 'D' && car->target < 0);
    if (motion != 'S' && (car->feedback || testing || reverse || car->sonar_bypass)) {
        if (!car->feedback) car->fault = 4;
        else if (!testing && !car->imu_ready) car->fault = 1;
        else if (reverse && (!car->sonar_bypass || car->motion_pwm > REVERSE_MAX_PWM)) car->fault = 4;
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
        } else if (settle_distance(car, remaining, now, !reverse))
            return;
        motion = turn ? (target > 0 ? 'L' : 'R') : reverse ? 'B' : 'F';
    }
    if (motion == 'G') {
        double gx = car->goal_x - car->x, gy = car->goal_y - car->y;
        if (hypot(gx, gy) < 50)
            motion = 'S';
        else {
            double error = remainder(atan2(gy, gx) - car->angle, 2 * PI);
            motion = fabs(error) > 17 * PI / 180 ? (error > 0 ? 'L' : 'R') : 'F';
        }
    }
    if (motion != 'F' && motion != 'B' && motion != 'L' && motion != 'R') {
        car->state = IDLE;
        return;
    }
    const Ray *r = car->rays;
    const bool forward = motion == 'F';
    if (!car->sonar_bypass) {
        if (!fresh(car, &r[FRONT], FRONT, now, FRONT_MAX_AGE) ||
            !fresh(car, &r[LEFT], LEFT, now, SIDE_MAX_AGE) ||
            !fresh(car, &r[RIGHT], RIGHT, now, SIDE_MAX_AGE)) {
            car->state = NO_RANGE;
            return;
        }
        const bool front_blocked = forward ? r[FRONT].mm <= FRONT_STOP_MM : r[FRONT].mm < 180;
        const int side_stop = forward && car->feedback ? FORWARD_SIDE_STOP_MM : SIDE_STOP_MM;
        if (front_blocked || r[LEFT].mm < side_stop || r[RIGHT].mm < side_stop ||
            (!forward && r[motion == 'L' ? LEFT : RIGHT].mm < 300)) {
            car->state = BLOCKED;
            return;
        }
    }
    int duty = car->motion_pwm ? car->motion_pwm : DUTY;
    if (car->command == 'A')
        duty = turn_duty(duty, turn_remaining, motion == 'L' ? car->imu_yaw_rate : -car->imu_yaw_rate);
    car->state = DRIVING;
    car->left = motion == 'L' || reverse ? -duty : duty;
    car->right = motion == 'R' || reverse ? -duty : duty;
    if (car->feedback && (car->command == 'F' || car->command == 'D' || car->command == 'B')) {
        const int previous_direction = car->wall_direction;
        int offset = 0;
        if (forward && !car->sonar_bypass) {
            const double remaining = car->command == 'D' ?
                car->target - (car->center_mm - car->task_origin) : INFINITY;
            offset = wall_heading_offset(car, now, remaining);
        } else {
            car->wall_direction = car->wall_candidate = 0;
        }
        const double integral = previous_direction == car->wall_direction ? heading_integral : 0;
        hold_heading(car, reverse ? -1 : 1, duty, integral, elapsed, offset);
    } else if (!car->feedback && forward && !car->sonar_bypass) {
        const int reduction = duty > 10 ? 10 : duty - 1;
        if (r[LEFT].mm < 350 && r[LEFT].mm + 80 < r[RIGHT].mm)
            car->right -= reduction;
        if (r[RIGHT].mm < 350 && r[RIGHT].mm + 80 < r[LEFT].mm)
            car->left -= reduction;
    }
}
