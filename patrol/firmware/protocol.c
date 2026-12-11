#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "protocol.h"
#ifdef PATROL_COMPRESS
#include "nav.h"
#include "map.h"
#endif

static bool integer(const char **at, long low, long high, int *out) {
    const char *p = *at;
    if (*p == '-' && low < 0)
        ++p;
    if (*p < '0' || *p > '9')
        return false;
    char *end;
    long value = strtol(*at, &end, 10);
    if (value < low || value > high)
        return false;
    *out = (int)value;
    *at = end;
    return true;
}

static bool motion_options(const char *line, Request *r, bool profiles) {
    const bool reverse = r->action == 'B' || (r->action == 'D' && r->y < 0);
    if (!*line)
        return !reverse;
    int bypass;
    if (!profiles || *line++ != ' ' || !integer(&line, 1, 100, &r->pwm) ||
        *line++ != ' ' || !integer(&line, 0, 2, &bypass) || *line)
        return false;
    if (bypass == 2) {
        r->manual_warning = true;
        return r->sonar_profile && strchr("FLRBDA", r->action) && r->pwm <= REVERSE_MAX_PWM;
    }
    r->sonar_bypass = bypass != 0;
    if (reverse)
        return r->sonar_bypass && r->pwm <= REVERSE_MAX_PWM;
    if (!r->sonar_bypass)
        return true;
    return r->pwm <= 60 && ((r->action == 'D' && r->y <= 300) ||
                            (r->action == 'A' && abs(r->y) <= 90));
}

bool parse_request(const char *line, Request *r) {
    int seq;
    if (!integer(&line, 0, 65535, &seq) || *line++ != ' ')
        return false;
    *r = (Request){.seq = (unsigned)seq};
    r->precise_heading = strncmp(line, "P ", 2) == 0;
    r->sonar_profile = strncmp(line, "K ", 2) == 0;
    r->diagnostics = r->precise_heading || r->sonar_profile || strncmp(line, "I ", 2) == 0;
    r->peripherals = r->diagnostics || strncmp(line, "H ", 2) == 0;
    const bool reverse_supported = r->peripherals || strncmp(line, "U ", 2) == 0;
    const bool profiles = reverse_supported || strncmp(line, "Y ", 2) == 0;
    const bool test_protocol = strncmp(line, "X ", 2) == 0;
    r->full = profiles || test_protocol || strncmp(line, "W ", 2) == 0;
    r->extended = r->full || strncmp(line, "V ", 2) == 0;
    if (r->extended) line += 2;
    r->action = *line++;
#ifdef PATROL_COMPRESS
    if (r->sonar_profile && r->action=='V') {
        if (*line++!=' ' || !*line) return false;
        r->map_op=*line++;
        if (r->map_op=='A' || r->map_op=='P' || r->map_op=='R')
            return *line++==' ' && integer(&line,0,200,&r->x) &&
                   *line++==' ' && integer(&line,0,200,&r->y) && !*line;
        return strchr("QFMG",r->map_op) && !*line;
    }
#endif
    if (r->sonar_profile && r->action && strchr("HWT", r->action)) {
        if (*line++ != ' ' || !integer(&line, 1, 65535, &r->route_id)) return false;
        if (r->action == 'T') return !*line;
        if (r->action == 'H') return *line++ == ' ' && integer(&line, 1, ROUTE_WAYPOINTS, &r->route_index) &&
            *line++ == ' ' && integer(&line, 1, REVERSE_MAX_PWM, &r->pwm) && !*line;
        return *line++ == ' ' && integer(&line, 0, ROUTE_WAYPOINTS - 1, &r->route_index) &&
            *line++ == ' ' && integer(&line, -1000000, 1000000, &r->x) &&
            *line++ == ' ' && integer(&line, -1000000, 1000000, &r->y) && !*line;
    }
    if (r->sonar_profile && r->action == 'Q' && strcmp(line, " 3") == 0) {
        r->manual_warning = true;
        return true;
    }
    if (r->precise_heading && r->action == 'M')
        return *line++ == ' ' && integer(&line, -SERVO_DIAGNOSTIC_LIMIT, SERVO_DIAGNOSTIC_LIMIT, &r->x)
            && !*line;
    if (r->peripherals && r->action == 'C')
        return *line++ == ' ' && integer(&line, SERVO_AUTO, SERVO_OFF, &r->x) &&
            *line++ == ' ' && integer(&line, SONAR_OFF, r->sonar_profile ? SONAR_STOP_ONLY : SONAR_FULL, &r->y) &&
            !*line && (r->x != SERVO_OFF || r->y == SONAR_OFF) &&
            (r->y != SONAR_STOP_ONLY || r->x == SERVO_AUTO);
    if (r->extended && (r->action == 'D' || r->action == 'A')) {
        bool distance = r->action == 'D';
        const int low = distance ? (reverse_supported ? -REVERSE_LIMIT_MM : 10) : -360;
        return *line++ == ' ' && integer(&line, 1, 65535, &r->x) &&
            *line++ == ' ' && integer(&line, low, distance ? 10000 : 360, &r->y) &&
            abs(r->y) >= (distance ? 10 : 1) && motion_options(line, r, profiles);
    }
    if (r->action == 'G') {
        return *line++ == ' ' && integer(&line, -1000000, 1000000, &r->x) && *line++ == ' ' &&
            integer(&line, -1000000, 1000000, &r->y) && motion_options(line, r, profiles);
    }
    if ((r->action && strchr("FLR", r->action)) || (reverse_supported && r->action == 'B'))
        return motion_options(line, r, profiles);
    return (r->action == 'S' || (r->diagnostics && r->action && strchr("QENO", r->action)) ||
            (test_protocol && r->action == 'J') ||
            (profiles && r->action == 'Z')) && *line == 0;
}

void apply_request(Car *car, const Request *r, uint32_t now) {
#ifdef PATROL_COMPRESS
    if (r->action=='V') { compress_command(car,r->map_op,r->x,r->y,now); return; }
    if (r->action=='Z') compress_unanchor();
#endif
    if (r->sonar_profile) {
        if (r->action == 'H') { car_route_begin(car, r->route_id, r->route_index, r->pwm); return; }
        if (r->action == 'W') { car_route_waypoint(car, r->route_id, r->route_index, r->x, r->y); return; }
        if (r->action == 'T') { car_route_start(car, r->route_id, now); return; }
    }
    if (r->action == 'Q' || r->action == 'E' || r->action == 'N' || r->action == 'O')
        return;
    if (r->action == 'M') {
        car_point_sonar(car, r->x);
        return;
    }
    if (r->action == 'C') {
        car_configure_scan(car, r->x, r->y);
        return;
    }
    if (r->action == 'Z') {
        car_zero_pose(car);
        return;
    }
    const bool reverse = r->action == 'B' || (r->action == 'D' && r->y < 0);
    if (r->manual_warning && (!car->sonar_stop_only || !car->feedback)) {
        car_command(car, 'S', now);
        return;
    }
    const bool new_action = car->command != r->action || (r->action == 'D' && car->task_id != r->x);
    if (reverse && new_action && (car->left || car->right)) {
        car_command(car, 'S', now);
        return;
    }
    if (r->action == 'D' || r->action == 'A') {
        const bool resume_line = car->forward_line && car->task_ended &&
            r->x == car->task_id % 65535 + 1;
        if (!car_task(car, r->action, r->x, r->y, now))
            return;
        if (new_action) {
            car->forward_line = r->action == 'D' && r->y > 0 && r->manual_warning;
            if (car->forward_line && !resume_line) {
                car->line_x = car->x;
                car->line_y = car->y;
                car->line_angle = car->angle;
            }
        }
    } else {
        if (!car_command(car, r->action, now))
            return;
        if (r->action == 'G') {
            car->goal_x = r->x;
            car->goal_y = r->y;
        }
    }
    car->motion_pwm = car->sonar_stop_only && r->pwm > REVERSE_MAX_PWM ? REVERSE_MAX_PWM : r->pwm;
    car->sonar_bypass = !car->sonar_stop_only && r->sonar_bypass;
    car->manual_warn_only = r->manual_warning;
}

int telemetry(char reply[REPLY_SIZE], const Car *v, const Request *request, Event e, bool log_failed, uint32_t *trace_cursor) {
    _Static_assert(REPLY_SIZE >= 74 * 12 + 2, "74 bounded ASCII fields");
    int state = v->state;
    if (!request->extended && state > BUTTON) state = state == DONE ? IDLE : NO_RANGE;
    const int heading = request->precise_heading ? (int)lround(car_heading(v) * 1000) : car_degrees(v);
    int n = snprintf(reply, REPLY_SIZE, "T %u %d %d %d %d", request->seq, state, (int)v->x, (int)v->y, heading);
    const bool sonar_query = request->diagnostics && request->action == 'O';
    for (int i = 0; i < SECTORS; ++i) {
        const Ray *raw = &v->sonar[i].raw;
        const bool missing = raw->measured && (raw->mm < 20 || raw->mm > 4000);
        const Ray *r = sonar_query || missing ? raw : &v->rays[i];
        const bool usable = r->measured && (sonar_query || (!v->servo_diagnostic &&
            v->sonar[i].disputed_groups < SONAR_DISPUTE_LIMIT));
        n += snprintf(reply + n, REPLY_SIZE - (size_t)n, " %lu %d %d %d %d",
                      (unsigned long)r->stamp, usable ? r->mm : -1, r->x, r->y, r->heading);
    }
    if (request->extended) {
        n += snprintf(reply + n, REPLY_SIZE - (size_t)n,
            " %lu %lu %lu %d %d %d %d %d %d %d %d %d %lu %lu %lu %d",
            (unsigned long)v->last_tick, (unsigned long)v->wheels[0].pulses, (unsigned long)(uint32_t)v->wheels[0].mm,
            v->wheels[0].speed_mm_s, v->imu_ready, v->task_id,
            v->imu[0], v->imu[1], v->imu[2], v->imu[3], v->imu[4], v->imu[5],
            (unsigned long)e.id, (unsigned long)e.ms, (unsigned long)e.code, log_failed);
    }
    if (request->full) {
        uint32_t pending = v->trace_count - *trace_cursor;
        uint32_t missed = pending > TRACE_CAPACITY ? pending - TRACE_CAPACITY : 0;
        uint32_t id = 0;
        Trace trace = {0};
        if (pending) {
            *trace_cursor += missed;
            trace = v->trace[*trace_cursor % TRACE_CAPACITY];
            id = ++*trace_cursor;
        }
        const WheelReading *right = &v->wheels[1];
        n += snprintf(reply + n, REPLY_SIZE - (size_t)n,
            " %lu %lu %d %d %d %d %lu %d %d %c %d %lu %d %d %d %d %d"
            " %lu %lu %lu %lu %lu %lu %d %d %d %lu",
            (unsigned long)right->pulses, (unsigned long)(uint32_t)right->mm,
            right->speed_mm_s, v->wheels[0].rpm10, right->rpm10, v->center_speed,
            (unsigned long)(uint32_t)v->center_mm, v->left, v->right, v->command,
            v->target, (unsigned long)v->imu_stamp, car_bearing(FRONT), car_bearing(LEFT),
            car_bearing(RIGHT), car_sonar_target(v, v->scan_sector), v->fault,
            (unsigned long)v->uart_errors, (unsigned long)v->radio_resets,
            (unsigned long)v->invalid_requests, (unsigned long)v->max_tick_ms,
            (unsigned long)id, (unsigned long)trace.ms, trace.kind, trace.a, trace.b,
            (unsigned long)missed);
    }
    if (request->peripherals)
        n += snprintf(reply + n, REPLY_SIZE - (size_t)n, " %d %d %lu", v->servo_mode,
            request->sonar_profile && v->sonar_stop_only ? SONAR_STOP_ONLY : !v->sonar_disabled,
            (unsigned long)v->scan_epoch);
    if (request->diagnostics)
        n += snprintf(reply + n, REPLY_SIZE - (size_t)n, " %lu %lu %lu", (unsigned long)v->imu_diag,
            (unsigned long)v->imu_reconfigs, (unsigned long)v->imu_bus_resets);
    if (request->sonar_profile)
        n += snprintf(reply + n, REPLY_SIZE - (size_t)n, " %d %d %d %d", v->route_id,
            v->route_status, v->route_index, v->route_count);
    if (request->manual_warning)
        n += snprintf(reply + n, REPLY_SIZE - (size_t)n, " %u", car_proximity_warnings(v));
    if (request->diagnostics && request->action == 'E')
        n += snprintf(reply + n, REPLY_SIZE - (size_t)n, " %lu %lu %lu %lu",
            (unsigned long)v->encoder_rises[WHEEL_LEFT], (unsigned long)v->encoder_rises[WHEEL_RIGHT],
            (unsigned long)v->encoder_same_level_irqs[WHEEL_LEFT],
            (unsigned long)v->encoder_same_level_irqs[WHEEL_RIGHT]);
    if (request->diagnostics && request->action == 'N')
        n += snprintf(reply + n, REPLY_SIZE - (size_t)n, " %lu %lu %lu %lu",
            (unsigned long)v->link_fault_id, (unsigned long)v->link_fault_ms,
            (unsigned long)v->link_fault_reason, (unsigned long)v->link_fault_detail);
    if (sonar_query) {
        unsigned flags = 0;
        for (int i = 0; i < SECTORS; ++i) {
            if (v->sonar[i].candidate.measured) flags |= 1u << i;
            if (v->sonar[i].close_stop) flags |= 1u << (i + SECTORS);
            if (v->sonar[i].disputed_groups >= SONAR_DISPUTE_LIMIT) flags |= 1u << (i + 2 * SECTORS);
        }
        n += snprintf(reply + n, REPLY_SIZE - (size_t)n, " %lu %lu %lu %u",
            (unsigned long)v->sonar[FRONT].echo_us, (unsigned long)v->sonar[LEFT].echo_us,
            (unsigned long)v->sonar[RIGHT].echo_us, flags);
    }
#ifdef PATROL_COMPRESS
    if (request->action=='V')
        n+=snprintf(reply+n,REPLY_SIZE-(size_t)n," %d %u %u %d",compress_status(),
                    map_resident(),map_dirty(),compress_legs());
    if (request->action=='V' && request->map_op=='R') {
        for (int i=0;i<8;++i) {
            unsigned bits=0;
            for (int j=0;j<8;++j) {
                int value=map_score(request->x/8*8+i,request->y/8*8+j);
                bits|=(value<0?1u:value>0?2u:0u)<<(2*j);
            }
            n+=snprintf(reply+n,REPLY_SIZE-(size_t)n," %u",bits);
        }
    }
#endif
    reply[n++] = '\n';
    reply[n] = 0;
    return n;
}
