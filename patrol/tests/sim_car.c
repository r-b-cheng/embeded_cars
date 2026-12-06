#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "protocol.h"
#include "calibration.h"

/* The simulated floor uses independent ground truth. Only the C controller's
   estimated pose and simulated sonar are exposed to the phone. */
static Car car;
static double x, y, theta, wheel_travel, right_travel;
static uint32_t last, ping, cursor;
static unsigned scan;
static bool obstacle_course, narrow_course;
static int contacts;
static const int sequence[] = {FRONT, LEFT, FRONT, RIGHT};
static const int degrees[] = {0, 35, -35};
static const double pi = 3.141592653589793;
static const double boxes[][4] = {{2600, -2000, 3400, 2000},
                                  {-2200, 2000, -1200, 2700},
                                  {800, 2500, 1800, 3200},
                                  {-3000, -3100, 1000, -2850},
                                  {3800, -4200, 4050, -1200}};

static bool solid(double a, double b) {
    if (obstacle_course) {
        return a < -1400 || a > 2500 || fabs(b) > 1400 ||
            (a >= 700 && a <= 900 && fabs(b) <= (narrow_course ? 1300 : 200));
    }
    if (fabs(a) >= 6000 || fabs(b) >= 5000)
        return true;
    for (unsigned i = 0; i < sizeof boxes / sizeof *boxes; i++)
        if (a >= boxes[i][0] && a <= boxes[i][2] && b >= boxes[i][1] && b <= boxes[i][3])
            return true;
    return false;
}
void sim_reset(void) {
    obstacle_course = narrow_course = false;
    contacts = 0;
    memset(&car, 0, sizeof car);
    car.command = 'S';
    x = y = theta = wheel_travel = right_travel = 0;
    last = ping = scan = cursor = 0;
}
void sim_set_course(void) { obstacle_course = true; }
void sim_set_narrow_course(void) { obstacle_course = narrow_course = true; }
int sim_true_x(void) { return (int)lround(x); }
int sim_true_y(void) { return (int)lround(y); }
int sim_contacts(void) { return contacts; }
void sim_tick(uint32_t now) {
    double dt = (now - last) / 1000.0;
    double l = car.left * 2.98, r = car.right * 3.02;
    double turn = (r - l) * dt / 135, dist = (r + l) * dt / 2;
    double nx = x + dist * cos(theta + turn / 2), ny = y + dist * sin(theta + turn / 2);
    bool touch = false;
    // Sample the perimeter of a 300 x 150 mm chassis, including the swept corners.
    const double new_angle = theta + turn, c = cos(new_angle), s = sin(new_angle);
    for (int a = -150; a <= 150; a += 25)
        for (int b = -75; b <= 75; b += 25)
            if ((abs(a) == 150 || abs(b) == 75) && solid(nx + a*c - b*s, ny + a*s + b*c))
                touch = true;
    if (!touch) {
        x = nx;
        y = ny;
    } else if (fabs(dist) > .01 || fabs(turn) > .001)
        contacts++;
    theta += turn;
    if (car.feedback) {
        wheel_travel += fabs(l) * dt;
        right_travel += fabs(r) * dt;
        car.imu_stamp = now;
        car.imu[2] = 16384;
        car.imu[5] = (int)lround((r-l) / 135 * 180 / pi * 131);
        const double rate = (r-l) / 135 * 180 / pi;
        car.imu_yaw_rate += (rate - car.imu_yaw_rate) * dt / (dt + 0.025);
        car_feedback(&car, (uint32_t)(wheel_travel * PULSES_PER_WHEEL_REV / (WHEEL_CIRCUMFERENCE_MM * WHEEL_DISTANCE_SCALE)),
                     (uint32_t)(right_travel * RIGHT_PULSES_PER_WHEEL_REV / (RIGHT_WHEEL_CIRCUMFERENCE_MM * WHEEL_DISTANCE_SCALE)),
                     turn * 180 / pi, now);
    }
    last = now;
    int state = car.state;
    car_tick(&car, now, false);
    if (state != car.state) car_trace(&car, now, TR_CONTROL, car.state, car.fault);
    if (!car.sonar_disabled && now - ping >= 150) {
        int sector = car.servo_mode == SERVO_AUTO ? sequence[scan++ % 4] : car.scan_sector;
        double a = theta + degrees[sector] * pi / 180;
        int mm = 20;
        while (mm <= 4000 && !solid(x + mm * cos(a), y + mm * sin(a)))
            mm += 10;
        car_measure(&car, sector, mm <= 4000 ? mm : -1, now);
        if (car.servo_mode == SERVO_AUTO) car.scan_sector = sequence[scan % 4];
        ping = now;
    }
}
const char *sim_line(const char *input, uint32_t now) {
    static char line[REPLY_SIZE];
    Request r = {0};
    if (!parse_request(input, &r)) {
        car_command(&car, 'S', now);
        return NULL;
    }
    if (r.extended) car.feedback = car.imu_ready = true;
    apply_request(&car, &r, now);
    telemetry(line, &car, &r, (Event){0}, false, &cursor);
    return line;
}
