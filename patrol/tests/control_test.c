#include <stdlib.h>
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "radio.h"
#include "protocol.h"

static char out[512];
void radio_flush_tx(void) {}
void radio_write(const char *data) { snprintf(out, sizeof out, "%s", data); }
static void bytes(const char *s, uint32_t now) {
    while (*s)
        radio_byte(*s++, now);
}
static void ranges(Car *c, uint32_t t, int f, int l, int r) {
    car_measure(c, FRONT, f, t);
    car_measure(c, LEFT, l, t);
    car_measure(c, RIGHT, r, t);
}
static void safety(void) {
    Car c = {.command = 'S'};
    car_command(&c, 'F', 0);
    car_tick(&c, 10, false);
    assert(c.state == NO_RANGE && !c.left);
    ranges(&c, 10, 600, 240, 900);
    car_tick(&c, 20, false);
    assert(c.state == DRIVING && c.left > c.right && c.right > 0);
    ranges(&c, 30, 300, 900, 800);
    car_tick(&c, 30, false);
    assert(c.state == DRIVING && c.left > 0 && c.right > 0);
    ranges(&c, 31, 51, 900, 800);
    car_tick(&c, 31, false);
    assert(c.state == DRIVING && c.left > 0 && c.right > 0);
    ranges(&c, 32, 50, 900, 800);
    car_tick(&c, 32, false);
    assert(c.state == BLOCKED && !c.left && !c.right);
    ranges(&c, 40, 300, 900, 800);
    car_command(&c, 'L', 40);
    car_tick(&c, 40, false);
    assert(c.left < 0 && c.right > 0);
    ranges(&c, 50, 150, 900, 800);
    car_tick(&c, 50, false);
    assert(c.state == BLOCKED);
    ranges(&c, 60, 2000, -1, 800);
    car_tick(&c, 60, false);
    assert(c.state == NO_RANGE);
    ranges(&c, 70, 2000, 900, 800);
    car_tick(&c, 521, false);
    assert(c.state == NO_RANGE);
    car_tick(&c, 800, false);
    assert(c.state == LINK_LOST && !c.left);
    car_command(&c, 'F', 805);
    car_tick(&c, 810, false);
    assert(c.state == LINK_LOST);
    car_command(&c, 'S', 815);
    ranges(&c, 815, 800, 900, 1000);
    car_command(&c, 'R', 820);
    car_tick(&c, 820, false);
    assert(c.right < 0);
    car_tick(&c, 830, true);
    car_command(&c, 'F', 840);
    car_tick(&c, 840, false);
    assert(c.state == BUTTON && !c.left);
    c = (Car){.last_tick = UINT32_MAX - 20, .command = 'S'};
    car_command(&c, 'F', UINT32_MAX - 20);
    ranges(&c, UINT32_MAX - 20, 900, 800, 700);
    car_tick(&c, 12, false);
    assert(c.left > 0);
}
static void api(void) {
    Request r = {0};
    assert(parse_request("65535 G -200 300", &r) && r.x == -200 && r.y == 300);
    const char *bad[] = {"",      "1 ",       "65536 F",        "-1 F",
                         "1 G 1", "1 G 1 2x", "1 G -1000001 0", "1 S extra",
                         "1  F",  "1 G +1 2"};
    for (unsigned i = 0; i < sizeof bad / sizeof *bad; i++)
        assert(!parse_request(bad[i], &r));
    Car c = {.command = 'S'};
    ranges(&c, 100, 900, 1000, 900);
    car_command(&c, 'F', 100);
    c.angle = .4;
    car_tick(&c, 100, false);
    assert(c.state == NO_RANGE && !c.left);
}

static void test_forward(void) {
    Request r = {0};
    assert(!parse_request("3 J", &r));
    assert(!parse_request("3 V J", &r));
    assert(!parse_request("3 W J", &r));
    assert(parse_request("3 X J", &r) && r.extended && r.full && r.action == 'J');
    Car c = {.command = 'S'};
    car_feedback(&c, 0, 0, 0, 100);
    apply_request(&c, &r, 100);
    car_tick(&c, 110, false);
    assert(c.state == DRIVING && c.left > 0 && c.left == c.right && !c.imu_ready);

    ranges(&c, 200, 650, -1, -1);
    ranges(&c, 210, -1, -1, -1);
    car_feedback(&c, 1, 1, 0, 500);
    apply_request(&c, &r, 500);
    car_tick(&c, 510, false);
    assert(c.state == DRIVING);
    car_feedback(&c, 2, 2, 0, 960);
    apply_request(&c, &r, 960);
    car_tick(&c, 970, false);
    assert(c.state == DRIVING && c.left == c.right);

    ranges(&c, 980, 100, -1, -1);
    car_tick(&c, 980, false);
    assert(c.state == DRIVING);
    ranges(&c, 990, 99, -1, -1);
    car_tick(&c, 990, false);
    assert(c.state == BLOCKED && !c.left && !c.right);
    ranges(&c, 1000, -1, -1, -1);
    apply_request(&c, &r, 1000);
    car_tick(&c, 1010, false);
    assert(c.state == BLOCKED && !c.left);

    assert(car_command(&c, 'S', 1020));
    car_tick(&c, 1020, false);
    assert(c.state == IDLE && !c.left && !c.right);
    ranges(&c, 1030, 650, -1, 99);
    apply_request(&c, &r, 1030);
    car_tick(&c, 1030, false);
    assert(c.state == BLOCKED && !c.left);
    car_command(&c, 'S', 1040);
    ranges(&c, 1050, -1, -1, 650);
    apply_request(&c, &r, 1050);
    car_tick(&c, 1050, false);
    assert(c.state == DRIVING);
    car_tick(&c, 1710, false);
    assert(c.state == LINK_LOST && !c.left && !c.right);

    car_command(&c, 'S', 1720);
    car_command(&c, 'F', 1730);
    car_tick(&c, 1730, false);
    assert(c.state == FEEDBACK_FAULT && c.fault == 1);
}

static void motion_profiles(void) {
    const char *bad[] = {
        "1 W F 55 0", "1 Y F 0 0", "1 Y F 101 0", "1 Y F 55 1",
        "1 Y S 55 0", "1 Y G 200 300 55 1", "1 Y D 1 301 55 1",
        "1 Y A 1 -91 55 1", "1 Y A 1 90 61 1", "1 Y J", "1 X Z"
    };
    Request r;
    for (unsigned i = 0; i < sizeof bad / sizeof *bad; ++i)
        assert(!parse_request(bad[i], &r));

    Car car = {.feedback=true, .imu_ready=true, .command='S'};
    ranges(&car, 100, 900, 900, 900);
    assert(parse_request("1 Y F 55 0", &r) && r.full);
    apply_request(&car, &r, 100);
    car_tick(&car, 110, false);
    assert(car.state == DRIVING && car.left == 53 && car.right == 55);
    assert(parse_request("2 Y Z", &r));
    car.x = 50;
    apply_request(&car, &r, 115);
    assert(car.x == 50);
    ranges(&car, 120, 50, 900, 900);
    car_tick(&car, 120, false);
    assert(car.state == BLOCKED && !car.left && !car.right);

    assert(parse_request("3 Y D 7 100 55 1", &r) && r.sonar_bypass);
    apply_request(&car, &r, 130);
    car_tick(&car, 130, false);
    assert(car.state == DRIVING && car.left == 53 && car.right == 55);
    car.imu_ready = false;
    car_tick(&car, 140, false);
    assert(car.state == FEEDBACK_FAULT && car.fault == 1 && !car.left && !car.right);

    assert(parse_request("4 Y S", &r) && !r.pwm && !r.sonar_bypass);
    apply_request(&car, &r, 150);
    car.imu_ready = true;
    assert(parse_request("5 Y A 9 -45 50 1", &r));
    const double origin = car.yaw_deg;
    apply_request(&car, &r, 150);
    car_tick(&car, 160, false);
    assert(car.state == DRIVING && car.left == 50 && car.right == -50);
    car.yaw_deg = origin - 45;
    apply_request(&car, &r, 170);
    car_tick(&car, 170, false);
    assert(car.state == DRIVING && !car.left && !car.right);
    car_tick(&car, 290, false);
    assert(car.state == DONE && !car.left && !car.right);
    car_command(&car, 'S', 300);
    assert(parse_request("6 Y Z", &r));
    apply_request(&car, &r, 300);
    assert(car.x == 0 && car.y == 0 && car.yaw_deg == 0 && !car.rays[FRONT].measured);

    assert(parse_request("7 Y A 10 90 55 1", &r));
    for (unsigned i = 0; i <= 10; ++i) {
        uint32_t now = 1000 + 500 * i;
        apply_request(&car, &r, now);
        car_feedback(&car, i, i, 0, now);
        car_tick(&car, now, false);
        assert(car.state == DRIVING);
    }
    apply_request(&car, &r, 6001);
    car_tick(&car, 6001, false);
    assert(car.state == FEEDBACK_FAULT && car.fault == 4 && !car.left && !car.right);

    car_command(&car, 'S', 6100);
    assert(parse_request("8 Y G 600 0 35 0", &r));
    apply_request(&car, &r, 6100);
    ranges(&car, 6100, 900, 900, 900);
    car_tick(&car, 6100, false);
    assert(car.state == BLOCKED);
    ranges(&car, 6110, 900, 900, 900);
    car_tick(&car, 6110, false);
    assert(car.state == BLOCKED);
    ranges(&car, 6120, 900, 900, 900);
    car_tick(&car, 6120, false);
    assert(car.state == DRIVING && car.left > 0 && car.left <= 35 && car.right == 35);
    car_tick(&car, 6760, false);
    assert(car.state == LINK_LOST && !car.left && !car.right && !car.sonar_bypass);
}

static void damped_turn(void) {
    Car c = {.command='S', .feedback=true, .imu_ready=true};
    Request r;
    assert(parse_request("1 I A 1 90 55 1", &r));
    apply_request(&c, &r, 100);
    car_tick(&c, 110, false);
    assert(c.state == DRIVING && c.left == -55 && c.right == 55);

    c.yaw_deg = 73;
    c.imu_yaw_rate = 60;
    car_tick(&c, 120, false);
    assert(c.state == DRIVING && c.right == 50 && c.left == -50);

    c.yaw_deg = 86;
    c.imu_yaw_rate = 80;
    car_tick(&c, 130, false);
    assert(c.state == DRIVING && !c.left && !c.right);
    c.imu_yaw_rate = 2;
    car_tick(&c, 140, false);
    assert(c.state == DRIVING && c.right == 55);

    c.yaw_deg = 90;
    c.imu_yaw_rate = 20;
    car_tick(&c, 150, false);
    assert(c.state == DRIVING && !c.left && !c.right);
    c.imu_yaw_rate = 2;
    car_tick(&c, 160, false);
    car_tick(&c, 279, false);
    assert(c.state == DRIVING && !c.left && !c.right);
    car_tick(&c, 280, false);
    assert(c.state == DONE && !c.left && !c.right);
    apply_request(&c, &r, 290);
    car_tick(&c, 290, false);
    assert(c.state == DONE && !c.left && !c.right);

    assert(parse_request("2 I A 2 -9 55 1", &r));
    apply_request(&c, &r, 300);
    car_tick(&c, 310, false);
    assert(c.state == DRIVING && c.left == 55 && c.right == -55);
    c.imu_ready = false;
    car_tick(&c, 320, false);
    assert(c.state == FEEDBACK_FAULT && c.fault == 1 && !c.left && !c.right);
    car_command(&c, 'S', 330);
    c.imu_ready = true;
    assert(parse_request("3 I A 3 13 40 1", &r));
    apply_request(&c, &r, 340);
    car_tick(&c, 350, false);
    assert(c.state == DRIVING && c.left == -40 && c.right == 40);
}

static void heading_and_reverse(void) {
    Request r;
    const char *bad[] = {"1 Y B 55 1", "1 W D 1 -100", "1 U D 1 -100",
        "1 U D 1 -9 55 1", "1 U D 1 -301 55 1", "1 U D 1 -100 55 0",
        "1 U B", "1 U B 61 1", "1 U B 55 0"};
    for (unsigned i = 0; i < sizeof bad / sizeof *bad; ++i)
        assert(!parse_request(bad[i], &r));
    assert(parse_request("1 U S", &r) && r.full);

    Car c = {.command='S', .imu_ready=true};
    car_feedback(&c, 0, 0, 179, 100);
    assert(parse_request("2 U D 1 300 55 1", &r));
    apply_request(&c, &r, 100);
    car_tick(&c, 100, false);
    assert(c.left == 53 && c.right == 55);
    car_feedback(&c, 1, 1, 8, 110);
    apply_request(&c, &r, 110);
    car_tick(&c, 110, false);
    assert(car_degrees(&c) == -173 && c.left == 55 && c.right == 47);
    car_feedback(&c, 2, 2, -30, 120);
    car_tick(&c, 120, false);
    assert(c.left == 43 && c.right == 55);

    assert(parse_request("3 U D 2 -100 55 1", &r));
    apply_request(&c, &r, 130);
    car_tick(&c, 130, false);
    assert(c.command == 'S' && !c.left && !c.right);
    c.x = c.y = c.angle = c.yaw_deg = 0;
    apply_request(&c, &r, 140);
    car_tick(&c, 140, false);
    assert(c.left == -55 && c.right == -55);
    for (unsigned i = 1; i <= 10; ++i) {
        const uint32_t now = 140 + 10 * i;
        car_feedback(&c, 2 + i, 2 + i, i == 1 ? 8 : 0, now);
        apply_request(&c, &r, now);
        car_tick(&c, now, false);
        if (i == 1)
            assert(c.left == -45 && c.right == -55);
    }
    /* One ~10.4 mm pulse interval is discarded on a powered reversal because
       single-channel encoders cannot resolve coasting direction. Task progress
       retains its legacy semantics; pose must not invent that interval. */
    assert(c.state == DRIVING && !c.left && !c.right && c.x < -90 && c.x > -105 && c.center_mm > 100);
    assert(parse_request("4 U D 2 900 100 0", &r));
    apply_request(&c, &r, 245);
    assert(c.target == -100 && c.last_command == 240 && c.motion_pwm == 55);
    car_tick(&c, 360, false);
    assert(c.state == DONE && !c.left && !c.right);

    assert(parse_request("5 U B 55 1", &r));
    apply_request(&c, &r, 400);
    car_tick(&c, 400, false);
    assert(c.left == -55 && c.right == -55);
    car_feedback(&c, 42, 42, 0, 450);
    apply_request(&c, &r, 450);
    car_tick(&c, 450, false);
    assert(c.state == DRIVING && !c.left && !c.right);
    car_feedback(&c, 43, 43, 0, 500);
    car_tick(&c, 569, false);
    assert(c.state == DRIVING && !c.left && !c.right);
    car_tick(&c, 620, false);
    assert(c.state == DONE && !c.left && !c.right);

    car_command(&c, 'S', 630);
    apply_request(&c, &r, 640);
    car_tick(&c, 640, false);
    assert(c.state == DRIVING && c.left == -55 && c.right == -55);
    car_tick(&c, 1291, false);
    assert(c.state == LINK_LOST && !c.left && !c.right);
    car_command(&c, 'S', 1300);
    apply_request(&c, &r, 1310);
    c.imu_ready = false;
    car_tick(&c, 1310, false);
    assert(c.state == FEEDBACK_FAULT && c.fault == 1 && !c.left && !c.right);
}

static void peripherals(void) {
    Request r;
    assert(!parse_request("1 U C 0 1", &r));
    assert(!parse_request("1 H C 5 1", &r));
    assert(!parse_request("1 H C 4 1", &r));
    assert(!parse_request("1 H C 0 2", &r));
    assert(parse_request("1 H B 55 1", &r) && r.full && r.peripherals);

    Car c = {.command='F', .state=DRIVING, .feedback=true, .imu_ready=true, .left=40, .right=40};
    ranges(&c, 100, 900, 900, 900);
    assert(parse_request("2 H C 2 1", &r));
    apply_request(&c, &r, 100);
    assert(c.servo_mode == SERVO_AUTO && c.scan_epoch == 0 && c.rays[LEFT].measured);
    car_command(&c, 'S', 110);
    car_tick(&c, 110, false);
    apply_request(&c, &r, 120);
    assert(c.servo_mode == SERVO_LEFT && c.scan_sector == LEFT && !c.sonar_disabled && c.scan_epoch == 1);
    assert(!c.rays[FRONT].measured && !c.last_valid_rays[RIGHT].measured);
    apply_request(&c, &r, 130);
    assert(c.scan_epoch == 1);
    assert(parse_request("3 H C 4 0", &r));
    apply_request(&c, &r, 140);
    assert(c.servo_mode == SERVO_OFF && c.sonar_disabled && c.scan_epoch == 2);
    char line[REPLY_SIZE];
    uint32_t cursor = 0;
    const int len = telemetry(line, &c, &r, (Event){0}, false, &cursor);
    assert(len > 7 && strcmp(line + len - 7, " 4 0 2\n") == 0);
    unsigned separators = 0;
    for (int i = 0; i < len; ++i) separators += line[i] == ' ';
    assert(separators == 66);

    car_command(&c, 'F', 150);
    car_tick(&c, 150, false);
    assert(c.state == NO_RANGE && !c.left && !c.right);
    car_command(&c, 'S', 160);
    c.x = 100;
    c.center_mm = 200;
    assert(parse_request("4 H Z", &r));
    apply_request(&c, &r, 170);
    assert(c.scan_epoch == 3 && c.x == 0 && c.center_mm == 200);
    assert(parse_request("5 H C 0 1", &r));
    apply_request(&c, &r, 180);
    assert(c.scan_epoch == 4 && c.servo_mode == SERVO_AUTO && !c.sonar_disabled);

    assert(!parse_request("6 H Q", &r));
    assert(parse_request("6 I Q", &r) && r.diagnostics && r.peripherals);
    c.imu_diag = 196609;
    c.imu_reconfigs = 2;
    c.imu_bus_resets = 3;
    car_command(&c, 'F', 190);
    apply_request(&c, &r, 200);
    assert(c.command == 'F' && c.last_command == 190);
    const int diagnostic_len = telemetry(line, &c, &r, (Event){0}, false, &cursor);
    const char *tail = " 196609 2 3\n";
    assert(diagnostic_len > (int)strlen(tail) && strcmp(line + diagnostic_len - strlen(tail), tail) == 0);
}

static void heading_integral(void) {
    Car c = {.command = 'S', .imu_ready = true};
    Request r;
    assert(parse_request("1 I F 55 0", &r));
    car_feedback(&c, 0, 0, 0, 100);
    apply_request(&c, &r, 100);
    ranges(&c, 100, 900, 900, 900);
    car_tick(&c, 100, false);
    assert(c.left == 53 && c.right == 55 && c.heading_integral_trim == 0);
    c.imu_yaw_rate = -14;
    car_tick(&c, 110, false);
    assert(c.left == 50 && c.right == 55 && c.yaw_deg == c.motion_heading);
    c.imu_yaw_rate = -60;
    car_tick(&c, 120, false);
    assert(c.left == 49 && c.right == 55 && c.heading_integral_trim == 0);
    c.imu_yaw_rate = 0;

    for (unsigned i = 1; i <= 150; ++i) {
        const uint32_t now = 120 + i * 10;
        apply_request(&c, &r, now);
        ranges(&c, now, 900, 900, 900);
        car_feedback(&c, i / 10, i / 10, i == 1 ? -3 : 0, now);
        car_tick(&c, now, false);
        assert(c.state == DRIVING && c.right == 55 && c.left >= 43);
        if (i == 1)
            assert(c.left == 49);
    }
    assert(c.left == 45 && c.heading_integral_trim == -4);
    car_feedback(&c, 15, 15, -17, 1630);
    ranges(&c, 1630, 900, 900, 900);
    car_tick(&c, 1630, false);
    assert(c.left == 43 && c.heading_integral_trim == -4);

    ranges(&c, 1640, 900, 350, 900);
    car_tick(&c, 1640, false);
    assert(c.left == 43 && c.right == 55 && !c.wall_direction);

    c.heading_integral_trim = 3;
    c.imu_ready = false;
    car_tick(&c, 1650, false);
    assert(c.state == FEEDBACK_FAULT && !c.left && !c.right && c.heading_integral_trim == 0);
    c.heading_integral_trim = 3;
    assert(car_command(&c, 'S', 1660) && c.heading_integral_trim == 0);
}

static void wall_clearance(void) {
    for (int direction = -1; direction <= 1; direction += 2) {
        Car c = {.command='S', .imu_ready=true, .feedback=true};
        assert(car_command(&c, 'F', 100));
        c.motion_pwm = 60;
        // A centred corridor with about 7.5 cm on either side needs only slow forward motion.
        ranges(&c, 100, 1000, 260, 265);
        car_tick(&c, 100, false);
        ranges(&c, 110, 1000, 260, 265);
        car_tick(&c, 110, false);
        assert(c.state == DRIVING && c.left > 0 && c.right > 0 && c.left < 60 && c.right < 60);
        assert(!c.wall_direction && !c.wall_candidate);

        // About 12 cm and 33 cm: steer towards the midpoint after two independent samples.
        const int close_left = direction < 0 ? 340 : 700;
        const int close_right = direction > 0 ? 340 : 700;
        ranges(&c, 120, 1000, close_left, close_right);
        car_tick(&c, 120, false);
        car_tick(&c, 130, false);
        assert(!c.wall_direction);
        ranges(&c, 140, 1000, close_left, close_right);
        car_tick(&c, 140, false);
        assert(!c.wall_direction && c.wall_candidate == direction);
        ranges(&c, 145, 1000, close_left, close_right);
        car_tick(&c, 145, false);
        assert(c.wall_direction == direction && (c.right - c.left) * direction > 0);

        ranges(&c, 150, 1000, 520, 500);
        car_tick(&c, 150, false);
        ranges(&c, 155, 1000, 520, 500);
        car_tick(&c, 155, false);
        assert(c.state == DRIVING && !c.wall_direction);
        ranges(&c, 160, 1000, 210, 900);
        car_tick(&c, 160, false);
        assert(c.state == BLOCKED && !c.left && !c.right);
    }

    Car c = {.command='S', .imu_ready=true, .feedback=true};
    assert(car_command(&c, 'F', 100));
    c.motion_pwm = 60;
    ranges(&c, 100, 1000, -1, 340);
    car_tick(&c, 100, false);
    assert(c.state == DRIVING && !c.wall_direction);
    ranges(&c, 120, 1000, -1, 340);
    car_tick(&c, 120, false);
    assert(c.wall_direction == 1 && c.right > c.left);
    ranges(&c, 140, 1000, -1, 650);
    car_tick(&c, 140, false);
    ranges(&c, 145, 1000, -1, 650);
    car_tick(&c, 145, false);
    assert(c.state == DRIVING && !c.wall_direction);

    // A diagonal hit from an earlier pose must include the displacement in clearance.
    ranges(&c, 150, 1000, -1, 240);
    c.y = -20;
    car_tick(&c, 150, false);
    assert(c.state == BLOCKED);
    ranges(&c, 160, 1000, 700, -1);
    car_tick(&c, 160, false);
    assert(c.state == BLOCKED);
    for (uint32_t t = 170; t <= 190; t += 10) {
        ranges(&c, t, 700, 700, 350);
        car_tick(&c, t, false);
        assert(c.state == (t == 190 ? DRIVING : BLOCKED));
    }

    c.y = 0;
    assert(car_command(&c, 'G', 200));
    c.goal_x = 400;
    ranges(&c, 200, 1000, 340, 750);
    car_tick(&c, 200, false);
    ranges(&c, 220, 1000, 340, 750);
    car_tick(&c, 220, false);
    ranges(&c, 240, 1000, 340, 750);
    car_tick(&c, 240, false);
    assert(c.wall_direction == -1);
    c.x = 320;
    ranges(&c, 250, 1000, 260, 750);
    car_tick(&c, 250, false);
    assert(c.state == DRIVING && !c.wall_direction && c.left < 40 && c.right < 40);
    ranges(&c, 260, 1000, 210, 750);
    car_tick(&c, 260, false);
    assert(c.state == BLOCKED);

    assert(car_command(&c, 'L', 300));
    ranges(&c, 300, 1000, 900, 340);
    car_tick(&c, 300, false);
    assert(c.state == BLOCKED);
    for (uint32_t t = 320; t <= 350; t += 10) {
        ranges(&c, t, 1000, 900, 360);
        car_tick(&c, t, false);
    }
    assert(c.state == DRIVING && c.left < 0 && c.right > 0);
}

static void diagnostic_sonar_angle(void) {
    Car c = {.command='S', .feedback=true, .imu_ready=true};
    Request request;
    assert(!parse_request("1 I M 10", &request));
    assert(!parse_request("1 P M 36", &request));
    assert(!parse_request("1 P M -36", &request));
    assert(!parse_request("1 P M 10 0", &request));
    assert(parse_request("1 P M 10", &request));
    assert(car_command(&c, 'F', 10));
    apply_request(&c, &request, 20);
    assert(!c.servo_diagnostic && !c.scan_epoch);
    assert(car_command(&c, 'S', 30));
    apply_request(&c, &request, 30);
    assert(c.servo_diagnostic && c.scan_epoch == 1 && car_sonar_target(&c, FRONT) == 10);
    assert(c.servo_mode == SERVO_CENTER && !c.sonar_disabled);
    car_measure_echo(&c, FRONT, 45, 262, 180);
    assert(c.sonar[FRONT].raw.heading == 10 && !c.sonar[FRONT].close_stop);
    assert(!car_command(&c, 'F', 180));
    assert(!car_task(&c, 'D', 1, 100, 180));
    car_tick(&c, 190, false);
    assert(c.state == IDLE && !c.left && !c.right);
    char reply[REPLY_SIZE];
    uint32_t cursor = 0;
    assert(parse_request("2 P O", &request));
    telemetry(reply, &c, &request, (Event){0}, false, &cursor);
    assert(strstr(reply, " 180 45 0 0 10 ") != NULL);
    assert(parse_request("3 P S", &request));
    telemetry(reply, &c, &request, (Event){0}, false, &cursor);
    assert(strstr(reply, " 180 -1 0 0 10 ") != NULL);
    assert(parse_request("4 P M -35", &request));
    apply_request(&c, &request, 195);
    assert(car_sonar_target(&c, FRONT) == -35 && !c.sonar[FRONT].raw.measured);
    assert(parse_request("5 P C 0 1", &request));
    apply_request(&c, &request, 200);
    assert(!c.servo_diagnostic && c.servo_mode == SERVO_AUTO && c.scan_epoch == 3);
    assert(car_command(&c, 'F', 200));
}

static void sonar_confirmation(void) {
    Car c = {.command='S', .feedback=true, .imu_ready=true};
    // Stationary measured sequence from the 90 cm pullback.
    const int returns[] = {2432, 2436, 791, 2436, 2432, 2436, 2436, 2432};
    for (unsigned i = 0; i < sizeof returns / sizeof *returns; ++i) {
        int mm = returns[i];
        assert(car_measure_echo(&c, FRONT, mm, (uint32_t)(mm * 6), 100 + i * 150) == (mm == 791));
        assert(c.sonar[FRONT].raw.mm == mm);
        assert(c.rays[FRONT].mm >= 2432);
    }

    // Alternating near and far returns are unavailable to the map until stable again.
    car_measure(&c, LEFT, 1470, 1300);
    car_measure(&c, LEFT, 644, 1400);
    car_measure(&c, LEFT, 1470, 1500);
    car_measure(&c, LEFT, 640, 1600);
    assert(c.sonar[LEFT].disputed_groups == 2 && c.rays[LEFT].mm == 1470);
    Request r;
    char reply[REPLY_SIZE];
    uint32_t cursor = 0;
    assert(parse_request("17 P S", &r));
    telemetry(reply, &c, &r, (Event){0}, false, &cursor);
    assert(strstr(reply, " 1500 -1 0 0 35 ") != NULL);
    assert(!parse_request("18 H O", &r));
    assert(parse_request("18 P O", &r));
    assert(car_command(&c, 'F', 1600));
    apply_request(&c, &r, 1601);
    assert(c.command == 'F' && c.last_command == 1600);
    telemetry(reply, &c, &r, (Event){0}, false, &cursor);
    assert(strstr(reply, " 1600 640 0 0 35 ") != NULL);
    assert(strstr(reply, " 14592 0 0 130\n") != NULL);
    for (uint32_t t = 1700; t <= 1900; t += 100)
        car_measure(&c, LEFT, 1470, t);
    assert(c.sonar[LEFT].disputed_groups == 0);

    // Forward travel is allowed through an isolated non-dangerous spike.
    c.motion_pwm = 60;
    ranges(&c, 1920, 1470, 900, 900);
    ranges(&c, 1940, 1470, 900, 900);
    ranges(&c, 1960, 640, 900, 900);
    car_tick(&c, 1960, false);
    assert(c.state == DRIVING && c.rays[FRONT].mm == 1470);
    ranges(&c, 1980, 85, 900, 900);
    car_tick(&c, 1980, false);
    assert(c.state == DRIVING && c.right < 60);
    ranges(&c, 2000, 49, 900, 900);
    car_tick(&c, 2000, false);
    assert(c.state == BLOCKED && c.rays[FRONT].mm == 49 && !c.left && !c.right);
    ranges(&c, 2020, 1470, 900, 900);
    car_tick(&c, 2020, false);
    assert(c.state == BLOCKED);
    ranges(&c, 2040, -1, 900, 900);
    car_tick(&c, 2040, false);
    assert(c.state == BLOCKED);
    ranges(&c, 2060, 1470, 900, 900);
    ranges(&c, 2060, 1470, 900, 900); // a duplicate is not a second ping
    car_tick(&c, 2060, false);
    assert(c.state == BLOCKED && c.sonar[FRONT].clear_samples == 1);
    ranges(&c, 2080, 1470, 900, 900);
    car_tick(&c, 2080, false);
    assert(c.state == BLOCKED);
    ranges(&c, 2100, 1470, 900, 900);
    car_tick(&c, 2100, false);
    assert(c.state == DRIVING && c.right == 60);

    // A stable forward return follows a short translation while its world range stays fixed.
    c.x = 100;
    assert(!car_measure_echo(&c, FRONT, 1370, 0, 2120));
    assert(c.rays[FRONT].mm == 1370);
}

static void forward_line_tracking(void) {
    Car c = {.command='S', .feedback=true, .imu_ready=true, .sonar_stop_only=true};
    Request r;
    c.y=100;
    assert(parse_request("1 K D 10 300 50 2", &r));
    apply_request(&c,&r,10);
    c.y += 50;
    car_tick(&c,20,false);
    assert(c.forward_line && c.left > c.right);
    c.center_mm=300;
    car_tick(&c,310,false);
    car_tick(&c,440,false);
    assert(c.task_ended);
    car_command(&c,'S',450);
    assert(parse_request("2 K D 11 300 50 2",&r));
    apply_request(&c,&r,510);
    apply_request(&c,&r,520);
    assert(c.line_y == 100);
    car_tick(&c,530,false);
    assert(c.left > c.right);
    c.y=50;
    car_tick(&c,540,false);
    assert(c.left < c.right);
    car_command(&c,'S',550); // interrupted segment breaks continuity
    apply_request(&c,&r,560);
    assert(c.line_y == 50);
}

static void distance_stop_lead(void) {
    const int targets[] = {249,250,300,-249,-250,-300};
    for (unsigned i=0;i<sizeof targets/sizeof targets[0];i++) {
        Car short_leg = {.command='S', .feedback=true, .imu_ready=true, .sonar_stop_only=true};
        assert(car_task(&short_leg,'D',1,targets[i],100));
        short_leg.center_speed=160;
        short_leg.motion_pwm=50;
        short_leg.center_mm=abs(targets[i])-5;
        car_tick(&short_leg,400,false);
        assert(short_leg.distance_cut == (abs(targets[i]) >= 250));
    }
    Car c = {.command='S', .imu_ready=true, .feedback=true};
    assert(car_task(&c, 'D', 1, 2400, 100));
    c.motion_pwm = 60;
    c.center_speed = 160;
    ranges(&c, 400, 1000, 900, 900);
    c.center_mm = 2389;
    car_tick(&c, 400, false);
    assert(c.left && c.right && !c.distance_cut);
    c.center_mm = 2390;
    car_tick(&c, 410, false);
    assert(c.distance_cut && c.distance_cut_mm == 2390 && !c.left && !c.right);
    c.center_mm = 2402;
    c.last_encoder_motion = 430;
    car_tick(&c, 549, false);
    assert(c.state == DRIVING && !c.left && !c.right);
    car_tick(&c, 550, false);
    assert(c.state == DONE && c.task_ended);
    Trace stopped = c.trace[(c.trace_count - 1) % TRACE_CAPACITY];
    assert(stopped.kind == TR_DISTANCE_STOP && stopped.a == 2390 && stopped.b == 2402);
}

static void encoder_diagnostics(void) {
    Car car = {.command='F', .last_command=120};
    car_feedback(&car, 0, 0, -74.53, 120);
    Request request;
    assert(!parse_request("1 H E", &request));
    assert(parse_request("1 I E", &request) && request.diagnostics);
    car.encoder_rises[WHEEL_LEFT] = 81;
    car.encoder_rises[WHEEL_RIGHT] = 92;
    car.encoder_same_level_irqs[WHEEL_LEFT] = 3;
    car.encoder_same_level_irqs[WHEEL_RIGHT] = 4;
    apply_request(&car, &request, 180);
    assert(car.command == 'F' && car.last_command == 120);
    char line[REPLY_SIZE];
    uint32_t cursor = 0;
    const int len = telemetry(line, &car, &request, (Event){0}, false, &cursor);
    assert(strstr(line, "T 1 0 0 0 -75 ") == line);
    const char tail[] = " 81 92 3 4\n";
    assert(len > (int)strlen(tail) && strcmp(line + len - strlen(tail), tail) == 0);
    unsigned separators = 0;
    for (int i = 0; i < len; ++i) separators += line[i] == ' ';
    assert(separators == 73);
    assert(parse_request("1 P E", &request) && request.diagnostics && request.precise_heading);
    apply_request(&car, &request, 185);
    assert(car.command == 'F' && car.last_command == 120);
    const int precise_len = telemetry(line, &car, &request, (Event){0}, false, &cursor);
    assert(strstr(line, "T 1 0 0 0 -74530 ") == line);
    assert(precise_len > (int)strlen(tail) && strcmp(line + precise_len - strlen(tail), tail) == 0);
    assert(parse_request("3 P D 7 2400 55 0", &request) && request.precise_heading && !request.sonar_bypass);

    assert(!parse_request("2 H N", &request));
    assert(parse_request("2 I N", &request) && request.diagnostics);
    car.link_fault_id = 2;
    car.link_fault_ms = 170;
    car.link_fault_reason = RADIO_UART;
    car.link_fault_detail = (9u << 16) | 2u;
    apply_request(&car, &request, 190);
    assert(car.command == 'F' && car.last_command == 120);
    const int link_len = telemetry(line, &car, &request, (Event){0}, false, &cursor);
    const char link_tail[] = " 2 170 2 589826\n";
    assert(link_len > (int)strlen(link_tail) && strcmp(line + link_len - strlen(link_tail), link_tail) == 0);
}

static void start_at_server(Car *c) {
    radio_init(c, NULL);
    radio_tick(1000);
    assert(strstr(out, "AT+RST"));
    bytes("OK\r\nready\r\n", 1400);
    assert(strstr(out, "ATE0"));
#ifdef PATROL_PERSONAL
    bytes("OK\r\n", 1410);
    assert(strstr(out, "AT+CWMODE=1"));
    bytes("OK\r\n", 1420);
    assert(strstr(out, "AT+CWDHCP=1,1"));
    bytes("OK\r\n", 1425);
    assert(strstr(out, "AT+CWJAP="));
    bytes("WIFI CONNECTED\r\nWIFI GOT IP\r\nOK\r\n", 1430);
    assert(strstr(out, "AT+CIPSTA?"));
    bytes("+CIPSTA:gateway:\"192.168.43.1\"\r\n", 1440);
    for (int i = 0; i < 5; i++) bytes("OK\r\n", 1450);
#else
    for (int i = 0; i < 7; i++) bytes("OK\r\n", 1500);
#endif
}

static void stale_owner(void) {
    Car c = {.command = 'S'};
    start_at_server(&c);
    uint32_t now = UINT32_MAX - 12000u;
    bytes("0,CONNECT\r\n+IPD,0,6:1 K Q\n> SEND OK\r\n", now);
    assert(strstr(out, "T 1 "));
    now += 9000;
    bytes("+IPD,0,6:2 K Q\n> SEND OK\r\n", now);
    c.feedback = c.imu_ready = c.sonar_stop_only = true;
    car_route_begin(&c, 1, 1, 60);
    car_route_waypoint(&c, 1, 0, 600, 0);
    car_route_start(&c, 1, now);
    bytes("1,CONNECT\r\n+IPD,1,6:3 K Q\n", now + 9999);
    radio_tick(now + 9999);
    assert(strstr(out, "T 2 "));
    radio_tick(now + 10000);
    assert(!strcmp(out, "AT+CIPCLOSE=0\r\n") && c.link_fault_reason == RADIO_OWNER_IDLE);
    bytes("+IPD,0,6:4 K S\n0,CLOSED\r\nOK\r\n", now + 10001);
    assert(c.command == 'G' && c.route_status == ROUTE_ACTIVE && c.disconnects == 1);
    bytes("2,CONNECT\r\n+IPD,2,6:5 K Q\n> SEND OK\r\n", now + 10010);
    assert(strstr(out, "T 5 ") && c.route_status == ROUTE_ACTIVE);
    bytes("2,CLOSED\r\n3,CONNECT\r\n", now + 10011);
    radio_tick(now + 20011);
    assert(!strcmp(out, "AT+CIPCLOSE=3\r\n")); // also evict a peer that never handshook
    radio_tick(now + 21012);
    radio_tick(now + 22012);
    assert(!strcmp(out, "AT+RST\r\n") && c.route_status == ROUTE_ACTIVE);
}

static void at_server(void) {
    Car c = {.command = 'S'};
    start_at_server(&c);
#ifdef PATROL_PERSONAL
    radio_tick(4500);
    assert(strstr(out, "AT+CIPSTART=4,\"TCP\",\"192.168.43.1\",7071"));
    bytes("4,CLOSED\r\nERROR\r\n", 4510);
    radio_tick(7510);
    bytes("4,CONNECT\r\nOK\r\n+IPD,4,6:1 V S\n", 7520);
    assert(strstr(out, "AT+CIPSEND=4,"));
    bytes("OK\r\n> ", 7521);
    assert(strstr(out, "T 1 "));
    bytes("+IPD,4,6:2 V F\n+IPD,4,9:invalid!\nSEND OK\r\n", 7530);
    assert(c.command == 'S');
    c.feedback = c.imu_ready = c.sonar_stop_only = true;
    car_route_begin(&c, 1, 1, 60);
    car_route_waypoint(&c, 1, 0, 600, 0);
    car_route_start(&c, 1, 7535);
    bytes("WIFI DISCONNECT\r\n", 7540);
    assert(c.command == 'G' && c.route_status == ROUTE_ACTIVE && c.disconnects == 1);
    assert(c.link_fault_id == 1 && c.link_fault_reason == RADIO_WIFI_DISCONNECTED && c.link_fault_ms == 7540);
    return;
#endif
    bytes("0,CONNECT\r\n+IPD,0,4:1 F\n", 1600);
    assert(c.command == 'S');
    bytes("+IPD,0,6:1 K Q\n", 1600);
    assert(strstr(out, "AT+CIPSEND=0,"));
    bytes("OK\r\n> ", 1601);
    assert(strstr(out, "T 1 "));
    bytes("\r\nSEND OK\r\n+IPD,1,4:2 F\n", 1610);
    assert(c.command == 'S');
    bytes("+IPD,0,2:2 +IPD,0,2:F\n", 1630);
    assert(c.command == 'F');
    bytes("OK\r\n> ", 1640);
    assert(strstr(out, "T 2 "));
    bytes("+IPD,0,4:3 R\n+IPD,0,9:invalid!\n", 1650);
    assert(c.command == 'S');
    bytes("SEND OK\r\n", 1651);
    assert(c.command == 'S');
    bytes("+IPD,0,4:4 L\n", 1700);
    assert(c.command == 'L');
    bytes("0,CLOSED\r\n", 1701);
    assert(c.command == 'S');
    assert(c.link_fault_id == 1 && c.link_fault_reason == RADIO_PEER_CLOSED && c.link_fault_ms == 1701);
    const uint32_t resets = c.radio_resets;
    radio_uart_fault(1750, 8);
    radio_uart_fault(2000, 4);
    assert(c.radio_resets == resets && c.link_fault_id == 1);
    radio_tick(2701);
    assert(strstr(out, "AT+RST"));
    bytes("ready\r\n", 2800);
    for (int i = 0; i < 7; i++)
        bytes("OK\r\n", 2810);
    bytes("0,CONNECT\r\n+IPD,0,4:5 S\n", 2820);
    bytes("OK\r\n> SEND OK\r\n+IPD,0,4:6 F\n", 2830);
    assert(c.command == 'F');
    radio_uart_fault(2840, 9);
    assert(c.command == 'S' && c.link_fault_id == 2 && c.link_fault_reason == RADIO_UART && c.link_fault_ms == 2840);
    assert(c.link_fault_detail >> 16 == 9);
    radio_uart_fault(2850, 4);
    assert(c.radio_resets == resets + 1 && c.link_fault_ms == 2840 && c.link_fault_detail >> 16 == 9);
}
static Event slots[LOG_SLOTS];
bool log_erase_page(unsigned slot) {
    assert(slot == 0 || slot == PAGE_SLOTS);
    memset(slots + slot, 0xff, 1024);
    return true;
}
bool log_program(unsigned slot, const Event *e) {
    assert(slots[slot].id == UINT32_MAX);
    slots[slot] = *e;
    return true;
}
static void persistence(void) {
    Journal j;
    memset(slots, 0xff, sizeof slots);
    journal_open(&j, slots);
    for (unsigned i = 1; i <= 160; i++) journal_append(&j, i * 1000, EV_BOOT);
    slots[j.next].id = 161; /* interrupted program, checksum still erased */
    journal_open(&j, slots);
    assert(j.newest == 160 && journal_after(&j, 0).id == 65);
    journal_append(&j, 456, EV_BUTTON);
    assert(journal_after(&j, 160).code == EV_BUTTON);
    assert(!journal_after(&j, 161).id);
    const unsigned imu_lost = EV_IMU_LOST | (196609u << 8);
    journal_append(&j, 500, imu_lost);
    journal_append(&j, 501, EV_BUTTON);
    assert(journal_latest_imu(&j).code == imu_lost);
    const unsigned imu_recovered = EV_IMU_RECOVERED | (196609u << 8);
    journal_append(&j, 520, imu_recovered);
    journal_open(&j, slots);
    assert(journal_latest_imu(&j).code == imu_recovered && journal_latest_imu(&j).ms == 520);
}
static void measured_motion(void) {
    Car c = {.command = 'S', .imu_ready = true};
    Request r;
    assert(!parse_request("1 V D 0 100", &r) && !parse_request("1 V A 1 0", &r));
    assert(parse_request("1 V D 1 100", &r));
    car_feedback(&c, 0, 0, 0, 0);
    for (unsigned i = 0; i <= 12; i++) {
        uint32_t now = i * 100;
        apply_request(&c, &r, now);
        car_feedback(&c, i, i, 0, now);
        ranges(&c, now, 900, 900, 900);
        car_tick(&c, now, false);
        assert(c.state == DRIVING);
        if (i >= 10)
            assert(!c.left && !c.right);
    }
    car_tick(&c, 1319, false);
    assert(c.state == DRIVING && !c.left && !c.right);
    car_tick(&c, 1320, false);
    assert(c.state == DONE && !c.left && !c.right);
    assert(c.wheels[0].speed_mm_s == 104 && c.left == 0);
    assert(parse_request("2 V A 2 -90", &r));
    for (unsigned i = 0; i <= 10; ++i) {
        uint32_t now = 2000 + 10 * i;
        apply_request(&c, &r, now);
        car_feedback(&c, 12 + i, 12 + i, i && i <= 9 ? -10 : 0, now);
        ranges(&c, now, 900, 900, 900);
        car_tick(&c, now, false);
        assert(c.state == DRIVING);
        if (i >= 9)
            assert(!c.left && !c.right);
    }
    car_tick(&c, 2210, false);
    assert(c.state == DONE);
    car_command(&c, 'S', 2220);
    for (unsigned now = 2300; now <= 3500; now += 100) {
        car_command(&c, 'F', now);
        ranges(&c, now, 900, 900, 900);
        car_feedback(&c, c.wheels[0].pulses + 1, c.wheels[1].pulses, 0, now);
        car_tick(&c, now, false);
    }
    assert(c.state == FEEDBACK_FAULT && c.fault == 3 && !c.left);
    car_command(&c, 'S', 3600);
    c.imu_ready = false;
    car_command(&c, 'R', 3600);
    car_tick(&c, 3600, false);
    assert(c.state == FEEDBACK_FAULT && !c.right);
    c.command = 'D';
    car_task(&c, 'D', 33, 100, 4000);
    assert(c.state == FEEDBACK_FAULT);
    c.state = OUTPUT_FAULT;
    car_command(&c, 'S', 4010);
    car_task(&c, 'A', 1, 45, 4020);
    car_tick(&c, 4030, true);
    assert(c.state == OUTPUT_FAULT && !c.left && !c.right);
}

static void parked_encoder_chatter(void) {
    Car c = {.command='D', .imu_ready=true, .left=53, .right=55};
    c.imu_stamp=100;
    car_feedback(&c,1,1,0,100);
    c.left=c.right=0;
    c.imu_stamp=300;
    car_feedback(&c,3,3,0,300);
    assert(c.center_mm > 30); // both wheels coasted after power cut
    uint32_t right=3;
    for (uint32_t t=400;t<=1600;t+=100) {
        c.imu_stamp=t;
        car_feedback(&c,3,++right,0,t);
    }
    assert(c.odometry_parked);
    double mm=c.center_mm, wheel_mm=c.wheels[1].mm;
    uint32_t last_motion=c.last_encoder_motion;
    for (uint32_t t=1700;t<=6000;t+=100) {
        c.imu_stamp=t;
        car_feedback(&c,3,++right,0,t);
    }
    assert(c.center_mm==mm && c.wheels[1].mm==wheel_mm && c.center_speed==0);
    assert(c.last_encoder_motion==last_motion && c.wheels[1].pulses==right);
    assert(c.wheels[1].rpm10>0); // preserve raw channel diagnostics
    c.imu_stamp=6100;
    car_feedback(&c,4,++right,0,6100);
    assert(!c.odometry_parked && c.center_mm > mm); // unpowered bilateral movement
    for (uint32_t t=6200;t<=7500;t+=100) {
        c.imu_stamp=t;
        car_feedback(&c,4,right,0,t);
    }
    assert(c.odometry_parked);
    c.imu_stamp=7510;
    car_feedback(&c,4,++right,2.0,7510);
    assert(!c.odometry_parked); // measured body rotation clears the hold
    for (uint32_t t=7600;t<=8500;t+=100) {
        c.imu_stamp=t;
        car_feedback(&c,4,right,0,t);
    }
    assert(c.odometry_parked);
    c.left=c.right=55;
    c.imu_stamp=8510;
    mm=c.center_mm;
    car_feedback(&c,4,++right,0,8510);
    assert(!c.odometry_parked && c.center_mm > mm); // no lost first powered edge
}

static void dual_wheels(void) {
    Car c = {.command='S', .imu_ready=true, .left=30, .right=30};
    car_feedback(&c, 10, 20, 0, 1000);
    assert(c.wheels[0].rpm10 == 300 && c.wheels[1].rpm10 == 600);
    assert(c.wheels[0].speed_mm_s == 104 && c.wheels[1].speed_mm_s == 208);
    assert(c.center_speed == 156 && fabs(c.center_mm - 156.37) < .1);
    c.left = -30;
    car_feedback(&c, 12, 22, 15, 1200);
    assert(fabs(c.center_mm - 156.37) < .1 && car_degrees(&c) == 15);
    car_tick(&c,1210,true);
    car_command(&c,'S',1211);
    assert(c.state == BUTTON && !car_command(&c,'F',1212));
    car_tick(&c,1220,false);
    assert(car_command(&c,'S',1221) && c.state == IDLE);
}
static void stop_only_and_board_route(void) {
    Car c = {.command = 'S', .feedback = true, .imu_ready = true};
    Request r;
    assert(!parse_request("1 I C 0 2", &r));
    assert(!parse_request("1 K C 1 2", &r));
    assert(parse_request("1 K R 60 0", &r) && r.action == 'R' && r.pwm == 60);
    assert(parse_request("1 K C 0 2", &r));
    apply_request(&c, &r, 100);
    assert(c.sonar_stop_only && !c.sonar_disabled && c.servo_mode == SERVO_AUTO);
    assert(parse_request("2 K F 80 0", &r));
    apply_request(&c, &r, 110);
    car_tick(&c, 110, false);
    assert(c.state == DRIVING && c.motion_pwm == 60); /* Open space without any echo. */
    ranges(&c, 120, 85, 280, 300);
    car_tick(&c, 120, false);
    assert(c.state == DRIVING && (c.left == 60 || c.right == 60) && !c.wall_candidate);
    ranges(&c, 130, 50, 280, 300);
    assert(parse_request("3 K D 9 100 55 1", &r));
    apply_request(&c, &r, 130);
    car_tick(&c, 130, false);
    assert(c.state == BLOCKED && !c.left && !c.right && !c.sonar_bypass);

    c = (Car){.command = 'S', .feedback = true, .imu_ready = true, .sonar_stop_only = true};
    assert(parse_request("4 K H 6 2 60", &r));
    apply_request(&c, &r, 200);
    assert(parse_request("5 K T 6", &r));
    apply_request(&c, &r, 201);
    assert(c.route_status == ROUTE_LOADING && c.command == 'S');
    assert(parse_request("6 K W 6 0 600 0", &r));
    apply_request(&c, &r, 202);
    assert(parse_request("7 K W 6 1 600 600", &r));
    apply_request(&c, &r, 203);
    assert(parse_request("8 K T 6", &r));
    apply_request(&c, &r, 204);
    assert(c.route_status == ROUTE_ACTIVE && c.goal_x == 600);
    car_tick(&c, 860, false); /* The manual lease expired, with no requests in between. */
    assert(c.state == DRIVING && c.route_status == ROUTE_ACTIVE);
    c.x = 580;
    car_tick(&c, 870, false);
    assert(c.route_index == 1 && c.goal_y == 600);
    c.y = 575;
    car_tick(&c, 880, false);
    assert(c.route_status == ROUTE_DONE && c.route_index == 2 && !c.left && !c.right);
    car_tick(&c, 890, false);
    car_route_begin(&c, 7, 1, 60);
    car_route_waypoint(&c, 7, 0, 900, 600);
    car_route_start(&c, 7, 900);
    ranges(&c, 901, 600, 210, 900);
    car_tick(&c, 902, false);
    assert(c.route_status == ROUTE_BLOCKED && c.command == 'S' && !c.left && !c.right);

    c = (Car){.command = 'S', .feedback = true, .imu_ready = true, .sonar_stop_only = true};
    car_route_begin(&c, 8, 1, 60);
    car_route_waypoint(&c, 8, 0, 600, 0);
    car_route_start(&c, 8, 100);
    car_tick(&c, 120, true);
    assert(c.route_status == ROUTE_ABORTED && c.state == BUTTON && !c.left && !c.right);
    c = (Car){.command = 'F', .feedback = true, .imu_ready = true, .sonar_stop_only = true};
    car_tick(&c, 651, false);
    assert(c.state == LINK_LOST && !c.left && !c.right);
}

static void manual_proximity_mode(void) {
    Car c = {.command='S', .feedback=true, .imu_ready=true, .sonar_stop_only=true};
    Request r;
    assert(parse_request("1 K Q 3", &r) && r.manual_warning && r.action=='Q');
    assert(!parse_request("1 I Q 3", &r));
    assert(!parse_request("1 K G 100 20 60 2", &r));
    assert(!parse_request("1 K B 61 2", &r));
    assert(!parse_request("1 P R 60 2", &r));
    assert(parse_request("2 K R 60 2", &r));
    ranges(&c, 100, 1400, -1, 160); // right projected gap ~17 mm
    c.last_tick=100;
    assert(car_proximity_warnings(&c)==(1u<<RIGHT));
    apply_request(&c,&r,100);car_tick(&c,100,false);
    assert(c.state==DRIVING && c.left>0 && c.right<0 && c.manual_warn_only);
    char reply[REPLY_SIZE];uint32_t cursor=0;
    int n=telemetry(reply,&c,&r,(Event){0},false,&cursor);
    assert(n>2 && strcmp(reply+n-3," 4\n")==0);
    ranges(&c, 120, 1500,-1,-1);
    assert(c.sonar[RIGHT].close_stop && car_proximity_warnings(&c)==0);
    assert(parse_request("3 K F 60 2",&r));
    apply_request(&c,&r,130); car_tick(&c,130,false);
    assert(c.state==DRIVING && c.left>0 && c.right>0);
    ranges(&c,140,30,-1,-1);c.last_tick=140;
    assert(car_proximity_warnings(&c)==1);
    car_tick(&c,140,false); assert(c.state==DRIVING);
    // The very next protected request (same motion) must honor the obstacle latch.
    assert(parse_request("4 K F 60 0",&r));apply_request(&c,&r,150);car_tick(&c,150,false);
    assert(c.state==BLOCKED && !c.manual_warn_only && !c.left && !c.right);
    assert(parse_request("5 K S",&r));apply_request(&c,&r,160);
    assert(parse_request("6 K D 1 -100 60 2",&r));apply_request(&c,&r,170);car_tick(&c,170,false);
    assert(c.state==DRIVING && c.left<0 && c.right<0);
    car_tick(&c,900,false);assert(c.state==LINK_LOST && !c.left && !c.right && !c.manual_warn_only);
    assert(car_command(&c,'S',901));
    assert(parse_request("7 K L 60 2",&r));apply_request(&c,&r,910);car_tick(&c,920,true);
    assert(c.state==BUTTON && !c.left && !c.right);
    assert(car_command(&c,'S',930));car_tick(&c,940,false);assert(car_command(&c,'S',950));
    c.imu_ready=false;apply_request(&c,&r,960);car_tick(&c,960,false);
    assert(c.state==FEEDBACK_FAULT && !c.left && !c.right);
}
static void sonar_escape(void) {
    Car c = {.command = 'S', .feedback = true, .imu_ready = true, .sonar_stop_only = true};
    Request r;
    ranges(&c, 100, 45, 900, 900);
    assert(car_command(&c, 'F', 101));
    car_tick(&c, 101, false);
    assert(c.state == BLOCKED && !c.left && !c.right);
    assert(car_command(&c, 'L', 102));
    car_tick(&c, 102, false);
    assert(c.state == DRIVING && c.left < 0 && c.right > 0);
    ranges(&c, 103, 45, 200, 900);
    car_tick(&c, 103, false);
    assert(c.state == BLOCKED && !c.left && !c.right);
    assert(car_command(&c, 'R', 104));
    car_tick(&c, 104, false);
    assert(c.state == DRIVING && c.left > 0 && c.right < 0);
    assert(car_command(&c, 'S', 105));
    car_tick(&c, 105, false);
    assert(parse_request("2 K B 60 1", &r));
    apply_request(&c, &r, 106);
    car_tick(&c, 106, false);
    assert(c.state == DRIVING && c.left < 0 && c.right < 0);
    assert(!c.sonar_bypass && c.sonar[FRONT].close_stop && c.sonar[LEFT].close_stop);
    car_tick(&c, 757, false);
    assert(c.state == LINK_LOST && !c.left && !c.right);
}

static void signed_pose_feedback(void) {
    const double tick = 204.2 * 1.021 / 20;
    Car c = {.left = -70, .right = 70};
    car_feedback(&c, 2, 1, 20, 10);
    const double h = 10 * 3.141592653589793 / 180;
    const double length = -tick / 2 * sin(h) / h;
    assert(fabs(c.x - length * cos(h)) < 1e-4);
    assert(fabs(c.y - length * sin(h)) < 1e-4);
    assert(c.center_mm == 0); /* legacy pivot task-progress contract */
    double x = c.x, y = c.y;
    c.left = 70; c.right = -70;
    car_feedback(&c, 3, 3, -10, 20);
    assert(c.x == x && c.y == y); /* ambiguous first reversal interval */
    car_feedback(&c, 5, 4, -10, 30);
    assert(hypot(c.x-x,c.y-y) > 5); /* next signed interval is integrated */
    c.left = c.right = 0;
    x=c.x; y=c.y;
    car_feedback(&c, 8, 8, 0, 1000);
    assert(c.x == x && c.y == y); /* unpowered pushing direction unknown */
    c = (Car){.left = -70, .right = 70};
    car_feedback(&c, 10, 10, 90, 10);
    assert(fabs(c.x)+fabs(c.y) < 1e-6); /* symmetric ideal pivot */
}

int main(void) {
    signed_pose_feedback();
    safety();
    api();
    test_forward();
    motion_profiles();
    damped_turn();
    heading_and_reverse();
    heading_integral();
    wall_clearance();
    sonar_confirmation();
    stop_only_and_board_route();
    sonar_escape();
    manual_proximity_mode();
    diagnostic_sonar_angle();
    forward_line_tracking();
    distance_stop_lead();
    encoder_diagnostics();
    peripherals();
    at_server();
    stale_owner();
    persistence();
    measured_motion();
    parked_encoder_chatter();
    dual_wheels();
    puts("C motion interlocks and ESP-AT transcript passed");
}
