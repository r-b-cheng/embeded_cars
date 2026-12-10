#include "nav.h"
#include "map.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#define RAD (3.14159265f / 180.0f)
enum { CELLS = 256, ROOT = 4 * CELLS, NONE = UINT16_MAX };
static const int dr[] = {1, 0, -1, 0}, dc[] = {0, 1, 0, -1};
static struct {
    uint16_t cells[CELLS], parent[ROOT + 1], queue[ROOT + 1], turns[ROUTE_WAYPOINTS];
    int count, head, tail, goal, radius, legs;
    float x, y, heading;
    bool overflow;
} search;
_Static_assert(sizeof search <= 5 * 1024, "planner budget");
static struct {
    bool anchored;
    int state;
    float x, y, c, s;
    uint32_t stamps[SECTORS];
} session;
static int index_at(float mm) { return (int)floorf(mm / MAP_CELL + .5f) + 100; }
static float center(int cell) { return (cell - 100) * MAP_CELL; }
static void position(float x, float y, float *mx, float *my) {
    *mx = session.x + x * session.c + y * session.s;
    *my = session.y - x * session.s + y * session.c;
}
static bool parked(const Car *car, uint32_t now) {
    return car->command == 'S' && car->state == IDLE && !car->left && !car->right && !car->button_held &&
           !car->fault && car->imu_ready && car->feedback && now - car->imu_stamp <= 100 &&
           now - car->last_encoder_motion >= 150;
}
static bool footprint(float x, float y, int radius) {
    int i = index_at(x), j = index_at(y);
    for (int r = i - 1; r <= i + 1; ++r)
        for (int c = j - 1; c <= j + 1; ++c) {
            float dx = fmaxf(0, fabsf(x - center(r)) - 100), dy = fmaxf(0, fabsf(y - center(c)) - 100);
            if (dx * dx + dy * dy < radius * radius && map_score(r, c) >= 0)
                return false;
        }
    return true;
}
static bool segment(float x, float y, float tx, float ty) {
    int steps = (int)ceilf(hypotf(tx - x, ty - y) / 25);
    for (int i = 1; i < steps; ++i)
        if (!footprint(x + (tx - x) * i / steps, y + (ty - y) * i / steps, 50))
            return false;
    return footprint(x, y, 50) && footprint(tx, ty, 50);
}
static int cell_id(int r, int c) { return r * MAP_N + c; }
static int node(int id) {
    for (int i = 0; i < search.count; ++i)
        if (search.cells[i] == id)
            return i;
    if (search.count == CELLS) {
        search.overflow = true;
        return -1;
    }
    search.cells[search.count] = id;
    return search.count++;
}
static void begin(int radius) {
    search.head = 0;
    search.tail = 1;
    search.count = 0;
    search.legs = 0;
    search.overflow = false;
    search.radius = radius;
    memset(search.parent, 0xff, sizeof search.parent);
    search.parent[ROOT] = ROOT;
    search.queue[0] = ROOT;
    node(cell_id(index_at(search.x), index_at(search.y)));
    session.state = MAP_SEARCH;
}
static void finish(int state) {
    int next_dir = -1;
    while (state != ROOT) {
        int dir = state % 4;
        if (dir != next_dir) {
            if (search.legs == ROUTE_WAYPOINTS) {
                session.state = MAP_LIMIT;
                return;
            }
            search.turns[search.legs++] = search.cells[state / 4];
        }
        next_dir = dir;
        state = search.parent[state];
    }
    session.state = MAP_READY;
}
static void expand(void) {
    if (search.head == search.tail) {
        if (search.radius == 125)
            begin(50);
        else
            session.state = search.overflow ? MAP_LIMIT : MAP_NO_PATH;
        return;
    }
    int state = search.queue[search.head++], id = search.cells[state == ROOT ? 0 : state / 4];
    if (id == search.goal) {
        if (state == ROOT) {
            float tx = center(id / MAP_N), ty = center(id % MAP_N);
            float angle = atan2f(ty - search.y, tx - search.x) / RAD;
            if (!segment(search.x, search.y, tx, ty) ||
                (hypotf(tx - search.x, ty - search.y) >= 50 &&
                 fabsf(remainderf(angle - search.heading, 360)) > 17 &&
                 !footprint(search.x, search.y, search.radius))) {
                if (search.radius == 125)
                    begin(50);
                else
                    session.state = MAP_NO_PATH;
                return;
            }
            search.turns[search.legs++] = id;
        }
        finish(state);
        return;
    }
    float x = state == ROOT ? search.x : center(id / MAP_N),
          y = state == ROOT ? search.y : center(id % MAP_N);
    for (int dir = 0; dir < 4; ++dir) {
        int r = id / MAP_N + dr[dir], c = id % MAP_N + dc[dir];
        if (map_score(r, c) >= 0)
            continue;
        float tx = center(r), ty = center(c);
        bool turns = state == ROOT
                         ? fabsf(remainderf(atan2f(ty - y, tx - x) / RAD - search.heading, 360)) > 17
                         : dir != state % 4;
        if ((turns && !footprint(x, y, search.radius)) || !segment(x, y, tx, ty))
            continue;
        int n = node(cell_id(r, c));
        if (n < 0)
            continue;
        int child = n * 4 + dir;
        if (search.parent[child] != NONE)
            continue;
        search.parent[child] = state;
        search.queue[search.tail++] = child;
    }
}
static bool scan(const Ray *ray) {
    float x, y;
    position(ray->x, ray->y, &x, &y);
    float a = ray->heading * RAD, cs = cosf(a), sn = sinf(a);
    float dx = cs * session.c + sn * session.s, dy = sn * session.c - cs * session.s;
    int hr = index_at(x + ray->mm * dx), hc = index_at(y + ray->mm * dy), last = -1;
    for (int d = 0; d < ray->mm - 100; d += 65) {
        int r = index_at(x + d * dx), c = index_at(y + d * dy);
        if (r == hr && c == hc)
            break;
        int id = cell_id(r, c);
        if (id != last && !map_observe(r, c, -1))
            return false;
        last = id;
    }
    return map_observe(hr, hc, 3);
}
void compress_unanchor(void) {
    session.anchored = false;
    session.state = MAP_OFF;
    search.legs = 0;
}
int compress_status(void) { return session.state; }
int compress_legs(void) { return session.state == MAP_READY ? search.legs : 0; }
static bool same_pose(const Car *car) {
    float x, y;
    position(car->x, car->y, &x, &y);
    float h = car_heading(car) - atan2f(session.s, session.c) / RAD;
    return hypotf(x - search.x, y - search.y) < 5 && fabsf(remainderf(h - search.heading, 360)) < 2;
}
void compress_tick(Car *car, uint32_t now) {
    if (!session.anchored)
        return;
    if (session.state == MAP_RUNNING && car->route_status != ROUTE_ACTIVE)
        session.state = MAP_MAPPING;
    if (!parked(car, now)) {
        if (session.state == MAP_SEARCH || session.state == MAP_READY || session.state == MAP_SAVING)
            session.state = MAP_REJECTED;
        return;
    }
    if (session.state == MAP_SEARCH || session.state == MAP_READY) {
        if (!same_pose(car))
            session.state = MAP_REJECTED;
        else if (session.state == MAP_SEARCH)
            expand();
        return;
    }
    if (session.state == MAP_SAVING) {
        if (!map_save_one())
            session.state = MAP_IO;
        else if (!map_dirty())
            session.state = MAP_SAVED;
        return;
    }
    if (session.state != MAP_MAPPING || car->servo_diagnostic || car->sonar_disabled ||
        car->servo_mode != SERVO_AUTO)
        return;
    for (int i = 0; i < SECTORS; ++i) {
        const Ray *ray = &car->rays[i];
        if (!ray->measured || session.stamps[i] == ray->stamp)
            continue;
        session.stamps[i] = ray->stamp;
        if (now - ray->stamp > 250 || ray->mm < 20 || ray->mm > 2000 || car->sonar[i].candidate.measured ||
            car->sonar[i].agreeing_samples < 2)
            continue;
        if (!scan(ray))
            session.state = MAP_IO;
        break;
    }
}
void compress_command(Car *car, char op, int row, int col, uint32_t now) {
    if (op == 'Q' || op == 'R')
        return;
    if (!parked(car, now) || car->route_status == ROUTE_LOADING || car->route_status == ROUTE_ACTIVE) {
        session.state = MAP_REJECTED;
        return;
    }
    if (op == 'A') {
        if (map_score(row, col) > 0) {
            session.state = MAP_REJECTED;
            return;
        }
        session.c = cosf(car->angle);
        session.s = sinf(car->angle);
        session.x = center(row) - car->x * session.c - car->y * session.s;
        session.y = center(col) + car->x * session.s - car->y * session.c;
        session.anchored = true;
        for (int i = 0; i < SECTORS; ++i)
            session.stamps[i] = car->rays[i].stamp;
        session.state = map_observe(row, col, -8) ? MAP_MAPPING : MAP_IO;
        return;
    }
    if (!session.anchored) {
        session.state = MAP_OFF;
        return;
    }
    if (op == 'M') {
        session.state = MAP_MAPPING;
        return;
    }
    if (op == 'F') {
        session.state = MAP_SAVING;
        return;
    }
    if (op == 'P') {
        if (!car->sonar_stop_only) {
            session.state = MAP_REJECTED;
            return;
        }
        position(car->x, car->y, &search.x, &search.y);
        search.heading = car_heading(car) - atan2f(session.s, session.c) / RAD;
        if (map_score(row, col) >= 0 || map_score(index_at(search.x), index_at(search.y)) >= 0) {
            session.state = MAP_NO_PATH;
            return;
        }
        search.goal = cell_id(row, col);
        begin(125);
        return;
    }
    if (op == 'G' && session.state == MAP_READY && car->sonar_stop_only && same_pose(car)) {
        int id = car->route_id % 65535 + 1;
        car_route_begin(car, id, search.legs, 55);
        for (int i = 0; i < search.legs; ++i) {
            int point = search.turns[search.legs - 1 - i];
            float x = center(point / MAP_N) - session.x, y = center(point % MAP_N) - session.y;
            car_route_waypoint(car, id, i, lroundf(x * session.c - y * session.s),
                               lroundf(x * session.s + y * session.c));
        }
        car_route_start(car, id, now);
        session.state = car->route_status == ROUTE_ACTIVE ? MAP_RUNNING : MAP_REJECTED;
        return;
    }
    session.state = MAP_REJECTED;
}
