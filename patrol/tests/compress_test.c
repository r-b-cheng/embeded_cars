#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "map.h"
#include "nav.h"
#include "protocol.h"

static uint32_t storage[2 * MAP_GROUPS][256];
static bool interrupt_write;
const uint8_t *map_pages(void) { return (const uint8_t *)storage; }
bool map_replace_page(unsigned page, const uint32_t *image) {
    assert(page < 2 * MAP_GROUPS);
    memset(storage[page], 0xff, sizeof storage[page]);
    memcpy(storage[page], image, 1020);
    if (interrupt_write)
        return false;
    storage[page][255] = image[255];
    return true;
}
static void clean(void) {
    memset(storage, 0xff, sizeof storage);
    map_open();
    compress_unanchor();
}
static void persistence(void) {
    clean();
    assert(map_score(10, 10) == 0);
    assert(map_observe(10, 10, 3) && map_save_one());
    assert(map_observe(10, 10, 3));
    interrupt_write = true;
    assert(!map_save_one() && map_dirty() == 1);
    map_open();
    assert(map_score(10, 10) == 3);
    interrupt_write = false;
    for (int i = 0; i < 20; ++i)
        assert(map_observe(0, i * 8, -1));
    assert(map_resident() == 16 && map_score(0, 0) == -1);
    while (map_dirty())
        assert(map_save_one());
    map_open();
    for (int i = 0; i < 20; ++i)
        assert(map_score(0, i * 8) == -1);
    assert(map_score(10, 10) == 3 && map_score(1, 1) == 0);
}
static void command(Car *car, const char *s) {
    Request r;
    assert(parse_request(s, &r));
    apply_request(car, &r, 1000);
}
static void complete(Car *car) {
    for (int i = 0; i < 3000 && compress_status() == MAP_SEARCH; ++i)
        compress_tick(car, 1000);
}
static void planning(void) {
    clean();
    Request r;
    assert(!parse_request("1 K V A 201 100", &r));
    assert(!parse_request("1 K V P 100 100 extra", &r));
    assert(!parse_request("1 K V G 100", &r));
    Car car = {
        .command = 'S', .imu_ready = true, .feedback = true, .sonar_stop_only = true, .imu_stamp = 1000};
    command(&car, "1 K V A 100 100");
    assert(compress_status() == MAP_MAPPING);
    /* Two separate observed runs. A disconnected goal must stay unreachable. */
    for (int i = 101; i <= 105; ++i)
        assert(map_observe(i, 100, -5));
    assert(map_observe(110, 100, -5));
    command(&car, "2 K V P 110 100");
    complete(&car);
    assert(compress_status() == MAP_NO_PATH && car.command == 'S');
    command(&car, "3 K V P 105 100");
    complete(&car);
    assert(compress_status() == MAP_READY && compress_legs() == 1);
    command(&car, "4 K V Q");
    assert(car.command == 'S');
    car.x = 20;
    command(&car, "5 K V G");
    assert(car.route_status != ROUTE_ACTIVE);
    car.x = 0;
    command(&car, "6 K V P 105 100");
    complete(&car);
    command(&car, "7 K V G");
    assert(car.route_status == ROUTE_ACTIVE && car.route_count == 1 && car.route[0][0] == 1000 &&
           car.route[0][1] == 0);
    clean();
    car = (Car){
        .command = 'S', .imu_ready = true, .feedback = true, .sonar_stop_only = true, .imu_stamp = 1000};
    command(&car, "1 K V A 100 100");
    car.rays[0] = (Ray){.measured = true, .stamp = 999, .mm = 600};
    car.sonar[0].agreeing_samples = 2;
    compress_tick(&car, 1000);
    assert(map_score(101, 100) < 0 && map_score(103, 100) == 3);
    compress_tick(&car, 1000);
    assert(map_score(103, 100) == 3);
    command(&car, "2 K V F");
    while (compress_status() == MAP_SAVING)
        compress_tick(&car, 1000);
    assert(compress_status() == MAP_SAVED && map_dirty() == 0);
    command(&car, "3 K Z");
    assert(compress_status() == MAP_OFF);
}
int main(void) {
    persistence();
    planning();
    puts("compress map, flash recovery, protocol and route checks passed");
}
