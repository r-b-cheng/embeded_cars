#ifndef MAP_NAV_ADAPTER_H
#define MAP_NAV_ADAPTER_H
#include "../core/nav.h"
#include "../../patrol/firmware/control.h"
extern Nav map_nav_vehicle;
extern uint32_t map_nav_max_loop_us;
void map_nav_init(Car *car, uint32_t now);
void map_nav_tick(Car *car, uint32_t now, bool button);
void map_nav_range(Car *car, uint32_t now, int32_t mm);
void map_nav_sync(Car *car);
#endif
