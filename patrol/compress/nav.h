#ifndef COMPRESS_NAV_H
#define COMPRESS_NAV_H
#include "control.h"
enum MapStatus {
    MAP_OFF,
    MAP_MAPPING,
    MAP_SEARCH,
    MAP_READY,
    MAP_NO_PATH,
    MAP_LIMIT,
    MAP_IO,
    MAP_SAVING,
    MAP_SAVED,
    MAP_REJECTED,
    MAP_RUNNING
};
void compress_tick(Car *car, uint32_t now);
void compress_command(Car *car, char op, int row, int col, uint32_t now);
void compress_unanchor(void);
int compress_status(void);
int compress_legs(void);
#endif
