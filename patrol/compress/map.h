#ifndef COMPRESS_MAP_H
#define COMPRESS_MAP_H
#include <stdint.h>
#include <stdbool.h>
enum { MAP_N = 201, MAP_CELL = 200, MAP_TILES = 26 * 26, MAP_GROUPS = (MAP_TILES + 14) / 15 };
void map_open(void);
int map_score(int row, int col); /* Unknown/neutral = 0, free < 0, obstacle > 0. */
bool map_observe(int row, int col, int delta);
bool map_save_one(void);
unsigned map_dirty(void);
unsigned map_resident(void);
extern const uint8_t *map_pages(void);
bool map_replace_page(unsigned page, const uint32_t *image);
#endif
