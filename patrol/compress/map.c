#include "map.h"
#include <string.h>
#include <stddef.h>

typedef struct {
    uint16_t id;
    uint8_t cell[64];
} Seed;
#include "compress_seed.h"
enum { GROUP_SIZE = 15, SLOTS = 16, MAGIC = 0x434d5031 };
typedef struct {
    uint32_t magic, seed_tag, group, generation;
    uint8_t cells[GROUP_SIZE][64];
    uint32_t checksum;
} Page;
_Static_assert(sizeof(Page) <= 1020, "reserve final flash word for commit");
typedef struct {
    uint8_t cell[64];
    uint16_t id;
    bool used, dirty;
    uint32_t touched;
} Tile;
static struct {
    Tile cache[SLOTS];
    int8_t bank[MAP_GROUPS];
    uint32_t clock;
    union {
        Page page;
        uint32_t words[256];
    } image;
} map;
_Static_assert(sizeof map <= 3072, "map cache and page staging budget");

static uint32_t checksum(const Page *p) {
    uint32_t hash = 2166136261u;
    const uint8_t *bytes = (const uint8_t *)p;
    for (size_t i = 0; i < offsetof(Page, checksum); ++i)
        hash = (hash ^ bytes[i]) * 16777619u;
    return hash;
}
static const Page *page(unsigned number) { return (const Page *)(map_pages() + number * 1024); }
static bool valid(unsigned number) {
    const Page *p = page(number);
    uint32_t commit;
    memcpy(&commit, (const uint8_t *)p + 1020, sizeof commit);
    return commit == MAGIC && p->magic == MAGIC && p->group == number / 2 && p->seed_tag == SEED_TAG &&
           p->checksum == checksum(p);
}
static const uint8_t *backing(unsigned id);
void map_open(void) {
    memset(&map, 0, sizeof map);
    for (unsigned g = 0; g < MAP_GROUPS; ++g) {
        bool a = valid(2 * g), b = valid(2 * g + 1);
        map.bank[g] = a ? 0 : -1;
        if (b && (!a || (int32_t)(page(2 * g + 1)->generation - page(2 * g)->generation) > 0))
            map.bank[g] = 1;
    }
    /* Small maps stay completely resident from startup, including seed data. */
    unsigned used = 0;
    for (unsigned id = 0; id < MAP_TILES && used < SLOTS; ++id) {
        const uint8_t *cells = backing(id);
        if (!cells)
            continue;
        unsigned j = 0;
        while (j < 64 && !cells[j])
            ++j;
        if (j == 64)
            continue;
        Tile *t = &map.cache[used++];
        memcpy(t->cell, cells, 64);
        t->id = id;
        t->used = true;
        t->touched = ++map.clock;
    }
}
static const uint8_t *backing(unsigned id) {
    unsigned g = id / GROUP_SIZE;
    if (map.bank[g] >= 0)
        return page(2 * g + map.bank[g])->cells[id % GROUP_SIZE];
    for (const Seed *s = seed; s->id != 65535; ++s)
        if (s->id == id)
            return s->cell;
    return NULL;
}
static bool save(Tile *tile) {
    unsigned group = tile->id / GROUP_SIZE;
    int bank = map.bank[group];
    unsigned next = 2 * group + (bank == 0);
    /* Construct in word-aligned storage for the flash driver. */
    Page *p = &map.image.page;
    memset(&map.image, 0xff, sizeof map.image);
    p->magic = MAGIC;
    p->seed_tag = SEED_TAG;
    p->group = group;
    p->generation = bank < 0 ? 1 : page(2 * group + bank)->generation + 1;
    for (unsigned i = 0; i < GROUP_SIZE; ++i) {
        const uint8_t *cells = backing(group * GROUP_SIZE + i);
        if (cells)
            memcpy(p->cells[i], cells, 64);
        else
            memset(p->cells[i], 0, 64);
    }
    /* A single erase also commits any other dirty tiles sharing this page. */
    for (unsigned i = 0; i < SLOTS; ++i) {
        const Tile *t = &map.cache[i];
        if (t->dirty && t->id / GROUP_SIZE == group)
            memcpy(p->cells[t->id % GROUP_SIZE], t->cell, 64);
    }
    p->checksum = checksum(p);
    map.image.words[255] = MAGIC;
    if (!map_replace_page(next, map.image.words) || !valid(next))
        return false;
    map.bank[group] = next % 2;
    for (unsigned i = 0; i < SLOTS; ++i)
        if (map.cache[i].id / GROUP_SIZE == group)
            map.cache[i].dirty = false;
    return true;
}
unsigned map_dirty(void) {
    unsigned n = 0;
    for (unsigned i = 0; i < SLOTS; ++i)
        n += map.cache[i].dirty;
    return n;
}
unsigned map_resident(void) {
    unsigned n = 0;
    for (unsigned i = 0; i < SLOTS; ++i)
        n += map.cache[i].used;
    return n;
}
bool map_save_one(void) {
    for (unsigned i = 0; i < SLOTS; ++i)
        if (map.cache[i].dirty)
            return save(&map.cache[i]);
    return true;
}
static Tile *find(unsigned id) {
    for (unsigned i = 0; i < SLOTS; ++i)
        if (map.cache[i].used && map.cache[i].id == id)
            return &map.cache[i];
    return NULL;
}
static bool inside(int r, int c) { return r >= 0 && r < MAP_N && c >= 0 && c < MAP_N; }
static unsigned tile_id(int r, int c) { return (unsigned)(r / 8 * 26 + c / 8); }
int map_score(int r, int c) {
    if (!inside(r, c))
        return 0;
    unsigned id = tile_id(r, c);
    Tile *t = find(id);
    const uint8_t *cells = t ? t->cell : backing(id);
    unsigned value = cells ? cells[r % 8 * 8 + c % 8] : 0;
    return value ? (int)value - 16 : 0;
}
bool map_observe(int r, int c, int delta) {
    if (!inside(r, c))
        return true;
    unsigned id = tile_id(r, c);
    Tile *t = find(id);
    if (!t) {
        t = &map.cache[0];
        for (unsigned i = 0; i < SLOTS; ++i) {
            Tile *other = &map.cache[i];
            if (!other->used) {
                t = other;
                break;
            }
            if (map.clock - other->touched > map.clock - t->touched)
                t = other;
        }
        if (t->dirty && !save(t))
            return false;
        const uint8_t *cells = backing(id);
        if (cells)
            memcpy(t->cell, cells, 64);
        else
            memset(t->cell, 0, 64);
        t->id = id;
        t->used = true;
        t->dirty = false;
    }
    t->touched = ++map.clock;
    uint8_t *p = &t->cell[r % 8 * 8 + c % 8];
    int value = (*p ? *p : 16) + delta;
    uint8_t next = value < 8 ? 8 : value > 25 ? 25 : (uint8_t)value;
    if (next != *p) {
        *p = next;
        t->dirty = true;
    }
    return true;
}
