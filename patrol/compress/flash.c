#include "map.h"
#include "driverlib/flash.h"
#include <string.h>
extern uint8_t _compress_map_start[];
const uint8_t *map_pages(void) { return _compress_map_start; }
bool map_replace_page(unsigned page, const uint32_t *image) {
    if (page >= 2 * MAP_GROUPS)
        return false;
    uint32_t where = (uint32_t)(_compress_map_start + page * 1024);
    if (FlashErase(where) || FlashProgram((uint32_t *)image, where, 1020))
        return false;
    if (memcmp((const void *)where, image, 1020))
        return false;
    return FlashProgram((uint32_t *)image + 255, where + 1020, 4) == 0;
}
