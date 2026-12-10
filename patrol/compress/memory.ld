INCLUDE ../voice/firmware/memory.ld
_compress_map_start = _event_log_start - 92 * 1024;
ASSERT(LOADADDR(.data) + SIZEOF(.data) <= _compress_map_start, "Firmware overlaps map snapshots")
