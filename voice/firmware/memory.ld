INCLUDE firmware/vectors.ld
/* All runtime storage, including libc and exception frames, fits below this SP. */
_voice_heap_start = ALIGN(end, 8);
_voice_heap_end = _voice_heap_start + 1024;
_stack_top = _voice_heap_end + 4096;
ASSERT(_stack_top <= ORIGIN(SRAM) + voice_ram_budget, "Voice build exceeds its RAM budget")
ASSERT(_stack_top <= ORIGIN(SRAM) + LENGTH(SRAM), "Stack exceeds physical SRAM")
