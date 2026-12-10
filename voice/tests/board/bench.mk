# Run from patrol with: make -f Makefile -f ../voice/tests/board/bench.mk board-timing
BTEST := ../voice/tests/board
BOUT := ../voice/build/board-timing
.PHONY: board-timing
board-timing: $(BOUT).bin
$(BOUT).ld: $(BOARD)/tm4c123gh6pm.ld
	mkdir -p $(@D)
	sed 's/ORIGIN = 0x00000000, LENGTH = 256K/ORIGIN = 0x00020000, LENGTH = 126K/' $< > $@
	echo 'SECTIONS { .ram_vectors (NOLOAD) : ALIGN(1024) { *(vtable) } > SRAM }' >> $@
	echo '_voice_heap_start = ALIGN(ADDR(.ram_vectors) + SIZEOF(.ram_vectors), 8); _voice_heap_end = _voice_heap_start + 1024;' >> $@
	echo 'ASSERT(_voice_heap_end + 4096 <= _stack_top, "bench SRAM overflow")' >> $@
$(BOUT).elf: $(BOARD)/startup.S $(BTEST)/benchmark.c firmware/control.c firmware/protocol.c firmware/journal.c firmware/radio.c firmware/radio_uart.c $(VCORE) $(VDEPS) $(BTEST)/cycles.h $(BOUT).ld
	$(ARM)-gcc $(VFLAGS) -DVOICE_BOARD_TIMING -DRADIO_UART_BASE=UART0_BASE -I$(BTEST) $(filter %.c %.S,$^) $(subst $(VFW)/memory.ld,$(BOUT).ld,$(VLINK)) -Wl,--wrap=UARTCharGetNonBlocking,--wrap=radio_byte,--wrap=voice_begin,--wrap=voice_sample,--wrap=voice_finish,--wrap=apply_request -ldriver -lm -o $@
$(BOUT).bin: $(BOUT).elf
	$(ARM)-objcopy -O binary $< $@
