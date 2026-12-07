# Invoke from patrol with: make -f Makefile -f ../voice/patrol.mk voice
VROOT := ../voice
VBUILD := $(VROOT)/build
VFW := $(VROOT)/firmware
VCORE := $(VFW)/features.c $(VFW)/network.c $(VFW)/stream.c $(VFW)/heap.c
VDEPS := $(VFW)/memory.ld $(wildcard $(VFW)/*.h $(VFW)/*.inc firmware/*.h) $(BOARD)/tm4c123gh6pm.ld firmware/vectors.ld
VLINK := -nostartfiles --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections,-z,noexecstack,--fatal-warnings -T $(VFW)/memory.ld -L$(TIVAWARE)/driverlib/gcc
VFLAGS := $(CFLAGS) -O2 -ffp-contract=off $(ARCH) -DPART_TM4C123GH6PM -DTARGET_IS_TM4C123_RB1 -DPATROL_VOICE -I$(VFW) -Ifirmware -I$(TIVAWARE) -I$(LIB)/include -I$(WHEEL)
.PHONY: voice voice-renode
voice: $(VROOT)/dist/patrol-voice.bin $(VROOT)/dist/voice-weights.bin
$(VROOT)/dist/voice-weights.bin: $(VFW)/weights.inc $(VFW)/gate_weights.inc $(VROOT)/tools/pack_weights.py
	python3 $(VROOT)/tools/pack_weights.py
$(VROOT)/dist/patrol-voice.bin: $(VBUILD)/patrol-voice.elf
	mkdir -p $(@D)
	$(ARM)-objcopy -O binary $< $@
$(VBUILD)/patrol-voice.elf: $(BOARD)/startup.S $(SOURCES) $(VCORE) $(VDEPS)
	mkdir -p $(@D)
	$(ARM)-gcc $(VFLAGS) $(filter %.c %.S,$^) $(VLINK) -Wl,--defsym,voice_ram_budget=20480 -Wl,-Map,$@.map -ldriver -lm -o $@
	$(ARM)-size $@
$(VBUILD)/renode-voice.elf: $(BOARD)/startup.S tests/renode/harness.c $(VROOT)/tests/timing.c firmware/control.c firmware/protocol.c firmware/journal.c firmware/radio.c firmware/radio_uart.c $(VCORE) $(VDEPS)
	mkdir -p $(@D)
	$(ARM)-gcc $(VFLAGS) $(filter %.c %.S,$^) $(VLINK) -Wl,--defsym,voice_ram_budget=32768 -Wl,--wrap=UARTCharPutNonBlocking,--wrap=voice_finish,--wrap=voice_sample,--wrap=apply_request -ldriver -lm -o $@
voice-renode: $(VBUILD)/renode-voice.elf
	python3 $(VROOT)/tests/renode.py
