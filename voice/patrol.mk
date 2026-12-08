# Also accept the original explicit -f invocation when the main Makefile includes this file.
ifndef PATROL_VOICE_RULES_INCLUDED
PATROL_VOICE_RULES_INCLUDED := 1
VROOT := ../voice
VBUILD := $(VROOT)/build
VFW := $(VROOT)/firmware
VCORE := $(VFW)/features.c $(VFW)/network.c $(VFW)/stream.c $(VFW)/heap.c
VDEPS := $(VFW)/memory.ld $(wildcard $(VFW)/*.h $(VFW)/*.inc firmware/*.h) $(BOARD)/tm4c123gh6pm.ld firmware/vectors.ld
VLINK := -nostartfiles --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections,-z,noexecstack,--fatal-warnings -T $(VFW)/memory.ld -L$(TIVAWARE)/driverlib/gcc
AUDIO_FLAGS := $(CFLAGS) -O2 -ffp-contract=off $(ARCH) -DPART_TM4C123GH6PM -DTARGET_IS_TM4C123_RB1 -I$(VFW) -Ifirmware -I$(TIVAWARE) -I$(LIB)/include -I$(WHEEL)
VFLAGS := $(AUDIO_FLAGS) -DPATROL_VOICE
VOICE_ELF := $(VBUILD)/patrol-voice.elf
VOICE_BIN := $(VROOT)/dist/patrol-voice.bin
ifdef PERSONAL
VOICE_ELF := build/personal/patrol-voice.elf
VOICE_BIN := build/personal/patrol-voice.bin
$(VOICE_ELF): build/personal/hotspot.h
endif
.PHONY: voice voice-renode
voice: $(VOICE_BIN) $(VROOT)/dist/voice-weights.bin
$(VROOT)/dist/voice-weights.bin: $(VFW)/weights.inc $(VFW)/gate_weights.inc $(VROOT)/tools/pack_weights.py
	python3 $(VROOT)/tools/pack_weights.py
$(VOICE_BIN): $(VOICE_ELF)
	mkdir -p $(@D)
	$(ARM)-objcopy -O binary $< $@
$(VOICE_ELF): $(BOARD)/startup.S $(SOURCES) $(VCORE) $(VDEPS)
	mkdir -p $(@D)
	$(ARM)-gcc $(RADIO_FLAGS) $(VFLAGS) $(filter %.c %.S,$^) $(VLINK) -Wl,--defsym,voice_ram_budget=20480 -Wl,-Map,$@.map -ldriver -lm -o $@
	$(ARM)-size $@
$(VBUILD)/renode-voice.elf: $(BOARD)/startup.S tests/renode/harness.c $(VROOT)/tests/timing.c firmware/control.c firmware/protocol.c firmware/journal.c firmware/radio.c firmware/radio_uart.c $(VCORE) $(VDEPS)
	mkdir -p $(@D)
	$(ARM)-gcc $(VFLAGS) $(filter %.c %.S,$^) $(VLINK) -Wl,--defsym,voice_ram_budget=32768 -Wl,--wrap=UARTCharPutNonBlocking,--wrap=voice_finish,--wrap=voice_sample,--wrap=apply_request -ldriver -lm -o $@
voice-renode: $(VBUILD)/renode-voice.elf
	python3 $(VROOT)/tests/renode.py
endif
