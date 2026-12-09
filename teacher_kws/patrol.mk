# The ESP transport and bounded heap are shared with voice; the model sources are disjoint.
TROOT := ../teacher_kws
TEACHER_CORE := $(TROOT)/frontend.c $(TROOT)/model.c $(VFW)/stream.c $(VFW)/heap.c
TEACHER_DEPS := $(TROOT)/patrol.mk ../voice/patrol.mk $(TROOT)/teacher.h $(TROOT)/internal.h \
                $(TROOT)/teacher_weights.inc $(TROOT)/tables.inc \
                $(VFW)/stream.h $(VFW)/memory.ld $(wildcard firmware/*.h) firmware/vectors.ld \
                $(BOARD)/tm4c123gh6pm.ld
TEACHER_FLAGS := $(AUDIO_FLAGS) -DPATROL_TEACHER_KWS -I$(TROOT)
TEACHER_ELF := $(TROOT)/build/patrol-teacher.elf
TEACHER_BIN := $(TROOT)/dist/patrol-teacher.bin
ifdef PERSONAL
TEACHER_ELF := build/personal/patrol-teacher.elf
TEACHER_BIN := build/personal/patrol-teacher.bin
$(TEACHER_ELF): build/personal/hotspot.h
endif

.PHONY: teacher-kws
teacher-kws: $(TEACHER_BIN)
$(TEACHER_BIN): $(TEACHER_ELF)
	mkdir -p $(@D)
	$(ARM)-objcopy -O binary $< $@
$(TEACHER_ELF): $(BOARD)/startup.S $(SOURCES) $(TEACHER_CORE) $(TEACHER_DEPS)
	mkdir -p $(@D)
	$(ARM)-gcc $(RADIO_FLAGS) $(TEACHER_FLAGS) $(filter %.c %.S,$^) $(VLINK) \
	  -Wl,--defsym,voice_ram_budget=20480,-Map,$@.map -ldriver -lm -o $@
	$(ARM)-size $@

# Same transport and model as the board image; the existing patrol harness supplies sensors.
$(TROOT)/build/renode-patrol-teacher.elf: $(BOARD)/startup.S tests/renode/harness.c firmware/control.c \
        firmware/protocol.c firmware/journal.c firmware/radio.c firmware/radio_uart.c $(TEACHER_CORE) $(TEACHER_DEPS)
	mkdir -p $(@D)
	$(ARM)-gcc $(TEACHER_FLAGS) $(filter %.c %.S,$^) $(VLINK) \
	  -Wl,--defsym,voice_ram_budget=32768,--wrap=UARTCharPutNonBlocking -ldriver -lm -o $@

TEACHER_WAV ?= $(TROOT)/build/clips/test/teacher_33.wav
ASSISTANT_WAV ?= $(TROOT)/build/clips/test/assistant_45.wav
.PHONY: teacher-kws-renode
teacher-kws-renode: $(TROOT)/build/renode-patrol-teacher.elf
	python3 $(TROOT)/tests/patrol_radio.py --teacher "$(TEACHER_WAV)" --assistant "$(ASSISTANT_WAV)"

# Integrated phone app: both audio protocols and the optional ST7735 panel.
EGG_BUILD := $(if $(PERSONAL),build/personal,build)/easter
EGG_ELF := $(EGG_BUILD)/patrol-easter.elf
EGG_BIN := $(if $(PERSONAL),$(EGG_BUILD),dist)/patrol-easter.bin
.PHONY: easter
easter: $(EGG_BIN)
ifdef PERSONAL
$(EGG_ELF): build/personal/hotspot.h
endif
$(EGG_BIN): $(EGG_ELF)
	mkdir -p $(@D)
	$(ARM)-objcopy -O binary $< $@
$(EGG_ELF): $(BOARD)/startup.S $(SOURCES) $(VCORE) $(TROOT)/frontend.c $(TROOT)/model.c $(TROOT)/egg_display.c $(TROOT)/egg_display.h $(TROOT)/egg_text.inc $(TEACHER_DEPS) $(VDEPS)
	mkdir -p $(@D)
	$(ARM)-gcc $(RADIO_FLAGS) $(TEACHER_FLAGS) -DPATROL_VOICE -DPATROL_EGG_DISPLAY $(filter %.c %.S,$^) $(VLINK) \
	  -Wl,--defsym,voice_ram_budget=24576,-Map,$@.map -ldriver -lm -o $@
	$(ARM)-size $@
