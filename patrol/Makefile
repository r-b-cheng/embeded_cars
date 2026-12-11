TIVAWARE ?= $(HOME)/ti/TivaWare_C_Series-2.2.0.295
ARM := arm-none-eabi
CFLAGS := -std=c11 -Wall -Wextra -Werror -Os -g -ffunction-sections -fdata-sections
ARCH := -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16
LIB := ../library
WHEEL := ../wheel_drive
BOARD := ../servo_sg90
SOURCES := $(wildcard firmware/*.c) $(WHEEL)/wheel.c $(WHEEL)/board_tm4c123g.c \
           $(addprefix $(LIB)/src/,clib_port.c clib_motor.c clib_ultrasonic.c)
.PHONY: all test
all:
ELF := build/patrol.elf
BIN := dist/patrol.bin
ifdef PERSONAL
ELF := build/personal/patrol.elf
BIN := build/personal/patrol.bin
RADIO_FLAGS := -DPATROL_PERSONAL -Ibuild/personal
$(ELF): build/personal/hotspot.h
endif
$(ELF): $(SOURCES) $(wildcard firmware/*.h) firmware/vectors.ld $(BOARD)/startup.S $(BOARD)/tm4c123gh6pm.ld
	mkdir -p $(@D)
	$(ARM)-gcc $(RADIO_FLAGS) $(CFLAGS) $(ARCH) -DPART_TM4C123GH6PM -DTARGET_IS_TM4C123_RB1 \
	  -I$(TIVAWARE) -I$(LIB)/include -I$(WHEEL) $(BOARD)/startup.S $(SOURCES) \
	  -nostartfiles --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections,-z,noexecstack,--fatal-warnings \
	  -T firmware/vectors.ld -L$(TIVAWARE)/driverlib/gcc \
	  -ldriver -lm -o $@
	$(ARM)-size $@
# Model variants require an explicit make argument; an inherited environment flag is inert.
ifeq ($(origin TEACHER_KWS):$(TEACHER_KWS),command line:1)
ifeq ($(origin VOICE):$(VOICE),command line:1)
$(error Choose either VOICE=1 or TEACHER_KWS=1)
endif
all: teacher-kws
else ifeq ($(origin VOICE):$(VOICE),command line:1)
all: voice
else
all: $(BIN)
endif
$(BIN): $(ELF)
	mkdir -p $(@D)
	$(ARM)-objcopy -O binary $< $@
.PHONY: personal
personal:
	$(MAKE) PERSONAL=1 all

.PHONY: sim
sim: build/sim_car.so
build/sim_car.so: tests/sim_car.c firmware/control.c firmware/protocol.c $(wildcard firmware/*.h)
	mkdir -p build
	$(CC) $(CFLAGS) -fPIC -shared -Ifirmware $(filter %.c,$^) -lm -o $@

JAVA_SRC := android/src/org/embeddedcars/patrol
test: build/control_test build/station_test build/java/org/embeddedcars/patrol/NavigationTest.class build/java/org/embeddedcars/patrol/DriveLogTest.class sim
	./build/control_test
	./build/station_test
	java -ea -cp build/java org.embeddedcars.patrol.NavigationTest
	java -ea -cp build/java org.embeddedcars.patrol.DriveLogTest
	python3 tests/system_test.py
	python3 tests/voice_build_options.py

HOST_TEST_SRC := tests/control_test.c firmware/control.c firmware/radio.c firmware/journal.c firmware/protocol.c
build/station_test: $(HOST_TEST_SRC) $(wildcard firmware/*.h) tests/hotspot.h
	mkdir -p build
	$(CC) $(CFLAGS) -Ifirmware -Itests -DPATROL_PERSONAL $(HOST_TEST_SRC) -lm -o $@
build/control_test: $(HOST_TEST_SRC) $(wildcard firmware/*.h)
	mkdir -p build
	$(CC) $(CFLAGS) -Ifirmware $(HOST_TEST_SRC) -lm -o $@

.PHONY: sensors-test
sensors-test: build/sensors_test
	./build/sensors_test

build/sensors_test: tests/sensors_test.c firmware/sensors.c firmware/control.c $(wildcard firmware/*.h)
	mkdir -p build
	$(CC) $(CFLAGS) -DPART_TM4C123GH6PM -Ifirmware -I$(LIB)/include -I$(TIVAWARE) \
	  $(filter %.c,$^) -Wl,--gc-sections -lm -o $@

build/java/org/embeddedcars/patrol/NavigationTest.class: tests/NavigationTest.java $(addprefix $(JAVA_SRC)/,Pilot.java BoardPlanner.java BoardRouteRecovery.java RouteRetreat.java HeadingCorrection.java Grid.java MapRules.java SonarWalls.java Frame.java VisionGrid.java DepthAlignment.java)
	mkdir -p build/java
	javac -encoding UTF-8 -d build/java $^

.PHONY: renode-test
build/renode.elf: tests/renode/harness.c firmware/control.c firmware/protocol.c firmware/journal.c firmware/radio.c firmware/radio_uart.c $(wildcard firmware/*.h) tests/hotspot.h firmware/vectors.ld $(BOARD)/startup.S $(BOARD)/tm4c123gh6pm.ld
	mkdir -p build
	$(ARM)-gcc $(CFLAGS) $(ARCH) -DPART_TM4C123GH6PM -DTARGET_IS_TM4C123_RB1 -DPATROL_PERSONAL \
	  -Itests -Ifirmware -I$(TIVAWARE) $(BOARD)/startup.S $(filter %.c,$^) \
	  -nostartfiles --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections,-z,noexecstack,--wrap=UARTCharPutNonBlocking \
	  -T firmware/vectors.ld -L$(TIVAWARE)/driverlib/gcc -ldriver -lm -o $@
renode-test: build/renode.elf
	python3 tests/renode/run.py

build/java/org/embeddedcars/patrol/DriveLogTest.class: tests/DriveLogTest.java $(JAVA_SRC)/DriveLog.java
	mkdir -p build/java
	javac -encoding UTF-8 -d build/java $^

include ../voice/patrol.mk
include ../teacher_kws/patrol.mk

.PHONY: active-sonar-test
active-sonar-test: build/java/org/embeddedcars/patrol/ActiveSonarTest.class
	java -ea -cp build/java org.embeddedcars.patrol.ActiveSonarTest

build/java/org/embeddedcars/patrol/ActiveSonarTest.class: tests/ActiveSonarTest.java $(addprefix $(JAVA_SRC)/,ActiveSonar.java Frame.java PoseFusion.java SonarMatcher.java)
	mkdir -p build/java
	javac --release 8 -encoding UTF-8 -d build/java $^

# Opt-in integrated build. A seed export is local input, never embedded in the public build by default.
COMPRESS_DIR := build/$(if $(PERSONAL),personal/,)compress
COMPRESS_ELF := $(COMPRESS_DIR)/patrol-compress.elf
COMPRESS_SRC := $(wildcard compress/*.c)
COMPRESS_SEED := $(COMPRESS_DIR)/compress_seed.h
.PHONY: compress compress-test force-seed
compress: $(COMPRESS_DIR)/patrol-compress.bin
$(COMPRESS_SEED): compress/seed.py force-seed
	@mkdir -p $(@D)
	python3 $< "$@" $(if $(MAP_ZIP),--archive "$(MAP_ZIP)")
$(COMPRESS_ELF): $(BOARD)/startup.S $(SOURCES) $(VCORE) $(TROOT)/frontend.c $(TROOT)/model.c $(TROOT)/egg_display.c $(COMPRESS_SRC) $(wildcard compress/*.h) compress/memory.ld $(TEACHER_DEPS) $(VDEPS) $(COMPRESS_SEED)
	$(ARM)-gcc $(RADIO_FLAGS) $(TEACHER_FLAGS) -DPATROL_VOICE -DPATROL_EGG_DISPLAY -DPATROL_COMPRESS \
	  -Icompress -I$(COMPRESS_DIR) $(filter %.c %.S,$^) $(subst $(VFW)/memory.ld,compress/memory.ld,$(VLINK)) \
	  -Wl,--defsym,voice_ram_budget=28672,-Map,$@.map -ldriver -lm -o $@
	$(ARM)-size $@
ifdef PERSONAL
$(COMPRESS_ELF): build/personal/hotspot.h
endif
$(COMPRESS_DIR)/patrol-compress.bin: $(COMPRESS_ELF)
	$(ARM)-objcopy -O binary $< $@

compress-test: build/compress-test/run
	./$<
build/compress-test/compress_seed.h: compress/seed.py
	@mkdir -p $(@D)
	python3 $< $@
build/compress-test/run: tests/compress_test.c compress/map.c compress/nav.c firmware/protocol.c firmware/control.c $(wildcard firmware/*.h compress/*.h) build/compress-test/compress_seed.h
	$(CC) $(CFLAGS) -DPATROL_COMPRESS -Icompress -Ifirmware -Ibuild/compress-test $(filter %.c,$^) -lm -o $@
