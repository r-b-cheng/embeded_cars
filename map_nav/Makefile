SHELL := /bin/bash
CC ?= gcc
ARM ?= arm-none-eabi
TIVAWARE ?= $(HOME)/ti/TivaWare_C_Series-2.2.0.295
CFLAGS := -std=c11 -Wall -Wextra -Werror -Wshadow -Wconversion -Os -g -ffunction-sections -fdata-sections
# Existing patrol/driver code predates the extra conversion diagnostics.
BASEFLAGS := -std=c11 -Wall -Wextra -Werror -Os -g -ffunction-sections -fdata-sections
ARCH := -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16
CORE := core/nav.c core/imu_filter.c
ADAPTER := firmware/adapter.c firmware/protocol.c
PATROL := ../patrol/firmware
NAV_HEADERS := $(wildcard core/*.h firmware/*.h) \
               $(addprefix $(PATROL)/,control.h protocol.h journal.h calibration.h)
INC := -Icore -Ifirmware -I$(PATROL) -I../library/include -I../wheel_drive
DRIVERS := sysctl gpio i2c pwm timer systick interrupt cpu fpu uart flash watchdog
DRIVEROBJ := $(addprefix build/drivers/,$(addsuffix .o,$(DRIVERS)))
FW := firmware/main.c firmware/sensors.c $(CORE) $(ADAPTER) \
      $(PATROL)/radio.c $(PATROL)/radio_uart.c $(PATROL)/journal.c $(PATROL)/log_flash.c \
      ../wheel_drive/wheel.c ../wheel_drive/board_tm4c123g.c \
      ../library/src/clib_port.c ../library/src/clib_motor.c ../library/src/clib_ultrasonic.c
ifdef PERSONAL
RADIOFLAGS := -DPATROL_PERSONAL -Ibuild/personal
SUFFIX := -personal
endif
.PHONY: all test native firmware android sim clean
all: native
native: build/libmapnav.so build/java/org/embeddedcars/mapnav/HostRunner.class
build:
	mkdir -p $@
build/libmapnav.so: $(CORE) $(ADAPTER) tests/sim_bridge.c $(NAV_HEADERS) | build
	$(CC) $(BASEFLAGS) -fPIC -shared $(INC) $(filter %.c,$^) -lm -o $@
build/core_test: $(CORE) $(ADAPTER) tests/core_test.c $(NAV_HEADERS) | build
	$(CC) $(BASEFLAGS) $(INC) $(filter %.c,$^) -lm -o $@
build/java/org/embeddedcars/mapnav/HostRunner.class: $(wildcard host/*.java) tests/HostRunner.java tests/HostTest.java
	mkdir -p build/java
	javac -Xlint:all,-options -Werror --release 8 -encoding UTF-8 -d build/java $^
test: native build/core_test
	./build/core_test
	java -ea -cp build/java org.embeddedcars.mapnav.HostTest
build/drivers/%.o: $(TIVAWARE)/driverlib/%.c
	mkdir -p $(@D)
	$(ARM)-gcc $(BASEFLAGS) -Wno-unused-parameter $(ARCH) -I$(TIVAWARE) -Dgcc -DPART_TM4C123GH6PM -DTARGET_IS_TM4C123_RB1 -c $< -o $@
build/map_nav$(SUFFIX).elf: $(FW) $(NAV_HEADERS) $(DRIVEROBJ) ../servo_sg90/startup.S ../servo_sg90/tm4c123gh6pm.ld $(PATROL)/vectors.ld | build
	$(ARM)-gcc $(BASEFLAGS) $(ARCH) $(RADIOFLAGS) -fstack-usage $(INC) -I$(TIVAWARE) \
	 -Dgcc -DPART_TM4C123GH6PM -DTARGET_IS_TM4C123_RB1 ../servo_sg90/startup.S $(FW) $(DRIVEROBJ) \
	 -nostartfiles --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections,-z,noexecstack,--fatal-warnings,-Map=build/map_nav$(SUFFIX).map \
	 -T $(PATROL)/vectors.ld -lm -o $@
	$(ARM)-size $@
build/map_nav$(SUFFIX).bin: build/map_nav$(SUFFIX).elf
	$(ARM)-objcopy -O binary $< $@
firmware: build/map_nav$(SUFFIX).bin
android:
	bash android/build.sh
sim: native
	python3 tests/acceptance.py
clean:
	rm -rf build

.PHONY: arm-core
arm-core: build/arm_core.elf
build/arm_core.elf: $(CORE) $(ADAPTER) tests/sim_bridge.c tests/arm.ld $(NAV_HEADERS) | build
	$(ARM)-gcc $(BASEFLAGS) $(ARCH) $(INC) $(CORE) $(ADAPTER) tests/sim_bridge.c \
	 -nostartfiles --specs=nano.specs --specs=nosys.specs -Wl,-z,noexecstack,-Map=build/arm_core.map \
	 -T tests/arm.ld -lm -o $@
	$(ARM)-size $@

.PHONY: sensors-test sanitize
build/sensors_test: tests/sensors_test.c firmware/sensors.c core/imu_filter.c | build
	$(CC) $(BASEFLAGS) $(INC) -I$(TIVAWARE) -DPART_TM4C123GH6PM $^ -lm -o $@
sensors-test: build/sensors_test
	./build/sensors_test
sanitize: | build
	$(CC) $(BASEFLAGS) -O1 -fsanitize=address,undefined -fno-omit-frame-pointer $(INC) $(CORE) $(ADAPTER) tests/core_test.c -lm -o build/core_sanitize
	ASAN_OPTIONS=detect_leaks=1 ./build/core_sanitize

.PHONY: log-test
log-test:
	mkdir -p build/log-test
	javac -Xlint:all,-options -Werror --release 8 -d build/log-test android/src/org/embeddedcars/mapnav/LogSink.java tests/LogTest.java
	java -ea -cp build/log-test org.embeddedcars.mapnav.LogTest

.PHONY: output-guard-test
build/output_guard_test: tests/output_guard_test.c firmware/main.c core/nav.c | build
	$(CC) $(BASEFLAGS) $(INC) -I$(TIVAWARE) -DPART_TM4C123GH6PM tests/output_guard_test.c core/nav.c -Wl,--gc-sections -lm -o $@
output-guard-test: build/output_guard_test
	./build/output_guard_test
