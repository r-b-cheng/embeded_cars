CC ?= cc
ARM ?= arm-none-eabi
CFLAGS := -std=c11 -O2 -Wall -Wextra -Werror -ffp-contract=off
ARCH := -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16 -ffunction-sections -fdata-sections
SOURCES := frontend.c model.c
HEADERS := teacher.h internal.h teacher_weights.inc tables.inc
.PHONY: all arm preview
all: preview arm
preview: build/predict-linux
arm: build/libteacher-kws-m4f.a
build:
	mkdir -p $@
build/predict-linux: tools/run_pcm.c $(SOURCES) $(HEADERS) | build
	$(CC) $(CFLAGS) $(filter %.c,$^) -o $@
build/%.o: %.c $(HEADERS) | build
	$(ARM)-gcc $(CFLAGS) $(ARCH) -c $< -o $@
build/libteacher-kws-m4f.a: build/frontend.o build/model.o
	$(ARM)-ar rcs $@ $^
build/teacher-test.elf: tests/startup.S tests/harness.c tests/tm4c123.ld build/libteacher-kws-m4f.a
	$(ARM)-gcc $(CFLAGS) $(ARCH) tests/startup.S tests/harness.c build/libteacher-kws-m4f.a -nostartfiles --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections,-z,noexecstack -T tests/tm4c123.ld -o $@

.PHONY: test
test: build/api-test
	./build/api-test
build/api-test: tests/api_test.c $(SOURCES) $(HEADERS) | build
	$(CC) $(CFLAGS) $(filter %.c,$^) -o $@
