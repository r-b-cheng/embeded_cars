# beam_cal firmware build. Mirrors patrol/Makefile: link TivaWare driverlib,
# reuse servo_sg90 startup/linker script and wheel_drive board port.
ARM ?= arm-none-eabi
TIVAWARE ?= $(HOME)/ti/TivaWare_C_Series-2.2.0.295
PYTHON ?= python

CFLAGS := -std=c11 -Wall -Wextra -Werror -Os -g \
          -ffunction-sections -fdata-sections
ARCH := -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16

LIB := ../library
WHEEL := ../wheel_drive
BOARD := ../servo_sg90

SOURCES := firmware/main.c \
           $(WHEEL)/wheel.c $(WHEEL)/board_tm4c123g.c \
           $(addprefix $(LIB)/src/,clib_port.c clib_motor.c clib_ultrasonic.c)
HEADERS := $(wildcard firmware/*.h)
ELF := build/beam_cal.elf
BIN := build/beam_cal.bin

.PHONY: all test clean
all: $(BIN)

$(ELF): $(SOURCES) $(HEADERS) $(BOARD)/startup.S $(BOARD)/tm4c123gh6pm.ld
	mkdir -p build
	$(ARM)-gcc $(CFLAGS) $(ARCH) \
	  -DPART_TM4C123GH6PM -DTARGET_IS_TM4C123_RB1 \
	  -I$(TIVAWARE) -I$(LIB)/include -I$(WHEEL) -Ifirmware \
	  $(BOARD)/startup.S $(SOURCES) \
	  -nostartfiles --specs=nano.specs --specs=nosys.specs \
	  -Wl,--gc-sections,-z,noexecstack,--fatal-warnings \
	  -Wl,-Map=build/beam_cal.map \
	  -T $(BOARD)/tm4c123gh6pm.ld \
	  -L$(TIVAWARE)/driverlib/gcc -ldriver -lm -o $@
	$(ARM)-size $@

$(BIN): $(ELF)
	$(ARM)-objcopy -O binary $< $@

test:
	$(PYTHON) -m unittest discover -s tests -v

clean:
	rm -rf build
