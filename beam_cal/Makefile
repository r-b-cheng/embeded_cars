# beam_cal firmware build. Mirrors patrol/Makefile: link TivaWare driverlib,
# reuse servo_sg90 startup/linker script and wheel_drive board port.
ARM ?= arm-none-eabi
TIVAWARE ?= $(HOME)/ti/TivaWare_C_Series-2.2.0.295
PYTHON ?= python
# Portable across Linux and Windows (cmd/msys mkdir -p is not reliable).
MKDIR := $(PYTHON) -c "import os; os.makedirs('build', exist_ok=True)"
CLEAN := $(PYTHON) -c "import shutil; shutil.rmtree('build', ignore_errors=True)"

CFLAGS := -std=c11 -Wall -Wextra -Werror -Os -g \
          -ffunction-sections -fdata-sections
ARCH := -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16
BARE_ARCH := -mcpu=cortex-m4 -mthumb -mfloat-abi=soft

LIB := ../library
WHEEL := ../wheel_drive
BOARD := ../servo_sg90

SOURCES := firmware/main.c \
           $(WHEEL)/wheel.c $(WHEEL)/board_tm4c123g.c \
           $(addprefix $(LIB)/src/,clib_port.c clib_motor.c clib_ultrasonic.c)
HEADERS := $(wildcard firmware/*.h)
ELF := build/beam_cal.elf
BIN := build/beam_cal.bin

BARE_ELF := build/beam_cal_bare.elf
BARE_BIN := build/beam_cal_bare.bin

.PHONY: all bare test clean
all: $(BIN)

# No TivaWare: register-level firmware used on the bench when only
# arm-none-eabi-gcc is installed. Same UART0 output as firmware/main.c.
bare: $(BARE_BIN)

$(BARE_ELF): firmware/main_bare.c firmware/bare.ld $(BOARD)/startup.S
	$(MKDIR)
	$(ARM)-gcc $(CFLAGS) $(BARE_ARCH) -Ifirmware \
	  $(BOARD)/startup.S firmware/main_bare.c \
	  -nostartfiles --specs=nano.specs --specs=nosys.specs \
	  -Wl,--gc-sections,-z,noexecstack,--fatal-warnings \
	  -Wl,-Map=build/beam_cal_bare.map \
	  -T firmware/bare.ld -lm -o $@
	$(ARM)-size $@

$(BARE_BIN): $(BARE_ELF)
	$(ARM)-objcopy -O binary $< $@

$(ELF): $(SOURCES) $(HEADERS) $(BOARD)/startup.S $(BOARD)/tm4c123gh6pm.ld
	$(MKDIR)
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
	$(CLEAN)
