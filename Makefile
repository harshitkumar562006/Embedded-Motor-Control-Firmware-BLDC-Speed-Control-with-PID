# Makefile - builds the STM32F407 firmware with the Arm GNU toolchain.
#   make            build build/bldc.elf (+ .bin, .map) and print the size
#   make clean      delete build/
#   make adc-check  also compile the hardware-ADC variant (proves adc.c is used correctly)
#   make test       build and run the PC host test (see host_test/)
#   make renode     run the closed loop in Renode (needs Renode installed, see README)

PREFIX  ?= arm-none-eabi-
CC       = $(PREFIX)gcc
OBJCOPY  = $(PREFIX)objcopy
SIZE     = $(PREFIX)size

BUILD    = build
SRCS     = main.c pid.c control.c fault.c pwm.c adc.c timer.c uart.c watchdog.c \
           profile.c sensors.c clock.c startup.c
OBJS     = $(addprefix $(BUILD)/,$(SRCS:.c=.o))

# -mcpu/-mfpu/-mfloat-abi : Cortex-M4 with hardware single-precision FPU
# -Wall -Wextra           : turn on (almost) all warnings; we want zero
CPUFLAGS = -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16
CFLAGS   = $(CPUFLAGS) -std=c11 -O2 -g -Wall -Wextra \
           -ffunction-sections -fdata-sections -ffreestanding \
           -DSTM32F407xx -DSIM_PLANT $(EXTRA_CFLAGS) \
           -MMD -MP \
           -Isrc -Ithird_party/cmsis
LDFLAGS  = $(CPUFLAGS) -T src/linker.ld -nostartfiles -nostdlib \
           -Wl,--gc-sections -Wl,-Map=$(BUILD)/bldc.map
LDLIBS   = -lgcc

all: $(BUILD)/bldc.elf $(BUILD)/bldc.bin
	$(SIZE) $(BUILD)/bldc.elf

$(BUILD)/%.o: src/%.c | $(BUILD)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/bldc.elf: $(OBJS) src/linker.ld
	$(CC) $(LDFLAGS) $(OBJS) $(LDLIBS) -o $@

$(BUILD)/bldc.bin: $(BUILD)/bldc.elf
	$(OBJCOPY) -O binary $< $@

$(BUILD):
	mkdir -p $(BUILD)

clean:
	rm -rf $(BUILD) build_wdg build_hwadc
	$(MAKE) -C host_test clean

adc-check:
	$(MAKE) BUILD=build_hwadc EXTRA_CFLAGS=-DUSE_HW_ADC all
	rm -rf build_hwadc

# firmware variant whose main loop "hangs" after 1000 ticks, to demonstrate the watchdog
wdg-demo-build:
	$(MAKE) BUILD=build_wdg EXTRA_CFLAGS=-DDEMO_WDG_HANG_MS=1000u all

test:
	$(MAKE) -C host_test run

# Needs Renode; see README. Runs from the project root so result paths work.
renode: all
	renode --disable-xwt --console renode/bldc.resc

renode-stall: all
	renode --disable-xwt --console renode/stall.resc

renode-wdg: wdg-demo-build
	renode --disable-xwt --console renode/watchdog.resc

# pick up header dependencies (.d files written by -MMD), so editing a .h rebuilds the .c files
-include $(OBJS:.o=.d)

.PHONY: all clean adc-check wdg-demo-build test renode renode-stall renode-wdg
