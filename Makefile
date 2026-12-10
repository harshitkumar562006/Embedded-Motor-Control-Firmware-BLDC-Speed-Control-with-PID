CC      ?= gcc
CFLAGS  ?= -O2 -Wall -Wextra -std=c11
CTRL    := src/control/pid.c src/control/motor_ctrl.c
SIM     := src/sim/bldc_model.c

.PHONY: all sim test plot clean target target-sim
all: sim test

build:
	mkdir -p build results

sim: build
	$(CC) $(CFLAGS) -o build/sim src/sim/sim_main.c $(CTRL) $(SIM) -lm
	./build/sim nominal > results/nominal.csv
	./build/sim stall   > results/stall.csv

test: build
	$(CC) $(CFLAGS) -o build/tests tests/test_main.c $(CTRL) $(SIM) -lm
	./build/tests

plot: sim
	python3 scripts/plot_sim.py

# ---- Cortex-M4 firmware (needs arm-none-eabi-gcc) ----
ARM      := arm-none-eabi-
ARCH     := -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16
TFLAGS   := $(ARCH) -Os -g -Wall -Wextra -ffreestanding -fno-builtin -ffunction-sections -fdata-sections
LDFLAGS  := $(ARCH) -nostartfiles -nostdlib -T src/target/stm32f407.ld -Wl,--gc-sections -Wl,-Map=build/fw.map
TSRC     := src/target/startup.c src/target/main_target.c $(CTRL) $(SIM)

# Real hardware build: reads TIM3 encoder + ADC1 current sense, drives TIM1 PWM
target: build
	$(ARM)gcc $(TFLAGS) -DSIM_LOOPBACK=0 $(TSRC) $(LDFLAGS) -o build/bldc_hw.elf
	$(ARM)size build/bldc_hw.elf

# Simulation build for Renode/QEMU: plant model runs inside the firmware, telemetry on USART2
target-sim: build
	$(ARM)gcc $(TFLAGS) -DSIM_LOOPBACK=1 $(TSRC) $(LDFLAGS) -o build/bldc_sim.elf
	$(ARM)size build/bldc_sim.elf

clean:
	rm -rf build

# Run the simulation firmware in QEMU (USART2 = 2nd serial port on netduinoplus2); needs qemu-system-arm
qemu: target-sim
	timeout 15 qemu-system-arm -M netduinoplus2 -kernel build/bldc_sim.elf -nographic \
	  -serial null -serial stdio -monitor none | tr -d '\r' | grep -v DONE > results/qemu_telemetry.csv
	python3 scripts/compare_fw_sim.py
