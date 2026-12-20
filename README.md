# BLDC speed control with PID on STM32F407 (simulation-based)

Bare-metal C firmware for an ARM Cortex-M4 (STM32F407 Discovery). A PID speed controller runs
in a 1 kHz timer interrupt and controls a **simulated** BLDC motor. The firmware is built with
Arm GCC and runs, unchanged, in the **Renode** emulator in closed loop with a motor model.
Its step response is compared with a reference model (Simulink script + Python equivalent).
It also has over-current protection, a watchdog, and control-loop profiling.

## What this project is (plain words)

Think of a car's cruise control. You say "go 2000 rpm". The controller looks at the real speed,
sees the gap (the error) and changes the throttle (the PWM duty) a little every millisecond until
the gap is zero. PID = three ways to react to the gap: **P** (how big is it now), **I** (how long
has it been there), **D** (how fast is it changing). There is no real motor here, so a
software motor model plays the part of the motor and the inverter.

## Block diagram

```
 set-point profile            1 kHz TIM2 interrupt (firmware, src/)
 0 -> 1000 -> 2000 rpm        +---------------------------------------------+
        |                     |  read speed, current --> over-current check |
        +-------------------> |        |                    |               |
                              |        v                    v (fault)       |
                              |    PID (pid.c) ---------> duty = 0, latched |
                              |        | duty 0..1                          |
                              +--------|------------------------------------+
                                       v
                          TIM1 PWM registers (CCR1/ARR)
  - - - - - - - - - - - - - - - - - - |- - - - - - - - - - - - - - - - - - - - - -
   Renode only                        v
                       plant.py: reads TIM1 registers -> duty -> motor equations
                       (L di/dt = V*duty - R*i - Ke*w ;  J dw/dt = Kt*i - B*w)
                                       |
                 speed (0.1 rpm units) + current (12-bit ADC counts)
                                       +--------> back to the firmware
 Watchdog (IWDG): main loop kicks it only while the 1 kHz interrupt is alive.
```

## What is simulated vs what is real

| Real (runs as on the chip) | Simulated / replaced |
|---|---|
| The firmware binary (Arm GCC, Cortex-M4F, hard float) | The motor + inverter (`renode/plant.py`, an *averaged DC-equivalent* model) |
| Register-level code: clock/PLL, TIM2 tick + interrupt, TIM1 PWM, USART2, IWDG, DWT | Speed and current: read from the plant at `0x50070000` instead of Hall/encoder/ADC |
| PID, anti-windup, over-current latch, watchdog logic | Renode's timing: one instruction is one cycle (no pipeline model) |

`src/adc.c` is the real ADC1 driver (the hardware-path equivalent of the plant current register).
It is compiled (`make adc-check`) but **never executed**, because Renode has no ADC model for this chip.

## Tools to install

Tested here on Ubuntu 24.04 with: Arm GNU toolchain 13.2.1 (`arm-none-eabi-gcc`), GNU make 4.3,
gcc 13 (host test), Python 3 with numpy and matplotlib, Renode 1.17.1.

**Linux (Debian/Ubuntu)**
```
sudo apt install gcc-arm-none-eabi binutils-arm-none-eabi make gcc python3 python3-numpy python3-matplotlib
# Renode: download "renode-1.17.1.linux-portable.tar.gz" from https://github.com/renode/renode/releases
tar xzf renode-1.17.1.linux-portable.tar.gz ; export PATH=$PWD/renode_1.17.1-portable:$PATH
```
**Windows**
```
winget install Arm.GnuArmEmbeddedToolchain      (or download "Arm GNU Toolchain 13.2.Rel1", arm-none-eabi)
winget install MSYS2.MSYS2   then in the MSYS2 shell:  pacman -S make mingw-w64-ucrt-x86_64-gcc
winget install Python.Python.3.12 ; pip install numpy matplotlib
Renode: install the Windows .msi from https://github.com/renode/renode/releases (version 1.17.1)
```
(Windows commands are the usual ones but were **not tested** here. Use the MSYS2 shell for `make`.)
MATLAB/Simulink is optional (only to run `simulink/build_model.m`).

## How to build

```
make          # builds build/bldc.elf (+ .bin, .map) and prints the size
make clean
make adc-check   # also compiles the hardware-ADC variant
```
Result of the last build: `text 2708, data 0, bss 104` bytes (about 2.7 KB of flash), zero
errors, zero warnings with `-Wall -Wextra`.

## How to run the host test (no Renode needed)

```
make test            # or: cd host_test && make run
```
It compiles the **same** `pid.c`, `control.c`, `fault.c` with the PC's gcc, connects them to a C
motor model, checks overshoot/settling/over-current logic, and writes `results/host_*.csv`.
Exit code 0 means all checks passed.

## How to run in Renode

Run from the **project root** (Renode needs a built firmware, so run `make` first):
```
renode --disable-xwt --console renode/bldc.resc       # nominal run, 2.1 s of simulated time
renode --disable-xwt --console renode/stall.resc      # over-current demo (stall, latch, button reset)
make wdg-demo-build
renode --disable-xwt --console renode/watchdog.resc   # watchdog demo
python3 analysis/compare.py                           # metrics + results/compare.png, fault_demo.png
```
(`make renode`, `make renode-stall`, `make renode-wdg` do the same if `renode` is on your PATH.)
Each run takes about a minute of real time. On the first run Renode downloads a register
description file (SVD) from the internet; offline it prints an error and carries on (about 15 s
slower, harmless). Output goes to `results/`: `renode_raw_*.csv` (plant log), `renode_uart_*.log`
(what the firmware printed), `renode_profile.txt`.

**Watchdog demo:** the variant built by `make wdg-demo-build` adds `-DDEMO_WDG_HANG_MS=1000`.
After 1000 ticks the main loop stops calling `watchdog_kick()` (in `src/main.c`, search for
`DEMO_WDG_HANG_MS`). In the UART log you see `DEMO: main loop hung`, then a second `BOOT`: the
IWDG reset the chip after its time-out (configured as 100 ms; I did not measure the exact delay in Renode). To try it by hand, delete the `watchdog_kick()` call in
`main()`, rebuild, and watch for the repeated `BOOT` lines.

## Results

All numbers below come from runs done while building this project (files in `results/`).
Set-point steps: 0 to 1000 rpm at 0.1 s, 1000 to 2000 rpm at 1.0 s. PID: Kp 0.0006, Ki 0.0075, Kd 2e-6.

| Quantity (each step) | Reference model* | Renode (real firmware) | Host test (same C code) |
|---|---|---|---|
| Rise time 10-90 % | 0.069 s | 0.069 s | 0.069 s |
| Overshoot | 1.76 % | 1.76 % | 1.76 % |
| Settling time (2 % band) | 0.104 s | 0.104 s | 0.104 s |
| Peak current (limit 15 A) | 11.00 A | 11.00 A | 11.00 A |

Targets were overshoot < 10 % and settling < about 0.3 s: **met**.
Renode minus reference: max 0.06 rpm, RMS 0.027 rpm in speed; max 0.017 A in current.

\* **The reference CSV (`simulink/simulink_ref.csv`) was produced by the Python equivalent
(`simulink/ref_sim.py`), not by Simulink.** MATLAB was not available. `build_model.m` is written
but has **never been run**. If you run it, it overwrites the CSV with real Simulink output.

![comparison](results/compare.png)

Over-current demo (Renode): stall at 1.500 s, latched at 1.502 s (18.2 A against 15 A limit),
duty forced to 0, fault stays latched when the stall ends at 1.8 s, user-button press at 2.0 s
clears it and the profile restarts.

![fault](results/fault_demo.png)

**Profiling** (`results/renode_profile.txt`, Renode hooks counting instructions): the control
interrupt executes about **201 instructions** (min 200, max 203, 2099 calls), of which 15 are the
timing code itself. Taking 1 instruction = 1 cycle: 201 / 168 000 cycles per ms = **about 0.12 %
CPU load**. This is a **simulated estimate**, not a real cycle count (see Limitations).
The in-firmware DWT counter also works in Renode, but it only reports 168 cycles (= 1 us of
virtual time) because Renode's DWT follows virtual time in 1 us steps, so I do not use it for the numbers.

## Motor parameters (identical in Simulink script, Python, C host model, plant.py)

DC-equivalent of the BLDC (line-to-line values, averaged inverter):
`Vdc 24 V, R 1.2 ohm, L 1.0 mH, Ke 0.05 V*s/rad, Kt 0.05 N*m/A, J 2.0e-4 kg*m^2, B 1.0e-4 N*m*s/rad`.
`python3 tools/check_params.py` checks that every copy of these numbers agrees.

## Project structure

```
src/        main.c (ISR + main loop)  pid.c/h  control.c/h  fault.c/h  config.h (all numbers)
            clock.c  timer.c  pwm.c  adc.c  uart.c  watchdog.c  profile.c  sensors.c
            sim_plant.h (plant registers)  sensor_scale.h  startup.c  linker.ld
host_test/  test_pid.c + motor_model.c/h: PC test using the firmware's own pid/control/fault code
renode/     common.resc bldc.resc stall.resc watchdog.resc profile.resc
            stm32f407_bldc.repl (platform additions)  plant.py (motor model peripheral)
simulink/   build_model.m (untested)  ref_sim.py  tune_pid.py  make_ref_csv.py  simulink_ref.csv
analysis/   compare.py        tools/  check_params.py        third_party/cmsis/  vendored headers
results/    compare.png fault_demo.png metrics.txt renode_profile.txt and the CSV / log files
docs/       INTERVIEW_GUIDE.md
```
Added beyond the minimum list: `uart.c` (status prints), `control.c` (testable logic), `sensors.c`.

## Limitations (honest)

- **Averaged DC-equivalent motor**, not a three-phase switching BLDC model: no commutation, Hall
  sensors, dead time, PWM ripple or cogging. The firmware drives one PWM channel (TIM1 CH1).
- **Renode agrees with the reference because both use the same equations.** That checks that the
  firmware and plant code are correct; it does not prove the model matches a real motor.
- Speed and current come from the plant. The ADC driver is compile-checked only. Speed on real
  hardware would need Hall/encoder code that does not exist here.
- **Timing is estimated.** Renode has no pipeline, flash-wait-state or FPU-latency model, so cycles
  = instructions. A real Cortex-M4 will need more cycles per instruction (loads, float divide). Not measured on hardware.
- Renode quirks that I worked around: its TIM2 ticks at 0.999 ms unless its input clock is set to
  83.916 MHz (done in the `.repl`); its TIM1 does not keep the MOE bit (plant ignores MOE); its RCC does not set the
  watchdog-reset flag, so the "reset cause: WATCHDOG" text never shows in simulation (the second `BOOT` does).
- The plant sits at `0x50070000`, not `0x50000000`: that address is the USB OTG FS block on the real chip.
- Over-current is checked once per millisecond. A real drive also needs a hardware comparator or the TIM1 break input.
- IWDG uses the 32 kHz RC oscillator, which varies a lot (roughly 17-47 kHz), so the "100 ms" time-out is only approximate.
- PID gains came from a grid search on the Python model (`tune_pid.py`), not from Simulink's tuner.
  The D term helps very little here (Kd is tiny).
- The Windows install commands and `build_model.m` were not run.

## Possible next steps

Three-phase model with six-step commutation and Hall inputs; run the ADC path with DMA triggered
by the PWM timer; hardware over-current via comparator + TIM1 BKIN; run on a real Discovery board and
measure the loop with DWT; add a current loop inside the speed loop (cascaded control); tune with real Simulink.
