# BLDC Speed-Control Firmware (STM32 Cortex-M4, simulation-based)

Bare-metal C firmware that regulates the speed of a brushless DC motor with a PID loop, with over-current
and stall protection and a hardware watchdog. The control code is hardware-independent, so the **same code**
runs in three places: on the PC against a motor model (software-in-the-loop), on an emulated Cortex-M4 (QEMU),
and, with the hardware build, on an STM32F407 board.

## What is verified

| Check | How | Status |
|---|---|---|
| Control logic (PID, anti-windup, ramp, over-current, stall, restart) | `make test` (16 checks) | all pass |
| Closed-loop behaviour vs a motor model | `make sim` (software-in-the-loop) | see results below |
| Firmware runs on a Cortex-M4 and matches the host simulation | `make qemu` (QEMU `netduinoplus2`) | tracks the host simulation within a few tens of rpm (timing skew varies per run) |
| Hardware build (real PWM, encoder, ADC) | `make target` compiles | **compiled only, not run on a board** |
| Renode script | `renode/bldc_sim.resc` | **untested** |

## Structure

```
src/control/   pid.c, motor_ctrl.c   portable control core (no hardware access)
src/sim/       bldc_model.c          motor model;  sim_main.c  software-in-the-loop runner
src/target/    startup.c, main_target.c, stm32f407.ld   register-level STM32F407 firmware
tests/         test_main.c           unit and closed-loop tests
scripts/       plot_sim.py, compare_fw_sim.py
results/       reference output (regenerate on your machine)
renode/        bldc_sim.resc
```

## Design

- **Control loop:** 1 kHz, run inside the SysTick interrupt. Speed PID outputs PWM duty (0 to 1).
  Gains `Kp = 0.002 duty/rpm`, `Ki = 0.025 duty/(rpm·s)`.
- **PID:** clamped output, conditional-integration anti-windup, filtered derivative on the measurement.
- **Reference ramp:** 6000 rpm/s, which limits starting current.
- **Protection:** over-current trip (8 A, debounced over 3 samples, latched), stall detection
  (duty above 0.9 with speed below 50 rpm for 0.5 s), independent watchdog (about 250 ms).
  The watchdog is only kicked while the control tick is running.
- **Drivers (register level, no HAL):** TIM1 CH1 PWM at 20 kHz, TIM3 quadrature encoder, ADC1 current sense,
  USART2 telemetry at 115200 baud, SysTick, IWDG, DWT cycle counter (ISR timing).
- **Motor model:** average-value (DC-equivalent) model,
  `L di/dt = D·Vbus − R·i − Ke·ω` and `J dω/dt = Kt·i − B·ω − T_load`.

## Build and run

```bash
make test            # unit and closed-loop tests (gcc only)
make sim             # software-in-the-loop run -> results/nominal.csv, results/stall.csv
make plot            # figures (needs python3 + matplotlib)
make target-sim      # firmware for emulators (motor model runs inside the firmware)
make qemu            # run it in QEMU, log USART2 -> results/qemu_telemetry.csv, compare with host sim
make target          # hardware firmware (needs arm-none-eabi-gcc)
```

Tools: `gcc`, `make`, `arm-none-eabi-gcc`, `qemu-system-arm`, Python 3 with `matplotlib`.

## Results (reference run)

Scenario: start at 0.1 s with a 1500 rpm target, 0.1 N·m load at 1.0 s, speed change to 3000 rpm at 2.0 s.

| Metric | Value |
|---|---|
| Overshoot (1500 rpm step) | 0 % |
| 2 % settling time | 0.254 s (limited by the 6000 rpm/s reference ramp) |
| Steady-state error | below 0.1 rpm |
| Speed droop on 0.1 N·m load step | 29.8 rpm, recovered by the integral term |
| Peak current, nominal run | 3.9 A |
| Locked rotor | latches over-current fault, duty forced to 0 |

## Limitations

- The motor model is DC-equivalent: no phase currents, back-EMF waveforms or six-step commutation.
  Extending it with a hall-sensor commutation table and a three-phase bridge is the natural next step.
- Peak current in the locked-rotor test reaches about 27 A before the 3 ms debounce trips. A real drive needs
  a hardware comparator or cycle-by-cycle current limit.
- The hardware build (`SIM_LOOPBACK=0`) has not been run on a board. Sensor constants
  (`ENC_CPR`, `ADC_SENSE_V_A`, `ADC_SENSE_ZERO`) and pin choices must be checked against your hardware.
- QEMU does not model the DWT cycle counter, so the logged ISR cycle count is 0 there. Measure ISR time on real hardware.
- Soft integer printing is used for telemetry, so no libc is needed; no bootloader or flashing script is included.
