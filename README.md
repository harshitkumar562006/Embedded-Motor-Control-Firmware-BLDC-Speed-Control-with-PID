# BLDC Motor Speed Control with PID

A PID controller, written in C for an STM32F407 chip, keeps a motor spinning at a target speed.
There is no physical motor: a software motor model is connected to the firmware, and everything
runs on a PC inside the Renode emulator.

## The idea in simple words

Think of cruise control in a car. You set "2000 rpm". The controller checks the real speed,
sees how far off it is, and adjusts the power a little, 1000 times every second, until the speed matches.

PID means three ways of reacting to the gap between target and real speed:
- **P**: how big is the gap right now
- **I**: how long has the gap been there
- **D**: how fast is the gap changing

## How it works

```
 target speed  -->  [ PID controller ]  -->  PWM power level (duty)  -->  [ motor model ]
   (rpm)               (C firmware)                                          (software)
                            ^                                                    |
                            +------------ measured speed and current <-----------+
```

Every 1 millisecond, a timer interrupt on the chip does this:
1. Read the motor speed and current.
2. If the current is too high, switch the motor off (safety).
3. Otherwise calculate the new power level with the PID.
4. Write it to the PWM output.

## What was done

- **Motor model:** the motor is described by two equations (electrical and mechanical) using
  voltage, resistance, inductance, back-EMF, torque constant, inertia and friction.
  The same numbers are used everywhere in the project.
- **PID tuning:** the PID gains were found by trying many combinations on a simulation of the loop
  and picking the fastest one with small overshoot.
- **Firmware (C, built with Arm GCC):** PID controller, 1 kHz timer interrupt, PWM output,
  clock setup, serial (UART) messages, watchdog, and an ADC driver. It uses only the register
  definitions from CMSIS, with no HAL library.
- **PC test:** the same PID code was compiled on the PC and tested against a C motor model.
- **Emulator run:** the real firmware ran in Renode on an emulated STM32F407 Discovery board,
  connected to the motor model (`renode/plant.py`).
- **Comparison:** the emulator's speed curve was compared with a reference simulation of the same
  motor and controller (written in Python; a MATLAB/Simulink script of the same model is also included).
- **Over-current protection:** if the current goes above 15 A, the fault is latched and the power
  is set to 0. It stays off until the user button is pressed.
- **Watchdog:** a hardware watchdog resets the chip if the program stops running normally.
- **Timing:** the time taken by the control step was measured.

## Results

Target speed: 0 rpm, then 1000 rpm at 0.1 s, then 2000 rpm at 1.0 s.
PID gains: Kp = 0.0006, Ki = 0.0075, Kd = 2e-6.

| Measurement (each step) | Reference simulation | Renode (real firmware) |
|---|---|---|
| Rise time (10% to 90%) | 0.069 s | 0.069 s |
| Overshoot | 1.76 % | 1.76 % |
| Settling time (within 2%) | 0.104 s | 0.104 s |
| Peak current (limit 15 A) | 11.0 A | 11.0 A |

Goals were overshoot under 10% and settling under 0.3 s, and both were met.
The two speed curves differ by at most 0.06 rpm.

![comparison](results/compare.png)

**Safety demo:** the motor is blocked at 1.5 s. The current rises to 18.2 A, the fault is latched
within 2 ms, and the power goes to 0. It stays off even after the blockage is removed, and
restarts only after the button is pressed at 2.0 s.

![fault](results/fault_demo.png)

**Watchdog demo:** a special build freezes the main loop after 1 second. The watchdog resets the
chip, and the start-up message appears a second time.

**Timing:** one control step takes about 200 instructions. If one instruction takes one clock
cycle, that is about 0.12% of the 1 ms available. This is an estimate from the emulator.

## Motor values used

Voltage 24 V, resistance 1.2 ohm, inductance 1 mH, back-EMF constant 0.05 V·s/rad,
torque constant 0.05 N·m/A, inertia 2e-4 kg·m², friction 1e-4 N·m·s/rad.

## How to run it

Tools: Arm GNU toolchain (`arm-none-eabi-gcc`), make, gcc, Python 3 with numpy and matplotlib,
and Renode 1.17.1. Run all commands from the main project folder.

```
make test                 # test the PID on the PC
make                      # build the firmware for the STM32
renode --disable-xwt --console renode/bldc.resc     # run the firmware with the motor model
renode --disable-xwt --console renode/stall.resc    # over-current demo
make wdg-demo-build
renode --disable-xwt --console renode/watchdog.resc # watchdog demo
python3 analysis/compare.py                         # make the comparison plots
```

Results are saved in the `results/` folder.

## Tools used

| Tool | Used for |
|---|---|
| Arm GCC | Compiling the C firmware for the STM32 |
| make | Running the
