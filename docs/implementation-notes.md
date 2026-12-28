# Implementation review notes

This document records what can be established from the checked-in source. It deliberately separates source-code observations from assumptions about the Proteus circuit.

## Current intended behavior

The main loop polls PB0. When the input is low, it calls the following functions in sequence:

- `fill_water()`: sets PD0, shows a filling message, waits 2 seconds, then clears PD0.
- `wash()`: sets PD1, runs motor 1 in one direction, requests speed 128, waits 5 seconds, then clears PD1 and changes motor direction.
- `rinse()`: sets PD2, shows a rinsing message, waits 3 seconds, then clears PD2.
- `dry()`: sets PD3, runs motor 2, requests speed 128, waits 4 seconds, then clears PD3 and changes motor direction.
- The main loop displays `Done!` for 2 seconds.

These are software delays and output toggles. They do not prove that the simulator models actual water level, valve feedback, drum speed, temperature, or safety interlocks.

## Issues to resolve before claiming a successful build

1. **Function declaration syntax:** `Motor_control(motor,,direction )` has a missing parameter type and an extra comma. `PWM_set_speed(uint8_t motor uint8_t speed)` is missing a comma between parameters.
2. **PWM channel mismatch:** Timer0 is configured for OC0. The source declares PB3 and PB4 as PWM pins, but the code only writes OCR0 and does not configure a second PWM channel for motor 2.
3. **Motor control is incomplete:** `PWM_set_speed` has an empty motor-2 branch.
4. **Port direction setup needs review:** `DDRD = 0xFF` makes every Port D pin an output, consistent with the currently declared PD0–PD7 signals but potentially conflicting with the actual LCD or schematic wiring. `DDRB = 0x00` makes Port B inputs while the PWM setup later sets selected DDRB bits as outputs. Confirm PB0 pull-up behavior and all alternate-function pins.
5. **Timer and motor-pin overlap:** ATmega32 alternate-function pins must be checked against the chosen motor-control pins before using hardware PWM.
6. **Toolchain dependency:** the includes and LCD calls are CodeVisionAVR-specific. A build command or CI job should only be added after the intended compiler/version and project configuration are confirmed.
7. **Blocking control flow:** long `delay_ms()` calls prevent the firmware from checking inputs or responding to faults during each stage.

## HEX artifact and simulator reference

- The repository-root `lebas.hex` is present, but its compiler version, source revision, and build provenance are unknown. Its presence alone does not establish that it was generated from the current `lebas.c`.
- The Proteus project references `..\\Projects\\Debug\\Exe\\lebas.hex`, which is distinct from the repository-root filename/path. The referenced file may be missing or resolve differently on another machine.
- Once a compiler/toolchain is selected, build a fresh HEX from the reviewed source, configure the ATmega32 model to load that exact output, and record the compiler/build result. Only then should the HEX be described as matching the source.

## Verification checklist

- [ ] Confirm the exact ATmega32 clock frequency in Proteus and the compiler project.
- [ ] Confirm the LCD model and its pin mapping.
- [ ] Confirm whether the motor driver accepts the direction and PWM signals on the declared pins.
- [ ] Decide which hardware PWM channel drives each motor; update pin definitions and timer setup accordingly.
- [ ] Fix compile errors using the selected CodeVisionAVR version.
- [ ] Build the firmware and record the compiler version and result.
- [ ] Load the generated HEX into Proteus and test each cycle stage.
- [ ] Capture a real Proteus screenshot or short simulation recording for the README.

## Scope and safety

This repository is an educational microcontroller simulation. It must not be used to control a real washing machine or mains-powered appliance. A real appliance requires suitable isolation, rated drivers, sensor feedback, fault handling, and independent safety interlocks.
