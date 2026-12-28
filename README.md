# AVR-Based Automatic Washing Machine Simulator

A small embedded-C project that models the control sequence of an automatic washing machine using an **ATmega32 microcontroller**. The project includes a CodeVisionAVR-style C source file and a Proteus project file for circuit simulation.

> **Project status:** Educational prototype. The source currently needs compiler and simulation validation before it can be described as a working, verified implementation. See [Known limitations](#known-limitations).

## Project overview

The firmware is intended to run a basic wash cycle after a user presses a start button:

1. Fill water
2. Wash
3. Rinse
4. Dry
5. Display completion

The current source uses delay-based steps and writes status messages to a character LCD.

## Hardware and tools

| Item | Details |
|---|---|
| Microcontroller | ATmega32 |
| Language | C (CodeVisionAVR-style source) |
| Simulation | Proteus project included |
| Display | Character LCD via the CodeVisionAVR `alcd.h` library |
| Input | Start button, read from PB0 (active-low in the source) |
| Actuator / motor signals | Port D pins, as currently defined in the source |

The Proteus project is included as `washmachine Project.pdsprj`. The exact component wiring and LCD pin mapping should be confirmed in Proteus before using the pin summary below as a wiring guide.

## Pin assignments in the source

These are the assignments declared in `lebas.c`; they are **not independently verified against the Proteus schematic**.

| Signal | ATmega32 pin / port bit |
|---|---|
| Start button | PB0 (active-low check) |
| Water fill output | PD0 |
| Wash output | PD1 |
| Rinse output | PD2 |
| Dry output | PD3 |
| Motor 1 direction | PD4, PD5 |
| Motor 2 direction | PD6, PD7 |
| PWM output declared | PB3 / Timer0 OC0 |

## Source layout

```text
.
├── lebas.c
├── lebas.hex
├── washmachine Project.pdsprj
├── docs/
│   └── implementation-notes.md
├── .gitignore
├── LICENSE
└── README.md
```

## Build and simulation

The source includes CodeVisionAVR-specific headers (`io.h`, `delay.h`, and `alcd.h`). It is therefore not currently a drop-in AVR-GCC / PlatformIO project.

To validate it:

1. Open the Proteus project in a compatible Proteus version.
2. Confirm the ATmega32 clock, LCD wiring, motor-driver connections, actuator models, and start-button polarity.
3. Open `lebas.c` in the matching CodeVisionAVR environment and resolve the compile issues listed below.
4. Build the firmware and load the resulting HEX into the ATmega32 model in Proteus.
5. Test the complete sequence and verify every output and LCD message.

No successful compiler build or end-to-end Proteus simulation is claimed at this stage.

## HEX file and Proteus firmware path

The repository contains a `lebas.hex` file, but its build provenance and correspondence to the current `lebas.c` source have not been verified. Do not treat it as a confirmed build of the checked-in source.

The Proteus project currently references a separate relative HEX path: `..\\Projects\\Debug\\Exe\\lebas.hex`. This path may not resolve to the repository-root `lebas.hex` when the project is opened on another computer. After building the firmware with the selected toolchain, update the ATmega32 program-file setting in Proteus to point to the newly generated HEX file, then verify the simulation.

## Known limitations

- The checked-in C source contains syntax errors in the `Motor_control` and `PWM_set_speed` function declarations.
- The second motor's PWM speed assignment is not implemented.
- The PWM setup configures Timer0 / OC0, while a second PWM pin is declared but not configured as a second PWM channel.
- Port direction and timer pin configuration need to be checked against the actual schematic and the ATmega32 datasheet.
- The code uses blocking delays, so it cannot respond to inputs during a cycle step.
- There is no documented fault handling for conditions such as a missing water-level signal, motor fault, or emergency stop. This is a learning simulator, not a design for controlling a real household appliance.

See [implementation notes](docs/implementation-notes.md) for the code review details.

## License

The MIT License applies to the original source code and documentation in this repository. The Proteus project file and any third-party models or libraries retain their respective rights; their licensing has not been independently verified.
