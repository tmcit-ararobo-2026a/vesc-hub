# VESC Hub

[English](./README.md) | [日本語](./README_jp.md)

Firmware that runs on the [esc-control-hub](https://github.com/tmcit-ararobo-2026a/esc-control-hub) board and controls a VESC to drive a throwing mechanism (belt-driven linear mechanism) based on commands received over gn10-can.

## Table of Contents

1. [Overview](#1-overview)
2. [Documentation](#2-documentation)
3. [Contributing](#3-contributing)
4. [Build and Usage](#4-build-and-usage)
5. [System Architecture](#5-system-architecture)
6. [License](#6-license)

## 1. Overview

The firmware receives commands from gn10-mainboard, tracks the position with an encoder and a Hall sensor, and sends the target ERPM to the VESC.

## 2. Documentation

| Document | Description |
| --- | --- |
| [CONTRIBUTING.md](./CONTRIBUTING.md) | Development workflow, commit conventions, and coding rules |
| [docs/coding-rules.md](./docs/coding-rules.md) | Coding rules |
| [docs/uml/](./docs/uml/) | PlantUML source files and diagrams |
| [motor_xml/](./motor_xml/) | VESC app and motor settings |

## 3. Contributing

See [CONTRIBUTING.md](./CONTRIBUTING.md) for the development workflow, commit conventions, and pull request rules.

- **Branch naming**: `feat/<issue-number>-<summary>` / `fix/<issue-number>-<summary>`
- **Commit messages**: `feat`, `fix`, `refactor`, `docs`, `chore`
- **Merge criteria**: At least one approving review and a passing CI run

## 4. Build and Usage

### 4.1 Requirements

- CMake 3.22 or later
- Ninja
- ARM GNU Toolchain (`arm-none-eabi-gcc` 10.3 or later)
- STM32CubeProgrammer (`STM32_Programmer_CLI`)

### 4.2 Building

```bash
# Clone with submodules
git clone --recursive https://github.com/tmcit-ararobo-2026a/vesc-hub.git
cd vesc-hub

# Debug build
cmake --preset Debug
cmake --build --preset Debug

# Release build
cmake --preset Release
cmake --build --preset Release
```

### 4.3 Flashing

Press the BOOT pin on the board, then press the NRST pin.<br>
Next, connect the USB cable and flash the firmware using one of the methods below.<br>
**Note:** Flashing and debugging with an ST-Link are not supported.

- **VSCode**: Run `Tasks: Run Task` -> `Flash Firmware (ST-Link)` (this task flashes over USB despite its name)
- **CLI**:

  ```bash
  STM32_Programmer_CLI -c port=USB1 -w build/Release/esc-control-hub.elf -v
  ```

When flashing is complete, press the NRST pin again.

### 4.4 Hardware Setup and Behavior

1. **VESC settings**: Load the settings in `motor_xml/` with VESC Tool. The CAN ID must match `VESC_ID` in `app.cpp` (currently 45).
2. **Connectors**:
   - `FDCAN1`: Control CAN FD bus (gn10-can protocol)
   - `FDCAN2`: CAN bus to the VESC
   - `TIM3 (ENC3)`: Incremental encoder (4000 counts per revolution)
   - `PA4 (ADC)`: Hall sensor for zero-point detection
3. **LED indicators**:
   - `LED1`: On during zero-point detection
   - `LED2`: On while moving to the initial position
   - `LED3`: On while waiting to fire (Ready)
   - `LED4`: Heartbeat (toggles every 500 ms)

## 5. System Architecture

### 5.1 Overview

![System architecture](./docs/uml/launcher_system_architecture_en.png)

PlantUML source: [launcher_system_architecture.pu](./docs/uml/launcher_system_architecture_en.pu)

For the schematic and PCB layout, see [esc-control-hub](https://github.com/tmcit-ararobo-2026a/esc-control-hub).

### 5.2 Operation Flow

1. On receiving the init command, the motor rotates until the Hall sensor detects the magnet (zero-point detection).
2. It stops at the initial position, 5.8 revolutions from the zero point, and waits to fire.
3. On receiving the fire command, it accelerates to the target ERPM.
4. Once it passes the threshold, it reports the speed to the mainboard and returns to the next initial position.

The encoder is updated at 1 kHz, and commands are sent to the VESC at 100 Hz.

### 5.3 State Transition Diagram

![State transition diagram](./docs/uml/launcher_operation_state_en.png)

PlantUML source: [launcher_operation_state.pu](./docs/uml/launcher_operation_state_en.pu)

## 6. License

This repository is released under the [MIT License](./LICENSE).
