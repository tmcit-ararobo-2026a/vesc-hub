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

## 1. 概要

本ファームウェアは gn10-mainboard から指令を受信し、エンコーダとホールセンサで位置を把握しながら、VESC に目標 ERPM を送信する。

## 2. ドキュメント

| ドキュメント | 説明 |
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

### 4.3 書き込み

基板上にあるBOOTpinを押してから、NRSTpinを押す。<br>
そのあとUSBを接続し以下のコマンドをターミナルに打ち込む。<br>
※ST-Linkを用いての書き込むやデバッグをすることはできないので注意。<br> 

- **CLI**:

  ```bash
  STM32_Programmer_CLI -c port=USB -w build/Release/esc-control-hub.elf -v
  ```

When flashing is complete, press the NRST pin again.

### 4.4 Hardware Setup and Behavior

1. **VESC 設定**: `motor_xml/` の設定を VESC Tool で読み込む。CAN ID は `app.cpp` の `VESC_ID`（現在は 45）と一致させる。
2. **コネクタ接続**:
   - `FDCAN1`: 制御系 CAN FD バス（gn10-can プロトコル）
   - `FDCAN2`: VESC との CAN バス
   - `TIM3 (ENC3)`: インクリメンタルエンコーダ（1回転 4000 カウント）
   - `PA4 (ADC)`: 原点検出用ホールセンサ
3. **LED インジケータ表示**:
   - `LED1`: 原点検出中に点灯
   - `LED2`: 初期位置への移動中に点灯
   - `LED3`: 射出待ち（Ready）中に点灯
   - `LED4`: ハートビート（500ms 周期でトグル）

## 5. システム構成

### 5.1 全体構成


回路図と PCB は [esc-control-hub](https://github.com/tmcit-ararobo-2026a/esc-control-hub) を参照。

### 5.2 動作の流れ

1. 初期化指令を受信すると、ホールセンサが磁石を検出するまで回転する（原点検出）。
2. 原点から 5.8 回転した初期位置で停止し、射出待ちになる。
3. 射出指令の目標 ERPM まで加速する。
4. しきい値を超えると速度を mainboard に通知し、次の初期位置へ復帰する。

エンコーダの更新は 1kHz
VESC への指令送信は 100Hz で行う。

### 5.3 状態遷移図

![状態遷移図](./docs/uml/launcher_operation_state.png)

PlantUML source: [launcher_operation_state.pu](./docs/uml/launcher_operation_state.pu)

## 6. License

This repository is released under the [MIT License](./LICENSE).