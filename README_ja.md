# VESC Hub
[English](./README.md) | [日本語](./README_ja.md)

[esc-control-hub](https://github.com/tmcit-ararobo-2026a/esc-control-hub) の基板を用い、gn10-can からの指令で VESC を制御して投擲機構（ベルト直動機構）を動かすファームウェア。

## 目次

1. [概要](#1-概要)
2. [ドキュメント](#2-ドキュメント)
3. [コントリビューション](#3-コントリビューション)
4. [ビルド・使い方](#4-ビルド使い方)
5. [システム構成](#5-システム構成)
6. [ライセンス](#6-ライセンス)

## 1. 概要

本ファームウェアは gn10-mainboard から指令を受信し、エンコーダとホールセンサで位置を把握しながら、VESC に目標 ERPM を送信する。

## 2. ドキュメント

| ドキュメント | 説明 |
| --- | --- |
| [CONTRIBUTING.md](./CONTRIBUTING.md) | 開発フロー・コミット規約・コーディング規約 |
| [docs/coding-rules.md](./docs/coding-rules.md) | コーディング規約 |
| [docs/uml/](./docs/uml/) | PlantUML ソースファイルと状態遷移図 |
| [motor_xml/](./motor_xml/) | VESC のアプリ設定・モータ設定 |

## 3. コントリビューション

開発フロー、コミット規約、PR作成規則は [CONTRIBUTING.md](./CONTRIBUTING.md) を参照。

- **ブランチ命名**: `feat/<issue番号>-<概要>` / `fix/<issue番号>-<概要>`
- **コミットメッセージ**: `feat`, `fix`, `refactor`, `docs`, `chore`（体言止め）
- **マージ基準**: レビュー1名以上の承認およびCI通過

## 4. ビルド・使い方

### 4.1 必要環境

- CMake 3.22 以上
- Ninja
- ARM GNU Toolchain (`arm-none-eabi-gcc` 10.3 以上)
- STM32CubeProgrammer (`STM32_Programmer_CLI`)

### 4.2 ビルド手順

```bash
# サブモジュールを含めて取得
git clone --recursive https://github.com/tmcit-ararobo-2026a/vesc-hub.git
cd vesc-hub

# Debug ビルド
cmake --preset Debug
cmake --build --preset Debug

# Release ビルド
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

書き込みが終了したらもう一度NRSTpinを押して書き込み完了。

### 4.4 ハードウェア設定・動作仕様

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
![System architecture](./docs/uml/system_architecture.png)

PlantUML ソース: [launcher_system_architecture.pu](./docs/uml/launcher_system_architecture.pu)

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

PlantUML ソース: [launcher_operation_state.pu](./docs/uml/launcher_operation_state.pu)

## 6. ライセンス

本リポジトリは [MITライセンス](./LICENSE) のもとで公開されている。
