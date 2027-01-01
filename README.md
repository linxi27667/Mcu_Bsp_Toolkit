# Mcu_Bsp_Toolkit v2.2.0

[![Version](https://img.shields.io/badge/Version-2.2.0-2E8B57.svg)](#) [![Language](https://img.shields.io/badge/Language-Pure_C11-00599C.svg)](#) [![Architecture](https://img.shields.io/badge/Architecture-BSP--APP--TASK_3--Layer-0A66C2.svg)](#) [![MCU](https://img.shields.io/badge/MCU-STM32_%7C_MSPM0G3507_%7C_FreeRTOS-2E8B57.svg)](#) [![Host Tests](https://img.shields.io/badge/Host_C11_Tests-12_Suites_%7C_26_Modules-2E8B57.svg)](#hygiene--host-c11-verification) [![License](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

Pure-C embedded **3-layer decoupling (`BSP-APP-TASK`)** driver toolkit for **STM32** and **TI MSPM0G3507**, designed so hardware-independent `bsp_xxx` drivers and `ALG` logic remain unchanged across bare-metal `while(1)` loops and FreeRTOS tasks.

> **Host RTT / Debug Viewer Promoted:** The Python host RTT/SVD/SWO/RTOS/Web tool previously incubated here has graduated into its own dedicated repository: **[Pyqt_Rtt_Viewer v2.0.0](https://github.com/linxi27667/Pyqt_Rtt_Viewer)**.

## Core Architecture: `BSP-APP-TASK` 3-Layer Decoupling

```mermaid
flowchart TB
  subgraph Sched["Scheduler Layer (调度层)"]
    BM["Bare-Metal: main.c while(1) + SysTick flags"]
    RT["FreeRTOS: Tasks/ wrappers + Queues / Mutex"]
  end

  subgraph Logic["Logic & Algorithm Layer (逻辑层 · ALG/)"]
    L1["Pure C: PID / Kalman / Competition state machines"]
  end

  subgraph Drv["Driver Layer (驱动层)"]
    BSP["bsp_xxx (.c/.h): Hardware-agnostic object structs & function pointers"]
    APP["app_xxx (.c/.h): Single hardware-binding zone (HAL / TI DriverLib)"]
  end

  BM --> L1
  RT --> L1
  L1 --> BSP
  BSP --> APP
  APP --> HW["MCU Peripherals (STM32 HAL / MSPM0 DriverLib)"]
```

- **Swap MCU (`STM32` ↔ `MSPM0G3507`)**: Update only `app_xxx` hardware bindings; `bsp_xxx` and `ALG/` remain untouched.
- **Swap Scheduler (Bare-metal ↔ FreeRTOS)**: Reuse `bsp_xxx`, `app_xxx`, and `ALG/` unchanged; replace only `main.c` polling or `Tasks/`.
- **Fault Isolation**: Algorithm errors → `ALG/` | Missing signals → `bsp_xxx`/`app_xxx` | Deadlocks/starvation → Scheduler/`Tasks/`.

See [`docs/architecture.md`](docs/architecture.md) for full rules and naming conventions.

## Platform & Module Alignment Matrix

| Module | STM32 (`stm32/`) | TI MSPM0G3507 (`mspm0g3507/`) | Notes |
|---|---|---|---|
| **Algorithms** | `ALG/` (`alg_pid`, `alg_kalman`, `alg_competition`) | `ALG/` (`alg_pid`, `alg_kalman`, `alg_competition`) | Pure C, zero HAL dependencies |
| **LED** | `LED/` (`bsp_led`) | `LED/` (`bsp_led`, `app_led`) | Indicator control |
| **Keys / Buttons** | `按键/` (`bsp_key`) | `按键/` (`bsp_key`) | Debounce & state scan |
| **UART** | `串口/` (`bsp_uart`, `app_uart`, `b_uart..*`) | `串口/` (`bsp_uart`, `app_uart`) | Bare-metal timeout & DMA/Queue |
| **SPI Bus** | `SPI总线/` (`bsp_spi`, `app_spi`) | `SPI总线/` (`bsp_spi`, `app_spi`) | Bus abstraction |
| **Software I2C** | `总线sw_i2c/` (`bsp_sw_i2c`, `app_sw_i2c`) | `总线sw_i2c/` (`bsp_sw_i2c`, `app_sw_i2c`) | Bit-banged I2C abstraction |
| **W25QXX Flash** | `W25QXX/` (`bsp_w25qxx`, `app_w25qxx`) | `W25QXX/` (`bsp_w25qxx`, `app_w25qxx`) | External SPI NOR flash |
| **MPU6050 IMU** | `mpu6050/` (`bsp_mpu6050`, `app_mpu6050`) | `mpu6050/` (`bsp_mpu6050`, `app_mpu6050`) | 6-axis IMU over SW I2C |
| **Stepper Motor** | `步进电机/` (`bsp_stepper`, `app_stepper`) | `步进电机/` (`bsp_stepper`, `app_stepper`) | Step/dir pulse control |
| **Servo** | `舵机/` (`bsp_servo`, `app_servo`) | `舵机/` (`bsp_servo`, `app_servo`) | PWM angle control |
| **Encoder Motor** | `霍尔电机/` (`bsp_encoder_motor`, `app_encoder_motor`) | `霍尔电机/` (`bsp_encoder_motor`, `app_encoder_motor`) | Hall encoder closed-loop |
| **RTT + EasyLogger** | `RTT EasyLog/` (`SEGGER_RTT`, `easylogger`, `LOG.h`) | — | Firmware ANSI-colored RTT logging |
| **FOC & 7-Seg SVPWM** | `common/` (`bsp_foc_math`) | `common/` (`bsp_foc_math`) | Portable pure-C11 Clarke/Park, circle limit & 7-segment SVPWM |
| **Industrial PID & Ramp** | `common/` (`bsp_pid_ctrl`) | `common/` (`bsp_pid_ctrl`) | Anti-windup, integral separation, LPF derivative, slew ramp & 0-latency E-Stop |
| **COBS + CRC16 TLV** | `common/` (`bsp_cobs_tlv`) | `common/` (`bsp_cobs_tlv`) | Zero-heap COBS framing, CRC16-CCITT/Modbus & streaming byte state machine |

## Repository Structure

```text
Mcu_Bsp_Toolkit/
├── common/              # Portable zero-heap industrial C11 modules (bsp_foc_math, bsp_pid_ctrl, bsp_cobs_tlv)
├── stm32/               # STM32 C drivers, ALG/, and RTT EasyLog firmware stack
├── mspm0g3507/          # TI MSPM0G3507 aligned C drivers and ALG/
├── docs/                # Architecture & embedded study docs
│   ├── architecture.md          # BSP-APP-TASK 3-layer separation guide
│   ├── lvgl-core-flow.md        # LVGL init, refresh loop & event notes
│   └── freertos-dual-core-notes.md # FreeRTOS dual-core Semaphore/Mutex notes
├── skills/              # Embedded architecture & CLI closed-loop debug agent skills
│   └── 嵌入式闭环调试/          # Lightweight Keil/ESP-IDF/J-Link CLI debug helpers (see agent-mcu-flow for full standalone platform)
├── tests/host_c/        # Pure-C11 host unit tests (unity_lite.h, virtual SPI flash & bit-level I2C MPU6050 emulators, CMakeLists.txt)
├── scripts/             # Cross-platform host C11 test runner (run_host_tests.py)
├── .github/             # Hygiene, UTF-8, header-guard, gcc syntax & host C11 behavioral CI
├── .gitattributes       # Linguist documentation markers for pure-C classification
├── LICENSE              # MIT License
└── README.md
```

## Hygiene & Host C11 Verification

All 26 hardware-independent `common/`, `ALG/`, and `bsp_*.c` modules across `common/`, `stm32/`, and `mspm0g3507/` are verified beyond syntax-only parsing with a **portable pure-C11 host behavioral unit test harness** (`tests/host_c/` + `scripts/run_host_tests.py`) featuring:

- **Portable Industrial Base (`common/bsp_foc_math`, `common/bsp_pid_ctrl`, `common/bsp_cobs_tlv`)**: Strict `-std=c11 -Wall -Wextra -Werror -Wpedantic` zero-heap verification covering Clarke/Park roundtrips, 7-segment SVPWM sector 1..6 continuity/symmetry/3-phase reconstruction, conditional anti-windup + integral separation + incomplete derivative + 0-latency E-Stop bypass, and COBS + CRC16-CCITT/Modbus streaming half-packet/sticky-frame/noise/bit-flip resilience.

- **Algorithms (`alg_pid`, `alg_kalman`, `alg_competition`)**: Position/incremental PID clamping & anti-windup, 1D/2D Kalman convergence, moving-average/lowpass/median/amplitude/complementary filters, and symmetric `Dead_Zone_Apply` regression testing.
- **State Machines & Peripherals (`bsp_key`, `bsp_led`, `bsp_uart`, `bsp_servo`, `bsp_stepper`, `bsp_encoder_motor`)**: Mocked HAL hooks verifying glitch rejection, short/double/long key events, 10ms UART timeout framing + 256B overflow guard, servo pulse clamping, stepper pulse counts, and H-bridge + encoder odometry.
- **Bus Protocol Emulators (`bsp_spi` + `bsp_w25qxx`, `bsp_sw_i2c` + `bsp_mpu6050`)**: Virtual W25Q128 NOR Flash emulator (JEDEC ID, write-enable latch, sector alignment, cross-page guard, 520B multi-page write/readback) and bit-level virtual I2C slave + MPU6050 emulator (real SDA/SCL START/STOP/ACK/Repeated-START + 14-byte IMU burst conversion).

```bash
# Run all 12 pure-C11 behavioral test suites (auto-detects gcc/clang/cc)
python scripts/run_host_tests.py -v

# Or build and run via CMake + CTest
cmake -S tests/host_c -B build_host_tests && cmake --build build_host_tests && ctest --test-dir build_host_tests --output-on-failure

# Full CI gate: UTF-8, leak scan, header guards, gcc -fsyntax-only, and all host C11 behavioral tests
python .github/scripts/check_hygiene.py
```

## Related Ecosystem Projects

- **[Pyqt_Rtt_Viewer v2.3.0](https://github.com/linxi27667/Pyqt_Rtt_Viewer)** — Multi-probe PyQt5 Desktop GUI, Web RTTView (WebUSB + Remote Agent), and zero-GUI Headless CLI (`rtt-viewer-cli`) built to pair with `stm32/RTT EasyLog`.
- **[agent-mcu-flow v0.8.0](https://github.com/linxi27667/agent-mcu-flow)** — Agentic MCU build, flash, ELF/stack regression diff, pin codegen, and RTT closed-loop debugging workflow.

## License

[MIT](LICENSE) — Copyright (c) 2026 Jeason Liu (linxi27667)
