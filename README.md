# Mcu_Bsp_Toolkit v2.1.0

[![Version](https://img.shields.io/badge/Version-2.1.0-2E8B57.svg)](#) [![Language](https://img.shields.io/badge/Language-Pure_C-00599C.svg)](#) [![Architecture](https://img.shields.io/badge/Architecture-BSP--APP--TASK_3--Layer-0A66C2.svg)](#) [![MCU](https://img.shields.io/badge/MCU-STM32_%7C_MSPM0G3507_%7C_FreeRTOS-2E8B57.svg)](#) [![License](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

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

## Repository Structure

```text
Mcu_Bsp_Toolkit/
├── stm32/               # STM32 C drivers, ALG/, and RTT EasyLog firmware stack
├── mspm0g3507/          # TI MSPM0G3507 aligned C drivers and ALG/
├── docs/                # Architecture & embedded study docs
│   ├── architecture.md          # BSP-APP-TASK 3-layer separation guide
│   ├── lvgl-core-flow.md        # LVGL init, refresh loop & event notes
│   └── freertos-dual-core-notes.md # FreeRTOS dual-core Semaphore/Mutex notes
├── skills/              # Embedded architecture & CLI closed-loop debug agent skills
│   └── 嵌入式闭环调试/          # Lightweight Keil/ESP-IDF/J-Link CLI debug helpers (see agent-mcu-flow for full standalone platform)
├── .github/             # Hygiene, UTF-8, header-guard & gcc syntax CI
├── .gitattributes       # Linguist documentation markers for pure-C classification
├── LICENSE              # MIT License
└── README.md
```

## Hygiene & Verification

All hardware-independent `ALG/` and `bsp_*.c` modules compile cleanly under `gcc -fsyntax-only -Wall`, every `.h` header enforces `#ifndef`/`#pragma once` guards, and all source/doc files are UTF-8 (no BOM):

```bash
python .github/scripts/check_hygiene.py
```

## Related Ecosystem Projects

- **[Pyqt_Rtt_Viewer v2.0.0](https://github.com/linxi27667/Pyqt_Rtt_Viewer)** — Multi-probe PyQt5 Desktop GUI, Web RTTView (WebUSB + Remote Agent), and zero-GUI Headless CLI (`rtt-viewer-cli`) built to pair with `stm32/RTT EasyLog`.
- **[agent-mcu-flow](https://github.com/linxi27667/agent-mcu-flow)** — Agentic MCU build, flash, and RTT closed-loop debugging workflow.

## License

[MIT](LICENSE) — Copyright (c) 2026 Jeason Liu (linxi27667)
