# FreeRTOS Multi-Task IMU Data Acquisition System
![build](https://github.com/Siddhesh67/freertos-imu-stm32/actions/workflows/build.yml/badge.svg)
**Platform:** STM32 Nucleo F401RE | **RTOS:** FreeRTOS 10.3.1 | **Language:** C

A production-grade embedded firmware implementing a real-time multi-task sensor fusion system using FreeRTOS on the STM32F401RE microcontroller.

---

## Project Overview

This project demonstrates preemptive multitasking firmware with 4 concurrent FreeRTOS tasks, inter-task communication via queues, thread-safe resource sharing via mutexes, and real-time Kalman filter processing of IMU data. Acquisition is timer-triggered and DMA-driven, configured for 500 Hz.

---

## Hardware

| Component | Details |
|-----------|---------|
| MCU | STM32F401RE (ARM Cortex-M4, 84MHz) |
| Board | NUCLEO-F401RE |
| IMU Sensor | MPU6050 GY-521 (Accel + Gyro) |
| Interface | I2C1 (PB8=SCL, PB9=SDA) |
| UART | USART2 @ 115200 baud (PA2/PA3) |

---

## System Architecture

```
┌─────────────────────────────────────────────────────────┐
│  TIM3 (500 Hz configured) → I2C1 DMA → notify Task_IMU  │
├─────────────────────────────────────────────────────────┤
│                    FreeRTOS Scheduler                    │
├──────────────┬──────────────┬──────────────┬────────────┤
│  Task_IMU    │ Task_Kalman  │  Task_UART   │  Task_LED  │
│  Priority 4  │  Priority 3  │  Priority 2  │ Priority 1 │
│  DMA notify  │   Event      │   100ms      │   500ms    │
├──────────────┴──────────────┴──────────────┴────────────┤
│         xRawDataQueue          xAnglesQueue              │
│         (IMU → Kalman)         (Kalman → UART)          │
├─────────────────────────────────────────────────────────┤
│              xUARTMutex (thread-safe UART)               │
└─────────────────────────────────────────────────────────┘
```

---

## Tasks

### Task 1 — IMU Read (Priority 4, notification-driven)
- TIM3 paces acquisition. Its prescaler and auto-reload are configured for 500 Hz (2 ms), set by `ACQ_RATE_HZ` in `Core/Inc/acq_timebase.h`
- The TIM3 ISR starts a DMA read of the 14-byte MPU6050 burst over I2C, and the completion callback notifies this task
- Blocks on `ulTaskNotifyTake` until a transfer completes
- TIM3 and the PB0 debug pin are configured by direct register writes; the I2C DMA transfer uses the HAL
- Sends raw data to `xRawDataQueue` using `xQueueOverwrite`

### Task 2 — Kalman Filter (Priority 3, event-driven)
- Receives raw IMU data from queue
- Computes roll and pitch angles using a Kalman filter, with `DT` derived from `ACQ_RATE_HZ`
- Sends filtered angles to `xAnglesQueue`

### Task 3 — UART Print (Priority 2, 100ms period)
- Prints Roll/Pitch values every 100ms
- Every 1 second prints stack high-water marks and CPU usage per task
- Uses `xUARTMutex` for thread-safe UART access

### Task 4 — LED Blink (Priority 1, 500ms period)
- Toggles onboard LED as system heartbeat
- Refreshes IWDG watchdog every 500ms

---

## FreeRTOS Features Demonstrated

| Feature | Usage |
|---------|-------|
| Preemptive scheduling | 4 tasks with distinct priorities |
| `xQueueCreate` / `xQueueOverwrite` / `xQueueReceive` | IMU → Kalman → UART pipeline |
| `xSemaphoreCreateMutex` | Thread-safe UART access |
| `ulTaskNotifyTake` / `vTaskNotifyGiveFromISR` | DMA completion callback wakes the IMU task |
| `vTaskDelayUntil` | Fixed 100ms period for the UART task |
| `uxTaskGetStackHighWaterMark` | Per-task stack monitoring |
| `vTaskGetRunTimeStats` | Per-task CPU usage % |
| IWDG Watchdog | System reliability — resets MCU if LED task freezes |

---

## Serial Output

Connect at **115200 baud** to see live output. The sample below only illustrates the layout. It is not a verbatim capture: its values are unverified and should not be read as measurements, its spacing differs slightly from the firmware's, and it omits the FreeRTOS idle task from the CPU table.

```
FreeRTOS IMU System Started! (IWDG + CPU Stats Active)
Roll:  12.34 Pitch:  -5.67
Roll:  12.35 Pitch:  -5.66
...
--- Stack HWM (words) IMU:187 KF:312 UART:398 LED:112 ---
--- CPU Usage ---
IMU          4500        45%
Kalman       3200        32%
UART         1800        18%
LED           500         5%
-----------------
```

Once per second the UART task also prints an acquisition line, not shown in the sample: the acquisition rate computed from completed DMA transfers, and running counts of completed transfers, overruns (TIM3 fired while a transfer was still in progress) and I2C/DMA errors. These counters have not yet been read on hardware, so no example values are given.

---

## Project Structure

```
freertos_imu/
├── .github/
│   └── workflows/
│       └── build.yml              # CI: builds, cppcheck, unit tests
├── Core/
│   ├── Inc/
│   │   ├── main.h
│   │   ├── FreeRTOSConfig.h       # FreeRTOS configuration
│   │   ├── acq_timebase.h         # ACQ_RATE_HZ, TIM3 and PB0 settings
│   │   ├── imu_dma.h              # DMA acquisition interface
│   │   └── kalman.h               # Kalman filter interface and tuning
│   └── Src/
│       ├── main.c                 # HAL init, peripheral config
│       ├── freertos.c             # All 4 tasks + FreeRTOS init
│       ├── acq_timebase.c         # Register-level TIM3 and PB0 setup
│       ├── imu_dma.c              # TIM3 ISR, DMA read, completion callback
│       ├── kalman.c               # Kalman filter
│       └── stm32f4xx_hal_timebase_tim.c
├── Drivers/
│   ├── STM32F4xx_HAL_Driver/
│   └── CMSIS/
├── Middlewares/
│   └── Third_Party/FreeRTOS/
├── tests/
│   └── test_kalman.c              # Host unit tests for the Kalman filter
└── Makefile                       # Release, Debug and test builds
```

---

## Kalman Filter Module

The filter lives in `Core/Inc/kalman.h` and `Core/Src/kalman.c`. It estimates angle and gyro bias, takes `dt` as a parameter, and has no HAL, FreeRTOS or CMSIS dependencies, so it also compiles on a host machine.

The unit tests in `tests/test_kalman.c` check the filter against an independent reference implementation, and check convergence, gyro bias estimation, covariance symmetry and operation at a second sample rate.

These tests caught a real bug. The covariance update was done in place, so the bottom row of `P` was computed from top-row values that had already been overwritten, and `P` lost its symmetry. The effect on the angle output was negligible at the current tuning, so it was not visible there. The update now uses a snapshot of the pre-update values.

---

## Build and test

Building from the repo root needs `make` and `arm-none-eabi-gcc`, not STM32CubeIDE. The unit tests need only `make` and a host C compiler.

```bash
make            # Release build (-Os)
make clean      # needed when switching between Release and Debug
make DEBUG=1    # Debug build (-O0 -g3)
make test       # Kalman filter unit tests, run on the host
```

Build output goes to `build/`. The Release build uses 20,692 bytes of flash and 20,824 bytes of static RAM; exact figures vary with the toolchain version.

CI runs both builds, the unit tests and `cppcheck` on every push to `main` and on pull requests targeting it.

---

## Building & Flashing

### Requirements
- STM32CubeIDE 1.x or later
- STM32CubeProgrammer (for command-line flashing)

### Build
Open in STM32CubeIDE and press `Ctrl+B` (Windows/Linux) or `Cmd+B` (Mac).

### Flash via command line
```bash
STM32_Programmer_CLI -c port=SWD -w Debug/freertos_imu.elf -v -rst
```

---

## Key Design Decisions

**Why `xQueueOverwrite` instead of `xQueueSend`?**
The queue depth is 1 — we always want the latest sensor reading, not a backlog of old data. `xQueueOverwrite` replaces the existing item rather than blocking.

**Why was IWDG kicked from the lowest priority task?**
If any higher-priority task hangs and starves the LED task, the watchdog won't be refreshed and the MCU resets. This is a classic production embedded pattern.

**Why a hardware timer and DMA for the IMU instead of `vTaskDelayUntil`?**
TIM3 triggers each read, so the sample instant does not depend on when the scheduler runs the IMU task. DMA moves the bytes, leaving the CPU free during the transfer.

**Why `vTaskDelayUntil` instead of `vTaskDelay` in the UART task?**
`vTaskDelayUntil` schedules each wake-up relative to the previous one, so the 100ms print period does not drift with the time spent printing.

## Related Project

[MPU6050 Sensor Fusion — The predecessor to this project, implementing Kalman filter sensor fusion on bare-metal STM32 without an RTOS.
