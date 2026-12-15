# STM32 360° Sound Radar (Acoustic-Guided Camera Cueing System)

**Course:** CSE 331 — Microprocessor Interfacing & Embedded System (Group 4, North South University)  
**Target MCU:** STM32F103C6Tx / STM32F103C8T6 Blue Pill (ARM Cortex-M3 @ 72 MHz, configured for 32 KB Flash / 10 KB RAM in `STM32F103xx_FLASH.ld`)

---

## Overview

This embedded system continuously samples three **MAX4466** electret microphones arranged at the vertices of a **25 cm equilateral triangle** (`120°` apart), computes the **0°–359°** Time Difference of Arrival (TDOA) bearing using **waveform cross-correlation** and an **ARM Thumb-2 Assembly `atan2` lookup table**, and aims a **28BYJ-48 stepper motor** toward the sound source via the shortest rotational path.

### Key Features
- **3-Channel Synchronized Waveform Capture (`ADC1` + `TIM2`):**
  - Samples `PA0`, `PA1`, and `PA2` in a continuous `240`-sample pre-trigger ring buffer (`12 µs` per frame / `~83.3 kHz` per channel, keeping `64` samples before the trigger).
  - Measures and compensates for sequential single-ADC channel read skew (`g_ch_skew_us`).
- **Waveform Cross-Correlation (`xcorr_lag_us`):**
  - Evaluates cross-correlation across `±65` lags (`±780 µs`) with **parabolic sub-sample interpolation** and rejects uncorrelated noise or physically impossible spreads outside `20–780 µs`.
- **Fixed-Point Q15 Vector & ARM Thumb-2 Assembly `atan2` LUT (`Core/Src/atan2_asm.s`):**
  - Computes `u_east = (dt12 - dt13) / √3` (`18919 / 32768`) and `u_north = (dt12 + dt13) / 3` (`10923 / 32768`).
  - Evaluates `atan2_deg_asm(u_east, u_north)` using a 256-entry `.byte` lookup table in ARM Thumb-2 Assembly and benchmarks CPU cycles against `atan2f()` live via `DWT->CYCCNT`.
- **360° Shortest-Path Stepper Aiming (`28BYJ-48` + `ULN2003`):**
  - Full `2048`-step (`360°`) tracking with shortest-path CW/CCW rotation so mounted wires never twist.
  - Releases motor coils when idle to prevent overheating.
- **4×4 Keypad Control (Optimized 1-Row Scan):**
  - Boots in **`PAUSED`** mode (ignoring sound until **`A`** is pressed).
  - **`A`**: Toggle Pause / Start Listening.
  - **`1` / `2` / `3`** *(while paused)*: Point directly to **Mic 1 (`0°`)** / **Mic 2 (`240°`)** / **Mic 3 (`120°`)**.
- **Diagnostics on 0.96" I²C OLED (`SSD1306`) & UART (`USART1` @ `115200` baud):**
  - Auto-calibrates each mic's `VCC/2` baseline on boot and reports disconnected mics (`ERR MIC:1/2/3`).
  - Displays live noise peaks (`N:`), event/drop counters (`E:/D:`), current motor angle (`MTR:`), detected bearing & turn delta (`DEG:` / `CHG:`), `d12`/`d13`, and `ASM` vs. `C` CPU cycle counts.
  - Streams CSV telemetry over `USART1` (`ANGLE_DEG,DT12_US,DT13_US,ASM_CYC,C_CYC`).

---

## Hardware Pin Mapping

| Component | Component Pin | Blue Pill Pin | Notes |
| :--- | :--- | :--- | :--- |
| **MAX4466 Mic 1** *(Front, `0°`)* | `OUT` | **`PA0`** | `ADC1_IN0` (`VCC` ➔ `3.3V`, `GND` ➔ `GND`) |
| **MAX4466 Mic 2** *(Rear-Left, `240°`)* | `OUT` | **`PA1`** | `ADC1_IN1` (`VCC` ➔ `3.3V`, `GND` ➔ `GND`) |
| **MAX4466 Mic 3** *(Rear-Right, `120°`)* | `OUT` | **`PA2`** | `ADC1_IN2` (`VCC` ➔ `3.3V`, `GND` ➔ `GND`) |
| **ULN2003 (28BYJ-48 Stepper)** | `IN1, IN2, IN3, IN4` | **`PA4, PA5, PA6, PA7`** | Dedicated `5V` supply + shared `GND` |
| **0.96" I²C OLED** *(Remapped `I2C1`)* | `SCL, SDA` | **`PB8, PB9`** | `AFIO_REMAP_I2C1_ENABLE` (`VCC` ➔ `3.3V`) |
| **4×4 Keypad** *(8-pin block)* | Pins 1–4 (Rows) | **`PB7, PB6, PB5, PB4`** | Only Row 1 (`PB7`) scanned as pull-down input |
| | Pins 5–8 (Cols) | **`PB3, PA15, PA12, PA11`** | Driven as outputs (`SWJ_NOJTAG` enabled) |
| **USB-to-TTL Adapter** | `RX` ➔ `PA9`, `TX` ➔ `PA10` | **`PA9, PA10`** | `USART1` @ `115200` baud (`GND` shared, `VCC` unplugged) |
| **Laser Module** *(Optional)* | `S` (Signal) | **`PB12`** | `GPIO_Output` |
| **ST-LINK V2** | `SWDIO, SWCLK` | **`PA13, PA14`** | Flashing & debugging |

---

## Project Structure

```text
stm32-360-sound-radar/
├── docs/                        # Detailed engineering issues & solutions log
│   ├── README.md
│   ├── 01-linux-toolchain-and-chip-mismatch.md
│   ├── 02-oled-i2c-timeout-and-remap.md
│   ├── 03-motor-migration-servo-to-stepper.md
│   ├── 04-max4466-analog-mics-and-waveform-tdoa.md
│   ├── 05-keypad-pinout-and-pa12-pullup.md
│   └── 06-peripheral-tests-and-lessons.md
├── firmware/
│   └── stm32-360-sound-radar.hex # Pre-built flashable firmware image
├── Core/
│   ├── Inc/
│   │   ├── fonts.h
│   │   ├── main.h
│   │   ├── ssd1306.h
│   │   ├── stm32f1xx_hal_conf.h
│   │   └── stm32f1xx_it.h
│   └── Src/
│       ├── atan2_asm.s          # ARM Thumb-2 Assembly 256-entry atan2 LUT
│       ├── fonts.c
│       ├── main.c               # Waveform capture, xcorr, stepper, OLED, keypad, UART
│       ├── ssd1306.c            # SSD1306 I2C OLED driver
│       ├── stm32f1xx_hal_msp.c  # Remapped I2C1 (PB8/PB9) & SWJ_NOJTAG config
│       └── ...
├── Drivers/                     # STM32F1xx HAL & CMSIS drivers
├── Makefile
├── STM32F103xx_FLASH.ld         # 32 KB Flash / 10 KB RAM linker script
└── startup_stm32f103xb.s
```

---

## Build, Flash & Monitor (Linux / Arch / CachyOS)

### Prerequisites
```bash
sudo pacman -S arm-none-eabi-gcc arm-none-eabi-newlib arm-none-eabi-binutils stlink picocom make
```

### Build
```bash
make
```
Outputs `build/stm32-360-sound-radar.elf`, `build/stm32-360-sound-radar.hex`, and `build/stm32-360-sound-radar.bin`.

### Flash (ST-LINK V2)
```bash
# Flash from build/, or use the pre-built firmware/stm32-360-sound-radar.hex
st-flash --reset --format ihex write firmware/stm32-360-sound-radar.hex
```

### Serial Monitor (`USART1` @ `115200` baud)
```bash
picocom -b 115200 /dev/ttyUSB0
```
*(Press `Ctrl+A` then `Ctrl+X` to exit `picocom`.)*

---

## Tuning (`Core/Src/main.c`)
- `SOUND_THRESH` (`220`): Increase in noisy rooms, decrease for softer speech/claps.
- `VALIDITY_GATE_US` (`780`): Maximum acoustic transit time across a `25 cm` triangle (`~729 µs`).
- `STEP_DELAY_MS` (`3`): Delay per stepper step in milliseconds.
