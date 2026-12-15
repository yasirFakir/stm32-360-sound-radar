# Engineering Documentation & Troubleshooting Log

This `docs/` folder documents **every hardware, toolchain, and firmware challenge** encountered while developing **`stm32-360-sound-radar`** from scratch on CachyOS (Arch Linux), along with the exact root causes and verified fixes.

## Index

| Document | Topic | Key Issues Solved |
| :--- | :--- | :--- |
| [01 — Linux Toolchain & Silicon Mismatch](01-linux-toolchain-and-chip-mismatch.md) | CachyOS setup, CubeMX, Flash/RAM | `STM32F103C6` (`10K` RAM / `32K` Flash) HardFault, `stm32cubemx` Java wrapper, `BOOT0`, `stlink-gui` CPU halt |
| [02 — OLED I²C Timeout & Pin Remap](02-oled-i2c-timeout-and-remap.md) | SSD1306 Display (`I2C1`) | `10 ms` timeout cutting off text/random snow, startup power delay, `I2C1` remap `PB6/PB7` ➔ `PB8/PB9` |
| [03 — Motor Migration: Servo to Stepper](03-motor-migration-servo-to-stepper.md) | Actuator & Power (`28BYJ-48`) | 360° SG90 lack of angle feedback, `5V` current starvation, coil direction polarity, `360°` shortest-path tracking |
| [04 — MAX4466 Mics & Waveform TDOA](04-max4466-analog-mics-and-waveform-tdoa.md) | 3-Mic Array & Math (`ADC1` + `ASM`) | Analog `VCC/2` vs digital trigger, ADC channel sampling mismatch, waveform cross-correlation, `/3` triangle math fix, ASM vs C benchmark |
| [05 — Keypad Pinout & `PA12` Pull-Up](05-keypad-pinout-and-pa12-pullup.md) | 4×4 Matrix Keypad | JTAG `NOJTAG` remap (`PA15/PB3/PB4`), Blue Pill `R10` (`1.5 kΩ`) phantom `'3'` bug, 1-row scan optimization |
| [06 — Peripheral Bring-Up & Wiring Lessons](06-peripheral-tests-and-lessons.md) | LED, DHT11, Ultrasonic, UART | Active-LOW `PC13`, `TIM2` `Prescaler = 0` bug, 5V-tolerant `FT` pins, USB-to-TTL power safety |
