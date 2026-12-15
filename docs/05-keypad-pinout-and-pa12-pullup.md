# 05 — 4×4 Keypad Pinout, JTAG Remap & Blue Pill `PA12` Pull-Up Bug

## Challenge 1: Finding 8 Consecutive Free Pins & Freeing JTAG Pins
- **Issue:**
  1. On the Blue Pill side header, `PA13`/`PA14` are on the separate ST-LINK SWD header, so `A11–B5` has only 6 pins (`PA11, PA12, PA15, PB3, PB4, PB5`).
  2. `PA15`, `PB3`, and `PB4` default to JTAG (`JTDI`, `JTDO`, `JNTRST`) at reset and ignore normal GPIO calls.
- **Solution:**
  - Remapped `I2C1` OLED from `PB6/PB7` to `PB8/PB9`, making **`PA11, PA12, PA15, PB3, PB4, PB5, PB6, PB7`** an uninterrupted 8-pin block.
  - Enabled `__HAL_AFIO_REMAP_SWJ_NOJTAG()` (JTAG disabled, SWD kept active on `PA13/PA14`) so `PA15`, `PB3`, and `PB4` operate as regular GPIO.

---

## Challenge 2: Blue Pill `PA12` (`R10`) `1.5 kΩ` Pull-Up Phantom `'3'` Keypress
- **Issue:** Pressing `'1'` (or `'2'`) caused the OLED to spontaneously report `LAST KEY: 3` moments later and drive the motor back to `120°`.
- **Root Cause:** On the STM32 Blue Pill PCB, **`PA12` (`USB D+`) is hardwired to `+3.3V` via an external `1.5 kΩ` pull-up resistor (`R10`)**. When `PA12` was configured as an internal pull-down input (`~40 kΩ`), `R10` overpowered the weak internal pull-down and forced `PA12` permanently **HIGH**, falsely triggering key `'3'`.
- **Solution (Zero Wire Changes):**
  - Reversed the matrix scan polarity in `keypad_scan_raw()`: configured **`PB3, PA15, PA12, PA11` as push-pull outputs** (strongly driving `0V`/`3.3V`, easily overriding `R10`) and **`PB7` as the pull-down input** (which has no external pull-up).
  - Optimized the scan to **Row 1 only (`1`, `2`, `3`, `A`)** with a `~30 µs` settle delay and strict `30 ms` single-press edge debouncing (`getPressedKey_edge()`), replacing `*` with `A` for Pause/Resume.
