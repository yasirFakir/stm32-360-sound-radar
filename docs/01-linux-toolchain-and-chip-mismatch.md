# 01 — Linux Toolchain & Blue Pill Silicon Mismatch

## Challenge 1: Windows-Only IDE Toolchains (`EWARM` / `MDK-ARM`)
- **Issue:** STM32CubeMX projects generated for `EWARM` (IAR) or `MDK-ARM` (Keil µVision) cannot be compiled natively on CachyOS (Arch Linux), and importing them into Eclipse leaves the build (Hammer) button disabled.
- **Solution:**
  - Installed native open-source ARM tools via `pacman`: `arm-none-eabi-gcc`, `arm-none-eabi-newlib`, `arm-none-eabi-binutils`, `arm-none-eabi-gdb`, `stlink`, `openocd`, `dfu-util`, `picocom`, and `minicom`.
  - Switched CubeMX **Project Manager ➔ Toolchain / IDE** to **`Makefile`** (or `STM32CubeIDE`), enabling fast terminal builds (`make`) and one-line flashing (`st-flash`).

---

## Challenge 2: `stm32cubemx` AUR Launcher Crash
- **Issue:** Running `/usr/bin/stm32cubemx` failed immediately with:
  ```text
  /usr/bin/stm32cubemx: line 5: exec: archlinux-java-run: not found
  ```
- **Solution:** Updated `/usr/bin/stm32cubemx` to invoke the installed OpenJDK 21 runtime (`exec java -jar /opt/stm32cubemx/STM32CubeMX "$@"`).

---

## Challenge 3: Silent Boot Crash (`STM32F103C8` vs. `STM32F103C6` Silicon)
- **Issue:** Firmware compiled with zero errors and verified cleanly in flash (`st-flash`), yet the microcontroller did nothing at all—even a minimal `PC13` LED blink stayed dead after pressing `RST`.
- **Root Cause:** Probing the hardware with `st-info --probe` revealed the actual silicon on the Blue Pill:
  ```text
  STM32F1xx_LD: 10 KiB SRAM, 32 KiB flash in at least 1 KiB pages.
  chipid: 0x412
  ```
  Although sold as an `STM32F103C8T6` (`20 KB` RAM / `64 KB` Flash), the chip is an **`STM32F103C6` (`0x412`, Low-Density)** with only **`10 KB` SRAM (`0x20000000`–`0x20002800`)**. Because the default linker script had `RAM LENGTH = 20K`, `_estack` was placed at `0x20005000`—outside physical SRAM—causing an immediate **HardFault** on the very first stack push before `main()` could execute.
- **Solution:**
  - Updated `MEMORY` in [`../STM32F103xx_FLASH.ld`](../STM32F103xx_FLASH.ld):
    ```ld
    RAM (xrw)      : ORIGIN = 0x20000000, LENGTH = 10K
    FLASH (rx)     : ORIGIN = 0x8000000, LENGTH = 32K
    ```
  - Selected **`STM32F103C6Tx`** in CubeMX for new projects so the `10K`/`32K` limits are generated automatically.

---

## Challenge 4: `NRST` Not Wired & `stlink-gui` Halting the CPU
- **Issue:**
  1. `st-flash` reported `NRST is not connected --> using software reset via AIRCR`.
  2. Flashing or reading in `stlink-gui` left the LED frozen while the GUI remained connected.
  3. Re-running `st-flash` while `stlink-gui` was open produced `unable to claim (probably already in use?)`.
- **Root Cause:** `stlink-gui` holds exclusive USB access to the ST-LINK V2 and keeps the Cortex-M3 core halted while connected; without `NRST` wired, a manual reset is required if the core remains halted.
- **Solution:**
  - Keep both `BOOT0` and `BOOT1` jumpers on **`0`** when programming and running via ST-LINK V2.
  - Close/disconnect `stlink-gui` before using `st-flash`, and press the physical **`RST`** button on the Blue Pill once after flashing.
