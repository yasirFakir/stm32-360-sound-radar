# 02 — SSD1306 I²C OLED Timeout & Pin Remapping

## Challenge 1: Missing Characters & Random Static Snow
- **Issue:**
  1. Printing `"Hello World!"` on the 0.96" SSD1306 OLED dropped the rightmost characters.
  2. In sensor projects, the entire OLED filled with random static noise/snow pixels.
- **Root Cause:**
  1. In the course library [`../Core/Src/ssd1306.c`](../Core/Src/ssd1306.c), `ssd1306_I2C_WriteMulti()` and `ssd1306_I2C_Write()` passed a hardcoded **`10 ms` timeout** to `HAL_I2C_Master_Transmit()`. At `100 kHz` I²C (`~90 µs` per byte with ACK), transmitting one full display page (`1` control byte + `128` data bytes = `129` bytes) requires **`~11.6 ms`**, causing every page update to abort on timeout before finishing the row.
  2. Calling `SSD1306_Init()` immediately after reset occasionally caused `HAL_I2C_IsDeviceReady()` to fail while the OLED's internal charge pump was still powering up, leaving uninitialized random garbage in display RAM.
- **Solution:**
  - Increased the `HAL_I2C_Master_Transmit()` timeout in [`../Core/Src/ssd1306.c`](../Core/Src/ssd1306.c) from `10` to **`100 ms`**.
  - Added `HAL_Delay(100);` before `SSD1306_Init();` in [`../Core/Src/main.c`](../Core/Src/main.c).

---

## Challenge 2: `I2C1` Blocking a Contiguous 8-Pin Header Block
- **Issue:** By default, `I2C1` uses `PB6` (`SCL`) and `PB7` (`SDA`), which sit directly in the middle of the Blue Pill's right-side header (`PA11, PA12, PA15, PB3, PB4, PB5, PB6, PB7, PB8, PB9`), splitting the free pins needed for an 8-pin consecutive 4×4 keypad connector.
- **Solution:** Used STM32F103's built-in `I2C1` alternate-function remap in [`../Core/Src/stm32f1xx_hal_msp.c`](../Core/Src/stm32f1xx_hal_msp.c):
  ```c
  __HAL_RCC_AFIO_CLK_ENABLE();
  __HAL_AFIO_REMAP_I2C1_ENABLE();
  GPIO_InitStruct.Pin = GPIO_PIN_8 | GPIO_PIN_9; // PB8 = SCL, PB9 = SDA
  ```
  This moved the OLED cleanly by 2 pins (`PB6/PB7` ➔ `PB8/PB9`) with zero changes to `ssd1306.c`.
