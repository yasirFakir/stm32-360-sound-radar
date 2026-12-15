# 06 — Peripheral Bring-Up & Hardware Wiring Lessons

Notes from preliminary peripheral tests on the same Blue Pill setup:

1. **Active-LOW On-Board LED (`PC13`):**
   - `PC13` on the Blue Pill is wired between `3.3V` and the pin—`GPIO_PIN_RESET` (`0V`) turns the LED **ON**, and `GPIO_PIN_SET` (`3.3V`) turns it **OFF**.
   - Calling `WritePin(RESET)` followed immediately by `TogglePin()` in `while (1)` without a delay in between kept the LED off `99.99%` of the time.

2. **`TIM2` Prescaler Mismatch on DHT11 (`Error: 2` Checksum Failure):**
   - In the DHT11 test, `SystemClock_Config()` ran at `72 MHz` while `htim2.Init.Prescaler` was left at `0` instead of `71`—making `TIM2` count `72×` faster than `1 µs` per tick (`0.55 µs` instead of `40 µs` bit sampling), causing checksum `Error: 2`.

3. **5V-Tolerant (`FT`) Pins for Ultrasonic `ECHO`:**
   - The HC-SR04 requires `5V` on `VCC` and outputs a `5V` pulse on `ECHO`. Connecting `ECHO` to a `5V`-tolerant (`FT`) pin (`PA9`) instead of `3.3V`-only `PA0–PA7` pins protects the MCU without requiring a resistor divider.

4. **USB-to-TTL (`FT232RL`) Power & `TX`/`RX` Crossing:**
   - The USB-to-TTL adapter is powered from the host PC USB port. Its `VCC`/`3.3V`/`5V` pin must remain **disconnected** when ST-LINK V2 is already supplying `3.3V` to the Blue Pill—only `GND ➔ GND`, `RX ➔ PA9`, and `TX ➔ PA10` are connected.
   - Serial telemetry is monitored on Linux at `115200` baud with `picocom -b 115200 /dev/ttyUSB0` (after adding the user to the `uucp` group).
