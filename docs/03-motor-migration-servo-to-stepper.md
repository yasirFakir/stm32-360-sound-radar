# 03 — Motor Migration: 360° Servo to 28BYJ-48 Stepper

## Challenge 1: 360° Continuous-Rotation SG90 Cannot Hold Angles
- **Issue:** Testing with a **360° Continuous-Rotation SG90** showed it could not be commanded to exact angles (`1°–2°` or reliable `90°` steps).
- **Root Cause:** Unlike a 180° positional SG90 (which contains an internal feedback potentiometer), a 360° continuous-rotation SG90 uses PWM pulse width strictly for **velocity and direction** (`~1500 µs` = stop, `1000 µs` = CCW, `2000 µs` = CW). Angle had to be estimated by spin duration (`HAL_Delay`), which drifted with supply voltage, friction, and an extra `~95 ms` caused by updating the OLED over `100 kHz` I²C during movement.
- **Solution:** Migrated the actuator to a **28BYJ-48 5V Stepper Motor + ULN2003 driver** (`2048` full steps per `360°`, `~0.176°` per step) driven on `PA4–PA7`.

---

## Challenge 2: `TIM4` Absent on `STM32F103C6` & Weak USB `5V` Rail
- **Issue:**
  1. The course servo snippet targeted `&htim4`, which does not exist on the Low-Density `STM32F103C6` (`TIM1–TIM3` only).
  2. Sharing the ST-LINK V2's `5.0V` pin across the SG90 servo and 650 nm laser caused the servo to buzz/hum without enough torque to rotate.
- **Solution:**
  - Powered the motor from a dedicated `5V` supply with common `GND` and bulk electrolytic capacitance (`100–470 µF`) across `5V`/`GND`.
  - Validated full `360°` CW/CCW motion at `STEP_DELAY_MS = 3` (`3 ms/step`) for reliable torque without skipped steps, and added `stepper_release()` to de-energize coils when idle.

---

## Challenge 3: Coil Polarity, Shortest-Path `360°` & Wire Twisting
- **Issue:**
  1. Initial stepper step direction was inverted (`2` for `240°` rotated toward Mic 3 at `120°`).
  2. Rotating past `360°` repeatedly would twist mounted laser/sensor wires; powering down loses absolute shaft position.
- **Solution:**
  - Aligned step direction (`dir = (diff >= 0) ? 1 : -1`) and verified `1` (`0°`), `2` (`240°`), `3` (`120°`) presets.
  - Implemented shortest-path wrapping (`±STEPS_PER_REV / 2` = `±1024` steps) in `stepper_goto_angle()` so the turret never rotates more than `180°` in a single move.
  - Booted into `PAUSED` mode (`ALIGN -> MIC 1`) assuming initial alignment toward Mic 1 (`0°`).
