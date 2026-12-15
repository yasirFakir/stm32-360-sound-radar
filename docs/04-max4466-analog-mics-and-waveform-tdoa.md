# 04 — MAX4466 Analog Microphones & Waveform Cross-Correlation TDOA

## Challenge 1: MAX4466 Is Analog (`VCC/2`), Not a Digital Trigger
- **Issue:** The original proposal assumed digital comparator modules (`LM393`) feeding `TIM2` Input Capture rising edges. **MAX4466** boards output a pure analog waveform centered around `VCC/2` (`~1.65V`, reading `~2048`–`2290` on a 12-bit ADC at `3.18V–3.3V`), which sits inside the undefined digital logic zone.
- **Solution:**
  - Switched `PA0`, `PA1`, and `PA2` to `ADC1` analog inputs (`ADC_CHANNEL_0..2`) clocked at `12 MHz` (`PCLK2 / 6`).
  - Added boot baseline calibration (`calibrate_mics`) averaging 256 samples per channel, plus automatic disconnect/fault detection (`900 <= base <= 3200`) displaying `ERR MIC:1/2/3` on the OLED.

---

## Challenge 2: Asymmetric `PA2` Sensitivity (`1.5` vs `7.5` ADC Sampling Cycles)
- **Issue:** Mic 3 (`PA2`) showed noticeably lower readings even after swapping physical mic modules between `PA0` and `PA2`.
- **Root Cause:** `MX_ADC1_Init()` initially configured `ADC_SAMPLETIME_7CYCLES_5` only for `ADC_CHANNEL_0` (`PA0`), leaving `ADC_CHANNEL_1` and `ADC_CHANNEL_2` at the reset default of `1.5` ADC cycles.
- **Solution:** Explicitly configured `ADC_SAMPLETIME_7CYCLES_5` on all three channels (`ADC_CHANNEL_0`, `ADC_CHANNEL_1`, and `ADC_CHANNEL_2`) in `MX_ADC1_Init()`, plus matched trimmer gain pots and verified balanced baselines (e.g., `BASE,2049,2051,2035`).

---

## Challenge 3: Threshold-Crossing Noise vs. True Waveform Correlation
- **Issue:** Simple threshold-crossing timestamps could trigger prematurely on ambient noise or mismatch when mics differed slightly in gain, and early `192`-sample windows lacked pre-trigger warmup.
- **Solution:**
  - Built a **`240`-sample circular pre-trigger ring buffer** (`12 µs`/frame via `TIM2` = `2.88 ms` window, preserving `64` pre-trigger samples with a mandatory `64`-sample warmup before arming).
  - Subtracted per-window DC mean and ran integer **cross-correlation (`xcorr_lag_us`)** across `±65` lags (`±780 µs`) with **parabolic sub-sample interpolation** (`~1–2 µs` effective resolution).
  - Measured and compensated for sequential single-ADC channel read skew (`g_ch_skew_us`, adding `+g_ch_skew_us` to `dt12` and `+2 * g_ch_skew_us` to `dt13`).
  - Tuned `SOUND_THRESH = 220` (for noisy rooms / music beats) and rejected invalid spreads outside `20–780 µs` or non-positive correlation peaks (`DROP,...` logged over UART).

---

## Challenge 4: Equilateral Triangle TDOA Scaling (`1/√3` & `1/3`)
- **Issue:** Angles compressed near `0°/180°` and motor aimed too little because `u_north` lacked the `1/3` normalization factor relative to `u_east = (dt12 - dt13) / √3`.
- **Solution:** Derived and verified exact equilateral triangle Q15 fixed-point scaling for `0°` = Mic 1, `120°` = Mic 3, `240°` = Mic 2:
  - `u_east  = ((dt12 - dt13) * 18919) >> 15` (`1 / √3`)
  - `u_north = ((dt12 + dt13) * 10923) >> 15` (`1 / 3`)
  - `angle_asm = atan2_deg_asm(u_east, u_north)` in [`../Core/Src/atan2_asm.s`](../Core/Src/atan2_asm.s)
- **Measured `DWT->CYCCNT` Benchmark (from `picocom` logs):**
  - ARM Thumb-2 Assembly `atan2_deg_asm`: **`76–88` CPU cycles**
  - Standard C `atan2f()`: **`1,990–3,445` CPU cycles** (~25–42× faster in Assembly)
