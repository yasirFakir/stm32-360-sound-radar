# STM32 360° Sound Radar — Complete Project & Engineering Log

**Course:** CSE 331 — Microprocessor Interfacing & Embedded Systems (Group 4, North South University)  
**Repository:** `yasirFakir/stm32-360-sound-radar`  
**Target MCU:** STM32F103C6 Blue Pill (`0x412`, ARM Cortex-M3 @ 72 MHz, 32 KB Flash / 10 KB SRAM)  
**Latest Update:** December 18, 2026

---

## 1. System Overview & Current Architecture

The **STM32 360° Sound Radar** localizes acoustic events (`0°–359°`) around a **25 cm equilateral triangle** of three **MAX4466** electret microphones (`120°` apart), benchmarks an **ARM Thumb-2 Assembly `atan2` lookup table** against integer C `atan2`, runs an **on-chip `int8` TinyML + Sequential Pattern Classifier**, aims a **28BYJ-48 stepper motor** via a **ULN2003** driver, and streams live `10 Hz` telemetry & controls to a **Node.js + Material 3 Expressive Live Web App** (`webapp/server.mjs` + `webapp/index.html`) over `USART1` (`115200` baud).

### Current Hardware Pinout (Dec 17 Rebuild — Keypad Removed, Default I²C)

| Component | Component Pin | STM32 Pin | Notes |
| :--- | :--- | :--- | :--- |
| **MAX4466 Mic 1** *(Front, `0°`)* | `OUT` | **`PA0`** | `ADC1_IN0`, `3.3V` rail + Star `GND`, `5.0×` SW gain (`1280` Q8) |
| **MAX4466 Mic 2** *(Rear-Left, `240°`)* | `OUT` | **`PA1`** | `ADC1_IN1`, `3.3V` rail + Star `GND`, `1.0×` SW gain (`256` Q8) |
| **MAX4466 Mic 3** *(Rear-Right, `120°`)* | `OUT` | **`PA2`** | `ADC1_IN2`, `3.3V` rail + Star `GND`, `1.0×` SW gain (`256` Q8) |
| **0.96" SSD1306 OLED** *(Default `I2C1`)* | `SCL`, `SDA` | **`PB6`, `PB7`** | `VCC -> 3.3V`, `GND -> Star GND` (auto-probed at boot) |
| **ULN2003 + 28BYJ-48 Stepper** | `IN1..IN4` | **`PA4..PA7`** | External `5V` supply + Star `GND` (`'M'` toggles motor ON/OFF) |
| **USB-to-TTL (`FT232RL`)** | `RX`, `TX`, `GND` | **`PA9`, `PA10`, `GND`** | `USART1 @ 115200` baud (`VCC` **disconnected**) |
| **ST-LINK V2** | `SWDIO`, `SWCLK` | **`PA13`, `PA14`** | Flashing & verification via `st-flash` |
| **Laser Module** *(Optional)* | `S` | **`PB12`** | `GPIO_Output` |

### Decoupling Capacitor Layout
- **3 × `0.1 µF` (`104`)** across `3.3V` (`+`) and `Star GND` (`-`) near the microphone rail connections.
- **`100 µF` #1** across the **`3.3V` analog mic rail (`+`) and `Star GND` (`-`)**.
- **`100 µF` #2** across the **`ULN2003 +5V` (`+`) and `ULN2003 GND` (`-`)** on a separate `+` rail.

---

## 2. Full Chronological Engineering & Chat Summary

### Phase 1: Linux Toolchain & Chip Discovery (Oct 30–31, 2026)
- Configured **CachyOS / Arch Linux** toolchain (`arm-none-eabi-gcc`, `stlink`, `picocom`, `make`).
- Discovered the Blue Pill was an **`STM32F103C6` (`0x412`, 32 KB Flash / 10 KB SRAM)** rather than a 64 KB `C8`, and updated `STM32F103xx_FLASH.ld` accordingly.

### Phase 2: Peripheral Bring-Up (Dec 12, 2026)
- Verified `0.96"` `SSD1306` OLED (`HAL_I2C` driver) and migrated from a noisy SG90 servo to the **`28BYJ-48` + `ULN2003`** 2048-step unipolar stepper (`PA4..PA7`).
- Initially remapped `I2C1` to `PB8/PB9` when adding an 8-pin `4×4` keypad.

### Phase 3: Acoustic Array & Waveform TDOA Breakthrough (Dec 14–15, 2026)
- Switched from digital `LM393` comparator triggers to analog **`MAX4466`** preamplified microphones arranged in a **25 cm equilateral triangle** (`0°`, `120°`, `240°`) for full `360°` coverage.
- Replaced threshold-crossing timestamps with a **`240`-sample (`2.88 ms` @ `83.3 kHz`) pre-trigger circular ring buffer (`TIM2` + `ADC1`)** and **waveform cross-correlation** with parabolic sub-sample interpolation.
- Implemented fixed-point Q15 equilateral geometry (`u_east`, `u_north`) and an **ARM Thumb-2 Assembly 256-entry `atan2` LUT** (`Core/Src/atan2_asm.s`), benchmarked live against C `atan2` via `DWT->CYCCNT`.

### Phase 4: Keypad Integration, GitHub Release & Real-Time Pause (Dec 15, 2026)
- Diagnosed and bypassed the Blue Pill `PA12` (`1.5 kΩ`) USB pull-up conflict when driving keypad columns.
- Published the repository, documentation (`docs/*.md`), and `.hex` builds to GitHub (`a11f91e`).
- Added `SysTick` real-time `'A'` pause + auto-return to Mic 1 (`0°`) (`6935c4a`), reduced OLED blind time (`13e3553`), opened GitHub Issue #1 (far-field localization & `180°` flips), lowered `SOUND_THRESH` to `150`, and added a **`~207 Hz` leaky high-pass filter** (`g_hp_base_q[]`) with zero inter-channel phase lag.

### Phase 5: Gonia Live Web App & Control Fixes (Dec 15–16, 2026)
- Built a zero-dependency Python 3 POSIX `termios` serial bridge + SSE server (`webapp/server.py`) and `balaka_mis v2.0.1.4` Gonia-themed Live Web App (`webapp/index.html`) featuring a 360° polar radar canvas, 3-mic telemetry bars, TDOA readout, ASM-vs-C benchmark, security alert detection, and CSV export.
- Fixed keypad `'A'` release-bounce auto-re-pause (`350 ms` guard + `100 ms` release arming) and preserved `RXNE` bytes on UART `ORE`.

### Phase 6: Clean Hardware Rebuild, Optimization & Stage-by-Stage Debugging (Dec 17, 2026)
1. **5-Phase Upgrade Plan & Memory Audit:**
   - Audited `arm-none-eabi-size` (`22.7 KB` / `32 KB` Flash, `6.8 KB` / `10 KB` SRAM) and designed a tiny integer TinyML + DSP roadmap fitting inside the STM32F103C6 budget.
2. **Removed Physical Keypad & Switched OLED Back to Default `PB6/PB7`:**
   - Removed all 8 keypad GPIO pins (`Core/Src/main.c`) in favor of Web App / UART control (`uart_systick_1ms()`), and switched `I2C1` back to default **`PB6` (`SCL`) / `PB7` (`SDA`)** (`Core/Src/stm32f1xx_hal_msp.c`).
   - Generated updated build wiring schematics (`docs/wiring-470uf-layout.png`, `docs/wiring-100uf-0.1uf-layout.png`) and standalone diagnostic `.hex` files (`firmware/motor-test.hex`, `firmware/mic-test.hex`).
3. **Flash & SRAM Optimization:**
   - Switched `Makefile` from `-Og` to **`-Os`**, removed `<math.h>` / `float` soft-fp (`int64_t` parabolic interpolation + pure-integer `atan2_deg_c`), unwrapped `g_ring` in-place (eliminating `g_wave[3][240]`), and removed `g_corr[131]` — shrinking the binary from `22,132 B` Flash / `6,792 B` RAM down to **`18,620 B` Flash / `4,824 B` RAM**.
4. **Stage 1 Live Mic Diagnosis & Hardware Fault Isolation:**
   - Built Stage 1 diagnostic firmware (`-DMIC_TEST` -> `firmware/mic-test.hex`) streaming live `DC`, `PK`, `PP`, and `BAL%` to the Web App (`http://127.0.0.1:8080`), plus added a **COPY LOGS** button and web-friendly **Turret Control** + toast labels in `webapp/index.html`.
   - Swapping Mic 1 and Mic 3 proved via live telemetry that all 3 STM32 ADC pins (`PA0–PA2`) and biases (`~2035`) were healthy, while **one MAX4466 board had a stripped/stuck low-gain SMD trimpot** (`~5×` quieter than the other two).
   - Verified `HW-484` (`LM393` comparator) is incompatible with analog TDOA, and kept all MAX4466 boards on `3.3V` (avoiding `5V` ADC damage on `PA0–PA2`).
5. **Software Gain Equalization, `10 Hz` Real-Time Meter & Joint 3-Pair TDOA:**
   - Added Q8 per-mic software gain (`g_gain_q8 = {1280, 256, 256}` = `5.0×` on Mic 1 + `'G'` UART auto-balance command), raising mic balance from `~8%` to **`77%`** on live tests.
   - Fixed the Web App lag by streaming `STAT` at **`10 Hz` (`STAT_IDLE_MS = 100U`)**, auto-probing OLED (`g_oled_ok`) to skip missing-I²C stalls, and adding `'M'` motor bypass (`g_motor_en = 0` for Stage 2 testing), tightening `.mic-bar-fill` CSS to `0.06s linear`.
   - Replaced independent lag argmaxes with **Early-Wavefront (`1.15 ms`) + Joint 3-Pair Triangle Search (`g_c12`, `g_c13`, `g_c23`) + Normalized Cross-Correlation (`NCC`)** to eliminate `180°` opposite flips and single-pair cycle slips (`text=19996, data=148, bss=6260` -> `20,144 B` Flash / `6,408 B` RAM).

### Phase 7: Per-Lag NCC, Adaptive Ambient Baseline, Non-Blocking Lockout & M3 Expressive Web App (Dec 17–18, 2026)
1. **Waveform Capture (`'W'` Toggle) & Offline TDOA Replay:**
   - Added `'W'` UART command (`g_wave_dump`) + `uart_dump_wave()` streaming `WAVE_BEGIN` / `240` `W,<s0>,<s1>,<s2>` samples / `WAVE_END` on `HIT`s and `DROP`s.
   - Replaced unnormalized `xcorr_at_lag()` (`96` samples) with sliding-window per-lag Normalized Cross-Correlation `compute_pair_ncc()` (`NCC_WIN = 80` samples = `960 µs`), eliminating reflection energy bias and `180°` flips (`~90%+` live accuracy).
2. **Adaptive Ambient Noise Thresholding & Non-Blocking Lockout:**
   - Added per-mic idle noise floor learning (`g_noise_floor[3]`, `g_dyn_thresh[3] = clamp(floor*2 + 80, 150, 900)`), `120 ms` idle seeding inside `calibrate_mics()`, and `1.5 s` learning freeze on valid `HIT`s only.
   - Replaced blocking post-hit lockout with non-blocking `g_lockout_until_tick` so `10 Hz` `STAT` mic telemetry stays continuously real-time.
3. **Node.js + Material 3 Expressive Dashboard (`webapp/`):**
   - Replaced Python `server.py` + legacy HTML with zero-dependency Node.js (`webapp/server.mjs`, `npm run dev` with `node --watch` + recursive browser auto-reload) and modular M3 Expressive frontend (`tokens.css`, `components.css`, `radarCanvas.js`, `micTelemetry.js`, `turretControl.js`, `telemetryTable.js`) in a muted slate-blue & neutral stone palette.

### Phase 8: On-Chip `int8` TinyML Classifier, Tail Persistence & Sequential Episode Chaining (Dec 18, 2026)
1. **Noise-Augmented Dataset & Pure-Integer `int8` Trainer (`tools/train_tinyml.py`):**
   - Built a zero-dependency trainer from `95` real STM32 waveforms augmented with simulated **Quiet Fan**, **Classroom Chatter**, and **Street/Horn** ambient noise (`+20/+12/+6 dB` SNR) + Mic 1 `5×` quantization jitter (`1,380` balanced samples across `CLUTTER`, `IMPULSE`, `SUSTAINED`).
   - Trained an `8 → 16 → 3` `int8` MLP (**92.0%** float / **91.3%** bit-exact `int8` validation accuracy; `176 B` weights in `Core/Inc/tinyml_model.h`).
2. **On-Chip Inference, `100 ms` Tail Persistence & Sequential Episode State Machine (`Core/Src/main.c`):**
   - `tinyml_classify()` extracts 8 integer features from the cleanest `1.0×` mic (`crest`, `early_ratio`, `zcr`, `slope_ratio`) + Mic-1 share + `(n12, n13, n23)`.
   - `measure_tail_persistence()` samples 5 × `20 ms` (`100 ms`) energy slices on the cleanest `1.0×` mic without extra raw RAM while keeping `STAT` live, allowing a shorter `250 ms` total radar-only turnaround (`100 ms` tail + `150 ms` guard).
   - `tinyml_update_episode()` joins consecutive triggers (`±35°`, `<= 2.5 s`) into macro patterns (`SINGLE_IMPULSE`, `RAPID_IMPACT`, `CONTINUOUS`, `ECHO_TAIL`, `NOISE`) and emits `AI,<angle>,<cls_id>,<cls_name>,<prob>,<burst>,<pattern>,<tail_pct>`.
   - Final STM32F103C6 footprint: **`22,396 B` Flash** (~`10.3 KB` free / `32 KB`) and **`6,488 B` SRAM** (~`3.7 KB` free / `10 KB`).
3. **Home Security Zones, Acoustic Signature Matcher, Proximity, Motion & Waveform/FFT (`webapp/`):**
   - STM32 exports on-chip `crest`, `zcr` (frequency proxy), `slope`, and `prox` (`NEAR / MID / FAR` + score from excess loudness & `n23` coherence) in `AI,...` (`22,592 B` Flash / `6,504 B` RAM).
   - Host web app converts `zcr` to estimated dominant frequency (`Hz`) and matches against `webapp/soundSignatures.json`, plots blips at `NEAR/MID/FAR` radar radii, tracks monotonic CW/CCW moving sound trails (`_updateMotionTrack`), and renders live 3-channel waveforms + `0–16 kHz` DFT spectrum in the **Waveform & FFT** tab (`waveVisualizer.js`).

---

## 3. Firmware Artifacts & Build Commands

| File | Purpose |
| :--- | :--- |
| `firmware/stm32-360-sound-radar.hex` | Full `10 Hz` real-time 360° radar firmware (Joint 3-pair `NCC` TDOA, `5×` Mic 1 SW gain, `'A'`/`'1'`/`'2'`/`'3'`/`'G'`/`'M'` UART control) |
| `firmware/mic-test.hex` | Stage 1 live mic diagnostic & trimpot/SW-gain tuner (`-DMIC_TEST`) |
| `firmware/motor-test.hex` | Standalone stepper CW/CCW test (`-DMOTOR_TEST`) |
| `webapp/server.mjs` & `webapp/index.html` | Node.js serial bridge & modular Material 3 Expressive Live Web App (`http://127.0.0.1:8080`) |
| `tools/train_tinyml.py` & `Core/Inc/tinyml_model.h` | Noise-augmented `int8` TinyML trainer & exported `8→16→3` weights (`176 B`) |
| `docs/wiring-100uf-0.1uf-layout.png` | Latest wiring schematic (`2 × 100 µF` + `3 × 0.1 µF`, `PB6/PB7` I²C, no keypad) |

### Quick Commands
```bash
# Build full radar firmware
make -j$(nproc) && cp -f build/stm32-360-sound-radar.hex firmware/stm32-360-sound-radar.hex

# Flash full radar firmware
st-flash --reset --format ihex write firmware/stm32-360-sound-radar.hex

# Run Live Web App (auto-reloads on edit)
npm run dev
```

---

## 4. Next Milestones
1. **Stage 2 Validation:** Test `0° / 120° / 240° / 180°` clap accuracy on the `10 Hz` Web App radar (and run `'G'` with a center tone if needed).
2. **Stage 3 Motor Re-Integration:** Connect `ULN2003` + `28BYJ-48` + external `5V` + `100 µF` #2 and send **`M`** (`MOTOR,ON`).
3. **Phase 5 (Completed):** On-chip `8→16→3` `int8` TinyML classifier + `100 ms` tail persistence + sequential episode chaining + Home Security Zones (`22,396 B` Flash / `6,488 B` SRAM).
4. **Fine-Tuning (Optional):** Record `W`-on voice/clink/noise clips and re-run `python3 tools/train_tinyml.py` to specialize `Core/Inc/tinyml_model.h` further.
