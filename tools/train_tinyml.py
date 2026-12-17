#!/usr/bin/env python3
"""
Device-faithful TinyML Trainer & int8 C Header Exporter for STM32F103C6 Sound Radar.

Uses real captured STM32 waveforms (240 samples @ 83.3 kHz, 3 channels) from logs/
plus simulated ambient noise profiles (Quiet Fan, Classroom Chatter, Street/Horn)
and physical acoustic priors to train an 8 -> 16 -> 3 int8 MLP classifier:
  Class 0: CLUTTER   (room noise, echo tails, Mic-1 quantization/EMI spikes)
  Class 1: IMPULSE   (claps, knocks, snaps, sharp impact transients)
  Class 2: SUSTAINED (speech, car horns, continuous tones/alarms)

Zero external dependencies (pure Python 3 stdlib).
Exports: Core/Inc/tinyml_model.h
"""

import glob
import math
import os
import random
import re

WAVE_LEN = 240
SEED = 42

CLASS_NAMES = ["CLUTTER", "IMPULSE", "SUSTAINED"]


def load_real_waveforms(log_pattern="logs/*.log"):
    waves = []
    for path in sorted(glob.glob(log_pattern)):
        cur = None
        with open(path, "r", errors="ignore") as f:
            for raw in f:
                m = re.match(r"^\[[^\]]+\]\s*(.*)$", raw.strip())
                line = m.group(1) if m else raw.strip()
                if line.startswith("WAVE_BEGIN,"):
                    p = line.split(",")
                    if len(p) >= 7:
                        cur = {
                            "ok": int(p[1]),
                            "n12": max(0, min(100, int(p[4]))),
                            "n13": max(0, min(100, int(p[5]))),
                            "n23": max(0, min(100, int(p[6]))),
                            "s": [],
                        }
                elif line.startswith("W,") and cur is not None:
                    p = line.split(",")
                    if len(p) == 4:
                        cur["s"].append((int(p[1]), int(p[2]), int(p[3])))
                elif line.startswith("WAVE_END") and cur is not None:
                    if len(cur["s"]) >= WAVE_LEN:
                        cur["s"] = cur["s"][:WAVE_LEN]
                        waves.append(cur)
                    cur = None
    return waves


def extract_features_int(samples, n12, n13, n23):
    """Bit-exact integer feature extractor matching Core/Src/main.c."""
    n = len(samples)
    pk0 = pk1 = pk2 = 0
    for s0, s1, s2 in samples:
        a0, a1, a2 = abs(s0), abs(s1), abs(s2)
        if a0 > pk0:
            pk0 = a0
        if a1 > pk1:
            pk1 = a1
        if a2 > pk2:
            pk2 = a2

    # Use cleanest 1.0x hardware-gain channel (Mic 2 or Mic 3) for shape features
    ref_idx = 1 if pk1 >= pk2 else 2
    pk_ref = pk1 if ref_idx == 1 else pk2

    sum_abs = 0
    early_abs = 0
    zcr = 0
    diff_sum = 0
    prev = samples[0][ref_idx]
    for i, row in enumerate(samples):
        v = row[ref_idx]
        av = abs(v)
        sum_abs += av
        if i < n // 2:
            early_abs += av
        if i > 0:
            if (v >= 0) != (prev >= 0):
                zcr += 1
            diff_sum += abs(v - prev)
            prev = v

    mean_abs = max(1, sum_abs // n)
    mean_diff = max(0, diff_sum // (n - 1))

    f0_crest = min(1000, (pk_ref * 100) // mean_abs)
    f1_early = min(1000, (early_abs * 1000) // max(1, sum_abs))
    f2_zcr = min(1000, (zcr * 1000) // (n - 1))
    f3_slope = min(1000, (mean_diff * 100) // mean_abs)
    f4_mic1 = min(1000, (pk0 * 1000) // max(1, pk0 + pk1 + pk2))
    f5_n12 = max(0, min(1000, n12 * 10))
    f6_n13 = max(0, min(1000, n13 * 10))
    f7_n23 = max(0, min(1000, n23 * 10))

    return [f0_crest, f1_early, f2_zcr, f3_slope, f4_mic1, f5_n12, f6_n13, f7_n23]


def add_ambient_noise(samples, profile, snr_db, rng):
    """Mixes realistic room/classroom/street ambient noise + Mic-1 5x quantization."""
    pk = max(max(abs(a), abs(b), abs(c)) for a, b, c in samples) or 200
    noise_amp = pk / (10.0 ** (snr_db / 20.0))

    fs = 83333.0
    ph1 = rng.uniform(0, 2 * math.pi)
    ph2 = rng.uniform(0, 2 * math.pi)
    f1 = rng.uniform(90, 180) if profile == "fan" else rng.uniform(350, 900) if profile == "classroom" else rng.uniform(420, 780)
    f2 = f1 * rng.uniform(1.5, 2.3)

    out = []
    lp = [0.0, 0.0, 0.0]
    for i, (s0, s1, s2) in enumerate(samples):
        t = i / fs
        tone = math.sin(2 * math.pi * f1 * t + ph1) + 0.5 * math.sin(2 * math.pi * f2 * t + ph2)
        row = []
        for ch, val in enumerate((s0, s1, s2)):
            w = rng.gauss(0, 1.0)
            lp[ch] = 0.85 * lp[ch] + 0.15 * w
            if profile == "fan":
                n = noise_amp * (0.65 * lp[ch] + 0.35 * tone)
            elif profile == "classroom":
                n = noise_amp * (0.55 * tone + 0.45 * w)
            else:  # street/horn
                n = noise_amp * (0.70 * tone + 0.30 * lp[ch])
            # Mic 1 has 5x software gain -> quantized steps of ~5 ADC counts
            if ch == 0:
                v = int(round((val + n * 1.15) / 5.0) * 5)
            else:
                v = int(round(val + n))
            row.append(max(-2047, min(2047, v)))
        out.append(tuple(row))
    return out


def synth_sustained_wave(rng, amp, freq_hz, snr_db=18):
    """Generate 2.88 ms sustained speech/horn/tone wave across 3 mics with TDOA."""
    fs = 83333.0
    lag12 = rng.randint(-55, 55)
    lag13 = rng.randint(-55, 55)
    ph = rng.uniform(0, 2 * math.pi)
    f2 = freq_hz * rng.uniform(1.8, 2.6)
    samples = []
    for i in range(WAVE_LEN):
        def sig(idx):
            t = idx / fs
            return amp * (0.72 * math.sin(2 * math.pi * freq_hz * t + ph) +
                          0.28 * math.sin(2 * math.pi * f2 * t + ph * 0.7))
        s0 = sig(i) * rng.uniform(0.75, 1.05) + rng.gauss(0, 28)
        s1 = sig(i - lag12) + rng.gauss(0, 12)
        s2 = sig(i - lag13) + rng.gauss(0, 12)
        samples.append((int(s0), int(s1), int(s2)))
    if snr_db < 30:
        samples = add_ambient_noise(samples, rng.choice(["fan", "classroom", "street"]), snr_db, rng)
    n12 = rng.randint(62, 95)
    n13 = rng.randint(62, 95)
    n23 = rng.randint(68, 97)
    return samples, n12, n13, n23


def synth_clutter_wave(rng):
    """Generate Mic-1 noise spike, diffuse ambient rumble, or late echo clutter."""
    mode = rng.choice(["mic1_spike", "ambient", "echo"])
    samples = []
    if mode == "mic1_spike":
        for i in range(WAVE_LEN):
            s0 = int(rng.gauss(0, 140)) + (rng.choice([-450, 450]) if 60 <= i <= 75 else 0)
            s1 = int(rng.gauss(0, 35))
            s2 = int(rng.gauss(0, 35))
            samples.append((s0, s1, s2))
        return samples, rng.randint(5, 32), rng.randint(5, 32), rng.randint(15, 75)
    elif mode == "ambient":
        for i in range(WAVE_LEN):
            s0 = int(rng.gauss(0, 95))
            s1 = int(rng.gauss(0, 75))
            s2 = int(rng.gauss(0, 75))
            samples.append((s0, s1, s2))
        return samples, rng.randint(8, 34), rng.randint(8, 34), rng.randint(10, 45)
    else:
        # Late reverberant tail (energy concentrated in second half, poor spatial lock)
        amp = rng.uniform(180, 500)
        for i in range(WAVE_LEN):
            env = 0.25 if i < WAVE_LEN // 2 else 1.0
            s0 = int(env * amp * math.sin(i * 0.21) + rng.gauss(0, 50))
            s1 = int(env * amp * math.sin(i * 0.19 + 1.1) + rng.gauss(0, 30))
            s2 = int(env * amp * math.sin(i * 0.23 + 2.2) + rng.gauss(0, 30))
            samples.append((s0, s1, s2))
        return samples, rng.randint(15, 38), rng.randint(15, 38), rng.randint(20, 65)


def build_dataset():
    rng = random.Random(SEED)
    real_waves = load_real_waveforms()
    print(f"Loaded {len(real_waves)} real STM32 waveforms from logs/*.log")

    data = []  # (features, label)

    for w in real_waves:
        f = extract_features_int(w["s"], w["n12"], w["n13"], w["n23"])
        if w["ok"] == 0:
            # Real DROPs -> CLUTTER
            label = 0
        else:
            # Separate real HITs by physical transient crest factor:
            # sharp high-crest -> IMPULSE, low-crest sustained -> SUSTAINED
            label = 1 if f[0] >= 285 else 2
        data.append((f, label))

        # Augment real waveforms with simulated Fan / Classroom / Street noise
        for prof in ("fan", "classroom", "street"):
            for snr in (20, 12, 6):
                aug_s = add_ambient_noise(w["s"], prof, snr, rng)
                # Slightly degrade NCC at lower SNR
                drop_n = int((24 - snr) * 0.8)
                n12 = max(5, w["n12"] - rng.randint(0, max(1, drop_n)))
                n13 = max(5, w["n13"] - rng.randint(0, max(1, drop_n)))
                n23 = max(10, w["n23"] - rng.randint(0, max(1, drop_n // 2)))
                data.append((extract_features_int(aug_s, n12, n13, n23), label))

    # Add synthetic SUSTAINED (speech / horn / continuous) & CLUTTER examples so all 3 classes are balanced
    counts = [sum(1 for _, y in data if y == c) for c in range(3)]
    target_per_class = max(counts[1], 400)

    while sum(1 for _, y in data if y == 2) < target_per_class:
        s, n12, n13, n23 = synth_sustained_wave(
            rng,
            amp=rng.uniform(220, 950),
            freq_hz=rng.uniform(180, 1400),
            snr_db=rng.choice([25, 18, 12, 7]),
        )
        data.append((extract_features_int(s, n12, n13, n23), 2))

    while sum(1 for _, y in data if y == 0) < target_per_class:
        s, n12, n13, n23 = synth_clutter_wave(rng)
        data.append((extract_features_int(s, n12, n13, n23), 0))

    rng.shuffle(data)
    final_counts = [sum(1 for _, y in data if y == c) for c in range(3)]
    print(f"Total dataset: {len(data)} samples -> CLUTTER={final_counts[0]}, IMPULSE={final_counts[1]}, SUSTAINED={final_counts[2]}")
    return data


def train_mlp(data):
    rng = random.Random(SEED)
    split = int(len(data) * 0.8)
    train_set = data[:split]
    val_set = data[split:]

    # Compute feature standardization from training set
    n_feat = 8
    means = [sum(x[i] for x, _ in train_set) / len(train_set) for i in range(n_feat)]
    stds = [
        max(1.0, math.sqrt(sum((x[i] - means[i]) ** 2 for x, _ in train_set) / len(train_set)))
        for i in range(n_feat)
    ]

    def norm(x):
        return [(x[i] - means[i]) / stds[i] for i in range(n_feat)]

    H = 16
    C = 3
    w1 = [[rng.gauss(0, 0.35) for _ in range(n_feat)] for _ in range(H)]
    b1 = [0.0 for _ in range(H)]
    w2 = [[rng.gauss(0, 0.35) for _ in range(H)] for _ in range(C)]
    b2 = [0.0 for _ in range(C)]

    lr = 0.025
    l2 = 1e-4
    for epoch in range(45):
        rng.shuffle(train_set)
        for raw_x, y in train_set:
            x = norm(raw_x)
            # Forward
            h_pre = [sum(w1[h][i] * x[i] for i in range(n_feat)) + b1[h] for h in range(H)]
            h = [v if v > 0.0 else 0.0 for v in h_pre]
            logits = [sum(w2[c][k] * h[k] for k in range(H)) + b2[c] for c in range(C)]
            m = max(logits)
            exps = [math.exp(v - m) for v in logits]
            se = sum(exps)
            probs = [e / se for e in exps]

            # Backward
            d_logits = [probs[c] - (1.0 if c == y else 0.0) for c in range(C)]
            d_h = [0.0] * H
            for c in range(C):
                for k in range(H):
                    d_h[k] += d_logits[c] * w2[c][k]
                    w2[c][k] -= lr * (d_logits[c] * h[k] + l2 * w2[c][k])
                b2[c] -= lr * d_logits[c]

            for k in range(H):
                if h_pre[k] > 0.0:
                    g = d_h[k]
                    for i in range(n_feat):
                        w1[k][i] -= lr * (g * x[i] + l2 * w1[k][i])
                    b1[k] -= lr * g
        lr *= 0.96

    # Evaluate float accuracy
    correct_f = 0
    for raw_x, y in val_set:
        x = norm(raw_x)
        h = [max(0.0, sum(w1[k][i] * x[i] for i in range(n_feat)) + b1[k]) for k in range(H)]
        logits = [sum(w2[c][k] * h[k] for k in range(H)) + b2[c] for c in range(C)]
        if logits.index(max(logits)) == y:
            correct_f += 1
    print(f"Float validation accuracy: {correct_f}/{len(val_set)} ({100.0 * correct_f / len(val_set):.1f}%)")

    # Quantize to int8 / fixed-point matching STM32 C inference
    # x_q[i] = clamp(((feat[i] - mean_i) * inv_std_q8[i]) >> 6, -127, 127) => 1.0 std == 4.0 in x_q
    mean_i = [int(round(m)) for m in means]
    inv_std_q8 = [max(1, min(32767, int(round(256.0 / s)))) for s in stds]

    max_w1 = max(abs(v) for row in w1 for v in row) or 1.0
    s_w1 = 127.0 / max_w1
    w1_q = [[max(-127, min(127, int(round(v * s_w1)))) for v in row] for row in w1]
    # Note: x_q is scaled by 4.0, w1_q by s_w1 => b1 scaled by 4.0 * s_w1
    b1_q = [int(round(b1[k] * 4.0 * s_w1)) for k in range(H)]

    max_w2 = max(abs(v) for row in w2 for v in row) or 1.0
    s_w2 = 127.0 / max_w2
    w2_q = [[max(-127, min(127, int(round(v * s_w2)))) for v in row] for row in w2]
    # Hidden is shifted right by 5 (div by 32), so h_q = (acc >> 5) * (s_w1 / 8)
    b2_q = [int(round(b2[c] * (4.0 * s_w1 / 32.0) * s_w2)) for c in range(C)]

    # Verify bit-exact integer C simulation on validation set
    correct_q = 0
    for raw_x, y in val_set:
        xq = [
            max(-127, min(127, ((raw_x[i] - mean_i[i]) * inv_std_q8[i]) >> 6))
            for i in range(n_feat)
        ]
        hq = []
        for k in range(H):
            acc = b1_q[k] + sum(w1_q[k][i] * xq[i] for i in range(n_feat))
            hq.append(0 if acc <= 0 else min(127, acc >> 5))
        logits_q = [b2_q[c] + sum(w2_q[c][k] * hq[k] for k in range(H)) for c in range(C)]
        if logits_q.index(max(logits_q)) == y:
            correct_q += 1
    print(f"Int8  validation accuracy: {correct_q}/{len(val_set)} ({100.0 * correct_q / len(val_set):.1f}%)")

    return mean_i, inv_std_q8, w1_q, b1_q, w2_q, b2_q


def export_header(path, mean_i, inv_std_q8, w1_q, b1_q, w2_q, b2_q):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    lines = [
        "/* Auto-generated by tools/train_tinyml.py — pure-integer int8 MLP (8 -> 16 -> 3) */",
        "#ifndef TINYML_MODEL_H",
        "#define TINYML_MODEL_H",
        "",
        "#include <stdint.h>",
        "",
        "#define TINYML_IN_DIM   8",
        "#define TINYML_HID_DIM  16",
        "#define TINYML_OUT_DIM  3",
        "",
        "#define TINYML_CLS_CLUTTER   0U",
        "#define TINYML_CLS_IMPULSE   1U",
        "#define TINYML_CLS_SUSTAINED 2U",
        "",
        "static const int16_t TINYML_MEAN[TINYML_IN_DIM] = {" + ", ".join(map(str, mean_i)) + "};",
        "static const int16_t TINYML_INV_STD_Q8[TINYML_IN_DIM] = {" + ", ".join(map(str, inv_std_q8)) + "};",
        "",
        "static const int8_t TINYML_W1[TINYML_HID_DIM][TINYML_IN_DIM] = {",
    ]
    for row in w1_q:
        lines.append("  {" + ", ".join(f"{v:4d}" for v in row) + "},")
    lines.append("};")
    lines.append("static const int16_t TINYML_B1[TINYML_HID_DIM] = {" + ", ".join(map(str, b1_q)) + "};")
    lines.append("")
    lines.append("static const int8_t TINYML_W2[TINYML_OUT_DIM][TINYML_HID_DIM] = {")
    for row in w2_q:
        lines.append("  {" + ", ".join(f"{v:4d}" for v in row) + "},")
    lines.append("};")
    lines.append("static const int32_t TINYML_B2[TINYML_OUT_DIM] = {" + ", ".join(map(str, b2_q)) + "};")
    lines.append("")
    lines.append("#endif /* TINYML_MODEL_H */")
    with open(path, "w") as f:
        f.write("\n".join(lines) + "\n")
    print(f"Exported {path} ({16*8 + 3*16} B int8 weights)")


if __name__ == "__main__":
    dataset = build_dataset()
    params = train_mlp(dataset)
    export_header("Core/Inc/tinyml_model.h", *params)
