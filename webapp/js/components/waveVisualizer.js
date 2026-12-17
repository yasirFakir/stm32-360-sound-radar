export function renderWaveVisualizer(wave) {
  const waveCanvas = document.getElementById("waveCanvas");
  const fftCanvas = document.getElementById("fftCanvas");
  const metaEl = document.getElementById("waveMetaBadge");
  if (!waveCanvas || !fftCanvas) return;

  if (!wave || !Array.isArray(wave.samples) || wave.samples.length < 16) {
    if (metaEl) metaEl.textContent = "Toggle WAVE DUMP (W) ON in PAUSED mode to inspect waveforms";
    return;
  }

  const samples = wave.samples;
  const N = samples.length;
  const dpr = window.devicePixelRatio || 1;
  const cs = getComputedStyle(document.documentElement);
  const cSurface = cs.getPropertyValue("--md-sys-color-surface-container-low").trim() || "#F2EFF9";
  const cOutline = cs.getPropertyValue("--md-sys-color-outline-variant").trim() || "#C7C5D6";
  const cInk = cs.getPropertyValue("--md-sys-color-on-surface").trim() || "#1B1B23";
  const colors = [
    cs.getPropertyValue("--md-sys-color-primary").trim() || "#415B76",
    cs.getPropertyValue("--md-sys-color-secondary").trim() || "#3A6B62",
    cs.getPropertyValue("--md-sys-color-tertiary").trim() || "#9C5B40",
  ];

  // 1. Time-domain 3-channel waveform
  const wRect = waveCanvas.getBoundingClientRect();
  const ww = Math.max(300, Math.round((wRect.width || 600) * dpr));
  const wh = Math.round(180 * dpr);
  waveCanvas.width = ww;
  waveCanvas.height = wh;
  const wctx = waveCanvas.getContext("2d");
  wctx.fillStyle = cSurface;
  wctx.fillRect(0, 0, ww, wh);
  wctx.strokeStyle = cOutline;
  wctx.lineWidth = 1 * dpr;
  wctx.beginPath();
  wctx.moveTo(0, wh / 2);
  wctx.lineTo(ww, wh / 2);
  wctx.stroke();

  let maxAbs = 100;
  for (const row of samples) {
    for (let ch = 0; ch < 3; ch++) {
      const a = Math.abs(row[ch] || 0);
      if (a > maxAbs) maxAbs = a;
    }
  }

  for (let ch = 0; ch < 3; ch++) {
    wctx.beginPath();
    for (let i = 0; i < N; i++) {
      const x = (i / (N - 1)) * ww;
      const y = wh / 2 - ((samples[i][ch] || 0) / maxAbs) * (wh * 0.42);
      if (i === 0) wctx.moveTo(x, y);
      else wctx.lineTo(x, y);
    }
    wctx.strokeStyle = colors[ch];
    wctx.lineWidth = 1.6 * dpr;
    wctx.stroke();
  }

  // 2. Spectrum (0..16 kHz DFT on cleanest 1.0x channel: Mic 2 or Mic 3)
  let pk1 = 0, pk2 = 0;
  for (const row of samples) {
    pk1 = Math.max(pk1, Math.abs(row[1] || 0));
    pk2 = Math.max(pk2, Math.abs(row[2] || 0));
  }
  const refCh = pk1 >= pk2 ? 1 : 2;
  const fs = 83333;
  const numBins = 48; // 333 Hz .. 16 kHz
  const mags = [];
  let maxMag = 1e-6;
  let peakHz = 0;
  for (let b = 1; b <= numBins; b++) {
    const hz = b * 333;
    const w = (2 * Math.PI * hz) / fs;
    let re = 0, im = 0;
    for (let i = 0; i < N; i++) {
      const v = samples[i][refCh] || 0;
      re += v * Math.cos(w * i);
      im -= v * Math.sin(w * i);
    }
    const mag = Math.hypot(re, im);
    mags.push({ hz, mag });
    if (mag > maxMag) {
      maxMag = mag;
      peakHz = hz;
    }
  }

  const fRect = fftCanvas.getBoundingClientRect();
  const fw = Math.max(300, Math.round((fRect.width || 600) * dpr));
  const fh = Math.round(140 * dpr);
  fftCanvas.width = fw;
  fftCanvas.height = fh;
  const fctx = fftCanvas.getContext("2d");
  fctx.fillStyle = cSurface;
  fctx.fillRect(0, 0, fw, fh);

  const barW = fw / mags.length;
  mags.forEach((m, idx) => {
    const bh = (m.mag / maxMag) * (fh - 24 * dpr);
    fctx.fillStyle = m.hz === peakHz ? colors[2] : colors[0];
    fctx.fillRect(idx * barW + 1, fh - 16 * dpr - bh, Math.max(2, barW - 2), bh);
  });

  fctx.fillStyle = cInk;
  fctx.font = `700 ${9.5 * dpr}px "JetBrains Mono", monospace`;
  fctx.fillText(`Peak ≈ ${peakHz} Hz (Mic ${refCh + 1})`, 8 * dpr, 13 * dpr);
  fctx.fillText("0 kHz", 6 * dpr, fh - 4 * dpr);
  fctx.fillText("8 kHz", fw * 0.48, fh - 4 * dpr);
  fctx.fillText("16 kHz", fw - 42 * dpr, fh - 4 * dpr);

  if (metaEl) {
    metaEl.textContent = `${wave.ok ? "HIT" : "DROP"} · ${N} samples @ 83.3 kHz · n=${wave.n12}/${wave.n13}/${wave.n23} · Peak ≈ ${peakHz} Hz`;
  }
}
