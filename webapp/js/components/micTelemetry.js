export function renderMicTelemetry(d) {
  const thresh = Math.max(1, d.thresh || 150);
  const maxScale = Math.max(1000, thresh * 3);
  const threshPct = Math.min(100, (thresh / maxScale) * 100);

  for (let i = 0; i < 3; i++) {
    const val = (d.mics && d.mics[i]) || 0;
    const base = (d.base && d.base[i]) || 2048;
    const ok = d.micOk ? d.micOk[i] : 1;
    const pct = Math.min(100, (val / maxScale) * 100);

    const fillEl = document.getElementById(`mic${i}Fill`);
    const threshEl = document.getElementById(`mic${i}Thresh`);
    const valEl = document.getElementById(`mic${i}Val`);
    const okEl = document.getElementById(`mic${i}Ok`);

    if (fillEl) {
      fillEl.style.width = `${pct.toFixed(1)}%`;
      fillEl.classList.toggle("warm", val >= thresh * 0.75 && val < thresh);
      fillEl.classList.toggle("hot", val >= thresh);
      fillEl.closest(".mic-tile")?.classList.toggle("hot", val >= thresh);
    }
    if (threshEl) threshEl.style.left = `${threshPct.toFixed(1)}%`;
    if (valEl) valEl.textContent = `${val} (DC ${base})`;
    if (okEl) {
      okEl.textContent = ok ? "OK" : "FAULT";
      okEl.className = "m3-chip " + (ok ? "success" : "error");
    }
  }

  const dt12 = d.dt12 || 0;
  const dt13 = d.dt13 || 0;
  const e12 = document.getElementById("tdoaDt12");
  const e13 = document.getElementById("tdoaDt13");
  const e23 = document.getElementById("tdoaDt23");
  const thBadge = document.getElementById("learnedThreshBadge");
  if (e12) e12.textContent = dt12;
  if (e13) e13.textContent = dt13;
  if (e23) e23.textContent = dt13 - dt12;
  if (thBadge) thBadge.textContent = `ADAPTIVE TH: ${thresh}`;
}
