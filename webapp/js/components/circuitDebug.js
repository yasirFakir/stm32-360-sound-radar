/**
 * Dedicated Hardware & Circuit Debug Visualizer
 * Only updates DOM attributes when the Hardware Debug panel is visible.
 */
export function renderCircuitDebug(d) {
  const view = document.getElementById("hardwareView");
  if (!view || !view.classList.contains("active")) return;

  const connected = !!d.connected;
  const motorEn = !!d.motorEn;
  const motorDeg = Number(d.motorDeg) || 0;
  const motorDirInv = !!d.motorDirInv;
  const laserOn = !!d.laserOn;
  const laserMode = d.laserMode || (laserOn ? "ON" : "AUTO");
  const mics = d.mics || [0, 0, 0];
  const micOk = d.micOk || [1, 1, 1];
  const base = d.base || [2048, 2048, 2048];
  const thresh = d.thresh || 150;

  // Connection bus & MCU status
  const uartLink = document.getElementById("svgUartLink");
  const uartBox = document.getElementById("svgUartBox");
  const uartDot = document.getElementById("svgUartDot");
  const uartBadge = document.getElementById("svgUartBadge");
  const mcuLed = document.getElementById("svgMcuLed");
  if (uartLink) {
    uartLink.setAttribute("stroke", connected ? "var(--md-sys-color-tertiary)" : "var(--md-sys-color-error)");
    uartLink.setAttribute("stroke-dasharray", connected ? "none" : "6 4");
  }
  if (uartBox) {
    uartBox.setAttribute("stroke", connected ? "var(--md-sys-color-tertiary)" : "var(--md-sys-color-error)");
  }
  if (uartDot) {
    uartDot.setAttribute("fill", connected ? "var(--md-sys-color-tertiary)" : "var(--md-sys-color-error)");
  }
  if (uartBadge) {
    uartBadge.textContent = connected ? `ONLINE (${d.port || "USB"})` : "OFFLINE";
    uartBadge.setAttribute("fill", connected ? "var(--md-sys-color-tertiary)" : "var(--md-sys-color-error)");
  }
  if (mcuLed) {
    mcuLed.setAttribute("fill", connected ? "var(--md-sys-color-tertiary)" : "var(--md-sys-color-outline)");
  }

  // 3x MAX4466 Mic triangular array nodes
  for (let i = 0; i < 3; i++) {
    const ok = connected && micOk[i] !== 0;
    const hot = connected && mics[i] >= thresh;
    const box = document.getElementById(`svgMic${i}Box`);
    const dot = document.getElementById(`svgMic${i}Dot`);
    const line = document.getElementById(`svgMic${i}Line`);
    const txt = document.getElementById(`svgMic${i}Txt`);
    const strokeCol = !connected
      ? "var(--md-sys-color-outline-variant)"
      : !ok
      ? "var(--md-sys-color-error)"
      : hot
      ? "var(--md-sys-color-warning)"
      : "var(--md-sys-color-tertiary)";
    if (box) {
      box.setAttribute("stroke", strokeCol);
      box.setAttribute("stroke-width", hot ? "2.8" : "2");
    }
    if (dot) dot.setAttribute("fill", strokeCol);
    if (line) line.setAttribute("stroke", connected ? strokeCol : "var(--md-sys-color-outline-variant)");
    if (txt) {
      txt.textContent = !connected ? `MIC${i + 1}: --` : ok ? `MIC${i + 1}: ${mics[i]}` : `MIC${i + 1}: FAULT`;
    }
  }

  // Stepper rotor needle & direction indicator (center at 614, 182)
  const rotorNeedle = document.getElementById("svgMotorNeedle");
  const motorBox = document.getElementById("svgMotorBox");
  const motorLink = document.getElementById("svgMotorLink");
  const motorDot = document.getElementById("svgMotorDot");
  const motorTxt = document.getElementById("svgMotorTxt");
  const dirTxt = document.getElementById("svgMotorDirTxt");
  if (rotorNeedle) {
    rotorNeedle.setAttribute("transform", `rotate(${motorDeg} 614 182)`);
    rotorNeedle.setAttribute("stroke", connected && motorEn ? "var(--md-sys-color-primary)" : "var(--md-sys-color-outline)");
  }
  const mCol = !connected
    ? "var(--md-sys-color-outline-variant)"
    : motorEn
    ? "var(--md-sys-color-tertiary)"
    : "var(--md-sys-color-primary)";
  if (motorBox) motorBox.setAttribute("stroke", mCol);
  if (motorLink) motorLink.setAttribute("stroke", mCol);
  if (motorDot) motorDot.setAttribute("fill", connected && motorEn ? "var(--md-sys-color-tertiary)" : "var(--md-sys-color-outline)");
  if (motorTxt) {
    motorTxt.textContent = !connected ? "OFFLINE" : `${motorEn ? "ON" : "OFF"} · ${motorDeg}°`;
  }
  if (dirTxt) {
    const sign = d.lastChgDeg > 0 ? "+" : "";
    dirTxt.textContent = `${motorDirInv ? "REV (CCW)" : "NORM (CW)"} · Δ${sign}${d.lastChgDeg || 0}°`;
  }

  // Laser PB9 + 2N2222 indicator
  const laserBox = document.getElementById("svgLaserBox");
  const laserLink = document.getElementById("svgLaserLink");
  const laserDot = document.getElementById("svgLaserDot");
  const laserBeam = document.getElementById("svgLaserBeam");
  const laserTxt = document.getElementById("svgLaserTxt");
  const lActive = connected && (laserOn || laserMode === "ON" || laserMode === "BLINK");
  const lCol = !connected
    ? "var(--md-sys-color-outline-variant)"
    : lActive
    ? "var(--md-sys-color-error)"
    : "var(--md-sys-color-primary)";
  if (laserBox) laserBox.setAttribute("stroke", lCol);
  if (laserLink) laserLink.setAttribute("stroke", lCol);
  if (laserDot) laserDot.setAttribute("fill", lActive ? "var(--md-sys-color-error)" : connected ? "var(--md-sys-color-tertiary)" : "var(--md-sys-color-outline)");
  if (laserBeam) {
    laserBeam.setAttribute("opacity", lActive ? "1" : "0.15");
    laserBeam.setAttribute("stroke", lActive ? "var(--md-sys-color-error)" : "var(--md-sys-color-outline)");
  }
  if (laserTxt) {
    laserTxt.textContent = !connected ? "LASER: OFFLINE" : `MODE: ${laserMode} · PB9`;
  }

  // Diagnostic KV tiles
  const setText = (id, val) => {
    const el = document.getElementById(id);
    if (el) el.textContent = val;
  };
  setText("hwConnVal", connected ? `ONLINE (${d.port})` : "OFFLINE");
  setText("hwModeVal", d.mode || "DISCONNECTED");
  setText("hwMotorVal", `${motorEn ? "ENERGIZED" : "IDLE"} @ ${motorDeg}° (${motorDirInv ? "REV" : "NORM"})`);
  setText("hwLaserVal", `${laserMode} (${laserOn ? "ACTIVE" : "STANDBY"})`);
  setText("hwSkewVal", `${d.skewUs ?? 2} µs · TH ${thresh}`);
  setText("hwBaseVal", `${base[0]} / ${base[1]} / ${base[2]}`);
}
