export function initTurretControl(sendCmd) {
  document.querySelectorAll("[data-cmd]").forEach((btn) => {
    btn.addEventListener("click", () => sendCmd(btn.dataset.cmd));
  });
}

export function renderTurretControl(d) {
  const isListen = d.mode === "LISTEN";
  const btnA = document.getElementById("btnKeyA");
  const btnAText = document.getElementById("btnKeyAText");
  if (btnA && btnAText) {
    btnA.className = "m3-btn " + (isListen ? "m3-btn-danger" : "m3-btn-filled");
    btnAText.textContent = isListen ? "PAUSE (A)" : "LISTEN (A)";
  }

  const wOn = !!d.waveDump;
  const btnW = document.getElementById("btnKeyW");
  const btnWText = document.getElementById("btnKeyWText");
  if (btnW && btnWText) {
    btnW.className = "m3-btn " + (wOn ? "m3-toggle-on" : "m3-toggle-off");
    btnWText.textContent = wOn ? "WAVE DUMP: ON (W)" : "WAVE DUMP: OFF (W)";
  }

  const mOn = !!d.motorEn;
  document.querySelectorAll('[data-cmd="M"]').forEach((btnM) => {
    btnM.className = "m3-btn " + (mOn ? "m3-toggle-on" : "m3-toggle-off");
    const txt = btnM.querySelector("#btnKeyMText");
    if (txt) txt.textContent = mOn ? "MOTOR: ON (M)" : "MOTOR: OFF (M)";
    else btnM.textContent = mOn ? "MOTOR: ON (M)" : "MOTOR: OFF (M)";
  });

  const lOn = !!d.laserOn;
  document.querySelectorAll('[data-cmd="L"]:not(.laser-mode-btn)').forEach((btnL) => {
    btnL.className = "m3-btn " + (lOn ? "m3-toggle-laser-on" : "m3-toggle-off");
    btnL.textContent = lOn ? "LASER: ON (L)" : "LASER: OFF (L)";
  });

  const lMode = d.laserMode || (lOn ? "ON" : "AUTO");
  const modeChip = document.getElementById("calLaserModeChip");
  if (modeChip) {
    modeChip.textContent = `LASER: ${lMode}`;
    modeChip.className = "m3-chip " + (lMode === "ON" || lMode === "BLINK" ? "error" : lMode === "AUTO" ? "primary" : "");
  }
}
