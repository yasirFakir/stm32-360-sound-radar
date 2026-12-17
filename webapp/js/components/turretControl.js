export function initTurretControl(sendCmd) {
  document.querySelectorAll("[data-cmd]").forEach((btn) => {
    btn.addEventListener("click", () => sendCmd(btn.dataset.cmd));
  });
}

export function renderTurretControl(d) {
  const isListen = d.mode === "LISTEN";
  const btnA = document.getElementById("btnKeyA");
  const btnAText = document.getElementById("btnKeyAText");
  const btnASub = document.getElementById("btnKeyASub");
  if (btnA && btnAText && btnASub) {
    btnA.className = "m3-btn keypad-btn " + (isListen ? "m3-btn-danger" : "m3-btn-filled");
    btnAText.textContent = isListen ? "PAUSE RADAR (A)" : "START LISTENING (A)";
    btnASub.textContent = isListen ? "Stop & return to 0°" : "Activate 360° radar";
  }

  const btnW = document.getElementById("btnKeyW");
  const btnWText = document.getElementById("btnKeyWText");
  const btnWSub = document.getElementById("btnKeyWSub");
  if (btnW && btnWText && btnWSub) {
    const wOn = !!d.waveDump;
    btnW.className = "m3-btn keypad-btn " + (wOn ? "m3-btn-tonal active-teal" : "m3-btn-outlined");
    btnWText.textContent = wOn ? "WAVE DUMP: ON" : "WAVE DUMP: OFF";
    btnWSub.textContent = wOn ? "Streaming 240×3 samples" : "Pause first to toggle";
  }

  const btnM = document.getElementById("btnKeyM");
  const btnMText = document.getElementById("btnKeyMText");
  const btnMSub = document.getElementById("btnKeyMSub");
  if (btnM && btnMText && btnMSub) {
    const mOn = !!d.motorEn;
    btnM.className = "m3-btn keypad-btn " + (mOn ? "m3-btn-tonal active-teal" : "m3-btn-outlined");
    btnMText.textContent = mOn ? "MOTOR: ON" : "MOTOR: OFF";
    btnMSub.textContent = mOn ? "Stepper tracking active" : "Radar-only mode";
  }
}
