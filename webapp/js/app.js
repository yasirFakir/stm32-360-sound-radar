import { apiCall, connectStream, showToast } from "./api.js";
import { RadarCanvas } from "./components/radarCanvas.js";
import { renderMicTelemetry } from "./components/micTelemetry.js";
import { renderWaveVisualizer } from "./components/waveVisualizer.js";
import { initTurretControl, renderTurretControl } from "./components/turretControl.js";
import {
  initTelemetryConsole,
  renderDashboardMiniLog,
  renderTelemetryConsole,
  resetConsoleDiffKeys,
} from "./components/telemetryTable.js";
import { renderCircuitDebug } from "./components/circuitDebug.js";

const $ = (id) => document.getElementById(id);
const appState = { data: null };
let rafPending = false;

const radar = new RadarCanvas($("radarCanvas"));
radar.start();

// Dark / Light M3 Expressive toggle
const SUN_SVG = '<svg width="18" height="18" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><circle cx="12" cy="12" r="4"/><path d="M12 2v2M12 20v2M4.93 4.93l1.41 1.41M17.66 17.66l1.41 1.41M2 12h2M20 12h2M6.34 17.66l-1.41 1.41M19.07 4.93l-1.41 1.41"/></svg>';
const MOON_SVG = '<svg width="18" height="18" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M21 12.79A9 9 0 1 1 11.21 3 7 7 0 0 0 21 12.79z"/></svg>';

function syncThemeIcon() {
  const isDark = document.documentElement.classList.contains("m3-dark");
  const btn = $("darkToggle");
  if (!btn) return;
  btn.innerHTML = isDark ? SUN_SVG : MOON_SVG;
  btn.title = isDark ? "Switch to Light Mode" : "Switch to Dark Mode";
}

if (localStorage.getItem("m3_dark") === "1") {
  document.documentElement.classList.add("m3-dark");
}
syncThemeIcon();
$("darkToggle")?.addEventListener("click", () => {
  const isDark = document.documentElement.classList.toggle("m3-dark");
  localStorage.setItem("m3_dark", isDark ? "1" : "0");
  syncThemeIcon();
});

async function refreshPorts() {
  const res = await apiCall("/api/ports");
  const sel = $("portSelect");
  if (!sel) return;
  const prev = sel.value;
  sel.innerHTML = "";
  const ports = res.ports || [];
  if (!ports.length) {
    const opt = document.createElement("option");
    opt.value = "";
    opt.textContent = "No USB-TTL port found";
    sel.appendChild(opt);
    return;
  }
  for (const p of ports) {
    const opt = document.createElement("option");
    opt.value = p;
    opt.textContent = p;
    sel.appendChild(opt);
  }
  if (prev && ports.includes(prev)) sel.value = prev;
}

async function sendCmd(cmd) {
  const needsPause = cmd !== "A";
  if (needsPause && appState.data?.mode === "LISTEN") {
    const pRes = await apiCall("/api/command", "POST", { cmd: "A" });
    if (!pRes.ok) {
      showToast(pRes.error || "Failed to pause radar", "error");
      return;
    }
    await new Promise((r) => setTimeout(r, 150));
  }
  if (["1", "2", "3"].includes(cmd) && !appState.data?.motorEn) {
    const mRes = await apiCall("/api/command", "POST", { cmd: "M" });
    if (!mRes.ok) {
      showToast(mRes.error || "Failed to enable motor", "error");
      return;
    }
    await new Promise((r) => setTimeout(r, 80));
  }
  const res = await apiCall("/api/command", "POST", { cmd });
  if (!res.ok) {
    showToast(res.error || "Command failed", "error");
    return false;
  }
  const labels = {
    A: "Toggled Listen / Pause (A)",
    "1": "Aiming Mic 1 (0°)",
    "2": "Aiming Mic 2 (240°)",
    "3": "Aiming Mic 3 (120°)",
    "[": "Jogged CCW -2.6°",
    "]": "Jogged CW +2.6°",
    "<": "Jogged CCW -15°",
    ">": "Jogged CW +15°",
    Z: "Set current position as 0° (Mic 1)",
    R: "Toggled Motor CW/CCW direction",
    L: "Toggled Laser (PB9)",
    O: "Laser Mode: AUTO (3× Hit)",
    B: "Laser Mode: BLINK",
    K: "Laser Mode: OFF",
    W: "Toggled Wave Dump (W)",
    M: "Toggled Motor (M)",
    G: "Calibrating Mic Gains (G)",
  };
  showToast(labels[cmd] || `Sent: ${cmd}`);
  return true;
}

function scheduleRender() {
  if (rafPending || document.hidden) return;
  rafPending = true;
  requestAnimationFrame(() => {
    rafPending = false;
    if (appState.data) renderNow(appState.data);
  });
}

document.addEventListener("visibilitychange", () => {
  if (!document.hidden && appState.data) scheduleRender();
});

function applySnapshot(d) {
  appState.data = d;
  radar.setTarget(d.targetDeg ?? d.motorDeg ?? 0, d.mode);
  scheduleRender();
}

function applyPatch(patch) {
  if (!appState.data) return;
  Object.assign(appState.data, patch);
  radar.setTarget(appState.data.targetDeg ?? appState.data.motorDeg ?? 0, appState.data.mode);
  scheduleRender();
}

function appendRawLine(entry) {
  if (!appState.data || appState.data.debugStreamEnabled === false) return;
  const list = appState.data.rawLines || (appState.data.rawLines = []);
  list.push(entry);
  if (list.length > 120) appState.data.rawLines = list.slice(-120);
  scheduleRender();
}

function renderNow(d) {

  const dot = $("liveDot");
  if (dot) {
    dot.className = "status-dot";
    if (d.mode === "LISTEN") dot.classList.add("listen");
    else if (d.mode === "PAUSED") dot.classList.add("paused");
    else if (d.mode === "ERR") dot.classList.add("err");
  }

  const modeBadge = $("modeBadge");
  if (modeBadge) {
    if (!d.connected) {
      modeBadge.textContent = "OFFLINE";
      modeBadge.className = "m3-chip";
    } else if (d.mode === "LISTEN") {
      modeBadge.textContent = "ONLINE · LISTEN";
      modeBadge.className = "m3-chip success";
    } else if (d.mode === "PAUSED") {
      modeBadge.textContent = "ONLINE · PAUSED";
      modeBadge.className = "m3-chip warning";
    } else if (d.mode === "ERR") {
      modeBadge.textContent = "ONLINE · ERR";
      modeBadge.className = "m3-chip error";
    } else {
      modeBadge.textContent = `ONLINE · ${d.mode || "READY"}`;
      modeBadge.className = "m3-chip primary";
    }
  }

  const connBtn = $("connectBtn");
  const discBtn = $("disconnectBtn");
  if (connBtn) connBtn.disabled = !!d.connected;
  if (discBtn) discBtn.disabled = !d.connected;

  $("kpiBearing").textContent = `${d.targetDeg ?? 0}°`;
  $("kpiMotorSub").textContent = `Motor: ${d.motorEn ? "ON" : "OFF"} · ${d.motorDeg ?? 0}° | Δ ${d.lastChgDeg >= 0 ? "+" : ""}${d.lastChgDeg ?? 0}°`;
  const mBadge = $("motorStatusBadge");
  if (mBadge) {
    mBadge.textContent = d.motorEn ? `MOTOR: ON · ${d.motorDeg ?? 0}°` : "MOTOR: OFF";
    mBadge.className = d.motorEn ? "m3-chip primary" : "m3-chip";
  }
  const calDeg = $("calMotorDeg");
  if (calDeg) calDeg.textContent = `${d.motorDeg ?? 0}°`;
  const calEn = $("calMotorEnChip");
  if (calEn) {
    calEn.textContent = d.motorEn ? "MOTOR: ON" : "MOTOR: OFF";
    calEn.className = d.motorEn ? "m3-chip primary" : "m3-chip";
  }
  const calDir = $("calMotorDirChip");
  if (calDir) {
    calDir.textContent = d.motorDirInv ? "DIR: REVERSED" : "DIR: NORMAL";
    calDir.className = d.motorDirInv ? "m3-chip primary" : "m3-chip";
  }
  $("kpiEvents").textContent = d.events ?? 0;
  $("kpiDrops").textContent = `Drops: ${d.drops ?? 0}`;

  const asmC = d.asmCyc || 0;
  const cC = d.cCyc || 0;
  $("kpiCycles").textContent = asmC ? `${asmC} cyc` : "-- cyc";
  $("kpiSpeedup").textContent = asmC && cC ? `C: ${cC} cyc (${(cC / asmC).toFixed(1)}× faster)` : "ASM vs C benchmark";
  $("kpiSkew").textContent = `${d.skewUs ?? 2} µs`;

  const aiBadge = $("aiClassBadge");
  if (aiBadge) {
    const ai = d.lastAi || {};
    const label = ai.label && ai.label !== "-" ? ai.label : (ai.pattern && ai.pattern !== "-" ? ai.pattern : ai.cls);
    if (label && label !== "-") {
      const fTxt = ai.freqHz ? ` · ~${ai.freqHz} Hz` : "";
      const pTxt = ai.prox ? ` · ${ai.prox}` : "";
      aiBadge.textContent = `${label} (${ai.score || ai.prob}%) · ${ai.zone || ""}${pTxt}${fTxt}`.trim();
      aiBadge.className = "m3-chip " + (
        ai.severity === "CRITICAL" || ai.pattern === "RAPID_IMPACT" ? "error"
        : ai.severity === "WARNING" || ai.cls === "IMPULSE" ? "warning"
        : ai.cls === "SUSTAINED" ? "primary"
        : ""
      );
    } else {
      aiBadge.textContent = "AI: READY";
      aiBadge.className = "m3-chip";
    }
  }

  const streamOn = d.debugStreamEnabled !== false;
  for (const btnId of ["debugStreamBtn", "debugStreamPanelBtn"]) {
    const b = $(btnId);
    if (!b) continue;
    b.className = streamOn ? "pwr-pill on" : "pwr-pill off";
    b.textContent = btnId === "debugStreamBtn"
      ? (streamOn ? "STREAM: ON" : "STREAM: OFF")
      : (streamOn ? "DEBUG STREAM: ON" : "DEBUG STREAM: OFF (POWER SAVE)");
  }
  const hint = $("streamPowerHint");
  if (hint) {
    hint.textContent = streamOn
      ? "Debug stream active — captures raw UART TX/RX lines."
      : "Power-save mode — raw SSE stream & terminal DOM updates paused.";
  }

  renderMicTelemetry(d);
  renderTurretControl(d);
  if ($("motorCalView")?.classList.contains("active")) {
    renderLaserStagedUI();
    renderSoundStagedUI();
  }
  renderDashboardMiniLog(d);
  renderCircuitDebug(d);
  renderTelemetryConsole(d);
  if (d.lastWave && $("logsView")?.classList.contains("active")) {
    renderWaveVisualizer(d.lastWave);
  }
}

$("refreshPortsBtn")?.addEventListener("click", refreshPorts);
$("saveZonesBtn")?.addEventListener("click", async () => {
  const zones = [
    { name: $("zone0")?.value.trim() || "Front Door", start: 315, end: 44 },
    { name: $("zone1")?.value.trim() || "East Window", start: 45, end: 134 },
    { name: $("zone2")?.value.trim() || "South Hallway", start: 135, end: 224 },
    { name: $("zone3")?.value.trim() || "West Window", start: 225, end: 314 },
  ];
  const r = await apiCall("/api/zones", "POST", { zones });
  if (r.ok) showToast("Saved Home Security Zones");
});
$("connectBtn")?.addEventListener("click", async () => {
  const port = $("portSelect")?.value;
  if (!port) return showToast("Select a serial port first", "error");
  const res = await apiCall("/api/connect", "POST", { port, baud: 115200 });
  if (!res.ok) return showToast(res.error || "Connection failed", "error");
  applySnapshot(res.state);
  showToast(`Connected to ${port}`);
});
$("disconnectBtn")?.addEventListener("click", async () => {
  const res = await apiCall("/api/disconnect", "POST", {});
  if (res.ok) applySnapshot(res.state);
  showToast("Disconnected");
});

function switchView(viewId) {
  document.querySelectorAll(".view-tab-btn").forEach((b) => {
    b.classList.toggle("active", b.dataset.view === viewId);
  });
  document.querySelectorAll(".view-panel").forEach((p) => {
    p.classList.toggle("active", p.id === viewId);
  });
  if (appState.data) renderNow(appState.data);
}

document.querySelectorAll(".view-tab-btn").forEach((btn) => {
  btn.addEventListener("click", () => switchView(btn.dataset.view));
});

$("openFullLogsBtn")?.addEventListener("click", () => switchView("logsView"));

async function toggleDebugStream() {
  const next = appState.data?.debugStreamEnabled === false;
  const res = await apiCall("/api/debug-stream", "POST", { enabled: next });
  if (res.ok) {
    applyPatch({ debugStreamEnabled: res.debugStreamEnabled });
    showToast(res.debugStreamEnabled ? "Debug Stream ON" : "Debug Stream OFF (Power Save)");
  }
}
$("debugStreamBtn")?.addEventListener("click", toggleDebugStream);
$("debugStreamPanelBtn")?.addEventListener("click", toggleDebugStream);

// Calibrate sub-tabs (Motor | Laser | Sound)
document.querySelectorAll(".cal-tab-btn").forEach((btn) => {
  btn.addEventListener("click", () => {
    document.querySelectorAll(".cal-tab-btn").forEach((b) => b.classList.remove("active"));
    document.querySelectorAll(".cal-panel").forEach((p) => p.classList.remove("active"));
    btn.classList.add("active");
    document.getElementById(btn.dataset.calTab)?.classList.add("active");
  });
});

let stagedGainsQ8 = null;

function renderLaserStagedUI() {
  const hwMode = appState.data?.laserMode || (appState.data?.laserOn ? "ON" : "AUTO");
  document.querySelectorAll(".laser-mode-btn").forEach((b) => {
    const selected = b.dataset.laserMode === hwMode;
    b.className = "m3-btn laser-mode-btn " + (
      selected ? (hwMode === "ON" || hwMode === "BLINK" ? "m3-toggle-laser-on" : "m3-toggle-on") : "m3-toggle-off"
    );
  });
  const fb = $("calLaserFeedback");
  if (fb) {
    fb.textContent = `Current status: ${hwMode}`;
    fb.className = "m3-chip " + (hwMode === "ON" || hwMode === "BLINK" ? "error" : hwMode === "AUTO" ? "primary" : "");
  }
}

function renderSoundStagedUI() {
  const hwGains = appState.data?.gainQ8 || [1280, 256, 256];
  const activeGains = stagedGainsQ8 || hwGains;
  for (let i = 0; i < 3; i++) {
    const el = $(`gainVal${i}`);
    if (el) el.textContent = `${((activeGains[i] || 256) / 256).toFixed(2)}×`;
  }
  const fb = $("calSoundFeedback");
  if (fb) {
    const dirty = stagedGainsQ8 && stagedGainsQ8.some((v, idx) => v !== hwGains[idx]);
    fb.textContent = dirty ? "Pending changes — click Apply" : "Synced with hardware";
    fb.className = dirty ? "m3-chip warning" : "m3-chip success";
  }
}

document.querySelectorAll(".laser-mode-btn").forEach((btn) => {
  btn.addEventListener("click", async () => {
    const mode = btn.dataset.laserMode || "AUTO";
    const curMode = appState.data?.laserMode || (appState.data?.laserOn ? "ON" : "AUTO");
    if (mode === "ON" && curMode === "ON") {
      renderLaserStagedUI();
      return;
    }
    const cmdMap = { AUTO: "O", ON: "L", BLINK: "B", OFF: "K" };
    const ok = await sendCmd(cmdMap[mode] || "O");
    if (ok) {
      applyPatch({ laserMode: mode, laserOn: mode === "ON" || mode === "BLINK" });
    }
  });
});

$("btnCustomCcw")?.addEventListener("click", () => {
  const deg = Math.max(1, Math.min(360, Number.parseInt($("customDegInput")?.value || "10", 10) || 10));
  sendCmd(`J-${deg}`);
});
$("btnCustomCw")?.addEventListener("click", () => {
  const deg = Math.max(1, Math.min(360, Number.parseInt($("customDegInput")?.value || "10", 10) || 10));
  sendCmd(`J+${deg}`);
});

document.querySelectorAll(".gain-step-btn").forEach((btn) => {
  btn.addEventListener("click", () => {
    const ch = Number.parseInt(btn.dataset.gainCh || "0", 10);
    const delta = Number.parseInt(btn.dataset.gainDelta || "0", 10);
    const base = stagedGainsQ8 ? [...stagedGainsQ8] : [...(appState.data?.gainQ8 || [1280, 256, 256])];
    base[ch] = Math.max(64, Math.min(4096, (base[ch] || 256) + delta));
    stagedGainsQ8 = base;
    renderSoundStagedUI();
  });
});

$("applyGainsBtn")?.addEventListener("click", async () => {
  const target = stagedGainsQ8 || appState.data?.gainQ8 || [1280, 256, 256];
  const fb = $("calSoundFeedback");
  for (let ch = 0; ch < 3; ch++) {
    const ok = await sendCmd(`C${ch},${target[ch]}`);
    if (!ok) {
      if (fb) {
        fb.textContent = "Apply failed — check serial connection";
        fb.className = "m3-chip error";
      }
      return;
    }
    await new Promise((r) => setTimeout(r, 40));
  }
  stagedGainsQ8 = null;
  if (fb) {
    fb.textContent = "Applied & saved to STM32 Flash";
    fb.className = "m3-chip success";
  }
  showToast("Applied Sound Gains to STM32 Flash");
});

initTurretControl(sendCmd);
initTelemetryConsole({
  onClear: async () => {
    const res = await apiCall("/api/clear", "POST", {});
    if (res.ok) {
      resetConsoleDiffKeys();
      radar.clearBlips();
      applySnapshot(res.state);
      showToast("Logs & session file cleared");
    }
  },
  onCopy: async () => {
    const lines = appState.data?.rawLines || [];
    if (!lines.length) return showToast("No logs to copy", "error");
    await navigator.clipboard.writeText(lines.map((l) => `[${l.ts}] ${l.line}`).join("\n"));
    showToast(`Copied ${lines.length} log lines`);
  },
  onSendTx: sendCmd,
  onTabSwitch: () => {
    if (appState.data) renderNow(appState.data);
  },
});

refreshPorts();
connectStream({
  onState: applySnapshot,
  onPatch: applyPatch,
  onRaw: appendRawLine,
  onHit: (rec) => radar.addBlip(rec.angle, appState.data?.lastAi?.prox || "MID"),
  onWave: (w) => {
    if (appState.data) appState.data.lastWave = w;
    if ($("logsView")?.classList.contains("active")) renderWaveVisualizer(w);
  },
  onAlert: () => {},
  onDrop: (d) => showToast(`DROP: ${d.detail}`),
});
