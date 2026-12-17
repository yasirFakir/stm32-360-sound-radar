import { apiCall, connectStream, showToast } from "./api.js";
import { RadarCanvas } from "./components/radarCanvas.js";
import { renderMicTelemetry } from "./components/micTelemetry.js";
import { renderWaveVisualizer } from "./components/waveVisualizer.js";
import { initTurretControl, renderTurretControl } from "./components/turretControl.js";
import {
  initTelemetryConsole,
  renderTelemetryConsole,
  resetConsoleDiffKeys,
} from "./components/telemetryTable.js";

const $ = (id) => document.getElementById(id);
const appState = { data: null };

const radar = new RadarCanvas($("radarCanvas"));
radar.start();

// Dark / Light M3 Expressive toggle
if (localStorage.getItem("m3_dark") === "1") {
  document.documentElement.classList.add("m3-dark");
}
$("darkToggle")?.addEventListener("click", () => {
  const isDark = document.documentElement.classList.toggle("m3-dark");
  localStorage.setItem("m3_dark", isDark ? "1" : "0");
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
  const res = await apiCall("/api/command", "POST", { cmd });
  if (!res.ok) {
    showToast(res.error || "Command failed", "error");
    return;
  }
  const labels = {
    A: "Toggled Listen / Pause (A)",
    "1": "Aiming Mic 1 (0°)",
    "2": "Aiming Mic 2 (240°)",
    "3": "Aiming Mic 3 (120°)",
    W: "Toggled Wave Dump (W)",
    M: "Toggled Motor (M)",
    G: "Calibrating Mic Gains (G)",
  };
  showToast(labels[cmd] || `Sent: ${cmd}`);
}

function applySnapshot(d) {
  appState.data = d;
  radar.setTarget(d.targetDeg ?? d.motorDeg ?? 0, d.mode);
  radar.setMotion(d.motion);

  const motBadge = $("motionBadge");
  if (motBadge) {
    if (d.motion?.active) {
      motBadge.textContent = `MOVING ${d.motion.dir} (${d.motion.spanDeg}°)`;
      motBadge.className = "m3-chip primary";
    } else {
      motBadge.textContent = "STATIONARY";
      motBadge.className = "m3-chip";
    }
  }

  const dot = $("liveDot");
  if (dot) {
    dot.className = "status-dot";
    if (d.mode === "LISTEN") dot.classList.add("listen");
    else if (d.mode === "PAUSED") dot.classList.add("paused");
    else if (d.mode === "ERR") dot.classList.add("err");
  }

  const modeBadge = $("modeBadge");
  if (modeBadge) {
    modeBadge.textContent = d.mode || "DISCONNECTED";
    modeBadge.className = "m3-chip " + (
      d.mode === "LISTEN" ? "success"
      : d.mode === "PAUSED" ? "warning"
      : d.mode === "ERR" ? "error" : ""
    );
  }

  const portBadge = $("portBadge");
  if (portBadge) {
    portBadge.textContent = d.connected ? (d.demo ? "SIMULATOR" : d.port) : "OFFLINE";
    portBadge.className = "m3-chip " + (d.connected ? "primary" : "");
  }

  const connBtn = $("connectBtn");
  const discBtn = $("disconnectBtn");
  const demoBtn = $("demoBtn");
  if (connBtn) connBtn.disabled = !!(d.connected && !d.demo);
  if (discBtn) discBtn.disabled = !d.connected;
  if (demoBtn) demoBtn.textContent = d.demo ? "STOP DEMO" : "START DEMO";

  $("kpiBearing").textContent = `${d.targetDeg ?? 0}°`;
  $("kpiMotorSub").textContent = `Motor: ${d.motorDeg ?? 0}° | Δ ${d.lastChgDeg >= 0 ? "+" : ""}${d.lastChgDeg ?? 0}°`;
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

  renderMicTelemetry(d);
  renderTurretControl(d);
  renderTelemetryConsole(d);
  if (d.lastWave) renderWaveVisualizer(d.lastWave);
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
$("demoBtn")?.addEventListener("click", async () => {
  const enable = !(appState.data && appState.data.demo);
  const res = await apiCall("/api/demo", "POST", { enable });
  if (res.ok) applySnapshot(res.state);
});

document.querySelectorAll(".view-tab-btn").forEach((btn) => {
  btn.addEventListener("click", () => {
    document.querySelectorAll(".view-tab-btn").forEach((b) => b.classList.remove("active"));
    document.querySelectorAll(".view-panel").forEach((p) => p.classList.remove("active"));
    btn.classList.add("active");
    document.getElementById(btn.dataset.view)?.classList.add("active");
  });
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
});

refreshPorts();
connectStream({
  onState: applySnapshot,
  onHit: (rec) => radar.addBlip(rec.angle, appState.data?.lastAi?.prox || "MID"),
  onWave: (w) => renderWaveVisualizer(w),
  onAlert: () => {},
  onDrop: (d) => showToast(`DROP: ${d.detail}`),
});
