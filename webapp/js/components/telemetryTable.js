let lastHistKey = "";
let lastMiniKey = "";
let lastRawKey = "";

function escapeHtml(s) {
  return String(s).replace(/&/g, "&amp;").replace(/</g, "&lt;").replace(/>/g, "&gt;");
}

export function initTelemetryConsole({ onClear, onCopy, onSendTx, onTabSwitch }) {
  document.querySelectorAll(".sub-tab-btn").forEach((btn) => {
    btn.addEventListener("click", () => {
      document.querySelectorAll(".sub-tab-btn").forEach((b) => b.classList.remove("active"));
      document.querySelectorAll(".tab-panel").forEach((p) => p.classList.remove("active"));
      btn.classList.add("active");
      document.getElementById(btn.dataset.tab)?.classList.add("active");
      lastRawKey = "";
      onTabSwitch?.(btn.dataset.tab);
    });
  });

  document.getElementById("clearLogsBtn")?.addEventListener("click", onClear);
  document.getElementById("copyLogsBtn")?.addEventListener("click", onCopy);
  document.getElementById("txForm")?.addEventListener("submit", (e) => {
    e.preventDefault();
    const input = document.getElementById("txInput");
    const val = input?.value.trim();
    if (val) {
      onSendTx(val);
      input.value = "";
    }
  });
}

export function resetConsoleDiffKeys() {
  lastHistKey = "";
  lastMiniKey = "";
  lastRawKey = "";
}

export function renderDashboardMiniLog(d) {
  const dash = document.getElementById("radarView");
  const container = document.getElementById("dashMiniLog");
  if (!dash || !dash.classList.contains("active") || !container) return;

  const hist = d.history || [];
  const lastH = hist.length ? hist[hist.length - 1] : null;
  const mKey = `${hist.length}|${lastH ? `${lastH.ts}:${lastH.kind}:${lastH.angle ?? ""}:${lastH.aiLabel ?? lastH.detail ?? ""}` : ""}`;
  if (mKey === lastMiniKey) return;
  lastMiniKey = mKey;

  if (!hist.length) {
    container.innerHTML = '<div class="mini-log-row"><span style="opacity:0.65;">Waiting for acoustic or motor events...</span></div>';
    return;
  }

  container.innerHTML = hist.slice(-7).reverse().map((h) => {
    const kindCls = h.kind === "HIT" ? "hit" : h.kind === "DROP" ? "drop" : "motor";
    const angleTxt = h.angle !== undefined ? `${h.angle}°` : "--";
    const label = h.aiLabel || h.aiPattern || h.aiCls;
    const summary = h.kind === "HIT" && label
      ? `${label}${h.zone ? ` · ${h.zone}` : ""}`
      : (h.detail || h.kind);
    return `<div class="mini-log-row ${kindCls}">
      <span><strong>${escapeHtml(h.kind)}</strong> · ${escapeHtml(angleTxt)} · ${escapeHtml(summary)}</span>
      <span style="opacity:0.7;">${escapeHtml(h.ts || "")}</span>
    </div>`;
  }).join("");
}

export function renderTelemetryConsole(d) {
  const logsView = document.getElementById("logsView");
  if (!logsView || !logsView.classList.contains("active")) return;

  const hist = d.history || [];
  const lastH = hist.length ? hist[hist.length - 1] : null;
  const hKey = `${hist.length}|${lastH ? `${lastH.ts}:${lastH.kind}:${lastH.angle ?? ""}:${lastH.chg ?? ""}:${lastH.aiLabel ?? lastH.aiCls ?? ""}` : ""}`;
  if (hKey !== lastHistKey) {
    lastHistKey = hKey;
    const tbody = document.getElementById("eventsTbody");
    if (tbody) {
      if (!hist.length) {
        tbody.innerHTML = '<tr><td colspan="9" style="text-align:center;padding:24px;opacity:0.6;">Waiting for telemetry...</td></tr>';
      } else {
        tbody.innerHTML = hist.slice(-60).reverse().map((h) => {
          let cls = "";
          if (h.kind === "HIT") cls = "success";
          else if (h.kind === "DROP") cls = "error";
          else if (h.kind === "KEY" || h.kind === "MOTOR") cls = "primary";
          const chg = h.chg !== undefined && (h.kind === "HIT" || h.kind === "MOTOR") ? `${h.chg >= 0 ? "+" : ""}${h.chg}°` : "--";
          const label = h.aiLabel || h.aiPattern || h.aiCls;
          const detail = h.kind === "HIT" && label
            ? `${label}${h.prox ? ` [${h.prox}]` : ""}${h.zone ? ` · ${h.zone}` : ""}${h.aiFreqHz ? ` · ~${h.aiFreqHz} Hz` : ""}${h.aiBurst > 1 ? ` (${h.aiBurst}×)` : ""}${h.aiTailPct ? ` · tail ${h.aiTailPct}%` : ""}`
            : (h.detail || "");
          return `<tr>
            <td>${escapeHtml(h.ts || "")}</td>
            <td><span class="m3-chip ${cls}">${escapeHtml(h.kind)}</span></td>
            <td><strong>${h.angle !== undefined ? `${h.angle}°` : "--"}</strong></td>
            <td>${chg}</td>
            <td>${h.dt12 !== undefined ? h.dt12 : "--"}</td>
            <td>${h.dt13 !== undefined ? h.dt13 : "--"}</td>
            <td>${h.asmCyc !== undefined ? h.asmCyc : "--"}</td>
            <td>${h.cCyc !== undefined ? h.cCyc : "--"}</td>
            <td>${escapeHtml(detail)}</td>
          </tr>`;
        }).join("");
      }
    }
  }

  if (d.debugStreamEnabled === false) return;

  const lines = d.rawLines || [];
  const lastR = lines.length ? lines[lines.length - 1] : null;
  const rKey = `${lines.length}|${lastR ? `${lastR.ts}:${lastR.line}` : ""}`;
  if (rKey !== lastRawKey) {
    lastRawKey = rKey;
    const box = document.getElementById("terminalBox");
    if (box) {
      const nearBottom = box.scrollHeight - box.scrollTop - box.clientHeight < 40;
      box.innerHTML = lines.slice(-100).map((entry) => {
        let cls = "";
        if (entry.line.startsWith("DROP")) cls = "drop";
        else if (entry.line.startsWith("STAT")) cls = "stat";
        else if (entry.line.startsWith("KEY") || entry.line.startsWith("[") || entry.line.startsWith("WAVE_") || entry.line.startsWith("AI,")) cls = "key";
        else if (/^-?\d+,/.test(entry.line)) cls = "hit";
        return `<div class="t-line ${cls}">[${escapeHtml(entry.ts)}] ${escapeHtml(entry.line)}</div>`;
      }).join("");
      if (nearBottom) box.scrollTop = box.scrollHeight;
    }
    const cnt = document.getElementById("serialCountBadge");
    if (cnt) cnt.textContent = `${lines.length} LINES`;
  }
}
