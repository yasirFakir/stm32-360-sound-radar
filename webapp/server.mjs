#!/usr/bin/env node
/**
 * STM32 360 Sound Radar — Zero-Dependency Node.js Live Server & Serial Bridge
 * Run with: npm run dev  (uses `node --watch` + SSE browser auto-reload)
 */

import http from "node:http";
import fs from "node:fs";
import path from "node:path";
import { execFileSync } from "node:child_process";
import { fileURLToPath } from "node:url";

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const WEBAPP_DIR = __dirname;
const ROOT_DIR = path.dirname(WEBAPP_DIR);
const INDEX_PATH = path.join(WEBAPP_DIR, "index.html");
const SIG_DB_PATH = path.join(WEBAPP_DIR, "soundSignatures.json");
const LOG_DIR = path.join(ROOT_DIR, "logs");

function loadSignatureDb() {
  try {
    return JSON.parse(fs.readFileSync(SIG_DB_PATH, "utf8"));
  } catch {
    return [];
  }
}
const SOUND_SIGNATURES = loadSignatureDb();

const HOST = process.env.HOST || "127.0.0.1";
const PORT = Number(process.env.PORT || 8080);

function listSerialPorts() {
  const found = [];
  const devDir = "/dev";
  try {
    for (const name of fs.readdirSync(devDir)) {
      if (name.startsWith("ttyUSB") || name.startsWith("ttyACM")) {
        found.push(path.join(devDir, name));
      }
    }
  } catch {
    // ignore
  }
  const byIdDir = "/dev/serial/by-id";
  try {
    for (const name of fs.readdirSync(byIdDir)) {
      found.push(path.join(byIdDir, name));
    }
  } catch {
    // ignore
  }
  const seen = new Set();
  const out = [];
  for (const p of found.sort()) {
    try {
      const real = fs.realpathSync(p);
      if (!seen.has(real)) {
        seen.add(real);
        out.push(p);
      }
    } catch {
      // ignore
    }
  }
  return out;
}

function nowTimeStr(d = new Date()) {
  const pad = (n, w = 2) => String(n).padStart(w, "0");
  return `${pad(d.getHours())}:${pad(d.getMinutes())}:${pad(d.getSeconds())}`;
}

function nowFullTs(d = new Date()) {
  const pad = (n, w = 2) => String(n).padStart(w, "0");
  return `${d.getFullYear()}-${pad(d.getMonth() + 1)}-${pad(d.getDate())} ${nowTimeStr(d)}.${pad(d.getMilliseconds(), 3)}`;
}

class RadarHub {
  constructor() {
    this.clients = new Set();
    this.serialFd = null;
    this.serialStream = null;
    this.serialBuf = "";
    this.demoTimer = null;
    this.demoEnabled = false;
    this.recentValidHits = [];
    this.motionTrail = [];
    this.waveBuf = null;
    this.lastAlertTime = 0;
    this.lastAlertAngle = -999;
    this.logSessionPath = null;
    this.logLatestPath = path.join(LOG_DIR, "latest_session.log");
    this.state = this._initialState();
  }

  _initialState() {
    return {
      mode: "DISCONNECTED",
      connected: false,
      port: "",
      baud: 115200,
      demo: false,
      motorDeg: 0,
      targetDeg: 0,
      lastChgDeg: 0,
      mics: [0, 0, 0],
      base: [2048, 2048, 2048],
      micOk: [1, 1, 1],
      skewUs: 2,
      thresh: 150,
      events: 0,
      drops: 0,
      dt12: 0,
      dt13: 0,
      asmCyc: 0,
      cCyc: 0,
      lastKey: "-",
      waveDump: false,
      motorEn: false,
      lastAi: { cls: "-", prob: 0, burst: 0, pattern: "-", tailPct: 0, freqHz: 0, label: "-", prox: "MID", proxScore: 50, angle: 0, zone: "-" },
      motion: { active: false, dir: "", spanDeg: 0, points: [] },
      lastWave: null,
      zones: [
        { name: "Front Door", start: 315, end: 44 },
        { name: "East Window", start: 45, end: 134 },
        { name: "South Hallway", start: 135, end: 224 },
        { name: "West Window", start: 225, end: 314 },
      ],
      alert: null,
      history: [],
      rawLines: [],
      updatedAt: Date.now() / 1000,
    };
  }

  snapshot() {
    return structuredClone(this.state);
  }

  broadcast(eventName, payload) {
    const msg = `event: ${eventName}\ndata: ${JSON.stringify(payload)}\n\n`;
    for (const res of this.clients) {
      try {
        res.write(msg);
      } catch {
        this.clients.delete(res);
      }
    }
  }

  _openSessionLogs() {
    fs.mkdirSync(LOG_DIR, { recursive: true });
    const d = new Date();
    const pad = (n) => String(n).padStart(2, "0");
    const stamp = `${d.getFullYear()}${pad(d.getMonth() + 1)}${pad(d.getDate())}_${pad(d.getHours())}${pad(d.getMinutes())}${pad(d.getSeconds())}`;
    this.logSessionPath = path.join(LOG_DIR, `session_${stamp}.log`);
    fs.writeFileSync(this.logLatestPath, "", "utf8");
  }

  _writeSessionLog(line) {
    if (!this.logSessionPath) return;
    const entry = `[${nowFullTs()}] ${line}\n`;
    try {
      fs.appendFileSync(this.logSessionPath, entry, "utf8");
      fs.appendFileSync(this.logLatestPath, entry, "utf8");
    } catch {
      // ignore
    }
  }

  _appendRaw(line) {
    this.state.rawLines.push({ ts: nowTimeStr(), line });
    if (this.state.rawLines.length > 120) {
      this.state.rawLines = this.state.rawLines.slice(-120);
    }
  }

  _appendHistory(rec) {
    this.state.history.push(rec);
    if (this.state.history.length > 120) {
      this.state.history = this.state.history.slice(-120);
    }
  }

  _angleDiffDeg(a, b) {
    const d = Math.abs(a - b) % 360;
    return d > 180 ? 360 - d : d;
  }

  _zoneForAngle(angle) {
    const a = ((angle % 360) + 360) % 360;
    for (const z of this.state.zones || []) {
      if (z.start <= z.end) {
        if (a >= z.start && a <= z.end) return z.name;
      } else {
        if (a >= z.start || a <= z.end) return z.name;
      }
    }
    return `Sector ${a}°`;
  }

  _signedAngleDelta(fromDeg, toDeg) {
    let d = ((toDeg - fromDeg + 540) % 360) - 180;
    return d;
  }

  _updateMotionTrack(angle, prox = "MID", cls = "IMPULSE") {
    if (cls === "CLUTTER") return;
    const now = Date.now() / 1000;
    const rFrac = prox === "NEAR" ? 0.34 : prox === "FAR" ? 0.86 : 0.62;
    this.motionTrail = this.motionTrail.filter((p) => now - p.t <= 7.5);
    const last = this.motionTrail[this.motionTrail.length - 1];

    let smoothAngle = angle;
    let smoothR = rFrac;
    if (last) {
      const step = this._signedAngleDelta(last.angle, angle);
      if (Math.abs(step) < 7) {
        last.t = now;
        last.rFrac = last.rFrac * 0.7 + rFrac * 0.3;
        last.prox = prox;
        return;
      }
      if (Math.abs(step) > 75 && this.motionTrail.length >= 2) {
        // Reject scattered jump instead of zig-zagging the trail
        return;
      }
      // Circular EMA smoothing so jitter doesn't create sharp zig-zags
      smoothAngle = (last.angle + step * 0.45 + 360) % 360;
      smoothR = last.rFrac * 0.65 + rFrac * 0.35;
    }

    this.motionTrail.push({ angle: smoothAngle, rFrac: smoothR, prox, t: now });
    if (this.motionTrail.length > 10) this.motionTrail.shift();

    if (this.motionTrail.length >= 3) {
      const steps = [];
      for (let i = 1; i < this.motionTrail.length; i++) {
        steps.push(this._signedAngleDelta(this.motionTrail[i - 1].angle, this.motionTrail[i].angle));
      }
      const tail2 = steps.slice(-2);
      const allCw = tail2.every((s) => s >= 5);
      const allCcw = tail2.every((s) => s <= -5);
      const netSpan = steps.reduce((a, b) => a + b, 0);
      if ((allCw || allCcw) && Math.abs(netSpan) >= 20) {
        this.state.motion = {
          active: true,
          dir: netSpan >= 0 ? "CW" : "CCW",
          spanDeg: Math.round(Math.abs(netSpan)),
          points: this.motionTrail.map(({ angle: a, rFrac: rf, prox: pr }) => ({ angle: a, rFrac: rf, prox: pr })),
        };
        return;
      }
    }
    this.state.motion = {
      active: false,
      dir: "",
      spanDeg: 0,
      points: this.motionTrail.map(({ angle: a, rFrac: rf, prox: pr }) => ({ angle: a, rFrac: rf, prox: pr })),
    };
  }

  _rangeScore(val, [lo, hi]) {
    if (val >= lo && val <= hi) return 1.0;
    const span = Math.max(20, hi - lo);
    const dist = val < lo ? (lo - val) : (val - hi);
    return Math.max(0, 1.0 - dist / span);
  }

  _identifySoundEvent({ cls, pattern, burst, tailPct, crest, zcr, slope, zone }) {
    const freqHz = Math.round((zcr || 0) * 41.67);
    if (pattern === "ECHO_TAIL") {
      return { id: "room_echo", label: "Room Echo", severity: "SUPPRESSED", freqHz, score: 95 };
    }
    if (cls === "CLUTTER" || pattern === "NOISE") {
      return { id: "clutter", label: "Ambient Clutter", severity: "SUPPRESSED", freqHz, score: 90 };
    }

    let best = { id: cls.toLowerCase(), label: cls, severity: "INFO", freqHz, score: 60 };
    let bestPts = -1;
    const zLow = String(zone || "").toLowerCase();

    for (const sig of SOUND_SIGNATURES) {
      if (sig.minBurst && burst < sig.minBurst) continue;
      let pts = 0;
      if (sig.patterns?.includes(pattern)) pts += 2.0;
      if (sig.cls?.includes(cls)) pts += 1.5;
      pts += 1.6 * this._rangeScore(freqHz, sig.freqHz || [0, 15000]);
      pts += 1.4 * this._rangeScore(crest, sig.crest || [0, 1000]);
      pts += 1.2 * this._rangeScore(slope, sig.slope || [0, 1000]);
      pts += 1.2 * this._rangeScore(tailPct, sig.tailPct || [0, 100]);
      if (Array.isArray(sig.zoneBoost) && sig.zoneBoost.some((k) => zLow.includes(k))) {
        pts += 0.9;
      }
      if (pts > bestPts) {
        bestPts = pts;
        const pct = Math.min(99, Math.max(55, Math.round((pts / 8.9) * 100)));
        best = { id: sig.id, label: sig.label, severity: sig.severity || "INFO", freqHz, score: pct };
      }
    }
    return best;
  }

  _checkAiSecurityAlert(angle, cls, prob, burst, pattern = "", match = null) {
    if (cls === "CLUTTER" || pattern === "ECHO_TAIL" || pattern === "NOISE") return null;
    const now = Date.now() / 1000;
    const zone = this._zoneForAngle(angle);
    const sev = match?.severity || "INFO";
    const label = match?.label || pattern || cls;
    const fTxt = match?.freqHz ? `, ~${match.freqHz} Hz` : "";
    if (sev === "CRITICAL" || pattern === "RAPID_IMPACT" || (cls === "IMPULSE" && burst >= 2)) {
      if (this.lastAlertAngle >= 0 && this._angleDiffDeg(angle, this.lastAlertAngle) <= 35 && now - this.lastAlertTime < 6.0) {
        return null;
      }
      this.lastAlertTime = now;
      this.lastAlertAngle = angle;
      return {
        level: "CRITICAL",
        angle,
        zone,
        cls,
        pattern: pattern || "RAPID_IMPACT",
        prob,
        count: burst,
        ts: nowTimeStr(),
        message: `CRITICAL: Potential ${label} at ${zone} (${angle}°${fTxt}, ${burst}×)`,
      };
    }
    if (sev === "WARNING" || (pattern === "CONTINUOUS" && burst >= 2)) {
      if (this.lastAlertAngle >= 0 && this._angleDiffDeg(angle, this.lastAlertAngle) <= 35 && now - this.lastAlertTime < 8.0) {
        return null;
      }
      this.lastAlertTime = now;
      this.lastAlertAngle = angle;
      return {
        level: "WARNING",
        angle,
        zone,
        cls,
        pattern,
        prob,
        count: burst,
        ts: nowTimeStr(),
        message: `WARNING: ${label} near ${zone} (${angle}°${fTxt})`,
      };
    }
    return null;
  }

  _checkSecurityAlert(angle) {
    const now = Date.now() / 1000;
    this.recentValidHits = this.recentValidHits.filter(([t]) => now - t <= 5.0);
    const matches = this.recentValidHits.filter(([, ang]) => this._angleDiffDeg(ang, angle) <= 25);
    this.recentValidHits.push([now, angle]);
    if (matches.length >= 2) {
      if (this.lastAlertAngle >= 0 && this._angleDiffDeg(angle, this.lastAlertAngle) <= 25 && now - this.lastAlertTime < 8.0) {
        return null;
      }
      this.lastAlertTime = now;
      this.lastAlertAngle = angle;
      const zone = this._zoneForAngle(angle);
      return {
        level: "INFO",
        angle,
        zone,
        count: matches.length + 1,
        ts: nowTimeStr(),
        message: `Acoustic stream locked at ${zone} (${angle}°, ${matches.length + 1}x in 5s)`,
      };
    }
    return null;
  }

  processLine(rawLine) {
    const line = rawLine.trim();
    if (!line) return;

    const nowTs = nowTimeStr();
    this.state.updatedAt = Date.now() / 1000;
    this._writeSessionLog(line);

    if (!line.startsWith("W,")) {
      this._appendRaw(line);
      this.broadcast("raw", { ts: nowTs, line });
    }

    const parts = line.split(",");

    if (line.startsWith("WAVE_BEGIN,") && parts.length >= 7) {
      this.waveBuf = {
        ok: Number.parseInt(parts[1], 10) === 1,
        dt12: Number.parseInt(parts[2], 10) || 0,
        dt13: Number.parseInt(parts[3], 10) || 0,
        n12: Number.parseInt(parts[4], 10) || 0,
        n13: Number.parseInt(parts[5], 10) || 0,
        n23: Number.parseInt(parts[6], 10) || 0,
        samples: [],
        ts: nowTs,
      };
      return;
    }
    if (line.startsWith("W,") && this.waveBuf && parts.length >= 4) {
      this.waveBuf.samples.push([
        Number.parseInt(parts[1], 10) || 0,
        Number.parseInt(parts[2], 10) || 0,
        Number.parseInt(parts[3], 10) || 0,
      ]);
      return;
    }
    if (line.startsWith("WAVE_END") && this.waveBuf) {
      if (this.waveBuf.samples.length >= 32) {
        this.state.lastWave = this.waveBuf;
        this.broadcast("wave", this.waveBuf);
      }
      this.waveBuf = null;
      return;
    }

    if (line.startsWith("STAT,") && parts.length >= 11) {
      const mode = parts[1];
      const mtr = Number.parseInt(parts[2], 10);
      const n0 = Number.parseInt(parts[3], 10);
      const n1 = Number.parseInt(parts[4], 10);
      const n2 = Number.parseInt(parts[5], 10);
      const thresh = Number.parseInt(parts[6], 10);
      const events = Number.parseInt(parts[7], 10);
      const drops = Number.parseInt(parts[8], 10);
      const okStr = (parts[9] || "111").padEnd(3, "1");
      if (![mtr, n0, n1, n2, thresh, events, drops].some(Number.isNaN)) {
        this.state.mode = mode;
        this.state.motorDeg = mtr;
        this.state.mics = [n0, n1, n2];
        this.state.thresh = thresh;
        this.state.events = events;
        this.state.drops = drops;
        this.state.micOk = [okStr[0] === "1" ? 1 : 0, okStr[1] === "1" ? 1 : 0, okStr[2] === "1" ? 1 : 0];
        if (parts.length >= 13) {
          const b0 = Number.parseInt(parts[10], 10);
          const b1 = Number.parseInt(parts[11], 10);
          const b2 = Number.parseInt(parts[12], 10);
          if (![b0, b1, b2].some(Number.isNaN)) this.state.base = [b0, b1, b2];
        }
        this.broadcast("state", this.snapshot());
      }
    } else if (line.startsWith("BASE,") && parts.length >= 4) {
      const b0 = Number.parseInt(parts[1], 10);
      const b1 = Number.parseInt(parts[2], 10);
      const b2 = Number.parseInt(parts[3], 10);
      if (![b0, b1, b2].some(Number.isNaN)) {
        this.state.base = [b0, b1, b2];
        if (parts.length >= 6 && parts[4] === "SKEW_US") {
          const sk = Number.parseInt(parts[5], 10);
          if (!Number.isNaN(sk)) this.state.skewUs = sk;
        }
        this._appendHistory({ ts: nowTs, kind: "BASE", detail: line });
        this.broadcast("state", this.snapshot());
      }
    } else if (line.startsWith("KEY,") && parts.length >= 2) {
      const val = parts[1];
      if (val === "PAUSED") this.state.mode = "PAUSED";
      else if (val === "RESUMED") this.state.mode = "LISTEN";
      else this.state.lastKey = val;
      this._appendHistory({ ts: nowTs, kind: "KEY", key: val, detail: `KEY ${val}` });
      this.broadcast("state", this.snapshot());
    } else if (line.startsWith("WAVE_DUMP,")) {
      this.state.waveDump = line === "WAVE_DUMP,ON";
      this._appendHistory({ ts: nowTs, kind: "KEY", detail: line });
      this.broadcast("state", this.snapshot());
    } else if (line.startsWith("MOTOR,")) {
      this.state.motorEn = line === "MOTOR,ON";
      this._appendHistory({ ts: nowTs, kind: "KEY", detail: line });
      this.broadcast("state", this.snapshot());
    } else if (line.startsWith("MTR_POS,") && parts.length >= 2) {
      const mtr = Number.parseInt(parts[1], 10);
      if (!Number.isNaN(mtr)) {
        this.state.motorDeg = mtr;
        this.state.targetDeg = mtr;
        this.broadcast("state", this.snapshot());
      }
    } else if (line.startsWith("CHG,") && parts.length >= 4) {
      const tgt = Number.parseInt(parts[1], 10);
      const chg = Number.parseInt(parts[2], 10);
      const mtr = Number.parseInt(parts[3], 10);
      if (![tgt, chg, mtr].some(Number.isNaN)) {
        this.state.targetDeg = tgt;
        this.state.lastChgDeg = chg;
        this.state.motorDeg = mtr;
        const last = this.state.history[this.state.history.length - 1];
        if (last && last.kind === "HIT" && last.angle === tgt) last.chg = chg;
        this.broadcast("state", this.snapshot());
      }
    } else if (line.startsWith("AI,") && parts.length >= 6) {
      const angle = Number.parseInt(parts[1], 10);
      const cls = String(parts[3] || "IMPULSE").trim();
      const prob = Number.parseInt(parts[4], 10) || 0;
      const burst = Number.parseInt(parts[5], 10) || 1;
      const pattern = parts.length >= 7 ? String(parts[6] || "").trim() : cls;
      const tailPct = parts.length >= 8 ? (Number.parseInt(parts[7], 10) || 0) : 0;
      const crest = parts.length >= 9 ? (Number.parseInt(parts[8], 10) || 0) : 300;
      const zcr = parts.length >= 10 ? (Number.parseInt(parts[9], 10) || 0) : 35;
      const slope = parts.length >= 11 ? (Number.parseInt(parts[10], 10) || 0) : 12;
      const prox = parts.length >= 12 ? String(parts[11] || "MID").trim() : "MID";
      const proxScore = parts.length >= 13 ? (Number.parseInt(parts[12], 10) || 50) : 50;
      const zone = this._zoneForAngle(Number.isNaN(angle) ? this.state.targetDeg : angle);
      const match = this._identifySoundEvent({ cls, pattern, burst, tailPct, crest, zcr, slope, zone });
      this.state.lastAi = {
        cls,
        prob,
        burst,
        pattern,
        tailPct,
        freqHz: match.freqHz,
        label: match.label,
        severity: match.severity,
        score: match.score,
        prox,
        proxScore,
        angle,
        zone,
      };
      this._updateMotionTrack(angle, prox, cls);
      const lastHist = this.state.history[this.state.history.length - 1];
      if (lastHist && lastHist.kind === "HIT") {
        lastHist.aiCls = cls;
        lastHist.aiProb = prob;
        lastHist.aiBurst = burst;
        lastHist.aiPattern = pattern;
        lastHist.aiTailPct = tailPct;
        lastHist.aiFreqHz = match.freqHz;
        lastHist.aiLabel = match.label;
        lastHist.prox = prox;
        lastHist.proxScore = proxScore;
        lastHist.zone = zone;
      }
      const aiAlert = this._checkAiSecurityAlert(angle, cls, prob, burst, pattern, match);
      if (aiAlert) {
        this.state.alert = aiAlert;
        this.broadcast("alert", aiAlert);
      }
      this.broadcast("state", this.snapshot());
    } else if (line.startsWith("DROP,")) {
      this.state.drops += 1;
      const rec = { ts: nowTs, kind: "DROP", detail: line.slice(5) };
      this._appendHistory(rec);
      this.broadcast("drop", rec);
      this.broadcast("state", this.snapshot());
    } else if (parts.length === 5 && /^-?\d+$/.test(parts[0])) {
      const angle = Number.parseInt(parts[0], 10);
      const dt12 = Number.parseInt(parts[1], 10);
      const dt13 = Number.parseInt(parts[2], 10);
      const asmCyc = Number.parseInt(parts[3], 10);
      const cCyc = Number.parseInt(parts[4], 10);
      if (![angle, dt12, dt13, asmCyc, cCyc].some(Number.isNaN)) {
        this.state.mode = "LISTEN";
        this.state.events += 1;
        this.state.targetDeg = angle;
        this.state.motorDeg = angle;
        this.state.dt12 = dt12;
        this.state.dt13 = dt13;
        this.state.asmCyc = asmCyc;
        this.state.cCyc = cCyc;
        const alert = this._checkSecurityAlert(angle);
        if (alert) {
          this.state.alert = alert;
          this.broadcast("alert", alert);
        }
        const rec = {
          ts: nowTs,
          kind: "HIT",
          angle,
          chg: this.state.lastChgDeg,
          dt12,
          dt13,
          asmCyc,
          cCyc,
        };
        this._appendHistory(rec);
        this.broadcast("hit", rec);
        this.broadcast("state", this.snapshot());
      }
    }
  }

  connectSerial(port, baud = 115200) {
    this.stopDemo();
    this.disconnectSerial();

    execFileSync("stty", [
      "-F", port, String(baud),
      "raw", "-echo", "-echoe", "-echok", "-echoctl", "-echoke",
      "-ixon", "-ixoff", "-crtscts", "min", "1", "time", "0",
    ]);

    const fd = fs.openSync(port, "r+");
    this.serialFd = fd;
    this.serialBuf = "";
    this._openSessionLogs();

    const stream = fs.createReadStream("", { fd, autoClose: false, encoding: "utf8" });
    this.serialStream = stream;

    stream.on("data", (chunk) => {
      this.serialBuf += chunk;
      let idx;
      while ((idx = this.serialBuf.indexOf("\n")) !== -1) {
        const line = this.serialBuf.slice(0, idx);
        this.serialBuf = this.serialBuf.slice(idx + 1);
        this.processLine(line);
      }
    });

    stream.on("error", (err) => {
      this._appendRaw(`[HOST] Serial error: ${err.message}`);
      this.disconnectSerial();
    });

    this.state.connected = true;
    this.state.port = port;
    this.state.baud = baud;
    this.state.demo = false;
    this.state.mode = "PAUSED";
    this.state.waveDump = false;
    this.state.motorEn = false;
    this._appendRaw(`[HOST] Connected to ${port} @ ${baud} baud`);

    const snap = this.snapshot();
    this.broadcast("state", snap);
    return snap;
  }

  disconnectSerial() {
    if (this.serialStream) {
      try { this.serialStream.destroy(); } catch { /* ignore */ }
      this.serialStream = null;
    }
    if (this.serialFd !== null) {
      try { fs.closeSync(this.serialFd); } catch { /* ignore */ }
      this.serialFd = null;
    }
    this.state.connected = false;
    this.state.port = "";
    if (!this.state.demo) this.state.mode = "DISCONNECTED";
    this.broadcast("state", this.snapshot());
  }

  sendCommand(cmd) {
    const clean = (cmd || "").trim();
    if (!clean) return { ok: false, error: "Empty command" };

    if (this.demoEnabled) {
      this._handleDemoCommand(clean);
      return { ok: true, target: "demo", cmd: clean };
    }
    if (this.serialFd === null) {
      return { ok: false, error: "Serial port is not connected" };
    }
    try {
      fs.writeSync(this.serialFd, clean, null, "ascii");
      this._appendRaw(`[TX] ${clean}`);
      this.broadcast("raw", { ts: nowTimeStr(), line: `[TX] ${clean}` });
      return { ok: true, target: "serial", cmd: clean };
    } catch (err) {
      return { ok: false, error: err.message };
    }
  }

  startDemo() {
    this.disconnectSerial();
    this.stopDemo();
    this.demoEnabled = true;
    this.state.demo = true;
    this.state.connected = true;
    this.state.port = "SIMULATOR";
    this.state.mode = "PAUSED";
    this.state.motorDeg = 0;
    this.state.targetDeg = 0;
    this.state.events = 0;
    this.state.drops = 0;
    this._appendRaw("[SIM] Acoustic Simulator started (PAUSED). Click START LISTENING (A).");

    this.demoTimer = setInterval(() => {
      if (!this.demoEnabled) return;
      const mtr = this.state.motorDeg;
      const ev = this.state.events;
      const dr = this.state.drops;
      if (this.state.mode !== "LISTEN") {
        const n = () => 18 + Math.floor(Math.random() * 22);
        this.processLine(`STAT,PAUSED,${mtr},${n()},${n()},${n()},150,${ev},${dr},111,2049,2051,2035`);
        return;
      }
      const r = Math.random();
      if (r < 0.22) {
        const ang = Math.floor(Math.random() * 360);
        const dt12 = Math.floor((Math.random() - 0.5) * 900);
        const dt13 = Math.floor((Math.random() - 0.5) * 900);
        let chg = ang - mtr;
        if (chg > 180) chg -= 360;
        if (chg < -180) chg += 360;
        this.processLine(`${ang},${dt12},${dt13},34,${210 + Math.floor(Math.random() * 55)}`);
        this.processLine(`CHG,${ang},${chg},${ang}`);
        this.processLine(`STAT,LISTEN,${ang},${240 + Math.floor(Math.random() * 400)},${220 + Math.floor(Math.random() * 400)},${230 + Math.floor(Math.random() * 400)},150,${ev + 1},${dr},111,2049,2051,2035`);
      } else if (r < 0.30) {
        this.processLine(`DROP,d12=12,d13=-45,n=22/31/18`);
      } else {
        const n = () => 28 + Math.floor(Math.random() * 50);
        this.processLine(`STAT,LISTEN,${mtr},${n()},${n()},${n()},150,${ev},${dr},111,2049,2051,2035`);
      }
    }, 300);

    const snap = this.snapshot();
    this.broadcast("state", snap);
    return snap;
  }

  stopDemo() {
    this.demoEnabled = false;
    if (this.demoTimer) {
      clearInterval(this.demoTimer);
      this.demoTimer = null;
    }
    this.state.demo = false;
    if (this.serialFd === null) {
      this.state.connected = false;
      this.state.port = "";
      this.state.mode = "DISCONNECTED";
    }
    this.broadcast("state", this.snapshot());
  }

  _handleDemoCommand(cmd) {
    const k = cmd[0].toUpperCase();
    this.processLine(`KEY,${k}`);
    if (k === "A") {
      if (this.state.mode === "LISTEN") {
        this.processLine("KEY,PAUSED");
        this.processLine("MTR_POS,0");
      } else {
        this.processLine("KEY,RESUMED");
      }
    } else if (k === "W") {
      this.processLine(this.state.waveDump ? "WAVE_DUMP,OFF" : "WAVE_DUMP,ON");
    } else if (k === "M") {
      this.processLine(this.state.motorEn ? "MOTOR,OFF" : "MOTOR,ON");
    } else if (k === "1" || k === "2" || k === "3") {
      const target = k === "1" ? 0 : k === "2" ? 240 : 120;
      this.processLine("KEY,PAUSED");
      this.processLine(`MTR_POS,${target}`);
    }
  }

  clearLogs() {
    this.state.history = [];
    this.state.rawLines = [];
    this.state.events = 0;
    this.state.drops = 0;
    this.state.alert = null;
    this.recentValidHits = [];
    if (this.serialFd !== null) this._openSessionLogs();
    const snap = this.snapshot();
    this.broadcast("state", snap);
    return snap;
  }
}

const HUB = new RadarHub();

function readJsonBody(req) {
  return new Promise((resolve) => {
    let body = "";
    req.on("data", (chunk) => { body += chunk; });
    req.on("end", () => {
      try { resolve(body ? JSON.parse(body) : {}); }
      catch { resolve({}); }
    });
  });
}

function sendJson(res, data, status = 200) {
  const body = Buffer.from(JSON.stringify(data), "utf8");
  res.writeHead(status, {
    "Content-Type": "application/json; charset=utf-8",
    "Content-Length": body.length,
    "Cache-Control": "no-store",
  });
  res.end(body);
}

const MIME_TYPES = {
  ".html": "text/html; charset=utf-8",
  ".css": "text/css; charset=utf-8",
  ".js": "application/javascript; charset=utf-8",
  ".mjs": "application/javascript; charset=utf-8",
  ".json": "application/json; charset=utf-8",
  ".svg": "image/svg+xml",
};

const server = http.createServer(async (req, res) => {
  const urlPath = (req.url || "/").split("?")[0];

  if (req.method === "GET") {
    if (urlPath === "/api/ports") {
      sendJson(res, { ports: listSerialPorts() });
      return;
    }
    if (urlPath === "/api/state") {
      sendJson(res, HUB.snapshot());
      return;
    }
    if (urlPath === "/api/stream") {
      res.writeHead(200, {
        "Content-Type": "text/event-stream",
        "Cache-Control": "no-cache",
        "Connection": "keep-alive",
      });
      res.write(`event: state\ndata: ${JSON.stringify(HUB.snapshot())}\n\n`);
      HUB.clients.add(res);
      const keepAlive = setInterval(() => {
        try { res.write(": keepalive\n\n"); } catch { clearInterval(keepAlive); }
      }, 15000);
      req.on("close", () => {
        clearInterval(keepAlive);
        HUB.clients.delete(res);
      });
      return;
    }

    // Serve static files from webapp/ safely
    const relPath = urlPath === "/" ? "index.html" : urlPath.replace(/^\/+/, "");
    const filePath = path.resolve(WEBAPP_DIR, relPath);
    if (!filePath.startsWith(WEBAPP_DIR + path.sep) && filePath !== INDEX_PATH) {
      res.writeHead(403);
      res.end("Forbidden");
      return;
    }
    try {
      const data = fs.readFileSync(filePath);
      const ext = path.extname(filePath).toLowerCase();
      res.writeHead(200, {
        "Content-Type": MIME_TYPES[ext] || "application/octet-stream",
        "Content-Length": data.length,
        "Cache-Control": "no-store",
      });
      res.end(data);
    } catch {
      res.writeHead(404);
      res.end("Not found");
    }
    return;
  }

  if (req.method === "POST") {
    const payload = await readJsonBody(req);
    if (urlPath === "/api/connect") {
      const port = String(payload.port || "").trim();
      const baud = Number(payload.baud || 115200);
      if (!port) return sendJson(res, { ok: false, error: "No serial port specified" }, 400);
      try {
        const state = HUB.connectSerial(port, baud);
        return sendJson(res, { ok: true, state });
      } catch (err) {
        return sendJson(res, { ok: false, error: err.message }, 500);
      }
    }
    if (urlPath === "/api/disconnect") {
      HUB.stopDemo();
      HUB.disconnectSerial();
      return sendJson(res, { ok: true, state: HUB.snapshot() });
    }
    if (urlPath === "/api/demo") {
      const enable = payload.enable !== false;
      const state = enable ? HUB.startDemo() : (HUB.stopDemo(), HUB.snapshot());
      return sendJson(res, { ok: true, state });
    }
    if (urlPath === "/api/command") {
      const resCmd = HUB.sendCommand(String(payload.cmd || ""));
      return sendJson(res, resCmd, resCmd.ok ? 200 : 400);
    }
    if (urlPath === "/api/clear") {
      return sendJson(res, { ok: true, state: HUB.clearLogs() });
    }
    if (urlPath === "/api/zones" && Array.isArray(payload.zones)) {
      HUB.state.zones = payload.zones.slice(0, 8).map((z) => ({
        name: String(z.name || "Zone").slice(0, 28),
        start: Number(z.start) || 0,
        end: Number(z.end) || 0,
      }));
      HUB.broadcast("state", HUB.snapshot());
      return sendJson(res, { ok: true, state: HUB.snapshot() });
    }
  }

  res.writeHead(404);
  res.end("Not found");
});

// Watch webapp/ recursively and auto-reload connected browsers on edit
let reloadDebounce = null;
try {
  fs.watch(WEBAPP_DIR, { recursive: true }, (_evt, fname) => {
    if (fname && fname.endsWith(".mjs")) return;
    clearTimeout(reloadDebounce);
    reloadDebounce = setTimeout(() => {
      HUB.broadcast("reload", { ts: Date.now() });
    }, 80);
  });
} catch {
  // ignore
}

server.listen(PORT, HOST, () => {
  console.log("============================================================");
  console.log("  STM32 360 Sound Radar — Node.js Auto-Reload Web App");
  console.log(`  URL: http://${HOST}:${PORT}`);
  console.log("============================================================");
});
