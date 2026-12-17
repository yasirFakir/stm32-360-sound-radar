export class RadarCanvas {
  constructor(canvasEl) {
    this.canvas = canvasEl;
    this.ctx = canvasEl.getContext("2d");
    this.needleDeg = 0;
    this.targetNeedleDeg = 0;
    this.blips = [];
    this.motion = { active: false, dir: "", spanDeg: 0, points: [] };
    this.mode = "DISCONNECTED";
    this._raf = null;
  }

  setTarget(deg, mode) {
    this.targetNeedleDeg = deg;
    this.mode = mode;
  }

  addBlip(angle, prox = "MID") {
    const rFrac = prox === "NEAR" ? 0.34 : prox === "FAR" ? 0.86 : 0.62;
    this.blips.push({ angle, rFrac, t: Date.now() });
  }

  setMotion(motion) {
    this.motion = motion || { active: false, dir: "", spanDeg: 0, points: [] };
  }

  clearBlips() {
    this.blips = [];
    this.motion = { active: false, dir: "", spanDeg: 0, points: [] };
  }

  start() {
    const loop = () => {
      this._draw();
      this._raf = requestAnimationFrame(loop);
    };
    loop();
  }

  _cssVar(name) {
    return getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  }

  _draw() {
    const dpr = window.devicePixelRatio || 1;
    const rect = this.canvas.getBoundingClientRect();
    const w = Math.max(260, Math.round(rect.width * dpr));
    const h = w;
    if (this.canvas.width !== w || this.canvas.height !== h) {
      this.canvas.width = w;
      this.canvas.height = h;
    }

    const ctx = this.ctx;
    const cx = w / 2;
    const cy = h / 2;
    const R = w * 0.41;

    const cPrimary = this._cssVar("--md-sys-color-primary") || "#5243C2";
    const cSecondary = this._cssVar("--md-sys-color-secondary") || "#006A60";
    const cTertiary = this._cssVar("--md-sys-color-tertiary") || "#9C4059";
    const cOutline = this._cssVar("--md-sys-color-outline-variant") || "#C7C5D6";
    const cInk = this._cssVar("--md-sys-color-on-surface") || "#1B1B23";
    const cSurface = this._cssVar("--md-sys-color-surface-container-low") || "#F2EFF9";

    ctx.clearRect(0, 0, w, h);

    // Concentric proximity rings (NEAR / MID / FAR)
    const rings = [
      { frac: 0.34, label: "NEAR" },
      { frac: 0.62, label: "MID" },
      { frac: 0.86, label: "FAR" },
      { frac: 1.0, label: "" },
    ];
    for (const ring of rings) {
      ctx.beginPath();
      ctx.arc(cx, cy, R * ring.frac, 0, Math.PI * 2);
      ctx.strokeStyle = cOutline;
      ctx.lineWidth = (ring.frac === 1.0 ? 2 : 1) * dpr;
      ctx.stroke();
      if (ring.label) {
        ctx.fillStyle = cOutline;
        ctx.font = `700 ${8.5 * dpr}px "JetBrains Mono", monospace`;
        ctx.textAlign = "left";
        ctx.fillText(ring.label, cx + 4 * dpr, cy - R * ring.frac + 9 * dpr);
      }
    }

    // Radial spokes every 30 deg
    ctx.font = `700 ${10.5 * dpr}px "JetBrains Mono", monospace`;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    for (let deg = 0; deg < 360; deg += 30) {
      const rad = (deg - 90) * (Math.PI / 180);
      ctx.beginPath();
      ctx.moveTo(cx, cy);
      ctx.lineTo(cx + Math.cos(rad) * R, cy + Math.sin(rad) * R);
      ctx.strokeStyle = deg % 90 === 0 ? cOutline : `${cOutline}66`;
      ctx.lineWidth = 1 * dpr;
      ctx.stroke();

      const lx = cx + Math.cos(rad) * (R + 18 * dpr);
      const ly = cy + Math.sin(rad) * (R + 18 * dpr);
      ctx.fillStyle = deg % 120 === 0 ? cPrimary : cInk;
      ctx.fillText(`${deg}°`, lx, ly);
    }

    // 3-Mic equilateral array markers
    for (const m of [
      { deg: 0, label: "M1" },
      { deg: 120, label: "M3" },
      { deg: 240, label: "M2" },
    ]) {
      const rad = (m.deg - 90) * (Math.PI / 180);
      const mx = cx + Math.cos(rad) * (R * 0.94);
      const my = cy + Math.sin(rad) * (R * 0.94);
      ctx.beginPath();
      ctx.arc(mx, my, 7 * dpr, 0, Math.PI * 2);
      ctx.fillStyle = cSecondary;
      ctx.fill();
      ctx.fillStyle = "#FFFFFF";
      ctx.font = `800 ${7.5 * dpr}px "JetBrains Mono", monospace`;
      ctx.fillText(m.label, mx, my + 0.5 * dpr);
    }

    // Spring-interpolated needle
    let diff = this.targetNeedleDeg - this.needleDeg;
    if (diff > 180) diff -= 360;
    if (diff < -180) diff += 360;
    this.needleDeg = (this.needleDeg + diff * 0.22 + 360) % 360;

    // Smooth Bezier motion trail + directional arrowhead
    const rawPts = this.motion?.points || [];
    if (rawPts.length >= 2) {
      const xy = rawPts.map((p) => {
        const rf = p.rFrac || (p.prox === "NEAR" ? 0.34 : p.prox === "FAR" ? 0.86 : 0.62);
        const rad = (p.angle - 90) * (Math.PI / 180);
        return { x: cx + Math.cos(rad) * (R * rf), y: cy + Math.sin(rad) * (R * rf) };
      });
      ctx.save();
      ctx.lineCap = "round";
      ctx.lineJoin = "round";
      ctx.beginPath();
      ctx.moveTo(xy[0].x, xy[0].y);
      for (let i = 1; i < xy.length - 1; i++) {
        const mx = (xy[i].x + xy[i + 1].x) * 0.5;
        const my = (xy[i].y + xy[i + 1].y) * 0.5;
        ctx.quadraticCurveTo(xy[i].x, xy[i].y, mx, my);
      }
      const tip = xy[xy.length - 1];
      const prev = xy[xy.length - 2];
      ctx.lineTo(tip.x, tip.y);
      ctx.strokeStyle = this.motion.active ? cSecondary : `${cSecondary}66`;
      ctx.lineWidth = (this.motion.active ? 3 : 1.75) * dpr;
      ctx.stroke();

      if (this.motion.active) {
        const ang = Math.atan2(tip.y - prev.y, tip.x - prev.x);
        const head = 9 * dpr;
        ctx.beginPath();
        ctx.moveTo(tip.x, tip.y);
        ctx.lineTo(tip.x - head * Math.cos(ang - 0.45), tip.y - head * Math.sin(ang - 0.45));
        ctx.lineTo(tip.x - head * Math.cos(ang + 0.45), tip.y - head * Math.sin(ang + 0.45));
        ctx.closePath();
        ctx.fillStyle = cSecondary;
        ctx.fill();
      }
      ctx.restore();
    }

    // Fading acoustic blips at proximity radius
    const now = Date.now();
    this.blips = this.blips.filter((b) => now - b.t < 7500);
    for (const b of this.blips) {
      const age = (now - b.t) / 7500;
      const rad = (b.angle - 90) * (Math.PI / 180);
      const rf = b.rFrac || 0.62;
      const bx = cx + Math.cos(rad) * (R * rf);
      const by = cy + Math.sin(rad) * (R * rf);
      ctx.save();
      ctx.globalAlpha = Math.max(0.12, 1 - age);
      ctx.beginPath();
      ctx.arc(bx, by, (10 - age * 4) * dpr, 0, Math.PI * 2);
      ctx.fillStyle = cTertiary;
      ctx.fill();
      ctx.restore();
    }

    // Aim needle + sweep cone
    const nRad = (this.needleDeg - 90) * (Math.PI / 180);
    ctx.save();
    ctx.globalAlpha = this.mode === "LISTEN" ? 0.18 : 0.08;
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.arc(cx, cy, R, nRad - 0.16, nRad + 0.16);
    ctx.closePath();
    ctx.fillStyle = cPrimary;
    ctx.fill();
    ctx.restore();

    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.lineTo(cx + Math.cos(nRad) * (R * 0.88), cy + Math.sin(nRad) * (R * 0.88));
    ctx.strokeStyle = cPrimary;
    ctx.lineWidth = 3.5 * dpr;
    ctx.lineCap = "round";
    ctx.stroke();

    ctx.beginPath();
    ctx.arc(cx, cy, 8 * dpr, 0, Math.PI * 2);
    ctx.fillStyle = cPrimary;
    ctx.fill();
  }
}
