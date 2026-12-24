// The two small prints beside the photograph: the flight from the side and from above. They share one
// horizontal axis, like views on a drawing, and the start point and the wind are dragged on them directly.
const INK = "#14213d";
export const RANGE = { along: [-4, 1.2], height: [7, 12], across: [-2.6, 2.6], wind: 20 };
const WIND_KM = 0.1;                                   // km of arrow per m/s
const clamp = (v, a, b) => Math.min(Math.max(v, a), b);

export class Print {
  constructor(canvas, kind, state, onChange) {
    Object.assign(this, { canvas, kind, state, onChange, plan: null, flight: null, t: 0, ok: true });
    this.handles = canvas.parentElement.querySelectorAll("[data-handle]");
    for (const h of this.handles) this.bind(h);
    // drawing sets the canvas size, so it waits for the next frame: inside the callback it would restart the layout
    let due = 0;
    new ResizeObserver(() => { due ||= requestAnimationFrame(() => { due = 0; this.draw(); }); }).observe(canvas.parentElement);
  }
  // km to pixels
  px(along, v) {
    const { w, h } = this, [a, b] = RANGE.along, x = this.left + (along - a) / (b - a) * (w - this.left);
    if (this.kind === "side") return [x, h - 34 - v / 12.6 * (h - 46)];
    const k = (w - this.left) / (b - a);
    return [x, h / 2 + v * k];
  }
  km(x, y) {
    const [a, b] = RANGE.along, along = a + (x - this.left) / (this.w - this.left) * (b - a);
    if (this.kind === "side") return [along, (this.h - 34 - y) / (this.h - 46) * 12.6];
    return [along, (y - this.h / 2) / ((this.w - this.left) / (b - a))];
  }
  bind(el) {
    const move = (x, y, done) => {
      const r = this.canvas.getBoundingClientRect(), [a, v] = this.km(x - r.left, y - r.top), s = this.state;
      if (el.dataset.handle === "wind") {
        const sp = Math.hypot(a, v) / WIND_KM;
        s.wind = sp < 0.5 ? 0 : Math.min(sp, RANGE.wind);
        if (s.wind) s.windDir = Math.atan2(v, a);
      } else {
        s.along = clamp(a, ...RANGE.along);
        if (this.kind === "side") s.height = clamp(v, ...RANGE.height); else s.across = clamp(v, ...RANGE.across);
      }
      this.onChange(done);
    };
    let on = false;
    el.addEventListener("pointerdown", (e) => { on = true; el.setPointerCapture(e.pointerId); el.focus(); e.preventDefault(); });
    el.addEventListener("pointermove", (e) => on && move(e.clientX, e.clientY, false));
    const end = (e) => { if (on) { on = false; move(e.clientX, e.clientY, true); } };
    el.addEventListener("pointerup", end);
    el.addEventListener("pointercancel", () => { on = false; this.onChange(true); });
    el.addEventListener("keydown", (e) => {
      const d = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, -1], ArrowDown: [0, 1] }[e.key], s = this.state;
      if (!d) return;
      e.preventDefault();
      if (el.dataset.handle === "wind") {
        let a = s.wind * Math.cos(s.windDir) + d[0], b = s.wind * Math.sin(s.windDir) + d[1];
        s.wind = Math.min(Math.hypot(a, b), RANGE.wind);
        if (s.wind < 0.3) s.wind = 0; else s.windDir = Math.atan2(b, a);
      } else {
        s.along = clamp(s.along + d[0] * 0.1, ...RANGE.along);
        if (this.kind === "side") s.height = clamp(s.height - d[1] * 0.1, ...RANGE.height); else s.across = clamp(s.across + d[1] * 0.1, ...RANGE.across);
      }
      this.onChange(true);
    });
  }

  draw() {
    const c = this.canvas, r = Math.min(devicePixelRatio, 2), w = (this.w = c.clientWidth), h = (this.h = c.clientHeight);
    if (!w) return;
    if (c.width !== Math.round(w * r) || c.height !== Math.round(h * r)) { c.width = Math.round(w * r); c.height = Math.round(h * r); }
    this.left = 0;
    const g = c.getContext("2d"), side = this.kind === "side", s = this.state;
    g.setTransform(r, 0, 0, r, 0, 0);
    const [padX, padY] = this.px(0, 0);
    if (side) {
      const sky = g.createLinearGradient(0, 0, 0, padY);
      [[0, "#0d1c4a"], [0.45, "#27418a"], [0.78, "#6d79b4"], [0.93, "#d39a92"], [1, "#ffb27a"]].forEach(([p, col]) => sky.addColorStop(p, col));
      g.fillStyle = sky; g.fillRect(0, 0, w, h);
      const sea = g.createLinearGradient(0, padY, 0, h);
      sea.addColorStop(0, "#8d6f86"); sea.addColorStop(0.25, "#2a3966"); sea.addColorStop(1, "#101d44");
      g.fillStyle = sea; g.fillRect(0, padY, w, h - padY);
    } else {
      const sea = g.createLinearGradient(0, 0, w, h);
      sea.addColorStop(0, "#22366f"); sea.addColorStop(1, "#142350");
      g.fillStyle = sea; g.fillRect(0, 0, w, h);
      g.strokeStyle = "rgba(255,255,255,.17)"; g.lineWidth = 1;
      for (const k of [1, 2, 3]) { g.beginPath(); g.arc(padX, padY, k * (this.px(1, 0)[0] - padX), 0, 7); g.stroke(); }
    }
    g.font = "500 11px Archivo, sans-serif";
    g.fillStyle = "rgba(255,255,255,.86)";
    g.strokeStyle = "rgba(255,255,255,.55)";
    g.lineWidth = 1;
    if (side) {
      g.textBaseline = "middle";
      for (let k = 0; k <= 12; k++) {
        const y = Math.round(this.px(0, k)[1]) + 0.5, big = k % 2 === 0;
        g.beginPath(); g.moveTo(0, y); g.lineTo(big ? 9 : 5, y); g.stroke();
        if (big && k) g.fillText(k === 12 ? "12 km up" : String(k), 13, y);
      }
    }
    g.textBaseline = "alphabetic";
    g.textAlign = "center";
    if (side) for (let k = -4; k <= 1; k++) {
      const x = Math.round(this.px(k, 0)[0]) + 0.5;
      g.beginPath(); g.moveTo(x, h); g.lineTo(x, h - 7); g.stroke();
      if (k > -4) g.fillText(k === 0 ? "pad" : `${Math.abs(k)} km`, x, h - 11);
    } else g.fillText("1 km rings", padX - (padX - this.px(-3, 0)[0]) * 0.71, padY + (padX - this.px(-3, 0)[0]) * 0.71 + 14);
    g.textAlign = "left";

    // paths
    const v = (p) => (side ? this.px(p[1] / 1000, p[0] / 1000) : this.px(p[1] / 1000, p[2] / 1000));
    const trace = (pts) => { g.beginPath(); pts.forEach((p, i) => g[i ? "lineTo" : "moveTo"](...v(p))); };
    if (this.plan) {
      g.save();
      g.setLineDash([4, 4]); g.lineWidth = 1.25; g.strokeStyle = this.ok ? "rgba(255,255,255,.8)" : "rgba(255,190,180,.8)";
      trace(this.plan); g.stroke();
      g.restore();
    }
    const f = this.flight;
    if (f) {
      const fall = [], burn = [];
      let now = f.frame(0);
      for (let i = 0; i < f.n; i += 5) { const q = f.frame(i); if (q.t > this.t) break; now = q; (q.burning || burn.length ? burn : fall).push([q.x, q.y, q.z]); }
      if (burn.length) fall.push(burn[0]);
      g.save();
      g.lineCap = g.lineJoin = "round";
      if (fall.length > 1) { trace(fall); g.strokeStyle = "rgba(200,214,255,.95)"; g.lineWidth = 1.75; g.stroke(); }
      if (burn.length > 1) {
        g.globalCompositeOperation = "lighter";
        for (const [lw, col] of [[16, "rgba(255,110,40,.13)"], [9, "rgba(255,130,60,.28)"], [4, "rgba(255,190,110,.9)"], [1.75, "#fff6e0"]]) { trace(burn); g.strokeStyle = col; g.lineWidth = lw; g.stroke(); }
      }
      g.restore();
      const [x, y] = v([now.x, now.y, now.z]);
      g.fillStyle = "#fff"; g.beginPath(); g.arc(x, y, 3.2, 0, 7); g.fill();
    }
    // pad
    g.fillStyle = "#fff";
    if (side) g.fillRect(padX - 7, padY - 1, 14, 2.5);
    else { g.strokeStyle = "#fff"; g.lineWidth = 1.5; g.beginPath(); g.arc(padX, padY, 4.5, 0, 7); g.stroke(); }
    if (!side) {
      const [x, y] = this.px(s.wind * WIND_KM * Math.cos(s.windDir), s.wind * WIND_KM * Math.sin(s.windDir)), d = Math.hypot(x - padX, y - padY);
      if (d > 8) {
        const ux = (x - padX) / d, uy = (y - padY) / d;
        g.strokeStyle = g.fillStyle = "#9fe3ff"; g.lineWidth = 2;
        g.beginPath(); g.moveTo(padX + ux * 6, padY + uy * 6); g.lineTo(x - ux * 9, y - uy * 9); g.stroke();
      }
    }
    for (const el of this.handles) {
      const wind = el.dataset.handle === "wind";
      const [x, y] = wind ? this.px(s.wind * WIND_KM * Math.cos(s.windDir) || 0, s.wind * WIND_KM * Math.sin(s.windDir) || 0) : this.px(s.along, side ? s.height : s.across);
      el.style.transform = `translate(${x}px, ${y}px)`;
      el.style.setProperty("--turn", `${s.windDir}rad`);
      el.classList.toggle("calm", wind && !s.wind);
      el.classList.toggle("flip", x > w - (wind ? 90 : 165));
    }
  }
}
