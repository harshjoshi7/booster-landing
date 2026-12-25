// Engine rumble, wind and a touchdown thump, made from noise. Nothing plays until the first press.
export class Sound {
  constructor() { this.on = true; }
  start() {
    if (this.ctx) return this.ctx.resume();
    const A = window.AudioContext || window.webkitAudioContext;
    if (!A) return;
    const c = (this.ctx = new A()), b = c.createBuffer(1, c.sampleRate * 3, c.sampleRate), d = b.getChannelData(0);
    for (let i = 0, last = 0; i < d.length; i++) { last = 0.985 * last + 0.17 * (Math.random() * 2 - 1); d[i] = last; }
    this.out = c.createGain();
    this.out.connect(c.destination);
    const line = (type, f, q) => {
      const s = c.createBufferSource(), k = c.createBiquadFilter(), g = c.createGain();
      s.buffer = b; s.loop = true; k.type = type; k.frequency.value = f; k.Q.value = q; g.gain.value = 0;
      s.connect(k).connect(g).connect(this.out);
      s.start();
      return { g, k };
    };
    this.engine = line("lowpass", 240, 0.8);
    this.wind = line("bandpass", 700, 0.6);
    this.noise = b;
    this.set(this.on);
  }
  set(on) { this.on = on; if (this.ctx) this.out.gain.setTargetAtTime(on ? 0.9 : 0, this.ctx.currentTime, 0.05); }
  level(engine, wind) {
    if (!this.ctx) return;
    const t = this.ctx.currentTime;
    this.engine.g.gain.setTargetAtTime(engine * 1.1, t, 0.06);
    this.engine.k.frequency.setTargetAtTime(130 + engine * 260, t, 0.1);
    this.wind.g.gain.setTargetAtTime(wind * 0.5, t, 0.15);
    this.wind.k.frequency.setTargetAtTime(300 + wind * 900, t, 0.15);
  }
  thump(size) {
    if (!this.ctx) return;
    const c = this.ctx, s = c.createBufferSource(), k = c.createBiquadFilter(), g = c.createGain(), t = c.currentTime;
    s.buffer = this.noise; k.type = "lowpass"; k.frequency.value = 160 + 500 * size;
    g.gain.setValueAtTime(0.5 + 1.2 * size, t);
    g.gain.exponentialRampToValueAtTime(0.001, t + 0.5 + 2 * size);
    s.connect(k).connect(g).connect(this.out);
    s.start(); s.stop(t + 3);
  }
  tick(f = 880) {
    if (!this.ctx) return;
    const c = this.ctx, o = c.createOscillator(), g = c.createGain(), t = c.currentTime;
    o.frequency.value = f; g.gain.setValueAtTime(0.09, t); g.gain.exponentialRampToValueAtTime(0.001, t + 0.12);
    o.connect(g).connect(this.out); o.start(); o.stop(t + 0.13);
  }
}
