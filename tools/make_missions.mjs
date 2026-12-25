// Flies the computer's landing for every mission and stores it, so that the game starts at once and needs no solver.
// Run: node tools/make_missions.mjs
import { readFile, writeFile } from "node:fs/promises";
import { loadSolver } from "../web/js/conic.js";
import { request } from "../web/js/service.js";
import { MISSIONS } from "../web/js/missions.js";

const web = new URL("../web/", import.meta.url);
await loadSolver(await readFile(new URL("vendor/clarabel/clarabel_wasm_bg.wasm", web)));
const r4 = (v) => +v.toPrecision(6), EVERY = 5;          // keep every fifth step (0.1 s)

const out = {};
let id = 0;
for (const m of MISSIONS) {
  const o = m.setup;
  const d = await new Promise((done, fail) => {
    let plan;
    request({ id: ++id, rocket: "falcon", engines: 9, throttle: 0.57, tilt: 20 * Math.PI / 180, propellant: o.propellant * 1000, height: o.height * 1000,
      along: o.along * 1000, across: o.across * 1000, wind: o.wind, surprise: o.surprise }, (a) => {
      if (a.kind === "plan") plan = a;
      if (a.kind === "flight") done({ ...a, plan });
      if (a.kind === "nolanding" || a.kind === "error") fail(new Error(`${m.id}: ${JSON.stringify(a)}`));
    });
  });
  const n = d.frames.length / d.stride, rows = [];
  for (let i = 0; i < n; i += EVERY) rows.push(...Array.from(d.frames.slice(i * d.stride, (i + 1) * d.stride), r4));
  if ((n - 1) % EVERY) rows.push(...Array.from(d.frames.slice((n - 1) * d.stride), r4));
  const p = d.plan.plan, path = [...(p.xc || []), ...p.xb].map((x) => [0, 1, 2].map((i) => Math.round(x[i] * 10) / 10));
  out[m.id] = { stride: d.stride, frames: rows, ignite: r4(d.ignite), result: Object.fromEntries(Object.entries(d.result).map(([k, v]) => [k, r4(v)])), look: d.plan.look, mass: d.plan.mass, path };
  const k = Math.round(d.ignite / 0.02) * d.stride, f = d.frames;
  console.log(m.id, "ignite", d.ignite.toFixed(1), "s at", f[k + 1].toFixed(0), "m,", (-f[k + 4]).toFixed(0), "m/s; side", f[k + 2].toFixed(0), f[k + 3].toFixed(0), "vside", f[k + 5].toFixed(0), f[k + 6].toFixed(0),
    "| miss", d.result.miss.toFixed(1), "down", d.result.v_down.toFixed(1), "fuel", d.result.fuel.toFixed(0), "left", d.result.left.toFixed(0));
}
await writeFile(new URL("data/missions.json", web), JSON.stringify(out));
