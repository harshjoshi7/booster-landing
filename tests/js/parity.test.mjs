// The browser code against the Python code: node --test tests/js/
import { readFileSync } from "node:fs";
import assert from "node:assert";
import { test } from "node:test";
import { loadSolver } from "../../web/js/conic.js";
import { Vehicle } from "../../web/js/vehicle.js";
import { plan, zero_alpha } from "../../web/js/planner.js";
import { Flight } from "../../web/js/flight.js";

const here = (f) => new URL(f, import.meta.url);
const cases = JSON.parse(readFileSync(here("cases.json")));
await loadSolver(readFileSync(here("../../web/vendor/clarabel/clarabel_wasm_bg.wasm")));
const veh = new Vehicle();

cases.plans.forEach((c, i) => test(`plan ${i + 1}`, () => {
  const t0 = performance.now(), p = plan(veh, c.x0, c.wind, { b0: zero_alpha(c.x0, c.wind) });
  console.log(`plan ${i + 1}: Python ${c.ok ? c.fuel.toFixed(3) + " kg" : "no landing"}, browser ${p.ok ? p.fuel.toFixed(3) + " kg" : "no landing"}, ${(performance.now() - t0).toFixed(0)} ms`);
  assert.equal(p.ok, c.ok);
  if (c.ok) assert.ok(Math.abs(p.fuel / c.fuel - 1) < 1e-4, `${p.fuel} against ${c.fuel}`);
}));

cases.flights.forEach((c, i) => test(`flight ${i + 1}`, () => {
  const t0 = performance.now(), r = new Flight(veh, c.x0, c.wind, { truth: c.truth }).run(), e = c.result;
  console.log(`flight ${i + 1}: Python lands ${e.miss.toFixed(3)} m out with ${e.fuel.toFixed(2)} kg used, browser ${r.miss.toFixed(3)} m and ${r.fuel.toFixed(2)} kg, ${(performance.now() - t0).toFixed(0)} ms`);
  assert.ok(Math.hypot(r.y - e.y, r.z - e.z) < 0.5);
  assert.ok(Math.abs(r.fuel / e.fuel - 1) < 5e-3);
}));
