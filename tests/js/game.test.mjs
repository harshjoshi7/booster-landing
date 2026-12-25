// Every mission can be landed, and the engine window means what the game says it means: node --test tests/js/game.test.mjs
import { readFileSync } from "node:fs";
import assert from "node:assert";
import { test } from "node:test";
import { Vehicle } from "../../web/js/vehicle.js";
import { MISSIONS } from "../../web/js/missions.js";
import { Pilot, judge, track } from "../../web/js/pilot.js";

const data = JSON.parse(readFileSync(new URL("../../web/data/missions.json", import.meta.url))), veh = new Vehicle();

// help: only the timing is ours. Otherwise a simple stand-in for a player steers at the mark and holds the ring near the inner edge.
function fly(m, help, start) {
  const d = data[m.id], p = new Pilot(veh, track(d.frames, d.stride, veh, { ignite: d.ignite }), m.setup.wind, m.setup.surprise, help);
  while (!p.done) {
    if (!p.ignitions.length && p.window.x < start) p.light();
    if (!help && p.burning && p.tick % 15 === 0) {
      const top = Math.min(Math.max(0.09 * p.base, 5), 45), c = (v) => (Math.abs(v) < 0.15 || p.base < 25 ? 0 : Math.max(-1, Math.min(1, v)));
      p.input = { full: p.window.x < 0.45, y: c(-0.3 * p.s[1] / top), x: c(-0.3 * p.s[2] / top) };
    } else if (!help) p.input.full = p.window.x < 0.45;
    p.step();
  }
  return [p, judge(p.result, m.site, help, d.result)];
}

for (const m of MISSIONS) {
  const start = m.id === "gale" ? 0.12 : 0.2;
  test(`${m.name}: one button lands with two stars`, () => { const [p, j] = fly(m, true, start); assert.deepEqual(j.stars, [true, false, true], JSON.stringify([j.why, p.result])); });
  test(`${m.name}: full control lands`, () => { const [p, j] = fly(m, false, start); assert.ok(j.landed, JSON.stringify([j.why, p.result])); });
  test(`${m.name}: too late is too late`, () => { const [p] = fly(m, true, -0.1); assert.ok(p.result.v_down > 30); });
  test(`${m.name}: too early stops in mid-air`, () => { const [p] = fly(m, true, 1.25); assert.ok(p.stopped.h > 50, String(p.stopped?.h)); });
}
