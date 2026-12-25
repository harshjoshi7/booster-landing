import { Photograph } from "./scene.js";
import { Print } from "./prints.js";

const $ = (id) => document.getElementById(id);
const fmt = (v, d = 0) => v.toLocaleString("en-GB", { minimumFractionDigits: d, maximumFractionDigits: d });
const OWN_FILE = "data/two_stage_hydrolox.json";
const SOFT = 6;                                        // m/s, touchdown faster than this is called a crash (assumption)

const S = { along: -1, height: 10, across: 0.1, wind: 5, windDir: 1.2, propellant: 5.3, throttle: 57, tilt: 20, surprise: 2, rocket: "falcon", engines: 9, cfg: null, site: "ship", view: "tripod" };
// Without 3D graphics the plan, the two small prints and the numbers still work, so the photograph becomes a stand-in.
function makePhoto() {
  try {
    return new Photograph($("view"));
  } catch (e) {
    console.warn("No 3D view:", e.message);
    $("no3d").hidden = false;
    return Object.fromEntries(["build", "setPlan", "setFlight", "setSite", "draw", "drawEmpty", "landings", "resize"].map((k) => [k, () => {}]).concat([["orbit", {}]]));
  }
}
const photo = makePhoto();
const change = (done) => { labels(); prints.forEach((p) => p.draw()); if (done) ask(); else later(); };
const prints = [new Print($("side"), "side", S, change), new Print($("above"), "above", S, change)];

// The planner runs in a worker. Some previews block workers: then it runs on this page instead, which only means
// that the page pauses while it plans.
let worker = null, here = null, pending = null, alive = false;
function send(m) {
  pending = m;
  if (here) here.then((s) => s.request(m, (d) => receive(d)), (e) => receive({ id: m.id, kind: "error", engine: true, message: String(e?.message || e) }));
  else worker.postMessage(m);
}
function runHere() {
  if (here || alive) return;
  worker?.terminate();
  here = import("./service.js");
  if (pending) send(pending);
}
try {
  worker = new Worker(new URL("./worker.js", import.meta.url), { type: "module" });
  worker.onmessage = ({ data }) => { alive = true; if (data.kind !== "hello") receive(data); };
  worker.onerror = (e) => {
    e.preventDefault();
    if (alive) receive({ id, kind: "error", engine: true, message: e.message || "the background worker stopped" });
    else runHere();
  };
  setTimeout(runHere, 8000);
} catch { runHere(); }

let goodCfg = null, id = 0, flight = null, plan = null, facts = null, playing = false, t = 0, last = 0, timer = 0, stale = true;
let still = matchMedia("(prefers-reduced-motion: reduce)").matches;

function later() { clearTimeout(timer); timer = setTimeout(ask, 180); }
function ask() {
  clearTimeout(timer);
  stale = true;
  $("wait").textContent = "Looking for a landing…";
  $("wait").hidden = false;
  send({ id: ++id, ...request() });
}
function request() {
  return { rocket: S.rocket, engines: S.engines, cfg: S.cfg, throttle: S.throttle / 100, tilt: S.tilt * Math.PI / 180,
    propellant: S.propellant * 1000, height: S.height * 1000, along: S.along * 1000, across: S.across * 1000, wind: [S.wind, S.windDir], surprise: S.surprise };
}

function labels() {
  $("tagSide").textContent = `${fmt(S.height, 1)} km up, ${fmt(Math.hypot(S.along, S.across), 1)} km out`;
  $("tagWind").textContent = S.wind ? `${fmt(S.wind)} m/s wind` : "no wind";
  const own = S.rocket === "own" && facts?.own;
  $("oPropellant").textContent = own ? `${fmt(S.propellant * facts.look.m_dry / 22200, 1)} t` : `${fmt(S.propellant, 1)} t`;
  $("oThrottle").textContent = `${S.throttle}%`;
  $("oTilt").textContent = `${S.tilt}°`;
  $("oSurprise").textContent = `${fmt(S.surprise, 1)} m/s`;
  for (const k of ["propellant", "throttle", "tilt", "surprise"]) $(k).value = S[k];
}

function wrap(d) {
  const { frames: a, stride: k } = d, n = a.length / k;
  const m0 = a[14], m1 = a[(n - 1) * k + 14], full = Math.max(...Array.from({ length: Math.ceil(n / 10) }, (_, i) => a[i * 10 * k + 15]));
  return { n, end: a[(n - 1) * k], result: d.result, ignite: d.ignite,
    frame(i) {
      const o = i * k, m = a[o + 14];
      return { t: a[o], x: a[o + 1], y: a[o + 2], z: a[o + 3], v: [a[o + 4], a[o + 5], a[o + 6]], q: [a[o + 7], a[o + 8], a[o + 9], a[o + 10]], m,
        cg: facts.cg(m), level: full ? a[o + 15] / full : 0, gimbal: [a[o + 16], a[o + 17]], fin: [a[o + 18], a[o + 19]], burning: a[o + 20] > 0 && a[o + 15] > 0, replans: a[o + 21] };
    },
    at(t) { return this.frame(Math.min(Math.max(Math.round(t / 0.02), 0), n - 1)); } };
}

function receive(d) {
  if (d.id !== id) return;
  if (d.kind === "plan") {
    const l = d.look, xd = 0.28 * l.x_base + 0.72 * l.length / 2;
    plan = d.plan;
    facts = { ...d, cg: (m) => (l.m_dry * xd + (m - l.m_dry) * l.x_prop) / m };
    if (d.own) goodCfg = S.cfg;
    photo.build({ length: l.length, diameter: l.diameter, legs_span: l.legs_span, engines: l.engines });
    const path = [...(plan.xc || []), ...plan.xb].map((x) => [x[0], x[1], x[2]]);
    for (const p of prints) { p.plan = path; p.ok = plan.ok; p.flight = null; }
    photo.setPlan(path);
    labels();
    if (plan.ok) $("wait").textContent = "Flying it…";
    else {
      flight = null;
      photo.setFlight(null);
      verdict("No landing meets these limits", "The planner is checking what would help.", "", true);
      $("wait").textContent = "No landing";
      $("replay").disabled = $("take").disabled = true;
      $("stamp").textContent = "";
      setPlaying(false);
      show();
    }
    drawLimits();
    prints.forEach((p) => p.draw());
  } else if (d.kind === "nolanding") {
    verdict("No landing meets these limits", d.fixes.length ? `${d.fixes.length > 1 ? "Any one of these" : "This"} would make one possible: ${d.fixes.join(", ")}.` : "None of the single changes tried here is enough. Move the start closer, or give it more propellant and tilt together.",
      `Lowest thrust is ${fmt(facts.tw, 1)} times the empty weight${facts.tw > 1 ? ", so it cannot hover." : "."}`, true);
  } else if (d.kind === "flight") {
    flight = wrap(d);
    photo.setFlight(flight);
    for (const p of prints) p.flight = flight;
    stale = false;
    $("wait").hidden = true;
    $("replay").disabled = $("take").disabled = false;
    raw = d;
    if (!playing) t = flight.end;
    t = Math.min(t, flight.end);
    report();
    drawLimits();
    show();
  } else if (d.kind === "error" && d.engine) {
    verdict("The planner could not run here", "Open the page in a normal browser window such as Chrome, Edge or Firefox. A preview pane may block what it needs.", `The browser said: ${d.message}`, true);
    $("wait").hidden = true;
  } else if (d.kind === "error") {
    S.cfg = goodCfg || S.cfg;
    verdict("That rocket cannot be read", d.message[0].toUpperCase() + d.message.slice(1) + ".", "Use a configuration file from the rocket sizing project.", true);
    $("wait").hidden = true;
  }
}

function verdict(title, detail, more, bad) {
  $("verdict").textContent = title;
  $("detail").textContent = detail;
  $("more").textContent = more;
  $("verdict").parentElement.classList.toggle("bad", bad);
}

function report() {
  const r = flight.result, soft = r.v_down < SOFT && r.tilt < 12 && r.v_side < 4, on = r.miss < (S.site === "ship" ? 17 : 34), used = r.fuel / 1000, had = r.fuel / 1000 + r.left / 1000;
  const lit = flight.at(flight.ignite), head = !soft ? `Hits the ${S.site === "ship" ? "deck" : "pad"} at ${fmt(r.v_down, 0)} m/s` : on ? `Lands ${fmt(r.miss, 1)} m from the centre` : `Comes down softly, ${fmt(r.miss, 0)} m off the centre`;
  const big = used > 1 ? [used, had, "t", 2] : [r.fuel, r.fuel + r.left, "kg", 0];
  let more = `Touchdown ${fmt(r.v_down, 1)} m/s down, ${fmt(r.v_side, 1)} m/s sideways, ${fmt(r.tilt, 1)}° off vertical. Lowest thrust is ${fmt(facts.tw, 1)} times the empty weight${facts.tw > 1 ? ", so it cannot hover." : "."}`;
  if (!soft && plan.tb < 1.5) more = `The whole burn lasts ${fmt(plan.tb, 1)} s: lowest thrust is ${fmt(facts.tw, 1)} times the empty weight, too strong to control. Split it into more engines.`;
  else if (facts.own) more += ` Keeping this landing propellant cuts payload from ${fmt(facts.own.payload)} to ${fmt(facts.own.left)} kg.`;
  verdict(head, `Engine on at ${fmt(lit.x / 1000, 2)} km for ${fmt(flight.end - flight.ignite, 1)} s. Burns ${fmt(big[0], big[3])} of ${fmt(big[1], big[3])} ${big[2]} of propellant, against ${fmt(big[2] === "t" ? plan.fuel / 1000 : plan.fuel, big[3])} ${big[2]} planned.`, more, !soft || !on);
}

const ROWS = [["full", "full thrust"], ["low", "lowest throttle"], ["tilt", "tilt"], ["air", "angle to the air"], ["turn", "turn rate"]];
function drawLimits() {
  if ($("lab").hidden) return;
  const c = $("limits"), r = Math.min(devicePixelRatio, 2), w = c.clientWidth, h = c.clientHeight, g = c.getContext("2d"), x0 = 104;
  c.width = w * r; c.height = h * r;
  g.scale(r, r);
  g.font = "500 11.5px Archivo, sans-serif";
  g.textBaseline = "middle";
  const T = flight && !stale ? flight.end : plan?.ok ? plan.tc + plan.tb : 40, X = (s) => x0 + s / T * (w - x0 - 1), rows = facts?.limits || [];
  ROWS.forEach(([k, name], i) => {
    const y = 7 + i * 14, on = rows.some((q) => q[k]);
    g.fillStyle = on ? "#14213d" : "#76819a";
    g.fillText(name, 0, y);
    g.fillStyle = "#e3e8ef";
    g.fillRect(x0, y - 1, w - x0, 2);
    g.fillStyle = k === "full" || k === "low" ? "#ff8a45" : "#1f3372";
    rows.forEach((q, j) => { if (q[k]) { const n = rows[j + 1], a = X(q.t), b = X(n ? n.t : T); g.fillRect(a, y - 4, Math.max(b - a, 2), 8); } });
  });
  g.fillStyle = "#4a5672";
  for (let s = 0; s <= T; s += 5) { g.fillRect(Math.round(X(s)), 72, 1, 4); g.textAlign = s ? "center" : "left"; if (s < T - 1) g.fillText(s ? String(s) : "0 s", X(s), 82); }
  g.textAlign = "left";
}

function show(now = performance.now()) {
  if ($("lab").hidden) return;
  photo.resize();
  for (const p of prints) { p.t = t; p.draw(); }
  if (!flight) {
    if (plan) photo.drawEmpty(still ? 3 : now / 1000);
    return;
  }
  const f = flight.at(t);
  photo.draw(f, still ? 3 : now / 1000);
  $("scrub").value = t / flight.end * 1000;
  $("stamp").textContent = t >= flight.end ? "" : `${fmt(Math.max(f.x - f.cg, 0))} m up, ${fmt(Math.hypot(...f.v))} m/s`;
}
function setPlaying(on) {
  playing = on;
  $("playText").textContent = on ? "Pause" : "Replay";
  $("playIcon").setAttribute("d", on ? "M4 3h4v14H4zM12 3h4v14h-4z" : "M5 3l12 7-12 7z");
}
function loop(now) {
  const dt = Math.min((now - last) / 1000, 0.1);
  last = now;
  if (playing && flight) { t += dt; if (t >= flight.end) { t = flight.end; setPlaying(false); } }
  if (!document.hidden && (playing || !still)) show(now);
  if (!window.frozen) requestAnimationFrame(loop);
}
photo.changed = () => { if (still && !playing) show(); };

$("replay").onclick = () => {
  if (!playing && t >= flight.end - 0.05) t = Math.max(0, flight.ignite - (S.view === "tripod" ? 4 : 12));
  setPlaying(!playing);
};
$("scrub").oninput = (e) => { if (!flight) return; setPlaying(false); t = e.target.value / 1000 * flight.end; show(); };
for (const k of ["propellant", "throttle", "tilt", "surprise"]) $(k).addEventListener("input", (e) => { S[k] = +e.target.value; change(false); });
document.querySelectorAll("[name=site]").forEach((r) => (r.onchange = () => { S.site = r.value; photo.setSite(r.value); if (flight) { report(); show(); } }));
document.querySelectorAll("[name=view]").forEach((r) => (r.onchange = () => { S.view = photo.view = r.value; show(); }));
document.querySelectorAll("[name=rocket]").forEach((r) => (r.onchange = async () => {
  S.rocket = r.value;
  $("ownBox").hidden = r.value !== "own";
  $("dots").parentElement.hidden = r.value === "own";     // the test landings were flown with the Falcon 9-size booster
  if (r.value === "own" && $("dots").checked) $("dots").click();
  if (r.value === "own" && !S.cfg) S.cfg = await (await fetch(OWN_FILE)).json();
  ask();
}));
$("nEngines").onchange = (e) => { S.engines = Math.min(Math.max(Math.round(+e.target.value) || 1, 1), 30); e.target.value = S.engines; ask(); };
$("file").onchange = async (e) => {
  const f = e.target.files[0];
  if (!f) return;
  try {
    S.cfg = JSON.parse(await f.text());
    $("fileName").textContent = f.name;
    ask();
  } catch { verdict("That file cannot be read", "It is not valid JSON.", "Use a configuration file from the rocket sizing project.", true); }
};
let dots = null, raw = null;
$("dots").onchange = async (e) => {
  dots ||= await (await fetch("data/landings.json")).json();
  photo.landings(e.target.checked ? dots.landings : null);
  if (e.target.checked && S.view === "tripod") { document.querySelector("[name=view][value=deck]").click(); photo.orbit.pitch = 0.75; photo.orbit.dist = 130; }
  show();
};
addEventListener("resize", () => { drawLimits(); show(); });
// the landing on show, for the game
export const current = () => stale || !flight ? null : { raw, plan, look: facts.look, request: request(), site: S.site };
export function open() { photo.resize(); drawLimits(); prints.forEach((p) => p.draw()); show(); }
window.lab = { S, photo, show, ask, set(v) { t = v; show(); }, get flight() { return flight; }, get stale() { return stale; } };

labels();
await document.fonts.ready;
photo.build({ length: 41.2, diameter: 3.66, legs_span: 18, engines: 9 });
photo.resize();
drawLimits();
ask();
requestAnimationFrame(loop);
