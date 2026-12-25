import { Stage, CALM } from "./stage.js";
import { MISSIONS } from "./missions.js";
import { Pilot, HALF, judge, track } from "./pilot.js";
import { Vehicle } from "./vehicle.js";
import { DT } from "./flight.js";
import { Sound } from "./sound.js";

const $ = (id) => document.getElementById(id), clip = (v, a, b) => Math.min(Math.max(v, a), b);
const fmt = (v, d = 0) => v.toLocaleString("en-GB", { minimumFractionDigits: d, maximumFractionDigits: d });
const dist = (m) => (m >= 1000 ? `${fmt(m / 1000, 1)} km` : `${fmt(m)} m`);
const store = { get() { try { return JSON.parse(localStorage.getItem("booster-landing")) || {}; } catch { return {}; } }, set(v) { try { localStorage.setItem("booster-landing", JSON.stringify(v)); } catch { /* private window */ } } };
const saved = store.get(), best = saved.best || {}, sound = new Sound(), falcon = new Vehicle();
let help = saved.help ?? true, screen = "home", missions = null, M = null, pilot = null, rows = null, own = null, live = null, demo = null, clock = 0, debt = 0, last = 0, paused = false, after = 0, verdict = null, lab = null, trailAt = 0, wasIn = false, speedup = 1;
const keys = new Set(), stick = { x: 0, y: 0 };

let stage = null;
try { stage = new Stage($("sky")); } catch (e) { console.warn("No 3D view:", e.message); }
window.app = { ready: false };

const keep = () => store.set({ best, help });
const tall = () => innerWidth <= 560 || (innerWidth <= 760 && innerHeight > innerWidth);
const go = (name) => { if (stage) stage.shift = tall() ? { home: [0.14, innerHeight < 700 ? -0.62 : -0.5], brief: [0, -0.35], photo: [0, -0.5] }[name] || [0, -0.08] : { home: [innerHeight < 480 ? (innerWidth < 760 ? 0.33 : 0.27) : 0.2, -0.17], brief: [0.17, 0], photo: [0.17, -0.02] }[name] || [0, innerHeight < 480 ? -0.17 : -0.08];
  if (stage && !tall() && innerHeight > innerWidth && (name === "brief" || name === "photo")) stage.shift = name === "brief" ? [0.08, 0.3] : [0.27, 0]; screen = name; document.body.dataset.screen = name; for (const s of document.querySelectorAll("[data-on]")) s.hidden = !s.dataset.on.split(" ").includes(name); };

/* ---- choosing ---- */
function cards() {
  $("cards").innerHTML = MISSIONS.map((m, i) => `<button class="card" data-i="${i}"><b>${m.name}</b><span class="stars" role="img" aria-label="${(best[m.id] || []).filter(Boolean).length} of 3 stars">${stars(best[m.id])}</span></button>`).join("");
  for (const b of $("cards").children) b.onclick = () => brief(MISSIONS[b.dataset.i]);
}
const stars = (s = []) => [0, 1, 2].map((i) => `<svg viewBox="0 0 20 20" class="${s[i] ? "got" : ""}"><path d="M10 1.6l2.6 5.4 5.9.8-4.3 4.1 1 5.9L10 15l-5.2 2.8 1-5.9L1.5 7.8l5.9-.8z"/></svg>`).join("");

function load(m) {
  const d = m.data || missions[m.id], veh = m.veh || falcon;
  m.rival = track(d.frames, d.stride, veh, { ignite: d.ignite });
  m.result = d.result;
  M = m;
  stage.build({ length: d.look.length, diameter: d.look.diameter, legs_span: d.look.legs_span, engines: d.look.engines });
  stage.setSite(m.site);
  stage.setRival(m.rival);
}
function home() {
  go("home");
  cards();
  stage.showRival = false;
  stage.orbit = { yaw: 0.9, pitch: 0.12, dist: 110 };
  watch(MISSIONS[1], "tripod");
  $("play").firstChild.textContent = Object.keys(best).length ? "Play on" : "Play";
}
function brief(m) {
  load(m);
  go("brief");
  stage.orbit = { yaw: 0.5, pitch: 0.3, dist: 150 };
  watch(m, "deck");
  const s = m.setup, k = Math.hypot(...m.rival.state(m.rival.ignite - 11).slice(1, 3));
  $("bName").textContent = m.name;
  $("bSay").textContent = m.say;
  $("bFacts").innerHTML = [["Wind", `${fmt(s.wind[0])} m/s`], ["Off to the side", dist(k)], ["The computer lands", `${fmt(m.result.miss, 1)} m off centre`], ["and burns", `${fmt(m.result.fuel)} kg`]].map(([a, b]) => `<div><dt>${a}</dt><dd>${b}</dd></div>`).join("");
  mode(help);
}
function mode(h) {
  help = h;
  keep();
  $("mEasy").setAttribute("aria-pressed", h);
  $("mFull").setAttribute("aria-pressed", !h);
  const touch = matchMedia("(pointer: coarse)").matches;
  $("mSay").textContent = h ? `You choose the moment to light the engine${touch ? "" : ", with the space bar"}. The computer steers and sets the thrust.`
    : touch ? "You light the engine, then hold the button for full thrust or let go for the lowest. Steer with your left thumb." : "Space lights the engine. Hold it for full thrust, let go for the lowest. Steer with the arrow keys.";
}

/* ---- the computer flies ---- */
function watch(m, view) {
  if (M !== m) load(m);
  pilot = null;
  stage.photo = false;
  stage.view = view;
  stage.setFlight({ n: m.rival.n, frame: m.rival.frame });
  stage.rivalTrail.visible = false;
  demo = { t: CALM && view === "tripod" ? m.rival.end : m.rival.ignite - (view === "tripod" ? 2 : 11), hold: 0 };
}

/* ---- you fly ---- */
function fly() {
  sound.start();
  stage.photo = false;
  stage.view = "fly";
  stage.orbit = { yaw: 0.36, pitch: 0.12, dist: 110 };
  stage.showRival = true;
  demo = null;
  const m = M, s = m.setup;
  pilot = new Pilot(m.veh || falcon, m.rival, s.wind, s.surprise, help);
  rows = [];
  for (const r = m.rival.rows, k = r.length / 22, i = { v: 0 }; i.v < k && r[i.v * 22] < pilot.t; i.v++) rows.push(...Array.from(r.slice(i.v * 22, i.v * 22 + 22)));
  live = track(rows, 22, pilot.veh, { ignite: 1e9 });
  keepRow();
  after = debt = trailAt = 0;
  paused = wasIn = false;
  verdict = null;
  keys.clear();
  stick.x = stick.y = 0;
  $("fire").classList.remove("down");
  $("nub").style.transform = "";
  go("fly");
  $("pauseBox").hidden = true;
  $("stick").hidden = $("off").hidden = help;
  say(help ? "Wait for the ring to reach the band" : "The computer steers until the engine starts");
}
const keepRow = () => rows.push(pilot.t, ...pilot.s, pilot.burning ? 1 : 0, 0);
let sayAt = 0;
function say(text) { $("call").textContent = text; sayAt = performance.now(); $("call").classList.remove("new"); void $("call").offsetWidth; $("call").classList.add("new"); }

function press(on) {
  if (screen !== "fly" || paused) return;
  $("fire").classList.toggle("down", on);
  if (!pilot || pilot.done) return;
  if (on && !pilot.burning) {
    if (pilot.light()) { live.ignite = Math.min(live.ignite, pilot.t); say(pilot.window.x < 0 ? "Engine on, very low" : pilot.window.x > 1 ? "Engine on, too high" : help ? "Engine on" : "Engine on. Keep the ring on the band"); sound.thump(0.35); }
    else say(pilot.starts ? "The tanks are empty" : "No engine starts left");
  }
  pilot.input.full = on;
}
function cut() { if (pilot?.burning && !help) { pilot.stop(); say("Engine off"); } }
function steer() {
  const k = (a, b) => (keys.has(a) || keys.has(b) ? 1 : 0);
  const x = clip(stick.x + k("ArrowRight", "KeyD") - k("ArrowLeft", "KeyA"), -1, 1), y = clip(stick.y + k("ArrowUp", "KeyW") - k("ArrowDown", "KeyS"), -1, 1);
  [pilot.input.y, pilot.input.x] = help ? [0, 0] : stage.push(x, y);
}
function pause(on) {
  if (screen !== "fly" || pilot.done) return;
  paused = on;
  $("pauseBox").hidden = !on;
  if (on) $("resume").focus();
}

function advance(dt) {
  if (!pilot.done) {
    steer();
    for (debt += dt; debt >= DT && !pilot.done; debt -= DT) {
      const lit = pilot.burning;
      pilot.step();
      if (lit && !pilot.burning && !pilot.done) say(pilot.base > 8 ? `Stopped ${dist(pilot.base)} up. ${pilot.starts ? "Light it again lower down" : "No starts left"}` : "Engine off");
      if (pilot.tick % 5 === 0) keepRow();
    }
    const x = pilot.window.x, isIn = x <= 1 && x > 0;
    if (!pilot.burning && isIn && !wasIn) { sound.tick(); say("Light the engine"); navigator.vibrate?.(30); }
    if (!pilot.burning && !pilot.done && wasIn && x < 0) say("Too low to stop now");
    wasIn = isIn;
    if (pilot.done) touchdown();
  } else after += dt;
}
function touchdown() {
  keepRow();
  const r = pilot.result;
  verdict = judge(r, M.site, help, M.result);
  verdict.r = r;
  stage.setFlight(live);
  sound.thump(verdict.landed ? 0.25 : 1);
  navigator.vibrate?.(verdict.landed ? 40 : 250);
  say(verdict.landed ? "Touchdown" : verdict.why === "sea" ? "In the sea" : verdict.why === "grass" ? "Off the pad" : "Lost it");
}

/* ---- the photograph ---- */
function result() {
  const v = verdict, r = v.r, c = M.result, first = pilot.ignitions[0], start = M.rival.state(M.rival.ignite), hC = start[0] - pilot.veh.cg(start[13]);
  stage.photo = true;
  stage.view = "tripod";
  stage.orbit = { yaw: 0.9, pitch: 0.12, dist: 110 };
  stage.setFlight(live);
  go("photo");
  if (!CALM) { $("flash").classList.remove("go"); void $("flash").offsetWidth; $("flash").classList.add("go"); }
  sound.level(0, 0);
  sound.tick(1500);
  $("rTitle").textContent = v.landed ? `Landed ${fmt(r.miss, 1)} m from the centre` : v.why === "sea" ? `In the sea, ${fmt(r.miss)} m from the centre` : v.why === "grass" ? `Off the pad by ${fmt(r.miss - HALF.pad[0])} m` : v.why === "hard" ? `Hit the ${M.site === "ship" ? "deck" : "pad"} at ${fmt(r.v_down)} m/s` : v.why === "slide" ? `Slid over at ${fmt(r.v_side, 1)} m/s sideways` : `Tipped over, ${fmt(r.tilt)}° off vertical`;
  $("rTip").textContent = tip(v, r, first, hC);
  $("rStars").innerHTML = ["Landed", "Inside the inner ring, steering yourself", `No more than 5% over the computer's propellant`].map((t, i) => `<li class="${v.stars[i] ? "got" : ""}">${stars([v.stars[i]]).split("</svg>")[0]}</svg>${t}</li>`).join("");
  const line = (name, a, b) => `<tr><th scope="row">${name}</th><td>${a}</td><td>${b}</td></tr>`;
  $("rTable").innerHTML = `<tr><td></td><th scope="col">You</th><th scope="col">Computer</th></tr>` + line("Engine lit at", first ? `${fmt(first.h)} m` : "never", `${fmt(hC)} m`) + line("Touchdown", `${fmt(r.v_down, 1)} m/s`, `${fmt(c.v_down, 1)} m/s`) + line("Off centre", `${fmt(r.miss, 1)} m`, `${fmt(c.miss, 1)} m`) + line("Propellant", `${fmt(r.fuel)} kg`, `${fmt(c.fuel)} kg`);
  if (!M.data) { best[M.id] = [0, 1, 2].map((i) => !!(best[M.id]?.[i] || v.stars[i])); keep(); }
  const i = MISSIONS.indexOf(M);
  $("next").hidden = !v.landed || i < 0 || i === MISSIONS.length - 1;
  $("again").focus({ preventScroll: true });
}
function tip(v, r, first, hC) {
  if (!first) return "The engine never started. Light it while the ring is inside the band.";
  const early = pilot.stopped && pilot.stopped.h > 15;
  if (!v.landed && early) return `You lit it too early. Even at its lowest throttle the engine stops the booster in mid-air, this time ${dist(pilot.stopped.h)} up.`;
  if (v.why === "hard" && first.x < 0) return `You lit it too late. Stopping took ${dist(first.latest)} at full thrust and you had ${dist(first.h)}.`;
  if (v.why === "hard" && r.left < 5) return "The tanks ran dry before the deck. A later start burns less.";
  if (v.why === "hard") return help ? "That start left almost nothing in reserve. Light it a little earlier." : "Hold full thrust longer. When the ring is near the inner edge of the band there is no time left.";
  if (v.why === "slide" || v.why === "tip") return help ? "The booster was still correcting sideways at the deck. In wind, a later start leaves it less time to be blown off." : "Let go of the stick for the last few seconds. The booster then stops its sideways drift and stands up.";
  if (!v.on) return help ? "The wind pushed it off course during the burn. Light the engine later." : "Watch the cross on the deck: it shows where you would come down.";
  if (!v.stars[2]) return `You lit it at ${fmt(first.h)} m, the computer at ${fmt(hC)} m. A shorter burn uses less propellant.`;
  if (help) return "The timing was right. Take full control for the last star.";
  return v.stars[1] ? "Nothing left to improve but the computer's own numbers." : "Steer for the inner ring to get the last star.";
}

/* ---- instruments over the picture ---- */
const over = $("over"), g = over.getContext("2d");
function instruments(s, f) {
  const w = over.clientWidth, h = over.clientHeight, r = Math.min(devicePixelRatio, 2);
  if (over.width !== Math.round(w * r) || over.height !== Math.round(h * r)) { over.width = Math.round(w * r); over.height = Math.round(h * r); }
  g.setTransform(r, 0, 0, r, 0, 0);
  g.clearRect(0, 0, w, h);
  if (pilot.done) return;
  const base = pilot.base, small = Math.min(w, h) < 520;
  g.font = `600 ${small ? 13 : 15}px Archivo, sans-serif`;
  g.shadowColor = "rgba(5,12,40,.7)"; g.shadowBlur = 6;
  const deck = stage.project(0, 0, 0);
  if (deck && deck[1] < h - $("bar").clientHeight + 60 && base > 800 && stage.view === "fly") {     // the landing site, while it is still small
    const [x, y] = deck, k = clip(9000 / Math.max(base, 60), 9, 60);
    g.strokeStyle = "#fff"; g.lineWidth = 2;
    for (const [a, b] of [[-1, -1], [1, -1], [1, 1], [-1, 1]]) { g.beginPath(); g.moveTo(x + a * k, y + b * (k - 6)); g.lineTo(x + a * k, y + b * k); g.lineTo(x + a * (k - 6), y + b * k); g.stroke(); }
    g.fillStyle = "#fff"; g.textBaseline = "middle";
    g.fillText(M.site === "ship" ? "Ship" : "Pad", x + k + 8, y);
  }
  if (pilot.took) {                                    // where the present course ends
    const [y1, z1] = pilot.drift(), d = stage.project(0.2, y1, z1);
    if (d) {
      const on = M.site === "pad" ? Math.hypot(y1, z1) < HALF.pad[0] : Math.abs(y1) < HALF.ship[0] && Math.abs(z1) < HALF.ship[1];
      const x = clip(d[0], 24, w - 24), y = clip(d[1], 24, h - 24);
      g.strokeStyle = on ? "#7dffb2" : "#ffd23f"; g.lineWidth = 3;
      g.beginPath(); g.moveTo(x - 10, y); g.lineTo(x + 10, y); g.moveTo(x, y - 10); g.lineTo(x, y + 10); g.stroke();
      if (small || base < 900) { g.beginPath(); g.arc(x, y, 14, 0, 7); g.stroke(); }
    }
  }
  if (!pilot.burning || !help) {                       // the ring closes on the band: outer edge lowest throttle, inner edge full thrust
    const q = pilot.window.x, mid = stage.project(f.x, f.y, f.z) || [w / 2, h / 2], a = small ? 54 : 74, b = small ? 84 : 118, k = clip(q, -0.55, 3.2), R = Math.max(a + (b - a) * k, 6), now = q <= 1 && q > 0;
    const [x, y] = stage.view === "fly" ? mid : [w / 2, h * 0.42];
    g.shadowBlur = 0;
    g.strokeStyle = now ? "rgba(255,122,46,.62)" : q <= 0 ? "rgba(255,70,60,.5)" : "rgba(255,255,255,.26)"; g.lineWidth = b - a;
    g.beginPath(); g.arc(x, y, (a + b) / 2, 0, 7); g.stroke();
    g.strokeStyle = "#fff"; g.lineWidth = 4;
    g.beginPath(); g.arc(x, y, R, 0, 7); g.stroke();
    g.shadowBlur = 6; g.textAlign = "center"; g.fillStyle = "#fff";
    if (!pilot.burning) g.fillText(now ? "now" : q <= 0 ? "too low" : `${fmt(Math.max((pilot.window.h - pilot.window.earliest) / Math.max(-s[3], 1), 0), 1)} s`, x, y - Math.max(R, b) - 14);
    g.textAlign = "left";
  }
  g.shadowBlur = 0;
}
function hud(s) {
  const v = Math.hypot(s[3], s[4], s[5]), h = Math.max(pilot.done ? 0 : pilot.base, 0), sp = pilot.done ? 0 : v, on = pilot.burning && !pilot.done, m = pilot.veh;
  $("vSpeed").textContent = fmt(sp * 3.6);
  $("vAlt").textContent = h >= 1000 ? fmt(h / 1000, 1) : fmt(h);
  $("uAlt").textContent = h >= 1000 ? "km" : "m";
  $("dSpeed").style.strokeDashoffset = 100 - clip(sp / 320, 0, 1) * 100;
  $("dAlt").style.strokeDashoffset = 100 - clip(h / 4500, 0, 1) * 100;
  $("tank").style.transform = `scaleX(${clip((s[13] - m.m_dry) / (pilot.m0 - m.m_dry), 0, 1)})`;
  $("tankV").textContent = `${fmt(Math.max(s[13] - m.m_dry, 0))} kg`;
  $("engines").classList.toggle("lit", on);
  $("startsV").textContent = `${pilot.starts} ${pilot.starts === 1 ? "start" : "starts"} left`;
  $("fire").querySelector("b").textContent = !pilot.burning ? "Light engine" : help ? "Engine on" : pilot.input.full ? "Full thrust" : "Lowest thrust";
  $("fire").disabled = pilot.burning && help;
  $("fire").hidden = pilot.done;
  $("off").hidden = $("stick").hidden = help || pilot.done;
  const step = pilot.done ? (verdict.landed ? 3 : 2) : on && h < 180 ? 2 : pilot.t_ignite !== null ? 1 : 0;
  [...$("steps").children].forEach((e, i) => e.classList.toggle("done", i <= step));
}

/* ---- every frame ---- */
function draw(now) {
  const time = CALM ? 3 : now / 1000;
  stage.resize();
  if (demo) {
    const r = M.rival, f = r.at(Math.min(demo.t, r.end));
    f.t = demo.t;
    stage.play(f, time, r.frame(r.n - 1));
    for (const t of [stage.burnTrail, stage.fallTrail]) t.visible = stage.view === "tripod";
    return;
  }
  if (!pilot) return;
  const s = pilot.s, end = pilot.t, live_f = live.at(end);
  const f = { ...live_f, t: end + after, burning: pilot.burning && !pilot.done && s[13] > pilot.veh.m_dry };
  if (!pilot.done) Object.assign(f, { x: s[0], y: s[1], z: s[2], v: s.slice(3, 6), q: s.slice(6, 10), m: s[13], cg: pilot.veh.cg(s[13]), gimbal: [s[15], s[16]], fin: [s[17], s[18]], level: s[14] / pilot.veh.vac_level(1) });
  const eta = pilot.done ? 0 : pilot.burning ? 2 * Math.max(pilot.base, 0) / Math.max(-s[3] + 1.5, 2) : 1e6;
  const lost = pilot.done && !verdict.landed ? { sea: verdict.why === "sea", t: end, y: s[1], z: s[2] } : null;
  if (screen === "fly" && now - trailAt > 150 && !pilot.done) { trailAt = now; stage.setFlight(live); }
  stage.play(f, time, { t: end + eta, y: s[1], z: s[2] }, lost);
  if (screen === "fly") {
    hud(s);
    instruments(s, f);
    if (now - sayAt > 2600 && !pilot.done) $("call").classList.remove("new");
    sound.level(f.burning ? 0.45 + 0.55 * f.level : 0, pilot.done || paused ? 0 : clip(Math.hypot(...s.slice(3, 6)) / 260, 0, 1) * 0.8);
  }
}
function tickAll(dt, now) {
  if (demo) {
    demo.t += dt;
    if (demo.t > M.rival.end + 7) {
      if (demo.show) return home();
      demo.t = stage.view === "tripod" ? (CALM ? M.rival.end : M.rival.ignite - 2) : M.rival.ignite - 11;
    }
    if (demo.show && now - sayAt > 400) { sayAt = now; $("wSay").textContent = demo.t < M.rival.ignite ? `Falling. Engine on in ${fmt(M.rival.ignite - demo.t)} s` : demo.t < M.rival.end ? "Burning the least propellant it can" : `Down, ${fmt(M.result.miss, 1)} m from the centre`; }
  } else if (screen === "fly" && !paused) {
    advance(dt * speedup);
    if (pilot.done && after > (verdict.landed ? 3 : 3.6)) result();
  } else if (screen === "photo") after += dt;
  draw(now);
}
function loop(now) {
  const dt = Math.min((now - last) / 1000, 0.1);
  last = now;
  if (!document.hidden && screen !== "lab") tickAll(dt, now);
  if (!window.frozen) requestAnimationFrame(loop);
}

/* ---- controls ---- */
$("play").onclick = () => brief(MISSIONS.find((m) => !best[m.id]?.[0]) || MISSIONS.find((m) => !best[m.id]?.every(Boolean)) || MISSIONS[0]);
$("mEasy").onclick = () => mode(true);
$("mFull").onclick = () => mode(false);
$("start").onclick = $("again").onclick = $("restart").onclick = $("redo").onclick = () => { stage.setRival(M.rival); fly(); };
$("watch").onclick = () => { go("watch"); stage.orbit = { yaw: 0.36, pitch: 0.12, dist: 110 }; watch(M, "fly"); demo.show = true; };
$("next").onclick = () => brief(MISSIONS[MISSIONS.indexOf(M) + 1]);
for (const b of document.querySelectorAll("[data-home]")) b.onclick = home;
$("resume").onclick = () => pause(false);
$("pause").onclick = () => pause(!paused);
$("off").onclick = cut;
const eye = () => { stage.view = stage.view === "fly" ? "onboard" : "fly"; };
$("cam").onclick = eye;
const mute = () => { sound.set(!sound.on); $("mute").textContent = sound.on ? "Sound on" : "Sound off"; };
$("mute").onclick = mute;
const fire = $("fire");
fire.addEventListener("pointerdown", (e) => { e.preventDefault(); try { fire.setPointerCapture(e.pointerId); } catch { /* pointer already gone */ } press(true); });
for (const n of ["pointerup", "pointercancel"]) fire.addEventListener(n, () => press(false));
fire.addEventListener("contextmenu", (e) => e.preventDefault());
const pad = $("stick");
let hold = null;
const moveStick = (e) => {
  const b = pad.getBoundingClientRect(), k = b.width / 2, x = (e.clientX - b.left - k) / (k * 0.7), y = (e.clientY - b.top - k) / (k * 0.7), n = Math.max(Math.hypot(x, y), 1);
  stick.x = x / n; stick.y = -y / n;
  $("nub").style.transform = `translate(${stick.x * k * 0.6}px, ${-stick.y * k * 0.6}px)`;
};
pad.addEventListener("pointerdown", (e) => { e.preventDefault(); hold = e.pointerId; try { pad.setPointerCapture(hold); } catch { /* pointer already gone */ } moveStick(e); });
pad.addEventListener("pointermove", (e) => { if (hold === e.pointerId) moveStick(e); });
for (const n of ["pointerup", "pointercancel"]) pad.addEventListener(n, () => { hold = null; stick.x = stick.y = 0; $("nub").style.transform = ""; });
addEventListener("keydown", (e) => {
  if (screen !== "fly" || e.ctrlKey || e.metaKey || e.altKey) return;
  if (e.code === "Escape" || e.code === "KeyP") return pause(!paused);
  if (paused) return;
  if (e.code === "Space" || e.code.startsWith("Arrow")) e.preventDefault();
  if (e.repeat) return;
  if (e.code === "Space") return press(true);
  if (e.code === "KeyX") return cut();
  if (e.code === "KeyC") return eye();
  if (e.code === "KeyM") return mute();
  if (e.code === "KeyR") return fly();
  keys.add(e.code);
});
addEventListener("keyup", (e) => { keys.delete(e.code); if (e.code === "Space" && screen === "fly") { e.preventDefault(); press(false); } });
addEventListener("blur", () => { keys.clear(); if (screen === "fly" && pilot && !pilot.done) { press(false); pause(true); } });
document.addEventListener("visibilitychange", () => { if (document.hidden && screen === "fly") pause(true); sound.level(0, 0); });

$("save").hidden = window.top !== window;              // a preview frame blocks downloads
$("save").onclick = () => {
  draw(performance.now());
  $("sky").toBlob((b) => { const a = document.createElement("a"); a.href = URL.createObjectURL(b); a.download = "booster-landing.png"; a.click(); setTimeout(() => URL.revokeObjectURL(a.href), 5000); });
};
$("facts").onclick = () => $("real").showModal();

async function openLab() {
  go("lab");
  sound.level(0, 0);
  lab ||= await import("./lab.js");
  lab.open();
}
$("plan").onclick = openLab;
$("back").onclick = home;
$("take").onclick = async () => {
  const c = lab.current();
  if (!c) return;
  const { makeVehicle } = await import("./service.js"), [veh] = await makeVehicle(c.request), r = c.request;
  brief({ id: "own", name: "Your own landing", site: c.site, say: "The start, wind and rocket you set in the planner.", veh, setup: { wind: r.wind, surprise: r.surprise }, data: { stride: 22, frames: c.raw.frames, ignite: c.raw.ignite, result: c.raw.result, look: c.look } });
};

/* ---- start ---- */
window.app = { ready: false, stage, home, brief, fly, press, mode, MISSIONS, step(dt, now = performance.now()) { tickAll(dt, now); }, get pilot() { return pilot; }, get screen() { return screen; }, get verdict() { return verdict; }, get mission() { return M; }, get lab() { return lab; } };
await document.fonts.ready;
if (stage) {
  missions = await (await fetch("data/missions.json")).json();
  home();
  window.app.ready = true;
  requestAnimationFrame((t) => { last = t; loop(t); });
} else {
  await openLab();
  $("back").hidden = $("take").hidden = true;
  $("labSay").textContent = "The game needs 3D graphics, which this window has turned off. The planner works without them.";
}
