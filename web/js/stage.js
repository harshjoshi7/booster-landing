// The photograph as a playing field: live camera, clouds to fall through, the computer's booster beside yours, and what is left after a crash.
import * as THREE from "three";
import { Photograph } from "./scene.js";

const V = (up, y, z) => new THREE.Vector3(z, up, y), ease = THREE.MathUtils.smoothstep, mix = THREE.MathUtils.lerp;
export const CALM = matchMedia("(prefers-reduced-motion: reduce)").matches;

export class Stage extends Photograph {
  constructor(canvas) {
    super(canvas);
    this.orbit = { yaw: 0.36, pitch: 0.12, dist: 110 };
    this.photo = false;
    this.shift = [0, 0];                               // moves the picture clear of the panels, as a share of the window
    this.lost = null;
    this.rivalTrail = this.fallTrail.clone();
    this.rivalTrail.material = this.fallTrail.material.clone();
    this.rivalTrail.material.uniforms.core.value.set("#c9f3ff");
    this.rivalTrail.material.uniforms.edge.value.set("#43b7ea");
    this.rivalTrail.material.uniforms.gain.value = 0.55;
    this.rivalTrail.geometry = new THREE.BufferGeometry();
    this.rivalTrail.visible = false;
    this.scene.add(this.rivalTrail);
    this.sky2();
    this.bits();
  }

  build(look) {
    const before = this.look;
    super.build(look);
    if (before === this.look) return;
    this.flame.name = "flame";
    if (this.ghost) this.scene.remove(this.ghost);
    const m = new THREE.MeshBasicMaterial({ color: 0x8fdcff, transparent: true, opacity: 0.3, depthWrite: false, fog: false });
    this.ghost = this.rocket.clone();
    this.ghost.remove(this.ghost.getObjectByName("flame"));
    this.ghost.traverse((o) => { if (o.isMesh) o.material = m; });
    const glow = new THREE.Sprite(new THREE.SpriteMaterial({ map: this.lampTex, color: 0x6fd0ff, blending: THREE.AdditiveBlending, depthWrite: false, fog: false }));
    glow.scale.setScalar(look.length * 0.7);
    glow.name = "glow";
    this.ghost.add(glow);
    this.ghost.visible = false;
    this.scene.add(this.ghost);
  }

  sky2() {
    const tex = this.puffs[0].material.map;
    this.clouds = Array.from({ length: 34 }, (_, i) => {
      const s = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, color: i % 3 ? 0xc9b3c4 : 0xf0c3b0, transparent: true, depthWrite: false, opacity: 0, fog: false }));
      const a = i * 2.4, r = 130 + (i * 97) % 620;
      s.position.set(r * Math.cos(a), 420 + (i * 173) % 2500, r * Math.sin(a));
      s.scale.set(260 + (i * 61) % 260, 110 + (i * 37) % 110, 1);
      this.scene.add(s);
      return s;
    });
  }

  bits() {                                             // fire, smoke and spray after a crash
    const tex = this.puffs[0].material.map;
    this.shards = Array.from({ length: 70 }, (_, i) => {
      const fire = i < 34, s = new THREE.Sprite(new THREE.SpriteMaterial({ map: fire ? this.lampTex : tex, blending: fire ? THREE.AdditiveBlending : THREE.NormalBlending, transparent: true, depthWrite: false, fog: false }));
      const a = i * 2.399, u = ((i * 0.618) % 1);
      s.userData = { fire, d: new THREE.Vector3(Math.cos(a) * (0.3 + u), 0.25 + ((i * 0.37) % 1) * 1.5, Math.sin(a) * (0.3 + u)) };
      s.visible = false;
      this.scene.add(s);
      return s;
    });
  }

  setRival(track) {
    this.rival = track;
    const p = [], t = [];
    if (track) for (let i = 0; i < track.n; i += 1) { const f = track.frame(i); if (f.burning) { p.push(this.engineEnd(f)); t.push(f.t); } }
    this.setRibbon(this.rivalTrail, p, t);
    this.rivalTrail.visible = false;
  }

  // f: the moment to draw. end: { t, y, z } the touchdown, known or expected. lost: null, or { sea, t }
  play(f, time, end, lost = null) {
    this.lost = lost;
    this.flight = { n: 1, frame: () => end };
    this.now = f;
    this.draw(f, time);
  }

  dress(f, time, over) {
    const cam = this.camera.position, u = this.seaMat.uniforms;
    if (over && !this.photo) { this.flameLight.intensity = 0; u.power.value = 0; }
    this.planLine.visible = false;
    for (const s of this.clouds) {
      s.visible = !this.photo;
      if (s.visible) s.material.opacity = 0.75 * ease(s.position.distanceTo(cam), 90, 420) * (1 - ease(s.position.distanceTo(cam), 2400, 4200));
    }
    const ghost = this.ghost && this.showRival && !this.photo && this.rival;
    if (this.ghost) this.ghost.visible = !!ghost;
    if (ghost) {
      const r = this.rival.at(f.t);
      this.ghost.position.copy(this.engineEnd(r));
      this.ghost.quaternion.copy(this.attitude(r));
      const near = this.ghost.position.distanceTo(this.rocket.position);
      this.ghost.visible = near > 9;                  // still on the same path: one booster to look at
      this.ghost.getObjectByName("glow").visible = r.burning;
    }
    this.rivalTrail.visible = this.photo && !!this.rival;
    const age = this.lost ? f.t - this.lost.t : -1;
    if (this.lost) { this.rocket.visible = false; for (const p of this.puffs) p.visible = false; }
    for (const s of this.shards) {
      s.visible = age >= 0 && age < 9;
      if (!s.visible) continue;
      const { fire, d } = s.userData, sea = this.lost.sea, k = 1 - Math.exp(-age * (fire ? 3 : 1.4));
      s.position.set(this.lost.z, sea ? -4 : 1, this.lost.y).addScaledVector(d, k * (fire ? 26 : 38));
      if (sea) s.position.y -= 3 * age * age;
      else if (!fire) s.position.y += age * 4;
      s.scale.setScalar(fire ? (sea ? 0.01 : 34 * (0.4 + k)) : 12 + 26 * k);
      s.material.color.setHex(fire ? 0xff8a3a : sea ? 0xdfe8f5 : 0x3b3640);
      s.material.opacity = fire ? Math.max(0, 1 - age / 1.6) : Math.min(1, age * 5) * Math.max(0, 1 - age / 8) * 0.85;
    }
    if (age >= 0 && !this.lost.sea) {
      this.flameLight.position.set(this.lost.z, 14, this.lost.y);
      this.flameLight.intensity = 9000 * Math.exp(-age * 1.6);
      u.flame.value.copy(this.flameLight.position);
      u.power.value = 1.6 * Math.exp(-age * 1.6);
    }
  }

  aim(p, q, over, land) {
    const c = this.camera, w = this.canvas.clientWidth, H = this.canvas.clientHeight;
    if (w) c.setViewOffset(w, H, -this.shift[0] * w, -this.shift[1] * H, w, H);
    if (this.view !== "fly" && this.view !== "onboard") return super.aim(p, q, over, land);
    const { L, R } = this.size, tall = c.aspect < 1, o = this.orbit, f = this.now, up = new THREE.Vector3(0, 1, 0).applyQuaternion(q);
    const buzz = CALM || over ? 0 : f.level * (f.burning ? 1 : 0), t = performance.now() / 1000;
    if (this.view === "onboard" && !this.lost) {      // looking down the side of the booster from the fins
      const side = new THREE.Vector3(Math.cos(o.yaw), 0, Math.sin(o.yaw)).applyQuaternion(q);
      c.fov = tall ? 88 : 66;
      c.position.copy(p).addScaledVector(up, L - 1.6 * R).addScaledVector(side, R * 2.5);
      const at = p.clone().addScaledVector(up, -14).addScaledVector(side, R * 1.2);
      c.up.set(-Math.cos(o.yaw), 0, -Math.sin(o.yaw));
      c.lookAt(at);
      c.up.set(0, 1, 0);
    } else {
      const h = Math.max(p.y, 0), pitch = mix(0.17, 1.36, ease(h, 60, 800)) + (o.pitch - 0.12), d = o.dist * L / 41.2 * (tall ? 1.5 : 1.12);
      const m = this.lost ? new THREE.Vector3(land.z, 12, land.y) : p.clone().addScaledVector(up, L * 0.4);
      c.fov = 48;
      c.position.set(m.x + d * Math.cos(pitch) * Math.cos(o.yaw), Math.max(m.y + d * Math.sin(pitch), 3), m.z + d * Math.cos(pitch) * Math.sin(o.yaw));
      m.y -= mix(15, 6, ease(h, 40, 900));
      c.lookAt(m);
    }
    c.position.x += buzz * 0.12 * Math.sin(t * 91);
    c.position.y += buzz * 0.12 * Math.sin(t * 77 + 1);
    this.fill.position.copy(c.position).setY(c.position.y + 30);
    this.fill.target.position.copy(p);
    c.updateProjectionMatrix();
  }

  resize() {
    super.resize();
    this.rivalTrail.material.uniforms.size.value.set(this.canvas.clientWidth, this.canvas.clientHeight);
  }

  // a stick push (right, away from the camera) in simulation axes [y, z]
  push(right, away) {
    const a = this.orbit.yaw, fx = -Math.cos(a), fz = -Math.sin(a);
    return [right * fx + away * fz, right * -fz + away * fx];
  }
  // simulation point to pixels on the canvas; null behind the camera
  project(up, y, z) {
    const v = V(up, y, z).project(this.camera);
    return v.z > 1 ? null : [(v.x + 1) / 2 * this.canvas.clientWidth, (1 - v.y) / 2 * this.canvas.clientHeight];
  }
}
