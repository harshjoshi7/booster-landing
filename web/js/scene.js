// The photograph: sea, sky, landing deck, booster, flame and the light trail it leaves.
// Drawing only. Every position and attitude comes from the simulated flight.
import * as THREE from "three";

const V = (up, y, z) => new THREE.Vector3(z, up, y);   // simulation axes (up, y, z) to three.js (X = z, Y = up, Z = y)
const SUN = new THREE.Vector3(-0.94, 0.035, -0.34).normalize();

const SKY = `
  uniform vec3 sun;
  vec3 skyColour(vec3 d) {
    float h = max(d.y, 0.0), s = max(dot(normalize(vec3(d.x, 0.0, d.z)), normalize(vec3(sun.x, 0.0, sun.z))), 0.0);
    vec3 glow = mix(vec3(0.50, 0.42, 0.55), vec3(1.0, 0.56, 0.36), s * s);
    vec3 c = mix(glow, vec3(0.36, 0.42, 0.66), smoothstep(0.0, 0.16, h));
    c = mix(c, vec3(0.10, 0.19, 0.43), smoothstep(0.10, 0.42, h));
    c = mix(c, vec3(0.035, 0.075, 0.22), smoothstep(0.35, 0.95, h));
    return c + vec3(1.0, 0.62, 0.35) * 0.35 * pow(s, 12.0) * exp(-h * 14.0);
  }`;

const canvasTexture = (w, h, paint) => {
  const c = document.createElement("canvas");
  c.width = w; c.height = h;
  paint(c.getContext("2d"), w, h);
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  t.anisotropy = 8;
  return t;
};

let seed = 7;
const rnd = () => ((seed = (seed * 16807) % 2147483647) / 2147483647);

export class Photograph {
  constructor(canvas) {
    this.canvas = canvas;
    const r = (this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true, preserveDrawingBuffer: false }));
    r.toneMapping = THREE.ACESFilmicToneMapping;
    r.toneMappingExposure = 1.05;
    this.scene = new THREE.Scene();
    this.camera = new THREE.PerspectiveCamera(50, 1, 1, 60000);
    this.view = "tripod";
    this.orbit = { yaw: 0.9, pitch: 0.12, dist: 95 };
    this.scene.fog = new THREE.FogExp2(0x7d6f8f, 0.000035);
    this.scene.add(new THREE.HemisphereLight(0xa9b9ee, 0x4a4660, 2.3));
    const key = new THREE.DirectionalLight(0xffb083, 2.2);
    key.position.copy(SUN).multiplyScalar(100).setY(18);
    const fill = (this.fill = new THREE.DirectionalLight(0xb9c6f5, 1.5));
    this.scene.add(key, fill, fill.target);
    this.flameLight = new THREE.PointLight(0xffa258, 0, 0, 1.6);
    this.scene.add(this.flameLight);
    this.sky();
    this.sea();
    this.sites = { ship: this.ship(), pad: this.pad() };
    this.scene.add(this.sites.ship, this.sites.pad);
    this.trails();
    this.smoke();
    this.setSite("ship");
    this.dots = null;
    this.drag();
  }

  sky() {
    const m = new THREE.ShaderMaterial({
      side: THREE.BackSide, depthWrite: false, fog: false, toneMapped: false, uniforms: { sun: { value: SUN } },
      vertexShader: "varying vec3 d; void main(){ d = position; gl_Position = (projectionMatrix * vec4(mat3(viewMatrix) * position, 1.0)).xyww; }",
      fragmentShader: `varying vec3 d; ${SKY}
        float h31(vec3 p){ p = fract(p * vec3(127.1, 311.7, 74.7)); p += dot(p, p.yzx + 19.19); return fract((p.x + p.y) * p.z); }
        void main(){ vec3 n = normalize(d), c = skyColour(n);
          vec3 q = n * 210.0, g = floor(q); float r = h31(g), e = length(fract(q) - 0.5);
          c += vec3(0.8, 0.85, 1.0) * step(0.9965, r) * smoothstep(0.32, 0.0, e) * smoothstep(0.25, 0.7, n.y) * 0.8;
          gl_FragColor = vec4(c, 1.0); 
          #include <colorspace_fragment>
        }`,
    });
    const s = new THREE.Mesh(new THREE.SphereGeometry(100, 48, 32), m);
    s.frustumCulled = false;
    s.renderOrder = -10;
    this.scene.add(s);
  }

  sea() {
    this.seaMat = new THREE.ShaderMaterial({
      fog: false, toneMapped: false,
      uniforms: { sun: { value: SUN }, time: { value: 0 }, flame: { value: new THREE.Vector3() }, power: { value: 0 } },
      vertexShader: "varying vec3 w; void main(){ vec4 p = modelMatrix * vec4(position, 1.0); w = p.xyz; gl_Position = projectionMatrix * viewMatrix * p; }",
      fragmentShader: `varying vec3 w; uniform float time, power; uniform vec3 flame; ${SKY}
        vec2 hash(vec2 p){ p = fract(p * vec2(123.34, 456.21)); p += dot(p, p + 45.32); return fract(vec2(p.x * p.y, p.x + p.y)) * 2.0 - 1.0; }
        float noise(vec2 p){ vec2 i = floor(p), f = fract(p), u = f * f * (3.0 - 2.0 * f);
          return mix(mix(dot(hash(i), f), dot(hash(i + vec2(1,0)), f - vec2(1,0)), u.x), mix(dot(hash(i + vec2(0,1)), f - vec2(0,1)), dot(hash(i + vec2(1,1)), f - vec2(1,1)), u.x), u.y); }
        float waves(vec2 p){ return noise(p * 0.035 + time * 0.10) * 2.4 + noise(p * vec2(0.11, 0.16) - time * 0.22) * 0.9 + noise(p * 0.5 + time * 0.5) * 0.22; }
        void main(){
          vec3 v = w - cameraPosition; float dist = length(v); v /= dist;
          float e = 0.35 + dist * 0.004, k = 1.0 / (1.0 + dist * 0.0011);
          float a = waves(w.xz), b = waves(w.xz + vec2(e, 0.0)), c = waves(w.xz + vec2(0.0, e));
          vec3 n = normalize(vec3((a - b) / e * k, 1.0, (a - c) / e * k));
          vec3 r = reflect(v, n); r.y = abs(r.y);
          float f = 0.03 + 0.97 * pow(1.0 - max(dot(n, -v), 0.0), 5.0);
          vec3 col = mix(vec3(0.012, 0.035, 0.085), skyColour(r) * 0.9, f);
          vec3 l = flame - w; float ld = length(l); l /= ld;
          float g = pow(max(dot(r, l), 0.0), 90.0);
          col += vec3(1.0, 0.50, 0.20) * power * (g * 2.4 + 22.0 / (ld + 30.0) * max(dot(n, l), 0.0) * 0.6);
          col = mix(col, skyColour(vec3(v.x, 0.004, v.z)), 1.0 - exp(-dist * 0.00009 / (1.0 + cameraPosition.y * 0.0012) * (1.0 - 0.97 * smoothstep(0.02, 0.6, -v.y))));
          gl_FragColor = vec4(col, 1.0);
          #include <colorspace_fragment>
        }`,
    });
    const g = new THREE.PlaneGeometry(90000, 90000, 1, 1).rotateX(-Math.PI / 2);
    this.water = new THREE.Mesh(g, this.seaMat);
    this.scene.add(this.water);
  }

  target(size) {                                       // painted landing mark
    return canvasTexture(1024, 1024, (c, w) => {
      c.fillStyle = "#4a4d55"; c.fillRect(0, 0, w, w);
      for (let i = 0; i < 1600; i++) { c.fillStyle = `rgba(${rnd() > 0.5 ? "20,20,26" : "150,150,160"},${rnd() * 0.07})`; c.fillRect(rnd() * w, rnd() * w, rnd() * 60, rnd() * 6); }
      const m = w / size, ring = (r, t, col) => { c.strokeStyle = col; c.lineWidth = t * m; c.beginPath(); c.arc(w / 2, w / 2, r * m, 0, 7); c.stroke(); };
      ring(17, 0.9, "#e8e6df"); ring(8.5, 0.9, "#f2b233");
      c.fillStyle = "#e8e6df";
      for (let i = 0; i < 4; i++) { c.save(); c.translate(w / 2, w / 2); c.rotate(i * Math.PI / 2 + Math.PI / 4); c.fillRect(3 * m, -0.5 * m, 11 * m, 1 * m); c.restore(); }
    });
  }

  ship() {
    const g = new THREE.Group(), mat = (c, r = 0.8) => new THREE.MeshStandardMaterial({ color: c, roughness: r, metalness: 0.15 });
    const box = (w, h, d, x, y, z, m) => { const b = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), m); b.position.set(x, y, z); g.add(b); return b; };
    const hull = mat(0x23262f), grey = mat(0x5b6069), dark = mat(0x15171d);
    box(52, 7, 91, 0, -3.55, 0, hull);
    const deck = new THREE.Mesh(new THREE.PlaneGeometry(52, 52).rotateX(-Math.PI / 2), new THREE.MeshStandardMaterial({ map: this.target(52), roughness: 0.75 }));
    deck.position.y = 0.02;
    g.add(deck);
    for (const s of [-1, 1]) {
      box(52, 0.05, 19.4, 0, 0, s * 35.8, grey);
      box(44, 4.2, 0.6, 0, 2.1, s * 29, dark);                       // blast wall
      [[-15, 0x7a2f2a], [-8, 0x39506e], [8, 0x6b6e74], [15, 0x39506e]].forEach(([x, c]) => box(6, 2.6, 2.5, x, 1.35, s * 34, mat(c)));
      box(5, 3.4, 7, 21, 1.7, s * 39, grey);
      for (const t of [-1, 1]) { box(3, 9, 3, t * 24, -3, s * 43, dark); const m = box(0.3, 9, 0.3, t * 25, 4.5, s * 44.5, grey); m.castShadow = false; this.lamp(g, t * 25, 9.2, s * 44.5, t > 0 ? 0x9dffc8 : 0xff8a7a, 1.6); }
    }
    return g;
  }

  pad() {
    const g = new THREE.Group(), n = 160, shape = [];
    for (let i = 0; i < n; i++) { const a = i / n * 2 * Math.PI, r = 520 + 90 * Math.sin(a * 3 + 1) + 40 * Math.sin(a * 7) + 14 * Math.sin(a * 17); shape.push(new THREE.Vector2(r * Math.cos(a) - 180, r * Math.sin(a) * 1.7)); }
    const land = new THREE.Mesh(new THREE.ExtrudeGeometry(new THREE.Shape(shape), { depth: 5.5, bevelEnabled: true, bevelSize: 26, bevelThickness: 4, bevelSegments: 2 }).rotateX(-Math.PI / 2),
      new THREE.MeshStandardMaterial({ color: 0x4a5442, roughness: 1 }));
    land.position.y = -9.6;
    g.add(land);
    const slab = new THREE.Mesh(new THREE.CylinderGeometry(43, 43, 0.4, 72), new THREE.MeshStandardMaterial({ color: 0x6d6c6b, roughness: 0.9 }));
    slab.position.y = -0.2;
    const mark = new THREE.Mesh(new THREE.CircleGeometry(26, 64).rotateX(-Math.PI / 2), new THREE.MeshStandardMaterial({ map: this.target(52), roughness: 0.8 }));
    mark.position.y = 0.03;
    g.add(slab, mark);
    const road = new THREE.Mesh(new THREE.PlaneGeometry(260, 9).rotateX(-Math.PI / 2), new THREE.MeshStandardMaterial({ color: 0x4d4d50, roughness: 1 }));
    road.position.set(-170, 0.02, 0);
    g.add(road);
    for (let i = 0; i < 12; i++) { const a = i / 12 * 2 * Math.PI; this.lamp(g, 47 * Math.cos(a), 0.6, 47 * Math.sin(a), 0xffdf9e, 1.3); }
    for (let i = 0; i < 26; i++) this.lamp(g, -380 - rnd() * 240, 1 + rnd() * 9, (rnd() - 0.5) * 900, rnd() > 0.3 ? 0xffd9a0 : 0xbfd4ff, 2 + rnd() * 1.5);
    const bushes = new THREE.InstancedMesh(new THREE.IcosahedronGeometry(1, 1), new THREE.MeshStandardMaterial({ color: 0x3a4a36, roughness: 1, flatShading: true }), 420), m = new THREE.Matrix4();
    for (let i = 0; i < 420; i++) {
      const a = rnd() * 7, r = 75 + Math.sqrt(rnd()) * 390, s = 0.5 + rnd() * 1.3;
      const x = r * Math.cos(a) - 120, z = r * Math.sin(a) * 1.5;
      m.makeScale(s * 1.4, Math.hypot(x, z) < 70 || (Math.abs(z) < 9 && x < 0) ? 0 : s, s * 1.4).setPosition(x, 0, z);
      bushes.setMatrixAt(i, m);
    }
    g.add(bushes);
    return g;
  }

  lamp(g, x, y, z, colour, size) {
    this.lampTex ||= canvasTexture(256, 256, (c) => { const r = c.createRadialGradient(128, 128, 0, 128, 128, 128); for (let i = 0; i <= 16; i++) { const x = i / 16; r.addColorStop(x, `rgba(255,255,255,${(Math.exp(-x * x * 14) * (1 - x)).toFixed(4)})`); } c.fillStyle = r; c.fillRect(0, 0, 256, 256); });
    const s = new THREE.Sprite(new THREE.SpriteMaterial({ map: this.lampTex, color: colour, blending: THREE.AdditiveBlending, depthWrite: false, fog: false }));
    s.position.set(x, y, z);
    s.scale.setScalar(size);
    g.add(s);
  }

  setSite(name) {
    this.site = name;
    for (const k in this.sites) this.sites[k].visible = k === name;
    this.water.position.y = -5.4;
  }

  // Booster to the size of the simulated one. Local axes: Y along the body from the engine end, origin at the engine end.
  build(look) {
    const key = JSON.stringify(look);
    if (key === this.look) return;
    this.look = key;
    if (this.rocket) this.scene.remove(this.rocket);
    const { length: L, diameter: D, engines } = look, R = D / 2, g = (this.rocket = new THREE.Group());
    const skin = canvasTexture(512, 1024, (c, w, h) => {
      c.fillStyle = "#ecebe8"; c.fillRect(0, 0, w, h);
      c.fillStyle = "#1b1c21"; c.fillRect(0, 0, w, h * 0.13);
      const soot = c.createLinearGradient(0, h, 0, h * 0.28);
      soot.addColorStop(0, "rgba(38,35,37,.86)"); soot.addColorStop(0.45, "rgba(66,61,60,.5)"); soot.addColorStop(0.8, "rgba(90,84,82,.18)"); soot.addColorStop(1, "rgba(90,84,80,0)");
      c.fillStyle = soot; c.fillRect(0, h * 0.28, w, h);
      for (let i = 0; i < 240; i++) { const x = rnd() * w, y = h * (0.3 + rnd() * 0.6); c.fillStyle = `rgba(${rnd() > 0.45 ? "30,28,30" : "236,233,228"},${0.03 + rnd() * 0.1})`; c.fillRect(x, y, 2 + rnd() * 9, h * (0.05 + rnd() * 0.3)); }
      c.fillStyle = "rgba(236,235,232,.75)"; c.fillRect(0, h * 0.52, w, h * 0.012);
    });
    const white = new THREE.MeshStandardMaterial({ map: skin, roughness: 0.55, metalness: 0.05 }), dark = new THREE.MeshStandardMaterial({ color: 0x24252b, roughness: 0.5, metalness: 0.5 });
    const bell = R * (engines > 4 ? 0.26 : engines > 1 ? 0.36 : 0.62), y0 = Math.max(1.2, bell * 2.2);
    const body = new THREE.Mesh(new THREE.CylinderGeometry(R, R, L - y0, 48, 1), [white, dark, dark]);
    body.position.y = y0 + (L - y0) / 2;
    g.add(body);
    const bellGeo = new THREE.LatheGeometry([[0.45, 1], [0.42, 0.86], [0.62, 0.6], [0.85, 0.28], [1, 0]].map(([r, y]) => new THREE.Vector2(r * bell, y * y0 * 1.02)), 24);
    const bellMat = new THREE.MeshStandardMaterial({ color: 0x3a3a40, roughness: 0.35, metalness: 0.8, side: THREE.DoubleSide });
    const ring = Math.min(engines - 1, 8);
    for (let i = 0; i <= ring; i++) {
      const b = new THREE.Mesh(bellGeo, bellMat), a = i / Math.max(ring, 1) * 2 * Math.PI;
      if (i > 0) b.position.set(0.68 * R * Math.cos(a), 0, 0.68 * R * Math.sin(a));
      g.add(b);
    }
    const lattice = canvasTexture(128, 128, (c, w) => { c.clearRect(0, 0, w, w); c.strokeStyle = "#8d8a86"; c.lineWidth = 7; c.strokeRect(4, 4, w - 8, w - 8); c.lineWidth = 4; for (let i = -4; i < 5; i++) { c.beginPath(); c.moveTo(i * 25, 0); c.lineTo(i * 25 + w, w); c.moveTo(i * 25 + w, 0); c.lineTo(i * 25, w); c.stroke(); } });
    this.fins = [];
    this.legs = [];
    const finW = R * 0.85, leg = look.legs_span / 2 - R;
    for (let i = 0; i < 4; i++) {
      const f = new THREE.Group(), p = new THREE.Mesh(new THREE.BoxGeometry(finW * 1.25, 0.16 * R, finW), new THREE.MeshStandardMaterial({ map: lattice, alphaTest: 0.4, roughness: 0.6, metalness: 0.4, side: THREE.DoubleSide }));
      p.position.x = R + finW * 0.7;
      const h = new THREE.Group();
      h.rotation.y = i * Math.PI / 2;
      f.add(p); h.add(f);
      h.position.y = L - 3 * R / 1.83;
      g.add(h);
      this.fins.push(f);
      const l = new THREE.Group(), len = Math.hypot(leg, y0 + 1.5 * R) * 1.02;
      const arm = new THREE.Mesh(new THREE.BoxGeometry(0.22 * R, len, 0.62 * R), new THREE.MeshStandardMaterial({ color: 0x2b2c32, roughness: 0.6 }));
      arm.position.y = len / 2;
      const foot = new THREE.Mesh(new THREE.CylinderGeometry(0.34 * R, 0.42 * R, 0.16 * R, 16), dark);
      foot.position.y = len;
      l.add(arm, foot);
      l.position.set(R, y0 + 1.5 * R, 0);
      const strut = new THREE.Mesh(new THREE.CylinderGeometry(0.09 * R, 0.09 * R, 1, 8), dark), q = new THREE.Group();
      q.rotation.y = i * Math.PI / 2 + Math.PI / 4;
      q.add(l, strut);
      g.add(q);
      this.legs.push({ l, strut, open: Math.PI / 2 + Math.asin((y0 + 1.5 * R) / len), len, top: new THREE.Vector3(R, y0 + 1.5 * R + len * 0.62, 0) });
    }
    this.flame = new THREE.Group();
    const flameMat = (inner, outer, soft) => new THREE.ShaderMaterial({
      transparent: true, depthWrite: false, blending: THREE.AdditiveBlending, side: THREE.DoubleSide, fog: false, toneMapped: false,
      uniforms: { a: { value: new THREE.Color(inner) }, b: { value: new THREE.Color(outer) }, k: { value: 1 }, time: { value: 0 }, soft: { value: soft } },
      vertexShader: "varying vec2 u; varying vec3 n, e; void main(){ u = uv; vec4 p = modelViewMatrix * vec4(position, 1.0); n = normalize(normalMatrix * normal); e = normalize(-p.xyz); gl_Position = projectionMatrix * p; }",
      fragmentShader: `varying vec2 u; varying vec3 n, e; uniform vec3 a, b; uniform float k, time, soft;
        void main(){ float t = 1.0 - u.y, f = pow(abs(dot(n, e)), soft);
          float d = 0.88 + 0.12 * sin(t * 46.0 - time * 60.0) * (1.0 - t);
          gl_FragColor = vec4(mix(a, b, smoothstep(0.0, 0.55, t)) * f * d * k * pow(1.0 - t, 1.25) * smoothstep(0.0, 0.03, t + 0.02), 1.0); 
          #include <colorspace_fragment>
        }`,
    });
    const cone = (r0, r1, len, m) => { const pts = []; for (let i = 0; i <= 24; i++) { const s = i / 24; pts.push(new THREE.Vector2((r0 + (r1 - r0) * Math.sin(s * Math.PI * 0.62)) * (1 - 0.55 * s * s * s), -s * len)); } const c = new THREE.Mesh(new THREE.LatheGeometry(pts.reverse(), 32), m); return c; };
    this.flameParts = [cone(bell * 0.8, bell * 1.1, L * 0.55, flameMat("#fff6dc", "#ffb35c", 1.2)), cone(bell, bell * 2.5, L * 0.95, flameMat("#ffb766", "#ff6a2a", 2.2))];
    this.flame.add(...this.flameParts);
    const halo = new THREE.Sprite(new THREE.SpriteMaterial({ map: this.lampTex, color: 0xffa860, blending: THREE.AdditiveBlending, depthWrite: false, fog: false, opacity: 0.55 }));
    halo.scale.setScalar(L * 1.5);
    halo.position.y = -L * 0.12;
    this.flame.add(halo);
    g.add(this.flame);
    this.scene.add(g);
    this.size = { L, R };
  }

  trails() {
    // ribbons of constant width on screen, brightest in the middle, like a light smeared across film
    const ribbon = (width, core, edge, gain) => {
      const m = new THREE.ShaderMaterial({
        transparent: true, depthWrite: false, blending: THREE.AdditiveBlending, side: THREE.DoubleSide, fog: false, toneMapped: false,
        uniforms: { size: { value: new THREE.Vector2(1, 1) }, width: { value: width }, core: { value: new THREE.Color(core) }, edge: { value: new THREE.Color(edge) }, upto: { value: 1e9 }, gain: { value: gain } },
        vertexShader: `attribute vec3 other; attribute vec2 st; uniform vec2 size; uniform float width; varying float s, t;
          void main(){ vec4 a = projectionMatrix * modelViewMatrix * vec4(position, 1.0), b = projectionMatrix * modelViewMatrix * vec4(other, 1.0);
            vec2 d = (b.xy / b.w - a.xy / a.w) * size * (a.w * b.w > 0.0 ? 1.0 : -1.0); d = length(d) > 1e-4 ? normalize(d) : vec2(0.0, 1.0);
            s = st.x; t = st.y; a.xy += vec2(-d.y, d.x) * st.x * width / size * a.w; gl_Position = a; }`,
        fragmentShader: `uniform vec3 core, edge; uniform float upto, gain; varying float s, t;
          void main(){ if (t > upto) discard; float x = abs(s);
            gl_FragColor = vec4((core * exp(-x * x * 90.0) * 1.3 + edge * exp(-x * x * 7.0) * 0.42 * (1.0 - x)) * gain, 1.0); 
            #include <colorspace_fragment>
          }`,
      });
      const r = new THREE.Mesh(new THREE.BufferGeometry(), m);
      r.frustumCulled = false;
      r.visible = false;
      this.scene.add(r);
      return r;
    };
    this.burnTrail = ribbon(19, "#fff1d2", "#ff7a2e", 1);
    this.fallTrail = ribbon(7, "#b9cdfa", "#7f9ae8", 0.5);
    this.planLine = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineDashedMaterial({ color: 0xffffff, dashSize: 14, gapSize: 12, transparent: true, opacity: 0.45, fog: false }));
    this.planLine.frustumCulled = false;
    this.scene.add(this.planLine);
  }

  setRibbon(mesh, pts, times) {
    const n = pts.length;
    mesh.visible = n > 1;
    if (n < 2) return;
    const pos = new Float32Array(n * 6), oth = new Float32Array(n * 6), st = new Float32Array(n * 4), idx = [];
    for (let i = 0; i < n; i++) {
      const o = i < n - 1 ? pts[i + 1] : pts[i].clone().multiplyScalar(2).sub(pts[i - 1]);
      for (let j = 0; j < 2; j++) { pts[i].toArray(pos, i * 6 + j * 3); o.toArray(oth, i * 6 + j * 3); st[i * 4 + j * 2] = j ? 1 : -1; st[i * 4 + j * 2 + 1] = times[i]; }
      if (i < n - 1) idx.push(2 * i, 2 * i + 1, 2 * i + 2, 2 * i + 1, 2 * i + 3, 2 * i + 2);
    }
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.BufferAttribute(pos, 3));
    g.setAttribute("other", new THREE.BufferAttribute(oth, 3));
    g.setAttribute("st", new THREE.BufferAttribute(st, 2));
    g.setIndex(idx);
    mesh.geometry.dispose();
    mesh.geometry = g;
  }

  setPlan(points) {
    this.planLine.geometry.dispose();
    this.planLine.geometry = new THREE.BufferGeometry().setFromPoints(points.map((p) => V(p[0], p[1], p[2])));
    this.planLine.computeLineDistances();
  }

  // f(i) gives the frame at index i; frames are the simulated flight
  setFlight(flight) {
    this.flight = flight;
    if (!flight) { this.burnTrail.visible = this.fallTrail.visible = false; return; }
    const burn = [], tb = [], fall = [], tf = [];
    for (let i = 0; i < flight.n; i += 3) {
      const f = flight.frame(i), p = this.engineEnd(f);
      if (f.burning) { burn.push(p); tb.push(f.t); } else if (!burn.length) { fall.push(p); tf.push(f.t); }
    }
    if (fall.length && burn.length) { fall.push(burn[0]); tf.push(tb[0]); }
    this.setRibbon(this.burnTrail, burn, tb);
    this.setRibbon(this.fallTrail, fall, tf);
  }

  attitude(f) { return new THREE.Quaternion(f.q[3], f.q[1], f.q[2], f.q[0]); }
  engineEnd(f) { return V(f.x, f.y, f.z).add(new THREE.Vector3(0, -f.cg, 0).applyQuaternion(this.attitude(f))); }

  smoke() {
    const tex = canvasTexture(128, 128, (c) => { for (let i = 0; i < 40; i++) { const x = 64 + (rnd() - 0.5) * 60, y = 64 + (rnd() - 0.5) * 60, r = 14 + rnd() * 18, g = c.createRadialGradient(x, y, 0, x, y, r); g.addColorStop(0, "rgba(255,255,255,.12)"); g.addColorStop(1, "rgba(255,255,255,0)"); c.fillStyle = g; c.fillRect(0, 0, 128, 128); } });
    this.puffs = Array.from({ length: 90 }, (_, i) => {
      const s = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, color: 0x8b8494, transparent: true, depthWrite: false, opacity: 0 }));
      s.userData = { born: -2.6 + 2.6 * i / 90, a: rnd() * 2 * Math.PI, v: 16 + rnd() * 20, up: 0.6 + rnd() * 2.6, rot: rnd() * 7 };
      s.visible = false;
      this.scene.add(s);
      return s;
    });
  }

  // draw the moment t (seconds). time: animation clock for the sea and flicker
  draw(f, time) {
    const { L } = this.size, fl = this.flight, land = fl.frame(fl.n - 1);
    this.rocket.visible = true;
    const p = this.engineEnd(f), q = this.attitude(f), g = this.rocket;
    g.position.copy(p);
    g.quaternion.copy(q);
    const over = f.t >= land.t - 1e-6;
    if (over) { g.position.y = 0; g.quaternion.set(0, q.y, 0, q.w).normalize(); }
    this.flame.visible = f.burning && !over;
    this.flame.rotation.set(-f.gimbal[0], 0, f.gimbal[1]);
    const near = Math.min(1, (p.y + 3) / (L * 0.9));
    for (const m of this.flameParts) { m.material.uniforms.time.value = time; m.material.uniforms.k.value = 0.95 + 0.1 * Math.sin(time * 71); m.scale.set(1 + 0.8 * (1 - near), Math.max(near, 0.12) * (0.7 + 0.45 * f.level), 1 + 0.8 * (1 - near)); }
    this.fins.forEach((h, i) => { h.rotation.x = (i % 2 ? f.fin[0] : f.fin[1]) * (i < 2 ? 1 : -1); });
    const open = THREE.MathUtils.smoothstep(land.t - f.t, 1.5, 4.5), dep = 1 - open;
    for (const s of this.legs) {
      s.l.rotation.z = -s.open * dep;
      const tip = new THREE.Vector3(0, s.len * 0.62, 0).applyAxisAngle(new THREE.Vector3(0, 0, 1), s.l.rotation.z).add(s.l.position), d = tip.clone().sub(s.top), n = d.length();
      s.strut.visible = n > 0.3;
      s.strut.position.copy(s.top).addScaledVector(d, 0.5);
      s.strut.scale.y = n;
      s.strut.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), d.normalize());
    }
    // light: the flame, or in the finished photograph the whole burn
    const lit = f.burning && !over ? 1 : 0, src = new THREE.Vector3(0, -L * 0.2, 0).applyQuaternion(q).add(p);
    if (src.y < 2) src.y = 2;
    this.flameLight.position.copy(over ? new THREE.Vector3(12, 26, 14) : src);
    this.flameLight.intensity = lit * 4200 * (0.94 + 0.06 * Math.sin(time * 53)) + (over ? 900 : 0);
    this.seaMat.uniforms.flame.value.copy(over ? new THREE.Vector3(0, 260, 0) : src);
    this.seaMat.uniforms.power.value = lit * 1.0 + (over ? 0.55 : 0);
    this.seaMat.uniforms.time.value = time;
    for (const s of this.puffs) {
      const u = s.userData, age = f.t - (land.t + u.born) + (over ? 1.2 : 0);
      s.visible = age > 0 && land.t > 5;
      if (!s.visible) continue;
      const r = 6 + u.v * (1 - Math.exp(-age * 1.1)) * 1.5;
      s.position.set(r * Math.cos(u.a) + land.z, 1.5 + u.up * age, r * Math.sin(u.a) + land.y);
      s.scale.setScalar(7 + 9 * age);
      s.material.rotation = u.rot;
      s.material.opacity = 0.55 * Math.min(age * 3, 1) * Math.exp(-age * 0.42);
      s.material.color.setHex(over ? 0x8a8194 : 0xc4a596);
    }
    this.burnTrail.material.uniforms.upto.value = this.fallTrail.material.uniforms.upto.value = f.t;
    this.planLine.visible = !over && this.view !== "chase";
    this.aim(p, q, over, land);
    this.dress?.(f, time, over);
    this.renderer.render(this.scene, this.camera);
  }

  // no landing: the deck and an empty sky
  drawEmpty(time) {
    for (const o of [this.rocket, this.planLine, ...this.puffs]) o.visible = false;
    this.seaMat.uniforms.power.value = this.flameLight.intensity = 0;
    this.seaMat.uniforms.time.value = time;
    this.aim(new THREE.Vector3(), new THREE.Quaternion(), true, { y: 0, z: 0 });
    this.renderer.render(this.scene, this.camera);
  }

  aim(p, q, over, land) {
    const c = this.camera, { L } = this.size, o = this.orbit, tall = c.aspect < 1;
    if (this.view === "tripod") {
      // stand off to the side of the approach, low over the water, and never move: that is what makes it a long exposure
      const a = 0.42 + (o.yaw - 0.9), d = 265;
      c.fov = tall ? 72 : 58;
      c.position.set(d * Math.cos(a), 9 + 60 * (o.pitch - 0.12), d * Math.sin(a));
      c.lookAt(0, tall ? 140 : 104, -8);
    } else {
      const m = this.view === "chase" ? p.clone().add(new THREE.Vector3(0, L * 0.45, 0).applyQuaternion(q)) : new THREE.Vector3(land.z, L * 0.42, land.y);
      const d = o.dist * L / 41.2 * (tall ? 1.35 : 1), pitch = o.pitch;
      c.fov = 42;
      c.position.set(m.x + d * Math.cos(pitch) * Math.cos(o.yaw), Math.max(m.y + d * Math.sin(pitch), this.view === "deck" ? 2.5 : -2), m.z + d * Math.cos(pitch) * Math.sin(o.yaw));
      c.lookAt(m);
    }
    this.fill.position.copy(c.position).setY(c.position.y + 30);
    this.fill.target.position.copy(p);
    c.updateProjectionMatrix();
  }

  landings(points) {
    if (this.dots) { this.scene.remove(this.dots); this.dots = null; }
    if (!points) return;
    const g = new THREE.InstancedMesh(new THREE.CircleGeometry(0.55, 16).rotateX(-Math.PI / 2), new THREE.MeshBasicMaterial({ color: 0xffffff, fog: false }), points.length), m = new THREE.Matrix4(), c = new THREE.Color();
    points.forEach((p, i) => { m.setPosition(p[1], 0.12, p[0]); g.setMatrixAt(i, m); g.setColorAt(i, c.set(p[2] ? "#ffe9c4" : "#ff5b4d")); });
    this.dots = g;
    this.scene.add(g);
  }

  drag() {
    const el = this.canvas, held = new Map();
    let gap = 0;
    el.addEventListener("pointerdown", (e) => { held.set(e.pointerId, [e.clientX, e.clientY]); el.setPointerCapture(e.pointerId); });
    const up = (e) => { held.delete(e.pointerId); gap = 0; };
    el.addEventListener("pointerup", up);
    el.addEventListener("pointercancel", up);
    el.addEventListener("pointermove", (e) => {
      const a = held.get(e.pointerId);
      if (!a) return;
      if (held.size === 2) {
        held.set(e.pointerId, [e.clientX, e.clientY]);
        const [p, q] = [...held.values()], d = Math.hypot(p[0] - q[0], p[1] - q[1]);
        if (gap) this.zoom(gap / d);
        gap = d;
      } else {
        this.orbit.yaw += (e.clientX - a[0]) * 0.006;
        this.orbit.pitch = Math.min(Math.max(this.orbit.pitch + (e.clientY - a[1]) * 0.004, -0.25), 1.35);
        held.set(e.pointerId, [e.clientX, e.clientY]);
      }
      this.changed?.();
    });
    el.addEventListener("wheel", (e) => { if (this.view === "tripod") return; e.preventDefault(); this.zoom(Math.exp(e.deltaY * 0.001)); this.changed?.(); }, { passive: false });
  }
  zoom(k) { this.orbit.dist = Math.min(Math.max(this.orbit.dist * k, 45), 420); }

  resize() {
    const w = this.canvas.clientWidth, h = this.canvas.clientHeight;
    if (!w || !h) return;
    const r = Math.min(devicePixelRatio, 2);
    if (this.canvas.width === Math.floor(w * r) && this.canvas.height === Math.floor(h * r)) return;
    this.renderer.setPixelRatio(r);
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / h;
    for (const t of [this.burnTrail, this.fallTrail]) t.material.uniforms.size.value.set(w, h);
  }
}
