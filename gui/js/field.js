// The flying field: grass, runway, trees, hills, sky and a few objects to judge
// distance by. Everything is generated, there are no asset files.
//
// Axes: the start point is the origin, the runway runs along -Z, its right-hand
// side is +X. The model's ground is a flat plane, so everything in reach is flat too.
import * as THREE from "three";

const SUN = new THREE.Vector3(0.55, 0.72, 0.42).normalize();   // behind the pilot's right shoulder
// Moves a point along the sunlight to the ground (just above it).
const ALONG_SUN = new THREE.Matrix4().set(
  1, -SUN.x / SUN.y, 0, 0,
  0, 0, 0, 0.004,
  0, -SUN.z / SUN.y, 1, 0,
  0, 0, 0, 1);
const SKYLIGHT = 1.0;                // strength of the light from the surroundings
const HORIZON = "#c3d9e8";
const RUNWAY = { width: 11, from: -18, to: 165 };              // metres along the runway

function random(seed) {   // mulberry32: the field looks the same every time
  return () => {
    seed = (seed + 0x6d2b79f5) | 0;
    let t = Math.imul(seed ^ (seed >>> 15), 1 | seed);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

const NOISE_GLSL = `
  float hash(vec2 p) { p = fract(p * vec2(123.34, 456.21)); p += dot(p, p + 45.32); return fract(p.x * p.y); }
  float noise(vec2 p) {
    vec2 i = floor(p), f = fract(p); f = f * f * (3.0 - 2.0 * f);
    return mix(mix(hash(i), hash(i + vec2(1, 0)), f.x), mix(hash(i + vec2(0, 1)), hash(i + vec2(1, 1)), f.x), f.y);
  }
  float fbm(vec2 p) {
    float v = 0.0, a = 0.5;
    for (int i = 0; i < 5; i++) { v += a * noise(p); p = p * 2.03 + 17.1; a *= 0.5; }
    return v;
  }`;

function sky() {
  const material = new THREE.ShaderMaterial({
    side: THREE.BackSide, depthWrite: false, depthTest: false,
    uniforms: { sun: { value: SUN }, horizon: { value: new THREE.Color(HORIZON) }, pale: { value: 0 } },
    vertexShader: `
      varying vec3 dir;
      void main() { dir = position; gl_Position = projectionMatrix * mat4(mat3(modelViewMatrix)) * vec4(position, 1.0); }`,
    fragmentShader: `
      uniform vec3 sun, horizon; uniform float pale; varying vec3 dir;
      ${NOISE_GLSL}
      void main() {
        vec3 d = normalize(dir);
        float up = max(d.y, 0.0);
        vec3 color = mix(horizon, vec3(0.075, 0.24, 0.62), 1.0 - exp(-up * 3.2));
        float glow = max(dot(d, sun), 0.0);
        color += vec3(1.0, 0.85, 0.6) * (0.22 * pow(glow, 12.0) + 4.0 * smoothstep(0.9994, 0.9998, glow));
        vec2 p = d.xz / (up + 0.12) * 1.5;
        float cover = smoothstep(0.50, 0.80, fbm(p + 3.0));
        float shade = smoothstep(0.35, 0.9, fbm(p + 3.0 + sun.xz * 0.12));
        color = mix(color, mix(vec3(1.0), vec3(0.72, 0.77, 0.84), shade), cover * smoothstep(0.02, 0.25, up) * 0.85);
        color = mix(color, vec3(dot(color, vec3(0.2126, 0.7152, 0.0722))), pale);
        gl_FragColor = vec4(color, 1.0);
        #include <tonemapping_fragment>
        #include <colorspace_fragment>
      }`,
  });
  const mesh = new THREE.Mesh(new THREE.SphereGeometry(100, 32, 24), material);
  mesh.frustumCulled = false;
  mesh.renderOrder = -10;
  return mesh;
}

function grassTexture(rand) {
  const canvas = document.createElement("canvas");
  canvas.width = canvas.height = 512;
  const c = canvas.getContext("2d");
  c.fillStyle = "#808080";
  c.fillRect(0, 0, 512, 512);
  for (let i = 0; i < 26000; i++) {
    const v = 70 + rand() * 130;
    c.strokeStyle = `rgba(${v},${v},${v * 0.9},.5)`;
    const x = rand() * 512;
    const y = rand() * 512;
    c.beginPath();
    c.moveTo(x, y);
    c.lineTo(x + (rand() - 0.5) * 7, y + (rand() - 0.5) * 7);
    c.stroke();
  }
  const texture = new THREE.CanvasTexture(canvas);
  texture.wrapS = texture.wrapT = THREE.RepeatWrapping;
  return texture;
}

function ground(rand, anisotropy) {
  const detail = grassTexture(rand);
  detail.anisotropy = anisotropy;
  const material = new THREE.MeshLambertMaterial({ color: "#ffffff" });
  material.onBeforeCompile = (shader) => {
    shader.uniforms.detail = { value: detail };
    shader.vertexShader = shader.vertexShader
      .replace("#include <common>", "#include <common>\nvarying vec2 field;")
      .replace("#include <begin_vertex>", "#include <begin_vertex>\nfield = (modelMatrix * vec4(position, 1.0)).xz;");
    shader.fragmentShader = shader.fragmentShader
      .replace("#include <common>", `#include <common>
        varying vec2 field; uniform sampler2D detail;
        ${NOISE_GLSL}
        vec3 crop(vec2 p) {           // farmland: a patchwork of fields
          p = mat2(0.94, -0.34, 0.34, 0.94) * p;
          p.x += 40.0 * floor(p.y / 170.0);
          vec2 cell = floor(p / vec2(230.0, 170.0));
          float k = hash(cell + 7.3);
          vec3 c = k < 0.4 ? vec3(0.15, 0.27, 0.055) : k < 0.65 ? vec3(0.25, 0.32, 0.08)
                 : k < 0.85 ? vec3(0.46, 0.38, 0.16) : vec3(0.25, 0.18, 0.10);
          vec2 e = abs(fract(p / vec2(230.0, 170.0)) - 0.5) * vec2(230.0, 170.0);
          float hedge = smoothstep(4.0, 2.0, min(115.0 - e.x, 85.0 - e.y));
          return mix(c * (0.94 + 0.12 * sin(p.x * 0.9)), vec3(0.05, 0.10, 0.03), hedge);
        }`)
      .replace("#include <map_fragment>", `
        // Two scales of blades, stretched in contrast: the ground rushing past is
        // the main speed cue near the runway.
        float near = texture2D(detail, field / 2.3).r * 0.55 + texture2D(detail, field.yx / 13.0).r * 0.45;
        near = clamp((near - 0.5) * 2.4 + 0.5, 0.0, 1.0);
        float patches = fbm(field * 0.045);
        vec3 grass = mix(vec3(0.10, 0.20, 0.035), vec3(0.24, 0.31, 0.075), patches);
        // The mown part, in stripes.
        vec2 q = abs(field - vec2(0.0, -72.0)) - vec2(24.0, 105.0);
        float mown = 1.0 - smoothstep(-0.4, 0.4, max(q.x, q.y));
        vec3 lawn = vec3(0.20, 0.34, 0.075) * (0.9 + 0.2 * step(0.5, fract(field.x / 6.0))) * (0.85 + 0.3 * patches);
        vec3 land = mix(grass, lawn, mown);
        land = mix(land, crop(field), smoothstep(250.0, 262.0, length(field - vec2(0.0, -70.0)) + 30.0 * noise(field * 0.02)));
        diffuseColor.rgb = land * (0.45 + 1.1 * near);`);
  };
  const mesh = new THREE.Mesh(new THREE.PlaneGeometry(9000, 9000).rotateX(-Math.PI / 2), material);
  mesh.receiveShadow = true;
  mesh.renderOrder = -5;
  return mesh;
}

function runway(rand, anisotropy) {
  const length = RUNWAY.to - RUNWAY.from;
  const canvas = document.createElement("canvas");
  canvas.width = 256;
  canvas.height = 4096;
  const c = canvas.getContext("2d");
  const px = canvas.height / length;               // canvas y: far end at the top
  const w = canvas.width / RUNWAY.width;
  c.fillStyle = "#6f7275";
  c.fillRect(0, 0, canvas.width, canvas.height);
  for (let i = 0; i < 60000; i++) {
    c.fillStyle = `rgba(${rand() < 0.5 ? "40,42,45" : "165,168,170"},${rand() * 0.22})`;
    c.fillRect(rand() * 256, rand() * 4096, 1 + rand() * 2, 1 + rand() * 4);
  }
  c.strokeStyle = "rgba(35,36,38,.5)";
  for (let y = 0; y < canvas.height; y += 14 * px) { c.beginPath(); c.moveTo(0, y); c.lineTo(256, y + 3); c.stroke(); }
  c.fillStyle = "#eceeea";
  c.fillRect(0.35 * w, 0, 0.18 * w, canvas.height);
  c.fillRect(canvas.width - 0.53 * w, 0, 0.18 * w, canvas.height);
  for (let m = 14; m < length - 14; m += 12) c.fillRect(128 - 0.12 * w, m * px, 0.24 * w, 6 * px);
  for (const y of [2, length - 8]) {
    for (let i = 0; i < 6; i++) c.fillRect((1.3 + i * 1.5) * w, y * px, 0.75 * w, 6 * px);
  }
  const texture = new THREE.CanvasTexture(canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.anisotropy = anisotropy;
  // Lies in the ground plane: drawn right after it and without a depth test,
  // because the depth buffer can't separate the two at a distance.
  const mesh = new THREE.Mesh(
    new THREE.PlaneGeometry(RUNWAY.width, length).rotateX(-Math.PI / 2),
    new THREE.MeshLambertMaterial({ map: texture, depthTest: false, depthWrite: false }));
  mesh.position.z = -(RUNWAY.from + RUNWAY.to) / 2;
  mesh.receiveShadow = true;
  mesh.renderOrder = -4;
  return mesh;
}

// Where the heli starts: a mat on the runway with a ring to come back to.
function helipad(anisotropy) {
  const canvas = document.createElement("canvas");
  canvas.width = canvas.height = 512;
  const c = canvas.getContext("2d");
  c.fillStyle = "#2f5d3a";
  c.fillRect(0, 0, 512, 512);
  c.strokeStyle = "#f3f4ef";
  c.lineWidth = 14;
  c.strokeRect(14, 14, 484, 484);
  c.beginPath();
  c.arc(256, 256, 190, 0, 2 * Math.PI);
  c.stroke();
  c.fillStyle = "#f3f4ef";
  c.font = "bold 230px sans-serif";
  c.textAlign = "center";
  c.textBaseline = "middle";
  c.fillText("H", 256, 268);
  const map = new THREE.CanvasTexture(canvas);
  map.colorSpace = THREE.SRGBColorSpace;
  map.anisotropy = anisotropy;
  const mesh = new THREE.Mesh(new THREE.PlaneGeometry(1, 1).rotateX(-Math.PI / 2),
    new THREE.MeshLambertMaterial({ map, depthTest: false, depthWrite: false }));
  mesh.receiveShadow = true;
  mesh.renderOrder = -3;
  return mesh;
}

// A lumpy ball, darker underneath: one clump of leaves.
function leaves(rand, detail) {
  const geometry = new THREE.IcosahedronGeometry(1, detail);
  const p = geometry.attributes.position;
  const lumps = Array.from({ length: 7 }, () =>
    new THREE.Vector3(rand() - 0.5, rand() - 0.5, rand() - 0.5).normalize());
  const color = [];
  const v = new THREE.Vector3();
  for (let i = 0; i < p.count; i++) {
    v.fromBufferAttribute(p, i).normalize();
    const bump = lumps.reduce((m, l) => Math.max(m, v.dot(l)), 0);
    const r = 0.78 + 0.3 * bump ** 3 + 0.05 * Math.sin(v.x * 17 + v.y * 23 + v.z * 13);
    p.setXYZ(i, v.x * r, v.y * r, v.z * r);
    const shade = 0.55 + 0.45 * (v.y * 0.5 + 0.5) + 0.12 * Math.sin(v.x * 29) * Math.sin(v.z * 31) + 0.08 * Math.sin(v.y * 37 + v.x * 11);
    color.push(shade, shade, shade);
  }
  geometry.setAttribute("color", new THREE.Float32BufferAttribute(color, 3));
  // Icosahedron triangles share no vertices, so computed normals would be flat
  // facets. The ball's own direction is close enough and smooth.
  const normal = geometry.attributes.normal;
  for (let i = 0; i < p.count; i++) {
    v.fromBufferAttribute(p, i).normalize();
    normal.setXYZ(i, v.x, v.y, v.z);
  }
  return geometry;
}

function instances(geometry, material, items) {   // items: { p, s, turn, color }
  const mesh = new THREE.InstancedMesh(geometry, material, items.length);
  const matrix = new THREE.Matrix4();
  const q = new THREE.Quaternion();
  const up = new THREE.Vector3(0, 1, 0);
  items.forEach(({ p, s, turn = 0, color }, i) => {
    mesh.setMatrixAt(i, matrix.compose(p, q.setFromAxisAngle(up, turn), s));
    if (color) mesh.setColorAt(i, color);
  });
  mesh.computeBoundingSphere();
  return mesh;
}

function shadowSpot() {
  const canvas = document.createElement("canvas");
  canvas.width = canvas.height = 64;
  const c = canvas.getContext("2d");
  const g = c.createRadialGradient(32, 32, 4, 32, 32, 32);
  g.addColorStop(0, "rgba(0,10,0,.62)");
  g.addColorStop(1, "rgba(0,10,0,0)");
  c.fillStyle = g;
  c.fillRect(0, 0, 64, 64);
  return new THREE.CanvasTexture(canvas);
}

function trees(rand) {
  const group = new THREE.Group();
  const spots = [];
  const place = (x, z, size) => spots.push({ x, z, size });

  // A wood edge across the runway, a loose row behind the pilot, and clumps
  // further out. The approach and departure ends stay open.
  for (let z = -330; z < 190; z += 7) {
    for (let row = 0; row < 3; row++) {
      if (rand() < 0.8) place(-165 - row * 13 - rand() * 9 + 12 * Math.sin(z / 47), z + rand() * 6, 0.85 + rand() * 0.6);
    }
  }
  for (let z = -260; z < 130; z += 15) if (rand() < 0.65) place(92 + rand() * 24, z + rand() * 9, 0.7 + rand() * 0.6);
  for (let i = 0; i < 70; i++) {
    const a = rand() * 2 * Math.PI;
    const r = 330 + rand() * 1100;
    const x = Math.sin(a) * r;
    const z = -70 - Math.cos(a) * r;
    if (Math.abs(x) < 70 && r < 650) continue;
    const count = 4 + Math.floor(rand() * 14);
    for (let k = 0; k < count; k++) place(x + (rand() - 0.5) * 90, z + (rand() - 0.5) * 32, 0.8 + rand() * 0.8);
  }

  const trunks = [];
  const near = [[], []];
  const far = [];
  const shadows = [];
  for (const { x, z, size } of spots) {
    const height = 9 * size;
    const distant = Math.hypot(x, z + 70) > 300;
    const tint = new THREE.Color().setHSL(0.235 + rand() * 0.07, 0.42 + rand() * 0.2, 0.17 + rand() * 0.09);
    if (!distant) {
      trunks.push({ p: new THREE.Vector3(x, height * 0.2, z), s: new THREE.Vector3(size, height * 0.4, size) });
      shadows.push({ p: new THREE.Vector3(x - 1.6 * size, 0.03, z - 1.2 * size), s: new THREE.Vector3(9 * size, 1, 9 * size) });
    }
    const clumps = distant ? 2 : 4;
    for (let i = 0; i < clumps; i++) {
      const spread = height * 0.17;
      const r = height * (0.24 + rand() * 0.09) * (distant ? 1.25 : 1);
      const item = {
        p: new THREE.Vector3(x + (rand() - 0.5) * 2 * spread, height * (0.45 + 0.34 * i / (clumps - 1)), z + (rand() - 0.5) * 2 * spread),
        s: new THREE.Vector3(r, r * 0.86, r),
        turn: rand() * 6.3,
        color: tint.clone().offsetHSL(0, 0, (rand() - 0.5) * 0.04),
      };
      (distant ? far : near[i % 2]).push(item);
    }
  }
  const leaf = new THREE.MeshLambertMaterial({ vertexColors: true });
  near.forEach((items) => group.add(instances(leaves(rand, 3), leaf, items)));
  group.add(instances(leaves(rand, 1), leaf, far));
  group.add(instances(new THREE.CylinderGeometry(0.14, 0.24, 1, 7), new THREE.MeshLambertMaterial({ color: "#4a3a2a" }), trunks));
  group.add(instances(new THREE.PlaneGeometry(1, 1).rotateX(-Math.PI / 2), new THREE.MeshBasicMaterial({
    map: shadowSpot(), transparent: true, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -4, polygonOffsetUnits: -4,
  }), shadows));
  return group;
}

function hills() {
  const around = 220;
  const rings = 14;
  const position = [];
  const index = [];
  for (let r = 0; r <= rings; r++) {
    for (let i = 0; i <= around; i++) {
      const a = i / around * 2 * Math.PI;
      const radius = 1900 + 260 * r;
      const rise = Math.sin(Math.PI * Math.min(1, r / rings * 1.15)) ** 1.4;
      const h = rise * (85 + 60 * Math.sin(3 * a + 1) + 45 * Math.sin(7 * a + r * 0.2) + 22 * Math.sin(17 * a + r * 0.6));
      position.push(Math.sin(a) * radius, h - 2, Math.cos(a) * radius);
      if (r < rings && i < around) {
        const k = r * (around + 1) + i;
        index.push(k, k + 1, k + around + 1, k + 1, k + around + 2, k + around + 1);
      }
    }
  }
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.Float32BufferAttribute(position, 3));
  geometry.setIndex(index);
  geometry.computeVertexNormals();
  return new THREE.Mesh(geometry, new THREE.MeshLambertMaterial({ color: "#41602f", side: THREE.DoubleSide }));
}

function box(group, material, [w, h, d], [x, y, z], turn = 0) {
  const mesh = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), material);
  mesh.position.set(x, y, z);
  mesh.rotation.y = turn;
  group.add(mesh);
  return mesh;
}

// Things of a known size, mostly across the runway where the pilot looks.
function objects(rand) {
  const group = new THREE.Group();
  const paint = (color) => new THREE.MeshLambertMaterial({ color });
  const wood = paint("#8d6e4b");
  const straw = paint("#c9a850");

  const posts = [];
  for (let z = 60; z > -230; z -= 5) posts.push({ p: new THREE.Vector3(-42, 0.55, z), s: new THREE.Vector3(1, 1, 1) });
  group.add(instances(new THREE.BoxGeometry(0.1, 1.1, 0.1), wood, posts));
  for (const y of [0.5, 0.95]) box(group, wood, [0.04, 0.08, 290], [-42, y, -85]);

  const bales = [];
  for (let i = 0; i < 26; i++) {
    bales.push({
      p: new THREE.Vector3(-58 - rand() * 85, 0.62, 80 - rand() * 330),
      s: new THREE.Vector3(1, 1, 1), turn: rand() * 3,
    });
  }
  group.add(instances(new THREE.CylinderGeometry(0.65, 0.65, 1.2, 18).rotateZ(Math.PI / 2), straw, bales));

  // Club hut, benches and cars behind the pilot (seen from the chase camera).
  box(group, paint("#a9764a"), [6, 2.6, 10], [44, 1.3, -14]);
  const roof = new THREE.Mesh(new THREE.CylinderGeometry(0.1, 4.6, 1.7, 4, 1).rotateY(Math.PI / 4), paint("#6b2f28"));
  roof.scale.z = 1.65;
  roof.position.set(44, 3.4, -14);
  group.add(roof);
  for (const z of [6, 1, -28, -34]) box(group, wood, [0.8, 0.75, 2], [27, 0.38, z]);
  ["#9f2b2b", "#d8dadc", "#2b4f7d", "#3a3d40"].forEach((color, i) => {
    box(group, paint(color), [4.3, 0.75, 1.75], [58, 0.75, 18 - i * 3.4]);
    box(group, paint("#20262b"), [2.2, 0.6, 1.55], [58.2, 1.4, 18 - i * 3.4]);
  });
  return group;
}

class Windsock {
  constructor() {
    this.object = new THREE.Group();
    this.object.position.set(-19, 0, -38);
    const pole = new THREE.Mesh(new THREE.CylinderGeometry(0.04, 0.06, 5, 10), new THREE.MeshLambertMaterial({ color: "#e8e8e8" }));
    pole.position.y = 2.5;
    this.object.add(pole);
    this.heading = new THREE.Group();
    this.heading.position.y = 4.9;
    this.object.add(this.heading);
    // Five rings, each hanging from the one before.
    this.parts = [];
    let parent = this.heading;
    for (let i = 0; i < 5; i++) {
      const joint = new THREE.Group();
      joint.position.z = i ? 0.5 : 0.05;
      const r = (k) => 0.3 - 0.035 * k;
      const ring = new THREE.Mesh(
        new THREE.CylinderGeometry(r(i + 1), r(i), 0.5, 16, 1, true).rotateX(Math.PI / 2).translate(0, 0, 0.25),
        new THREE.MeshLambertMaterial({ color: i % 2 ? "#f4f4f0" : "#e8451f", side: THREE.DoubleSide }));
      joint.add(ring);
      parent.add(joint);
      this.parts.push(joint);
      parent = joint;
    }
    this.speed = 0;
  }

  update([along, right], time, dt) {
    const speed = Math.hypot(along, right);
    this.speed += (speed - this.speed) * (1 - Math.exp(-dt * 3));
    if (speed > 0.3) {
      const target = Math.atan2(right, -along);     // where the air moves to
      const turn = target - this.heading.rotation.y;
      this.heading.rotation.y += Math.atan2(Math.sin(turn), Math.cos(turn)) * (1 - Math.exp(-dt * 1.5));
    }
    const droop = 1.35 * Math.exp(-((this.speed / 3.5) ** 2));    // stretched out from about 6 m/s
    this.parts.forEach((joint, i) => {
      const flutter = 0.05 * Math.min(1, this.speed / 5) * Math.sin(time * (5 + this.speed) - i);
      joint.rotation.x = droop * (i ? 0.06 : 0.85) + flutter;
    });
  }
}

export class Field {
  constructor(scene, renderer) {
    const anisotropy = renderer.capabilities.getMaxAnisotropy();
    this.scene = scene;
    this.rotorDisks = [];
    const rand = random(20261222);
    scene.fog = new THREE.Fog(HORIZON, 250, 4600);
    this.windsock = new Windsock();
    this.helipad = helipad(anisotropy);
    this.sky = sky();
    scene.add(this.sky, ground(rand, anisotropy), runway(rand, anisotropy), this.helipad, trees(rand), hills(), objects(rand), this.windsock.object);

    this.sun = new THREE.DirectionalLight("#fff1d8", 3.2);
    this.sun.castShadow = true;
    // The shadow map only covers the aircraft, stretched far along the light:
    // its shadow stays sharp on the ground from any height it can be seen at.
    this.sun.shadow.mapSize.set(2048, 2048);
    this.sun.shadow.bias = -0.0004;
    this.sun.shadow.normalBias = 0.006;
    this.sun.position.copy(SUN);
    scene.add(this.sun, this.sun.target);
    this.surroundings(scene, renderer);
  }

  // The light from everywhere but the sun: a picture of the field all around, taken once,
  // lights everything and is what carbon, metal and the canopy reflect.
  surroundings(scene, renderer) {
    const daylight = new THREE.HemisphereLight("#cfe4ff", "#66703f", 1.5);       // only for the picture
    scene.add(daylight);
    this.helipad.visible = false;
    this.sky.material.uniforms.pale.value = 0.5;       // the eye takes daylight for white, a camera does not
    const camera = new THREE.PMREMGenerator(renderer);
    scene.environment = camera.fromScene(scene, 0, 0.1, 9000, { position: new THREE.Vector3(0, 3, 0) }).texture;
    scene.environmentIntensity = SKYLIGHT;
    camera.dispose();
    this.helipad.visible = true;
    this.sky.material.uniforms.pale.value = 0;
    scene.remove(daylight);
  }

  // rotorDisks: rotor.js, whose shadows lie on this field.
  setHeli(radius, rotorDisks) {
    for (const { shadow } of this.rotorDisks) {
      this.scene.remove(shadow);
      shadow.material.dispose();
    }
    this.rotorDisks = rotorDisks;
    this.scene.add(...rotorDisks.map((d) => d.shadow));
    this.radius = radius;
    this.helipad.scale.setScalar(Math.max(1.6, 3.2 * radius));
  }

  update(state, position, dt) {
    this.windsock.update(state.wind, performance.now() / 1000, dt);
    const reach = this.radius * 1.4;       // rotor and tail
    const camera = this.sun.shadow.camera;
    camera.left = camera.bottom = -reach;
    camera.right = camera.top = reach;
    camera.near = 1;
    camera.far = 20 + Math.min(900, (position.y + 5) / SUN.y);
    camera.updateProjectionMatrix();
    this.sun.target.position.copy(position);
    this.sun.position.copy(position).addScaledVector(SUN, 10);
    for (const disk of this.rotorDisks) disk.castOn(ALONG_SUN);
  }
}
