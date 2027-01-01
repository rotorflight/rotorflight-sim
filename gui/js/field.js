// The flying field: a photo for the sky and the horizon (backdrop.js), trees and grass
// (plants.js), and here the ground with the runway, and a few objects to judge distance by.
// The pictures are in gui/assets, everything else is generated. What can be hit stands where
// field.json says: the simulator (heli/obstacles.py) reads the same file.
//
// Axes: the start point is the origin, the runway runs along -Z, its right-hand
// side is +X. The model's ground is a flat plane, so everything in reach is flat too.
import * as THREE from "three";
import { BLUE, GRAPHITE, drawWordmark, loadBrand, wordmark } from "./brand.js";
import { Backdrop, EDGE, PHOTO_GLSL, SUN } from "./backdrop.js";
import { Dust } from "./dust.js";
import { Grass, trees } from "./plants.js";

// Moves a point along the sunlight to the ground (just above it).
const ALONG_SUN = new THREE.Matrix4().set(
  1, -SUN.x / SUN.y, 0, 0,
  0, 0, 0, 0.004,
  0, -SUN.z / SUN.y, 1, 0,
  0, 0, 0, 1);
const SKYLIGHT = 1.0;                // strength of the light from the surroundings
const HAZE = "#b4c3d2";
const RUNWAY = { width: 11, from: -18, to: 165 };              // metres along the runway
const LAWN = { z: -72, wide: 24, long: 105 };                  // mown: half its width and length around (0, z)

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

const glsl = (x) => x.toFixed(3);

// Meadow, mown lawn and runway are one surface. Each texture is laid twice, turned and in
// another size, so that no pattern repeats.
function ground(textures, backdrop) {
  const { meadow, lawn, asphalt } = textures;
  const length = RUNWAY.to - RUNWAY.from;
  const material = new THREE.MeshLambertMaterial({ color: "#ffffff" });
  material.onBeforeCompile = (shader) => {
    Object.assign(shader.uniforms, backdrop.uniforms, {
      meadow: { value: meadow }, lawn: { value: lawn }, asphalt: { value: asphalt }, centre: { value: backdrop.centre },
    });
    shader.vertexShader = shader.vertexShader
      .replace("#include <common>", "#include <common>\nvarying vec2 field;")
      .replace("#include <begin_vertex>", "#include <begin_vertex>\nfield = (modelMatrix * vec4(position, 1.0)).xz;");
    shader.fragmentShader = shader.fragmentShader
      .replace("#include <common>", `#include <common>
        varying vec2 field; uniform sampler2D meadow, lawn, asphalt; uniform vec3 centre;
        ${NOISE_GLSL}
        ${PHOTO_GLSL}
        const mat2 TURNED = mat2(0.826, 0.563, -0.563, 0.826);
        vec3 twice(sampler2D map, float size, vec3 mean) {
          vec3 fine = texture2D(map, field / size).rgb;
          vec3 coarse = texture2D(map, TURNED * field / (size * 4.3)).rgb;
          return fine * mix(vec3(1.0), coarse / mean, 0.7);
        }
        float bar(float x, float half_) {            // 1 within half_ of 0, its edge a pixel wide
          float w = max(fwidth(x), 0.004);
          return (1.0 - smoothstep(half_ - 0.5 * w, half_ + 0.5 * w, abs(x))) * min(1.0, 2.0 * half_ / w);
        }`)
      .replace("#include <map_fragment>", `
        float broad = fbm(field * 0.035);
        float patchy = fbm(field * 0.31 + 40.0);

        // The meadow: seed heads and dry spots give it brown shades
        vec3 land = twice(meadow, 2.7, vec3(0.117, 0.152, 0.030)) * (0.55 + 0.9 * patchy);
        land *= mix(vec3(1.18, 0.82, 1.55), vec3(0.90, 0.92, 1.35), smoothstep(0.32, 0.62, broad));

        vec2 q = abs(field - vec2(0.0, ${glsl(LAWN.z)})) - vec2(${glsl(LAWN.wide)}, ${glsl(LAWN.long)});
        float mown = 1.0 - smoothstep(-0.25, 0.25, max(q.x, q.y) + 0.8 * (patchy - 0.5));
        vec3 cut = twice(lawn, 1.7, vec3(0.058, 0.105, 0.021)) * (0.75 + 0.6 * patchy) * vec3(1.75, 1.6, 1.35);
        cut = mix(cut, dot(cut, vec3(0.3, 0.6, 0.1)) * vec3(1.05, 1.0, 0.62), 0.42) * 0.92;
        cut *= 0.94 + 0.12 * smoothstep(0.42, 0.58, abs(fract(field.x / 4.4) * 2.0 - 1.0));      // the mower went up and down
        cut *= mix(vec3(1.22, 1.03, 1.0), vec3(0.92, 1.0, 0.95), smoothstep(0.35, 0.6, broad));   // dry spots
        land = mix(land, cut, mown);

        // The runway, its edge frayed by the grass
        float along = -field.y - (${glsl(RUNWAY.from)});
        float off = max(abs(field.x) - ${glsl(RUNWAY.width / 2)}, max(-along, along - ${glsl(length)}));
        float paved = 1.0 - smoothstep(-0.03, 0.03, off + 0.30 * (noise(field * 2.3) - 0.35) * noise(field * 9.0 + 5.0));
        if (paved > 0.0) {
          float wear = fbm(field * vec2(0.9, 0.16) + 9.0);
          vec3 tar = twice(asphalt, 2.1, vec3(0.058, 0.060, 0.061)) * vec3(2.62, 2.42, 2.2) * (0.70 + 0.55 * wear);
          tar *= 1.0 - 0.16 * exp(-pow(abs(abs(field.x) - 0.9) / 0.5, 2.0));                     // where the wheels run
          float grain = texture2D(asphalt, field / 0.9).g / 0.060;
          float crack = bar(mod(along + 0.10 * (noise(vec2(field.x * 1.7, floor((along + 7.0) / 14.0) * 7.0)) - 0.5) + 7.0, 14.0) - 7.0, 0.014)
                      + bar(abs(field.x) - 2.75 + 0.05 * noise(vec2(along * 0.8, 3.0)), 0.008);
          tar *= 1.0 - 0.55 * min(1.0, crack);
          float lines = bar(abs(field.x) - ${glsl(RUNWAY.width / 2 - 0.44)}, 0.09);
          float dash = mod(along - 14.0, 12.0);
          lines += bar(field.x, 0.12) * step(14.0, along) * step(along, ${glsl(length - 14)}) * bar(dash - 3.0, 3.0);
          float end = min(along, ${glsl(length)} - along);
          lines += bar(mod(field.x + 4.2 + 0.375, 1.5) - 0.75, 0.375) * step(abs(field.x), 4.2) * bar(end - 5.0, 3.0);
          float paint = clamp(lines, 0.0, 1.0) * clamp(1.25 - 0.55 * grain * wear, 0.25, 0.95);
          tar = mix(tar, vec3(0.66, 0.66, 0.63) * (0.85 + 0.15 * grain), paint);
          land = mix(land, tar, paved);
        }
        diffuseColor.rgb = land;`)
      .replace("#include <dithering_fragment>", `
        // Towards its edge the ground becomes the photo's, which goes on behind it
        vec2 way = field - centre.xz;
        float r = length(way);
        float there = smoothstep(${glsl(EDGE * 0.4)}, ${glsl(EDGE * 0.9)}, r);
        if (there > 0.0) {
          vec3 beyond = photo(normalize(vec3(way.x, -0.006 * r, way.y)), 0.012) * (0.86 + 0.28 * patchy);
          gl_FragColor.rgb = mix(gl_FragColor.rgb, linearToOutputTexel(vec4(beyond, 1.0)).rgb, there);
        }`);
  };
  const mesh = new THREE.Mesh(new THREE.CircleGeometry(EDGE, 128).rotateX(-Math.PI / 2), material);
  mesh.receiveShadow = true;
  mesh.renderOrder = -5;
  return mesh;
}

// Where the heli starts: a mat on the runway with a ring to come back to.
function helipad(rand, anisotropy) {
  const canvas = document.createElement("canvas");
  canvas.width = canvas.height = 512;
  const c = canvas.getContext("2d");
  c.fillStyle = "#2b3238";
  c.fillRect(0, 0, 512, 512);
  c.strokeStyle = "#f3f4ef";
  c.lineWidth = 14;
  c.strokeRect(14, 14, 484, 484);
  c.strokeStyle = BLUE;
  c.beginPath();
  c.arc(256, 244, 180, 0, 2 * Math.PI);
  c.stroke();
  c.fillStyle = "#f3f4ef";
  c.font = "bold 230px sans-serif";
  c.textAlign = "center";
  c.textBaseline = "middle";
  c.fillText("H", 256, 256);
  drawWordmark(c, wordmark.colours, 256, 460, 330);
  for (let i = 0; i < 9000; i++) {                 // used outdoors: dust and scuffs
    c.fillStyle = `rgba(${rand() < 0.5 ? "20,24,18" : "190,185,165"},${rand() * 0.16})`;
    c.fillRect(rand() * 512, rand() * 512, 1 + rand() * 3, 1 + rand() * 2);
  }
  const map = new THREE.CanvasTexture(canvas);
  map.colorSpace = THREE.SRGBColorSpace;
  map.anisotropy = anisotropy;
  const mesh = new THREE.Mesh(new THREE.PlaneGeometry(1, 1).rotateX(-Math.PI / 2),
    new THREE.MeshLambertMaterial({ map, depthTest: false, depthWrite: false }));
  mesh.receiveShadow = true;
  mesh.renderOrder = -3;
  return mesh;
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

function box(group, material, [w, h, d], [x, y, z], turn = 0) {
  const mesh = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), material);
  mesh.position.set(x, y, z);
  mesh.rotation.y = turn;
  group.add(mesh);
  return mesh;
}

// Planks, a thatch of straw: lines of slightly different shades along the picture's height.
function streaks(rand, base, count, spread, gaps = 0) {
  const canvas = document.createElement("canvas");
  canvas.width = canvas.height = 256;
  const c = canvas.getContext("2d");
  c.fillStyle = base;
  c.fillRect(0, 0, 256, 256);
  for (let i = 0; i < count; i++) {
    c.fillStyle = `rgba(${rand() < 0.5 ? "25,16,8" : "255,238,200"},${rand() * spread})`;
    c.fillRect(rand() * 256, rand() * 256, 1 + rand() * 2, 20 + rand() * 120);
  }
  c.fillStyle = "rgba(15,9,5,.75)";
  for (let i = 0; i < gaps; i++) c.fillRect(i * 256 / gaps, 0, 2, 256);
  const texture = new THREE.CanvasTexture(canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.wrapS = texture.wrapT = THREE.RepeatWrapping;
  texture.anisotropy = 4;
  return texture;
}

// Things of a known size, mostly across the runway where the pilot looks.
// A printed sheet with the logo on it, its lower edge at y, facing along +X turned by `turn`.
function banner(group, [width, height], [x, y, z], turn) {
  const canvas = document.createElement("canvas");
  canvas.width = 1024;
  canvas.height = Math.round(1024 * height / width);
  const c = canvas.getContext("2d");
  c.fillStyle = GRAPHITE;
  c.fillRect(0, 0, canvas.width, canvas.height);
  c.fillStyle = BLUE;
  c.fillRect(0, canvas.height * 0.93, canvas.width, canvas.height * 0.07);
  drawWordmark(c, wordmark.colours, 512, canvas.height * 0.48, Math.min(900, canvas.height * 0.62 * 8.88));
  const map = new THREE.CanvasTexture(canvas);
  map.colorSpace = THREE.SRGBColorSpace;
  map.anisotropy = 8;
  const mesh = new THREE.Mesh(new THREE.PlaneGeometry(width, height).rotateY(Math.PI / 2), new THREE.MeshLambertMaterial({ map }));
  mesh.position.set(x, y + height / 2, z);
  mesh.rotation.y = turn;
  group.add(mesh);
}

function objects(rand, { hut, fence, tables, bale, bales }) {
  const group = new THREE.Group();
  const paint = (map) => new THREE.MeshLambertMaterial({ map });
  const wood = paint(streaks(rand, "#7d6a52", 500, 0.22));
  const planks = paint(streaks(rand, "#74573a", 700, 0.25, 12));
  const straw = paint(streaks(rand, "#b59a56", 2600, 0.35));
  const tiles = paint(streaks(rand, "#5e3a30", 500, 0.25, 16));

  const posts = [];
  for (let along = fence.from; along < fence.to; along += fence.every) {
    posts.push({ p: new THREE.Vector3(fence.right, 0.53 + rand() * 0.05, -along), s: new THREE.Vector3(1, 1, 1), turn: rand() * 0.4 });
  }
  group.add(instances(new THREE.CylinderGeometry(0.055, 0.065, 1.15, 8), wood, posts));
  for (const y of [0.5, 0.95]) box(group, wood, [0.04, 0.09, fence.to - fence.from], [fence.right, y, -(fence.from + fence.to) / 2]);

  group.add(instances(new THREE.CylinderGeometry(bale.radius, bale.radius, bale.length, 28).rotateZ(Math.PI / 2), straw,
    bales.map(([along, right, turn]) => ({ p: new THREE.Vector3(right, bale.up, -along), s: new THREE.Vector3(1, 1, 1), turn }))));

  // Club hut and benches behind the pilot (seen from the chase camera).
  const [x, z] = [hut.right, -hut.along];
  const { roof } = hut;
  box(group, planks, [hut.width, hut.height, hut.length], [x, hut.height / 2, z]);
  const slope = Math.atan2(roof.ridge - roof.low, roof.width / 2);
  for (const s of [-1, 1]) {                        // the tiles' upper side is the outline's
    const side = box(group, tiles, [Math.hypot(roof.ridge - roof.low, roof.width / 2), 0.12, roof.length],
      [x + s * (roof.width / 4 - 0.06 * Math.sin(slope)), (roof.ridge + roof.low) / 2 - 0.06 * Math.cos(slope), z]);
    side.rotation.z = -s * slope;
  }
  const gable = new THREE.Mesh(new THREE.CylinderGeometry(hut.width / 2, hut.width / 2, hut.length - 0.02, 3, 1).rotateX(Math.PI / 2).rotateZ(Math.PI).scale(1.155, 0.3, 1), planks);
  gable.position.set(x, 3.0, z);
  group.add(gable);
  const dark = new THREE.MeshLambertMaterial({ color: "#20262b" });
  const front = x - hut.width / 2 - 0.02;
  box(group, dark, [0.06, 2.0, 0.95], [front, 1.0, z + 3]);
  for (const along of [0.5, 3]) box(group, dark, [0.06, 0.9, 1.3], [front, 1.55, z - along]);
  banner(group, [4.2, 0.46], [front - 0.03, 2.03, z - 1.6], Math.PI);
  for (const along of [22.5, 62.5, 102.5]) banner(group, [6.4, 0.85], [fence.right + 0.08, 0.2, -along], 0);
  for (const [along, right] of tables.at) {         // tables with their benches
    const { width, length, height, bench } = tables;
    box(group, wood, [width, 0.06, length], [right, height - 0.03, -along]);
    for (const s of [-1, 1]) box(group, wood, [bench.width, 0.05, length], [right + s * bench.off, bench.height - 0.025, -along]);
    for (const e of [-0.7, 0.7]) box(group, wood, [1.6, 0.08, 0.08], [right, 0.40, -along + e]);
    for (const e of [-0.7, 0.7]) box(group, wood, [0.1, 0.75, 0.08], [right, 0.37, -along + e]);
  }
  return group;
}

class Windsock {
  constructor({ along, right, height, radius }) {
    this.object = new THREE.Group();
    this.object.position.set(right, 0, -along);
    const pole = new THREE.Mesh(new THREE.CylinderGeometry(0.67 * radius, radius, height, 10), new THREE.MeshLambertMaterial({ color: "#e8e8e8" }));
    pole.position.y = height / 2;
    this.object.add(pole);
    this.heading = new THREE.Group();
    this.heading.position.y = height - 0.1;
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
  static async load(scene, renderer) {
    const loader = new THREE.TextureLoader();
    const names = ["sky.jpg", "horizon.jpg", "meadow.jpg", "lawn.jpg", "asphalt.jpg", "trees.webp"];
    const [layout, sky, horizon, meadow, lawn, asphalt, atlas] = await Promise.all([
      loadBrand().then(() => fetch("field.json")).then((answer) => answer.json()), ...names.map((name) => loader.loadAsync(`assets/${name}`))]);
    for (const texture of [sky, horizon, meadow, lawn, asphalt, atlas]) texture.colorSpace = THREE.SRGBColorSpace;
    for (const texture of [meadow, lawn, asphalt]) {
      texture.wrapS = texture.wrapT = THREE.RepeatWrapping;
      texture.anisotropy = renderer.capabilities.getMaxAnisotropy();
    }
    atlas.anisotropy = 4;
    return new Field(scene, renderer, { sky, horizon, meadow, lawn, asphalt, atlas }, layout);
  }

  constructor(scene, renderer, textures, layout) {
    this.scene = scene;
    this.rotorDisks = [];
    const rand = random(20261222);
    scene.fog = new THREE.Fog(HAZE, 120, 3200);
    this.windsock = new Windsock(layout.windsock);
    this.helipad = helipad(rand, renderer.capabilities.getMaxAnisotropy());
    this.backdrop = new Backdrop(textures.sky, textures.horizon);
    this.ground = ground(textures, this.backdrop);
    this.grass = new Grass(rand, LAWN, RUNWAY.width / 2);
    this.dust = new Dust((x, z) => Math.abs(x) < RUNWAY.width / 2 && -z > RUNWAY.from && -z < RUNWAY.to);
    scene.add(this.backdrop.mesh, this.ground, this.helipad, trees(rand, textures.atlas, layout), objects(rand, layout), this.grass.object, this.dust.object, this.windsock.object);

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
    this.backdrop.gain.value = 1.35;               // the sky is brighter than its photo can show
    const camera = new THREE.PMREMGenerator(renderer);
    scene.environment = camera.fromScene(scene, 0, 0.1, 2000, { position: new THREE.Vector3(0, 3, 0) }).texture;
    scene.environmentIntensity = SKYLIGHT;
    camera.dispose();
    this.helipad.visible = true;
    this.backdrop.gain.value = 1;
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

  update(state, position, dt, eye) {
    const time = performance.now() / 1000;
    this.windsock.update(state.wind, time, dt);
    const wind = [state.wind[1], -state.wind[0]];
    const wash = this.grass.update(time, wind, position, this.radius, state.crash ? 0 : state.thrust);
    this.dust.update(state.paused ? 0 : dt, position, this.radius, wash, wind);
    this.backdrop.follow(eye);
    this.ground.position.set(this.backdrop.centre.x, 0, this.backdrop.centre.z);
    const reach = this.radius * 1.4;       // rotor and tail
    const camera = this.sun.shadow.camera;
    camera.left = camera.bottom = -reach;
    camera.right = camera.top = reach;
    camera.near = 1;
    camera.far = 20 + Math.min(900, (position.y + 5) / SUN.y);
    camera.updateProjectionMatrix();
    // The sun is a disk of half a degree: the higher the heli, the softer its shadow.
    const pixel = 2 * reach / this.sun.shadow.mapSize.x;
    this.sun.shadow.radius = Math.min(14, 1 + 0.0046 * position.y / SUN.y / pixel);
    this.sun.target.position.copy(position);
    this.sun.position.copy(position).addScaledVector(SUN, 10);
    for (const disk of this.rotorDisks) disk.castOn(ALONG_SUN);
  }
}
