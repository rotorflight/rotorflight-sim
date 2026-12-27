// Trees and grass. The trees are pictures of detailed models, each from eight sides
// (assets/trees.webp): always the one that fits stands facing the camera. The grass is real
// blades close to the pilot, moved by the wind and by the heli's downwash; further out the
// ground's texture is all there is to see.
import * as THREE from "three";
import { SUN } from "./backdrop.js";

// The rows of trees.webp: width and height of the picture in metres at the size it is used in.
const JACARANDA = { row: 0, size: 19 };
const BROADLEAF = { row: 1, size: 12 };
const OLD_TREE = { row: 2, size: 12 };
const SHRUBS = { row: 3, size: 11 };

function treeSpots(rand) {
  const spots = [];
  const place = (x, z, scale, kinds) => spots.push({ x, z, kind: kinds[Math.floor(rand() * kinds.length)], scale });
  const tall = [JACARANDA, BROADLEAF, BROADLEAF, BROADLEAF, JACARANDA, BROADLEAF, OLD_TREE];

  // A wood edge across the runway with shrubs in front, a loose row behind the pilot, and
  // clumps further out. The approach and departure ends stay open.
  for (let z = -330; z < 190; z += 7) {
    const edge = -165 + 12 * Math.sin(z / 47);
    for (let row = 0; row < 3; row++) {
      if (rand() < 0.85) place(edge - row * 11 - rand() * 9, z + rand() * 6, 0.75 + rand() * 0.55, tall);
    }
    if (rand() < 0.6) place(edge + 5 + rand() * 5, z + rand() * 6, 0.5 + rand() * 0.4, [SHRUBS]);
  }
  for (let z = -260; z < 130; z += 15) if (rand() < 0.65) place(92 + rand() * 24, z + rand() * 9, 0.65 + rand() * 0.5, tall);
  for (let i = 0; i < 34; i++) {
    const a = rand() * 2 * Math.PI;
    const r = 260 + rand() * 260;
    const x = Math.sin(a) * r;
    const z = -Math.cos(a) * r;
    if (Math.abs(x) < 90) continue;
    const count = 3 + Math.floor(rand() * 9);
    for (let k = 0; k < count; k++) place(x + (rand() - 0.5) * 60, z + (rand() - 0.5) * 24, 0.65 + rand() * 0.6, k % 4 ? tall : [SHRUBS]);
  }
  return spots;
}

function treePictures(spots, rand, atlas) {
  const plane = new THREE.PlaneGeometry(1, 1).translate(0, 0.5, 0);
  const geometry = new THREE.InstancedBufferGeometry();
  geometry.index = plane.index;
  geometry.attributes = { ...plane.attributes };
  const each = (size, values) => new THREE.InstancedBufferAttribute(new Float32Array(spots.flatMap(values)), size);
  geometry.setAttribute("spot", each(4, ({ x, z, kind, scale }) => [x, z, kind.size * scale, kind.row]));
  geometry.setAttribute("tint", each(3, () => {
    const light = 0.85 + rand() * 0.4;
    return [light * (0.92 + rand() * 0.22), light, light * (0.72 + rand() * 0.16)];
  }));
  geometry.instanceCount = spots.length;
  const mesh = new THREE.Mesh(geometry, new THREE.ShaderMaterial({
    fog: true, side: THREE.DoubleSide, alphaToCoverage: true,
    // The alpha is only for the coverage: in the canvas it would let the page shine through.
    blending: THREE.CustomBlending, blendSrc: THREE.OneFactor, blendDst: THREE.ZeroFactor,
    blendSrcAlpha: THREE.ZeroFactor, blendDstAlpha: THREE.OneFactor,
    uniforms: { ...THREE.UniformsUtils.clone(THREE.UniformsLib.fog), atlas: { value: atlas } },
    vertexShader: `
      attribute vec4 spot; attribute vec3 tint;
      varying vec2 at; varying vec3 shade;
      #include <fog_pars_vertex>
      void main() {
        vec2 out_ = normalize(cameraPosition.xz - spot.xy);
        float side = mod(floor(atan(out_.x, out_.y) / 6.2831853 * 8.0 + 0.5), 8.0);
        at = vec2((side + mix(0.004, 0.996, uv.x)) / 8.0, 1.0 - (spot.w + 1.0 - mix(0.004, 0.996, uv.y)) / 4.0);
        shade = tint;
        vec4 mvPosition = viewMatrix * vec4(spot.x + out_.y * position.x * spot.z, position.y * spot.z, spot.y - out_.x * position.x * spot.z, 1.0);
        gl_Position = projectionMatrix * mvPosition;
        #include <fog_vertex>
      }`,
    fragmentShader: `
      varying vec2 at; varying vec3 shade; uniform sampler2D atlas;
      #include <common>
      #include <fog_pars_fragment>
      void main() {
        vec4 leaf = texture2D(atlas, at);
        vec2 texel = fwidth(at) * vec2(4096.0, 2048.0);
        // Mipmaps thin out the leaves with the distance; and the edge gets one pixel wide.
        float solid = leaf.a * (1.0 + 0.3 * max(0.0, log2(max(texel.x, texel.y))));
        solid = clamp((solid - 0.45) / max(fwidth(solid), 0.05) + 0.5, 0.0, 1.0);
        if (solid < 0.1) discard;
        gl_FragColor = vec4(leaf.rgb * shade * 1.55, solid);
        #include <tonemapping_fragment>
        #include <colorspace_fragment>
        #include <fog_fragment>
      }`,
  }));
  mesh.frustumCulled = false;
  return mesh;
}

// The shade under a tree: blots, as light falls through leaves.
function shadeUnder(spots, rand) {
  const canvas = document.createElement("canvas");
  canvas.width = canvas.height = 128;
  const c = canvas.getContext("2d");
  for (let i = 0; i < 90; i++) {
    const a = rand() * 2 * Math.PI;
    const r = 40 * Math.sqrt(rand());
    const x = 64 + Math.cos(a) * r;
    const y = 64 + Math.sin(a) * r;
    const size = 8 + rand() * 12;
    const g = c.createRadialGradient(x, y, 0, x, y, size);
    g.addColorStop(0, "rgba(8,14,4,.2)");
    g.addColorStop(1, "rgba(8,14,4,0)");
    c.fillStyle = g;
    c.fillRect(0, 0, 128, 128);
  }
  const mesh = new THREE.InstancedMesh(new THREE.PlaneGeometry(1, 1).rotateX(-Math.PI / 2), new THREE.MeshBasicMaterial({
    map: new THREE.CanvasTexture(canvas), transparent: true, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -4, polygonOffsetUnits: -4,
  }), spots.length);
  const matrix = new THREE.Matrix4();
  spots.forEach(({ x, z, kind, scale }, i) => {
    const size = kind.size * scale;
    const away = 0.45 * size / SUN.y;                // as far as half the tree's height throws it
    matrix.makeRotationY(i).scale(new THREE.Vector3(size, 1, size)).setPosition(x - SUN.x * away, 0.03, z - SUN.z * away);
    mesh.setMatrixAt(i, matrix);
  });
  mesh.computeBoundingSphere();
  return mesh;
}

export function trees(rand, atlas) {
  const spots = treeSpots(rand);
  const group = new THREE.Group();
  group.add(shadeUnder(spots, rand), treePictures(spots, rand, atlas));
  return group;
}

// One tuft: blades leaning outwards from a small spot, 1 m high and wide, dark at the foot.
function tuft(rand, blades) {
  const position = [];
  const color = [];
  for (let i = 0; i < blades; i++) {
    const a = rand() * 2 * Math.PI;
    const r = 0.5 * Math.sqrt(rand());
    const [x, z] = [Math.cos(a) * r, Math.sin(a) * r];
    const face = rand() * Math.PI;
    const [wx, wz] = [Math.cos(face) * 0.022, Math.sin(face) * 0.022];
    const height = 0.55 + rand() * 0.45;
    const lean = 0.1 + rand() * 0.35;
    const [lx, lz] = [Math.cos(a + rand() - 0.5) * lean, Math.sin(a + rand() - 0.5) * lean];
    const mid = [x + lx * 0.35, height * 0.55, z + lz * 0.35];
    const p = [[x - wx, 0, z - wz], [x + wx, 0, z + wz], [mid[0] + wx * 0.8, mid[1], mid[2] + wz * 0.8],
      [mid[0] - wx * 0.8, mid[1], mid[2] - wz * 0.8], [x + lx, height, z + lz]];
    const tone = 0.8 + rand() * 0.4;
    const dry = rand() < 0.18 ? 1.35 : 1;
    for (const k of [0, 1, 2, 0, 2, 3, 3, 2, 4]) {
      position.push(...p[k]);
      const light = tone * (0.45 + 0.75 * p[k][1]);
      color.push(light * dry, light, light * 0.9);
    }
  }
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.Float32BufferAttribute(position, 3));
  geometry.setAttribute("color", new THREE.Float32BufferAttribute(color, 3));
  // Lit like the ground it stands on, whichever way a blade faces.
  geometry.setAttribute("normal", new THREE.Float32BufferAttribute(position.map((_, i) => (i % 3 === 1 ? 1 : 0)), 3));
  return geometry;
}

export class Grass {
  // lawn: { x, z, wide, long } half sizes of the mown part around (0, z); runway: half its width.
  constructor(rand, lawn, runway) {
    this.object = new THREE.Group();
    this.uniforms = { time: { value: 0 }, wind: { value: new THREE.Vector2() }, wash: { value: new THREE.Vector4(0, 0, 1, 0) } };
    const material = new THREE.MeshLambertMaterial({ vertexColors: true, side: THREE.DoubleSide });
    material.onBeforeCompile = (shader) => {
      Object.assign(shader.uniforms, this.uniforms);
      shader.vertexShader = shader.vertexShader
        .replace("#include <common>", "#include <common>\nuniform float time; uniform vec2 wind; uniform vec4 wash;")
        // The light side of a blade is whichever is seen
        .replace("#include <project_vertex>", `
          vec4 blade = instanceMatrix * vec4(transformed, 1.0);
          float tall = blade.y;
          float speed = length(wind);
          float gust = 0.6 + 0.4 * sin(time * 1.3 + dot(blade.xz, vec2(0.13, 0.09)));
          vec2 push = wind * 0.035 * gust + 0.012 * (1.0 + speed) * vec2(sin(time * 3.1 + blade.x * 2.7), cos(time * 2.6 + blade.z * 3.1));
          vec2 off = blade.xz - wash.xy;            // the downwash runs outwards along the ground
          float far = length(off) / wash.z;
          push += off / max(length(off), 0.01) * wash.w * smoothstep(0.1, 0.8, far) * exp(-0.5 * far * far)
                  * (0.75 + 0.25 * sin(time * 19.0 - far * 9.0 + blade.x * 5.0));
          push *= min(1.0, 0.9 / max(length(push), 0.01));
          blade.xz += push * tall;
          blade.y *= 1.0 - 0.45 * dot(push, push);
          vec4 mvPosition = viewMatrix * blade;
          gl_Position = projectionMatrix * mvPosition;`);
      shader.fragmentShader = shader.fragmentShader.replace("#include <normal_fragment_begin>",
        "#include <normal_fragment_begin>\nnormal = normalize(vNormal);");
    };
    const shapes = [0, 1].map(() => tuft(rand, 16));
    const fill = (count, spot, height, color) => shapes.forEach((shape) => {
      const mesh = new THREE.InstancedMesh(shape, material, count >> 1);
      const matrix = new THREE.Matrix4();
      const tint = new THREE.Color();
      for (let i = 0; i < mesh.count; i++) {
        const [x, z] = spot();
        const h = height();
        const wide = h * (0.9 + rand() * 0.6) + 0.05;
        mesh.setMatrixAt(i, matrix.makeRotationY(rand() * 6.3).scale(new THREE.Vector3(wide, h, wide)).setPosition(x, 0, z));
        mesh.setColorAt(i, color(tint));
      }
      mesh.computeBoundingSphere();
      this.object.add(mesh);
    });

    // The rough grass around the mown part: dense along its edge, thinner behind.
    const beyond = () => 0.2 + 42 * rand() ** 2.2;
    fill(12000, () => {
      const side = rand() < 0.5 ? -1 : 1;
      return rand() < 0.8
        ? [side * (lawn.wide + beyond()), lawn.z + 60 - rand() * 150]
        : [(rand() - 0.5) * 2 * (lawn.wide + 20), lawn.z + lawn.long + beyond()];
    }, () => 0.22 + rand() * 0.3, (c) => c.setRGB(0.19 + rand() * 0.10, 0.19 + rand() * 0.06, 0.08));
    // The mown grass along the runway, only near the pilot: further away nobody sees the blades.
    fill(14000, () => [(rand() < 0.5 ? -1 : 1) * (runway + 0.02 + 9 * rand() ** 1.6), 16 - 44 * rand() ** 1.2],
      () => 0.035 + rand() * 0.035, (c) => c.setRGB(0.11 + rand() * 0.05, 0.16 + rand() * 0.05, 0.05));
  }

  // wind: m/s along x and z. heli: its position; thrust in g, radius of its rotor.
  // Returns the strength of the downwash on the ground.
  update(time, [x, z], heli, radius, thrust) {
    this.uniforms.time.value = time % 1000;
    this.uniforms.wind.value.set(x, z);
    const near = Math.exp(-heli.y / (4 * radius));
    const wash = 1.1 * Math.min(1.5, Math.abs(thrust)) * near;
    this.uniforms.wash.value.set(heli.x, heli.z, 2.2 * radius + 0.4 * heli.y, wash);
    return wash;
  }
}
