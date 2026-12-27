// What the downwash blows away close to the ground: bits of mown grass from the lawn, a thin
// dust from the runway.
import * as THREE from "three";

const COUNT = 400;
const BITS = { life: 1.1, size: [0.035, 0.035], alpha: 1, fall: 3.2, rise: 1.5 };
const DUST = { life: 1.6, size: [0.12, 0.55], alpha: 0.05, fall: 0, rise: 0.35 };

export class Dust {
  // paved(x, z): is that spot runway?
  constructor(paved) {
    this.paved = paved;
    this.parts = Array.from({ length: COUNT }, () => ({ left: 0, kind: BITS, p: new THREE.Vector3(), v: new THREE.Vector3() }));
    this.next = 0;
    this.due = 0;
    const geometry = new THREE.BufferGeometry();
    const attribute = (name, size) => geometry.setAttribute(name, new THREE.BufferAttribute(new Float32Array(COUNT * size), size)
      .setUsage(THREE.DynamicDrawUsage));
    attribute("position", 3);
    attribute("look", 3);              // size in m, alpha, direction of a grass bit (dust: -1)
    attribute("color", 3);
    this.tall = { value: 1 };
    this.object = new THREE.Points(geometry, new THREE.ShaderMaterial({
      transparent: true, depthWrite: false, uniforms: { tall: this.tall },
      vertexShader: `
        attribute vec3 look; attribute vec3 color; uniform float tall;
        varying vec4 shade; varying float turn;
        void main() {
          vec4 seen = modelViewMatrix * vec4(position, 1.0);
          gl_Position = projectionMatrix * seen;
          float pixels = look.x * projectionMatrix[1][1] * 0.5 * tall / max(-seen.z, 0.05);
          gl_PointSize = clamp(pixels, 1.0, 400.0);
          turn = look.z;
          shade = vec4(color, look.y * min(1.0, pixels * pixels));
        }`,
      fragmentShader: `
        varying vec4 shade; varying float turn;
        void main() {
          vec2 at = 2.0 * gl_PointCoord - 1.0;
          if (turn >= 0.0) at = vec2(dot(at, vec2(cos(turn), sin(turn))), 4.0 * dot(at, vec2(-sin(turn), cos(turn))));
          float r = length(at);
          gl_FragColor = vec4(shade.rgb, shade.a * (1.0 - smoothstep(0.3, 1.0, r)));
          #include <tonemapping_fragment>
          #include <colorspace_fragment>
        }`,
    }));
    this.object.frustumCulled = false;
    this.object.visible = false;
    const buffer = new THREE.Vector2();
    this.object.onBeforeRender = (renderer) => { this.tall.value = renderer.getDrawingBufferSize(buffer).y; };
  }

  spawn(part, heli, radius, strength) {
    const a = Math.random() * 2 * Math.PI;
    const r = radius * (0.5 + 0.9 * Math.random());
    const out = strength * (2.5 + 3 * Math.random());
    part.p.set(heli.x + Math.cos(a) * r, 0.02, heli.z + Math.sin(a) * r);
    part.kind = this.paved(part.p.x, part.p.z) ? DUST : BITS;
    part.v.set(Math.cos(a) * out, part.kind.rise * strength * Math.random(), Math.sin(a) * out);
    part.left = part.age = part.kind.life * (0.5 + 0.5 * Math.random());
    const tone = 0.7 + 0.6 * Math.random();
    part.color = part.kind === DUST ? [0.55, 0.52, 0.46] : [0.50 * tone, 0.46 * tone, 0.17 * tone];
    part.turn = part.kind === DUST ? -1 : Math.random() * Math.PI;
    part.spin = 8 * Math.random();
  }

  // strength: of the downwash on the ground, 0 to about 1.5; wind: m/s along x and z.
  update(dt, heli, radius, strength, wind) {
    this.due = strength > 0.25 ? this.due + dt * 240 * strength : 0;
    for (; this.due >= 1; this.due--) {
      this.spawn(this.parts[this.next], heli, radius, strength);
      this.next = (this.next + 1) % COUNT;
    }
    const { position, look, color } = this.object.geometry.attributes;
    let any = false;
    this.parts.forEach((part, i) => {
      part.left -= dt;
      if (part.left <= 0) return look.setXYZ(i, 0, 0, -1);
      any = true;
      const { p, v, kind } = part;
      const drag = Math.exp(-1.6 * dt);
      v.set(wind[0] + (v.x - wind[0]) * drag, v.y - kind.fall * dt, wind[1] + (v.z - wind[1]) * drag);
      p.addScaledVector(v, dt);
      if (p.y < 0.01) p.y = 0.01;
      const gone = 1 - part.left / part.age;
      position.setXYZ(i, p.x, p.y, p.z);
      look.setXYZ(i, kind.size[0] + (kind.size[1] - kind.size[0]) * gone, kind.alpha * Math.min(1, 6 * gone) * (1 - gone),
        kind === DUST ? -1 : (part.turn + part.spin * gone) % Math.PI);
      color.setXYZ(i, ...part.color);
    });
    this.object.visible = any;
    if (any) position.needsUpdate = look.needsUpdate = color.needsUpdate = true;
  }
}
