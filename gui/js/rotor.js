// A turning rotor as the eye sees it: every blade smeared over the arc it sweeps in one
// exposure, so an arc while the rotor spools up and an even disk at speed. How much each spot
// is covered follows from the blade's chord, its colour from the blade's own paint.
//
// Built about y; the blade at azimuth 0 points along -z and the rotor turns towards +x.
import * as THREE from "three";

const TAU = 2 * Math.PI;
const EXPOSURE_S = 1 / 30;       // about what the eye takes in at once
const VISIBILITY = 2.5;          // drawn stronger than the true 3-5 %, which a screen loses
const SUN_SHARE = 0.75;          // of the light on the ground: what a full shadow takes away

const vertexShader = `
  varying vec2 at; varying float thickness;
  uniform float solid;
  void main() {
    at = position.xz;
    vec4 seen = modelViewMatrix * vec4(position, 1.0);
    // Blades are about an eighth as thick as wide: from the side the disk does not vanish.
    vec3 axis = cross((modelViewMatrix * vec4(0, 0, 1, 0)).xyz, (modelViewMatrix * vec4(1, 0, 0, 0)).xyz);
    float facing = abs(dot(axis / max(length(axis), 1e-6), normalize(seen.xyz)));
    thickness = 1.0 + solid * 0.12 / max(facing, 0.04);
    gl_Position = projectionMatrix * seen;
  }`;

const fragmentShader = `
  varying vec2 at; varying float thickness;
  uniform sampler2D paint; uniform vec3 tint;
  uniform float root, radius, chord, spacing, angle, smear, strength;
  float overlap(float x, float half_) {       // of a blade's width around x with the arc swept
    return max(0.0, min(x + half_, 0.0) - max(x - half_, -smear));
  }
  void main() {
    float r = length(at);
    float edge = fwidth(r);
    float inside = smoothstep(root - edge, root + edge, r) * (1.0 - smoothstep(radius - edge, radius, r));
    float half_ = 0.5 * chord / max(r, 0.001);
    float x = mod(atan(at.x, -at.y) - angle, spacing);
    float covered = (overlap(x, half_) + overlap(x - spacing, half_) + overlap(x - 2.0 * spacing, half_)) / smear;
    float dense = covered * thickness * strength;
    float alpha = dense / (1.0 + 2.0 * dense) * inside;       // or the disk gets black around the hub
    if (alpha < 0.002) discard;
    // No mipmaps from the jump of the arc's angle: the paint only changes along the radius.
    vec3 color = textureLod(paint, vec2(0.25, clamp((r - root) / (radius - root), 0.0, 1.0)), 0.0).rgb;
    gl_FragColor = vec4(color * tint, alpha);
    #include <tonemapping_fragment>
    #include <colorspace_fragment>
  }`;

export class RotorDisk {
  // rotor: { radius, root, chord }; paint: the blades' texture, v from root to tip.
  constructor({ radius, root, chord }, blades, paint) {
    this.spacing = TAU / blades;
    // The blades' path is a cone: as high as it is wide here, flattened to the coning angle.
    const cone = new THREE.CircleGeometry(radius, 96).rotateX(-Math.PI / 2);
    const p = cone.attributes.position;
    for (let i = 0; i < p.count; i++) p.setY(i, Math.hypot(p.getX(i), p.getZ(i)));
    const material = (tint, solid, more) => new THREE.ShaderMaterial({
      vertexShader, fragmentShader, transparent: true, depthWrite: false, side: THREE.DoubleSide, forceSinglePass: true, ...more,
      uniforms: {
        paint: { value: paint }, tint: { value: new THREE.Color(tint) }, solid: { value: solid },
        root: { value: root }, radius: { value: radius }, chord: { value: chord }, spacing: { value: this.spacing },
        angle: { value: 0 }, smear: { value: 1 }, strength: { value: 0 },
      },
    });
    this.mesh = new THREE.Mesh(cone, material("#ffffff", 1));
    this.mesh.frustumCulled = false;
    // A shadow map only knows lit and dark, so the thin shadow of the disk is a mesh of its own
    // on the ground. The field puts it there (castOn).
    this.shadow = new THREE.Mesh(cone, material("#000000", 0, { polygonOffset: true, polygonOffsetFactor: -4, polygonOffsetUnits: -4 }));
    this.shadow.matrixAutoUpdate = false;
    this.shadow.frustumCulled = false;
  }

  // Returns how much of the blades themselves is still to be seen, 1 = all: they give way to the disk.
  update(rpm, angle, coning = 0) {
    const smear = Math.min(this.spacing, rpm / 60 * TAU * EXPOSURE_S);
    const blurred = THREE.MathUtils.smoothstep(smear, 0.1, 0.9);
    this.mesh.visible = this.shadow.visible = blurred > 0;
    this.mesh.scale.y = Math.tan(coning) || 1e-4;
    for (const [{ material: { uniforms } }, strength] of [[this.mesh, VISIBILITY], [this.shadow, SUN_SHARE]]) {
      uniforms.angle.value = angle % TAU;
      uniforms.smear.value = Math.max(smear, 1e-3);
      uniforms.strength.value = strength * blurred;
    }
    return 1 - blurred;
  }

  // onGround: the matrix that moves a point along the sunlight to the ground.
  castOn(onGround) {
    this.mesh.updateWorldMatrix(true, false);
    this.shadow.matrix.multiplyMatrices(onGround, this.mesh.matrixWorld);
    this.shadow.matrixWorldNeedsUpdate = true;
  }
}

// Grips and yokes at speed: the solid of revolution they sweep, as dense as they cover it.
// profile: [distance from the shaft, half the height there, width of the part, colour], inside first.
export function hubBlur(profile, blades) {
  const ring = [...profile, ...profile.toReversed()];
  const points = ring.map(([r, h], i) => new THREE.Vector2(r, i < profile.length ? h : -h));
  const segments = 48;
  const geometry = new THREE.LatheGeometry(points, segments);
  const shades = ring.map(([r, , width, color]) => {
    const dense = 2 * VISIBILITY * blades * width / (TAU * r);      // 2: thicker than a blade
    return [...new THREE.Color(color), dense / (1 + dense)];
  });
  const colors = Array.from({ length: segments + 1 }, () => shades).flat(2);
  geometry.setAttribute("color", new THREE.Float32BufferAttribute(colors, 4));
  return new THREE.Mesh(geometry, new THREE.MeshLambertMaterial({ vertexColors: true, transparent: true, depthWrite: false }));
}
