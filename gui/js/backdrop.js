// The sky and the horizon: a photo all around (gui/assets), on a dome that stands on the edge
// of the ground. It carries its own light and haze, so it is shown as it is, without the
// renderer's tone mapping.
import * as THREE from "three";

export const EYE = new THREE.Vector3(0, 1.7, 9);    // where the photo is seen without distortion: the pilot
export const EDGE = 600;                            // m from there to the dome
const STAY = 250;                                   // m the camera can go before the dome comes along

// The sun as the photo has it, 62 deg up, turned to stand behind the pilot's right shoulder.
const SUN_PHOTO_DEG = 216.2;
const SUN_FIELD_DEG = 127;                          // clockwise from the runway's direction
const rad = THREE.MathUtils.degToRad;
export const SUN = new THREE.Vector3(Math.sin(rad(SUN_FIELD_DEG)) * Math.cos(rad(62.2)), Math.sin(rad(62.2)),
  -Math.cos(rad(SUN_FIELD_DEG)) * Math.cos(rad(62.2)));

// photo(d, spread): what is seen in direction d, in linear light. `spread` is the angle of a
// pixel: the mipmap comes from it, because the texture coordinates jump where the photo closes.
// sky.jpg covers the upper half; horizon.jpg is sharper and covers 11 deg above to 3 deg below
// the horizon, as two halves of 180 deg on top of each other, each 16 pixels wider at both ends.
export const PHOTO_GLSL = `
  uniform sampler2D photoSky, photoHorizon;
  vec3 photo(vec3 d, float spread) {
    float up = degrees(asin(clamp(d.y, -1.0, 1.0)));
    float turn = fract(atan(d.x, -d.z) / 6.2831853 + ${((SUN_PHOTO_DEG - SUN_FIELD_DEG) / 360).toFixed(6)});
    float side = floor(turn * 2.0);
    vec2 strip = vec2((16.0 + fract(turn * 2.0) * 8192.0) / 8224.0, 1.0 - 0.5 * (side + clamp((11.0 - up) / 14.0, 0.01, 0.985)));
    vec3 low = textureLod(photoHorizon, strip, log2(max(1.0, spread * 2607.6))).rgb;
    vec3 high = textureLod(photoSky, vec2(turn, clamp(up / 90.0, 0.0, 0.999)), log2(max(1.0, spread * 977.8))).rgb;
    return mix(low, high, smoothstep(9.5, 10.5, up));
  }`;

export class Backdrop {
  constructor(sky, horizon) {
    sky.wrapS = THREE.RepeatWrapping;
    this.uniforms = { photoSky: { value: sky }, photoHorizon: { value: horizon } };
    this.centre = EYE.clone();
    this.gain = { value: 1 };
    this.mesh = new THREE.Mesh(new THREE.SphereGeometry(EDGE, 64, 32), new THREE.ShaderMaterial({
      side: THREE.BackSide, depthWrite: false, depthTest: false,
      uniforms: { ...this.uniforms, gain: this.gain },
      vertexShader: `
        varying vec3 dir;
        void main() { dir = position; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }`,
      fragmentShader: `
        varying vec3 dir; uniform float gain;
        ${PHOTO_GLSL}
        void main() {
          vec3 d = normalize(dir);
          gl_FragColor = vec4(photo(d, length(fwidth(d))) * gain, 1.0);
          #include <colorspace_fragment>
        }`,
    }));
    this.mesh.position.copy(this.centre);
    this.mesh.frustumCulled = false;
    this.mesh.renderOrder = -10;
  }

  follow(eye) {
    const x = eye.x - EYE.x;
    const z = eye.z - EYE.z;
    const along = Math.max(0, 1 - STAY / Math.max(1, Math.hypot(x, z)));
    this.centre.set(EYE.x + x * along, EYE.y, EYE.z + z * along);
    this.mesh.position.copy(this.centre);
    this.mesh.scale.setScalar(Math.max(1, eye.y / (0.8 * EDGE)));     // a high camera stays inside
  }
}
