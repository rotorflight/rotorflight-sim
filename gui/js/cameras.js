import * as THREE from "three";
import { NORMAL_FOV_DEG, autoZoomFov } from "./zoom.js";

const EYE_HEIGHT_M = 1.7;
const DEG = Math.PI / 180;

const MODES = ["pilot", "chase", "inspect"];

// The RC pilot's eye (fixed on the field, turning after the aircraft), a chase camera that
// follows the flight path, and a close look that the mouse turns (drag) and moves (wheel).
export class Cameras {
  constructor(canvas) {
    this.camera = new THREE.PerspectiveCamera(40, 1, 0.05, 9000);
    this.pilotEye = new THREE.Vector3();
    this.mode = "pilot";
    this.autoZoom = true;
    this.fov = NORMAL_FOV_DEG;
    this.heading = new THREE.Vector3(0, 0, -1);
    this.orbit = { turn: 0.8, tilt: 0.35, distance: 1 };
    this.bindMouse(canvas);
  }

  setHeli(pilot, radius) {
    this.pilotEye.set(pilot.side, EYE_HEIGHT_M, -pilot.along);
    this.radius = radius;
    this.span = 2 * radius;
    this.chase = 1.5 + 4 * radius;         // m behind the heli
    this.orbit.distance = 1.5 * radius;
    this.snap = true;
  }

  bindMouse(canvas) {
    canvas.addEventListener("pointerdown", (event) => canvas.setPointerCapture(event.pointerId));
    canvas.addEventListener("pointermove", (event) => {
      if (this.mode !== "inspect" || !event.buttons) return;
      this.orbit.turn -= event.movementX * 0.006;
      this.orbit.tilt = Math.min(1.5, Math.max(-0.6, this.orbit.tilt + event.movementY * 0.006));
    });
    canvas.addEventListener("wheel", (event) => {
      if (this.mode !== "inspect") return;
      event.preventDefault();
      this.orbit.distance = Math.min(8 * this.radius, Math.max(0.25 * this.radius, this.orbit.distance * Math.exp(event.deltaY * 0.001)));
    }, { passive: false });
  }

  toggleMode() {
    this.mode = MODES[(MODES.indexOf(this.mode) + 1) % MODES.length];
    this.snap = true;
  }

  // position, velocity: THREE.Vector3 in world axes.
  update(position, velocity, dt) {
    let fov = NORMAL_FOV_DEG;
    if (this.mode === "pilot") {
      this.camera.position.copy(this.pilotEye);
      if (this.autoZoom) fov = autoZoomFov(position.distanceTo(this.pilotEye), this.span);
      this.camera.lookAt(position);
    } else if (this.mode === "inspect") {
      const { turn, tilt, distance } = this.orbit;
      const flat = Math.cos(tilt) * distance;
      this.camera.position.set(position.x + Math.sin(turn) * flat, Math.max(0.03, position.y + Math.sin(tilt) * distance),
        position.z - Math.cos(turn) * flat);
      this.camera.lookAt(position);
    } else {
      // Behind the flight path rather than the tail: in a hover or a tumble the
      // tail points anywhere, and the view should not.
      const flat = new THREE.Vector3(velocity.x, 0, velocity.z);
      if (flat.length() > 3) {
        const blend = this.snap ? 1 : 1 - Math.exp(-dt * 2.5);
        this.heading.lerp(flat.normalize(), blend);
        if (this.heading.lengthSq() < 0.01) this.heading.copy(flat);
        this.heading.normalize();
      }
      this.camera.position.copy(position).addScaledVector(this.heading, -this.chase);
      this.camera.position.y = Math.max(0.4, position.y + 0.28 * this.chase);
      this.camera.lookAt(position.x, position.y + 0.3, position.z);
    }
    this.fov = this.snap ? fov : this.fov + (fov - this.fov) * (1 - Math.exp(-dt * 2));
    this.snap = false;
    // three.js wants the vertical field of view.
    this.camera.fov = 2 * Math.atan(Math.tan(this.fov * DEG / 2) / this.camera.aspect) / DEG;
    this.camera.updateProjectionMatrix();
  }

  resize(width, height) {
    this.camera.aspect = width / height;
  }
}
