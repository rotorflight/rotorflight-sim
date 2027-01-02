import * as THREE from "three";
import { Cameras } from "./cameras.js";
import { FblHeli } from "./fbl.js";
import { Field } from "./field.js";
import { GpsPanel } from "./gps.js";
import { Hud } from "./hud.js";
import { Input } from "./input.js";
import { SimLink } from "./link.js";
import { loadModel } from "./models.js";
import { Panels, showBench, showHelis } from "./panels.js";
import { RadioLink } from "./radio.js";
import { ControllerSetup } from "./setup.js";
import { Sound } from "./sound.js";

const hud = new Hud();
const link = new SimLink();
const input = new Input();
const sound = new Sound();
const askAgain = (button) => {
  delete button.dataset.sure;
  button.textContent = "Restore original settings";
};
const seconds = () => performance.now() / 1000;

async function configWhenReady() {
  for (;;) {
    try {
      return await link.loadConfig();
    } catch {
      hud.setStatus("wait", "Waiting for the simulator…");
      await new Promise((done) => setTimeout(done, 1000));
    }
  }
}

function createRenderer(canvas) {
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, powerPreference: "high-performance" });
  renderer.shadowMap.enabled = true;
  renderer.toneMapping = THREE.NeutralToneMapping;
  renderer.toneMappingExposure = 0.95;
  return renderer;
}

// The graphics card gets a thing's shader and data when it is first drawn, which takes up to a
// quarter of a second. So everything is drawn once at the start, what only shows in flight as
// well (the blurred rotors, the dust), and then the picture as it should be.
function drawEverything(renderer, scene, camera) {
  const hidden = [];
  const culled = [];
  scene.traverse((object) => {
    if (!object.visible) hidden.push(object);
    if (object.frustumCulled) culled.push(object);
  });
  for (const object of hidden) object.visible = true;
  for (const object of culled) object.frustumCulled = false;
  renderer.render(scene, camera);
  for (const object of hidden) object.visible = false;
  for (const object of culled) object.frustumCulled = true;
  renderer.render(scene, camera);
}

// flown.heli is the 3D model of the moment: another one takes its place when the heli changes.
function bindControls(cameras, panels, flown) {
  const flip = (name) => {
    if (!input.toggle(name)) hud.toast("That switch is on your radio");
  };
  const tell = async (command, value) => {
    const ok = await link.send(command, value);
    if (!ok) hud.toast("No connection to the simulator");
    return ok;
  };
  input.onReset = () => tell("reset");
  const actions = {
    arm: () => flip("arm"),
    motor: () => flip("motor"),
    hold: () => { if (!input.hold()) hud.toast("That switch is on your radio"); },
    acro: () => flip("acro"),
    auto: () => input.toggleAuto(),
    reset: () => tell("reset"),
    pause: () => link.send("pause"),
    camera: () => {
      cameras.toggleMode();
      hud.setButton("camera", { label: `View: ${cameras.mode}` });
    },
    canopy: () => {
      flown.canopy = !flown.canopy;
      flown.heli.canopy.visible = flown.canopy;
      hud.setButton("canopy", { pressed: flown.canopy });
    },
    zoom: () => {
      cameras.autoZoom = !cameras.autoZoom;
      hud.setButton("zoom", { pressed: cameras.autoZoom });
    },
    sound: async () => hud.setButton("sound", { pressed: await sound.toggle() }),
    fullscreen: () => (document.fullscreenElement ? document.exitFullscreen() : document.documentElement.requestFullscreen()),
    radio: () => panels.toggle("radio"),
    helis: () => panels.toggle("helis"),
    bench: () => panels.toggle("bench"),
    gps: () => { if (flown.config.gps) panels.toggle("gps"); },
    defaults: async () => {           // asks by its label: the second press does it
      const button = document.getElementById("defaults");
      if (button.dataset.sure) {
        askAgain(button);
        flown.restore = flown.config.heli;
        if (await tell("defaults", flown.restore)) panels.toggle("bench");
        else flown.restore = null;
        return;
      }
      button.dataset.sure = "yes";
      button.textContent = "Press again to throw away all changes";
    },
    hide: () => {
      if (document.body.classList.toggle("hidden-hud")) hud.toast("Press H to show the overlay again");
    },
  };
  const keys = {
    1: "arm", 2: "motor", 3: "hold", 4: "acro", 5: "auto", r: "reset", p: "pause", v: "camera", k: "canopy", z: "zoom",
    m: "sound", f: "fullscreen", c: "radio", g: "gps", h: "hide",
  };

  for (const [id, action] of Object.entries(actions)) {
    const button = document.getElementById(id);
    button.addEventListener("click", () => {
      action();
      button.blur();             // or the space bar would press it again in flight
    });
  }
  // Rescue acts while it is held, on the page and on the space bar.
  const rescue = document.getElementById("rescue");
  rescue.addEventListener("pointerdown", () => input.setSwitch("rescue", true));
  for (const end of ["pointerup", "pointerleave", "pointercancel"]) {
    rescue.addEventListener(end, () => input.setSwitch("rescue", false));
  }
  window.addEventListener("keydown", (event) => {
    if (event.ctrlKey || event.altKey || event.metaKey || event.target.closest?.(".dialog")) return;   // a panel's own keys
    const key = event.key.toLowerCase();
    if (key === " ") input.setSwitch("rescue", true);
    else if (!input.key(key, true)) {
      if (!event.repeat && keys[key]) actions[keys[key]]();
      return;
    }
    event.preventDefault();      // the arrows and the space bar would scroll or press a button
  });
  window.addEventListener("keyup", (event) => {
    const key = event.key.toLowerCase();
    if (key === " ") input.setSwitch("rescue", false);
    else input.key(key, false);
  });
}

// A graphics card that can't keep up gets fewer pixels to draw, in steps, down to a good half
// in each direction. If even that doesn't help, the pixels are not what holds it up: back to
// all of them. (One step may show nothing: a screen only shows full, half, a third of its rate.)
class Sharpness {
  constructor() {
    this.share = 1;
    this.frames = [];
    this.first = 0;                   // the typical frame time at full resolution, s
  }

  // Returns whether the share of the full resolution has changed.
  frame(dt) {
    if (this.settled || dt >= 0.1) return false;       // 0.1: the page was in the background
    this.frames.push(dt);
    if (this.frames.length < 150) return false;
    const typical = this.frames.sort((a, b) => a - b)[75];
    this.frames = [];
    if (typical < 1 / 48) return false;
    if (this.share === 1) this.first = typical;
    if (this.share > 0.6) {
      this.share *= 0.8;
      return true;
    }
    this.settled = true;
    if (typical < 0.93 * this.first) return false;
    this.share = 1;
    return true;
  }
}

async function main() {
  const canvas = document.getElementById("view");
  let renderer;
  try {
    renderer = createRenderer(canvas);
  } catch {
    hud.fatal("This browser can't show 3D graphics (WebGL 2). Turn on hardware acceleration, or use another browser.");
    return;
  }

  const config = await configWhenReady();
  const scene = new THREE.Scene();
  let field;
  try {
    field = await Field.load(scene, renderer);
  } catch (error) {
    console.error(error);
    hud.fatal("The pictures of the flying field did not load. Restart fly.py, then reload this page.");
    return;
  }
  const cameras = new Cameras(canvas);
  const setup = new ControllerSetup(input);
  new RadioLink(input, (text) => hud.toast(text));
  const gps = new GpsPanel();
  const panels = new Panels({
    helis: { panel: "heli-panel" },
    bench: { panel: "bench-panel", onClose: () => askAgain(document.getElementById("defaults")) },
    gps: { panel: "gps-panel", onOpen: () => gps.open(), onClose: () => gps.close() },
    radio: { panel: "controller", onClose: () => setup.closed() },
  });
  const flown = { config: null, heli: null, canopy: true, loading: null, restore: null };

  // The heli that the simulator flies: at the start, and whenever it changes to another one.
  const show = async (next) => {
    const model = await loadModel(next.airframe);
    flown.config = next;
    if (flown.heli) {
      scene.remove(flown.heli.object);
      flown.heli.dispose();
    }
    flown.heli = new FblHeli(next, model);
    flown.heli.canopy.visible = flown.canopy;
    scene.add(flown.heli.object);
    field.setHeli(next.radius, flown.heli.rotorDisks);
    cameras.setHeli(next.pilot, next.radius);
    drawEverything(renderer, scene, cameras.camera);
    document.title = `${next.name} – Rotorflight Simulator`;
    hud.describe(next);
    showBench(next);
    showHelis(next, async (id) => {
      panels.toggle("helis");
      if (id !== flown.config.heli && !await link.send("heli", id)) hud.toast("No connection to the simulator");
    });
  };
  const change = async () => {
    try {
      await show(await link.loadConfig());
    } catch { /* the simulator is gone for a moment: the next state asks again */ }
    flown.loading = null;
  };
  await show(config);
  hud.buildWind(config.windLevels, (level) => link.send("wind", level));
  bindControls(cameras, panels, flown);
  input.onDevice = (pad) => hud.setDevice(pad);

  const sharpness = new Sharpness();
  const resize = () => {
    renderer.setPixelRatio(Math.min(2, window.devicePixelRatio) * sharpness.share);
    renderer.setSize(window.innerWidth, window.innerHeight, false);
    cameras.resize(window.innerWidth, window.innerHeight);
  };
  window.addEventListener("resize", resize);
  resize();
  link.open();
  input.open();

  const velocity = new THREE.Vector3();
  const toPilot = new THREE.Vector3();
  let resets = null;
  let crash = null;
  let restoring = false;
  let last = seconds();
  renderer.setAnimationLoop(() => {
    const now = seconds();
    const dt = Math.min(0.1, now - last);
    last = now;
    if (sharpness.frame(dt)) resize();
    const state = link.buffer.sample(now);
    if (!state) return;
    if (state.heli !== flown.config.heli) {
      if (flown.restore) hud.toast("The heli was changed meanwhile: no settings were restored");
      flown.restore = null;
      flown.loading ??= change();
      return;
    }
    const { heli, config } = flown;

    if (resets !== null && state.resets !== resets) {
      cameras.snap = true;
      if (state.again) input.flyAgain(state.why !== "user");
      else input.allOff();
      if (state.why === "user") hud.toast("Back at the start");
      restoring = state.why === "defaults";
      if (restoring) flown.restore = null;
      if (state.why === "reboot") hud.toast("The flight controller rebooted in the air. Back at the start");
    }
    resets = state.resets;
    if (restoring && state.fc === "ok" && state.blockers) {        // the firmware runs on them
      restoring = false;
      hud.toast("Original settings restored");
    }
    if (state.crash && !crash) hud.toast(state.crash);
    crash = state.crash;

    heli.update(state, state.paused ? 0 : dt);
    const position = heli.object.position;
    const [along, right, up] = state.vel;
    velocity.set(right, up, -along);
    cameras.update(position, velocity, dt);
    field.update(state, position, dt, cameras.camera.position);

    toPilot.copy(cameras.camera.position).sub(position);
    const listener = toPilot.length();
    sound.update({
      rpm: state.crash || state.paused ? 0 : state.rpm, rpmRef: config.rpm, thrust: Math.abs(state.thrust),
      throttle: state.thr, airspeed: state.air, distance: listener, gear: config.gear, blades: config.blades,
      tailMotor: config.tailMotor, tail: state.tail,
      closing: cameras.mode === "pilot" ? velocity.dot(toPilot) / Math.max(1, listener) : 0,
    });
    hud.showStatus(state, link.live, input);
    hud.update(state, position.distanceTo(cameras.pilotEye), input, now);
    renderer.render(scene, cameras.camera);
  });
}

main();
