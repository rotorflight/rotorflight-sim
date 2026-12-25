import * as THREE from "three";
import { Cameras } from "./cameras.js";
import { FblHeli } from "./fbl.js";
import { Field } from "./field.js";
import { Hud } from "./hud.js";
import { Input } from "./input.js";
import { SimLink } from "./link.js";
import { RadioSetup } from "./setup.js";
import { Sound } from "./sound.js";

const hud = new Hud();
const link = new SimLink();
const input = new Input();
const sound = new Sound();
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

function bindControls(cameras, setup, heli) {
  const flip = (name) => {
    if (!input.toggle(name)) hud.toast("That switch is on your radio");
  };
  const actions = {
    arm: () => flip("arm"),
    motor: () => flip("motor"),
    hold: () => { if (!input.hold()) hud.toast("That switch is on your radio"); },
    acro: () => flip("acro"),
    reset: async () => {
      if (!await link.send("reset")) hud.toast("Reset failed: no connection to the simulator");
    },
    pause: () => link.send("pause"),
    camera: () => {
      cameras.toggleMode();
      hud.setButton("camera", { label: `View: ${cameras.mode}` });
    },
    canopy: () => {
      heli.canopy.visible = !heli.canopy.visible;
      hud.setButton("canopy", { pressed: heli.canopy.visible });
    },
    zoom: () => {
      cameras.autoZoom = !cameras.autoZoom;
      hud.setButton("zoom", { pressed: cameras.autoZoom });
    },
    sound: async () => hud.setButton("sound", { pressed: await sound.toggle() }),
    fullscreen: () => (document.fullscreenElement ? document.exitFullscreen() : document.documentElement.requestFullscreen()),
    radio: () => setup.toggle(),
    hide: () => {
      if (document.body.classList.toggle("hidden-hud")) hud.toast("Press H to show the overlay again");
    },
  };
  const keys = {
    1: "arm", 2: "motor", 3: "hold", 4: "acro", r: "reset", p: "pause", v: "camera", k: "canopy", z: "zoom",
    m: "sound", f: "fullscreen", c: "radio", h: "hide",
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
    if (event.ctrlKey || event.altKey || event.metaKey) return;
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
  document.title = `${config.name} – Rotorflight Simulator`;
  const scene = new THREE.Scene();
  const field = new Field(scene, renderer.capabilities.getMaxAnisotropy(), config.radius);
  const heli = new FblHeli(config);
  scene.add(heli.object);
  const cameras = new Cameras(config.pilot, config.radius, canvas);
  const setup = new RadioSetup(input);
  hud.describe(config);
  hud.buildWind(config.windLevels, (level) => link.send("wind", level));
  bindControls(cameras, setup, heli);
  input.onDevice = (pad) => {
    setup.show(pad);
    hud.setDevice(pad);
  };

  const resize = () => {
    renderer.setPixelRatio(Math.min(2, window.devicePixelRatio));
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
  let last = seconds();
  renderer.setAnimationLoop(() => {
    const now = seconds();
    const dt = Math.min(0.1, now - last);
    last = now;
    const state = link.buffer.sample(now);
    if (!state) return;

    if (resets !== null && state.resets !== resets) {
      cameras.snap = true;
      input.allOff();
      if (state.why === "user") hud.toast("Back at the start");
      if (state.why === "reboot") hud.toast("The flight controller rebooted in the air. Back at the start");
    }
    resets = state.resets;
    if (state.crash && !crash) hud.toast(state.crash);
    crash = state.crash;

    heli.update(state, state.paused ? 0 : dt);
    const position = heli.object.position;
    const [along, right, up] = state.vel;
    velocity.set(right, up, -along);
    field.update(state, position, config.radius, dt);
    cameras.update(position, velocity, dt);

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
