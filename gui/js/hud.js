// The overlay: status line, buttons, numbers, sticks and a small artificial horizon.

import { STICK_MODES } from "./input.js";

const $ = (id) => document.getElementById(id);

// The firmware's arming blockers, in a pilot's words.
const BLOCKERS = {
  NOGYRO: "no gyro", FAILSAFE: "failsafe: no radio signal", RXLOSS: "no radio signal", BOXFAILSAFE: "failsafe switch",
  THROTTLE: "motor switch is on, turn it off (2)", ANGLE: "the heli is not level", BOOTGRACE: "starting up",
  CALIB: "calibrating, keep still", CLI: "the CLI is open", MSP: "the Configurator blocks arming (motor or setup tab)",
  RESCUE_SW: "rescue switch is on", REBOOT_REQD: "reboot needed after a settings change",
  NO_ACC_CAL: "accelerometer not calibrated", ARMSWITCH: "turn the arm switch off first (1)", BST: "starting up",
};

export class Hud {
  constructor() {
    this.values = Object.fromEntries(["speed", "height", "distance", "climb", "rpm", "throttle", "collective", "battery", "current", "load", "wind", "gps"]
      .map((name) => [name, $(`v-${name}`)]));
    this.horizon = $("horizon").getContext("2d");
    this.sticks = $("sticks").getContext("2d");
    this.nextUpdate = 0;
  }

  describe(config) {
    this.config = config;
    $("gps").hidden = !config.gps;
    this.setButton("helis", { label: `Heli: ${config.name}` });
    this.hint = config.pypy ? "" : ". It runs twice as fast with PyPy, see heli/README.md";
  }

  buildWind(levels, onSelect) {
    this.wind = levels.map((level) => {
      const button = document.createElement("button");
      button.textContent = level;
      button.addEventListener("click", () => {
        onSelect(level);
        button.blur();
      });
      $("wind").append(button);
      return { level, button };
    });
  }

  setDevice(pad) {
    if (pad) this.toast(`Flying with ${pad.id.replace(/\s*\(.*\)$/, "") || pad.id}`);
    document.body.classList.toggle("has-radio", Boolean(pad));
  }

  // What stands between the pilot and flying, most basic first.
  showStatus(state, live, input) {
    if (!live) return this.setStatus("error", "Connection to the simulator lost. Is fly.py still running?");
    if (state.fc === "error") return this.setStatus("error", "The firmware did not start. See fly.py's console");
    if (state.fc === "boot") return this.setStatus("wait", "The flight controller is starting…");
    if (input.replaced) return this.setStatus("error", "Another window has the sticks. Reload this one to take them back");
    if (!input.socket) return this.setStatus("wait", "Connecting the sticks…");
    if (input.radioSilent) return this.setStatus("error", "Radio lost. Switch it on again, or disconnect the dongle under Controller");
    if (input.busy || input.learning) return this.setStatus("wait", "Setting up the controller: the heli doesn't get your sticks meanwhile");
    if (state.crash) return this.setStatus("error", `Crashed: ${state.crash}`);
    if (state.paused) return this.setStatus("wait", "Paused (P)");
    if (state.rearming && !state.armed && !state.blockers?.length) return this.setStatus("wait", "Arming again…");
    if (input.armOffFirst || (state.disarmFirst && input.switches.arm && !state.rearming)) return this.setStatus("wait", "Turn the arm switch off, then on again");
    if (state.armed) {
      const slow = state.speed < 0.95 ? ` – slow motion: this computer only manages ${Math.round(100 * state.speed)} % of real time${this.hint}` : "";
      const motor = [input.onRadio("motor") ? "motor off: start it with your switch" : "motor off: 2 starts it", "throttle hold (autorotation)", "motor on"][input.switches.motor];
      return this.setStatus(slow ? "wait" : "ok", `Armed, ${motor}${slow}`);
    }
    if (state.blockers === null) return this.setStatus("wait", "The flight controller is starting…");
    if (state.blockers.length) {
      return this.setStatus("wait", `Not ready to arm: ${state.blockers.map((b) => BLOCKERS[b] ?? b).join(", ")}`);
    }
    return this.setStatus("ok", input.bindings.arm && input.bindings.arm.kind !== "toggle" ? "Ready. Arm with your switch" : "Ready. Press 1 to arm");
  }

  setStatus(state, text) {
    if (this.statusText === text) return;
    this.statusText = text;
    $("status").dataset.state = state;
    $("status-text").textContent = text;
  }

  setButton(id, { pressed, label }) {
    const button = $(id);
    if (pressed !== undefined) button.setAttribute("aria-pressed", String(pressed));
    if (label) button.firstChild.textContent = `${label} `;
  }

  toast(text) {
    const box = $("toast");
    box.textContent = text;
    box.classList.add("show");
    clearTimeout(this.toastTimer);
    this.toastTimer = setTimeout(() => box.classList.remove("show"), 2600);
  }

  fatal(text) {
    $("fatal-text").textContent = text;
    $("fatal").hidden = false;
  }

  update(state, distance, input, now) {
    this.drawHorizon(state);
    this.drawSticks(input.sticks, STICK_MODES[input.mode]);
    if (now < this.nextUpdate) return;   // digits at 10 Hz stay readable
    this.nextUpdate = now + 0.1;
    const v = this.values;
    v.speed.textContent = Math.hypot(state.vel[0], state.vel[1]).toFixed(1);
    v.height.textContent = Math.max(0, state.height).toFixed(1);
    v.distance.textContent = distance.toFixed(0);
    v.climb.textContent = (state.vel[2] + 0).toFixed(1).replace("-0.0", "0.0");
    v.rpm.textContent = state.rpm;
    v.throttle.textContent = (100 * state.thr).toFixed(0);
    v.collective.textContent = (100 * state.coll).toFixed(0);
    v.load.textContent = state.g.toFixed(1);
    v.battery.textContent = (100 * state.soc).toFixed(0);
    $("v-volts").textContent = `% ${state.volts.toFixed(1)} V`;
    v.battery.classList.toggle("low", state.soc < 0.2);
    v.current.textContent = state.amps.toFixed(0);
    v.wind.textContent = Math.hypot(...state.wind).toFixed(1);
    v.gps.textContent = state.gps ? state.gps[1] : "off";
    $("v-fix").textContent = state.gps ? `sats, ${state.gps[0] ? "fix" : "no fix"}` : "";
    v.gps.classList.toggle("low", Boolean(state.gps && !state.gps[0]));
    for (const { level, button } of this.wind) button.setAttribute("aria-pressed", String(level === state.windLevel));
    const { arm, motor, acro, rescue, auto } = input.switches;
    this.setButton("arm", { pressed: Boolean(arm) });
    this.setButton("motor", { pressed: motor === 2 });
    this.setButton("hold", { pressed: motor === 1 });
    this.setButton("acro", { pressed: Boolean(acro), label: acro ? "Mode: acro" : "Mode: angle" });
    this.setButton("rescue", { pressed: Boolean(rescue) });
    this.setButton("auto", { pressed: Boolean(auto) });
  }

  drawSticks(sticks, [leftX, leftY, rightX, rightY]) {
    const c = this.sticks;
    const size = c.canvas.height;
    c.clearRect(0, 0, c.canvas.width, size);
    [[0, leftX, leftY], [c.canvas.width - size, rightX, rightY]].forEach(([left, nameX, nameY]) => {
      const [x, y] = [sticks[nameX], sticks[nameY]];
      const r = size / 2 - 10;
      c.strokeStyle = "rgba(255,255,255,.35)";
      c.lineWidth = 2;
      c.strokeRect(left + 2, 2, size - 4, size - 4);
      c.beginPath();
      c.moveTo(left + size / 2, 8); c.lineTo(left + size / 2, size - 8);
      c.moveTo(left + 8, size / 2); c.lineTo(left + size - 8, size / 2);
      c.stroke();
      c.fillStyle = "#3fb0ff";
      c.beginPath();
      c.arc(left + size / 2 + x * r, size / 2 - y * r, 9, 0, 2 * Math.PI);
      c.fill();
    });
  }

  drawHorizon({ att: [roll, pitch] }) {
    const c = this.horizon;
    const r = c.canvas.width / 2;
    c.save();
    c.clearRect(0, 0, 2 * r, 2 * r);
    c.beginPath();
    c.arc(r, r, r - 2, 0, 2 * Math.PI);
    c.clip();
    c.translate(r, r);
    c.rotate(-roll);
    const drop = pitch / (Math.PI / 2) * r * 1.6;
    c.fillStyle = "#3f8fc4";
    c.fillRect(-2 * r, -4 * r, 4 * r, 4 * r + drop);
    c.fillStyle = "#8a6a3c";
    c.fillRect(-2 * r, drop, 4 * r, 4 * r);
    c.fillStyle = "#fff";
    c.fillRect(-2 * r, drop - 1.5, 4 * r, 3);
    c.restore();
    c.strokeStyle = "#ffd34d";
    c.lineWidth = 5;
    c.beginPath();
    c.moveTo(r - 44, r); c.lineTo(r - 16, r);
    c.moveTo(r + 16, r); c.lineTo(r + 44, r);
    c.moveTo(r, r - 3); c.lineTo(r, r + 3);
    c.stroke();
  }
}
