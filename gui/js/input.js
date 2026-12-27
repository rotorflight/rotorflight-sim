// The pilot's sticks and switches: a radio or gamepad on USB, the keyboard, and the buttons
// on the page. Read here and sent to the simulator over a WebSocket, about 100 times a second.
//
// Sticks are -1..1: roll + right, pitch + forward (nose down), yaw + nose right,
// collective + up. Every stick and switch can be bound to any axis or button of the
// controller. Bindings, calibration, stick mode and deadband are kept in this browser, per
// device; setup.js is the panel that changes them.

const SEND_MS = 10;
const REPLACED = 4000;           // the server's close code: another page has the sticks
export const KEYBOARD = "keyboard";
export const RADIO_LINK = "Radio link";
const FULL_THROW_US = 512;       // of a radio's channel at 100 %, either side of 1500
export const STICKS = ["roll", "pitch", "yaw", "coll"];
export const SWITCHES = ["arm", "motor", "hold", "acro", "rescue", "reset"];
const SENT = ["arm", "motor", "acro", "rescue", "auto"];
const MOMENTARY = ["rescue", "reset"];      // on while a gamepad's button is held; the others are toggled
const UNASSIGNED = { arm: 0, motor: 0, acro: 1, rescue: 0 };   // acro is how helis are flown
export const NAMES = {
  roll: "Roll", pitch: "Pitch", yaw: "Yaw", coll: "Collective",
  arm: "Arm", motor: "Motor", hold: "Throttle hold", acro: "Acro mode", rescue: "Rescue", reset: "Reset",
};

// Which stick does what: [left sideways, left up, right sideways, right up]
export const STICK_MODES = {
  1: ["yaw", "pitch", "roll", "coll"], 2: ["yaw", "coll", "roll", "pitch"],
  3: ["roll", "pitch", "yaw", "coll"], 4: ["roll", "coll", "yaw", "pitch"],
};

// kind: axis (sign: which way is positive), button (level: on while pressed, as a radio's
// switches arrive) or toggle (a gamepad's push buttons).
function gamepadBindings(mode) {               // the browser's "standard" gamepad: up is negative
  const sticks = STICK_MODES[mode].map((name, index) => [name, { kind: "axis", index, sign: index % 2 ? -1 : 1 }]);
  return {
    ...Object.fromEntries(sticks),
    arm: { kind: "toggle", index: 9 }, motor: { kind: "toggle", index: 3 }, hold: { kind: "toggle", index: 1 },
    acro: { kind: "toggle", index: 2 }, rescue: { kind: "button", index: 5 }, reset: { kind: "button", index: 8 },
  };
}
const RADIO = {                  // a radio with AETR channel order; its switches need binding
  roll: { kind: "axis", index: 0, sign: 1 }, pitch: { kind: "axis", index: 1, sign: 1 },
  coll: { kind: "axis", index: 2, sign: 1 }, yaw: { kind: "axis", index: 3, sign: 1 },
};
const KEYS = {
  arrowleft: ["roll", -1], arrowright: ["roll", 1], arrowup: ["pitch", 1], arrowdown: ["pitch", -1],
  a: ["yaw", -1], d: ["yaw", 1], w: ["coll", 1], s: ["coll", -1],
};
const KEY_THROW = { roll: 0.3, pitch: 0.3, yaw: 0.4 };   // of full stick
const KEY_RATE = 4;                                      // per second, out and back
const KEY_COLL_RATE = 0.45;                              // per second; the collective stays put
const COLL_REST = -0.3;                                  // low pitch on the ground

const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
const isStandard = (pad) => pad.mapping === "standard";

// Out of the deadband the stick starts from zero instead of jumping.
export function deadband(v, band) {
  return Math.abs(v) <= band ? 0 : Math.sign(v) * (Math.abs(v) - band) / (1 - band);
}

// A raw axis value over its calibrated travel: ends at -1 and 1, 0 where the stick rests.
export function calibrated(v, range) {
  if (!range) return clamp(v, -1, 1);
  const [low, middle, high] = range;
  return clamp(v < middle ? (v - middle) / (middle - low) : (v - middle) / (high - middle), -1, 1);
}

// -1..1 from a binding. Calibration is for sticks: a switch keeps its positions.
export function readBinding(binding, pad, calibration = {}) {
  if (binding.kind === "axis") return calibrated(pad.axes[binding.index] ?? 0, calibration[binding.index]) * binding.sign;
  return (pad.buttons[binding.index]?.pressed ? 1 : -1) * (binding.sign ?? 1);
}

// A three-position switch for the motor: off, hold (autorotation), on.
export const motorPosition = (v) => (v > 0.33 ? 2 : v > -0.33 ? 1 : 0);

// Which control moved since `rest`, and which way; null while nothing did. `taken`: bindings
// of controls that can't be it.
export function movedControl(rest, pad, wantStick, taken = []) {
  const free = (axis, index) => !taken.some((b) => (b.kind === "axis") === axis && b.index === index);
  let best = null;
  pad.axes.forEach((v, index) => {
    const change = v - (rest.axes[index] ?? 0);
    if (!free(true, index)) return;
    if (Math.abs(change) > 0.5 && (!best || Math.abs(change) > Math.abs(best.change))) {
      best = { change, binding: { kind: "axis", index, sign: Math.sign(change) } };
    }
  });
  if (best) return best.binding;
  if (wantStick) return null;
  const index = pad.buttons.findIndex((b, i) => free(false, i) && b.pressed !== (rest.buttons[i] ?? false));
  if (index < 0) return null;
  return isStandard(pad) ? { kind: "toggle", index } : { kind: "button", index, sign: pad.buttons[index].pressed ? 1 : -1 };
}

export const snapshot = (pad) => ({ axes: [...pad.axes], buttons: pad.buttons.map((b) => b.pressed) });

// What is stored for a device, or its defaults. Before there was a calibration only the
// bindings were stored, on their own.
export function settingsFrom(stored, pad) {
  const standard = isStandard(pad);
  const defaults = { bindings: standard ? gamepadBindings(2) : structuredClone(RADIO), calibration: {}, mode: 2, deadband: standard ? 0.08 : 0.02 };
  if (!stored || typeof stored !== "object") return defaults;
  return stored.bindings ? { ...defaults, ...stored } : { ...defaults, bindings: stored };
}

const load = (key) => {
  try { return JSON.parse(localStorage.getItem(`rf-sim:${key}`)); } catch { return null; }   // not ours
};
const store = (key, value) => {
  try { localStorage.setItem(`rf-sim:${key}`, JSON.stringify(value)); } catch { /* private mode */ }
};

export class Input {
  constructor() {
    this.sticks = { roll: 0, pitch: 0, yaw: 0, coll: COLL_REST };
    this.switches = { ...UNASSIGNED, auto: load("auto-arm") ? 1 : 0 };
    this.keys = new Set();
    this.keySticks = { ...this.sticks };
    this.keyMode = load("keyboard-mode") ?? 2;
    this.chosen = load("device");  // id picked in the setup, KEYBOARD, or null: the first one found
    this.device = null;            // id of the controller in use
    this.hadDevice = false;        // there was one since the page opened
    this.settings = null;          // its bindings, calibration, stick mode and deadband
    this.previous = null;          // its state one tick ago, for the toggles
    this.learning = null;          // { name, rest, taken, done }
    this.busy = false;             // the setup has the sticks: nothing is sent
    this.offFirst = new Set();     // switches that were just assigned: they count once they were off
    this.linkPad = null;           // the channels of a radio link (radio.js), as a controller
    this.linkStale = false;        // no new ones come: the connection to the simulator broke
    this.radioLost = false;        // its radio is off: nobody is at the sticks
    this.replaced = false;
    this.last = performance.now();
    this.onDevice = () => {};
    this.onReset = () => {};
    window.addEventListener("blur", () => {      // the keys' release goes to another window
      this.keys.clear();
      this.setSwitch("rescue", false);
    });
    setInterval(() => this.tick(), SEND_MS);
  }

  open() {
    this.replaced = false;
    const socket = new WebSocket(`ws://${location.host}/rc`);
    socket.onclose = (event) => {
      this.socket = null;
      if (event.code === REPLACED) this.replaced = true;
      else setTimeout(() => this.open(), 1000);
    };
    socket.onopen = () => { this.socket = socket; };
  }

  get bindings() { return this.settings?.bindings ?? {}; }
  get mode() { return this.settings?.mode ?? this.keyMode; }

  // --- keyboard; true if the key is a stick

  key(name, down) {
    if (!(name in KEYS)) return false;
    if (down) this.keys.add(name);
    else this.keys.delete(name);
    return true;
  }

  moveKeySticks(dt) {
    const target = { roll: 0, pitch: 0, yaw: 0 };
    let lift = 0;
    for (const key of this.keys) {
      const [stick, sign] = KEYS[key];
      if (stick === "coll") lift += sign;
      else target[stick] += sign * KEY_THROW[stick];
    }
    for (const [stick, to] of Object.entries(target)) {
      const v = this.keySticks[stick];
      this.keySticks[stick] = v + clamp(to - v, -KEY_RATE * dt, KEY_RATE * dt);
    }
    this.keySticks.coll = clamp(this.keySticks.coll + lift * KEY_COLL_RATE * dt, -1, 1);
  }

  // --- switches on the page, on the keyboard and a gamepad's push buttons

  // True if a switch of the radio decides: the page can't flip that one.
  onRadio(name) {
    return Boolean(this.bindings[name]) && this.bindings[name].kind !== "toggle";
  }

  // The radio's arm switch is on and doesn't count yet.
  get armOffFirst() {
    return this.onRadio("arm") && this.offFirst.has("arm");
  }

  toggle(name) {
    if (this.onRadio(name)) return false;
    this.switches[name] = this.switches[name] ? 0 : (name === "motor" ? 2 : 1);
    return true;
  }

  hold() {
    if (this.onRadio("motor") || this.onRadio("hold")) return false;
    this.switches.motor = this.switches.motor === 1 ? 2 : 1;
    return true;
  }

  setSwitch(name, on) {
    if (!this.bindings[name]) this.switches[name] = on ? 1 : 0;
  }

  // Arms and starts the motor again after a crash or a reset (fly.py does it).
  toggleAuto() {
    this.toggle("auto");
    store("auto-arm", this.switches.auto);
  }

  // Auto-arm after a crash or a reset: the switches stay on. After a crash the motor comes back
  // from throttle hold too. A radio's switches are where the pilot has them.
  flyAgain(crashed) {
    const { arm, motor } = this.switches;
    if (!arm) return this.allOff();
    this.keySticks.coll = COLL_REST;
    if ((motor || crashed) && !this.onRadio("motor") && !this.onRadio("hold")) this.switches.motor = 2;
  }

  // After a crash or a reset: what a pilot does before walking to the heli.
  allOff() {
    for (const name of ["arm", "motor", "rescue"]) this.switches[name] = 0;
    this.keySticks.coll = COLL_REST;
  }

  // --- controllers

  get pads() {
    return [...navigator.getGamepads(), this.linkPad].filter((p) => p?.connected && p.axes.length >= 2);
  }

  // Channels in microseconds; null: the link is gone.
  setChannels(channels) {
    if (!channels) return void (this.linkPad = null);
    this.linkStale = false;
    const axes = channels.map((us) => clamp((us - 1500) / FULL_THROW_US, -1, 1));
    this.linkPad = { id: RADIO_LINK, connected: true, mapping: "", axes, buttons: [] };
  }

  // The sticks are on a radio link that brings nothing new: what it said last must not fly on.
  get radioSilent() {
    return this.radioLost || (this.linkStale && this.device === RADIO_LINK);
  }

  pad() {
    if (this.chosen === KEYBOARD) return null;
    const { pads } = this;
    return pads.find((p) => p.id === this.chosen) ?? pads.find((p) => p.id === this.device) ?? pads[0] ?? null;
  }

  choose(id) {
    this.chosen = id;
    store("device", id);
  }

  // Another controller, or none: nothing stays on behind the pilot's back. The switches of one
  // that takes over count once they were off.
  useDevice(pad) {
    this.allOff();
    this.offFirst = new Set(this.hadDevice ? ["arm", "motor"] : []);
    this.hadDevice ||= Boolean(pad);
    this.device = pad?.id ?? null;
    this.previous = pad ? snapshot(pad) : null;
    this.learning = null;
    this.settings = pad ? settingsFrom(load(pad.id), pad) : null;
    this.onDevice(pad);
  }

  // --- setup

  change(settings) {
    Object.assign(this.settings, settings);
    store(this.device, this.settings);
  }

  restore() {
    const pad = this.pad();
    if (pad) this.change(settingsFrom(null, pad));
  }

  // The next control that moves becomes `name`; done(found) follows. `taken`: bindings of
  // controls that can't be it.
  learn(name, taken = [], done = () => {}) {
    const pad = this.pad();
    this.learning = pad ? { name, rest: snapshot(pad), taken, done } : null;
  }

  bind(name, binding) {
    const bindings = { ...this.bindings };
    if (binding) bindings[name] = binding;
    else delete bindings[name];
    if (!binding && name in UNASSIGNED) this.switches[name] = UNASSIGNED[name];
    this.change({ bindings });
  }

  reverse(name) {
    const b = this.bindings[name];
    if (b && b.kind !== "toggle") this.bind(name, { ...b, sign: -(b.sign ?? 1) });
  }

  // A gamepad's sticks follow the mode; a radio sorts its channels itself, there the mode
  // only says how the sticks are drawn and named.
  setMode(mode) {
    if (!this.settings) {
      this.keyMode = mode;
      store("keyboard-mode", mode);
      return;
    }
    const pad = this.pad();
    if (!pad || !isStandard(pad)) return this.change({ mode });
    const next = gamepadBindings(mode);
    this.change({ mode, bindings: { ...this.bindings, ...Object.fromEntries(STICKS.map((n) => [n, next[n]])) } });
  }

  readPad(pad) {
    if (this.learning) {
      const { name, rest, taken, done } = this.learning;
      const found = movedControl(rest, pad, STICKS.includes(name), taken);
      if (found) {
        this.learning = null;
        this.previous = snapshot(pad);
        if (MOMENTARY.includes(name) && found.kind === "toggle") found.kind = "button";
        if (name !== "acro") this.offFirst.add(name);     // a mode, nothing that starts
        this.bind(name, found);
        done(found);
      }
    }
    const { bindings, calibration, deadband: band } = this.settings;
    for (const stick of STICKS) {
      const b = bindings[stick];
      const v = b ? readBinding(b, pad, calibration) : (stick === "coll" ? COLL_REST : 0);
      this.sticks[stick] = stick === "coll" ? v : deadband(v, band);
    }
    const on = (name) => {
      const v = readBinding(bindings[name], pad);
      if (v < -0.33) this.offFirst.delete(name);
      return v > 0.33 && !this.offFirst.has(name);
    };
    const pressed = (name) => pad.buttons[bindings[name].index]?.pressed && !this.previous.buttons[bindings[name].index];
    for (const name of SWITCHES) {
      const b = bindings[name];
      if (!b) continue;
      if (name === "reset") {
        const now = on(name);
        if (now && this.resetWas === false && !this.busy) this.onReset();
        this.resetWas = now;
      } else if (b.kind === "toggle") {
        if (pressed(name)) {
          if (name === "hold") this.hold();
          else this.toggle(name);
        }
      } else if (name === "motor") {
        on(name);
        this.switches.motor = this.offFirst.has(name) ? 0 : motorPosition(readBinding(b, pad));
      } else if (name === "hold") {
        if (on(name)) this.switches.motor = Math.min(1, this.switches.motor);
        else if (!this.onRadio("motor") && this.switches.motor === 1) this.switches.motor = 2;
      } else {
        this.switches[name] = Number(on(name));
      }
    }
    this.previous = snapshot(pad);
  }

  tick() {
    const now = performance.now();
    const dt = Math.min(0.1, (now - this.last) / 1000);
    this.last = now;
    const pad = this.pad();
    if ((pad?.id ?? null) !== this.device) this.useDevice(pad);
    this.moveKeySticks(dt);
    if (pad) this.readPad(pad);
    else Object.assign(this.sticks, this.keySticks);
    // While a control is being set up the sticks move for that and not for the heli. In the
    // air the simulator then stops the clock, as whenever nobody is at the sticks: behind another
    // tab or window too, whether the browser slows this timer down there or not.
    if (document.hidden || this.busy || this.learning || this.radioSilent) return;
    if (this.socket?.readyState === WebSocket.OPEN && this.socket.bufferedAmount < 1024) {
      this.socket.send(JSON.stringify({
        axes: STICKS.map((n) => Number(this.sticks[n].toFixed(4))), sw: SENT.map((n) => this.switches[n]),
      }));
    }
  }

  // Where a stick or switch comes from, and its value for the display.
  describe(name) {
    const b = this.bindings[name];
    if (!b) return this.device ? (STICKS.includes(name) ? "not assigned" : "page and keyboard") : "keyboard";
    return `${b.kind === "axis" ? "axis" : "button"} ${b.index + 1}${b.sign < 0 ? ", reversed" : ""}`;
  }

  value(name) {
    if (STICKS.includes(name)) return this.sticks[name];
    if (name === "motor") return this.switches.motor - 1;
    if (name === "hold") return this.switches.motor === 1 ? 1 : -1;
    if (name === "reset") return this.resetWas ? 1 : -1;
    return 2 * this.switches[name] - 1;
  }
}
