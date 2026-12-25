// The pilot's sticks and switches: a radio or gamepad on USB, the keyboard, and the buttons
// on the page. Read here and sent to the simulator over a WebSocket, about 100 times a second.
//
// Sticks are -1..1: roll + right, pitch + forward (nose down), yaw + nose right,
// collective + up. Every stick and switch can be bound to any axis or button of the radio;
// the binding is kept in this browser, per device.

const SEND_MS = 10;
const REPLACED = 4000;           // the server's close code: another page has the sticks
const STICKS = ["roll", "pitch", "yaw", "coll"];
const SWITCHES = ["arm", "motor", "acro", "rescue"];
const NAMES = {
  roll: "Roll", pitch: "Pitch", yaw: "Yaw", coll: "Collective",
  arm: "Arm", motor: "Motor", acro: "Acro mode", rescue: "Rescue",
};
const ASK = {
  roll: "Move the roll stick to the right", pitch: "Move the pitch stick forward (nose down)",
  yaw: "Move the yaw stick to the right", coll: "Move the collective stick up",
  arm: "Flip the arm switch to armed", motor: "Flip the motor switch to on",
  acro: "Flip the mode switch to acro", rescue: "Flip the rescue switch to on",
};

// kind: axis (sign: which way is positive), button (level: on while pressed, as a radio's
// switches arrive) or toggle (a gamepad's push buttons).
const STANDARD = {               // the browser's "standard" gamepad, mode 2
  roll: { kind: "axis", index: 2, sign: 1 }, pitch: { kind: "axis", index: 3, sign: -1 },
  yaw: { kind: "axis", index: 0, sign: 1 }, coll: { kind: "axis", index: 1, sign: -1 },
  arm: { kind: "toggle", index: 9 }, motor: { kind: "toggle", index: 3 },
  acro: { kind: "toggle", index: 2 }, rescue: { kind: "button", index: 5 },
};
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
const DEADBAND = 0.02;

const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
const deadband = (v) => (Math.abs(v) < DEADBAND ? 0 : v);

export function readBinding(binding, pad) {
  if (binding.kind === "axis") return clamp((pad.axes[binding.index] ?? 0) * binding.sign, -1, 1);
  return pad.buttons[binding.index]?.pressed ? 1 : -1;
}

// A three-position switch for the motor: off, hold (autorotation), on.
export const motorPosition = (v) => (v > 0.33 ? 2 : v > -0.33 ? 1 : 0);

// Which control moved since `rest`, and which way; null while nothing did.
export function movedControl(rest, pad, wantStick) {
  let best = null;
  pad.axes.forEach((v, index) => {
    const change = v - (rest.axes[index] ?? 0);
    if (Math.abs(change) > 0.6 && (!best || Math.abs(change) > Math.abs(best.change))) {
      best = { change, binding: { kind: "axis", index, sign: Math.sign(change) } };
    }
  });
  if (best) return best.binding;
  if (wantStick) return null;
  const index = pad.buttons.findIndex((b, i) => b.pressed !== (rest.buttons[i] ?? false));
  if (index < 0) return null;
  return { kind: pad.mapping === "standard" ? "toggle" : "button", index };
}

export const snapshot = (pad) => ({ axes: [...pad.axes], buttons: pad.buttons.map((b) => b.pressed) });

export class Input {
  constructor() {
    this.sticks = { roll: 0, pitch: 0, yaw: 0, coll: COLL_REST };
    this.switches = { arm: 0, motor: 0, acro: 0, rescue: 0 };
    this.keys = new Set();
    this.keySticks = { roll: 0, pitch: 0, yaw: 0, coll: COLL_REST };
    this.device = null;           // id of the gamepad in use
    this.previous = null;         // its state one tick ago, for the toggles
    this.bindings = {};
    this.learning = null;
    this.replaced = false;
    this.last = performance.now();
    this.onDevice = () => {};
    window.addEventListener("blur", () => this.keys.clear());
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

  // --- switches on the page and on the keyboard

  toggle(name) {
    if (this.bindings[name] && this.bindings[name].kind !== "toggle") return false;   // the radio's switch decides
    this.switches[name] = this.switches[name] ? 0 : (name === "motor" ? 2 : 1);
    return true;
  }

  hold() {
    if (this.bindings.motor && this.bindings.motor.kind !== "toggle") return false;
    this.switches.motor = this.switches.motor === 1 ? 2 : 1;
    return true;
  }

  setSwitch(name, on) {
    if (!this.bindings[name]) this.switches[name] = on ? 1 : 0;
  }

  // After a crash or a reset: what a pilot does before walking to the heli.
  allOff() {
    for (const name of ["arm", "motor", "rescue"]) this.switches[name] = 0;
    this.keySticks.coll = COLL_REST;
  }

  // --- radio or gamepad

  pad() {
    const pads = [...navigator.getGamepads()].filter((p) => p?.connected && p.axes.length >= 2);
    return pads.find((p) => p.id === this.device) ?? pads[0] ?? null;
  }

  useDevice(pad) {
    this.device = pad?.id ?? null;
    this.previous = pad ? snapshot(pad) : null;
    this.learning = null;
    if (!pad) {
      this.bindings = {};
      this.allOff();              // the radio is gone: nothing stays on behind the pilot's back
    } else {
      let stored = null;
      try { stored = JSON.parse(localStorage.getItem(`rf-sim:${pad.id}`)); } catch { /* not ours */ }
      this.bindings = stored ?? structuredClone(pad.mapping === "standard" ? STANDARD : RADIO);
    }
    this.onDevice(pad);
  }

  learn(name) {
    const pad = this.pad();
    this.learning = pad && this.learning?.name !== name ? { name, rest: snapshot(pad) } : null;
  }

  bind(name, binding) {
    this.bindings[name] = binding;
    try { localStorage.setItem(`rf-sim:${this.device}`, JSON.stringify(this.bindings)); } catch { /* private mode */ }
  }

  readPad(pad) {
    if (this.learning) {
      const { name, rest } = this.learning;
      const found = movedControl(rest, pad, STICKS.includes(name));
      if (found) {
        this.learning = null;
        this.bind(name, found);
        this.onDevice(pad);
      }
    }
    for (const stick of STICKS) {
      const b = this.bindings[stick];
      if (b) this.sticks[stick] = stick === "coll" ? readBinding(b, pad) : deadband(readBinding(b, pad));
    }
    for (const name of SWITCHES) {
      const b = this.bindings[name];
      if (!b) continue;
      if (b.kind === "toggle") {
        if (pad.buttons[b.index]?.pressed && !this.previous.buttons[b.index]) this.toggle(name);
      } else {
        const v = readBinding(b, pad);
        this.switches[name] = name === "motor" ? motorPosition(v) : Number(v > 0.33);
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
    // While a control is being bound the sticks move for the binding, not for the heli.
    const sticks = this.learning ? { ...this.sticks, roll: 0, pitch: 0, yaw: 0 } : this.sticks;
    if (this.socket?.readyState === WebSocket.OPEN && this.socket.bufferedAmount < 1024) {
      this.socket.send(JSON.stringify({
        axes: STICKS.map((n) => Number(sticks[n].toFixed(4))), sw: SWITCHES.map((n) => this.switches[n]),
      }));
    }
  }

  describe(name) {
    const b = this.bindings[name];
    if (!b) return "page / keyboard";
    return b.kind === "axis" ? `axis ${b.index + 1}${b.sign < 0 ? ", reversed" : ""}` : `button ${b.index + 1}`;
  }
}

export { STICKS, SWITCHES, NAMES, ASK };
