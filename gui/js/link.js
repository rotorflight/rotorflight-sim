// The connection to the simulator: states in over Server-Sent Events, commands out. The
// sticks have their own connection (input.js).
//
// The simulator sends 125 states a second, the screen draws at its own rate.
// Drawing "the newest state" would beat between the two, so states are kept with
// their simulation time and drawn slightly in the past, interpolated between two.

const DELAY_S = 0.012;       // one and a half states
const HISTORY_S = 0.5;
const CLOCK_WINDOW_S = 2;    // how long an early arrival defines the clock

const lerp = (a, b, k) => a + (b - a) * k;
const lerpAll = (a, b, k) => a.map((v, i) => lerp(v, b[i], k));

export class StateBuffer {
  constructor() {
    this.clear();
  }

  clear() {
    this.states = [];
    this.arrivals = [];
  }

  // `now` in seconds on any steady clock.
  push(state, now) {
    const last = this.states.at(-1);
    // Paused: the same instant again, with news about the firmware or the switches.
    if (last && state.t === last.t && state.resets === last.resets) {
      this.states[this.states.length - 1] = state;
      this.arrivals = [{ now, offset: now - state.t }];
      return;
    }
    // A reset jumps to the start point: never interpolate across it.
    if (last && (state.resets !== last.resets || state.t < last.t)) this.clear();
    this.states.push(state);
    while (this.states[0].t < state.t - HISTORY_S) this.states.shift();
    // The least delayed message of the last seconds sets the clock offset, so
    // network and scheduling hiccups don't move the aircraft.
    this.arrivals.push({ now, offset: now - state.t });
    while (this.arrivals[0].now < now - CLOCK_WINDOW_S) this.arrivals.shift();
  }

  get latest() {
    return this.states.at(-1);
  }

  sample(now) {
    const s = this.states;
    if (!s.length) return null;
    const offset = this.arrivals.reduce((m, a) => Math.min(m, a.offset), Infinity);
    const t = now - offset - DELAY_S;
    let i = s.length - 1;
    while (i > 0 && s[i].t > t) i--;
    const a = s[i];
    const b = s[i + 1];
    if (!b || t <= a.t) return a;
    const k = (t - a.t) / (b.t - a.t);
    return {
      ...b,
      t,
      pos: lerpAll(a.pos, b.pos, k),
      vel: lerpAll(a.vel, b.vel, k),
      // Interpolated as rotations by the caller.
      qFrom: a.q,
      qTo: b.q,
      mix: k,
    };
  }
}

export class SimLink {
  constructor() {
    this.buffer = new StateBuffer();
    this.connected = false;
    this.lastArrival = -Infinity;
  }

  async loadConfig() {
    const reply = await fetch("/config");
    if (!reply.ok) throw new Error(`The simulator answered ${reply.status}`);
    return reply.json();
  }

  open() {
    const source = new EventSource("/stream");
    source.onopen = () => { this.connected = true; };
    source.onerror = () => { this.connected = false; };   // it reconnects by itself
    source.onmessage = (event) => {
      this.lastArrival = performance.now() / 1000;
      this.buffer.push(JSON.parse(event.data), this.lastArrival);
    };
  }

  get live() {
    return this.connected && performance.now() / 1000 - this.lastArrival < 1;
  }

  async send(cmd, value) {
    try {
      const reply = await fetch("/cmd", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ cmd, value }),
      });
      return reply.ok;
    } catch {
      return false;
    }
  }
}
