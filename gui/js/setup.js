// The controller setup: which device flies, a step-by-step setup that finds and calibrates
// its sticks, and every binding on its own with a live view.
import { KEYBOARD, NAMES, STICKS, STICK_MODES, SWITCHES, snapshot } from "./input.js";

const $ = (id) => document.getElementById(id);
const CENTRE = 0.35;             // a resting stick is closer to the middle than this
const TRAVEL = 0.4;              // an axis that moved this far each way is a stick
const SLACK = 0.02;              // of the travel: the ends are reached even on a worn stick

const ACTION = {
  roll: "all the way to the right", pitch: "all the way forward (nose down)",
  yaw: "all the way to the right", coll: "all the way up",
};
const SWITCH_STEP = {
  arm: "Flip the switch that arms the heli to ARMED",
  motor: "Flip the switch that starts the motor to ON. With three positions the middle one is throttle hold",
  hold: "Flip your throttle hold switch to HOLD (for autorotations)",
  acro: "Flip the switch for the flight mode to ACRO. The other position levels the heli by itself",
  rescue: "Flip or press the switch for the rescue",
  reset: "Flip or press what should put the heli back at the start",
};

function element(tag, props = {}, ...children) {
  const e = Object.assign(document.createElement(tag), props);
  e.append(...children);
  return e;
}

// Middle and ends of every axis that moved like a stick, from the resting values and the
// lowest and highest seen.
export function calibrationFrom(rest, low, high) {
  const found = {};
  rest.forEach((middle, i) => {
    if (Math.abs(middle) > CENTRE || middle - low[i] < TRAVEL || high[i] - middle < TRAVEL) return;
    const slack = SLACK * (high[i] - low[i]) / 2;
    found[i] = [low[i] + slack, middle, high[i] - slack].map((v) => Number(v.toFixed(4)));
  });
  return found;
}

export class ControllerSetup {
  constructor(input) {
    this.input = input;
    this.step = null;            // of the guided setup, null outside of it
    this.rows = {};
    for (const name of [...STICKS, ...SWITCHES]) this.buildRow(name);
    $("device").addEventListener("change", () => {
      input.choose($("device").value);
      $("device").blur();
    });
    $("stick-mode").addEventListener("change", () => input.setMode(Number($("stick-mode").value)));
    $("deadband").addEventListener("input", () => input.change({ deadband: Number($("deadband").value) / 100 }));
    $("guide").addEventListener("click", () => this.start());
    $("restore").addEventListener("click", () => input.restore());
    $("guide-next").addEventListener("click", () => this.next());
    $("guide-cancel").addEventListener("click", () => this.cancel());
    // a stored choice can only be shown once the page knows what is connected
    setInterval(() => { if (this.open) this.refresh(); }, 50);
  }

  get open() { return !$("controller").hidden; }

  buildRow(name) {
    const { input } = this;
    const meter = element("meter", { min: -1, max: 1, value: 0 });
    const source = element("span", { className: "source" });
    const button = (label, title, action) => {
      const b = element("button", { textContent: label, title });
      b.addEventListener("click", () => { action(); this.refresh(); b.blur(); });
      return b;
    };
    const assign = button("Assign", `Pick the control for ${NAMES[name]} by moving it`, () => {
      if (input.learning?.name === name) input.learning = null;
      else input.learn(name);
    });
    const reverse = button("Reverse", `Turn the direction of ${NAMES[name]} round`, () => input.reverse(name));
    const clear = button("Clear", `No control for ${NAMES[name]}`, () => input.bind(name, null));
    const row = element("div", { className: "binding" }, element("span", { textContent: NAMES[name] }), meter, source, assign, reverse, clear);
    $(STICKS.includes(name) ? "stick-rows" : "switch-rows").append(row);
    this.rows[name] = { meter, source, assign, reverse, clear };
  }

  // The panel was closed, from here or from elsewhere.
  closed() {
    this.cancel();
    this.input.learning = null;
  }

  // --- step by step

  start() {
    const pad = this.input.pad();
    if (!pad) return;
    this.guided = pad.id;
    this.before = structuredClone(this.input.settings);
    this.input.busy = true;
    this.steps = ["centre", "travel", ...STICKS, ...SWITCHES, "done"];
    this.show("centre");
  }

  cancel() {
    if (this.step && this.step !== "done" && this.input.device === this.guided) this.input.change(this.before);
    if (this.step) this.finish();
  }

  finish() {
    this.step = null;
    this.input.allOff();
    this.input.busy = false;
    this.input.learning = null;
  }

  next() {
    const { input, step } = this;
    const pad = input.pad();
    if (step === "centre") {
      this.rest = snapshot(pad).axes;
      this.low = [...this.rest];
      this.high = [...this.rest];
    }
    if (step === "travel") {
      const calibration = calibrationFrom(this.rest, this.low, this.high);
      this.axes = Object.keys(calibration).length;
      if (this.axes < 4) {
        $("guide-note").textContent = `Only ${this.axes} of 4 sticks moved their full way so far. Move both sticks along all edges once more.`;
        return;
      }
      input.change({ calibration });
    }
    // A switch without a control stays on the page and the keyboard.
    if (SWITCHES.includes(step)) input.bind(step, null);
    if (step === "done") return this.finish();
    this.show(this.steps[this.steps.indexOf(step) + 1]);
  }

  show(step) {
    this.step = step;
    const { input } = this;
    input.learning = null;
    let text;
    let button = "Next";
    if (step === "centre") text = "Let the sticks rest in the middle, the collective stick as well. Set all switches to off. Then press Next.";
    else if (step === "travel") text = "Move both sticks along all four edges, into every corner, a few times. Then press Next.";
    else if (step === "done") {
      text = "Done. Check below that everything moves the right way, then set all switches to off.";
      button = "Finish";
    } else {
      const stick = STICKS.includes(step);
      const place = stick ? STICK_MODES[input.mode].indexOf(step) : 0;
      text = stick ? `${NAMES[step]}: move the ${place < 2 ? "left" : "right"} stick ${ACTION[step]}, then let go.` : `${SWITCH_STEP[step]}.`;
      button = stick ? "Skip" : "Skip: I have no switch for it";
      // What was found before may move back now, and only what was calibrated is a stick.
      const taken = [...this.found];
      if (stick) this.rest.forEach((_, index) => { if (!input.settings.calibration[index]) taken.push({ kind: "axis", index }); });
      input.learn(step, taken, (found) => {
        this.found.push(found);
        this.show(this.steps[this.steps.indexOf(step) + 1]);
      });
    }
    if (step === "centre") this.found = [];
    $("guide-text").textContent = text;
    $("guide-note").textContent = "";
    $("guide-next").textContent = button;
    $("guide-count").textContent = `Step ${this.steps.indexOf(step) + 1} of ${this.steps.length}`;
  }

  // Every 50 ms while the setup runs.
  follow() {
    const { input } = this;
    const pad = input.pad();
    if (pad?.id !== this.guided) return this.cancel();
    if (this.step === "travel") {
      pad.axes.forEach((v, i) => {
        this.low[i] = Math.min(this.low[i], v);
        this.high[i] = Math.max(this.high[i], v);
      });
    }
  }

  // --- what is on the screen

  refresh() {
    const { input } = this;
    if (this.step) this.follow();
    const pad = input.pad();
    this.listDevices(pad);
    $("no-device").hidden = Boolean(input.pads.length);
    $("device-settings").hidden = !pad;
    $("guide-box").hidden = !this.step;
    $("guide").disabled = !pad || Boolean(this.step);
    $("restore").disabled = !pad || Boolean(this.step);
    $("stick-mode").value = String(input.mode);
    if (document.activeElement !== $("deadband")) $("deadband").value = String(Math.round(100 * (input.settings?.deadband ?? 0)));
    $("deadband-value").textContent = `${$("deadband").value} %`;
    for (const [name, row] of Object.entries(this.rows)) {
      const bound = Boolean(input.bindings[name]);
      const learning = input.learning?.name === name;
      row.meter.value = input.value(name);
      row.source.textContent = learning ? "move it now…" : input.describe(name);
      row.source.classList.toggle("learning", learning);
      row.assign.textContent = learning && !this.step ? "Cancel" : "Assign";
      row.assign.disabled = !pad || Boolean(this.step);
      row.reverse.disabled = !bound || input.bindings[name].kind === "toggle" || Boolean(this.step);
      row.clear.disabled = !bound || Boolean(this.step);
    }
    if (pad) this.drawRaw(pad);
  }

  listDevices(pad) {
    const { pads } = this.input;
    const key = pads.map((p) => p.id).join("|");
    if (key !== this.listed) {
      this.listed = key;
      const names = pads.map((p) => element("option", { value: p.id, textContent: p.id.replace(/\s*\(.*\)$/, "") || p.id }));
      $("device").replaceChildren(...names, element("option", { value: KEYBOARD, textContent: "Keyboard" }));
    }
    $("device").disabled = $("stick-mode").disabled = Boolean(this.step);
    if (document.activeElement !== $("device")) $("device").value = pad?.id ?? KEYBOARD;
  }

  // Everything the device sends, as it comes: tells a dead cable from a wrong assignment.
  drawRaw(pad) {
    const box = $("raw");
    const count = pad.axes.length + pad.buttons.length;
    if (box.childElementCount !== count) {
      box.replaceChildren(
        ...pad.axes.map((_, i) => element("meter", { min: -1, max: 1, title: `Axis ${i + 1}` })),
        ...pad.buttons.map((_, i) => element("span", { textContent: i + 1, title: `Button ${i + 1}` })));
    }
    pad.axes.forEach((v, i) => { box.children[i].value = v; });
    pad.buttons.forEach((b, i) => box.children[pad.axes.length + i].classList.toggle("on", b.pressed));
  }
}
