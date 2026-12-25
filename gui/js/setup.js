// The radio setup: which axis or button of the USB device moves what.
import { ASK, NAMES, STICKS, SWITCHES } from "./input.js";

const $ = (id) => document.getElementById(id);

export class RadioSetup {
  constructor(input) {
    this.input = input;
    this.rows = {};
    for (const name of [...STICKS, ...SWITCHES]) {
      const row = document.createElement("div");
      row.className = "binding";
      const label = document.createElement("span");
      label.textContent = NAMES[name];
      const meter = document.createElement("meter");
      Object.assign(meter, { min: -1, max: 1, value: 0 });
      const source = document.createElement("span");
      source.className = "source";
      const button = document.createElement("button");
      button.textContent = "Bind";
      button.addEventListener("click", () => {
        input.learn(name);
        this.refresh();
      });
      row.append(label, meter, source, button);
      $("bindings").append(row);
      this.rows[name] = { meter, source, button };
    }
    $("radio-close").addEventListener("click", () => this.toggle());
    setInterval(() => { if (!$("setup").hidden) this.refresh(); }, 50);
  }

  toggle() {
    $("setup").hidden = !$("setup").hidden;
    this.input.learning = null;
    this.refresh();
  }

  // A device came, went or was bound anew.
  show(pad) {
    $("device").textContent = pad ? pad.id : "No radio or gamepad found. Connect it on USB (joystick mode) and move a stick.";
    this.refresh();
  }

  refresh() {
    const { input } = this;
    for (const [name, { meter, source, button }] of Object.entries(this.rows)) {
      const value = name in input.sticks ? input.sticks[name] : input.switches[name];
      meter.value = name in input.sticks ? value : (name === "motor" ? value - 1 : 2 * value - 1);
      source.textContent = input.describe(name);
      const learning = input.learning?.name === name;
      button.textContent = learning ? "Cancel" : "Bind";
      button.disabled = !input.device;
    }
    $("ask").textContent = input.learning ? ASK[input.learning.name] : "";
  }
}
