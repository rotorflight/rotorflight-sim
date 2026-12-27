// The panels over the field: one is open at a time, Escape and its cross close it.
const $ = (id) => document.getElementById(id);

export class Panels {
  // panels: { button id: { panel, onOpen, onClose } }
  constructor(panels) {
    this.panels = panels;
    this.current = null;
    for (const [id, { panel }] of Object.entries(panels)) {
      $(panel).querySelector(".close").addEventListener("click", () => this.toggle(id));
    }
    window.addEventListener("keydown", (event) => {
      if (event.key === "Escape" && this.current) this.toggle(this.current);
    });
  }

  toggle(id) {
    const before = this.current;
    if (before) this.set(before, false);
    if (id !== before) this.set(id, true);
  }

  set(id, open) {
    const { panel, onOpen, onClose } = this.panels[id];
    this.current = open ? id : null;
    $(panel).hidden = !open;
    $(id).setAttribute("aria-expanded", String(open));
    if (open) onOpen?.();
    else onClose?.();
  }
}

// The helis to choose from, the flown one marked.
export function showHelis({ helis, heli }, onSelect) {
  const line = (className, textContent) => Object.assign(document.createElement("span"), { className, textContent });
  const cards = (wanted) => helis.filter(({ kind }) => kind === wanted).map(({ id, name, size, about }) => {
    const button = document.createElement("button");
    button.append(line("size", size || name), ...(size ? [line("name", name)] : []), line("about", about));
    button.setAttribute("aria-pressed", String(id === heli));
    button.addEventListener("click", () => onSelect(id));
    return button;
  });
  $("heli-list").replaceChildren(...cards("sport"));
  $("scale-list").replaceChildren(...cards("scale"));
}

export function showBench({ configurator, name }) {
  $("address").textContent = configurator.address;
  $("bench-heli").textContent = `the ${name}`;
  $("configurator").href = configurator.url;
}
