// The GPS panel: the sky over the field with its satellites, how strong the heli's receiver hears
// each, and how good its position is (heli/gnss.py). Asked for only while the panel is open.

const $ = (id) => document.getElementById(id);
const NS = "http://www.w3.org/2000/svg";
const LETTER = { GPS: "G", GAL: "E", BDS: "C", GLO: "R" };      // as usual in satellite lists
const NAME = { GPS: "GPS", GAL: "Galileo", BDS: "BeiDou", GLO: "GLONASS" };
const STATE = { used: "used for the position", locked: "received, not used", seen: "not received" };
const R = 128;                       // of the horizon in the sky plot

const shape = (name, attributes, text) => {
  const node = document.createElementNS(NS, name);
  for (const [key, value] of Object.entries(attributes)) node.setAttribute(key, value);
  if (text !== undefined) node.textContent = text;
  return node;
};

const satellites = (data) => data.sats.map(([system, number, elevation, azimuth, cn0, state, blocked, echo]) => (
  { name: LETTER[system] + String(number).padStart(2, "0"), system, number, elevation, azimuth, cn0, state, blocked, echo }));

export class GpsPanel {
  constructor() {
    this.timer = null;
    this.picked = null;              // the satellite whose details are shown
    this.sky = $("gps-sky");
    this.bars = $("gps-bars");
    for (const svg of [this.sky, this.bars]) {
      for (const event of ["pointerover", "click"]) {
        svg.addEventListener(event, ({ target }) => {
          const name = target.closest("[data-sat]")?.dataset.sat;
          if (!name) return;
          this.picked = name;
          this.draw();
        });
      }
    }
    for (const [id, step] of [["gps-previous", -1], ["gps-next", 1]]) $(id).addEventListener("click", () => this.pick(step));
  }

  // The next satellite in the order of the bars, those that are not received last
  pick(step) {
    const sats = this.data ? satellites(this.data) : [];
    if (!sats.length) return;
    sats.sort((a, b) => (a.state === "seen") - (b.state === "seen"));
    const now = sats.findIndex(({ name }) => name === this.picked);
    this.picked = sats[now < 0 ? (step > 0 ? 0 : sats.length - 1) : (now + step + sats.length) % sats.length].name;
    this.draw();
  }

  open() {
    this.close();
    const ask = async () => {
      try {
        this.data = await (await fetch("sky")).json();
      } catch {
        this.data = null;
      }
      this.draw();
    };
    ask();
    this.timer = setInterval(ask, 300);
  }

  close() {
    clearInterval(this.timer);
  }

  draw() {
    const d = this.data;
    $("gps-wait").hidden = Boolean(d);
    $("gps-view").hidden = !d;
    if (!d) return;
    const sats = satellites(d);
    const received = sats.filter(({ state }) => state !== "seen").length;
    const mean = sats.reduce((sum, { cn0 }) => sum + cn0, 0) / Math.max(1, received);
    const put = (id, text) => { $(id).textContent = text; };
    put("gps-fix", d.fixed ? "3D fix" : received ? "No fix yet" : "No signal");
    $("gps-fix").dataset.state = d.fixed ? "ok" : "wait";
    put("gps-used", `${d.used} used, ${received} received of ${sats.length}`);
    put("gps-dop", d.fixed ? `${d.pdop.toFixed(1)}  (horizontal ${d.hdop.toFixed(1)}, vertical ${d.vdop.toFixed(1)})` : "–");
    put("gps-accuracy", d.fixed ? `±${d.accuracy[0].toFixed(1)} m, height ±${d.accuracy[1].toFixed(1)} m` : "–");
    put("gps-error", d.error ? `${d.error[0].toFixed(1)} m off, height ${d.error[1] < 0 ? "−" : "+"}${Math.abs(d.error[1]).toFixed(1)} m` : "–");
    put("gps-signal", received ? `${mean.toFixed(0)} dB-Hz on average` : "–");
    put("gps-time", `${d.utc} UTC`);
    this.drawSky(sats, d.mask);
    this.drawBars(sats.filter(({ state }) => state !== "seen"));
    const sat = sats.find(({ name }) => name === this.picked);
    put("gps-sat", sat ? `${NAME[sat.system]} ${sat.number}: ${STATE[sat.state]}${sat.cn0 ? `, ${sat.cn0.toFixed(0)} dB-Hz` : ""}, `
      + `${sat.elevation.toFixed(0)}° high, ground reflection ${sat.echo} dB`
      + (sat.blocked >= 1 ? `, ${sat.blocked.toFixed(0)} dB lost behind trees or the hut` : "")
      : "Point at a satellite for its details, or step through them.");
  }

  drawSky(sats, mask) {
    const at = (elevation, azimuth) => {
      const r = R * (1 - elevation / 90);
      const a = azimuth * Math.PI / 180;
      return [r * Math.sin(a), -r * Math.cos(a)];
    };
    const nodes = [0, 30, 60].map((e) => shape("circle", { r: R * (1 - e / 90), class: "ring" }));
    nodes.push(shape("circle", { r: R * (1 - mask / 90), class: "ring mask" }));
    nodes.push(shape("path", { d: `M0 ${-R}V${R}M${-R} 0H${R}`, class: "ring" }));
    for (const [text, x, y] of [["N", 0, -R - 7], ["E", R + 10, 4], ["S", 0, R + 15], ["W", -R - 10, 4]]) nodes.push(shape("text", { x, y }, text));
    // the ones in use last: on top
    const order = ["seen", "locked", "used"];
    for (const sat of [...sats].sort((a, b) => order.indexOf(a.state) - order.indexOf(b.state))) {
      const [x, y] = at(sat.elevation, sat.azimuth);
      const g = shape("g", { class: `sat ${sat.state}${sat.name === this.picked ? " picked" : ""}`, "data-sat": sat.name, transform: `translate(${x.toFixed(1)} ${y.toFixed(1)})` });
      g.append(shape("circle", { r: 10 }), shape("text", { y: 3.2 }, sat.name));
      nodes.push(g);
    }
    this.sky.replaceChildren(...nodes);
  }

  drawBars(sats) {
    const [width, height] = [560, 64];                 // 50 dB-Hz high
    const step = Math.min(24, width / Math.max(1, sats.length));
    const nodes = [20, 40].map((v) => shape("path", { d: `M0 ${height * (1 - v / 50)}H${width}`, class: "ring" }));
    nodes.push(...[20, 40].map((v) => shape("text", { x: width + 4, y: height * (1 - v / 50) + 3, class: "scale" }, v)));
    sats.forEach((sat, i) => {
      const h = Math.max(1, height * Math.min(1, sat.cn0 / 50));
      const g = shape("g", { class: `sat ${sat.state}${sat.name === this.picked ? " picked" : ""}`, "data-sat": sat.name });
      const x = i * step + 1;
      g.append(shape("rect", { x: x - 1, y: 0, width: step, height: height + 30, class: "hit" }),
        shape("rect", { x, y: height - h, width: Math.max(2, step - 2), height: h, rx: 2 }),
        shape("text", { transform: `translate(${x + step / 2 + 2} ${height + 26}) rotate(-90)`, class: "name" }, sat.name));
      nodes.push(g);
    });
    this.bars.replaceChildren(...nodes);
  }
}
