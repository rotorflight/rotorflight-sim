// The radio link (RADIO_LINK.md): a wireless USB dongle, or a receiver on a USB-UART adapter,
// gets the heli's telemetry for the pilot's radio. The page only holds the USB device and
// passes the bytes on; heli/radio_link.py does the rest.
const $ = (id) => document.getElementById(id);
const HID = { usagePage: 0xff53, usage: 0x01 };
const [HID_IN, HID_OUT, HID_BYTES] = [0x10, 0x11, 62];
const REPLACED = 4000;           // the server's close code: another page has the dongle
const UNSENT = 4096;             // bytes; a device that takes no more loses telemetry, not time

const stored = {
  get: (key) => { try { return localStorage.getItem(`rf-sim:${key}`); } catch { return null; } },
  set: (key, value) => { try { localStorage.setItem(`rf-sim:${key}`, value); } catch { /* private mode */ } },
};

// A HID report of the stream, and back.
export function toReports(bytes) {
  const reports = [];
  for (let i = 0; i < bytes.length; i += HID_BYTES) {
    const part = bytes.subarray(i, i + HID_BYTES);
    const report = new Uint8Array(HID_BYTES + 1);
    report[0] = part.length;
    report.set(part, 1);
    reports.push(report);
  }
  return reports;
}

export function fromReport(view) {
  const size = Math.min(view.getUint8(0), HID_BYTES, view.byteLength - 1);
  return new Uint8Array(view.buffer, view.byteOffset + 1, size);
}

// Both devices: write(bytes), close(), and onData(bytes) and onEnd() given to open().
class SerialDevice {
  constructor(port) { this.port = port; }

  async open(onData, onEnd) {
    await this.port.open({ baudRate: Number($("radio-baud").value) || 420000, bufferSize: 4096 });
    await this.port.setSignals?.({ dataTerminalReady: true }).catch(() => {});   // an adapter may have none
    this.writer = this.port.writable.getWriter();
    this.reading = this.read(onData).finally(onEnd);
  }

  async read(onData) {
    while (this.port.readable && !this.closing) {
      this.reader = this.port.readable.getReader();
      try {
        for (;;) {
          const { value, done } = await this.reader.read();
          if (done) break;
          onData(value);
        }
      } catch (error) {
        if (error.name === "NetworkError") return;         // unplugged; others are line errors
      } finally {
        this.reader.releaseLock();
      }
    }
  }

  write(bytes) { return this.writer.write(bytes); }

  async close() {
    this.closing = true;
    await this.reader?.cancel().catch(() => {});
    await this.reading;
    this.writer?.releaseLock();
    await this.port.close().catch(() => {});
  }
}

export class HidDevice {
  constructor(device) { Object.assign(this, { device, sent: Promise.resolve() }); }

  async open(onData, onEnd) {
    this.gone = (event) => { if (event.device === this.device) onEnd(); };
    navigator.hid.addEventListener("disconnect", this.gone);
    this.device.oninputreport = ({ reportId, data }) => { if (reportId === HID_IN) onData(fromReport(data)); };
    if (!this.device.opened) await this.device.open();
  }

  // One message after the other: they are one stream of bytes, cut into reports.
  write(bytes) {
    const done = this.sent.then(async () => {
      for (const report of toReports(bytes)) await this.device.sendReport(HID_OUT, report);
    });
    this.sent = done.catch(() => {});
    return done;
  }

  async close() {
    navigator.hid.removeEventListener("disconnect", this.gone);
    this.device.oninputreport = null;
    await this.device.close();
  }
}

const isDongle = (device) => device.collections.some((c) => c.usagePage === HID.usagePage && c.usage === HID.usage);

export class RadioLink {
  constructor(input, toast) {
    Object.assign(this, { input, toast, device: null, socket: null, status: null, unsent: 0 });
    for (const [kind, api] of [["serial", navigator.serial], ["hid", navigator.hid]]) {
      const button = $(`radio-${kind}`);
      button.disabled = !api;
      button.addEventListener("click", () => { button.blur(); this.ask(kind); });
      // plugged in again, or for the first time after the page opened
      api?.addEventListener("connect", () => { if (stored.get("radio") === kind && !this.device) setTimeout(() => this.again(), 300); });
    }
    $("radio-unsupported").hidden = Boolean(navigator.serial || navigator.hid);
    $("radio-off").addEventListener("click", () => { stored.set("radio", ""); this.close(); });
    for (const id of ["radio-baud", "radio-budget"]) {
      $(id).value = stored.get(id) ?? $(id).value;
      $(id).addEventListener("change", () => { stored.set(id, $(id).value); this.sendBudget(); });
    }
    this.show();
    this.again();
  }

  async ask(kind) {
    try {
      const device = kind === "serial" ? await navigator.serial.requestPort() : (await navigator.hid.requestDevice({ filters: [HID] }))[0];
      if (!device) return;
      stored.set("radio", kind);
      await this.connect(kind, device);
    } catch (error) {
      if (error.name !== "NotFoundError") this.fail(error);        // that one: nothing was chosen
    }
  }

  // The device the user chose before, without asking again. With several it is not clear which.
  async again() {
    const kind = stored.get("radio");
    const devices = kind === "serial" ? await navigator.serial?.getPorts() : kind === "hid" ? (await navigator.hid?.getDevices())?.filter(isDongle) : [];
    if (devices?.length === 1 && !this.device) this.connect(kind, devices[0]).catch((error) => this.fail(error));
  }

  fail(error) {
    this.close();
    $("radio-status").textContent = `The device could not be opened (${error.message}). Another program may be using it.`;
  }

  async connect(kind, handle) {
    await this.close();
    const device = this.device = kind === "serial" ? new SerialDevice(handle) : new HidDevice(handle);
    await device.open(
      (bytes) => { if (this.device === device && this.socket?.readyState === WebSocket.OPEN) this.socket.send(bytes.slice()); },
      () => { if (this.device === device) this.close(); });
    this.openSocket(device);
    this.show();
  }

  openSocket(device) {
    const socket = this.socket = new WebSocket(`ws://${location.host}/radio`);
    socket.binaryType = "arraybuffer";
    socket.onopen = () => this.sendBudget();
    socket.onclose = ({ code }) => {
      if (this.socket !== socket) return;
      this.input.linkStale = true;           // until channels come again
      if (code === REPLACED) this.close();
      else setTimeout(() => { if (this.device === device) this.openSocket(device); }, 1000);
    };
    socket.onmessage = ({ data }) => {
      if (typeof data !== "string") return this.write(device, new Uint8Array(data));
      const message = JSON.parse(data);
      if (message.channels) this.input.setChannels(message.channels);
      else this.update(message);
    };
  }

  async write(device, bytes) {
    if (this.unsent > UNSENT) return;
    this.unsent += bytes.length;
    try { await device.write(bytes); } catch { /* unplugged: its own event follows */ }
    this.unsent -= bytes.length;
  }

  sendBudget() {
    const budget = Math.round(Number($("radio-budget").value));
    if (this.socket?.readyState === WebSocket.OPEN && budget > 0) this.socket.send(JSON.stringify({ budget }));
  }

  update(status) {
    const before = this.status;
    this.status = status;
    this.input.radioLost = status.lost;
    if (status.lost && !before?.lost) this.toast("Radio lost");
    else if (status.linked && !before?.linked) this.toast("Radio connected");
    if (status.setup === "land" && before?.setup !== "land") this.toast("Land and disarm once: the firmware restarts to set up the telemetry");
    this.show();
  }

  async close() {
    const { device, socket } = this;
    this.device = this.socket = this.status = null;
    this.input.setChannels(null);
    this.input.radioLost = this.input.linkStale = false;
    socket?.close();
    this.show();
    await device?.close().catch(() => {});
  }

  show() {
    const s = this.status;
    $("radio-off").hidden = !this.device;
    $("radio-connect").hidden = Boolean(this.device);
    $("radio-budget-row").hidden = Boolean(s?.told);
    $("radio-status").textContent = !this.device ? "Not connected."
      : !s ? "Connecting…"
      : !s.frames ? "Connected, but nothing arrives. Is it the right device, and the right baud rate?"
      : !s.linked ? (s.lost ? "The radio is lost." : "The dongle is there. Waiting for the radio.")
      : ["Radio connected", s.quality === null ? "" : `link ${s.quality} %`,
        s.setup === "wait" ? "the firmware restarts to set up the telemetry" : s.setup === "land" ? "land and disarm to set up the telemetry"
          : !s.telemetry ? "telemetry off" : s.sent ? `telemetry on, ${s.format}, up to ${s.budget} bytes/s` : "setting up the telemetry"].filter(Boolean).join(", ") + ".";
  }
}
