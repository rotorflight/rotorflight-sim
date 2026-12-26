// Runs ahead of the Rotorflight Configurator's web build (heli/web_configurator.py) and puts
// the simulated flight controller in the place of the browser's serial ports: one port, which
// comes and goes with the flight controller, as a board on USB does when it reboots.
"use strict";
(() => {
  class SimulatorPort extends EventTarget {
    readable = null;
    writable = null;
    #socket = null;

    getInfo() {
      return { usbVendorId: 1155, usbProductId: 22336 };      // a board's STM32 USB port
    }

    async open() {
      if (this.#socket) throw new DOMException("The port is already open.", "InvalidStateError");
      const socket = new WebSocket(`ws://${location.host}/serial`);
      socket.binaryType = "arraybuffer";
      await new Promise((opened, failed) => {
        socket.onopen = opened;
        socket.onclose = () => failed(new DOMException("Failed to open serial port.", "NetworkError"));
      });
      this.#socket = socket;
      let ended = false;
      this.readable = new ReadableStream({
        start(controller) {
          socket.onmessage = (event) => { if (!ended) controller.enqueue(new Uint8Array(event.data)); };
          socket.onclose = () => {
            if (!ended) controller.error(new DOMException("The device has been lost.", "NetworkError"));
            ended = true;
          };
        },
        cancel() { ended = true; },
      });
      this.writable = new WritableStream({
        write(chunk) {
          if (socket.readyState !== WebSocket.OPEN) throw new DOMException("The device has been lost.", "NetworkError");
          socket.send(chunk);
        },
      });
    }

    async close() {
      this.#socket?.close();
      this.#socket = this.readable = this.writable = null;
    }
  }

  const port = new SimulatorPort();
  // The Configurator connects by itself to a board that appears after it has started, so the
  // first look finds none.
  let looked = false;
  const serial = Object.assign(new EventTarget(), {
    async getPorts() {
      if (!looked) {
        looked = true;
        return [];
      }
      try {
        return await (await fetch("/ready")).json() ? [port] : [];
      } catch {
        return [];                          // the simulator has ended
      }
    },
    requestPort: async () => port,
  });
  Object.defineProperty(navigator, "serial", { value: serial, configurable: true });
  // Its offline copy would outlive the simulator: heli/web_configurator.py keeps one instead.
  delete Navigator.prototype.serviceWorker;
})();
