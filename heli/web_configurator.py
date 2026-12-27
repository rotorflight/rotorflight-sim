"""
The Rotorflight Configurator in a browser tab, connected to the simulated flight controller.
Run inside fly.py. Standard library only.

Its web build (https://cfg.rotorflight.org) speaks to a flight controller through the
browser's serial port, which cannot reach the SITL's TCP port. So this small server passes
that web build through unchanged, except for one script ahead of it (gui/serial-port.js) that
puts the simulated flight controller in the place of the serial port:

  GET /master/...         the web build's files, fetched when first asked for and kept in
                          work/configurator/<version>/, so it also opens without internet
  GET /serial-port.js     the script
  GET /ready              true while the flight controller runs
  GET /serial             WebSocket: the bytes to and from its UART

Like the page's own server it only answers this computer. It has a port of its own, so the
Configurator keeps its settings apart from the simulator's page and cannot command it.
"""
import hashlib
import os
import re
import socket
import threading
import urllib.request
from urllib.parse import urlsplit

from gui_server import CONTENT_TYPES, GUI_DIR, LocalHandler, LocalServer

SOURCE = 'https://cfg.rotorflight.org/master/'       # what goes with the firmware's master branch
TIMEOUT = 10
SAFE_PATH = re.compile(r'(?!.*\.\.)[\w@+-][\w./@+-]*')
TYPES = dict(CONTENT_TYPES, **{
    '.png': 'image/png', '.jpg': 'image/jpeg', '.gif': 'image/gif', '.ico': 'image/x-icon', '.webp': 'image/webp',
    '.woff': 'font/woff', '.woff2': 'font/woff2', '.ttf': 'font/ttf', '.webmanifest': 'application/manifest+json',
    '.txt': 'text/plain; charset=utf-8', '.wasm': 'application/wasm', '.gltf': 'model/gltf+json',
})


class _Handler(LocalHandler):
    max_message = 0xFFFF

    def do_GET(self):
        if not self._is_local():
            return self._reply(403, b'local use only')
        app = self.server.app
        path = urlsplit(self.path).path
        if path == '/ready':
            return self._reply(200, b'true' if app.ready() else b'false', TYPES['.json'])
        if path == '/serial':
            return self._serial()
        if path == '/serial-port.js':
            with open(os.path.join(GUI_DIR, 'serial-port.js'), 'rb') as f:
                return self._reply(200, f.read(), TYPES['.js'])
        if not path.startswith(app.base):
            return self._reply(404, b'not found')
        name = path[len(app.base):] or 'index.html'
        if not SAFE_PATH.fullmatch(name):
            return self._reply(404, b'not found')
        try:
            body = app.file(name)
        except OSError as e:                    # includes urllib's errors
            if name == 'index.html':
                return self._reply(502, app.offline_page(e), TYPES['.html'])
            return self._reply(getattr(e, 'code', 502), b'not available')
        self._reply(200, body, TYPES.get(os.path.splitext(name)[1].lower(), 'application/octet-stream'))

    def _serial(self):
        try:
            uart = socket.create_connection(('127.0.0.1', self.server.app.uart), timeout=3)
        except OSError:
            return self._reply(503, b'the flight controller does not answer')
        with uart:
            uart.settimeout(None)
            uart.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            if not self._accept_websocket():
                return

            def from_uart():
                try:
                    while True:
                        data = uart.recv(16384)
                        if not data:
                            break
                        self._ws_send(2, data)
                except OSError:
                    pass
                # rebooted, or its connection broke: gone, as a board on USB would be
                try:
                    self._ws_send(8, b'')
                except OSError:
                    pass
                try:
                    self.connection.shutdown(socket.SHUT_RD)       # wakes the reader below
                except OSError:
                    pass
            threading.Thread(target=from_uart, daemon=True).start()
            try:
                while True:
                    opcode, data = self._ws_read()
                    if opcode == 2:
                        uart.sendall(data)
                    elif opcode == 9:
                        self._ws_send(10, data)
                    elif opcode != 10:
                        break
            except (OSError, EOFError, ValueError):
                pass
            try:
                uart.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass


class WebConfigurator:
    def __init__(self, store, uart, ready, port, source=SOURCE):
        """store: folder for the files. uart: the SITL's TCP port. ready(): whether the
        firmware runs."""
        self.source = source if source.endswith('/') else source + '/'
        self.base = urlsplit(self.source).path
        self.store, self.uart, self.ready = store, uart, ready
        self.version = None
        self._lock = threading.Lock()
        try:
            self._server = LocalServer(port, _Handler)
        except OSError:                         # taken: any other will do
            self._server = LocalServer(0, _Handler)
        self._server.app = self
        self.url = 'http://127.0.0.1:%d%s' % (self._server.server_address[1], self.base)

    def start(self):
        threading.Thread(target=self._server.serve_forever, name='configurator', daemon=True).start()

    def stop(self):
        self._server.shutdown()
        self._server.server_close()

    # --- the web build's files

    def _fetch(self, name):
        with urllib.request.urlopen(self.source + name, timeout=TIMEOUT) as r:
            return r.read()

    def _write(self, path, data):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        part = '%s.%d' % (path, threading.get_ident())
        with open(part, 'wb') as f:
            f.write(data)
        os.replace(part, path)

    def _latest(self):
        """The version to serve: its service worker names the commit it was built from.
        Without internet the last one whose page is kept."""
        current = os.path.join(self.store, 'current')
        try:
            version = hashlib.sha1(self._fetch('service-worker.js')).hexdigest()[:12]
            index = os.path.join(self.store, version, 'index.html')
            if not os.path.isfile(index):
                self._write(index, self._fetch('index.html'))
        except OSError:
            if not os.path.isfile(current):
                raise
            with open(current) as f:
                return f.read().strip()
        self._write(current, version.encode())
        return version

    def file(self, name):
        with self._lock:
            if name == 'index.html' or self.version is None:
                self.version = self._latest()
            path = os.path.join(self.store, self.version, *name.split('/'))
        if os.path.isfile(path):
            with open(path, 'rb') as f:
                data = f.read()
        else:
            data = self._fetch(name)
            self._write(path, data)
        if name == 'index.html':
            data = data.replace(b'<head>', b'<head><script src="/serial-port.js"></script>', 1)
        return data

    def offline_page(self, error):
        return ('<!doctype html><html lang="en"><meta charset="utf-8"><title>Rotorflight Configurator</title>'
                '<body style="font:17px system-ui;margin:3em;max-width:44em"><h1>The Configurator could not be loaded</h1>'
                '<p>It comes from %s the first time. Is this computer online? Reload this page to try again.</p>'
                '<p>An installed Configurator that supports this firmware can connect to <b>tcp://127.0.0.1:%d</b> instead.</p>'
                '<p><small>%s</small></p>' % (self.source, self.uart, type(error).__name__)).encode()
