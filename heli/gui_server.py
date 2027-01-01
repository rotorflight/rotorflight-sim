"""Web server of the flight simulator (gui/), run inside fly.py. Standard library only:

  GET  /            the page (static files from gui/)
  GET  /config      what does not change during a flight (heli, pilot, wind levels)
  GET  /sky         the GPS receiver's satellites and its fix
  GET  /stream      Server-Sent Events, one JSON state per published step
  GET  /rc          WebSocket: the pilot's sticks and switches, browser -> simulator
  GET  /radio       WebSocket: a radio's dongle, both ways (radio_link.py)
  POST /cmd         {"cmd": "reset"}, {"cmd": "wind", "value": "light"}, ...

Ported from Wingflight's simulator (wingflight-sitl-hitl, sitl/sim_gui.py); the sticks are
new. The HTTP side runs on its own threads and never touches the model: the flight loop
hands it finished states with publish() and collects take_commands() and pilot_input().

Local only. It binds to 127.0.0.1 and checks the Host and Origin headers, so a web page
open in the same browser can neither read the stream nor fly the heli.
"""
import base64
import hashlib
import json
import math
import os
import queue
import socket
import struct
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

GUI_DIR = os.path.realpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'gui'))
DEFAULT_PORT = 5780
MAX_BODY = 1024
WS_GUID = b'258EAFA5-E914-47DA-95CA-C5AB0DC85B11'     # RFC 6455
WS_REPLACED = 4000        # close code: another page has taken the sticks

# Spelled out rather than taken from mimetypes: that reads the Windows registry, where
# .js is often text/plain, and browsers refuse such a module script.
CONTENT_TYPES = {
    '.html': 'text/html; charset=utf-8',
    '.css': 'text/css; charset=utf-8',
    '.js': 'text/javascript; charset=utf-8',
    '.json': 'application/json; charset=utf-8',
    '.svg': 'image/svg+xml',
    '.jpg': 'image/jpeg',
    '.png': 'image/png',
    '.webp': 'image/webp',
    '.glb': 'model/gltf-binary',
    '.woff2': 'font/woff2',
}

AXES = ('roll', 'pitch', 'yaw', 'coll')
SWITCHES = ('arm', 'motor', 'acro', 'rescue', 'auto')


def parse_input(message):
    """{"axes": [roll, pitch, yaw, collective] in -1..1, "sw": [arm, motor, acro, rescue, auto-arm]}
    -> (axes, switches), or None if it is not that. Motor is 0 off, 1 hold (autorotation),
    2 on; the others 0 or 1."""
    try:
        d = json.loads(message)
        axes = [float(v) for v in d['axes']]
        sw = [int(v) for v in d['sw']]
    except (ValueError, TypeError, KeyError, OverflowError):
        return None
    if len(axes) != len(AXES) or len(sw) != len(SWITCHES) or not all(map(math.isfinite, axes)):
        return None
    return ([max(-1.0, min(1.0, v)) for v in axes],
            [max(0, min(2 if name == 'motor' else 1, v)) for name, v in zip(SWITCHES, sw)])


class LocalHandler(BaseHTTPRequestHandler):
    """HTTP and WebSocket for this computer only."""
    protocol_version = 'HTTP/1.1'
    # Nagle plus delayed ACKs would hold small stream messages back for 40 ms.
    disable_nagle_algorithm = True
    max_message = MAX_BODY              # of a WebSocket message

    def log_message(self, *_):
        pass

    def _reply(self, status, body=b'', content_type='text/plain; charset=utf-8'):
        self.send_response(status)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-cache')
        self.end_headers()
        self.wfile.write(body)

    def _is_local(self):
        """Refuses other sites' pages (Origin) and DNS rebinding (Host)."""
        hosts = self.server.allowed_hosts
        origin = self.headers.get('Origin')
        return (self.headers.get('Host') in hosts
                and (origin is None or origin in {'http://%s' % h for h in hosts}))

    # --- WebSocket (RFC 6455), as much of it as small messages in one frame each need

    def _accept_websocket(self):
        """Answers the handshake; False if it is none (and then answered)."""
        key = self.headers.get('Sec-WebSocket-Key')
        if self.headers.get('Upgrade', '').lower() != 'websocket' or not key:
            self._reply(400, b'a WebSocket is expected here')
            return False
        accept = base64.b64encode(hashlib.sha1(key.strip().encode() + WS_GUID).digest()).decode()
        self.send_response(101)
        self.send_header('Upgrade', 'websocket')
        self.send_header('Connection', 'Upgrade')
        self.send_header('Sec-WebSocket-Accept', accept)
        self.end_headers()
        self.close_connection = True
        self._ws_lock = threading.Lock()
        return True

    def _ws_send(self, opcode, data):
        size = bytes([len(data)]) if len(data) < 126 else struct.pack('>BH', 126, len(data))
        with self._ws_lock:
            self.connection.sendall(bytes([0x80 | opcode]) + size + data)

    def _ws_read(self):
        head = self._exactly(2)
        size = head[1] & 0x7F
        if not head[0] & 0x80 or not head[1] & 0x80:
            raise ValueError('fragmented or unmasked frame')
        if size == 126:
            size = struct.unpack('>H', self._exactly(2))[0]
        if size > self.max_message:
            raise ValueError('frame too long')
        mask = self._exactly(4)
        data = self._exactly(size)
        return head[0] & 0x0F, bytes(b ^ mask[i & 3] for i, b in enumerate(data))

    def _exactly(self, n):
        data = self.rfile.read(n)
        if len(data) != n:
            raise EOFError
        return data


class _Handler(LocalHandler):

    @property
    def gui(self):
        return self.server.gui

    def do_GET(self):
        if not self._is_local():
            return self._reply(403, b'local use only')
        path = self.path.split('?', 1)[0]
        if path == '/config':
            return self._reply(200, json.dumps(self.gui.config).encode(), CONTENT_TYPES['.json'])
        if path == '/sky':
            return self._reply(200, json.dumps(self.gui.sky()).encode(), CONTENT_TYPES['.json'])
        if path == '/stream':
            return self._stream()
        if path == '/rc':
            return self._websocket()
        if path == '/radio' and self.gui.radio:
            return self._radio()
        return self._static(path)

    def _static(self, path):
        full = os.path.realpath(os.path.join(GUI_DIR, path.lstrip('/') or 'index.html'))
        content_type = CONTENT_TYPES.get(os.path.splitext(full)[1].lower())
        if not full.startswith(GUI_DIR + os.sep) or content_type is None or not os.path.isfile(full):
            return self._reply(404, b'not found')
        with open(full, 'rb') as f:
            self._reply(200, f.read(), content_type)

    def _stream(self):
        self.send_response(200)
        self.send_header('Content-Type', 'text/event-stream')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Connection', 'close')
        self.end_headers()
        self.close_connection = True
        seen = 0
        try:
            while True:
                seen, message = self.gui.wait_for_state(seen, timeout=1.0)
                if self.gui.stopping:
                    return
                # a comment line while nothing happens: it notices a closed tab
                self.wfile.write(message if message else b':\n\n')
        except OSError:
            pass      # the browser went away

    def _websocket(self):
        if not self._accept_websocket():
            return
        pilot = self.gui.new_pilot(self.connection)
        try:
            while not self.gui.stopping:
                opcode, payload = self._ws_read()
                if opcode == 1:
                    if not self.gui.pilot_message(pilot, payload):
                        return
                elif opcode == 9:                       # ping -> pong
                    self._ws_send(10, payload)
                elif opcode != 10:                      # close, or nothing a stick message uses
                    return
        except (OSError, EOFError, ValueError):
            pass
        finally:
            self.gui.pilot_gone(pilot)

    def _radio(self):
        """Binary messages: the dongle's bytes, both ways. Text: the page's settings, and for
        the page the channels and the state of the link."""
        if not self._accept_websocket():
            return
        self.max_message = 4096
        link = self.gui.radio
        _, out = link.attach()
        threading.Thread(target=self._radio_out, args=(link, out), name='radio-out', daemon=True).start()
        try:
            while not self.gui.stopping:
                opcode, payload = self._ws_read()
                if opcode in (1, 2):
                    link.receive(out, payload if opcode == 2 else payload.decode('utf-8', 'replace'))
                elif opcode == 9:
                    self._ws_send(10, payload)
                elif opcode != 10:
                    return
        except (OSError, EOFError, ValueError):
            pass
        finally:
            link.detach(out)

    def _radio_out(self, link, out):
        next_status = 0.0
        try:
            while True:
                now = time.monotonic()
                if now >= next_status:
                    next_status = now + 0.2
                    status = link.status()
                    if status:
                        self._ws_send(1, status.encode())
                try:
                    item = out.get(timeout=max(0.0, next_status - now))
                except queue.Empty:
                    continue
                if item is None:                        # another page has the radio, or this one left
                    self._ws_send(8, struct.pack('>H', WS_REPLACED))
                    self.connection.shutdown(socket.SHUT_RD)
                    return
                self._ws_send(2 if isinstance(item, bytes) else 1, item if isinstance(item, bytes) else item.encode())
        except OSError:
            pass

    def do_POST(self):
        if not self._is_local():
            self.close_connection = True        # the body stays unread
            return self._reply(403, b'local use only')
        try:
            length = int(self.headers.get('Content-Length', ''))
        except ValueError:
            length = -1
        if self.path != '/cmd' or not 0 < length <= MAX_BODY:
            self.close_connection = True
            return self._reply(400, b'bad request')
        try:
            command = json.loads(self.rfile.read(length))
        except ValueError:
            command = None
        if not self.gui.submit(command):
            return self._reply(400, b'unknown command')
        self.send_response(204)
        self.end_headers()


class LocalServer(ThreadingHTTPServer):
    daemon_threads = True
    # On Windows SO_REUSEADDR lets a second simulator share the port silently.
    allow_reuse_address = os.name != 'nt'

    def __init__(self, port, handler):
        super().__init__(('127.0.0.1', port), handler)
        self.allowed_hosts = {'%s:%d' % (name, self.server_address[1]) for name in ('127.0.0.1', 'localhost')}


class GuiServer:
    def __init__(self, config, commands, port=DEFAULT_PORT, radio=None):
        """commands: name -> allowed values, or None for a command without one. radio: a RadioLink."""
        self.radio = radio
        self.config = config
        self.commands = commands
        self.stopping = False
        self._queue = queue.Queue(maxsize=32)
        self._changed = threading.Condition()
        self._message = b''
        self._count = 0
        self._sky, self._sky_asked, self._sky_made = None, -math.inf, -math.inf
        self._pilot_lock = threading.Lock()
        self._pilot = None              # the connection that has the sticks
        self._input = None              # (time, axes, switches)
        self._server = LocalServer(port, _Handler)
        self._server.gui = self
        self.port = self._server.server_address[1]
        self.url = 'http://127.0.0.1:%d/' % self.port
        self._thread = threading.Thread(target=self._server.serve_forever, name='gui', daemon=True)

    def start(self):
        self._thread.start()

    def stop(self):
        with self._changed:
            self.stopping = True
            self._changed.notify_all()
        self._server.shutdown()
        self._server.server_close()

    # --- states out

    def publish(self, state):
        """The newest state; a slow client skips states instead of lagging behind."""
        message = b'data: ' + json.dumps(state, separators=(',', ':')).encode() + b'\n\n'
        with self._changed:
            self._message = message
            self._count += 1
            self._changed.notify_all()

    def sky(self):
        """What a page that asks gets; None if there is nothing recent. Asking is what has it made."""
        self._sky_asked = now = time.monotonic()
        return self._sky if now - self._sky_made < 1.0 else None

    def sky_wanted(self):
        now = time.monotonic()
        return now - self._sky_asked < 3.0 and now - self._sky_made > 0.25

    def publish_sky(self, sky):
        self._sky, self._sky_made = sky, time.monotonic()

    def wait_for_state(self, seen, timeout):
        """(count, message) once there is one newer than `seen`, else (seen, None)."""
        with self._changed:
            if not self._changed.wait_for(lambda: self._count != seen or self.stopping, timeout):
                return seen, None
            return self._count, self._message

    # --- commands in

    def submit(self, command):
        if not isinstance(command, dict):
            return False
        name, value = command.get('cmd'), command.get('value')
        if not isinstance(name, str) or name not in self.commands:
            return False
        allowed = self.commands[name]
        if allowed is None:
            value = None
        elif not isinstance(value, str) or value not in allowed:
            return False
        try:
            self._queue.put_nowait((name, value))
        except queue.Full:
            return False
        return True

    def take_commands(self):
        out = []
        while True:
            try:
                out.append(self._queue.get_nowait())
            except queue.Empty:
                return out

    # --- sticks in. One page flies: the newest connection takes the sticks, the page that
    #     had them is told so (WS_REPLACED) and stops sending.

    def new_pilot(self, connection):
        with self._pilot_lock:
            old, self._pilot = self._pilot, connection
            self._input = None
        if old is not None:
            try:
                old.sendall(bytes([0x88, 2]) + struct.pack('>H', WS_REPLACED))
                old.shutdown(socket.SHUT_RD)
            except OSError:
                pass
        return connection

    def pilot_gone(self, connection):
        with self._pilot_lock:
            if self._pilot is connection:
                self._pilot = None

    def pilot_message(self, connection, payload):
        """False once another page has the sticks."""
        parsed = parse_input(payload)
        with self._pilot_lock:
            if self._pilot is not connection:
                return False
            if parsed:
                self._input = (time.perf_counter(), *parsed)
        return True

    def pilot_input(self):
        """(age in s, axes, switches) of the newest stick message, or None before the first."""
        with self._pilot_lock:
            if self._input is None:
                return None
            t, axes, sw = self._input
        return time.perf_counter() - t, axes, sw
