#!/usr/bin/env python3
"""
Checks the flight simulator (heli/fly.py) against a real SITL, talking to it as the
browser does: page, state stream, commands, and the sticks over the WebSocket.

    python3 tests/fly_check.py <rotorflight_SITL.elf>

Two simulators run side by side on their own SITL_INSTANCE ports (--instance, default 51
and the next one), in real time, about a minute:

  flight   arm, spool up, lift off, hover, every stick's direction, pause without a pilot,
           a crash, the reset and arming again
  server   what the web server serves and refuses, one pilot at a time, and a firmware
           reboot as the Configurator's "Save and Reboot" does it
"""
import argparse
import base64
import http.client
import json
import math
import os
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'heli'))
from gui_server import WS_REPLACED, parse_input  # noqa: E402
from heli_bridge import msp_frame  # noqa: E402

MSP_REBOOT = 68


class Checks:
    def __init__(self, name):
        self.name, self.failed, self.count = name, 0, 0

    def __call__(self, what, ok, detail=''):
        self.count += 1
        self.failed += not ok
        print('%s %s: %s%s' % ('PASS' if ok else 'FAIL', self.name, what, ' (%s)' % detail if detail else ''), flush=True)
        return ok


class Page:
    """What the browser does, without the browser."""

    def __init__(self, port):
        self.port = port
        self.state = None
        self.open = True
        self.axes, self.sw = [0.0, 0.0, 0.0, -0.3], [0, 0, 0, 0]
        self.sending = True
        self.ws = None
        self.close_code = None
        self.pilot = None           # called with every state, to fly closed loop

    def request(self, method, path, body=None, headers=None):
        c = http.client.HTTPConnection('127.0.0.1', self.port, timeout=5)
        try:
            c.request(method, path, body, headers or {})
            r = c.getresponse()
            return r.status, r.getheader('Content-Type'), r.read()
        finally:
            c.close()

    def command(self, cmd, value=None, **headers):
        return self.request('POST', '/cmd', json.dumps({'cmd': cmd, 'value': value}), headers)[0]

    def watch(self):
        def run():
            c = http.client.HTTPConnection('127.0.0.1', self.port, timeout=10)
            try:
                c.request('GET', '/stream')
                r = c.getresponse()
                while self.open:
                    line = r.readline()
                    if not line:
                        return
                    if line.startswith(b'data: '):
                        self.state = json.loads(line[6:])
                        if self.pilot:
                            self.pilot(self.state)
            except OSError:
                pass
        threading.Thread(target=run, daemon=True).start()

    def take_sticks(self):
        s = socket.create_connection(('127.0.0.1', self.port), timeout=5)
        key = base64.b64encode(os.urandom(16)).decode()
        s.sendall(('GET /rc HTTP/1.1\r\nHost: 127.0.0.1:%d\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n'
                   'Sec-WebSocket-Key: %s\r\nSec-WebSocket-Version: 13\r\n\r\n' % (self.port, key)).encode())
        head = b''
        while b'\r\n\r\n' not in head:
            head += s.recv(1024)
        self.ws = s

        def send():
            while self.open:
                if self.sending:
                    text = json.dumps({'axes': self.axes, 'sw': self.sw}).encode()
                    mask = os.urandom(4)
                    try:
                        s.sendall(bytes([0x81, 0x80 | len(text)]) + mask
                                  + bytes(b ^ mask[i & 3] for i, b in enumerate(text)))
                    except OSError:
                        return
                time.sleep(0.01)

        def receive():
            try:
                d = s.recv(64)
                if len(d) >= 4 and d[0] == 0x88:
                    self.close_code = struct.unpack('>H', d[2:4])[0]
            except OSError:
                pass
        threading.Thread(target=send, daemon=True).start()
        threading.Thread(target=receive, daemon=True).start()
        return head.startswith(b'HTTP/1.1 101')

    def wait(self, ok, timeout):
        """The first state that satisfies ok(), or None."""
        end = time.time() + timeout
        while time.time() < end:
            s = self.state
            if s and ok(s):
                return s
            time.sleep(0.01)
        return None


def free_port():
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


class Sim:
    """fly.py as a process of its own."""

    def __init__(self, elf, instance, *args):
        self.port = free_port()
        self.dir = tempfile.TemporaryDirectory(prefix='fly-check-', ignore_cleanup_errors=True)
        self.log = open(os.path.join(self.dir.name, 'fly_check.log'), 'w+')
        self.proc = subprocess.Popen(
            [sys.executable, os.path.join(ROOT, 'heli', 'fly.py'), elf, '--no-browser', '--port', str(self.port),
             '--dir', self.dir.name, '--seconds', '100', *args],
            env=dict(os.environ, SITL_INSTANCE=str(instance)), stdout=self.log, stderr=subprocess.STDOUT)
        self.page = Page(self.port)
        end = time.time() + 10
        while True:
            try:
                self.page.request('GET', '/config')
                break
            except OSError:
                if self.proc.poll() is not None or time.time() > end:
                    raise RuntimeError('fly.py did not serve its page:\n' + self.output())
                time.sleep(0.1)
        self.page.watch()

    def output(self):
        self.log.flush()
        self.log.seek(0)
        return self.log.read()

    def close(self):
        """The SITL goes with it: the whole process tree on Windows, Ctrl-C elsewhere."""
        self.page.open = False
        if os.name == 'nt':
            subprocess.run(['taskkill', '/PID', str(self.proc.pid), '/T', '/F'],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        else:
            self.proc.send_signal(2)
        try:
            self.proc.wait(10)
        except subprocess.TimeoutExpired:
            self.proc.kill()
        self.log.close()
        self.dir.cleanup()


def flight(check, elf, instance, heli):
    sim = Sim(elf, instance, '--heli', heli)
    try:
        page = sim.page
        check('the sticks connect', page.take_sticks())
        s = page.wait(lambda s: s['fc'] == 'ok' and s['blockers'] == [], 45)
        if not check('the firmware is ready to arm', s is not None,
                     'blockers %s' % (page.state or {}).get('blockers') if s is None else ''):
            return print(sim.output())
        page.sw[0] = 1
        check('arms', page.wait(lambda s: s['armed'], 3) is not None, str(page.state['blockers']))
        page.sw[1] = 2
        target = json.loads(page.request('GET', '/config')[2])['rpm']
        t0 = time.time()
        s = page.wait(lambda s: abs(s['rpm'] - target) < 0.03 * target, 30)
        if not check('the governor reaches %d rpm' % target, s is not None,
                     '%.0f s' % (time.time() - t0) if s else '%d rpm' % page.state['rpm']):
            return
        # hover at 6 m on the collective: the pilot's eye and thumb
        hold = {'i': 0.0, 't': None, 'on': True}

        def altitude(s):
            if not hold['on']:
                return
            dt = 0.0 if hold['t'] is None else min(0.1, max(0.0, s['t'] - hold['t']))
            hold['t'] = s['t']
            err = max(-1.5, min(1.5, 6.0 - s['height']))
            hold['i'] = max(0.0, min(0.9, hold['i'] + 0.10 * err * dt))
            page.axes[3] = max(-0.2, min(0.9, hold['i'] + 0.10 * err - 0.12 * s['vel'][2]))
        page.pilot = altitude
        s = page.wait(lambda s: abs(s['height'] - 6.0) < 0.7 and abs(s['vel'][2]) < 0.3, 25)
        check('lifts off and hovers at 6 m', s is not None, '%.1f m' % page.state['height'])
        check('runs in real time', page.state['speed'] > 0.97, '%.2fx' % page.state['speed'])

        for i, name, value in ((0, 'roll right banks right', lambda s: s['att'][0]),
                               (1, 'stick forward puts the nose down', lambda s: -s['att'][1]),
                               (2, 'yaw right turns the nose right', None)):
            before = page.state
            page.axes[i] = 0.35
            time.sleep(0.8)
            after = page.state
            page.axes[i] = 0.0
            if value is None:
                d = after['att'][2] - before['att'][2]
                got = math.atan2(math.sin(d), math.cos(d))
            else:
                got = value(after) - value(before)
            check(name, got > math.radians(4), '%+.0f deg' % math.degrees(got))
            time.sleep(0.8)
        s = page.state
        check('level again with the sticks centred', max(abs(v) for v in s['att'][:2]) < math.radians(5),
              'roll %.0f, pitch %.0f deg' % (math.degrees(s['att'][0]), math.degrees(s['att'][1])))

        page.sending = False
        s = page.wait(lambda s: s['paused'], 2)
        t = page.state['t']
        time.sleep(0.4)
        check('the clock stops without a pilot in the air', s is not None and page.state['t'] - t < 0.02)
        page.sending = True
        check('and goes on with one', page.wait(lambda s: not s['paused'], 2) is not None)

        # full collective down into the ground
        before = page.state['resets']
        hold['on'] = False
        page.axes[3] = -0.6
        s = page.wait(lambda s: s['crash'], 6)
        check('flying into the ground is a crash', s is not None, s['crash'] if s else 'none')
        s = page.wait(lambda s: s['resets'] == before + 1, 6)
        check('back at the start afterwards', s is not None and s['height'] < 0.1)
        time.sleep(0.5)
        check('disarmed until the arm switch was off', not page.state['armed'] and page.state['disarmFirst'])
        page.axes[3], page.sw[:2] = -0.3, [0, 0]
        page.wait(lambda s: not s['disarmFirst'] and s['blockers'] == [], 5)
        page.sw[0] = 1
        check('arms again', page.wait(lambda s: s['armed'], 3) is not None, str(page.state['blockers']))
    finally:
        sim.close()


def server(check, elf, instance, heli):
    check('stick messages are checked and limited',
          parse_input('{"axes": [2, 0, 0, -5], "sw": [1, 7, 0, 0]}') == ([1.0, 0.0, 0.0, -1.0], [1, 2, 0, 0])
          and all(parse_input(m) is None for m in ('', '[]', '{"axes": [0], "sw": []}', '{"axes": 1}',
                                                   '{"axes": [NaN, 0, 0, 0], "sw": [0, 0, 0, 0]}')))
    sim = Sim(elf, instance, '--heli', heli)
    try:
        page = sim.page
        status, kind, body = page.request('GET', '/')
        check('the page is served', status == 200 and kind.startswith('text/html') and b'<canvas' in body)
        for path in ('/js/main.js', '/js/input.js', '/vendor/three/three.module.js'):
            status, kind, _ = page.request('GET', path)
            check('%s is served as a script' % path, status == 200 and kind.startswith('text/javascript'))
        for path in ('/../README.md', '/..%2fREADME.md', '/js/../../heli/fly.py', '/missing.js'):
            check('%s is refused' % path, page.request('GET', path)[0] == 404)
        check("another site's page is refused", page.command('reset', Origin='http://example.com') == 403
              and page.request('GET', '/rc', headers={'Origin': 'http://example.com', 'Upgrade': 'websocket',
                                                      'Sec-WebSocket-Key': 'x'})[0] == 403)
        check('a foreign host name is refused',
              page.request('GET', '/stream', headers={'Host': 'example.com'})[0] == 403)
        check('unknown commands are refused', page.command('format') == 400
              and page.command('wind', 'hurricane') == 400 and page.request('POST', '/cmd', '{')[0] == 400
              and page.request('POST', '/cmd', 'x' * 5000)[0] == 400)

        ready = page.wait(lambda s: s['fc'] == 'ok' and s['t'] > 1.0, 45)
        if not check('the firmware runs', ready is not None):
            return print(sim.output())
        check('wind is accepted', page.command('wind', 'strong') == 204)
        s = page.wait(lambda s: s['windLevel'] == 'strong' and math.hypot(*s['wind']) > 4, 2)
        check('and blows from ahead', s is not None and s['wind'][0] < 0, str(page.state['wind']))
        page.command('wind', 'off')

        page.take_sticks()
        time.sleep(0.3)
        second = Page(sim.port)
        second.take_sticks()
        time.sleep(0.5)
        check('a second page takes the sticks, the first is told', page.close_code == WS_REPLACED,
              str(page.close_code))
        second.open = False

        # the Configurator on UART2: save and reboot
        uart2 = 5762 + 10 * instance
        with socket.create_connection(('127.0.0.1', uart2), timeout=3) as c:
            c.sendall(msp_frame(MSP_REBOOT))
            time.sleep(0.3)
        s = page.wait(lambda s: s['fc'] == 'boot', 5)
        check('a firmware reboot is noticed', s is not None)
        t = page.state['t']
        s = page.wait(lambda s: s['fc'] == 'ok' and s['t'] > t + 0.5 and s['blockers'] is not None, 20)
        check('and the flight goes on after it', s is not None)
        check('fly.py still runs', sim.proc.poll() is None)
    finally:
        sim.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('elf')
    ap.add_argument('--heli', default='fbl700')
    ap.add_argument('--instance', type=int, default=51)
    ap.add_argument('--only', choices=('flight', 'server'))
    a = ap.parse_args()
    elf = os.path.abspath(a.elf)
    jobs = [(n, f) for n, f in (('flight', flight), ('server', server)) if a.only in (None, n)]
    checks = []

    def run(name, f, instance):
        c = Checks(name)
        checks.append(c)
        try:
            f(c, elf, instance, a.heli)
        except Exception as e:
            c('no exception', False, '%s: %s' % (type(e).__name__, e))
    threads = [threading.Thread(target=run, args=(n, f, a.instance + i)) for i, (n, f) in enumerate(jobs)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    failed = sum(c.failed for c in checks)
    print('%d checks, %d failed' % (sum(c.count for c in checks), failed))
    return 1 if failed or not all(c.count for c in checks) else 0


if __name__ == '__main__':
    sys.exit(main())
