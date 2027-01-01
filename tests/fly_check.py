#!/usr/bin/env python3
"""
Checks the flight simulator (heli/fly.py) against a real SITL, talking to it as the
browser does: page, state stream, commands, and the sticks over the WebSocket.

    python3 tests/fly_check.py <rotorflight_SITL.elf>

Two simulators run side by side on their own SITL_INSTANCE ports (--instance, default 51
and the ones after it), in real time, about a minute, and two more after them, then the last:

  flight   arm, spool up, lift off, hover, every stick's direction, pause without a pilot,
           a crash, the reset and arming again
  server   what the web server serves and refuses, one pilot at a time, a firmware reboot as
           the Configurator's "Save and Reboot" does it, changing the heli and restoring its
           settings, and the way to the Configurator (a stand-in for its web build)
  again    after these two: auto-arm flies again by itself after a crash and a reset, and
           does not where it must not
  radio    a radio's dongle (a stand-in for the hardware) gets telemetry as
           S.Port sensors and as CRSF, within its budget, and its scripts reach the firmware
  hut      flies over the tables and into the club hut, which is a crash
  gps      the GPS receiver: its first fix, then weak signals and a worse position while inverted
"""
import argparse
import base64
import functools
import http.client
import http.server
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
import radio_link as rl  # noqa: E402
from gui_server import WS_REPLACED, parse_input  # noqa: E402
from heli_bridge import msp_frame  # noqa: E402

MSP_FC_VARIANT = 2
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
        self.axes, self.sw = [0.0, 0.0, 0.0, -0.3], [0, 0, 0, 0, 0]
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

    def websocket(self, path):
        """(socket, answer) of a WebSocket handshake."""
        s = socket.create_connection(('127.0.0.1', self.port), timeout=5)
        key = base64.b64encode(os.urandom(16)).decode()
        s.sendall(('GET %s HTTP/1.1\r\nHost: 127.0.0.1:%d\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n'
                   'Sec-WebSocket-Key: %s\r\nSec-WebSocket-Version: 13\r\n\r\n' % (path, self.port, key)).encode())
        head = b''
        while b'\r\n\r\n' not in head:
            head += s.recv(1)
        return s, head

    @staticmethod
    def frame(opcode, data):
        mask = os.urandom(4)
        return bytes([0x80 | opcode, 0x80 | len(data)]) + mask + bytes(b ^ mask[i & 3] for i, b in enumerate(data))

    def take_sticks(self):
        s, head = self.websocket('/rc')
        self.ws = s

        def send():
            while self.open:
                if self.sending:
                    text = json.dumps({'axes': self.axes, 'sw': self.sw}).encode()
                    try:
                        s.sendall(self.frame(1, text))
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


class Sim:
    """fly.py as a process of its own."""

    def __init__(self, elf, instance, *args):
        self.port = 17000 + 10 * instance          # and the next one: the Configurator's page
        self.dir = tempfile.TemporaryDirectory(prefix='fly-check-', ignore_cleanup_errors=True)
        self.log = open(os.path.join(self.dir.name, 'fly_check.log'), 'w+')
        self.proc = subprocess.Popen(
            [sys.executable, os.path.join(ROOT, 'heli', 'fly.py'), elf, '--no-browser', '--port', str(self.port),
             '--dir', self.dir.name, '--seconds', '150', *args],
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


class WebBuild:
    """A stand-in for the Configurator's web build on its site."""

    def __init__(self):
        self.dir = tempfile.TemporaryDirectory(prefix='fly-check-web-')
        os.makedirs(os.path.join(self.dir.name, 'master', 'assets'))
        for name, text in (('index.html', '<html><head><title>x</title></head></html>'), ('service-worker.js', '// 1'),
                           ('assets/a.js', 'let a;')):
            with open(os.path.join(self.dir.name, 'master', name), 'w') as f:
                f.write(text)
        quiet = type('Quiet', (http.server.SimpleHTTPRequestHandler,), {'log_message': lambda *_: None})
        self.server = http.server.ThreadingHTTPServer(('127.0.0.1', 0), functools.partial(quiet, directory=self.dir.name))
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.url = 'http://127.0.0.1:%d/master/' % self.server.server_address[1]

    def close(self):
        self.server.shutdown()
        self.server.server_close()


def configurator(check, page, web):
    """The Configurator's own server: its files, also without its site, and its serial port."""
    url = json.loads(page.request('GET', '/config')[2])['configurator']['url']
    c = Page(int(url.split(':')[2].split('/')[0]))
    status, kind, body = c.request('GET', '/master/')
    check('the Configurator is served, with the serial port ahead of it', status == 200 and kind.startswith('text/html')
          and b'<head><script src="/serial-port.js">' in body and c.request('GET', '/serial-port.js')[0] == 200)
    check('and its files', c.request('GET', '/master/assets/a.js')[2] == b'let a;')
    check('but no others', all(c.request('GET', p)[0] == 404 for p in (
        '/master/../fly_check.log', '/master/..%2f..%2ffly_check.log', '/master//etc/hosts', '/master/assets/none.js', '/x')))
    check("not to another site's page", c.request('GET', '/serial', headers={
        'Origin': 'http://example.com', 'Upgrade': 'websocket', 'Sec-WebSocket-Key': 'x'})[0] == 403)
    check('the flight controller is announced', c.request('GET', '/ready')[2] == b'true')
    s, _ = c.websocket('/serial')
    with s:
        s.settimeout(5)
        s.sendall(c.frame(2, msp_frame(MSP_FC_VARIANT)))
        got = b''
        while len(got) < 10:
            head = s.recv(2)
            got += s.recv(head[1])
        check('and answers through the serial port', got[:9] == b'$M>\x04\x02RTFL', repr(got))
    web.close()
    check('without its site the kept files are served', c.request('GET', '/master/')[2] == body
          and c.request('GET', '/master/assets/a.js')[0] == 200)


def hover(page, height=6.0):
    """Hovers at this height on the collective from now on: the pilot's eye and thumb. Until 'on' is False."""
    hold = {'i': 0.0, 't': None, 'on': True}

    def altitude(s):
        if not hold['on']:
            return
        dt = 0.0 if hold['t'] is None else min(0.1, max(0.0, s['t'] - hold['t']))
        hold['t'] = s['t']
        err = max(-1.5, min(1.5, height - s['height']))
        hold['i'] = max(0.0, min(0.9, hold['i'] + 0.10 * err * dt))
        page.axes[3] = max(-0.2, min(0.9, hold['i'] + 0.10 * err - 0.12 * s['vel'][2]))
    page.pilot = altitude
    return hold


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
        hold = hover(page)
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

        page.sw[1] = 2
        page.wait(lambda s: s['rpm'] > 0.2 * target, 10)
        page.sending = False                                 # the page is closed on the ground
        s = page.wait(lambda s: not s['armed'], 2)
        t = page.state['t']
        time.sleep(0.5)
        check('without a pilot on the ground it disarms, and the clock runs on', s is not None and page.state['t'] > t + 0.3)
        page.sending = True
        time.sleep(0.5)
        check('and waits for the arm switch to be off', not page.state['armed'] and page.state['disarmFirst'])
        page.sw[:2] = 0, 0
        page.wait(lambda s: not s['disarmFirst'] and s['blockers'] == [], 5)
        page.sw[0] = 1
        check('arms once more', page.wait(lambda s: s['armed'], 3) is not None, str(page.state['blockers']))
    finally:
        sim.close()


def server(check, elf, instance, heli):
    check('stick messages are checked and limited',
          parse_input('{"axes": [2, 0, 0, -5], "sw": [1, 7, 0, 0, 3]}') == ([1.0, 0.0, 0.0, -1.0], [1, 2, 0, 0, 1])
          and all(parse_input(m) is None for m in ('', '[]', '{"axes": [0], "sw": []}', '{"axes": 1}',
                                                   '{"axes": [NaN, 0, 0, 0], "sw": [0, 0, 0, 0, 0]}')))
    web = WebBuild()
    sim = Sim(elf, instance, '--heli', heli, '--configurator', web.url)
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
              and page.command('wind', 'hurricane') == 400 and page.command('heli', '../m7r') == 400 and page.command('defaults') == 400 and page.request('POST', '/cmd', '{')[0] == 400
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

        configurator(check, page, web)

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

        # another heli: its own model, picture and settings; back again: the settings are kept
        config = json.loads(page.request('GET', '/config')[2])
        check('the page offers a 200, a 500 and a 700, each as sport and as scale heli',
              {(k, s) for k in ('sport', 'scale') for s in ('200', '500', '700')}
              <= {(h['kind'], h['size']) for h in config['helis']}, str([h['id'] for h in config['helis']]))
        other = next(h['id'] for h in config['helis'] if h['id'] != config['heli'] and h['size'])
        eeprom = os.path.join(sim.dir.name, config['heli'], 'eeprom.bin')
        with open(eeprom, 'rb') as f:
            before = f.read()
        for name in (other, config['heli']):
            page.command('heli', name)
            s = page.wait(lambda s: s['heli'] == name and s['fc'] == 'ok' and s['blockers'] is not None, 30)
            now = json.loads(page.request('GET', '/config')[2])
            check('changes to %s' % name, s is not None and now['heli'] == name, '%s, %.2f m' % (now['name'], now['radius']))
        with open(eeprom, 'rb') as f:
            check('and its settings are still there', f.read() == before)
        os.remove(eeprom)                 # stands for settings that were changed
        resets = page.state['resets']
        page.command('defaults', other)
        time.sleep(0.5)
        check('restores no other heli than the one asked about', page.state['resets'] == resets and page.state['fc'] == 'ok')
        page.command('pause')
        page.wait(lambda s: s['paused'], 2)
        page.command('defaults', config['heli'])
        s = page.wait(lambda s: s['resets'] > resets and s['fc'] == 'ok' and s['blockers'] is not None, 30)
        check('restores the original settings, from a pause too', s is not None and s['why'] == 'defaults' and os.path.exists(eeprom))
        second = subprocess.run([sys.executable, os.path.join(ROOT, 'heli', 'fly.py'), elf, '--no-browser', '--port', '0', '--fresh', '--heli', heli,
                                 '--dir', sim.dir.name, '--seconds', '1'], env=dict(os.environ, SITL_INSTANCE=str(instance + 5)),
                                capture_output=True, text=True, timeout=60)
        check('a second one does not touch its settings', second.returncode == 2 and '--dir' in second.stderr and os.path.exists(eeprom),
              second.stderr.strip()[-120:])
        check('fly.py still runs', sim.proc.poll() is None)
    finally:
        sim.close()


def again(check, elf, instance, heli):
    sim = Sim(elf, instance, '--heli', heli)
    page = sim.page
    low = [0.0, 0.0, 0.0, -0.3]

    def flies(what, since, timeout=4):
        """Armed and at its headspeed, and it stays there; the switches were not touched."""
        s = page.wait(lambda s: s['resets'] > since and s['armed'] and s['rpm'] > 0.97 * target, timeout)
        t, seen, took = time.time(), [], None
        while s and time.time() - t < 9.0 and not (took and time.time() - t > took + 1.5):
            took = took or (not page.state['rearming'] and time.time() - t)
            seen.append(page.state['rpm'])
            time.sleep(0.02)
        return check(what, s is not None and took and min(seen) > 0.93 * target and max(seen) < 1.07 * target and page.state['armed'],
                     '%d-%d of %d rpm, the motor alone after %.1f s' % (min(seen), max(seen), target, took or -1) if seen else str(page.state))

    def lift_off():
        """(state in the hover, largest bank and turn on the way there, deg)"""
        start, most = page.state['att'][2], [0.0, 0.0]
        hold = hover(page)

        def there(s):
            turn = math.remainder(s['att'][2] - start, 2 * math.pi)
            most[:] = max(most[0], *(abs(math.degrees(v)) for v in s['att'][:2])), max(most[1], abs(math.degrees(turn)))
            return abs(s['height'] - 6.0) < 1.0 and abs(s['vel'][2]) < 0.5
        s = page.wait(there, 25)
        hold['on'] = False
        return s, most

    def crash():
        page.axes[:] = 0.0, 0.0, 0.0, -0.6
        s = page.wait(lambda s: s['crash'], 6)
        page.axes[:] = low
        return s

    try:
        page.take_sticks()
        page.sw[4] = 1
        if not check('the firmware is ready', page.wait(lambda s: s['fc'] == 'ok' and s['blockers'] == [], 45) is not None):
            return print(sim.output())
        time.sleep(0.5)
        check('auto-arm leaves the first arming to the pilot', not page.state['armed'] and page.state['rpm'] == 0)
        config = json.loads(page.request('GET', '/config')[2])
        target = config['rpm']
        page.sw[0] = 1
        page.wait(lambda s: s['armed'], 3)
        page.sw[1] = 2
        t = time.time()
        page.wait(lambda s: abs(s['rpm'] - target) < 0.03 * target, 30)
        spool_up = time.time() - t
        s, normal = lift_off()
        check('lifts off', s is not None, 'spool-up %.1f s, bank %.0f, turn %.0f deg' % (spool_up, *normal))

        for n in ('first', 'second'):                        # and again, and again
            resets = page.state['resets']
            check('the %s crash' % n, crash() is not None)
            t = time.time()
            s = page.wait(lambda s: s['resets'] > resets and s['armed'] and s['rpm'] > 0.97 * target, 6)
            check('ready to fly within 2 s', s is not None and time.time() - t < 2.0, '%.1f s' % (time.time() - t))
            if n == 'first':
                flies('armed, the motor takes the headspeed over', resets)
                check('stands still on the ground', page.state['height'] < 0.1 and max(map(abs, page.state['att'][:2])) < math.radians(5))
            early = page.state['rearming']
            s, most = lift_off()                             # the second time without waiting for the motor
            check('and lifts off as after a spool-up', s is not None and early == (n == 'second')
                  and most[0] < normal[0] + 10 and most[1] < normal[1] + 15, 'bank %.0f, turn %.0f deg' % tuple(most))

        resets = page.state['resets']
        page.axes[:] = low
        page.command('reset')
        flies('a reset in the air: flies again too', resets)

        page.sw[1] = 1                                       # throttle hold, as a radio's switch
        before = page.state['resets']
        page.command('reset')
        s = page.wait(lambda s: s['resets'] > before and s['armed'], 4)
        time.sleep(1.0)
        check('throttle hold: armed, the rotor waits for the motor switch', s is not None and page.state['rpm'] < 0.2 * target and page.state['thr'] < 0.05,
              '%d rpm' % page.state['rpm'])
        page.sw[1] = 2
        flies('then it turns at once', before)

        page.sw[1] = 1
        s = page.wait(lambda s: s['thr'] < 0.03, 5)
        check('throttle hold at full speed: the motor stops, still armed', s is not None and s['armed'], '%.0f %%' % (100 * page.state['thr']))
        slow = page.wait(lambda s: s['rpm'] < 0.9 * target, 5)
        page.sw[1] = 2
        t = time.time()
        s = slow and page.wait(lambda s: s['rpm'] > 0.97 * target, 30)
        check('back from it faster than a spool-up', s is not None and time.time() - t < 0.5 * spool_up,
              '%.1f s, spool-up %.1f s' % (time.time() - t, spool_up))

        page.sw[0] = 0
        page.wait(lambda s: not s['armed'], 3)
        page.command('reset')
        time.sleep(2.0)
        check('with the arm switch off it stays off', not page.state['armed'] and page.state['rpm'] == 0 and not page.state['rearming'])

        page.sw[:2] = 1, 0
        page.wait(lambda s: s['armed'], 3)
        page.sw[1] = 2
        resets = page.state['resets']
        page.command('defaults', config['heli'])
        page.wait(lambda s: s['resets'] > resets and s['fc'] == 'ok' and s['blockers'] is not None, 30)
        time.sleep(2.0)
        check('new settings: the pilot arms', not page.state['armed'] and page.state['disarmFirst'] and page.state['rpm'] == 0)
    finally:
        sim.close()


class Dongle:
    """A wireless USB dongle with a radio, and the page that connects it."""

    def __init__(self, page, tell):
        """tell(n): the n-th message, every 20 ms, or None."""
        self.ws, self.head = page.websocket('/radio')
        self.ws.settimeout(5)
        self.page, self.tell, self.open = page, tell, True
        self.splitter, self.frames, self.status, self.channels = rl.Splitter(), [], {}, None
        for run in (self.send, self.receive):
            threading.Thread(target=run, daemon=True).start()

    def send(self):
        n = 0
        while self.open:
            data = self.tell(n)
            n += 1
            for i in range(0, len(data or b''), 62):
                self.write(data[i:i + 62])
            time.sleep(0.02)

    def write(self, data):
        try:
            self.ws.sendall(self.page.frame(2, data))
        except OSError:
            self.open = False

    def exactly(self, n):
        data = b''
        while len(data) < n:
            part = self.ws.recv(n - len(data))
            if not part:
                raise OSError
            data += part
        return data

    def receive(self):
        try:
            while self.open:
                head = self.exactly(2)
                size = head[1] if head[1] < 126 else struct.unpack('>H', self.exactly(2))[0]
                data = self.exactly(size)
                if head[0] == 0x82:
                    self.frames += [(time.time(), f) for f in self.splitter.feed(data)]
                elif head[0] == 0x81:
                    message = json.loads(data)
                    if 'channels' in message:
                        self.channels = message['channels']
                    else:
                        self.status = message
        except OSError:
            self.open = False

    def wait(self, ok, timeout):
        end = time.time() + timeout
        while time.time() < end:
            if ok():
                return True
            time.sleep(0.02)
        return False

    def records(self):
        return [r for _, f in list(self.frames) if f[2] == rl.SPORT for r in rl.parse_sport(f[3:-1])]

    def values(self):
        """The newest value of every S.Port sensor."""
        return {r[2] | r[3] << 8: struct.unpack('<I', r[4:])[0] for r in self.records() if r[1] == rl.SPORT_DATA}

    def rate(self, seconds):
        """Bytes/s over this time."""
        self.frames.clear()
        time.sleep(seconds)
        return sum(len(f) if f[2] != rl.SPORT else len(f) - 6 for _, f in list(self.frames)) / seconds

    def close(self):
        self.open = False
        self.ws.close()


def radio(check, elf, instance, heli):
    sim = Sim(elf, instance, '--heli', heli)
    page = sim.page
    try:
        page.take_sticks()
        if not check('the firmware is ready', page.wait(lambda s: s['fc'] == 'ok' and s['blockers'] == [], 45) is not None):
            return print(sim.output())

        # one that is a joystick for the sticks and speaks S.Port to its radio
        budget = 320
        d = Dongle(page, lambda n: rl.info_frame(7, budget, formats=rl.FORMAT_SPORT)
                   if n % 25 == 0 else None)
        check('a dongle connects', d.head.startswith(b'HTTP/1.1 101'))
        check('S.Port: the firmware restarts for the telemetry', d.wait(lambda: d.status.get('setup') == 'wait', 8), str(d.status))
        ok = d.wait(lambda: d.status.get('setup') == 'ok' and d.values(), 30)
        if not check('S.Port: sensors arrive', ok, str(d.status)):
            return print(sim.output())
        page.wait(lambda s: s['fc'] == 'ok' and s['blockers'] == [], 20)
        page.sw[0] = 1
        check('arms on the sticks that now go over CRSF', page.wait(lambda s: s['armed'], 5) is not None, str(page.state['blockers']))
        page.sw[1] = 2
        target = json.loads(page.request('GET', '/config')[2])['rpm']
        check('spools up', page.wait(lambda s: abs(s['rpm'] - target) < 0.03 * target, 30) is not None)
        time.sleep(1.5)
        v, s = d.values(), page.state
        check('S.Port: headspeed as in the simulator', abs(v.get(0x0500, 0) - s['rpm']) < 0.03 * target, '%s, %d' % (v.get(0x0500), s['rpm']))
        check('S.Port: battery voltage as in the simulator', abs(v.get(0x0210, 0) / 100 - s['volts']) < 1.0,
              '%.2f, %.2f V' % (v.get(0x0210, 0) / 100, s['volts']))
        rate = d.rate(3.0)
        check('S.Port: within the budget', 0.3 * budget < rate <= 1.05 * budget, '%.0f of %d bytes/s, %d sensors' % (rate, budget, len(v)))
        t = time.time()
        d.write(rl.sport_frame([bytes([rl.SPORT_REQUEST_ID, rl.SPORT_READ, 0x30, 0, 112, 0, 0, 0])], rl.FLIGHT_CONTROLLER, rl.RECEIVER))
        d.wait(lambda: sum(r[1] == rl.SPORT_REPLY for r in d.records()) >= 2, 3)
        time.sleep(0.5)
        reply = [r[2:] for r in d.records() if r[1] == rl.SPORT_REPLY]
        size = reply[0][1] if reply else 0
        check('S.Port: a script reads the PID gains', reply and reply[0][2] == 112 and len(reply) == -(-(size + 2) // 5),
              '%d bytes in %d pieces, %.1f s' % (size, len(reply), time.time() - t - 0.5))
        d.close()

        # one that carries CRSF, the sticks as well; its radio is switched off later
        sticks = [1500 + 20 * i for i in range(16)]
        state = {'on': True}

        def tell(n):
            info = rl.info_frame(7 if state['on'] else 0, 146) if n % 25 == 0 else b''
            return (rl.rc_frame(sticks) if state['on'] else b'') + info
        d = Dongle(page, tell)
        check('CRSF: no restart of the firmware with the rotor turning', d.wait(lambda: d.status.get('setup') == 'land', 5), str(d.status))
        check('CRSF: its channels for the page', d.channels and max(abs(a - b) for a, b in zip(d.channels, sticks)) < 0.4, str(d.channels))
        page.sw[:2] = 0, 0
        ok = d.wait(lambda: d.status.get('setup') == 'ok' and d.status.get('sent', 0) and page.state['fc'] == 'ok', 30)
        d.frames.clear()
        check('CRSF: the firmware\'s own frames after disarming', ok and d.wait(lambda: any(f[2] == rl.ROTORFLIGHT_SENSORS for _, f in d.frames), 5),
              str(d.status))
        rate = d.rate(3.0)
        check('CRSF: within the budget', 20 < rate <= 1.1 * 146, '%.0f of 146 bytes/s' % rate)
        d.write(rl.frame(rl.DEVICE_PING, bytes([0, rl.RADIO])))
        d.write(rl.frame(rl.MSP_REQUEST, bytes([rl.FLIGHT_CONTROLLER, rl.RADIO, 0x30, 0, 1])))
        check('CRSF: answers a device ping', d.wait(lambda: any(f[2] == 0x29 and b'Rotorflight' in f for _, f in d.frames), 3))
        check('CRSF: answers a script', d.wait(lambda: any(f[2] == rl.MSP_RESPONSE for _, f in d.frames), 3))
        state['on'] = False
        check('radio off: the page is told', d.wait(lambda: d.status.get('lost'), 2), str(d.status))
        check('radio off: no telemetry', d.rate(1.0) == 0)
        state['on'] = True
        check('radio on again', d.wait(lambda: d.status.get('linked'), 2) and d.rate(2.0) > 0)
        d.close()
        check('the simulator goes on without the dongle', page.wait(lambda s: s['fc'] == 'ok' and not s['paused'], 3) is not None)
    finally:
        sim.close()


def hut(check, elf, instance, heli):
    with open(os.path.join(ROOT, 'gui', 'field.json'), encoding='utf-8') as f:
        place = json.load(f)['hut']
    sim = Sim(elf, instance, '--heli', heli)
    try:
        page = sim.page
        page.take_sticks()
        if not check('the firmware is ready', page.wait(lambda s: s['fc'] == 'ok' and s['blockers'] == [], 45) is not None):
            return print(sim.output())
        page.sw[0] = 1
        page.wait(lambda s: s['armed'], 3)
        page.sw[1] = 2
        target = json.loads(page.request('GET', '/config')[2])['rpm']
        page.wait(lambda s: abs(s['rpm'] - target) < 0.03 * target, 30)
        hover(page, 2.0)
        check('hovers at 2 m', page.wait(lambda s: abs(s['height'] - 2.0) < 0.4 and abs(s['vel'][2]) < 0.3, 25) is not None,
              '%.1f m' % page.state['height'])
        climb, seen = page.pilot, []

        def steer(s):
            climb(s)
            seen.append((s['pos'], s['crash']))
            limit = lambda v, most: max(-most, min(most, v))
            page.axes[0] = limit(0.15 * (limit(0.5 * (place['right'] - s['pos'][1]), 5.0) - s['vel'][1]), 0.35)
            page.axes[1] = limit(0.15 * (limit(0.5 * (place['along'] - s['pos'][0]), 3.0) - s['vel'][0]), 0.35)
        page.pilot = steer
        s = page.wait(lambda s: s['crash'], 25)
        check('the blades hit the hut', s is not None and s['crash'] == 'The blades hit the hut', str(s and s['crash']))
        wall = place['right'] - place['width'] / 2
        before = max((p[1] for p, crash in seen if not crash), default=0.0)
        radius = json.loads(page.request('GET', '/config')[2])['radius']
        check('at its wall', abs(before + radius - wall) < 0.3, '%.2f m off' % (wall - before - radius))
        resets = page.state['resets']
        page.wait(lambda s: s['resets'] > resets, 6)
        check('the wreck stays outside', max(p[1] for p, _ in seen) < wall, '%.2f m' % (wall - max(p[1] for p, _ in seen)))
        check('runs in real time', page.state['speed'] > 0.97, '%.2fx' % page.state['speed'])
    finally:
        sim.close()


def turn_over(page, height, inverted):
    """Rolls over in acro and hovers that way up from now on, or back again."""
    page.sw[2] = 1
    hold = {'i': 0.0, 't': None}
    wrap = lambda a: (a + math.pi) % (2 * math.pi) - math.pi
    limit = lambda v, most: max(-most, min(most, v))

    def steer(s):
        roll, pitch = s['att'][:2]
        off = wrap((math.pi if inverted else 0.0) - roll)
        page.axes[0] = limit(0.5 * off, 0.8)
        up = math.cos(roll) * math.cos(pitch)
        page.axes[1] = limit(0.5 * pitch * (1 if up > 0 else -1), 0.4)
        dt = 0.0 if hold['t'] is None else min(0.1, max(0.0, s['t'] - hold['t']))
        hold['t'] = s['t']
        err = limit(height - s['height'], 2.0)
        if abs(off) < 0.5:
            hold['i'] = max(0.0, min(0.7, hold['i'] + 0.08 * err * dt))
        page.axes[3] = limit((0.35 + hold['i'] + 0.08 * err - 0.12 * s['vel'][2]) * (up if abs(up) > 0.5 else 0.0), 0.9)
    page.pilot = steer


def gps(check, elf, instance, heli):
    sim = Sim(elf, instance, '--heli', heli)
    try:
        page = sim.page
        page.take_sticks()
        sky = lambda: json.loads(page.request('GET', '/sky')[2])
        if not check('the firmware is ready', page.wait(lambda s: s['fc'] == 'ok' and s['blockers'] == [], 45) is not None):
            return print(sim.output())
        check('a 3D fix within 50 s of a cold start', page.wait(lambda s: s['gps'][0], 50) is not None, '%.0f s' % page.state['t'])

        def look(seconds):
            """(satellites in use at least, mean dB-Hz, how far off at most) for some seconds"""
            used, strength, off = [], [], []
            end = time.time() + seconds
            while time.time() < end:
                d = sky()
                if not d:
                    time.sleep(0.1)
                    continue
                used.append(d['used'])
                strength += [s[4] for s in d['sats'] if s[4]]
                off.append(math.hypot(*d['error']) if d['error'] else 99.0)
                time.sleep(0.3)
            return min(used), sum(strength) / max(1, len(strength)), max(off)
        page.sw[0] = 1
        page.wait(lambda s: s['armed'], 3)
        page.sw[1] = 2
        target = json.loads(page.request('GET', '/config')[2])['rpm']
        page.wait(lambda s: abs(s['rpm'] - target) < 0.03 * target, 30)
        hover(page, 15.0)
        if not check('hovers at 15 m', page.wait(lambda s: abs(s['height'] - 15.0) < 1.0 and abs(s['vel'][2]) < 0.5, 40) is not None,
                     '%.1f m, %s' % (page.state['height'], page.state['crash'])):
            return
        upright = look(4)
        check('upright: at least 20 satellites in use, less than 10 m off', upright[0] >= 20 and upright[2] < 10, '%d, %.0f dB-Hz, %.1f m' % upright)
        turn_over(page, 15.0, True)
        over = page.wait(lambda s: abs(s['att'][0]) > 2.9 and s['height'] > 5, 6)
        check('inverted', over is not None and not page.state['crash'], str(page.state['crash']))
        time.sleep(3)
        inverted = look(10)
        check('still flying inverted', abs(page.state['att'][0]) > 2.7 and not page.state['crash'], '%.1f m high' % page.state['height'])
        check('inverted: the signals are at least 7 dB weaker', inverted[1] < upright[1] - 7, '%.0f dB-Hz' % inverted[1])
        check('inverted: the position gets worse', inverted[2] > upright[2], '%.1f m off' % inverted[2])
        turn_over(page, 15.0, False)
        page.wait(lambda s: abs(s['att'][0]) < 0.2, 6)
        time.sleep(8)
        again = look(2)
        check('upright again: satellites and signals are back', again[0] >= upright[0] - 3 and again[1] > upright[1] - 1.5, '%d, %.0f dB-Hz, %.1f m' % again)
        # not against the first look: after a cold start it is still collecting them then
        check('inverted: satellites had dropped out', inverted[0] < again[0] - 2, '%d in use, %d upright' % (inverted[0], again[0]))
        check('runs in real time', page.state['speed'] > 0.97, '%.2fx' % page.state['speed'])
    finally:
        sim.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('elf')
    ap.add_argument('--heli', default='fbl700')
    ap.add_argument('--instance', type=int, default=51)
    ap.add_argument('--only', choices=('flight', 'server', 'again', 'radio', 'hut', 'gps'))
    a = ap.parse_args()
    elf = os.path.abspath(a.elf)
    jobs = [(n, f) for n, f in (('flight', flight), ('server', server), ('again', again), ('radio', radio), ('hut', hut), ('gps', gps)) if a.only in (None, n)]
    checks = []

    def run(name, f, instance):
        c = Checks(name)
        checks.append(c)
        try:
            f(c, elf, instance, a.heli)
        except Exception as e:
            c('no exception', False, '%s: %s' % (type(e).__name__, e))
    threads = [threading.Thread(target=run, args=(n, f, a.instance + i)) for i, (n, f) in enumerate(jobs)]
    for together in (threads[:2], threads[2:4], threads[4:]):
        for t in together:
            t.start()
        for t in together:
            t.join()
    failed = sum(c.failed for c in checks)
    print('%d checks, %d failed' % (sum(c.count for c in checks), failed))
    return 1 if failed or not all(c.count for c in checks) else 0


if __name__ == '__main__':
    sys.exit(main())
