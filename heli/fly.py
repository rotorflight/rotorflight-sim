#!/usr/bin/env python3
"""
Fly the heli model by hand: the Rotorflight SITL and heli_model in real time, with an RC
flying field in the browser.

    python3 heli/fly.py <rotorflight_SITL.elf> [--heli fbl700]

Opens http://127.0.0.1:5780/ - the page shows the field and reads the sticks: a radio or
gamepad on USB, or the keyboard. It changes to another heli and opens the Configurator
(web_configurator.py; another one connects to tcp://127.0.0.1:5762). Through a wireless USB
dongle the radio gets the heli's telemetry (radio_link.py). A GPS receiver flies along, with the
satellites that are over the field right now (gnss.py). "Save and Reboot" works: the SITL is started again
on the same configuration, which stays in the run directory (work/<heli>/) between flights.

The physics and the lockstep are heli_bridge.py's: one model step per 250 us gyro cycle.
Here the steps are paced to the wall clock. If the host cannot keep up, the flight runs
slower than real time (shown in the page) instead of losing steps, so the firmware always
sees the same physics.

Only the Python standard library is used. PyPy runs this about twice as fast as the usual
Python, which is what keeps it in real time on a laptop that is busy with other things: if
there is one in work/pypy or on the PATH, fly.py starts itself again on it.
"""

import argparse
import ctypes
import json
import math
import os
import shutil
import socket
import struct
import subprocess
import sys
import threading
import time
import webbrowser

try:
    import pypyjit
except ImportError:                  # not PyPy
    pypyjit = None

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gnss                                                   # noqa: E402
import heli_bridge as hb                                      # noqa: E402
import radio_link                                             # noqa: E402
from configs import load_dump                                 # noqa: E402
from gui_server import DEFAULT_PORT, GuiServer                # noqa: E402
from heli_model import body_to_earth, euler, load_model, resolve   # noqa: E402
from obstacles import Collider, HARD_LANDING, Obstacles, read_field, solids_of   # noqa: E402
from physical import read_airframe                        # noqa: E402
from sensors import Sensors                                   # noqa: E402
from servos import Servos, TYPES as SERVO_TYPES               # noqa: E402
from settings import Keeper, parse                            # noqa: E402
from swash import SERVO_FLAG_REVERSED, SWASH_120, Swash, TAIL_MODE_VARIABLE   # noqa: E402
from web_configurator import SOURCE as CONFIGURATOR, WebConfigurator   # noqa: E402
from wind import Wind                                         # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
WORK = os.path.join(HERE, '..', 'work')
REPLAYS = os.path.join(HERE, 'replays')

DT = hb.DT
BATCH = 16                    # steps between two looks at the wall clock: 4 ms
PUBLISH_EVERY = 2             # batches per state for the page: 125 states/s
RC_EVERY = int(0.01 / DT)     # RC frames at 100 Hz of simulated time
STATUS_EVERY = int(0.1 / DT)
MAX_LAG = 0.1                 # s behind the wall clock before the flight just runs late
INPUT_TIMEOUT = 0.5           # s without a stick message: the page is hidden or closed
CRASH_TIME = 2.0              # s the wreck is shown before it is back at the start
AUTO_CRASH_TIME = 1.0         # the same with auto-arm: the pilot wants to fly again
SPIN = 0.98                   # of the headspeed: how fast auto-arm keeps the rotor for the motor
SPIN_TIME = 15.0              # s that takes at most
NOT_AGAIN = ('heli', 'defaults', 'reboot')     # resets that auto-arm leaves to the pilot
REHEARSALS = ('off', 'light')  # flights before the first one, in this wind (rehearse)
LOOK_EVERY = int(0.002 / DT)  # steps between two looks at the obstacles: 8 cm at 40 m/s
AT_REST = (0.0, 0.0, 0.0, -0.3)      # the sticks of a heli on the ground

REST = ((0.0, 0.0, 0.0), (0.0, 0.0, -9.80665), (1.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0))   # rates, specific force, attitude, velocity

# steady wind (m/s) from FROM_DEG and Dryden vertical gust intensity
WINDS = {'off': (0.0, 0.0), 'light': (2.5, 0.3), 'moderate': (5.0, 0.7), 'strong': (9.0, 1.2)}
WIND_FROM = 40.0              # deg from the runway heading: ahead, from the right

# The M7R's gains on its 1800 rpm profile (fitting/scripts/m7r_profiles.py, from the log)
M7R_1800 = ['set roll_p_gain = 48', 'set roll_i_gain = 100', 'set roll_d_gain = 32',
            'set pitch_p_gain = 87', 'set pitch_i_gain = 105', 'set pitch_d_gain = 85',
            'set yaw_p_gain = 71', 'set yaw_i_gain = 125', 'set yaw_d_gain = 14',
            'set gov_p_gain = 44', 'set collective_rc_rate = 114']

STRATOS = dict(dump=os.path.join(REPLAYS, 'stratos_3300', 'dump.txt'), tune=os.path.join(REPLAYS, 'stratos_3300', 'tune.txt'))
# That is the Bo 105's configuration: without the fuselage the heli had more collective, and the
# RPM filter's wide notch at 2/rev for its two blades instead of 3/rev
TWO_BLADES = ['mixer input SC -1167 1167 922'] + [
    'set gyro_rpm_notch_q_%s = %s' % (axis, ','.join(map(str, q + [0] * (16 - len(q))))) for axis, q in (
        ('pitch', [80, 80, 30, 100, 100, 100]), ('roll', [80, 60, 30, 100, 100, 100, 100]), ('yaw', [80, 80, 40, 100, 100, 100, 100]))]

# What to fly: model, headspeed, and the tune - a replay case's, or the firmware defaults.
# The ones with a size are offered in the page, smallest first, the scale helis on their own.
HELIS = {
    'stratos200_sport': dict(name='200 motorized tail', craft_name='200 motor tail', model='stratos200_sport', rpm=4000, size='200', cli=TWO_BLADES, **STRATOS,
                             about='Two blades, motorized tail, 4S, 372 g. From the real one\'s flight log. Quick and light: '
                                   'the hardest of the three to see and to hold in wind.'),
    'fbl500': dict(name='FBL 500', model='fbl500', rpm=2300, size='500',
                   about='Two blades, servo tail, 6S, 2.1 kg. Computed from its parts. Livelier than the 700, '
                         'on the firmware\'s default gains.'),
    'fbl700': dict(name='FBL 700', model='fbl700', rpm=1800, size='700', cli=M7R_1800,
                   about='Two blades, servo tail, 12S, 5.1 kg. Computed from its parts. The calmest and the '
                         'easiest to see: a good one to start with.',
                   tune=os.path.join(REPLAYS, 'm7r_cruise', 'tune.txt')),
    'bo105_200': dict(name='Bo 105 (200)', model='stratos200', rpm=3600, size='200', kind='scale', shape='bo105_200', **STRATOS,
                      # as weighed, on 3S. The preset has the 4S pack of its logs: here the tail motor gets
                      # 3/4 of those volts, and needs 4/3 of the throttle for the same rpm and thrust
                      args=dict(pack_cells=3, pack_ah=0.75, pack_r=0.0425, yaw_scale=0.75, tail_rpm_hover=12420.0),
                      cli=['set battery_cell_count = 3,0,0,0,0,0'],
                      about='The 200 motorized tail in a fuselage: four blades, motorized tail, 3S, 653 g. '
                            'From the real one\'s flight logs.'),
    'bo105_500': dict(name='Bo 105 (500)', model='bo105_500', rpm=2000, size='500', kind='scale',
                      about='Four blades, servo tail, 6S, 3 kg on a 0.98 m rotor. Computed from its parts.'),
    'bo105_700': dict(name='Bo 105 (700)', model='bo105_700', rpm=1400, size='700', kind='scale',
                      about='Four blades, servo tail, 12S, 8.4 kg: a 1:6 scale model. Computed from its parts. '
                            'Heavy and slow on the collective: slow down early.'),
    'm7r': dict(name='OMP M7R', model='m7r', rpm=1800,
                tune=os.path.join(REPLAYS, 'm7r_cruise', 'tune.txt'), cli=M7R_1800),
    'protos380': dict(name='MSH Protos 380', model='protos380', rpm=2200),
    'devil505': dict(name='ALZRC Devil 505', model='devil505', rpm=2300),
    'nimbus': dict(name='Nimbus', model='nimbus', rpm=1900),
    'blade360': dict(name='Blade 360', model='blade360', rpm=2100),
}

# off; hold: just above off (1045), where the motor gets 1-2 % and the governor does not run: AUTOROTATION; on
MOTOR_US = (1000, 1060, 2000)


def channels(axes, switches):
    """The page's sticks as an RC frame (AETRC123, us). Sticks: + is roll right, nose down
    (stick forward), nose right, collective up."""
    roll, pitch, yaw, coll = (int(round(1500 + 500 * v)) for v in axes)
    arm, motor, acro, rescue = switches[:4]
    return (roll, pitch, MOTOR_US[motor], yaw, coll,
            2000 if arm else 1000, 1000 if acro else 2000, 2000 if rescue else 1000)


def find_pypy():
    exe = 'pypy3.exe' if os.name == 'nt' else os.path.join('bin', 'pypy3')
    local = os.path.join(WORK, 'pypy', exe)
    return local if os.path.isfile(local) else shutil.which('pypy3')


def use_pypy():
    """Start again on PyPy, if there is one and this is not it already."""
    pypy = None if sys.implementation.name == 'pypy' else find_pypy()
    if not pypy:
        return
    command = [os.path.abspath(pypy), '-u', os.path.abspath(__file__), *sys.argv[1:]]
    if os.name != 'nt':
        sys.stdout.flush()
        os.execv(command[0], command)
    # Windows has no exec: wait for it. Ctrl-C reaches both, the other one cleans up.
    child = subprocess.Popen(command)
    while True:
        try:
            sys.exit(child.wait())
        except KeyboardInterrupt:
            pass


class PowerThrottling(ctypes.Structure):
    _fields_ = [(name, ctypes.c_uint32) for name in ('version', 'control', 'state')]


def raise_priority(proc=None):
    """Windows: high priority and full processor speed for this process or proc. The two hand
    over to each other 4000 times a second; on a busy computer every hand-over would wait its
    turn, and Windows saves power on programs without a window. Both sleep whenever they are
    ahead of the clock. Elsewhere raising the priority takes root: left alone."""
    if os.name != 'nt':
        return
    kernel = ctypes.WinDLL('kernel32')
    kernel.GetCurrentProcess.restype = ctypes.c_void_p
    kernel.SetPriorityClass.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
    kernel.SetProcessInformation.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p, ctypes.c_uint32]
    handle = int(proc._handle) if proc else kernel.GetCurrentProcess()
    # with few cores "above normal" only, or the browser would not get its turn
    kernel.SetPriorityClass(handle, 0x80 if (os.cpu_count() or 1) >= 4 else 0x8000)
    full_speed = PowerThrottling(1, 1, 0)            # execution speed: not throttled
    kernel.SetProcessInformation(handle, 4, ctypes.byref(full_speed), ctypes.sizeof(full_speed))


class MspStream:
    """Splits the MSP v1 replies out of a TCP stream."""

    def __init__(self):
        self.buf = b''

    def feed(self, data):
        self.buf += data
        while True:
            i = self.buf.find(b'$M')
            if i < 0:
                self.buf = self.buf[-1:]
                return
            self.buf = self.buf[i:]
            if len(self.buf) < 5 or len(self.buf) < 6 + self.buf[3]:
                return
            size, cmd = self.buf[3], self.buf[4]
            if self.buf[2:3] == b'>':
                yield cmd, self.buf[5:5 + size]
            self.buf = self.buf[6 + size:]


class Stopped(Exception):
    """shutdown() came before the firmware was up."""


class Firmware:
    """The SITL process: configured once per run directory, started in lockstep, and
    started again on the same configuration whenever it reboots."""
    patience = 20.0                      # s for a boot to come to an end, before it is killed

    def __init__(self, elf, rundir, commands):
        self.elf, self.rundir, self.commands = elf, rundir, commands
        self.proc = self.log = self.msp = self.swash = None
        self.radio = None                # CRSF UART, once a radio's telemetry was wanted
        self.radio_rate = None           # bytes/s of telemetry to set up at the next boot
        self.gps = None                  # the GPS receiver's UART
        self.with_gps = False            # whether there is one
        self.ready = False
        self.error = None
        self.boots = 0
        self.stopping = False
        self._starting = threading.Lock()        # no process starts once shutdown() has begun
        self._thread = None

    @property
    def configured(self):
        return os.path.join(self.rundir, 'configured')

    def forget(self):
        """Back to the heli's original settings at the next boot. Only this tool's own marker
        and the SITL's store go: the blackbox flash stays."""
        for name in ('configured', 'eeprom.bin', 'eeprom.old', 'firmware.old', 'firmware', 'radio', 'gps'):
            if os.path.exists(os.path.join(self.rundir, name)):
                os.remove(os.path.join(self.rundir, name))

    def boot(self):
        """Start in the background; `ready` once the lockstep may begin."""
        self.ready = False
        self._thread = threading.Thread(target=self._boot, name='sitl-boot', daemon=True)
        self._thread.start()

    def _boot(self):
        try:
            self.close()
            keeper = Keeper(self)
            if os.path.isfile(self.configured):
                keeper.carry_over()
            else:
                self._configure()
                keeper.sign()
            if self.with_gps and not self.gps_configured:
                self._configure_gps()
            if self.radio_rate and self.radio_rate != self.radio_configured:
                self._cli(radio_link.firmware_commands(self.radio_rate))
                with open(self.radio_file, 'w') as f:
                    f.write('%d\n' % self.radio_rate)
            self._start('fly', True)
            self.msp = socket.create_connection(('127.0.0.1', hb.uart_port(1)), timeout=3)
            # until the first FDM packet the firmware runs on host time and answers
            self.swash = Swash.from_msp(lambda cmd: hb.msp_request(self.msp, cmd))
            self.msp.sendall(hb.msp_frame(hb.MSP_ACC_CALIBRATION))
            self.msp.setblocking(False)
            if self.radio_configured:
                self.radio = socket.create_connection(('127.0.0.1', hb.uart_port(3)), timeout=3)
                self.radio.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self.radio.setblocking(False)
            if self.with_gps and self.gps_provider != 'MSP':
                try:
                    self.gps = socket.create_connection(('127.0.0.1', hb.uart_port(4)), timeout=3)
                    self.gps.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    self.gps.setblocking(False)
                except OSError:               # somebody has turned the port off
                    print('GPS: the receiver is not connected, UART4 is off in the firmware')
            self.boots += 1
            self.ready = not self.stopping
        except Stopped:
            pass
        except Exception as e:            # shown in the page and on the console by the loop
            self.error = '%s: %s' % (type(e).__name__, e)

    def _launch(self, name, lockstep):
        with self._starting:
            if self.stopping:
                raise Stopped
            self.proc, self.log = hb.start_sitl(self.elf, self.rundir, name, lockstep)

    def _start(self, name, lockstep):
        log = os.path.join(self.rundir, name + '.log')
        ready = 'bind port %d for UART1\n' % hb.uart_port(1)
        for _ in range(3):
            self._launch(name, lockstep)
            raise_priority(self.proc)
            end = time.monotonic() + 15
            while time.monotonic() < end:
                gone = self.exited
                if hb.wait_for(log, ready, 0.2):
                    return
                if gone:                 # it corrected settings from another firmware, and restarts with them
                    break
            else:
                break
            self.log.close()
        raise RuntimeError('the SITL did not open its MSP port (see %s)' % log)

    def _configure(self):
        """First flight in this directory: defaults, then the heli's settings by CLI."""
        self.set_up(self.commands)
        with open(self.configured, 'w') as f:
            f.write('\n'.join(self.commands) + '\n')

    def set_up(self, commands, quiet=False):
        """The firmware's defaults with these commands, instead of what is stored."""
        if os.path.exists(os.path.join(self.rundir, 'eeprom.bin')):
            os.remove(os.path.join(self.rundir, 'eeprom.bin'))
        self._launch('defaults', False)
        self.proc.wait(30)
        self.log.close()
        self._cli(commands, quiet)

    def _cli(self, commands, quiet=False):
        self._start('config', False)
        hb.cli(hb.uart_port(1), commands + ['save'])
        for ln in () if quiet else hb.cli.rejected:
            print('CLI rejected:', ln.strip())
        self.proc.wait(15)                # save reboots
        self.log.close()

    def _configure_gps(self):
        """Once for a firmware, as another one may not be able to drive a receiver. What the pilot
        has changed about it stays, unless the firmware ends with that."""
        if self._gps_changed():
            self._start('gps', False)
            gnss.provider_for(hb.uart_port(4))
            ended = self._ended_itself()
            self._end()
            if not ended:
                self._note_gps(self.gps_provider)
                return
            print('GPS: this firmware does not run with the GPS settings that were changed, they are the original ones again')
        self._cli(gnss.firmware_commands())
        self._start('gps', False)
        provider = gnss.provider_for(hb.uart_port(4))
        self._end()
        if provider != 'UBLOX':
            print('GPS: this firmware cannot drive a receiver on a serial port, it gets the position over MSP')
            self._cli(gnss.firmware_commands(provider))
        self._note_gps(provider)

    def _gps_changed(self):
        """Whether the pilot has other GPS settings than the ones made here for the last firmware."""
        if self.gps_provider is None:
            return False
        stored = {line for _, line in parse(Keeper(self).dump(self.elf))}
        return not stored.issuperset(gnss.firmware_commands(self.gps_provider))

    def _ended_itself(self, patience=1.0):
        try:
            self.proc.wait(patience)
        except subprocess.TimeoutExpired:
            return False
        return True

    def _note_gps(self, provider):
        with open(self.gps_file, 'w', encoding='utf-8') as f:
            f.write('%s\n%s\n' % (provider, self.firmware_id))

    @property
    def gps_file(self):
        return os.path.join(self.rundir, 'gps')

    @property
    def gps_configured(self):
        """Whether the stored settings are for the GPS receiver, and for what this firmware can do."""
        return self._gps_line(0) is not None and self._gps_line(1) == self.firmware_id

    @property
    def firmware_id(self):
        return '%s %d' % (os.path.abspath(self.elf), os.stat(self.elf).st_mtime_ns)

    @property
    def gps_provider(self):
        """What the firmware was set up to get the position from; None: not yet."""
        return self._gps_line(0)

    def _gps_line(self, n):
        try:
            with open(self.gps_file, encoding='utf-8') as f:
                return f.read().splitlines()[n]
        except (OSError, IndexError):
            return None

    @property
    def radio_file(self):
        return os.path.join(self.rundir, 'radio')

    @property
    def radio_configured(self):
        """Bytes/s of telemetry the stored settings send to a radio; None: no radio so far."""
        try:
            with open(self.radio_file) as f:
                return int(f.read())
        except (OSError, ValueError):
            return None

    def send(self, cmd, payload=b''):
        try:
            self.msp.send(hb.msp_frame(cmd, payload))
        except OSError:
            pass                          # rebooting: the loop sees the process end

    def receive(self):
        try:
            return self.msp.recv(4096)
        except OSError:
            return b''

    @property
    def exited(self):
        return self.proc is not None and self.proc.poll() is not None

    def close(self):
        for connection in (self.msp, self.radio, self.gps):
            if connection:
                connection.close()
        self.msp = self.radio = self.gps = None
        self._end()

    def _end(self):
        if self.proc and self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(5)
            except subprocess.TimeoutExpired:
                self.proc.kill()
        if self.log:
            self.log.close()
            self.log = None

    def again(self, radio_rate=None):
        """This firmware, not started yet."""
        new = Firmware(self.elf, self.rundir, self.commands)
        new.radio_rate = radio_rate
        new.with_gps = self.with_gps
        return new

    def shutdown(self):
        """Nothing of this firmware runs any more afterwards. A boot may finish the step it is at:
        that can be the CLI saving the settings."""
        with self._starting:
            self.stopping = True
        if self._thread:
            self._thread.join(self.patience)
            if self._thread.is_alive() and self.proc and self.proc.poll() is None:
                self.proc.kill()          # it hangs
            self._thread.join()
        self.close()


class Simulator:
    """One heli on the field: the model, what drives it, crashes and resets."""

    def __init__(self, craft, wind_level='off', radio=None, gps=None, sockets=None):
        """gps: a gnss.Receiver, or None. sockets: another simulator's, to fly in its place."""
        self.gps = gps
        self.link = radio or radio_link.RadioLink()
        self.obstacles = Obstacles(solids_of(read_field()))
        self.take(craft)
        if sockets:
            self.out, self.fdm = sockets
        else:
            self.out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.out.bind(('127.0.0.1', hb.OUTPUT_PORT))
            self.out.settimeout(0.05)
            self.fdm = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.n = 0                       # steps flown, never set back: it is the clock
        self.timeouts = 0
        self.ctrl = (0.0,) * 5           # throttle, roll, pitch, yaw, collective
        self.pulses = (0.0,) * 8         # servo outputs, us
        self.axes, self.switches = AT_REST, (0, 0, 1, 0, 0)
        self.resets, self.reset_why = 0, None
        self.crash = None                # (reason, time)
        self.must_disarm = False         # after a reset, until the arm switch was off
        self.again = False               # the last reset was one that auto-arm flies on from
        self.rearm = None                # and how far it is: 'off', 'arm', 'motor', 'spin', None: done
        self.fall_speed = 0.0
        self.replies = MspStream()
        self.status = None               # (armed, blocker names), once the firmware said so
        self.set_wind(wind_level)

    def take(self, craft):
        self.craft, self.heli, self.fw = craft, craft.heli, craft.fw
        self.servos, self.sensors = craft.servos, craft.sensors
        self.collider = Collider(self.obstacles, craft.heli, shape_of(craft.heli, craft.setup))
        if self.gps:
            self.gps.power_on()
            self.gps.solids = self.obstacles.solids
            self.gps.mount(craft.heli, self.collider.tail_at)

    def drain(self):
        """Outputs of a firmware that is gone: left in the queue they would delay all that follow."""
        self.out.setblocking(False)
        try:
            while self.out.recv(256):
                pass
        except OSError:
            pass
        self.out.settimeout(0.05)

    def change(self, craft):
        """Another heli on the field, in the same place and wind."""
        self.take(craft)
        self.drain()
        self.link.firmware_gone()
        self.pulses, self.replies, self.status = (0.0,) * 8, MspStream(), None
        self.fall_speed = 0.0
        self.set_wind(self.wind_level)
        self.reset('heli')

    @property
    def t(self):
        return self.n * DT

    def set_wind(self, level):
        self.wind_level = level
        speed, gust = WINDS[level]
        self.wind = Wind(speed, WIND_FROM, gust)
        self.heli.wind_e = (0.0, 0.0, 0.0)

    def reset(self, why):
        heli = self.heli
        heli.used_ah = 0.0               # a fresh pack
        heli.reset()
        if heli.pack_ambient is not None:
            heli.pack_temp = float(heli.pack_ambient)
        heli.servo_xy, heli.turb_state = [0.0, 0.0], [0.0, 0.0, 0.0]
        if hasattr(heli, 'yaw_lag'):
            heli.yaw_lag = 0.0
        self.collider.look()
        if self.gps:
            self.gps.moved()
        self.ctrl = (0.0,) * 5
        self.crash = None
        self.must_disarm = True
        self.again = bool(self.switches[4]) and why not in NOT_AGAIN
        self.rearm = 'off' if self.again and self.switches[0] else None
        self.resets += 1
        self.reset_why = why

    def rebooted(self):
        """The firmware starts over: its replies and its switch history with it."""
        self.drain()
        self.link.firmware_gone()
        if self.gps:
            self.gps.power_on()
        self.replies = MspStream()
        self.status = None
        self.ctrl = (0.0,) * 5
        if not self.heli.on_ground:
            self.reset('reboot')
        self.must_disarm = True
        self.rearm = None

    def set_input(self, axes, switches):
        self.axes, self.switches = axes, switches
        if not switches[0]:
            self.must_disarm = False
        if not switches[0] or not switches[4]:
            self.rearm = None            # the arm switch and auto-arm itself both call it off

    def nobody(self):
        """No sticks arrive and the heli is on the ground: disarmed, until a pilot arms it."""
        _, _, acro, _, auto = self.switches
        self.must_disarm = self.must_disarm or bool(self.switches[0])
        self.rearm = None
        self.axes, self.switches = AT_REST, (0, 0, acro, 0, auto)

    def rc_frame(self):
        arm, motor, acro, rescue = self.switches[:4]
        axes = self.axes
        if self.must_disarm or self.crash:
            arm = motor = 0              # as a pilot would: everything off before it is picked up
            axes = (0.0, 0.0, 0.0, axes[3])      # a held stick would wind up the I terms on the ground
        elif self.rearm == 'arm':
            motor = 0                    # the firmware does not arm with the throttle open
        elif self.rearm == 'motor' and motor == 2:
            self.rearm, self.spin_since = 'spin', self.t
        elif self.rearm == 'spin' and motor != 2:
            self.rearm = None
        return channels(axes, (arm, motor, acro, rescue))

    def spin(self):
        """Auto-arm saves the pilot the spool-up: the rotor turns from the start and does not slow
        down below SPIN. Meanwhile the governor opens the throttle as in any spool-up, until the
        motor drives the rotor past that by itself. From then on it is on its own."""
        speed = self.craft.rpm * 2 * math.pi / 60
        if self.heli.w > (SPIN + 0.005) * speed or self.t - self.spin_since > SPIN_TIME:
            self.rearm = None
        else:
            self.heli.w = max(self.heli.w, SPIN * speed)

    def arm_again(self):
        """Auto-arm, on every status of the firmware: the switches off, on again once nothing
        blocks arming, then the motor. The pilot's own switches stay where they are."""
        armed, blockers = self.status
        if self.rearm == 'off' and not armed and not blockers:
            self.rearm, self.must_disarm = 'arm', False
        elif self.rearm == 'arm' and armed:
            self.rearm = 'motor'
        elif self.rearm == 'arm' and blockers:
            self.rearm, self.must_disarm = 'off', True       # refused: the firmware wants the switch off first

    def check_crash(self, was_on_ground):
        """The model's skids carry any landing; a real heli's don't. A crash is a rotor
        blade in the ground with the rotor turning, or hitting the ground hard. The same
        for what stands on the field."""
        heli = self.heli
        if not all(map(math.isfinite, (*heli.pos, *heli.vel, *heli.rates))):
            return 'The model diverged'
        why = self.collider.knock() or (self.n % LOOK_EVERY == 0 and self.collider.strike())
        if why:
            return why
        if heli.on_ground and not was_on_ground and self.fall_speed > HARD_LANDING:
            return 'Hard landing, %.1f m/s' % self.fall_speed
        self.fall_speed = heli.vel[2]
        if heli.w > 0.15 * heli.nominal_w and heli.pos[2] > -(heli.rotor_radius + heli.hub_height):
            # lowest point of the tip path: hub, less the radius along the disk's slope
            up = body_to_earth(heli.q, (0.0, 0.0, -1.0))
            hub = -heli.pos[2] - up[2] * (heli.hub_height - heli.cg_height)
            if hub < heli.rotor_radius * math.sqrt(max(0.0, 1.0 - up[2] ** 2)):
                return 'The blades hit the ground'
        return None

    def step(self):
        heli, n = self.heli, self.n
        if n % RC_EVERY == 0:
            rc = self.rc_frame()
            self.fw.send(hb.MSP_SET_RAW_RC, struct.pack('<8H', *rc))
            if self.fw.radio:            # with a radio the firmware takes these, and not those over MSP
                self.link.exchange(self.fw.radio, rc, RC_EVERY * DT, n % STATUS_EVERY == 0)
            if self.fw.gps:
                self.gps.exchange(self.fw.gps, self.t, heli)
            elif self.gps:
                self.gps.exchange_msp(self.fw.send, self.t, heli)
            if n % STATUS_EVERY == 0:
                self.fw.send(hb.MSP_STATUS)
            for cmd, payload in self.replies.feed(self.fw.receive()):
                self.reply(cmd, payload)
        # The firmware works on this state while the model computes the next one, with the
        # outputs of the step before: one gyro cycle (0.25 ms) more delay than heli_bridge's
        # strict alternation, for close to half the time per step.
        if self.crash:
            # The firmware sees a heli at rest, not the tumbling wreck: its controller runs disarmed
            # too, and the I terms from that would still tilt the swashplate at the next take-off.
            rates, accel, q, vel = REST
        else:
            rates, accel, q, vel = heli.rates, heli.specific_force, heli.q, heli.vel
        gyro, force = self.sensors.step(DT, rates, accel, heli.w)
        self.fdm.sendto(struct.pack(
            '<28d', self.t, *gyro, *force, *q, *vel, heli.pos[0], heli.pos[1], -heli.altitude,
            heli.motor_rpm * heli.motor_poles / 2, heli.tail_rpm * 6 if heli.tail_motor else 0, 0, 0,
            101325.0 * (1 - 2.25577e-5 * heli.altitude) ** 5.25588, 3.3, 40.0, 8.0, 5.0, heli.vbat, heli.ibat),
            ('127.0.0.1', hb.FDM_PORT))
        self.n += 1
        self.advance()
        try:
            d = self.out.recv(256)
        except (socket.timeout, ConnectionError):
            self.timeouts += 1
            return False
        if len(d) >= 68 and not self.crash:
            motor = struct.unpack_from('<4f', d, 0)
            self.pulses = self.servos.step(DT, struct.unpack_from('<8f', d, 16), (heli.w / heli.nominal_w) ** 2)
            roll, pitch, yaw, coll = self.fw.swash.decode(self.pulses)
            self.ctrl = (motor[0], roll, pitch, motor[1] if heli.tail_motor else yaw, coll)
            heli.tail_throttle = motor[1]
        return True

    def advance(self):
        """The model, one step further: wind, the flight itself or the wreck."""
        heli = self.heli
        if self.wind.speed or self.wind.gust:
            rel = math.dist(heli.vel, heli.wind_e)
            heli.wind_e = self.wind.step(DT, max(heli.altitude, 0.0), rel)
        if self.n % LOOK_EVERY == 0:
            self.collider.look()
        if self.crash:
            heli.w = 0.0                 # the rotor is gone; what is left falls and slides
            heli.step(DT, 0.0, 0.0, 0.0, 0.0, 0.0)
            if self.t - self.crash[1] > (AUTO_CRASH_TIME if self.switches[4] else CRASH_TIME):
                self.reset(self.crash[0])
            return
        was_on_ground = heli.on_ground
        heli.step(DT, *self.ctrl)
        if self.rearm == 'spin':
            self.spin()
        why = self.check_crash(was_on_ground)
        if why == 'The model diverged':
            self.reset(why)
        elif why:
            self.crash = (why, self.t)
            self.rearm = None
            heli.rates = [0.3 * r for r in heli.rates]
            if self.collider.in_leaves():
                heli.vel = [0.2 * v for v in heli.vel]           # the branches catch most of it

    def reply(self, cmd, payload):
        if cmd != hb.MSP_STATUS or len(payload) < 21:
            return
        modes = struct.unpack_from('<I', payload, 6)[0]
        flags = struct.unpack_from('<I', payload, 17)[0]
        names = hb.ARMING_FLAG_NAMES
        self.status = (modes & 1, [names[b] if b < len(names) else str(b) for b in range(32) if flags >> b & 1])
        if self.rearm and not self.crash:
            self.arm_again()

    def state(self, fc, speed, paused):
        """One state for the page. Along the runway, right of it, up (CG height)."""
        heli = self.heli
        r3 = lambda v: [round(x, 3) for x in v]
        roll, pitch, yaw = euler(heli.q)
        soc = max(0.0, 1.0 - heli.used_ah / heli.pack_capacity())
        armed, blockers = self.status or (0, None)      # None: the firmware has not said yet
        return {
            't': round(self.t, 4), 'heli': self.craft.name,
            'pos': [round(heli.pos[0], 4), round(heli.pos[1], 4), round(-heli.pos[2], 4)],
            'vel': r3((heli.vel[0], heli.vel[1], -heli.vel[2])),
            'q': [round(x, 5) for x in heli.q],           # body FRD -> along, right, down
            'att': r3((roll, pitch, yaw)),
            'height': round(heli.altitude, 2),
            'air': round(math.dist(heli.vel, heli.wind_e), 2),
            'wind': r3(heli.wind_e[:2]), 'windLevel': self.wind_level,
            'g': round(-heli.specific_force[2] / 9.80665, 2),
            'rpm': round(heli.rotor_rpm), 'thr': round(self.ctrl[0], 3),
            'coll': round(self.ctrl[4], 3), 'cyc': r3(self.ctrl[1:3]), 'tail': round(self.ctrl[3], 3),
            'disc': [round(x, 4) for x in heli.tpp], 'coning': round(getattr(heli, 'coning', 0.02), 4), 'thrust': round(heli.n, 2),
            'volts': round(heli.vbat, 2), 'amps': round(heli.ibat, 1), 'soc': round(soc, 3),
            'fc': fc, 'armed': bool(armed), 'blockers': blockers, 'disarmFirst': self.must_disarm,
            'crash': self.crash[0] if self.crash else None,
            'resets': self.resets, 'why': self.reset_why, 'again': self.again, 'rearming': self.rearm is not None,
            'speed': round(speed, 2), 'paused': paused,
            'gps': self.gps and [int(self.gps.fixed), self.gps.in_use],       # fix, satellites in use
        }


class Understudy:
    """Stands in for the firmware in the rehearsal: a 120 degree swash, answers as the firmware's,
    and a pilot who keeps the heli level."""
    radio = None
    exited = False

    def __init__(self, sim):
        self.sim = sim
        self.out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        # some servos reversed, as on most helis
        self.swash = Swash([dict(mid=1500, rneg=500, rpos=500, flags=SERVO_FLAG_REVERSED * (i % 2)) for i in range(4)],
                           (0, TAIL_MODE_VARIABLE + bool(sim.heli.tail_motor), 0, 0, SWASH_120) + (0,) * 10, (1.0,) * 4)
        self.gps, self.other_end = socket.socketpair() if sim.gps else (None, None)      # the receiver's serial port
        if self.gps:
            self.gps.setblocking(False)
        self.asked = False
        self.throttle = 0.0

    def send(self, cmd, payload=b''):
        self.asked = self.asked or hb.msp_frame(cmd, payload)[4] == hb.MSP_STATUS

    def receive(self):
        if not self.asked:
            return b''
        self.asked = False
        payload = bytes(6) + struct.pack('<I', 1) + bytes(12)
        return b'$M>' + bytes([len(payload), hb.MSP_STATUS]) + payload + b'\0'

    def fly(self, bank, nose, climb):
        """Sends the outputs for the next step. bank, nose up: rad; climb: m/s."""
        heli = self.sim.heli
        roll, pitch, _ = euler(heli.q)
        p, q, r = heli.rates
        limit = lambda x: max(-0.3, min(0.3, x))
        self.throttle = max(0.0, min(1.0, self.throttle + 0.5 * DT, 0.5 + 8.0 * (1.0 - heli.w / heli.nominal_w)))
        x, y = limit(0.3 * (bank - roll) - 0.06 * p), -limit(0.3 * (nose - pitch) - 0.06 * q)
        coll = heli.coll_hover * max(-1.0, min(2.0, 1.0 + 0.3 * (climb + heli.vel[2])))
        yaw = max(0.0, min(0.6, 0.17 - 0.3 * r)) if heli.tail_motor else max(-0.6, min(0.6, 0.3 * r - 0.17))
        servos = [a * x + b * y + c * coll for a, b, c in self.swash.matrix] + [yaw]
        pulses = [round(1500 + 500 * (-v if i % 2 else v)) for i, v in enumerate(servos)]
        self.out.sendto(struct.pack('<4f8f20x', self.throttle, yaw, 0.0, 0.0, *pulses, 0.0, 0.0, 0.0, 0.0),
                        ('127.0.0.1', hb.OUTPUT_PORT))

    def close(self):
        for s in (self.out, self.gps, self.other_end):
            if s:
                s.close()


def rehearse(sim, hangar):
    """PyPy compiles what runs often, every way through it on its own, and the flight stutters while
    it does. So a twin of the simulator flies first, before the firmware boots: spool-up, take-off,
    every stick, a crash and the reset. A generator, so the page gets its states in between.
    The twin is built and not copied: what PyPy compiles is for objects that got their attributes
    in the same way, and a copy did not. Meanwhile PyPy compiles much sooner than it would: what
    comes up 200 times in the real flight comes up 10 times in this one."""
    if pypyjit:
        pypyjit.set_param('trace_eagerness=10,threshold=100,function_threshold=150')
    twin = Simulator(hangar.craft(sim.craft.name), gps=sim.gps and hangar.receiver(), sockets=(sim.out, sim.fdm))
    twin.fw = pilot = Understudy(twin)
    try:
        for wind in REHEARSALS:
            twin.set_wind(wind)
            twin.set_input(AT_REST, (0, 0, 1, 0, 0))
            start, resets, pilot.throttle = twin.n, twin.resets, 0.0
            if twin.gps and resets:              # searches the sky in the first flight, has its fix in the second
                for c in twin.gps.channels:
                    c.valid_until = math.inf
            while twin.resets == resets and twin.n - start < 15.0 / DT:
                t = (twin.n - start) * DT
                if twin.n % RC_EVERY == 0:
                    twin.set_input((0.3 * math.sin(3 * t), 0.3 * math.sin(2 * t), 0.0, 0.2), (1, 2, 1, 0, 1))
                if t > 1.5 and not twin.crash:
                    twin.heli.w = max(twin.heli.w, 0.95 * twin.heli.nominal_w)       # the rest of the spool-up is the same
                lean = 0.35 if t > 3.5 else 0.0
                climb = 0.0 if t < 2.0 else 1.5 if t < 5.0 else 0.0 if t < 8.0 else -10.0
                pilot.fly(lean * math.sin(3 * t) if t < 8.0 else 1.2, lean * math.sin(2 * t), climb)     # and over
                twin.step()
                if twin.n % (BATCH * PUBLISH_EVERY) == 0:
                    json.dumps(twin.state('ok', 1.0, False))
                if twin.n % 200 == 0:
                    yield twin
    finally:
        if pypyjit:
            pypyjit.set_param('default')
        pilot.close()
        sim.drain()


def show(sim, gui, *state):
    """Publishes a state, and the satellites if a page looks at them."""
    gui.publish(sim.state(*state))
    if sim.gps and gui.sky_wanted():
        gui.publish_sky(sim.gps.summary(sim.t))


def boot(sim, gui, hangar):
    """Get the model up to speed, then start the firmware. Not both at once, which would save a
    second: PyPy 8.1.1 crashes at times if it compiles the model while the firmware's thread runs."""
    if pypyjit:
        for _ in rehearse(sim, hangar):
            show(sim, gui, 'boot', 1.0, True)
    sim.fw.boot()


def fly(sim, gui, hangar, seconds=None):
    """The real-time loop, until Ctrl-C (or for `seconds` of wall time)."""
    start = time.perf_counter()
    due = start                          # when the next batch is due on the wall clock
    batch = 0
    paused_by_user = False
    speed, mark_wall, mark_n = 1.0, start, 0
    boot(sim, gui, hangar)
    while seconds is None or time.perf_counter() - start < seconds:
        for name, value in gui.take_commands():
            if name == 'reset':
                sim.reset('user')
            elif name == 'wind':
                sim.set_wind(value)
            elif name == 'pause':
                paused_by_user = not paused_by_user
            elif name == 'heli' and value != sim.craft.name:
                sim.fw.shutdown()
                sim.change(hangar.craft(value))
                gui.config = hangar.page_config(sim.craft)
                print('%s at %d rpm. Configuration: %s' % (sim.craft.title, sim.craft.rpm, sim.fw.rundir), flush=True)
                paused_by_user = False
                want = sim.link.rate()
                if want and not radio_link.rate_fits(sim.fw.radio_configured, want):
                    sim.fw.radio_rate = want
                boot(sim, gui, hangar)
            elif name == 'defaults' and value == sim.craft.name:      # not one that another page changed to
                sim.fw.shutdown()
                sim.fw = sim.craft.fw = sim.fw.again(sim.link.rate())
                sim.fw.forget()
                sim.rebooted()
                sim.reset('defaults')
                paused_by_user = False
                sim.fw.boot()
        fw = sim.fw
        want = sim.link.rate() if fw.ready else None
        if want and sim.status and not radio_link.rate_fits(fw.radio_configured, want):
            # a radio's telemetry is a setting of the firmware: it restarts once
            sim.link.setup = 'wait' if sim.heli.on_ground and not sim.status[0] else 'land'
            if sim.link.setup == 'wait':
                sim.fw.shutdown()
                fw = sim.fw = sim.craft.fw = sim.fw.again(want)
                sim.rebooted()
                print('telemetry for the radio, %d bytes/s: the firmware restarts' % want, flush=True)
                fw.boot()
        elif want:
            sim.link.setup = 'ok'
        if fw.error:
            show(sim, gui, 'error', speed, True)
            raise RuntimeError(fw.error)
        if fw.ready and fw.exited:
            print('the firmware rebooted, starting it again')
            sim.rebooted()
            fw.boot()
        pilot = gui.pilot_input()
        absent = pilot is None or pilot[0] > INPUT_TIMEOUT
        if not absent:
            sim.set_input(*pilot[1:])
        elif sim.heli.on_ground:
            sim.nobody()
        # Nobody at the sticks with the heli in the air: stop the clock. On the ground it
        # keeps running, so the Configurator stays connected.
        paused = paused_by_user or (absent and not sim.heli.on_ground)
        if not fw.ready or paused:
            show(sim, gui, 'ok' if fw.ready else 'boot', speed, paused)
            time.sleep(0.02)
            due = mark_wall = time.perf_counter()
            mark_n = sim.n
            continue
        for _ in range(BATCH):
            if not sim.step() and fw.exited:
                break
        batch += 1
        if batch % PUBLISH_EVERY == 0:
            show(sim, gui, 'ok', speed, False)
        now = time.perf_counter()
        if now - mark_wall >= 1.0:
            speed = (sim.n - mark_n) * DT / (now - mark_wall)
            mark_wall, mark_n = now, sim.n
        due += BATCH * DT
        if due > now:
            time.sleep(due - now)
        elif now - due > MAX_LAG:
            due = now                    # too slow: run late rather than rush to catch up


def commands_for(setup, heli, rpm, extra=()):
    """The CLI commands of a heli's first configuration (as heli_bridge.main sets it up)."""
    cmds = load_dump(setup['dump']) if setup.get('dump') else ['set motor_poles = %d' % heli.motor_poles]
    if heli.tail_motor and not setup.get('dump'):
        cmds += ['set tail_rotor_mode = MOTORIZED']
    cmds += ['feature -RX_SERIAL', 'feature RX_MSP', 'map AETRC123',
             # as the Configurator would leave them: calibrated (the model's sensor has no offset), named
             'set acc_calibration = 0,0,0,1', 'set name = %s' % setup.get('craft_name', setup['name'])[:16],     # the firmware's limit
             'aux 0 0 0 1700 2100 0 0', 'aux 1 1 1 1700 2100 0 0', 'aux 2 53 2 1700 2100 0 0']
    # rescue collectives in proportion to the hover collective, as heli_bridge --rescue
    hover = round(1000 * heli.coll_hover)
    cmds += ['set rescue_mode = CLIMB', 'set rescue_climb_collective = %d' % round(hover * 600 / 440),
             'set rescue_hover_collective = %d' % round(hover * 450 / 440)]
    if not setup.get('dump'):
        cmds += ['set main_rotor_gear_ratio = 1000,%d' % round(heli.gear * 1000)]
    if setup.get('tune'):
        with open(setup['tune']) as f:
            cmds += [ln.strip() for ln in f if ln.strip() and not ln.startswith('#')]
    cmds += setup.get('cli', [])
    cmds += ['feature GOVERNOR', 'set gov_mode = ELECTRIC', 'set gov_headspeed = %d' % rpm]
    return cmds + list(extra)


def shape_of(heli, setup):
    """What the page draws. The fitted helis have no geometry of their own: they wear the
    airframe that is closest, at their size."""
    if hasattr(heli, 'airframe'):
        return heli.airframe
    if setup.get('shape'):
        return read_airframe(setup['shape'])
    if heli.tail_motor:
        return read_airframe('stratos200')
    return read_airframe('fbl500' if heli.rotor_radius < 0.65 else 'fbl700')


ALIASES = {'stratos200': 'bo105_200'}     # the preset's name: that heli wears the fuselage


def claim(folder):
    """The folder with the configurations for this simulator alone: a second one would write to the
    same settings, or delete them (--fresh). -> an open file, to keep until the end; None: taken."""
    os.makedirs(folder, exist_ok=True)
    f = open(os.path.join(folder, 'in-use'), 'a')
    try:
        if os.name == 'nt':
            import msvcrt
            f.seek(0)
            msvcrt.locking(f.fileno(), msvcrt.LK_NBLCK, 1)
        else:
            import fcntl
            fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        f.close()
        return None
    return f


class Craft:
    """One heli ready to fly: its model, its firmware and what the two need."""

    def __init__(self, name, setup, elf, a, own=None):
        """a: the command line. own: the same for the heli it names, whose headspeed and extra
        commands it gives; None for the others."""
        self.name, self.title, self.setup = name, setup['name'], setup
        # frame signs as heli_bridge.main: the mixer's pitch and yaw are opposite to FRD
        self.heli = load_model(setup['model'], sign_roll=1.0, sign_pitch=-1.0, sign_yaw=-1.0,
                               **setup.get('args', {}))
        self.rpm = (own and own.headspeed) or setup.get('rpm') or round(self.heli.nominal_w * 60 / (2 * math.pi))
        rundir = os.path.abspath(os.path.join(a.dir, name))
        os.makedirs(rundir, exist_ok=True)
        self.fw = Firmware(elf, rundir, commands_for(setup, self.heli, self.rpm, own.cli if own else ()))
        self.fw.with_gps = bool(a.gps)
        self.servos = Servos(a.servos)
        self.sensors = Sensors(a.gyro_chip, a.vibration, gear_ratio=self.heli.gear)


class Hangar:
    """The helis the page can choose from."""

    def __init__(self, elf, a, place=gnss.PLACE):
        self.elf, self.a = elf, a
        self.configurator = None         # the address it opens at, once it is served
        self.receiver = lambda: a.gps and gnss.Receiver(place, systems=a.gps)        # a new GPS receiver

    def craft(self, name):
        if name == self.first_name:
            return Craft(name, self.first_setup, self.elf, self.a, self.a)
        return Craft(name, HELIS[name], self.elf, self.a)

    def first(self):
        """The heli of the command line; ValueError if there is none like it."""
        spec = ALIASES.get(self.a.heli, self.a.heli)
        if spec not in HELIS and resolve(spec) is None:
            raise ValueError('no heli or parameter file %s (helis: %s)' % (spec, ', '.join(HELIS)))
        self.first_name = os.path.splitext(os.path.basename(spec))[0]
        self.first_setup = HELIS.get(spec) or dict(name=os.path.basename(spec), model=spec)
        craft = self.craft(self.first_name)
        if self.a.fresh or self.a.headspeed or self.a.cli:
            craft.fw.forget()            # now only: coming back to it keeps what was changed since
        return craft

    @property
    def choices(self):
        """What the page may ask for."""
        return [n for n, h in HELIS.items() if h.get('size') or n == self.first_name] + (
            [] if self.first_name in HELIS else [self.first_name])

    def page_config(self, craft):
        """What the page needs to draw the heli and to place the pilot."""
        heli, shape = craft.heli, shape_of(craft.heli, craft.setup)
        size = heli.rotor_radius
        setups = {**HELIS, self.first_name: self.first_setup}
        return {
            'airframe': shape, 'scale': size / shape['main_rotor']['radius'],
            'cg': list(getattr(heli, 'cg', (0.0, 0.0, heli.cg_height))),
            'heli': craft.name, 'name': craft.title, 'rpm': craft.rpm, 'radius': size,
            'tailMotor': bool(heli.tail_motor),
            'blades': shape['main_rotor']['blades'], 'gear': heli.gear,
            # behind the heli (tail-in), further away for a bigger one
            'pilot': {'along': -(3.0 + 7.0 * size), 'side': 0.0},
            'pypy': sys.implementation.name == 'pypy', 'windLevels': list(WINDS),
            'helis': [{'id': n, 'name': setups[n]['name'], 'size': setups[n].get('size', ''), 'kind': setups[n].get('kind', 'sport'),
                       'about': setups[n].get('about', '')} for n in self.choices],
            'gps': bool(self.a.gps),
            'configurator': {'url': self.configurator, 'address': 'tcp://127.0.0.1:%d' % hb.uart_port(2)},
        }


def main():
    ap = argparse.ArgumentParser(description='Fly the heli model by hand on the Rotorflight SITL.')
    ap.add_argument('elf', help='rotorflight_SITL.elf (make TARGET=SITL in the firmware)')
    ap.add_argument('--heli', default='fbl700', metavar='HELI|FILE',
                    help='at the start; the page changes it. %s, or a model parameter file (heli_model.load_model)' % ', '.join(HELIS))
    ap.add_argument('--headspeed', type=int, metavar='RPM', help='governor headspeed instead of the heli\'s own')
    ap.add_argument('--wind', choices=sorted(WINDS), default='off', help='at the start; the page changes it in flight')
    ap.add_argument('--servos', choices=sorted(SERVO_TYPES), default='ideal', help='servo dynamics (servos.py)')
    ap.add_argument('--vibration', metavar='HELI', help='rotor vibration on the gyro (as heli_bridge.py)')
    ap.add_argument('--gyro-chip', metavar='CHIP', help='gyro and accelerometer noise (as heli_bridge.py)')
    ap.add_argument('--gps', default=','.join(gnss.SYSTEMS), metavar='SYSTEMS',
                    help='the satellites its GPS receiver uses (%(default)s), or off')
    ap.add_argument('--location', default='%g,%g,%g' % gnss.PLACE, metavar='LAT,LON,HEIGHT',
                    help='where the flying field is, deg and m above sea level: which satellites are over it (%(default)s)')
    ap.add_argument('--cli', action='append', default=[], metavar='COMMAND',
                    help='extra CLI command for the first configuration (repeatable)')
    ap.add_argument('--dir', metavar='DIR', default=WORK, help='where every heli keeps its configuration, in DIR/<heli> (default work/)')
    ap.add_argument('--fresh', action='store_true', help='throw the stored configuration away and start over')
    ap.add_argument('--configurator', metavar='URL', default=CONFIGURATOR,
                    help='web build of the Configurator that the page opens (%(default)s)')
    ap.add_argument('--port', type=int, default=DEFAULT_PORT + hb.PORT_OFFSET, help='of the page (%(default)s)')
    ap.add_argument('--no-pypy', action='store_true', help='stay on this Python even if there is a PyPy')
    ap.add_argument('--no-browser', action='store_true', help='do not open the page')
    ap.add_argument('--seconds', type=float, help=argparse.SUPPRESS)          # for the tests
    a = ap.parse_args()
    if not a.no_pypy:
        use_pypy()

    try:
        a.gps = gnss.parse_systems(a.gps) if a.gps != 'off' else None
        place = gnss.parse_place(a.location)
    except ValueError as e:
        ap.error(str(e))
    elf = os.path.abspath(a.elf)
    if not os.path.isfile(elf):
        ap.error('no such file: %s' % elf)
    lock = claim(a.dir)
    if not lock:
        ap.error('another simulator uses %s: end that one, or give this one its own --dir' % os.path.abspath(a.dir))
    hangar = Hangar(elf, a, place)
    try:
        craft = hangar.first()
    except (ValueError, TypeError) as e:
        ap.error('--heli: %s' % e)
    radio = radio_link.RadioLink()
    gui = GuiServer(hangar.page_config(craft),
                    {'reset': None, 'pause': None, 'wind': tuple(WINDS), 'heli': tuple(hangar.choices),
                     'defaults': tuple(hangar.choices)}, port=a.port, radio=radio)
    gui.start()
    print('%s at %d rpm. Flying field: %s' % (craft.title, craft.rpm, gui.url))
    print('Configurator: tcp://127.0.0.1:%d. Configuration: %s. Ctrl-C ends.'
          % (hb.uart_port(2), craft.fw.rundir), flush=True)
    sim = Simulator(craft, a.wind, radio, hangar.receiver())
    configurator = WebConfigurator(os.path.join(a.dir, 'configurator'), hb.uart_port(2),
                                   lambda: sim.fw.ready and not sim.fw.exited, gui.port + 1, a.configurator)
    configurator.start()
    hangar.configurator = configurator.url
    gui.config = hangar.page_config(craft)
    if not a.no_browser:
        webbrowser.open(gui.url)
    raise_priority()
    code = 0
    try:
        fly(sim, gui, hangar, a.seconds)
    except KeyboardInterrupt:
        pass
    except RuntimeError as e:
        print('ERROR:', e)
        code = 1
    finally:
        sim.fw.shutdown()
        gui.stop()
        lock.close()
    print('%.0f s flown, %d steps without reply' % (sim.t, sim.timeouts))
    return code


if __name__ == '__main__':
    sys.exit(main())
