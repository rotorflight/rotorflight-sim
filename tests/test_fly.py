"""The parts of the flight simulator (heli/fly.py) that need no firmware: its process, and the
folder with the settings."""
import glob
import json
import os
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import types
import unittest
from unittest import mock

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'heli'))
import fly  # noqa: E402
import gui_server  # noqa: E402
import settings  # noqa: E402


class CarriedOver(unittest.TestCase):
    """What heli/settings.py makes of a CLI dump (with a firmware: settings_check.py)."""
    DUMP = """# dump all\r
batch start\r
board_name SITL\r
# master\r
set acc_calibration = 0,0,0,1\r
profile 0\r
# profile 0\r
set pitch_p_gain = 77\r
profile 1\r
set pitch_p_gain = 50\r
profile 1\r
save\r
# """

    def test_a_setting_counts_per_profile(self):
        mine = settings.parse(self.DUMP)
        self.assertEqual(mine[0], ('', 'set acc_calibration = 0,0,0,1'))
        self.assertFalse(settings.untouched(mine))
        self.assertEqual(settings.missing(mine, mine), [])
        swapped = settings.parse(self.DUMP.replace('= 77', '= 1').replace('= 50', '= 77'))
        self.assertEqual(settings.missing(mine, swapped), [('profile 0', 'set pitch_p_gain = 77'), ('profile 1', 'set pitch_p_gain = 50')])

    def test_defaults_are_seen(self):
        self.assertTrue(settings.untouched(settings.parse(self.DUMP.replace('0,0,0,1', '0,0,0,0'))))


class Bodies(unittest.TestCase):
    """The modelled bodies that airframes name (gui/js/models.js)."""

    def test_every_model_is_there_and_has_its_parts(self):
        found = 0
        for path in glob.glob(os.path.join(os.path.dirname(fly.__file__), 'airframes', '*.json')):
            with open(path) as f:
                name = json.load(f)['shape'].get('model')
            if not name:
                continue
            found += 1
            glb = os.path.join(gui_server.GUI_DIR, 'assets', 'helis', name + '.glb')
            with open(glb, 'rb') as f:
                magic, version, size, length, kind = struct.unpack('<4sIII4s', f.read(20))
                nodes = {n.get('name') for n in json.loads(f.read(length))['nodes']}
            self.assertEqual((magic, version, size, kind), (b'glTF', 2, os.path.getsize(glb), b'JSON'))
            self.assertLessEqual({'canopy', 'static'}, nodes)
            self.assertIn('.glb', gui_server.CONTENT_TYPES)
        self.assertGreater(found, 0)


class Boot(unittest.TestCase):
    """A firmware that is put away while it still boots."""

    def boot(self, seconds, patience):
        """shutdown() during the first start, which takes this long -> (names started, s it took)"""
        started = []

        def start_sitl(elf, rundir, name, lockstep):
            started.append(name)
            running.set()
            self.proc = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(%f)' % seconds])
            return self.proc, open(os.devnull)

        running = threading.Event()
        with tempfile.TemporaryDirectory() as d, mock.patch.object(fly.hb, 'start_sitl', start_sitl):
            fw = fly.Firmware('elf', d, [])
            fw.patience = patience
            fw.boot()
            self.assertTrue(running.wait(5))
            start = time.monotonic()
            fw.shutdown()
            self.assertFalse(fw._thread.is_alive() or fw.ready or os.path.exists(fw.configured))
        self.assertIsNotNone(self.proc.poll())
        return started, time.monotonic() - start

    def test_nothing_starts_after_shutdown(self):
        self.assertEqual(self.boot(1.0, 20.0)[0], ['defaults'])

    def test_one_that_hangs_is_killed(self):
        started, took = self.boot(60.0, 0.2)
        self.assertEqual(started, ['defaults'])
        self.assertLess(took, 10.0)


class Rehearsal(unittest.TestCase):
    """The flight that PyPy compiles the simulator in, before the first real one."""

    def test_a_twin_flies_crashes_and_leaves_the_simulator_alone(self):
        with tempfile.TemporaryDirectory() as folder, mock.patch('fly.REHEARSALS', ('light',)):
            args = types.SimpleNamespace(dir=folder, heli='m7r', gps=('GPS',), servos='ideal', gyro_chip=None, vibration=None,
                                         fresh=False, headspeed=None, cli=[])
            hangar = fly.Hangar('no.elf', args)
            sim = fly.Simulator(hangar.first(), gps=hangar.receiver())
            self.addCleanup(sim.out.close)
            self.addCleanup(sim.fdm.close)
            before = list(sim.heli.pos), sim.heli.w, sim.n, sim.timeouts, sim.resets, sim.gps.epoch
            height, whys = 0.0, set()
            for twin in fly.rehearse(sim, hangar):
                height = max(height, twin.heli.altitude)
                whys.add(twin.crash and twin.crash[0])
            self.assertGreater(height, 2.0)                      # it took off ...
            self.assertEqual(len(whys), 2, whys)                 # ... and crashed, once
            self.assertEqual((twin.resets, twin.timeouts), (1, 0))
            self.assertEqual(before, (list(sim.heli.pos), sim.heli.w, sim.n, sim.timeouts, sim.resets, sim.gps.epoch))
            sim.out.settimeout(0.05)
            self.assertRaises(socket.timeout, sim.out.recv, 256)      # nothing left for the firmware's turn


class GpsSetup(unittest.TestCase):
    """How the firmware gets the position, over several firmwares in one folder."""

    def setup(self, fw, finds, changed=False, ends=False):
        """-> the CLI sessions it took; finds: what the probe of this firmware says; changed: the pilot
        has other settings; ends: and the firmware does not run with them"""
        sessions = []
        fw._cli, fw._start, fw._end = sessions.append, lambda *_: None, lambda: None
        fw._gps_changed, fw._ended_itself = lambda: changed, lambda: ends
        with mock.patch.object(fly.gnss, 'provider_for', lambda port: finds):
            if not fw.gps_configured:
                fw._configure_gps()
        self.assertTrue(fw.gps_configured)
        self.assertEqual(fw.gps_provider, finds)
        return sessions

    def test_every_firmware_is_looked_at_once(self):
        uart, msp = fly.gnss.firmware_commands(), fly.gnss.firmware_commands('MSP')
        with tempfile.TemporaryDirectory() as d:
            old, new = (os.path.join(d, name) for name in ('old.elf', 'new.elf'))
            for name in (new, old):
                open(name, 'w').close()
            os.utime(old, (1e9, 1e9))                    # built long before
            for elf, finds, sessions in ((new, 'UBLOX', [uart]), (new, 'UBLOX', []), (old, 'MSP', [uart, msp]), (old, 'MSP', []),
                                         (new, 'UBLOX', [uart])):
                self.assertEqual(self.setup(fly.Firmware(elf, d, []), finds), sessions)

    def test_what_the_pilot_changed_stays(self):
        uart = fly.gnss.firmware_commands()
        with tempfile.TemporaryDirectory() as d:
            one, two, three = (os.path.join(d, name) for name in ('1.elf', '2.elf', '3.elf'))
            for name in (one, two, three):
                open(name, 'w').close()
            self.assertEqual(self.setup(fly.Firmware(one, d, []), 'UBLOX'), [uart])
            self.assertEqual(self.setup(fly.Firmware(two, d, []), 'UBLOX', changed=True), [])
            # not if the firmware ends with it: the simulator would not start any more
            self.assertEqual(self.setup(fly.Firmware(three, d, []), 'UBLOX', changed=True, ends=True), [uart])


class Settings(unittest.TestCase):

    def test_one_simulator_per_folder(self):
        with tempfile.TemporaryDirectory() as d:
            folder = os.path.join(d, 'work')
            first = fly.claim(folder)
            self.assertIsNotNone(first)
            self.assertIsNone(fly.claim(folder))
            first.close()
            again = fly.claim(folder)
            self.assertIsNotNone(again)
            again.close()


if __name__ == '__main__':
    unittest.main()
