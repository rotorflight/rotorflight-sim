"""The parts of the flight simulator (heli/fly.py) that need no firmware: its process, and the
folder with the settings."""
import os
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest import mock

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'heli'))
import fly  # noqa: E402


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
