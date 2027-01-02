#!/usr/bin/env python3
"""The GNSS simulation (heli/gnss.py): orbits, geometry, reception on a heli, and the receiver's protocol.

    python3 -m unittest tests.test_gnss
"""
import datetime
import math
import os
import struct
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'heli'))
import gnss  # noqa: E402
from obstacles import Cylinder, Prism, read_field, solids_of  # noqa: E402

START = datetime.datetime(2027, 1, 2, 12)
# Satellites and where they are a day later, by SGP4 (the sgp4 package, rotated by the same sidereal time), m
SGP4 = (
    (['BDS', 20, '2027-01-01T05:00:47', 1.86230423, 0.0007299, 56.8674, 56.614, 330.4619, 29.5485], (-8914890, -12623091, 23243076)),
    (['BDS', 6, '2027-01-01T00:01:20', 1.00283867, 0.00305749, 58.9663, 35.6187, 237.5817, 306.8797], (-18614798, 37671699, 4332198)),
    (['GAL', 11, '2026-12-31T12:39:30', 1.70475611, 0.00033124, 56.9142, 336.3967, 335.6541, 24.3207], (10721140, 25617420, 10220104)),
    (['GLO', 7, '2027-01-01T09:59:48', 2.13102482, 0.0022476, 65.3974, 66.2715, 236.9518, 262.8264], (-4124777, 14709176, -20400587)),
    (['GPS', 5, '2027-01-01T02:34:26', 2.00570454, 0.00481463, 56.3167, 19.6913, 85.7577, 312.2999], (5797307, 22719168, -12620628)),
)


def turned(roll=0.0):
    return math.cos(roll / 2), math.sin(roll / 2), 0.0, 0.0


class Flight:
    """A receiver on a heli that somebody else moves."""

    def __init__(self, seed=1, hot=True, period=0.2, **kw):
        kw.setdefault('at', (-0.35, 0.0, 0.0))
        kw.setdefault('rotor', ((0.0, 0.0, -0.2), 0.79, 0.124))
        self.r = gnss.Receiver(utc=START, seed=seed, hot=hot, **kw)
        self.t, self.sent = 0.0, b''

    def fly(self, seconds, height=15.0, roll=0.0, north=0.0, climb=0.0, rate=0.0):
        """-> one (in use, mean dB-Hz, error, speed error) per epoch"""
        rows, epoch = [], self.r.epoch
        for k in range(round(seconds * 100)):
            s = k * 0.01
            z = -height - (climb / 1.5) * math.sin(1.5 * s)
            vz = -climb * math.cos(1.5 * s)
            self.sent += self.r.step(self.t, (north * s, 0.0, z), (north, 0.0, vz), turned(roll + rate * s), (rate, 0.0, 0.0))
            if self.r.epoch != epoch:
                epoch = self.r.epoch
                heard = [c.cn0 for c in self.r.channels if c.locked]
                rows.append((self.r.in_use, sum(heard) / max(1, len(heard)), self.r.error(),
                             math.dist(self.r.velocity, self.r.truth[1]) if self.r.fixed else None))
            self.t += 0.01
        return rows


def mean(values):
    values = list(values)
    return sum(values) / len(values)


class Orbits(unittest.TestCase):

    def test_against_sgp4(self):
        field = gnss.Field()
        for row, reference in SGP4:
            a, b = (field.local(p) for p in (gnss.Satellite(row, START).position(86400.0), reference))
            cosine = sum(x * y for x, y in zip(a, b)) / math.hypot(*a) / math.hypot(*b)
            self.assertLess(math.degrees(math.acos(min(1.0, cosine))), 0.15, row[:2])

    def test_all_systems_are_there(self):
        rows = gnss.read_orbits()
        for system, least in (('GPS', 28), ('GAL', 22), ('BDS', 30), ('GLO', 20)):
            self.assertGreaterEqual(sum(r[0] == system for r in rows), least, system)
        self.assertEqual(len({tuple(r[:2]) for r in rows}), len(rows))

    def test_geostationary_ones_stand_still(self):
        sats = [s for s in (gnss.Satellite(r, START) for r in gnss.read_orbits()) if s.geostationary]
        self.assertGreaterEqual(len(sats), 3)
        for s in sats:                                       # a few degrees up and down: their orbits are tilted a little
            self.assertLess(math.dist(s.position(0.0), s.position(43200.0)), 6e6)

    def test_geodetic_round_trip(self):
        for lat, lon, h in ((50.5, 9.95, 950.0), (-33.9, 151.2, 20.0), (0.0, -78.0, 2800.0), (78.0, 15.0, 0.0)):
            a, b, c = gnss.geodetic(*gnss.ecef(math.radians(lat), math.radians(lon), h))
            self.assertAlmostEqual(math.degrees(a), lat, 8)
            self.assertAlmostEqual(math.degrees(b), lon, 8)
            self.assertAlmostEqual(c, h, 2)

    def test_axes_of_the_field(self):
        field = gnss.Field()
        lat, lon, h = field.geodetic((1000.0, 500.0, -100.0))
        self.assertAlmostEqual((lat - gnss.PLACE[0]) * 111240, 1000, delta=5)
        self.assertAlmostEqual((lon - gnss.PLACE[1]) * 111320 * math.cos(math.radians(lat)), 500, delta=5)
        self.assertAlmostEqual(h - gnss.PLACE[2] - gnss.GEOID, 100, delta=0.2)


class Geometry(unittest.TestCase):

    def test_dop_of_a_known_sky(self):
        """One overhead, three at the horizon, 120 deg apart: PDOP is sqrt(3) by hand."""
        rows = [[0.0, 0.0, 1.0, 1.0]] + [[-math.cos(a), -math.sin(a), 0.0, 1.0] for a in (0.0, 2 * math.pi / 3, 4 * math.pi / 3)]
        _, q = gnss.solve(rows, [1.0] * 4, [0.0] * 4, 4)
        self.assertAlmostEqual(q[0][0], 2 / 3, 9)
        self.assertAlmostEqual(q[1][1], 2 / 3, 9)
        self.assertAlmostEqual(q[2][2], 4 / 3, 9)

    def test_no_solution_without_geometry(self):
        self.assertIsNone(gnss.solve([[0.0, 0.0, 1.0, 1.0]] * 5, [1.0] * 5, [0.0] * 5, 4))

    def test_more_systems_a_better_geometry(self):
        few, many = Flight(systems=('GPS',)), Flight()
        few.fly(10), many.fly(10)
        self.assertGreater(few.r.dops[0], 1.3 * many.r.dops[0])
        self.assertGreater(few.r.accuracy()[0], many.r.accuracy()[0])

    def test_the_error_is_what_the_receiver_says(self):
        """Over many receivers, whose slow errors all differ: position error against its estimate."""
        errors, estimates = [], []
        for seed in range(12):
            f = Flight(seed=seed, systems=('GPS', 'GAL'))
            f.fly(12)
            errors.append(f.r.error()[0])
            estimates.append(f.r.accuracy()[0])
        rms = math.sqrt(mean(e * e for e in errors))
        self.assertTrue(0.5 < rms / mean(estimates) < 2.5, '%.2f m, estimated %.2f m' % (rms, mean(estimates)))

    def test_speed_in_fast_flight(self):
        f = Flight()
        f.fly(5)
        rows = f.fly(10, north=30.0)
        self.assertLess(mean(r[3] for r in rows), 0.15)
        self.assertLess(max(math.hypot(*r[2]) for r in rows[20:]), 8.0)


class Reception(unittest.TestCase):
    """A heli's antenna looks up, and with the heli upside down at the ground."""

    def test_reflections_turn_the_polarisation(self):
        right, left, _ = gnss.reflection(1.0)                # straight down: all of it
        self.assertAlmostEqual(right, 0.0, 9)
        self.assertGreater(abs(left), 0.4)
        right, left, mirror = gnss.reflection(math.sin(math.radians(3)))      # grazing: hardly any
        self.assertGreater(abs(right), abs(left))
        self.assertGreater(mirror, 0.95)

    def test_pull(self):
        self.assertEqual(gnss.pull(0j, 1.0), 0.0)
        self.assertAlmostEqual(gnss.pull(0.5 + 0j, 1.0), 1 / 3)
        self.assertAlmostEqual(gnss.pull(-0.5 + 0j, 1.0), -1.0)
        self.assertEqual(gnss.pull(0.5 + 0j, 0.0), 0.0)       # beating fast: the stronger one wins
        self.assertEqual(gnss.pull(2.0 + 0j, 0.0), 1.0)

    def test_inverted(self):
        f = Flight()
        f.fly(10)
        up = f.fly(10)
        f.fly(5, roll=math.pi)
        over = f.fly(30, roll=math.pi)
        self.assertLess(mean(r[1] for r in over), mean(r[1] for r in up) - 8)            # dB
        self.assertLess(mean(r[0] for r in over), mean(r[0] for r in up) - 2)            # satellites
        self.assertLess(mean(abs(r[2][1]) for r in up), 6.0)
        self.assertGreater(mean(abs(r[2][1]) for r in over), 1.5 * mean(abs(r[2][1]) for r in up))      # height
        echo = lambda: mean(abs(c.echo) for c in f.r.channels if c.elevation > 20)
        inverted = echo()
        f.fly(10)
        self.assertGreater(inverted, 4 * echo())
        back = f.fly(5)
        self.assertGreater(mean(r[0] for r in back), mean(r[0] for r in up) - 2)
        self.assertLess(mean(abs(r[2][1]) for r in back), 7.0)

    def test_inverted_climbs_mislead_the_speed(self):
        """The reflections get longer as the heli climbs, and it follows those that are stronger."""
        f = Flight()
        f.fly(10)
        up = f.fly(10, climb=5.0)
        f.fly(5, roll=math.pi)
        over = f.fly(20, roll=math.pi, climb=5.0)
        self.assertLess(mean(r[3] for r in up), 0.2)
        self.assertGreater(mean(r[3] for r in over if r[3] is not None), 0.8)

    def test_it_survives_flips(self):
        f = Flight()
        f.fly(10)
        before = f.fly(5)
        rows = f.fly(6, rate=2 * math.pi)                     # one a second
        self.assertTrue(all(r[2] for r in rows))
        self.assertGreater(mean(r[0] for r in rows), 0.5 * mean(r[0] for r in before))

    def test_on_the_side_it_loses_one_half_of_the_sky(self):
        f = Flight()
        f.fly(10, roll=math.pi / 2)                           # right side down: the antenna looks right, east
        side = lambda east: mean(c.cn0 for c in f.r.channels if 20 < c.elevation < 60 and (math.sin(math.radians(c.azimuth)) > 0.5) == east
                                 and abs(math.sin(math.radians(c.azimuth))) > 0.5)
        self.assertGreater(side(True), side(False) + 8)

    def test_behind_the_hut(self):
        solids = solids_of(read_field())
        f = Flight(solids=solids)
        f.fly(3, height=0.5)
        self.assertLess(sum(c.blocked > 10 for c in f.r.channels if c.elevation > 5), 8)
        box = solids[0].box                                  # of the hut: right in front of it
        f = Flight(solids=solids)
        for _ in range(300):
            f.r.step(f.t, (0.5 * (box[0] + box[1]), box[2] - 0.5, -0.5), (0.0,) * 3, turned(), (0.0,) * 3)
            f.t += 0.01
        behind = [c for c in f.r.channels if 5 < c.elevation < 40 and abs(c.azimuth - 90) < 40]
        self.assertTrue(behind)
        self.assertTrue(all(c.blocked > 10 for c in behind), [(c.azimuth, c.elevation, c.blocked) for c in behind])


class Start(unittest.TestCase):

    def test_ephemeris_frames(self):
        self.assertEqual(gnss.ephemeris_ready(gnss.EPHEMERIS['GPS'], 0.0), 18.0)
        self.assertEqual(gnss.ephemeris_ready(gnss.EPHEMERIS['GPS'], 0.1), 36.0)      # the first part comes again at 30..36
        self.assertEqual(gnss.ephemeris_ready(gnss.EPHEMERIS['GLO'], 0.0), 8.0)

    def test_cold_and_hot(self):
        for hot, least, most in ((False, 15.0, 65.0), (True, 0.2, 4.0)):
            for seed in range(3):
                f = Flight(seed=seed, hot=hot, systems=('GPS',))
                f.fly(70 if not hot else 6, height=0.2)
                self.assertTrue(least < f.r.fixed_at < most, (hot, f.r.fixed_at))

    def test_same_seed_same_flight(self):
        a, b = Flight(seed=5), Flight(seed=5)
        self.assertEqual(a.fly(5), b.fly(5))


class Protocol(unittest.TestCase):

    def frames(self, data):
        out = []
        while data:
            i = data.find(b'\xb5\x62')
            if i < 0:
                break
            size = struct.unpack_from('<H', data, i + 4)[0]
            frame = data[i:i + 8 + size]
            self.assertEqual(gnss.ubx(frame[2], frame[3], frame[6:-2]), frame)
            out.append((frame[2], frame[3], frame[6:-2]))
            data = data[i + 8 + size:]
        return out

    def test_as_the_firmware_sets_it_up(self):
        f = Flight()
        f.fly(1)
        self.assertIn(b'$GNGGA,', f.sent)
        self.assertIn(b'$GNRMC,', f.sent)
        f.r.feed(f.t, b'$PUBX,41,1,0003,0001,115200,0*1E\r\n')
        nav5 = bytearray(36)
        nav5[0:2], nav5[12] = b'\xff\xff', 7
        commands = [(0x24, bytes(nav5))] + [(0x01, bytes([0xF0, n, 0])) for n in range(6)] + [
            (0x01, bytes([1, 7, 1])), (0x01, bytes([1, 0x35, 5])), (0x08, struct.pack('<3H', 200, 1, 1)), (0x16, bytes(8)), (0x3E, b'')]
        for number, body in commands:
            frame = gnss.ubx(6, number, body)
            f.r.feed(f.t, frame[:5])                         # in pieces, as they come from a UART
            f.r.feed(f.t, frame[5:])
        f.sent = b''
        f.fly(0.05)
        got = self.frames(f.sent)
        self.assertEqual([g[2] for g in got if g[0] == 5], [bytes([6, n]) for n, _ in commands])
        self.assertTrue(all(g[1] == 1 for g in got if g[0] == 5))
        gnss_blocks = [g for g in got if g[:2] == (6, 0x3E)][0][2]
        self.assertEqual(len(gnss_blocks), 4 + 8 * gnss_blocks[3])
        self.assertEqual(f.r.mask, 7.0)
        f.fly(0.5)
        f.sent = b''
        f.fly(5, north=10.0)
        self.assertNotIn(b'$G', f.sent)
        got = self.frames(f.sent)
        fixes = [g[2] for g in got if g[:2] == (1, 7)]
        self.assertTrue(24 <= len(fixes) <= 26, len(fixes))
        self.assertTrue(4 <= sum(g[:2] == (1, 0x35) for g in got) <= 6)
        pvt = fixes[-1]
        self.assertEqual(len(pvt), 92)
        self.assertEqual(struct.unpack_from('<H', pvt, 4)[0], 2027)
        self.assertEqual((pvt[20], pvt[21] & 1), (3, 1))     # 3D, fix ok
        self.assertEqual(pvt[23], f.r.in_use)
        lon, lat, _, height = struct.unpack_from('<4i', pvt, 24)
        self.assertAlmostEqual(lat * 1e-7, gnss.PLACE[0] + 50 / 111240, delta=1e-4)
        self.assertAlmostEqual(lon * 1e-7, gnss.PLACE[1], delta=1e-4)
        self.assertAlmostEqual(height / 1000, gnss.PLACE[2] + 15, delta=8)
        speed, heading = struct.unpack_from('<2i', pvt, 60)
        self.assertAlmostEqual(speed / 1000, 10.0, delta=0.5)
        self.assertLess(min(heading * 1e-5, 360 - heading * 1e-5), 3.0)
        self.assertLess(struct.unpack_from('<H', pvt, 76)[0], 200)            # PDOP 2.00

    def test_satellites_switched_off(self):
        f = Flight()
        f.fly(2)
        f.r.feed(f.t, gnss.ubx(6, 0x3E, bytes([0, 40, 40, 2]) + struct.pack('<4BI4BI', 2, 8, 12, 0, 0, 3, 8, 16, 0, 0)))
        f.fly(2)
        self.assertEqual(f.r.systems, {'GPS', 'GLO'})
        self.assertEqual({c.system for c in f.r.channels if c.used}, {'GPS', 'GLO'})
        f.r.power_on()
        self.assertEqual(f.r.systems, set(gnss.SYSTEMS))

    def test_a_system_it_is_not_made_for_stays_off(self):
        f = Flight(systems=('GPS',))
        f.r.feed(f.t, gnss.ubx(6, 0x3E, bytes([0, 40, 40, 1]) + struct.pack('<4BI', 2, 8, 12, 0, 1)))
        self.assertEqual(f.r.systems, {'GPS'})

    def test_rubbish(self):
        f = Flight()
        f.r.feed(0.0, bytes(range(256)) * 8 + b'\xb5\x62\x06\x08\x06\x00broken!!' + gnss.ubx(6, 8, struct.pack('<3H', 100, 1, 1)))
        self.assertAlmostEqual(f.r.period, 0.1)
        f.r.feed(0.0, gnss.ubx(6, 8, struct.pack('<3H', 0, 1, 1)))            # 0 ms: refused
        self.assertAlmostEqual(f.r.period, 0.1)

    def test_nmea(self):
        f = Flight()
        f.fly(3)
        gga = [ln for ln in f.sent.decode().split('\r\n') if ln.startswith('$GNGGA')][-1]
        body, check = gga[1:].split('*')
        x = 0
        for ch in body:
            x ^= ord(ch)
        self.assertEqual('%02X' % x, check)
        part = body.split(',')
        self.assertAlmostEqual(int(part[2][:2]) + float(part[2][2:]) / 60, gnss.PLACE[0], delta=1e-4)
        self.assertEqual((part[3], part[5], part[6]), ('N', 'E', '1'))

    def test_over_msp(self):
        class Heli:
            pos, vel, q, rates = (0.0, 0.0, -15.0), (0.0, 0.0, 0.0), turned(), (0.0,) * 3
        sent, r = [], gnss.Receiver(utc=START, seed=1, hot=True)
        for k in range(500):
            r.exchange_msp(lambda command, body: sent.append((command, body)), k * 0.01, Heli)
        self.assertTrue(24 <= len(sent) <= 27)
        fix, sats, lat, _, alt, _ = struct.unpack('<2B2i2H', sent[-1][1])
        self.assertEqual((sent[-1][0], fix, sats), (201, 1, r.in_use))
        self.assertAlmostEqual(lat * 1e-7, gnss.PLACE[0], delta=1e-4)
        self.assertAlmostEqual(alt, gnss.PLACE[2] + 15, delta=8)


class Options(unittest.TestCase):

    def test_systems(self):
        self.assertEqual(gnss.parse_systems('glo,GPS'), ('GPS', 'GLO'))
        for text in ('', 'GPS,XYZ', 'GPS,GPS'):
            with self.assertRaises(ValueError):
                gnss.parse_systems(text)

    def test_place(self):
        self.assertEqual(gnss.parse_place('50,-9.5'), (50.0, -9.5, 0.0))
        for text in ('50', '95,0,0', 'a,b', '50,9,nan'):
            with self.assertRaises(ValueError):
                gnss.parse_place(text)


class Solids(unittest.TestCase):
    """How much of a ray lies inside."""

    def test_cylinder(self):
        c = Cylinder('a trunk', (10.0, 0.0, 0.0), (10.0, 0.0, -5.0), 1.0)
        self.assertAlmostEqual(c.along((0.0, 0.0, -1.0), (1.0, 0.0, 0.0)), 2.0)
        self.assertEqual(c.along((0.0, 0.0, -6.0), (1.0, 0.0, 0.0)), 0.0)
        self.assertEqual(c.along((0.0, 0.0, -1.0), (-1.0, 0.0, 0.0)), 0.0)
        self.assertAlmostEqual(c.along((10.0, 0.0, -2.0), (0.0, 0.0, -1.0)), 3.0)      # from inside, straight up
        self.assertAlmostEqual(c.along((8.0, 0.0, -3.0), (math.sqrt(0.5), 0.0, -math.sqrt(0.5))), math.sqrt(2.0))

    def test_prism(self):
        s = Prism('a box', [(-2.0, 0.0), (2.0, 0.0), (2.0, 3.0), (-2.0, 3.0)], 5.0, 9.0)
        self.assertAlmostEqual(s.along((0.0, 0.0, -1.0), (1.0, 0.0, 0.0)), 4.0)
        self.assertAlmostEqual(s.along((7.0, -10.0, -1.0), (0.0, 1.0, 0.0)), 4.0)
        self.assertEqual(s.along((0.0, 0.0, -4.0), (1.0, 0.0, 0.0)), 0.0)


if __name__ == '__main__':
    unittest.main()
