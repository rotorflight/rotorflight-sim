"""The obstacles of the flying field (heli/obstacles.py): their shapes, what a rotor and the
skids do on them, and when the flight simulator calls it a crash. Without the firmware."""
import math
import os
import random
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'heli'))
import fly  # noqa: E402
from heli_model import euler, load_model, qmul  # noqa: E402
from obstacles import Collider, Cylinder, Obstacles, Prism, disk_hits, read_field, solids_of  # noqa: E402
from physical import read_airframe  # noqa: E402

FIELD = read_field()
SOLIDS = solids_of(FIELD)
ROOF = SOLIDS[1]
UP = (0.0, 0.0, -1.0)


def turned(roll=0.0, pitch=0.0, yaw=0.0):
    half = [v / 2 for v in (roll, pitch, yaw)]
    return qmul(qmul((math.cos(half[2]), 0, 0, math.sin(half[2])), (math.cos(half[1]), 0, math.sin(half[1]), 0)),
                (math.cos(half[0]), math.sin(half[0]), 0, 0))


class Shapes(unittest.TestCase):

    def test_closest_point(self):
        """Nobody finds a point of the solid that is closer, and it is inside or on the surface."""
        rng = random.Random(3)
        box = Prism('box', [(1, 0), (3, 0), (3, 2), (1, 2)], -1, 4)
        lying = Cylinder('bale', (0, 0, -1), (1, 2, -1), 0.7)
        for solid in (box, ROOF, lying, Cylinder('post', (0, 0, 0), (0, 0, -3), 0.1)):
            b = solid.box
            grow = lambda i: rng.uniform(b[2 * i] - 2, b[2 * i + 1] + 2)
            inside = [p for p in ([rng.uniform(b[2 * i], b[2 * i + 1]) for i in range(3)] for _ in range(4000)) if solid.push(p)]
            self.assertGreater(len(inside), 100)
            for p in inside[:50]:
                self.assertLess(math.dist(solid.closest(p), p), 1e-9)
            for _ in range(50):
                p = [grow(i) for i in range(3)]
                q = solid.closest(p)
                self.assertLess(math.dist(solid.closest(q), q), 1e-9)
                self.assertLessEqual(math.dist(p, q), min(math.dist(p, x) for x in inside) + 1e-9)

    def test_push_leads_out(self):
        rng = random.Random(4)
        for solid in [s for s in SOLIDS if s.name != 'a hay bale'][:20]:                # round underneath
            b = solid.box
            for _ in range(200):
                p = [rng.uniform(b[2 * i], b[2 * i + 1]) for i in range(3)]
                hit = solid.push(p)
                if hit:
                    depth, into = hit
                    self.assertAlmostEqual(math.hypot(*into), 1.0)
                    self.assertLess(into[2] * -1, 0.99)          # never down into the ground
                    self.assertIsNone(solid.push([p[i] - 1.001 * (depth + 1e-6) * into[i] for i in range(3)]))

    def test_disk(self):
        post = Cylinder('post', (5, 0, 0), (5, 0, -2), 0.05)
        self.assertTrue(disk_hits((4.3, 0, -1), UP, 0.8, post))                       # the disk cut by a thin post
        self.assertTrue(disk_hits((5.3, 0.2, -1), UP, 0.8, post))
        self.assertFalse(disk_hits((4.1, 0, -1), UP, 0.8, post))                      # short of it
        self.assertFalse(disk_hits((4.3, 0, -2.1), UP, 0.8, post))                    # above it
        side = (0.0, 1.0, 0.0)
        self.assertFalse(disk_hits((4.5, 0.2, -1), side, 0.8, post))                  # on edge, past it
        self.assertTrue(disk_hits((4.5, 0.0, -1), side, 0.8, post))
        s = math.sqrt(0.5)
        self.assertTrue(disk_hits((4.7, 0, -1), (s, 0, -s), 0.8, post))               # banked 45 deg
        self.assertFalse(disk_hits((4.3, 0, -1), (s, 0, -s), 0.8, post))

    def test_disk_under_the_roof(self):
        """It closes in on the eave slowly: 0.27 m of it are inside."""
        self.assertTrue(disk_hits((14, 47.1, -3), UP, 0.79, ROOF))

    def test_disk_close_to_something_round(self):
        post, side = Cylinder('post', (0, 0, -3), (0, 0, 3), 3.0), (0.0, 1.0, 0.0)
        self.assertFalse(disk_hits((0.3, 3.02, 0), side, 0.79, post))
        self.assertTrue(disk_hits((0.3, 3.005, 0), side, 0.79, post))

    def test_disk_against_its_points(self):
        rng, hits, misses = random.Random(3), 0, 0
        for _ in range(400):
            s = rng.choice(SOLIDS)
            centre = [rng.uniform(s.box[2 * i] - 1, s.box[2 * i + 1] + 1) for i in range(3)]
            n = [rng.gauss(0, 1) for _ in range(3)]
            n = [v / math.hypot(*n) for v in n]
            a = [n[1], -n[0], 0.0]
            a = [v / math.hypot(*a) for v in a]
            b = [n[1] * a[2] - n[2] * a[1], n[2] * a[0] - n[0] * a[2], n[0] * a[1] - n[1] * a[0]]
            gap = math.inf
            for r in range(17):
                for k in range(48 if r else 1):
                    u, v = 0.05 * r * math.cos(k * math.pi / 24), 0.05 * r * math.sin(k * math.pi / 24)
                    p = [centre[i] + u * a[i] + v * b[i] for i in range(3)]
                    gap = min(gap, math.dist(p, s.closest(p)))
            if gap < 1e-9:
                hits += 1
                self.assertTrue(disk_hits(centre, n, 0.8, s), (s.name, centre, n))
            elif gap > 0.08:                             # the points are 0.1 m apart at most
                misses += 1
                self.assertFalse(disk_hits(centre, n, 0.8, s), (s.name, centre, n))
        self.assertGreater(min(hits, misses), 50)


class Field(unittest.TestCase):

    def test_all_there(self):
        names = [s.name for s in SOLIDS]
        self.assertEqual(names.count('a hay bale'), len(FIELD['bales']))
        self.assertEqual(sum(s.name == 'a tree' and s.soft for s in SOLIDS), 3 * len(FIELD['trees']))
        self.assertEqual({'the hut', 'the fence', 'the windsock', 'a table', 'a bench', 'a hay bale', 'a tree'}, set(names))

    def test_runway_is_clear(self):
        for s in SOLIDS:
            self.assertFalse(s.box[2] < 7 and s.box[3] > -7, s.name)

    def test_near_finds_what_all_would(self):
        """The map of the field against a look at every solid."""
        field, rng = Obstacles(SOLIDS), random.Random(5)
        found = 0
        for _ in range(300):                             # around one of them, or nothing would be near
            b = rng.choice(SOLIDS).box
            pos = [rng.uniform(b[2 * i] - 3, b[2 * i + 1] + 3) for i in range(3)]
            near = [s for s in SOLIDS if math.dist(s.closest(pos), pos) < 1.5]
            found += bool(near)
            self.assertLessEqual({id(s) for s in near}, {id(s) for s in field.near(pos, 1.5)})
            near = [s for s in SOLIDS if math.dist(s.closest(pos), pos) < 6.0]        # of a large heli
            self.assertLessEqual({id(s) for s in near}, {id(s) for s in field.near(pos, 6.0)})
        self.assertGreater(found, 50)


class OnThings(unittest.TestCase):
    """The model on an obstacle, rotor still."""

    def drop(self, model, north, east, height, vel=(0, 0, 0), q=(1, 0, 0, 0), seconds=3.0):
        h = load_model(model)
        h.pos, h.vel, h.q = [north, east, -(height + h.cg_height)], list(vel), q
        c = Collider(Obstacles(SOLIDS), h, read_airframe('fbl700'))
        self.knocks = []
        for i in range(int(seconds / 0.00025)):
            if i % 8 == 0:
                c.look()
            h.step(0.00025, 0, 0, 0, 0, 0)
            why = c.knock()
            if why:
                self.knocks.append(why)
        return h

    def test_stands_on_a_table(self):
        along, right = FIELD['tables']['at'][0]
        for model in ('fbl700', 'stratos200'):
            h = self.drop(model, along, right, 1.0)
            self.assertAlmostEqual(h.altitude, FIELD['tables']['height'], delta=0.03)
            self.assertLess(math.hypot(*h.vel), 0.03)                # its blades still swing a little
            self.assertTrue(h.on_ground)
            self.assertEqual(self.knocks, [])

    def test_stands_on_the_roof(self):
        """Set down with the slope: 25 deg are less than the skids' friction holds."""
        h = self.drop('fbl700', 14, 45.8, 3.39, q=turned(roll=math.atan2(1.7, 3.65)))
        self.assertGreater(h.altitude, 3.0)
        self.assertLess(math.hypot(*h.vel), 0.03)
        self.assertAlmostEqual(math.degrees(euler(h.q)[0]), 25.0, delta=3.0)

    def test_bounces_off_the_wall(self):
        """A wreck at 15 m/s stays outside of the hut, and comes to rest on the ground."""
        h = self.drop('fbl700', 14, 38, 1.0, vel=(0, 15, 0))
        self.assertLess(h.pos[1], FIELD['hut']['right'] - FIELD['hut']['width'] / 2)
        self.assertIn('Flew into the hut', self.knocks)
        self.assertLess(h.altitude, 0.3)

    def test_hard_landing(self):
        along, right = FIELD['tables']['at'][0]
        self.drop('fbl700', along, right, 2.2)
        self.assertRegex(self.knocks[0], r'Hard landing on a table, 5\.\d m/s')

    def test_side_and_top_at_once(self):
        """The top is hit faster, but that much is a landing; the side is the crash."""
        q = turned(roll=-0.3)
        h = load_model('fbl700')
        h.pos, h.vel, h.q = [-6, 26.646965087, -0.938938620], [0, 2.8, 3.5], q
        c = Collider(Obstacles(SOLIDS), h, read_airframe('fbl700'))
        c.look()
        h.step(0.00025, 0, 0, 0, 0, 0)
        self.assertGreater(len({hit[1] for hit in h.impact}), 1)
        self.assertEqual(c.knock(), 'Flew into a table')


class Crashes(unittest.TestCase):
    """The simulator's rules: fly.Simulator without its firmware."""

    def setUp(self):
        craft = type('Craft', (), dict(name='fbl700', title='', rpm=1800, setup=fly.HELIS['fbl700'], fw=None, servos=None,
                                       sensors=None, heli=load_model('fbl700', sign_roll=1.0, sign_pitch=-1.0, sign_yaw=-1.0)))
        self.sim = fly.Simulator(craft)
        self.addCleanup(self.sim.out.close)
        self.addCleanup(self.sim.fdm.close)
        self.heli = craft.heli

    def fly(self, pos, vel=(0, 0, 0), q=(1, 0, 0, 0), rotor=1.0, seconds=1.0):
        """From pos (north, east, up) on, straight and without turning -> the crash, if there is one"""
        h = self.heli
        self.sim.reset('test')
        h.pos, h.vel, h.q = [pos[0], pos[1], -pos[2]], list(vel), q
        h.w, h.on_ground, h.air_time = rotor * h.nominal_w, False, 1.0
        self.sim.ctrl = (0.5 * (rotor > 0), 0.0, 0.0, 0.17 * (rotor > 0), h.coll_hover * (rotor > 0))
        for _ in range(int(seconds / fly.DT)):
            h.vel, h.q, h.rates = list(vel), q, [0.0, 0.0, 0.0]
            self.sim.n += 1
            self.sim.advance()
            if self.sim.crash:
                return self.sim.crash[0]
        return None

    def test_blades(self):
        self.assertEqual(self.fly((14, 38, 2), vel=(0, 6, 0)), 'The blades hit the hut')
        self.assertEqual(self.fly((38, -14, 3), vel=(0, -6, 0)), 'The blades hit the windsock')
        self.assertEqual(self.fly((100, -38, 0.8), vel=(0, -6, 0)), 'The blades hit the fence')

    def test_over_and_past(self):
        self.assertIsNone(self.fly((100, -38, 2.5), vel=(0, -8, 0)))                # over the fence
        self.assertIsNone(self.fly((36, -17.8, 3), vel=(6, 0, 0), seconds=0.7))      # past the windsock
        self.assertIsNone(self.fly((0, 0, 3), vel=(10, 0, 0)))

    def test_tail_rotor(self):
        """Sideways past the windsock's pole, which is behind the rotor and as far as the tail."""
        self.assertEqual(self.fly((39, -18, 3), vel=(0, -4, 0)), 'The tail rotor hit the windsock')

    def test_tree(self):
        along, right, kind, scale = next(t for t in FIELD['trees'] if t[2] == 'broadleaf' and t[1] > 90)
        self.assertEqual(self.fly((along, right - 6, 7 * scale), vel=(0, 12, 0)), 'The blades hit a tree')
        self.assertLess(math.hypot(*self.heli.vel), 4.0)                             # the branches hold it
        for _ in range(int(1.5 / fly.DT)):
            self.sim.n += 1
            self.sim.advance()
        self.assertLess(self.heli.altitude, 1.0)                                     # and let it fall

    def test_still_rotor(self):
        """In throttle hold with the rotor stopped it is the body that hits."""
        along, right, kind, scale = next(t for t in FIELD['trees'] if t[2] == 'broadleaf' and t[1] > 90)
        self.assertEqual(self.fly((along, right - 6, 7 * scale), vel=(0, 12, 0), rotor=0.0), 'Flew into a tree')
        self.assertEqual(self.fly((14, 39, 1.5), vel=(0, 8, 0), rotor=0.0), 'Flew into the hut')

    def test_reset_clears_it(self):
        self.fly((14, 38, 2), vel=(0, 6, 0))
        self.sim.reset('user')
        self.assertIsNone(self.sim.crash)
        for _ in range(4000):
            self.sim.n += 1
            self.sim.advance()
        self.assertIsNone(self.sim.crash)
        self.assertEqual(len(self.heli.obstacles), 0)

    def test_every_heli_stands_and_lifts_off(self):
        """None of them has something in the way at the start."""
        for name, setup in fly.HELIS.items():
            heli = load_model(setup['model'], **setup.get('args', {}))
            c = Collider(self.sim.obstacles, heli, fly.shape_of(heli, setup))
            c.look()
            self.assertEqual(len(c.close), 0)
            self.assertLess(c.reach, 2.5)


if __name__ == '__main__':
    unittest.main()
