"""
Unit tests of the helicopter computed from physical data (heli/physical.py): its parts add
up, the rotor agrees with the textbook, and what a pilot knows of a 700 comes out - the lean
in the hover, translational lift, the pull of the torque, an autorotation down to the ground.
Without the firmware, standard library only:

    python3 -m unittest discover -s tests -p test_physical.py -v
"""
import cmath
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'heli'))
from heli_model import G, M7R, euler, load_model  # noqa: E402
from physical import RHO, TIP_LOSS, mass_properties, read_airframe  # noqa: E402

DT = 250e-6
DEG = math.pi / 180


def airborne(h, altitude=100.0):
    h.reset()
    h.ground = h.on_ground = False
    h.pos = [0.0, 0.0, -altitude]
    h.w, h.vi, h.n = h.nominal_w, h.v_hover, 1.0
    return h


class Pilot:
    """Holds attitude, heading and headspeed with plain feedback, as the firmware would."""

    def __init__(self, h, roll=0.0, pitch=0.0):
        self.h, self.roll, self.pitch = h, roll, pitch
        self.trim, self.motor = [0.0, 0.0, 0.17], 0.57

    def __call__(self, collective, governor=True):
        h, trim = self.h, self.trim
        r, p, _ = euler(h.q)
        errors = ((self.roll - r) * 4 - h.rates[0], (self.pitch - p) * 4 - h.rates[1], -h.rates[2])
        for i, k in enumerate((0.2, 0.2, 0.8)):
            trim[i] += k * errors[i] * DT
        slow = h.nominal_w - h.w
        self.motor += 0.02 * slow * DT
        h.step(DT, self.motor + 0.02 * slow if governor else 0.0, trim[0] + 0.03 * errors[0],
               trim[1] + 0.03 * errors[1], trim[2] + 0.1 * errors[2], collective)


class Body(unittest.TestCase):

    def test_mass_and_centre_of_gravity(self):
        for name, low, high in (('fbl700', 4.5, 5.6), ('fbl500', 1.9, 2.4),         # ready to fly
                                ('bo105_700', 8.0, 9.0), ('bo105_500', 2.7, 3.3)):
            with self.subTest(heli=name):
                a = read_airframe(name)
                m, cg, (ixx, iyy, izz, _) = mass_properties(a)
                blades = a['main_rotor']['blades'] * a['main_rotor']['blade_mass']
                self.assertAlmostEqual(m, sum(p['mass'] for p in a['parts']) + blades, places=9)
                self.assertTrue(low < m < high, m)
                self.assertLess(abs(cg[0]), 0.01)              # balances at the main shaft
                self.assertLess(abs(cg[1]), 0.002)
                self.assertLess(ixx, izz)                      # long and slim
                self.assertLess(izz, iyy)
                self.assertLess(iyy, ixx + izz)                # as for any solid body

    def test_box_inertia(self):
        """One box alone: the formula every table gives."""
        a = dict(read_airframe('fbl700'), parts=[dict(name='x', mass=3.0, at=[0.1, 0, 0.2], size=[0.4, 0.2, 0.1])])
        a['main_rotor'] = dict(a['main_rotor'], blade_mass=0.0)
        m, cg, i = mass_properties(a)
        self.assertEqual((m, [round(x, 9) for x in cg]), (3.0, [0.1, 0.0, 0.2]))
        for got, want in zip(i, (0.0125, 0.0425, 0.05, 0.0)):
            self.assertAlmostEqual(got, want, places=9)

    def test_rests_on_its_skids(self):
        for name in ('fbl700', 'fbl500', 'bo105_700', 'bo105_500'):
            with self.subTest(heli=name):
                h = load_model(name)
                for _ in range(int(2 / DT)):
                    h.step(DT, 0, 0, 0, 0, 0)
                r, p, _ = euler(h.q)
                self.assertTrue(h.on_ground)
                self.assertLess(max(abs(r), abs(p)), 1.0 * DEG)
                self.assertLess(max(abs(v) for v in h.vel), 0.01)


class Rotor(unittest.TestCase):

    def test_thrust_as_blade_element_theory(self):
        """Hover thrust per collective against the closed form for an untwisted blade in
        uniform inflow, below the stall."""
        h = load_model('fbl700')
        R, root = h.rotor_radius, h.airframe['main_rotor']['root']
        tip = h.nominal_w * R
        for deg in (2.0, 4.0, 6.0, 8.0):
            with self.subTest(collective=deg):
                h.reset()
                h.w = h.nominal_w
                # blade element and momentum theory meet: the inflow by bisection
                lo, hi = 0.0, 20.0
                for _ in range(50):
                    vi = 0.5 * (lo + hi)
                    r1, r0 = TIP_LOSS, root / R
                    thrust = (0.5 * RHO * tip ** 2 * h.chord * R * h.blades * h.cla
                              * (deg * DEG * (r1 ** 3 - r0 ** 3) / 3 - vi / tip * (r1 ** 2 - r0 ** 2) / 2))
                    lo, hi = (vi, hi) if thrust > 2 * RHO * h.area * vi * vi else (lo, vi)
                h.vi = vi
                out = [h.rotor(5e-4, deg * DEG, 0, 0, 0, 0, 0, 0, 0, -G)[2] for _ in range(600)]
                self.assertAlmostEqual(sum(out[300:]) / 300 / thrust, 1.0, delta=0.04)

    def test_hover_point_as_the_logged_700(self):
        """Hover collective in degrees against the OMP M7R's, fitted from its flight log."""
        h, m7r = load_model('fbl700'), M7R()
        self.assertAlmostEqual(12 * h.coll_hover, 12 * -G / m7r.Zcol, delta=0.4)

    def test_rate_per_cyclic(self):
        """Steady rate on 10 % cyclic: along the stick, with the gain such helis log, settled
        in a few tenths of a second."""
        for name, axis in ((n, i) for n in ('fbl700', 'fbl500', 'bo105_700', 'bo105_500') for i in (0, 1)):
            with self.subTest(heli=name, axis='roll pitch'.split()[axis]):
                h = load_model(name)
                airborne(h)
                stick = [0.0, 0.0]
                means = []
                turn = round(2 * math.pi / h.nominal_w / DT)
                for part in range(3):                         # still, settling, settled
                    stick[axis] = 0.1 if part else 0.0
                    total, n = [0.0, 0.0], 0
                    for i in range(8 * turn):
                        h.step(DT, 0.57, *stick, 0.17, h.coll_hover)
                        h.w = h.nominal_w
                        if i >= 6 * turn:
                            total, n = [a + b for a, b in zip(total, h.rates)], n + 1
                    means.append([x / n for x in total])
                gain = [(means[1][i] - means[0][i]) / 0.1 for i in (0, 1)]
                self.assertTrue((3.8 if 'bo105' in name else 4.5) < gain[axis] < 8.0, gain)
                self.assertLess(abs(gain[1 - axis]), 0.45 * gain[axis])

    def test_torque_turns_the_fuselage(self):
        """Clockwise rotor under power, no tail pitch: the nose goes left."""
        h = airborne(load_model('fbl700'))
        for _ in range(int(0.3 / DT)):
            h.step(DT, 0.6, 0, 0, 0, h.coll_hover)
        self.assertLess(h.rates[2], -1.0)


class Size500(unittest.TestCase):

    def test_hovers_within_its_drive(self):
        """The 500 at its headspeed: hover pitch of its class, and a motor that has some left."""
        h = load_model('fbl500')
        self.assertTrue(2.5 < 12 * h.coll_hover < 5.0, 12 * h.coll_hover)
        airborne(h)
        pilot = Pilot(h)
        for _ in range(int(3 / DT)):
            pilot(h.coll_hover + 0.05 * h.vel[2])
        self.assertAlmostEqual(h.rotor_rpm, 2300, delta=40)
        self.assertTrue(180 < h.shaft_torque * h.w < 420, h.shaft_torque * h.w)
        self.assertLess(pilot.motor, 0.85)


class Scale(unittest.TestCase):

    def test_heavier_with_more_blades(self):
        """Against the sport heli of its size: more weight on a slower rotor of more blades, which
        takes more pitch, more air pushed down, and still a motor that has some left."""
        for scale, sport in (('bo105_700', 'fbl700'), ('bo105_500', 'fbl500')):
            with self.subTest(heli=scale):
                h, s = load_model(scale), load_model(sport)
                self.assertEqual((h.blades, s.blades), (4, 2))
                self.assertGreater(h.mass, 1.3 * s.mass)
                self.assertLess(h.nominal_w * h.rotor_radius, 0.9 * s.nominal_w * s.rotor_radius)
                self.assertTrue(1.3 * s.coll_hover < h.coll_hover < 7 / 12, 12 * h.coll_hover)
                self.assertGreater(h.v_hover, 1.2 * s.v_hover)
                airborne(h)
                pilot = Pilot(h)
                for _ in range(int(3 / DT)):
                    pilot(h.coll_hover + 0.05 * h.vel[2])
                self.assertAlmostEqual(h.rotor_rpm, h.nominal_w * 30 / math.pi, delta=40)
                watts = h.shaft_torque * h.w / h.mass
                self.assertTrue(80 < watts < 160, watts)
                self.assertLess(pilot.motor, 0.85)

    def test_blades_smooth_the_shake(self):
        """In forward flight two blades shake the heli twice a turn; with four that cancels."""
        shake = {}
        for name in ('fbl700', 'bo105_700'):
            h = airborne(load_model(name))
            pilot = Pilot(h)
            total, twice, angle, i = 0.0, 0j, 0.0, 0
            while angle < 8 * 2 * math.pi:
                h.vel = [10.0, 0.0, 0.0]
                pilot(h.coll_hover)
                i += 1
                if i > 4000:                                    # 1 s to settle, then eight turns
                    total += h.n * h.w
                    twice += h.n * h.w * cmath.exp(-2j * angle)
                    angle += h.w * DT
            shake[name] = 2 * abs(twice) / total
        self.assertGreater(shake['fbl700'], 0.004, shake)
        self.assertLess(shake['bo105_700'], 0.25 * shake['fbl700'], shake)

    def test_the_stabilizer_keeps_the_tail_behind(self):
        """A sinking tail in fast flight: the stabilizer lifts it."""
        moment = {}
        for area in (0.0, None):
            h = load_model('bo105_700')
            if area is not None:
                h.stabilizer = None
            airborne(h)
            h.vel, h.w, h.vi = [15.0, 0.0, 1.5], 0.0, 0.0   # sinking level, no rotor
            h.step(DT, 0, 0, 0, 0, 0)
            moment[area] = h.rates[1]
        self.assertLess(moment[None], moment[0.0])


class Flight(unittest.TestCase):

    def test_hover_power_and_lean(self):
        """In a steady hover the tail rotor pushes left, so the heli has to lean right by
        about tail thrust over weight. Power as such helis log it."""
        h = airborne(load_model('fbl700'))
        pilot = Pilot(h)
        side = drift = 0.0
        for _ in range(int(12 / DT)):
            # lean against the drift until there is none
            side -= h.vel[1] * 0.03 * DT
            drift += h.vel[0] * 0.03 * DT
            pilot.roll, pilot.pitch = side - 0.08 * h.vel[1], drift + 0.08 * h.vel[0]
            pilot(h.coll_hover + 0.05 * h.vel[2])
        self.assertAlmostEqual(h.rotor_rpm, 1800, delta=20)
        power = h.shaft_torque * h.w
        self.assertTrue(500 < power < 1000, power)
        self.assertTrue(0.10 < pilot.trim[2] < 0.30, pilot.trim)
        lean = math.degrees(math.atan2(h.shaft_torque / 0.955, h.mass * G))
        self.assertTrue(2.0 < lean < 8.0, lean)
        self.assertAlmostEqual(math.degrees(euler(h.q)[0]), lean, delta=0.5)       # + is right
        self.assertLess(abs(h.vel[1]), 0.05)

    def test_translational_lift(self):
        """The hover's collective at 8 m/s: more than 1 g."""
        h = airborne(load_model('fbl700'))
        h.vel = [8.0, 0.0, 0.0]
        pilot = Pilot(h)
        total = 0.0
        for i in range(4000):
            pilot(h.coll_hover)
            h.vel[2] = 0.0
            total += h.n if i >= 2000 else 0.0
        self.assertGreater(total / 2000, 1.10)

    def test_autorotation_to_the_ground(self):
        """Motor off at 40 m: about -4 deg of pitch keep the rotor turning in a steady
        descent, and pulling the collective near the ground trades the turns for a soft
        landing."""
        h = airborne(load_model('fbl700'), 40.0)
        h.ground = True
        pilot = Pilot(h)
        steady = None
        for i in range(int(15 / DT)):
            sink = h.vel[2]
            if h.altitude > 5.5:
                collective = -4.3 / 12
                if h.altitude < 12 and steady is None:
                    steady = (sink, h.rotor_rpm)
            else:                                              # flare: sink slower the lower it is
                wanted = 0.4 + 1.2 * max(h.altitude, 0.0)
                collective = max(-0.35, min(1.0, 0.25 + 0.35 * (sink - wanted)))
            pilot(collective, governor=False)
            if h.on_ground:
                break
        self.assertTrue(h.on_ground, 'still in the air')
        self.assertTrue(5 < steady[0] < 12, steady)
        self.assertGreater(steady[1], 0.80 * 1800)
        self.assertLess(h.touchdown_speed, 2.0)
        self.assertGreater(h.touchdown_rpm, 0.4 * 1800)


if __name__ == '__main__':
    unittest.main()
