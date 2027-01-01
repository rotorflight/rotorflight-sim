"""A GNSS receiver on the simulated heli, from the satellites on.

  orbits     every usable GPS, Galileo, BeiDou and GLONASS satellite on its real orbit
             (gnss_orbits.json) at the simulated date and time: where it stands over the field
  signals    the strength at the antenna, a patch on top of the tail boom, made to look up: it
             turns away from the satellites as the heli banks. Trees and the hut of the field
             (obstacles.py) weaken or block them, the blades chop them. Too weak: lost
  ground     every satellite is also heard from below, mirrored in the grass. Upright the antenna is
             nearly deaf to that: it comes from behind, and the reflection has turned its circular
             polarisation round. Inverted the antenna looks at the ground: the satellites come
             through its back, as weak as their reflections or weaker. They fade against each
             other, pull range and Doppler towards the longer way, and satellites drop out
  ranges     pseudorange and Doppler with the errors of a single-frequency receiver: orbit and
             clock, ionosphere, troposphere, multipath, noise, and the receiver's own clock
  fix        weighted least squares over the satellites in use, a clock for each system: the
             geometry of the sky makes the errors of the position, and DOP and accuracy
  receiver   a cold start searches for the satellites and waits for their ephemerides (about half
             a minute), then talks u-blox's UBX protocol (or NMEA until told otherwise) to the
             firmware, whose own driver sets it up, as on a real serial port

What a satellite transmits and the receiver would undo again is left out, as it cancels: its own
clock, the signal's travel time and the satellite's share of the Doppler.

Axes: the field's north, east, down from the start point; the runway points north. Only the
Python standard library is used.
"""
import datetime
import json
import math
import os
import random
import socket
import struct
import time

from heli_model import body_to_earth

ORBITS = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'gnss_orbits.json')
SYSTEMS = ('GPS', 'GAL', 'BDS', 'GLO')
GNSS_ID = {'GPS': 0, 'GAL': 2, 'BDS': 3, 'GLO': 6}            # u-blox's
PLACE = (50.4989, 9.9539, 905.0)         # lat, lon in deg, m above sea level: the Wasserkuppe, a gliding site
GEOID = 48.0                             # m, sea level above the ellipsoid there

MU = 3.986004418e14                      # m^3/s^2
EARTH_A, EARTH_F = 6378137.0, 1 / 298.257223563
EARTH_RATE = 7.2921151467e-5             # rad/s
J2 = 1.08262668e-3
GPS_EPOCH = datetime.datetime(1980, 1, 6)
LEAP_SECONDS = 18                        # GPS time ahead of UTC, since 2017

WEEK = 604800.0
MSP_SET_RAW_GPS = 201
CHANNELS = 40                            # satellites followed at a time
ACQUIRE, REACQUIRE, TRACK = 30.0, 25.0, 18.0     # dB-Hz: to be found, found again, kept
BRIDGE = 1.5                             # s below that before it is given up: a flip or roll it survives
STRENGTH = 42.0                          # dB-Hz of an average satellite with an antenna of 0 dBic
# The antenna's gain (dBic) against the angle from where it looks: for right-hand circular waves, as the
# satellites send them, and for left-hand ones, as the ground returns them. A 25 mm patch; behind it are
# the heli's carbon frame, battery and electronics, which take more than the patch itself leaves there.
RIGHT = ((0.0, 3.0), (30.0, 2.0), (60.0, -0.5), (90.0, -6.0), (120.0, -14.0), (150.0, -21.0), (180.0, -24.0))
LEFT = ((0.0, -10.0), (30.0, -9.5), (60.0, -9.0), (90.0, -9.0), (120.0, -12.0), (150.0, -16.0), (180.0, -18.0))
WAVELENGTH = 0.19                        # m
GRASS, ROUGH = 10.0, 0.02                # permittivity of moist ground with grass, and its roughness, m
SCATTER = 0.5                            # share of what the roughness takes from the mirror image that still arrives
CORRELATOR = 15.0                        # m, a reflection with a longer way than this disturbs no more than one with it
LEAVES, SOLID = 1.3, 20.0                # dB per metre of a tree's crown, and of wood
# When in the 30 s frame of its message each system sends what makes up the ephemeris, s. GPS: subframes
# 1-3; Galileo: word types 2, 4, 1, 3; GLONASS: strings 1-4; BeiDou: subframes 1-3, its
# geostationary satellites ten pages
EPHEMERIS = {'GPS': ((0, 6), (6, 12), (12, 18)), 'GAL': ((0, 2), (2, 4), (20, 22), (22, 24)),
             'GLO': ((0, 2), (2, 4), (4, 6), (6, 8)), 'BDS': ((0, 6), (6, 12), (12, 18)),
             'GEO': tuple((3 * i, 3 * i + 0.6) for i in range(10))}
EPHEMERIS_AGE = {'GPS': 14400.0, 'GAL': 14400.0, 'BDS': 7200.0, 'GLO': 1800.0}    # s it may be used
ORBIT_ERROR = {'GPS': 0.5, 'GAL': 0.25, 'BDS': 0.7, 'GLO': 1.4}                   # m, with the satellite's clock


def sidereal(utc):
    """Angle of Greenwich from the vernal equinox, rad."""
    days = (utc - datetime.datetime(2000, 1, 1, 12)).total_seconds() / 86400
    return math.radians((280.46061837 + 360.98564736629 * days) % 360)


def ecef(lat, lon, height):
    """Geodetic (rad, m above the ellipsoid) -> earth-centred, earth-fixed, m."""
    e2 = EARTH_F * (2 - EARTH_F)
    n = EARTH_A / math.sqrt(1 - e2 * math.sin(lat) ** 2)
    return ((n + height) * math.cos(lat) * math.cos(lon), (n + height) * math.cos(lat) * math.sin(lon),
            (n * (1 - e2) + height) * math.sin(lat))


def geodetic(x, y, z):
    """The other way round (Bowring; exact to a fraction of a millimetre near the ground)."""
    e2 = EARTH_F * (2 - EARTH_F)
    b = EARTH_A * (1 - EARTH_F)
    p = math.hypot(x, y)
    u = math.atan2(z * EARTH_A, p * b)
    lat = math.atan2(z + e2 / (1 - e2) * b * math.sin(u) ** 3, p - e2 * EARTH_A * math.cos(u) ** 3)
    n = EARTH_A / math.sqrt(1 - e2 * math.sin(lat) ** 2)
    return lat, math.atan2(y, x), p * math.cos(lat) + z * math.sin(lat) - n * (1 - e2 * math.sin(lat) ** 2)


class Field:
    """The start point on the earth, and its axes."""

    def __init__(self, place=PLACE):
        self.lat, self.lon = math.radians(place[0]), math.radians(place[1])
        self.origin = ecef(self.lat, self.lon, place[2] + GEOID)
        sa, ca, so, co = math.sin(self.lat), math.cos(self.lat), math.sin(self.lon), math.cos(self.lon)
        self.north, self.east, self.down = (-sa * co, -sa * so, ca), (-so, co, 0.0), (-ca * co, -ca * so, -sa)

    def local(self, p):
        """earth-fixed -> north, east, down of the start point"""
        x, y, z = (p[i] - self.origin[i] for i in range(3))
        return tuple(a[0] * x + a[1] * y + a[2] * z for a in (self.north, self.east, self.down))

    def geodetic(self, ned):
        """-> latitude, longitude in deg, height above the ellipsoid in m"""
        lat, lon, h = geodetic(*(self.origin[i] + ned[0] * self.north[i] + ned[1] * self.east[i] + ned[2] * self.down[i]
                                 for i in range(3)))
        return math.degrees(lat), math.degrees(lon), h


class Satellite:
    """One satellite on its orbit: an ellipse that turns with the earth's bulge (J2)."""

    def __init__(self, row, start):
        """row: of gnss_orbits.json. start: UTC; the times of all the methods count from there, in s."""
        self.system, self.number, epoch, n, self.e, inc, node, perigee, anomaly = row
        age = (start - datetime.datetime.fromisoformat(epoch)).total_seconds()
        self.n = n * 2 * math.pi / 86400
        self.a = (MU / self.n ** 2) ** (1 / 3)
        inc, e = math.radians(inc), self.e
        k = 1.5 * J2 * (EARTH_A / (self.a * (1 - e * e))) ** 2 * self.n
        node = math.radians(node) - k * math.cos(inc) * age
        perigee = math.radians(perigee) + k * (2 - 2.5 * math.sin(inc) ** 2) * age
        self.m0 = math.radians(anomaly) + self.n * age
        cn, sn, cp, sp, ci, si = math.cos(node), math.sin(node), math.cos(perigee), math.sin(perigee), math.cos(inc), math.sin(inc)
        b = self.a * math.sqrt(1 - e * e)
        self.p = tuple(self.a * v for v in (cn * cp - sn * sp * ci, sn * cp + cn * sp * ci, sp * si))
        self.q = tuple(b * v for v in (-cn * sp - sn * cp * ci, -sn * sp + cn * cp * ci, cp * si))
        self.turn = sidereal(start)
        self.geostationary = self.system == 'BDS' and math.degrees(inc) < 10
        self.frames = EPHEMERIS['GEO' if self.geostationary else self.system]

    def position(self, t):
        """earth-fixed, m"""
        m = self.m0 + self.n * t
        ea = m
        for _ in range(4):
            ea -= (ea - self.e * math.sin(ea) - m) / (1 - self.e * math.cos(ea))
        x, y = math.cos(ea) - self.e, math.sin(ea)
        p = [self.p[i] * x + self.q[i] * y for i in range(3)]
        c, s = math.cos(self.turn + EARTH_RATE * t), math.sin(self.turn + EARTH_RATE * t)
        return c * p[0] + s * p[1], -s * p[0] + c * p[1], p[2]


def read_orbits(path=ORBITS):
    with open(path) as f:
        return json.load(f)['satellites']


def snapshot_time(path=ORBITS):
    """UTC just after the orbits were taken: for tests, which want the same sky every time."""
    with open(path) as f:
        newest = max(datetime.datetime.fromisoformat(row[2]) for row in json.load(f)['satellites'])
    return newest.replace(hour=12, minute=0, second=0, microsecond=0) + datetime.timedelta(days=1)


def ephemeris_ready(frames, since):
    """GPS time of week when a receiver that hears a satellite from `since` on has its ephemeris."""
    ready = since
    for start, end in frames:
        n = math.ceil((since - start) / 30.0)                # only whole parts count
        ready = max(ready, 30.0 * n + end)
    return ready


def gain(pattern, cosine):
    """of the antenna for a wave from this angle (its cosine) to where it looks, dBic"""
    angle = math.degrees(math.acos(max(-1.0, min(1.0, cosine))))
    for (a0, g0), (a1, g1) in zip(pattern, pattern[1:]):
        if angle <= a1:
            return g0 + (g1 - g0) * (angle - a0) / (a1 - a0)
    return pattern[-1][1]


def reflection(sine):
    """What the ground returns of a right-hand circular wave that comes in at this elevation:
    amplitudes (still right-hand, turned left-hand), and the share of their power in the mirror image."""
    root = math.sqrt(GRASS - 1 + sine * sine)
    flat, upright = (sine - root) / (sine + root), (GRASS * sine - root) / (GRASS * sine + root)     # Fresnel
    return (upright + flat) / 2, (upright - flat) / 2, math.exp(-(4 * math.pi * ROUGH * sine / WAVELENGTH) ** 2)


def pull(z, steady):
    """How far a reflection z (complex, relative to the direct signal) pulls the receiver from the
    direct signal (0) to itself (1). steady: 1 while it holds still, 0 if it beats too fast to follow,
    which leaves the average: the stronger of the two wins."""
    size = abs(z)
    if size > 1:
        return 1 - pull(1 / z, steady)
    return max(-3.0, (z / (1 + z)).real) * steady if abs(1 + z) > 1e-3 else -3.0 * steady


def solve(rows, weights, values, n):
    """Weighted least squares: (solution, covariance) of rows x = values; None if it has none."""
    a = [[0.0] * (2 * n + 1) for _ in range(n)]
    for row, w, v in zip(rows, weights, values):
        for i in range(n):
            wi = w * row[i]
            if wi:
                ai = a[i]
                for k in range(n):
                    ai[k] += wi * row[k]
                ai[n] += wi * v
    for i in range(n):
        a[i][n + 1 + i] = 1.0
    for i in range(n):                                        # Gauss-Jordan with pivoting
        best = max(range(i, n), key=lambda k: abs(a[k][i]))
        if abs(a[best][i]) < 1e-9:
            return None
        a[i], a[best] = a[best], a[i]
        d = 1.0 / a[i][i]
        a[i] = [v * d for v in a[i]]
        for k in range(n):
            if k != i and a[k][i]:
                f, ai = a[k][i], a[i]
                a[k] = [v - f * u for v, u in zip(a[k], ai)]
    return [r[n] for r in a], [r[n + 1:] for r in a]


class Wander:
    """An error that wanders around zero: of size sigma, forgotten after about tau seconds."""

    def __init__(self, rng, sigma, tau):
        self.rng, self.sigma, self.tau = rng, sigma, tau
        self.value = rng.gauss(0.0, sigma)

    def step(self, dt):
        k = math.exp(-dt / self.tau)
        self.value = k * self.value + self.sigma * math.sqrt(1 - k * k) * self.rng.gauss(0.0, 1.0)
        return self.value


class Channel:
    """What the receiver has of one satellite."""

    def __init__(self, satellite, rng):
        self.satellite = satellite
        self.system, self.number = satellite.system, satellite.number
        self.strength = rng.gauss(0.0, 1.2)      # dB, this one against the others
        self.orbit_error = Wander(rng, ORBIT_ERROR[self.system], 1800.0)
        self.around = Wander(rng, 1.0, 20.0)     # reflections from around the field
        self.scatter = Wander(rng, 0.7, 1.0), Wander(rng, 0.7, 1.0)      # and from the rough ground, complex
        self.echo = 0j                           # the ground's reflection, relative to the direct signal
        self.detour = self.lengthening = 0.0     # m, m/s: how much longer its way is, and how fast that grows
        self.share = 0.0                         # of the detour's rate in the Doppler
        self.bend = 0.0                          # m, its error in the range
        self.faded = 0.0                         # s, for how long too weak
        self.local = self.line = None            # north, east, down in m, and the unit vector there
        self.elevation = self.azimuth = -1.0     # deg
        self.blocked = 0.0                       # dB in the way
        self.cn0 = 0.0
        self.locked = False                      # its signal is followed
        self.found_at = None                     # s, when the search for it ends
        self.ready_at = math.inf                 # s, when its ephemeris is complete
        self.valid_until = -math.inf
        self.used = False
        self.residual = 0.0

    @property
    def ephemeris(self):
        return self.valid_until > -math.inf


class Receiver:
    """The sensor: feed() takes what the firmware sends, step() the heli's movement and returns
    what the receiver sends."""
    LATENCY = 0.045                      # s from the measurement to the start of its message

    def __init__(self, place=PLACE, utc=None, systems=SYSTEMS, seed=None, hot=False, solids=(), at=(0.0, 0.0, 0.0),
                 rotor=None):
        """utc: now, if not given. hot: it knows the satellites' orbits from a flight just before.
        at: the antenna from the heli's centre of gravity, body axes. rotor: (hub from there, radius,
        blades times chord), in m, the blades that sweep through the antenna's view."""
        self.field = Field(place)
        self.utc = utc or datetime.datetime.now(datetime.timezone.utc).replace(tzinfo=None)
        self.tow = (self.utc - GPS_EPOCH).total_seconds() + LEAP_SECONDS       # GPS time at t = 0
        self.rng = rng = random.Random(seed)
        self.channels = [Channel(Satellite(row, self.utc), rng) for row in read_orbits()]
        if hot:
            for c in self.channels:
                c.valid_until = EPHEMERIS_AGE[c.system] / 2
        self.solids, self.at, self.rotor = solids, at, rotor
        self.iono = Wander(rng, 1.2, 1800.0)     # m straight up, what the broadcast correction leaves
        self.tilt = [Wander(rng, 0.25, 1800.0) for _ in range(2)]        # and its slope, north and east
        self.tropo = Wander(rng, 0.08, 3600.0)
        self.clock = rng.uniform(-3e5, 3e5)      # m, and its drift, m/s
        self.drift = Wander(rng, 30.0, 300.0)
        self.offsets = {s: rng.gauss(0.0, 8.0) for s in SYSTEMS}         # of the systems' times, m
        self.fitted = frozenset(systems)
        self.power_on()
        self.epoch, self.looked = 0, -math.inf
        self.around = []                         # the solids that can be in the way, in parts
        self.position = self.velocity = None     # the fix; north, east, down
        self.covariance = None                   # of north, east, down, m^2
        self.speed_error = 0.0
        self.averaged, self.heading = 0, 0.0
        self.dops = (99.99, 99.99, 99.99)
        self.in_use, self.fixed_at = 0, None
        self.truth = None

    def power_on(self):
        """Its settings as it is switched on, with the flight controller. The satellites it keeps:
        a battery of its own lets it go on."""
        self.systems = set(self.fitted)
        self.period, self.mask = 0.2, 5.0                                # s, deg
        self.rates = {(0xF0, 0x00): 1, (0xF0, 0x04): 1}                  # messages: every n-th epoch
        self.buffer, self.outbox, self.next_epoch = bytearray(), [], 0.0

    def mount(self, heli, tail=None):
        """On the heli's tail boom, halfway to the tail rotor. tail: where that is from the centre of
        gravity, body axes."""
        radius, hub = heli.rotor_radius, heli.hub_height - heli.cg_height
        x, _, z = tail or (-1.2 * radius, 0.0, -0.3 * hub)
        self.at = (0.5 * x, 0.0, 0.5 * z - 0.02)
        blades = getattr(heli, 'airframe', {}).get('main_rotor', {'blades': 2, 'chord': 0.08 * radius})
        self.rotor = (0.0, 0.0, -hub), radius, blades['blades'] * blades['chord']

    def exchange(self, connection, t, heli):
        """Both ways over the firmware's serial port (a socket that does not block)."""
        try:
            self.feed(t, connection.recv(4096))
        except OSError:
            pass
        data = self.step(t, heli.pos, heli.vel, heli.q, heli.rates)
        if data:
            try:
                connection.send(data)
            except OSError:
                pass                             # rebooting, or not reading: lost, as on a wire

    def exchange_msp(self, send, t, heli):
        """The same for a firmware that cannot drive a receiver on a serial port (provider_for): every
        fix as MSP_SET_RAW_GPS, which has no heights below the sea. send(command, payload)."""
        epoch = self.epoch
        self.step(t, heli.pos, heli.vel, heli.q, heli.rates)
        if self.epoch != epoch:
            lat, lon, height = self.field.geodetic(self.position) if self.fixed else (0.0, 0.0, 0.0)
            speed = math.hypot(*self.velocity[:2]) if self.fixed else 0.0
            send(MSP_SET_RAW_GPS, struct.pack('<2B2i2H', self.fixed, self.in_use, round(lat * 1e7), round(lon * 1e7),
                                              max(0, round(height - GEOID)) if self.fixed else 0, min(65535, round(100 * speed))))

    # --- the sky

    def chopped(self, line, axes):
        """dB the blades take from a wave from there: the part of the time one is in the way."""
        if not self.rotor:
            return 0.0
        hub, radius, blades = self.rotor
        x, y, z = (sum(line[i] * a[i] for i in range(3)) for a in axes)
        h = hub[2] - self.at[2]
        if h * z <= 0:
            return 0.0
        r = math.hypot(self.at[0] + x * h / z - hub[0], self.at[1] + y * h / z - hub[1])
        return -20 * math.log10(1 - min(0.5, blades / (2 * math.pi * max(r, 0.1 * radius)))) if r < radius else 0.0

    def hear(self, c, height, climb, axes, dt):
        """The satellite's signal and its reflection from the ground, at the antenna. axes: the
        body's in the field's; the antenna looks against the third."""
        line, down = c.line, axes[2]
        sine = -line[2]
        mirrored = line[0], line[1], sine                                # the same satellite, under the ground
        side = line[0] * down[0] + line[1] * down[1]
        direct = gain(RIGHT, -side - line[2] * down[2]) - c.blocked - self.chopped(line, axes)
        angle = -side - sine * down[2]
        loss = self.chopped(mirrored, axes)
        right, left, mirror = reflection(sine)
        right *= 10 ** ((gain(RIGHT, angle) - loss - direct) / 20)
        left *= 10 ** ((gain(LEFT, angle) - loss - direct) / 20)
        c.detour, c.lengthening = 2 * height * sine, 2 * climb * sine
        phase = 2 * math.pi * (c.detour / WAVELENGTH % 1)
        # The scatter comes from a wide patch of ground and changes with every wavelength on the way
        moved = math.hypot(*self.truth[1]) / WAVELENGTH
        for w in c.scatter:
            w.tau = 1 / (0.1 + moved)
        rough = math.sqrt(SCATTER * (1 - mirror) * (right * right + left * left))
        c.echo = ((right + left) * math.sqrt(mirror) * complex(math.cos(phase), math.sin(phase))
                  + rough * complex(c.scatter[0].step(dt), c.scatter[1].step(dt)))
        steady = 1 / (1 + (0.1 * c.lengthening / WAVELENGTH) ** 2)       # beats per 0.1 s, which it averages over
        c.share = pull(c.echo, steady)
        short = min(c.detour, CORRELATOR)
        bend = c.detour - (1 - c.share) * short if abs(c.echo) > 1 else c.share * short
        c.bend += (bend - c.bend) * (1 - math.exp(-dt / 2.0))            # the carrier smooths the ranges
        both = 1 + abs(c.echo) ** 2 + 2 * c.echo.real * steady
        return STRENGTH + direct + 10 * math.log10(max(1e-3, both))

    @staticmethod
    def rises(solid, antenna):
        """Whether it stands more than 4 deg into the antenna's sky."""
        north, south, west, east, top, _ = solid.box
        away = max(north - antenna[0], antenna[0] - south, west - antenna[1], antenna[1] - east, 0.01)
        return antenna[2] - top > 0.07 * away

    def look(self, t, antenna, axes, dt):
        """Where the satellites are and how strong, for the epoch at t."""
        self.looked = t
        # What changes slowly is done once a second, in every epoch for another part of the solids and
        # the satellites: all at once would hold up the flight
        parts = max(1, round(1 / self.period))
        turn, first = self.epoch % parts, len(self.around) != parts
        for k in range(parts) if first else (turn,):
            self.around[k:k + 1] = [[s for s in self.solids[k::parts] if self.rises(s, antenna)]]
        del self.around[parts:]
        for i, c in enumerate(self.channels):
            fresh = first or i % parts == turn
            if not fresh and c.elevation < 0:
                continue
            c.local = self.field.local(c.satellite.position(t))
            d = [c.local[i] - antenna[i] for i in range(3)]
            r = math.sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2])
            c.line = line = (d[0] / r, d[1] / r, d[2] / r)
            c.range = r
            c.elevation = math.degrees(math.asin(-line[2]))
            c.azimuth = math.degrees(math.atan2(line[1], line[0])) % 360
            if c.elevation < 0:
                c.cn0 = 0.0
                continue
            if fresh:
                c.blocked = min(40.0, sum(s.along(antenna, line) * (LEAVES if s.soft else SOLID) for part in self.around for s in part))
            low = 1 + line[2]                                            # 0 overhead, 1 at the horizon
            c.cn0 = (self.hear(c, max(0.0, -antenna[2]), -self.truth[1][2], axes, dt) - 6.0 * low * low + c.strength
                     + self.rng.gauss(0.0, 0.4))

    def follow(self, t, dt):
        """Finds satellites, loses them, and collects their ephemerides."""
        wanted = sorted((c for c in self.channels if c.system in self.systems and c.elevation >= 0), key=lambda c: -c.elevation)[:CHANNELS]
        for c in self.channels:
            if c not in wanted:
                c.locked, c.found_at, c.ready_at = False, None, math.inf
            elif c.locked:
                c.faded = c.faded + dt if c.cn0 < TRACK else 0.0
                if c.faded > BRIDGE:
                    c.locked, c.found_at, c.ready_at = False, None, math.inf
                elif t >= c.ready_at:
                    c.valid_until = t + EPHEMERIS_AGE[c.system]
                    c.ready_at = math.inf
                elif c.ready_at == math.inf and c.valid_until - t < EPHEMERIS_AGE[c.system] / 2:
                    c.ready_at = self.ephemeris_at(c, t)                 # the next one in time
            elif c.cn0 < (REACQUIRE if c.ephemeris else ACQUIRE):
                c.found_at = None
            elif c.found_at is None:                                     # a weak one takes longer
                c.found_at = t + (self.rng.uniform(0.3, 1.5) if c.ephemeris
                                  else 1.0 + self.rng.expovariate(1 / (2.0 + max(0.0, 42.0 - c.cn0) * 0.6)))
            elif t >= c.found_at:
                c.locked, c.faded, c.bend = True, 0.0, 0.0
                c.ready_at = self.ephemeris_at(c, t)
            if c.valid_until < t:
                c.valid_until = -math.inf

    def ephemeris_at(self, c, t):
        return ephemeris_ready(c.satellite.frames, self.tow + t) - self.tow

    # --- the position

    def measure(self, dt, moving):
        """Ranges to the satellites in use, and how fast they change, with their errors:
        [(channel, pseudorange, rate, sigma of both)]"""
        self.clock += self.drift.step(dt) * dt
        iono, tropo, (north, east) = self.iono.step(dt), self.tropo.step(dt), (w.step(dt) for w in self.tilt)
        out = []
        for c in self.channels:
            orbit = c.orbit_error.step(dt) if c.elevation >= 0 else 0.0
            c.around.tau = 4.0 if moving else 25.0                       # reflections change on the way
            around = c.around.step(dt) if c.elevation >= 0 else 0.0
            c.used = c.locked and not c.faded and c.ephemeris and c.elevation >= self.mask
            if not c.used:
                continue
            sine = -c.line[2]
            slant = 1 / math.sqrt(1 - (0.948 * (1 - sine * sine) ** 0.5) ** 2)       # through the ionosphere, at 350 km
            noise = 0.3 * 10 ** ((45.0 - c.cn0) / 20)
            bounce = 0.25 + 1.0 * math.exp(-c.elevation / 12.0)
            error = (orbit + slant * (iono + north * c.line[0] + east * c.line[1]) + tropo / (sine + 0.02)
                     + bounce * around + c.bend + self.rng.gauss(0.0, noise))
            rough = 0.03 * 10 ** ((45.0 - c.cn0) / 20) + 0.02 * math.exp(-c.elevation / 15.0)
            rate = -sum(c.line[i] * self.truth[1][i] for i in range(3)) + self.drift.value
            rate += c.share * c.lengthening + self.rng.gauss(0.0, rough)
            out.append((c, c.range + self.clock + self.offsets[c.system] + error, rate,
                        math.sqrt(0.5 + (0.6 * slant) ** 2 + noise * noise + bounce * bounce), rough))
        return out

    def locate(self, seen):
        """Least squares: (north, east, down and the clocks; their covariance; rows; what is left of
        each range) or None"""
        names = [s for s in SYSTEMS if any(m[0].system == s for m in seen)]
        n = 3 + len(names)
        if len(seen) < n:
            return None
        # Ranges are not linear: from a guess to the solution in a few steps, each around the last
        guess = list(self.position or (0.0, 0.0, 0.0)) + [0.0] * len(names)
        weights = [1 / m[3] ** 2 for m in seen]
        for _ in range(6):
            rows, left = [], []
            for c, pseudorange, *_ in seen:
                d = [c.local[i] - guess[i] for i in range(3)]
                r = math.sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2])
                rows.append([-d[0] / r, -d[1] / r, -d[2] / r] + [float(c.system == s) for s in names])
                left.append(pseudorange - r - guess[3 + names.index(c.system)])
            found = solve(rows, weights, left, n)
            if not found:
                return None
            guess = [a + b for a, b in zip(guess, found[0])]
            if max(map(abs, found[0][:3])) < 1e-3:
                break
        return guess, found[1], rows, left

    def fix(self, t, dt):
        """The position from this epoch's ranges, smoothed with the speed."""
        seen = self.measure(dt, math.hypot(*self.truth[1]) > 0.5)
        while True:
            found = self.locate(seen)
            if not found:
                return self.no_fix()
            guess, covariance, rows, left = found
            # A range that does not fit the others is left out, as long as enough remain to tell
            off, worst = max((abs(v) / m[3], i) for i, (v, m) in enumerate(zip(left, seen)))
            if off < 3.5 or len(seen) < len(rows[0]) + 2:
                break
            seen.pop(worst)[0].used = False
        self.in_use = len(seen)
        plain = solve(rows, [1.0] * len(rows), left, len(rows[0]))
        if not plain:
            return self.no_fix()
        q = plain[1]
        self.dops = tuple(min(99.99, math.sqrt(v)) for v in (q[0][0] + q[1][1] + q[2][2], q[0][0] + q[1][1], q[2][2]))
        if self.dops[0] > 25.0:
            return self.no_fix()
        for (c, *_), v in zip(seen, left):
            c.residual = v
        # It trusts itself less when its ranges contradict each other
        spare = len(seen) - len(rows[0])
        doubt = max(1.0, sum((v / m[3]) ** 2 for v, m in zip(left, seen)) / spare) if spare > 0 else 1.0
        slow = [r[:3] + [1.0] for r in rows]
        speed = solve(slow, [1 / m[4] ** 2 for m in seen], [m[2] for m in seen], 4)
        if not speed:
            return self.no_fix()
        spare = len(seen) - 4
        wrong = max(1.0, sum(((m[2] - sum(a * b for a, b in zip(r, speed[0]))) / m[4]) ** 2 for r, m in zip(slow, seen)) / spare) if spare > 0 else 1.0
        last, self.velocity = self.velocity, speed[0][:3]
        self.speed_error = math.sqrt(wrong * (speed[1][0][0] + speed[1][1][1] + speed[1][2][2]))
        self.covariance = [doubt * covariance[i][i] for i in range(3)]
        measured = guess[:3]
        if self.position is not None:
            ahead = [self.position[i] + 0.5 * (last[i] + self.velocity[i]) * dt for i in range(3)]
            off, expected = math.dist(ahead, measured), math.sqrt(sum(self.covariance))
            if off < 30.0 + 6 * expected:
                self.averaged += 1
                # The further the ranges are from what it believes, the faster it follows them
                share = max(1 - math.exp(-dt / 12.0 * max(1.0, off / expected)), 1 / self.averaged)
                measured = [a + share * (m - a) for a, m in zip(ahead, measured)]
            else:
                self.averaged = 1                # it is somewhere else
        else:
            self.averaged = 1
        self.position = measured
        if self.fixed_at is None:
            self.fixed_at = t
        if math.hypot(*self.velocity[:2]) > 0.3:
            self.heading = math.degrees(math.atan2(self.velocity[1], self.velocity[0])) % 360

    def no_fix(self):
        self.in_use = 0
        self.position = self.velocity = self.covariance = None
        self.dops = (99.99, 99.99, 99.99)

    def moved(self):
        """The heli was put somewhere else: what was averaged so far counts no more."""
        self.averaged = 0
        self.position = self.velocity = None
        self.around = []

    def step(self, t, pos, vel, q, rates):
        """The heli at t (s, never going back), in the model's terms -> bytes for the firmware."""
        if t >= self.next_epoch:
            dt = self.period
            r = self.at
            arm = body_to_earth(q, r)
            turn = body_to_earth(q, (rates[1] * r[2] - rates[2] * r[1], rates[2] * r[0] - rates[0] * r[2], rates[0] * r[1] - rates[1] * r[0]))
            self.truth = tuple(pos[i] + arm[i] for i in range(3)), tuple(vel[i] + turn[i] for i in range(3))
            self.look(t, self.truth[0], [body_to_earth(q, a) for a in ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))], dt)
            self.follow(t, dt)
            self.fix(t, dt)
            self.epoch += 1
            # epochs lie on whole multiples of the period in GPS time, as in a real one
            self.next_epoch = (math.floor((self.tow + t) / dt + 1e-6) + 1) * dt - self.tow
            data = b''.join(self.message(*m, t) for m, rate in sorted(self.rates.items()) if rate and self.epoch % rate == 0)
            if data:
                self.outbox.append((t + self.LATENCY, data))
        if not self.outbox or self.outbox[0][0] > t:
            return b''
        out = b''.join(d for due, d in self.outbox if due <= t)
        self.outbox = [m for m in self.outbox if m[0] > t]
        return out

    # --- what it says

    @property
    def fixed(self):
        return self.position is not None

    def accuracy(self):
        """(horizontal, vertical) 1-sigma as the receiver estimates it, m"""
        if not self.fixed:
            return 9999.0, 9999.0
        return math.sqrt(self.covariance[0] + self.covariance[1]), math.sqrt(self.covariance[2])

    def error(self):
        """What the receiver cannot know: how far off it is, (horizontal, up), m"""
        if not self.fixed:
            return None
        d = [self.position[i] - self.truth[0][i] for i in range(3)]
        return math.hypot(d[0], d[1]), -d[2]

    def known_time(self, t):
        """It has the time once one satellite's message was read for a while."""
        return self.fixed_at is not None or any(c.locked and c.ephemeris for c in self.channels)

    def summary(self, t):
        """For the page: the sky and the fix."""
        r1 = lambda v: round(v, 1)
        error = self.error()
        lat, lon, height = self.field.geodetic(self.position) if self.fixed else (None, None, None)
        now = self.utc + datetime.timedelta(seconds=t)
        return {
            'fixed': self.fixed, 'used': self.in_use if self.fixed else 0, 'pdop': round(self.dops[0], 2), 'hdop': round(self.dops[1], 2),
            'vdop': round(self.dops[2], 2), 'accuracy': [r1(v) for v in self.accuracy()], 'error': error and [round(v, 2) for v in error],
            'lat': lat and round(lat, 7), 'lon': lon and round(lon, 7), 'alt': height and r1(height - GEOID),
            'firstFix': self.fixed_at and r1(self.fixed_at), 'utc': now.strftime('%Y-%m-%d %H:%M:%S'), 'rate': round(1 / self.period, 1),
            'mask': self.mask,
            'sats': [[c.system, c.number, r1(c.elevation), r1(c.azimuth), r1(c.cn0) if c.locked else 0,
                      'used' if c.used and self.fixed else 'locked' if c.locked else 'seen', r1(c.blocked),
                      round(20 * math.log10(max(abs(c.echo), 1e-3)))]
                     for c in self.channels if c.elevation >= 0 and c.system in self.systems],
        }

    def message(self, group, number, t):
        """One periodic message; b'' for one it does not have."""
        make = self.MESSAGES.get((group, number))
        if not make:
            return b''
        body = make(self, t)
        return body if group == 0xF0 else ubx(group, number, body)

    def time_of_week(self, t):
        return round(((self.tow + t) % WEEK) * 1000)

    def nav_pvt(self, t):
        now = self.utc + datetime.timedelta(seconds=t)
        known = self.known_time(t)
        lat, lon, height = self.field.geodetic(self.position) if self.fixed else (0.0, 0.0, 0.0)
        v = self.velocity if self.fixed else (0.0, 0.0, 0.0)
        ground = math.hypot(v[0], v[1])
        mm = lambda x: max(-2 ** 31, min(2 ** 31 - 1, round(1000 * x)))
        h, up = self.accuracy()
        turning = math.degrees(min(math.pi, self.speed_error / max(ground, 0.05)))
        return struct.pack(
            '<IH6BIi4B4i2I5i2IHB5xihH', self.time_of_week(t), now.year, now.month, now.day, now.hour, now.minute, now.second,
            7 if known else 0, 25 if self.fixed else 0xFFFFFFFF, now.microsecond * 1000,
            3 if self.fixed else 0, 1 if self.fixed else 0, 0, self.in_use if self.fixed else 0,
            round(lon * 1e7), round(lat * 1e7), mm(height), mm(height - GEOID if self.fixed else 0.0), mm(h), mm(up),
            mm(v[0]), mm(v[1]), mm(v[2]), mm(ground), round(self.heading * 1e5), mm(self.speed_error if self.fixed else 99.0),
            round((turning if self.fixed else 180.0) * 1e5), round(100 * self.dops[0]), 0, 0, 0, 0)

    def nav_sat(self, t):
        listed = [c for c in self.channels if c.elevation >= 0 and c.system in self.systems][:42]
        out = struct.pack('<IBB2x', self.time_of_week(t), 1, len(listed))
        for c in listed:
            quality = (7 if c.cn0 > 30 else 4) if c.locked else 1
            flags = quality | (c.used and self.fixed) << 3 | 1 << 4 | (1 if c.ephemeris else 0) << 8 | c.ephemeris << 11
            out += struct.pack('<BBBbhhI', GNSS_ID[c.system], c.number, max(0, min(63, round(c.cn0))) if c.locked else 0,
                               round(c.elevation), round(c.azimuth), max(-32768, min(32767, round(10 * c.residual))) if c.used else 0, flags)
        return out

    def nav_posllh(self, t):
        lat, lon, height = self.field.geodetic(self.position) if self.fixed else (0.0, 0.0, 0.0)
        return struct.pack('<I4i2I', self.time_of_week(t), round(lon * 1e7), round(lat * 1e7), round(1000 * height),
                           round(1000 * (height - GEOID)), *(round(1000 * v) for v in self.accuracy()))

    def nav_velned(self, t):
        v = [round(100 * x) for x in (self.velocity if self.fixed else (0, 0, 0))]
        return struct.pack('<I3i2Ii2I', self.time_of_week(t), *v, round(math.hypot(*v)), round(math.hypot(*v[:2])),
                           round(self.heading * 1e5), round(100 * self.speed_error), 500000)

    def nav_status(self, t):
        return struct.pack('<I4B2I', self.time_of_week(t), 3 if self.fixed else 0, 0x0D if self.fixed else 0, 0, 0,
                           round(1000 * (self.fixed_at or 0)), round(1000 * t))

    def nav_dop(self, t):
        p, h, v = (round(100 * d) for d in self.dops)
        return struct.pack('<I7H', self.time_of_week(t), p, p, h, v, h, h, h)

    def nmea(self, body):
        check = 0
        for ch in body:
            check ^= ord(ch)
        return ('$%s*%02X\r\n' % (body, check)).encode()

    def nmea_place(self):
        if not self.fixed:
            return ',,,'
        lat, lon, _ = self.field.geodetic(self.position)
        part = lambda v, digits: '%0*d%08.5f' % (digits, int(abs(v)), (abs(v) % 1) * 60)
        return '%s,%s,%s,%s' % (part(lat, 2), 'NS'[lat < 0], part(lon, 3), 'EW'[lon < 0])

    def gga(self, t):
        now = self.utc + datetime.timedelta(seconds=t)
        height = self.field.geodetic(self.position)[2] - GEOID if self.fixed else 0.0
        return self.nmea('GNGGA,%s.%02d,%s,%d,%02d,%.2f,%s,M,%.1f,M,,' % (
            now.strftime('%H%M%S'), now.microsecond // 10000, self.nmea_place(), self.fixed, min(99, self.in_use if self.fixed else 0),
            self.dops[1], '%.1f' % height if self.fixed else '', GEOID))

    def rmc(self, t):
        now = self.utc + datetime.timedelta(seconds=t)
        speed = math.hypot(*self.velocity[:2]) * 3600 / 1852 if self.fixed else 0.0
        return self.nmea('GNRMC,%s.%02d,%s,%s,%.3f,%.2f,%s,,,%s' % (
            now.strftime('%H%M%S'), now.microsecond // 10000, 'VA'[self.fixed], self.nmea_place(), speed, self.heading,
            now.strftime('%d%m%y'), 'NA'[self.fixed]))

    MESSAGES = {(0x01, 0x02): nav_posllh, (0x01, 0x03): nav_status, (0x01, 0x04): nav_dop, (0x01, 0x07): nav_pvt,
                (0x01, 0x12): nav_velned, (0x01, 0x35): nav_sat, (0xF0, 0x00): gga, (0xF0, 0x04): rmc}

    # --- what it is told

    def feed(self, t, data):
        """Bytes from the firmware: every UBX command is carried out and answered."""
        buffer = self.buffer
        buffer += data
        while True:
            i = buffer.find(b'\xb5\x62')
            if i < 0:
                del buffer[:max(0, len(buffer) - 1)]           # NMEA-style commands ($PUBX: the baud rate) have no effect
                return
            del buffer[:i]
            if len(buffer) < 6:
                return
            size = buffer[4] | buffer[5] << 8
            if size > 1024:
                del buffer[:2]
                continue
            if len(buffer) < 8 + size:
                return
            frame = bytes(buffer[:8 + size])
            if ubx(frame[2], frame[3], frame[6:-2]) == frame:
                del buffer[:8 + size]
                self.outbox.append((t, self.command(frame[2], frame[3], frame[6:-2])))
            else:
                del buffer[:2]

    def command(self, group, number, body):
        """-> the answer"""
        if (group, number) == (0x0A, 0x04) and not body:                 # MON-VER
            return ubx(group, number, b'SIM'.ljust(30, b'\0') + b'SIM'.ljust(10, b'\0') + b'PROTVER=18.00'.ljust(30, b'\0'))
        if group == 0x01 and not body and (group, number) in self.MESSAGES:       # a message, once
            return self.message(group, number, self.looked if self.looked > 0 else 0.0)
        if group != 0x06:
            return b''
        extra, done = b'', False
        if number == 0x01 and len(body) in (3, 8):                       # CFG-MSG: this one, every n-th epoch
            kind = body[0], body[1]
            done = kind in self.MESSAGES or kind[0] == 0xF0
            if done:
                self.rates[kind] = body[2] if len(body) == 3 else body[3]
        elif number == 0x08 and len(body) == 6:                          # CFG-RATE
            measure, each = struct.unpack_from('<2H', body)
            done = measure >= 40 and each >= 1                           # up to 25 Hz
            if done:
                self.period = measure * each / 1000
                self.next_epoch = 0.0
        elif number == 0x24 and len(body) == 36:                         # CFG-NAV5
            if body[0] & 2:
                self.mask = float(struct.unpack_from('<b', body, 12)[0])
            done = True
        elif number == 0x3E and not body:                                # CFG-GNSS, asked
            blocks = b''.join(struct.pack('<4BI', i, *channels, 0, 0x10000 | (i in on)) for on in [{GNSS_ID[s] for s in self.systems}]
                              for i, channels in ((0, (8, 16)), (1, (0, 3)), (2, (8, 12)), (3, (8, 16)), (5, (0, 4)), (6, (8, 14))))
            extra, done = ubx(group, number, bytes([0, CHANNELS, CHANNELS, 6]) + blocks), True
        elif number == 0x3E and len(body) >= 4 and len(body) == 4 + 8 * body[3]:
            for i in range(body[3]):
                which, _, _, _, flags = struct.unpack_from('<4BI', body, 4 + 8 * i)
                for s in self.fitted:
                    if GNSS_ID[s] == which:
                        (self.systems.add if flags & 1 else self.systems.discard)(s)
            done = True
        elif number in (0x00, 0x09, 0x16):                               # port, save, SBAS: nothing to do here
            done = True
        return extra + ubx(0x05, done, bytes([group, number]))


def ubx(group, number, body):
    a = b = 0
    head = struct.pack('<BBH', group, number, len(body))
    for v in head + body:
        a = (a + v) & 0xFF
        b = (b + a) & 0xFF
    return b'\xb5\x62' + head + body + bytes((a, b))


def firmware_commands(provider='UBLOX', port=4):
    """CLI: this receiver, on this UART of the SITL (for MSP no UART is used)."""
    return ['feature GPS', 'serial %d 2 115200 115200 0 115200' % (port - 1), 'set gps_provider = %s' % provider]


def provider_for(port, patience=8.0):
    """How the firmware can get the position: 'UBLOX', or 'MSP' for one whose SITL ends when a GPS
    driver changes the baud rate, as all of them do first (without rotorflight-firmware#673, the
    tcpSetBaudRate in drivers/serial_tcp.c). It runs set up for UBLOX, on host time. port: TCP."""
    end, seen = time.time() + patience, b''
    try:
        with socket.create_connection(('127.0.0.1', port), timeout=patience) as connection:
            while time.time() < end:
                data = connection.recv(4096)
                if not data:
                    break
                seen += data
                if b'\xb5\x62\x06' in seen:     # its first settings come after all the baud rates
                    return 'UBLOX'
    except OSError:
        pass
    return 'MSP'


def parse_systems(text):
    """'GPS,GAL' -> the systems; ValueError for anything else"""
    systems = tuple(s for s in SYSTEMS if s in text.upper().split(','))
    if len(systems) != len(text.split(',')):
        raise ValueError('systems out of %s, separated by commas, not %r' % (', '.join(SYSTEMS), text))
    return systems


def parse_place(text):
    """'50.4989,9.9539,905' -> latitude, longitude in deg, m above sea level"""
    v = [float(x) for x in text.split(',')]
    if len(v) == 2:
        v.append(0.0)
    if len(v) != 3 or not -85 <= v[0] <= 85 or not -180 <= v[1] <= 180 or not -500 <= v[2] <= 9000:
        raise ValueError('LATITUDE,LONGITUDE[,HEIGHT] in degrees and metres above sea level, not %r' % text)
    return tuple(v)
