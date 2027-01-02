"""What stands on the flying field of the simulator (gui/field.json), and what of a heli hits it.

Every obstacle is made of convex solids: prisms along the runway (hut, roof, tables, fence) and
cylinders (trunks, posts, bales, the layers of a tree's crown). Hard ones carry the heli and push
it back, on the contact points and with the spring, damper and friction that Heli.contact() has for
the ground. Crowns are soft: nothing stands on leaves, but a rotor does not survive them.

The axes are the model's: north (along the runway), east (right of it), down, in metres from
the start point.
"""
import json
import math
import os

from heli_model import body_to_earth

FIELD = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'gui', 'field.json')
CELL = 8.0                    # m, of the map that finds what is near
MARGIN = 2.5                  # m around a cell that it knows of: the most that near() can look for
TOUCH = 0.01                  # m between a disk and a solid that count as a hit
TURNING = 0.15                # of the headspeed: a slower rotor breaks nothing
SIDE_HIT = 2.0                # m/s into the side of something: a crash
HARD_LANDING = 4.0            # m/s down onto something, or the ground: a crash


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def inside_all(planes, near=0.0, far=math.inf):
    """Length of the ray's part between near and far that is behind all planes, each given as
    (how fast the ray leaves it, how far in front of it the ray starts)."""
    near = max(near, 0.0)
    for speed, front in planes:
        if abs(speed) < 1e-12:
            if front > 0:
                return 0.0
        elif speed > 0:
            far = min(far, -front / speed)
        else:
            near = max(near, -front / speed)
    return max(0.0, far - near)


class Prism:
    """A convex outline, [(right, up), ...] counter-clockwise as seen looking along the runway
    from its start with up to the top, drawn out along the runway."""

    def __init__(self, name, outline, start, end, soft=False):
        self.name, self.soft = name, soft
        self.start, self.end = start, end
        self.edges = []               # (point, direction, length, outward normal)
        for (x0, y0), (x1, y1) in zip(outline, outline[1:] + outline[:1]):
            length = math.hypot(x1 - x0, y1 - y0)
            tx, ty = (x1 - x0) / length, (y1 - y0) / length
            self.edges.append((x0, y0, tx, ty, length, ty, -tx))
        right, up = zip(*outline)
        self.box = (start, end, min(right), max(right), -max(up), -min(up))

    def closest(self, p):
        """The solid's point closest to p: p itself if it is inside."""
        n = min(max(p[0], self.start), self.end)
        x, y = p[1], -p[2]
        best, at, outside = math.inf, None, False
        for x0, y0, tx, ty, length, nx, ny in self.edges:
            dx, dy = x - x0, y - y0
            if dx * nx + dy * ny > 0.0:
                outside = True
                s = min(max(dx * tx + dy * ty, 0.0), length)
                cx, cy = x0 + s * tx, y0 + s * ty
                d = (x - cx) ** 2 + (y - cy) ** 2
                if d < best:
                    best, at = d, (n, cx, -cy)
        return at if outside else (n, x, -y)

    def push(self, p):
        """How deep p is inside, and the direction further in from the nearest face; None: outside."""
        if not self.start < p[0] < self.end:
            return None
        depth, into = p[0] - self.start, (1.0, 0.0, 0.0)
        if self.end - p[0] < depth:
            depth, into = self.end - p[0], (-1.0, 0.0, 0.0)
        for x0, y0, _, _, _, nx, ny in self.edges:
            d = -((p[1] - x0) * nx + (-p[2] - y0) * ny)
            if d <= 0.0:
                return None
            if d < depth and ny > -0.99:                # nothing is pushed out through the bottom
                depth, into = d, (0.0, -nx, ny)
        return depth, into

    def along(self, p, line):
        """How many metres of the ray from p (a unit vector) lie inside."""
        planes = [(line[1] * nx - line[2] * ny, (p[1] - x0) * nx + (-p[2] - y0) * ny) for x0, y0, _, _, _, nx, ny in self.edges]
        return inside_all(planes + [(line[0], p[0] - self.end), (-line[0], self.start - p[0])])


class Cylinder:
    """Around the line from a to b."""

    def __init__(self, name, a, b, radius, soft=False):
        self.name, self.soft, self.radius = name, soft, radius
        self.mid = tuple((a[i] + b[i]) / 2 for i in range(3))
        self.half = math.dist(a, b) / 2
        self.axis = tuple((b[i] - a[i]) / (2 * self.half) for i in range(3))
        self.box = ()
        for i in range(3):
            reach = self.half * abs(self.axis[i]) + radius * math.sqrt(max(0.0, 1 - self.axis[i] ** 2))
            self.box += (self.mid[i] - reach, self.mid[i] + reach)
        self.upright = abs(self.axis[2]) > 0.99

    def split(self, p):
        """p from the middle: how far along the axis, the vector away from it, its length."""
        d = [p[i] - self.mid[i] for i in range(3)]
        along = dot(d, self.axis)
        off = [d[i] - along * self.axis[i] for i in range(3)]
        return along, off, math.sqrt(dot(off, off))

    def closest(self, p):
        along, off, r = self.split(p)
        s = min(max(along, -self.half), self.half)
        k = self.radius / r if r > self.radius else 1.0
        return tuple(self.mid[i] + s * self.axis[i] + k * off[i] for i in range(3))

    def push(self, p):
        along, off, r = self.split(p)
        end = self.half - abs(along)
        depth = self.radius - r
        if end <= 0.0 or depth <= 0.0:
            return None
        if r > 1e-9 and (depth <= end or self.upright and along * self.axis[2] > 0):
            return depth, tuple(-x / r for x in off)
        sign = -1.0 if along > 0 else 1.0
        return end, tuple(sign * x for x in self.axis)

    def along(self, p, line):
        """How many metres of the ray from p (a unit vector) lie inside."""
        at, off, _ = self.split(p)
        slope = dot(line, self.axis)
        across = [line[i] - slope * self.axis[i] for i in range(3)]
        a, b, c = dot(across, across), dot(off, across), dot(off, off) - self.radius ** 2
        if a < 1e-12:
            near, far = (0.0, math.inf) if c < 0 else (0.0, 0.0)
        else:
            root = b * b - a * c
            if root <= 0:
                return 0.0
            near, far = (-b - math.sqrt(root)) / a, (-b + math.sqrt(root)) / a
        return inside_all([(slope, at - self.half), (-slope, -at - self.half)], near, far)


def disk_hits(centre, normal, radius, solid):
    """Whether a flat disk (a rotor) comes within TOUCH of a solid: from one to the closest point
    of the other, back and forth, ends at a point of both if there is one. If not, the solid is
    soon all behind the plane through its closest point, and the disk all in front of it. Each
    step starts a bit ahead, in the direction of the last one: along a round solid that takes
    a tenth of the steps."""
    p = last = centre
    for step in range(200):                      # 150 at most in 60000 random cases, mostly one
        ahead = step / (step + 3)
        p, last = tuple(p[i] + ahead * (p[i] - last[i]) for i in range(3)), p
        q = solid.closest(p)
        gap = math.dist(p, q)
        if gap > 1e-9:
            u = [(q[i] - p[i]) / gap for i in range(3)]
            rim = radius * math.sqrt(max(0.0, 1.0 - dot(u, normal) ** 2))
            if dot(centre, u) + rim < dot(q, u) - TOUCH:
                return False
        d = [q[i] - centre[i] for i in range(3)]
        off = dot(d, normal)
        d = [d[i] - off * normal[i] for i in range(3)]
        r = math.sqrt(dot(d, d))
        k = radius / r if r > radius else 1.0
        p = tuple(centre[i] + k * d[i] for i in range(3))
        if math.dist(p, q) < TOUCH:
            return True
    return True


def read_field(path=FIELD):
    with open(path, encoding='utf-8') as f:
        return json.load(f)


def solids_of(field):
    block = lambda name, right, width, height, start, end: Prism(
        name, [(right - width / 2, 0.0), (right + width / 2, 0.0), (right + width / 2, height), (right - width / 2, height)], start, end)
    solids = []
    hut, roof = field['hut'], field['hut']['roof']
    solids.append(block('the hut', hut['right'], hut['width'], hut['height'],
                        hut['along'] - hut['length'] / 2, hut['along'] + hut['length'] / 2))
    solids.append(Prism('the hut', [(hut['right'] - roof['width'] / 2, roof['low']), (hut['right'] + roof['width'] / 2, roof['low']),
                                    (hut['right'], roof['ridge'])],
                        hut['along'] - roof['length'] / 2, hut['along'] + roof['length'] / 2))
    fence = field['fence']
    solids.append(block('the fence', fence['right'], 0.12, fence['height'], fence['from'], fence['to']))
    sock = field['windsock']
    solids.append(Cylinder('the windsock', (sock['along'], sock['right'], 0.0), (sock['along'], sock['right'], -sock['height']), sock['radius']))
    tables = field['tables']
    bench, half = tables['bench'], tables['length'] / 2
    for along, right in tables['at']:
        solids.append(block('a table', right, tables['width'], tables['height'], along - half, along + half))
        solids += [block('a bench', right + s * bench['off'], bench['width'], bench['height'], along - half, along + half) for s in (-1, 1)]
    bale = field['bale']
    for along, right, turn in field['bales']:
        # on the page the axis is its x (right), turned about its y (up)
        n, e = (bale['length'] / 2 * v for v in (math.sin(turn), math.cos(turn)))
        solids.append(Cylinder('a hay bale', (along - n, right - e, -bale['up']), (along + n, right + e, -bale['up']), bale['radius']))
    for along, right, kind, scale in field['trees']:
        kind = field['kinds'][kind]
        upright = lambda low, high, r, soft: Cylinder('a tree', (along, right, -low * scale), (along, right, -high * scale), r * scale, soft)
        if kind['trunk']:
            solids.append(upright(0.0, kind['trunk'][1], kind['trunk'][0], False))
        solids += [upright(low, high, r, True) for low, high, r in kind['crown']]
    return solids


class Obstacles:
    """The solids of a field, and which of them are near."""

    def __init__(self, solids):
        self.solids = solids
        self.top = min((s.box[4] for s in solids), default=0.0) - MARGIN
        self.cells = {}
        cell = lambda x: math.floor(x / CELL)
        for s in solids:
            n0, n1, e0, e1 = s.box[:4]
            for i in range(cell(n0 - MARGIN), cell(n1 + MARGIN) + 1):
                for k in range(cell(e0 - MARGIN), cell(e1 + MARGIN) + 1):
                    self.cells.setdefault((i, k), []).append(s)

    def near(self, pos, reach):
        """The solids that something within `reach` of pos may touch."""
        n, e, d = pos
        if reach > MARGIN:                       # larger than the cells are made for: a look at all
            solids = self.solids
        elif d < self.top:
            return ()
        else:
            solids = self.cells.get((math.floor(n / CELL), math.floor(e / CELL)), ())
        return [s for s in solids
                if s.box[0] - reach < n < s.box[1] + reach and s.box[2] - reach < e < s.box[3] + reach
                and s.box[4] - reach < d < s.box[5] + reach]


class Collider:
    """One heli against the obstacles: gives the model what it can touch, and says what broke it."""

    def __init__(self, obstacles, heli, shape):
        """shape: the airframe that is drawn (its tail rotor is what hits), at the heli's size."""
        self.obstacles, self.heli = obstacles, heli
        k = heli.rotor_radius / shape['main_rotor']['radius']
        tail = shape['tail_rotor']
        cg = getattr(heli, 'cg', (0.0, 0.0, heli.cg_height))
        self.hub_at = (-cg[0], -cg[1], cg[2] - heli.hub_height)
        self.tail_at = (tail['x'] * k - cg[0], tail['y'] * k - cg[1], cg[2] - tail['z'] * k)
        self.tail_radius = tail['radius'] * k
        self.body = max(math.hypot(*p) for p in heli.skid_points) + 0.1
        self.reach = max(math.hypot(*self.hub_at) + heli.rotor_radius, math.hypot(*self.tail_at) + self.tail_radius) + 0.1
        self.close = ()

    def look(self):
        """To be called every few steps: what is near enough to matter until the next look."""
        heli = self.heli
        self.close = self.obstacles.near(heli.pos, max(self.reach, self.body))
        heli.obstacles = [s for s in self.close if not s.soft and math.dist(s.closest(heli.pos), heli.pos) < self.body]

    def at(self, rb):
        re = body_to_earth(self.heli.q, rb)
        return tuple(self.heli.pos[i] + re[i] for i in range(3))

    def knock(self):
        """(what happened, None) if the body hit something too fast since the last call."""
        hits, self.heli.impact = self.heli.impact, []
        for speed, into, solid in hits:
            if into[2] > 0.7:                            # from above
                if speed > HARD_LANDING:
                    return 'Hard landing on %s, %.1f m/s' % (solid.name, speed)
            elif speed > SIDE_HIT:
                return 'Flew into %s' % solid.name
        return None

    def strike(self):
        """What the rotors, or the body among leaves, have hit; None: nothing."""
        heli = self.heli
        if not self.close:
            return None
        if heli.w > TURNING * heli.nominal_w:
            for what, at, normal, radius in (('The blades', self.hub_at, (0.0, 0.0, -1.0), heli.rotor_radius),
                                             ('The tail rotor', self.tail_at, (0.0, 1.0, 0.0), self.tail_radius)):
                centre, normal = self.at(at), body_to_earth(heli.q, normal)
                for s in self.close:
                    if disk_hits(centre, normal, radius, s):
                        return '%s hit %s' % (what, s.name)
        for s in self.close:
            if s.soft and (s.push(heli.pos) or any(s.push(self.at(rb)) for rb in heli.skid_points)):
                return 'Flew into %s' % s.name
        return None

    def in_leaves(self):
        """Whether the heli, or its rotor, reaches into the crown of a tree."""
        heli = self.heli
        centre, normal = self.at(self.hub_at), body_to_earth(heli.q, (0.0, 0.0, -1.0))
        return any(s.soft and disk_hits(centre, normal, heli.rotor_radius, s) for s in self.close)
