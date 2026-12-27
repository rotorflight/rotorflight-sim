"""
A flybarless RC helicopter from physical data alone: PhysicalHeli.

Everything comes from an airframe file (heli/airframes/<name>.json): the parts with their
masses and places, the blades, the hub, the drive and the pack. The same file shapes the 3D
model in the page, so what is seen is what is computed.

  body        mass, centre of gravity and inertia tensor summed over the parts; Newton-Euler
              with the full tensor (Ixz couples roll and yaw)
  main rotor  every blade on its own at its real azimuth, 2000 times a second: blade
              elements with lift, stall, reverse flow and drag, and the blade's flapping
              about the hub (centrifugal stiffening, damper spring, Coriolis moments of the
              body's rates, its own weight). Hub forces and moments follow from the blades,
              so control phase, rate response, translational lift, flapback, the torque
              reaction, autorotation and the 2/rev shake are results, not inputs
  inflow      momentum theory with the vortex ring range and the ground effect
              (Heli.update_inflow), the first harmonics after Pitt and Peters (they take a
              good part of the rate damping), Glauert's fore-aft skew in forward flight
  tail rotor  blade element and momentum theory in closed form with its own inflow; the
              axial flow gives yaw damping and weathervaning, its power loads the rotor
  drive       motor from Kv, resistance and no-load current behind the ESC's lag, gear and
              one-way bearing; the pack of Heli
  airframe    drag areas along the three axes at the centre of pressure, in the rotor's
              downwash; the tail fin and, if there is one, the stabilizer

Not modelled: lead-lag and torsion of the blades, blade flexing, an unbalanced rotor, and the
rotor's wake hitting the tail rotor.

Import it through heli_model (load_model('fbl700')). Only the Python standard library.
"""

import json
import math
import os

from heli_model import G, Heli, body_to_earth, earth_to_body, induced_velocity, qmul, qnorm

RHO = 1.225
AIRFRAMES = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'airframes')
ELEMENTS = 5
ROTOR_EVERY = 2            # body steps per rotor step: 5 deg of azimuth at 1800 rpm
TIP_LOSS = 0.97            # the outer 3 % of the radius carry no lift


def read_airframe(name):
    path = name if os.path.isfile(name) else os.path.join(AIRFRAMES, name + '.json')
    with open(path) as f:
        return json.load(f)


def mass_properties(airframe):
    """(mass, centre of gravity (x, y, z up), inertia (Ixx, Iyy, Izz, Ixz) about it) in the
    airframe's axes turned to body FRD (z down, so Ixz changes sign with it). Parts are
    boxes. The main blades hang on their flapping hinges: their mass counts at the hub, their
    inertia belongs to the rotor."""
    mr = airframe['main_rotor']
    parts = [(p['mass'], p['at'], p['size']) for p in airframe['parts']]
    parts.append((mr['blades'] * mr['blade_mass'], (0.0, 0.0, mr['hub_z']), (0.0, 0.0, 0.0)))
    m = sum(p[0] for p in parts)
    cg = [sum(p[0] * p[1][i] for p in parts) / m for i in range(3)]
    ixx = iyy = izz = ixz = 0.0
    for pm, at, (a, b, c) in parts:
        x, y, z = (at[i] - cg[i] for i in range(3))
        ixx += pm * (y * y + z * z + (b * b + c * c) / 12)
        iyy += pm * (x * x + z * z + (a * a + c * c) / 12)
        izz += pm * (x * x + y * y + (a * a + b * b) / 12)
        ixz -= pm * x * z
    return m, cg, (ixx, iyy, izz, ixz)


class PhysicalHeli(Heli):
    thrust_inflow = None
    stall_limit = None                 # every blade element stalls on its own
    tail_throttle = 0.0

    def __init__(self, airframe='fbl700', pack_temp=None, sign_roll=1.0, sign_pitch=1.0, sign_yaw=1.0):
        a = self.airframe = read_airframe(airframe)
        mr, tr, drive, pack, aero = (a[k] for k in ('main_rotor', 'tail_rotor', 'drive', 'battery', 'aero'))
        self.mass, self.cg, self.inertia = mass_properties(a)
        size = a.get('shape', {}).get('scale', 1.0)                       # of the 700's
        ixx, iyy, izz, ixz = self.inertia
        self.inv_det = 1.0 / (ixx * izz - ixz * ixz)

        # what the parent and the bridge ask for
        self.rotor_radius = R = mr['radius']
        self.blades = mr['blades']
        self.area = math.pi * R * R
        self.v_hover = math.sqrt(self.mass * G / (2 * RHO * self.area))
        self.cg_height, self.hub_height = self.cg[2], mr['hub_z']
        self.gyration = tuple(math.sqrt(i / self.mass) for i in (ixx, iyy, izz))
        self.motor_poles = drive['motor_poles']
        self.tail_ratio = tr['ratio']
        self.esc_tau = drive['esc_tau']
        self.skid_x = 0.5 * (a['skids']['x'][0] - a['skids']['x'][1])
        self.skid_y = a['skids']['y']

        # blades: uniform from root to tip
        r0 = mr['root']
        self.chord = mr['chord']
        self.blade_s = mr['blade_mass'] * (R + r0) / 2                    # first moment, kg m
        self.blade_i = mr['blade_mass'] * (R * R + R * r0 + r0 * r0) / 3  # about the shaft
        self.k_hub, self.hinge = mr['hub_spring'], mr['hinge_offset']
        self.flap_damping = mr['flap_damping']
        foil = mr['airfoil']
        self.cla, self.cl_max, self.cd0, self.cd2 = (foil[k] for k in ('lift_slope', 'cl_max', 'cd0', 'cd2'))
        self.alpha_stall = self.cl_max / self.cla
        self.theta_coll = math.radians(mr['collective_deg'])
        self.theta_cyc = math.radians(mr['cyclic_deg'])
        span = TIP_LOSS * R - r0
        self.elements = [r0 + span * (i + 0.5) / ELEMENTS for i in range(ELEMENTS)]
        self.el_area = 0.5 * RHO * self.chord * span / ELEMENTS
        # the lost tip still drags
        self.tip_drag = 0.5 * RHO * self.chord * R * (1 - TIP_LOSS) * self.cd0 * R ** 3

        self.tail = tr
        self.tail_theta = math.radians(tr['pitch_deg'])
        self.tail_k = 0.5 * RHO * tr['lift_slope'] * tr['chord'] * tr['blades'] * tr['radius'] ** 3
        self.tail_area = math.pi * tr['radius'] ** 2
        self.tail_tmax = tr['ct_sigma_max'] * RHO * tr['blades'] * tr['chord'] * tr['radius'] ** 3
        self.tail_profile = RHO * tr['blades'] * tr['chord'] * tr['radius'] ** 4 * tr['cd0'] / 8

        self.kt = 60.0 / (2 * math.pi * drive['motor_kv'])                # N m / A = V s
        self.r_motor, self.i0 = drive['motor_resistance'], drive['no_load_current']
        self.efficiency = drive['gear_efficiency']
        self.rotor_j = (self.blades * self.blade_i + 2.0e-4 * size ** 5              # with the head
                        + drive['motor_inertia'] * drive['gear_ratio'] ** 2)
        self.cda = aero['drag_area']

        super().__init__(nominal_rpm=a['nominal_rpm'], gear_ratio=drive['gear_ratio'], pack_cells=pack['cells'],
                         pack_ah=pack['capacity_ah'], pack_r=pack['resistance'], pack_temp=pack_temp,
                         cyclic_scale=1.0, yaw_scale=1.0,
                         sign_roll=sign_roll, sign_pitch=sign_pitch, sign_yaw=sign_yaw)
        body = lambda x, y, z: (x - self.cg[0], y - self.cg[1], self.cg[2] - z)      # airframe -> body FRD
        self.skid_points = [body(x, s * self.skid_y, 0.0) for x in a['skids']['x'] for s in (1, -1)]
        self.skid_points += [body(0.0, 0.0, self.hub_height)]                        # head, nose, fin tip
        self.skid_points += [body(*p) for p in a.get('contacts', (
            (0.40 * size, 0.0, 0.17 * size), (aero['fin']['x'], 0.0, 0.035 * size)))]
        self.hub_at = body(0.0, 0.0, self.hub_height)
        self.tail_at = body(tr['x'], tr['y'], tr['z'])
        self.cp_at = body(*aero['pressure_centre'])
        self.fin_at = body(aero['fin']['x'], 0.0, aero['fin']['z'])
        self.fin_k = 0.5 * RHO * aero['fin']['area'] * aero['fin']['lift_slope']
        self.stabilizer = stab = aero.get('stabilizer')
        if stab:
            self.stab_at, self.stab_k = body(stab['x'], 0.0, stab['z']), 0.5 * RHO * stab['area']
        self.coll_hover = self.hover_collective()
        self.Zcol = -G / self.coll_hover
        self.reset()

    def reset(self):
        super().reset()
        self.psi = 0.0                                 # azimuth of blade 0 from the nose, clockwise
        self.beta = [0.0] * self.blades                # flap angle, up
        self.beta_dot = [0.0] * self.blades
        self.vi_s = self.vi_c = 0.0                    # inflow harmonics at the tip, m/s
        self.tail_vi = 0.0
        self.acc_pq = (0.0, 0.0)
        self.loads, self.rotor_step = None, 0          # the rotor's last forces
        self.coning = 0.0
        self.shaft_torque = 0.0
        self.motor_current = 0.0

    # --- main rotor

    def rotor(self, dt, th0, th_s, th_c, u, v, w_up, p, q, fz):
        """One step of the blades: pitch th0 + th_s sin(psi) + th_c cos(psi); hub velocity
        through the air u, v (body) and w_up; specific force fz along body z. Returns the
        hub force (x, y, up), the hub moment (roll, pitch) and the aerodynamic torque."""
        R, W, vi = self.rotor_radius, self.w, self.vi
        cla, cl_max, stall, cd0, cd2 = self.cla, self.cl_max, self.alpha_stall, self.cd0, self.cd2
        half, elements = self.el_area, self.elements
        sin, cos, atan2, sqrt = math.sin, math.cos, math.atan2, math.sqrt
        vx = math.hypot(u, v)
        kx = ky = 0.0
        if vx > 0.5:
            # Glauert's skew: less inflow at the leading edge of the disk, more at the rear
            chi = atan2(vx, abs(w_up + vi) + 0.1)
            k = 15 * math.pi / 32 * math.tan(chi / 2) * vi / (vx * R)
            kx, ky = -k * u, -k * v
        gs, gc = self.vi_s / R + ky, self.vi_c / R + kx
        fx = fy = fup = mroll = mpitch = torque = ms = mc = 0.0
        beta_s = beta_c = beta_0 = 0.0
        pd, qd = self.acc_pq
        n_blades = self.blades
        stiff = self.k_hub + self.hinge * self.blade_s * W * W
        for b in range(n_blades):
            psi = self.psi + 2 * math.pi * b / n_blades
            s, c = sin(psi), cos(psi)
            beta, bd = self.beta[b], self.beta_dot[b]
            theta = th0 + th_s * s + th_c * c
            ut0 = v * c - u * s                        # hub velocity along the blade's motion
            up0 = w_up + vi - (u * c + v * s) * beta   # ... and up through the air
            up1 = bd - p * s + q * c + gs * s + gc * c  # per radius
            fn = ft = m_flap = tq = 0.0
            for r in elements:
                ut, up = W * r + ut0, up0 + up1 * r
                v2 = ut * ut + up * up
                if v2 < 0.01:
                    continue
                if ut > 0.0:
                    al = theta - (up / ut if abs(up) < 0.12 * ut else atan2(up, ut))
                else:
                    al = theta - atan2(up, ut)
                    al = atan2(sin(al), cos(al))       # reverse flow
                if -stall < al < stall:
                    cl, cd = cla * al, cd0 + cd2 * al * al
                else:
                    # past the stall towards a flat plate
                    sa, ca = sin(al), cos(al)
                    x = min(1.0, (abs(al) - stall) / 0.15)
                    plate = 2.0 * sa * ca
                    cl = (1 - x) * math.copysign(cl_max, al) + x * plate
                    cd = cd0 + cd2 * stall * stall + 2.0 * x * sa * sa
                vv = sqrt(v2)
                k = half * vv
                dn, dt_ = k * (cl * ut - cd * up), k * (cl * up + cd * ut)
                fn += dn
                ft += dt_
                m_flap += dn * r
                tq += dt_ * r
            # flapping: aerodynamics and weight against centrifugal force, hub damper, and the
            # Coriolis and angular acceleration of the turning body
            i_b, s_b = self.blade_i, self.blade_s
            bdd = ((m_flap - stiff * beta) / i_b - W * W * beta - self.flap_damping * W * bd
                   + 2 * W * (p * c + q * s) + pd * s - qd * c + s_b / i_b * fz)
            bd += bdd * dt
            beta += bd * dt
            if abs(beta) > 0.30:                       # the grip's stop
                beta, bd = math.copysign(0.30, beta), 0.0
            self.beta[b], self.beta_dot[b] = beta, bd
            lift = fn - s_b * bdd                      # less what the blade's own motion takes
            fup += lift
            tilt = fn * beta
            fx += ft * s - tilt * c
            fy += -ft * c - tilt * s
            hub = stiff * beta
            mroll -= hub * s
            mpitch += hub * c
            torque += tq
            ms += m_flap * s
            mc += m_flap * c
            beta_0 += beta / n_blades
            beta_s -= 2 * beta * s / n_blades
            beta_c += 2 * beta * c / n_blades
        torque += n_blades * self.tip_drag * W * abs(W)
        self.psi = (self.psi + W * dt) % (2 * math.pi)
        # Pitt-Peters first harmonics: more inflow where the disk carries more
        vm = 2 * max(1.0, math.hypot(vx, w_up + vi) if vx > self.v_hover else abs(vi))
        k = 2.0 / (RHO * self.area * R * vm)
        lag = min(1.0, dt * vm / (0.226 * R))
        self.vi_s += (k * ms - self.vi_s) * lag
        self.vi_c += (k * mc - self.vi_c) * lag
        # the tip path plane for the display and the checks, over about a turn
        f = min(1.0, dt * max(W, 20.0) / 6.0)
        self.tpp[0] += (beta_s - self.tpp[0]) * f
        self.tpp[1] += (beta_c - self.tpp[1]) * f
        self.coning += (beta_0 - self.coning) * f
        return fx, fy, fup, mroll, mpitch, torque

    def hover_collective(self):
        """Collective input that carries the weight at the nominal rotor speed: the rotor
        alone, whirled in still air at the hover's induced velocity."""
        weight, dt = self.mass * G, 5e-4

        def lift(th):
            self.reset()
            self.w, self.vi = self.nominal_w, self.v_hover
            out = [self.rotor(dt, th, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -G)[2] for _ in range(400)]
            return sum(out[200:]) / 200
        a, b = 0.04, 0.07                              # thrust is a straight line in between
        la, lb = lift(a), lift(b)
        return (a + (weight - la) * (b - a) / (lb - la)) / self.theta_coll

    # --- tail rotor

    def tail_rotor(self, dt, command, v_axial):
        """Thrust (N, pushing the tail left, the nose right) and shaft power at the tail
        rotor for the pitch command; v_axial: its speed along its own thrust."""
        t = self.tail
        wt = self.w * t['ratio']
        tip = wt * t['radius']
        if tip < 1.0:
            self.tail_vi = 0.0
            return 0.0, 0.0
        thrust = self.tail_k * wt * wt * (self.tail_theta * command / 3 - (v_axial + self.tail_vi) / (2 * tip))
        limit = self.tail_tmax * wt * wt
        thrust = max(-limit, min(limit, thrust))
        sgn = 1.0 if thrust >= 0 else -1.0
        vh = math.sqrt(abs(thrust) / (2 * RHO * self.tail_area))
        target = sgn * induced_velocity(vh, v_axial * sgn, 0.0)
        self.tail_vi += (target - self.tail_vi) * min(1.0, dt * 4 * max(vh, 1.0) / (0.849 * t['radius']))
        return thrust, thrust * (v_axial + self.tail_vi) + self.tail_profile * wt ** 3

    # --- everything together

    def step(self, dt, throttle, roll, pitch, yaw, collective):
        self.esc_u += (max(0.0, min(1.0, throttle)) - self.esc_u) * min(1.0, dt / self.esc_tau)
        # Clockwise rotor: the blades answer a quarter turn later, so roll right takes the most
        # pitch over the tail and nose up the most on the left
        th0 = self.theta_coll * collective
        th_c = -self.theta_cyc * self.sign_roll * roll
        th_s = -self.theta_cyc * self.sign_pitch * pitch
        p, q, r = self.rates
        u, v, w_ = earth_to_body(self.q, [self.vel[i] - self.wind_e[i] for i in range(3)])

        self.update_inflow(dt, u, v, w_)
        hx, hy, hz = self.hub_at
        if self.loads is None or self.rotor_step % ROTOR_EVERY == 0:
            self.loads = self.rotor(dt * ROTOR_EVERY, th0, th_s, th_c, u + q * hz, v - p * hz + r * hx,
                                    -(w_ - q * hx), p, q, self.specific_force[2])
        self.rotor_step += 1
        fx, fy, fup, mx, my, torque = self.loads
        self.n = fup / (self.mass * G)
        fz = -fup
        mx += hy * fz - hz * fy
        my += hz * fx - hx * fz
        mz = hx * fy - hy * fx

        # tail rotor
        tx, ty, tz = self.tail_at
        v_tail = v - p * tz + r * tx
        tail, tail_power = self.tail_rotor(dt, self.sign_yaw * yaw, -v_tail)
        fy -= tail
        mx += tz * tail
        mz -= tx * tail

        # drive: motor, gear and one-way bearing (the motor never brakes the rotor)
        volts = self.vbat * self.esc_u
        w_motor = self.w * self.gear
        current = (volts - self.kt * w_motor) / self.r_motor if self.esc_u > 0.02 else 0.0
        drive = max(0.0, self.kt * (current - self.i0)) * self.gear * self.efficiency
        self.motor_current = max(current, 0.0)
        self.shaft_torque = drive
        mz -= drive                                    # the motor pushes the airframe round
        load = torque + tail_power / max(self.w, 5.0)
        self.w = max(0.0, self.w + (drive - load) / self.rotor_j * dt)
        if self.w < 0.5 and drive <= 0.0:
            self.w = 0.0                               # friction ends the last turns
        ibat = self.motor_current * self.esc_u + 0.3   # + electronics and servos
        self.ibat += (ibat - self.ibat) * min(1.0, dt / 0.002)
        self.vbat = self.pack_voltage(self.ibat)
        self.used_ah += self.ibat * dt / 3600
        if self.pack_ambient is not None:
            soc = max(0.0, 1.0 - self.used_ah / self.pack_capacity())
            heat = self.ibat ** 2 * self.pack_resistance(soc) - self.pack_cooling * (self.pack_temp - self.pack_ambient)
            self.pack_temp += heat * dt / self.pack_heat_cap

        # airframe in the downwash, tail fin
        w_air = w_ - 1.5 * self.vi
        k = 0.5 * RHO * math.sqrt(u * u + v * v + w_air * w_air)
        ax, ay, az = (-k * a * s for a, s in zip(self.cda, (u, v, w_air)))
        cx, cy, cz = self.cp_at
        sx, _, sz = self.fin_at
        v_fin = v - p * sz + r * sx
        fin = -self.fin_k * math.hypot(u, v_fin) * v_fin
        fx, fy, fz = fx + ax, fy + ay + fin, fz + az
        mx += cy * az - cz * ay - sz * fin
        my += cz * ax - cx * az
        mz += cx * ay - cy * ax + sx * fin
        if self.stabilizer:                            # in the downwash as well
            ax_, _, az_ = self.stab_at
            w_stab = w_air - q * ax_
            v2 = u * u + w_stab * w_stab
            if v2 > 0.01:
                lift = -self.stab_k * v2 * math.copysign(
                    min(1.2, self.stabilizer['lift_slope'] * abs(w_stab) / math.sqrt(v2)), w_stab)
                fz += lift
                my -= ax_ * lift

        # skids: per unit mass and inertia, as the parent's contact() gives them
        ixx, iyy, izz, ixz = self.inertia
        fe, mb, touching = self.contact() if self.ground else ((0.0, 0.0, 0.0), None, False)
        fb = (0.0, 0.0, 0.0)
        if touching:
            fb = earth_to_body(self.q, fe)
            mx, my, mz = mx + mb[0] * ixx, my + mb[1] * iyy, mz + mb[2] * izz
        m = self.mass
        self.specific_force = f = (fx / m + fb[0], fy / m + fb[1], fz / m + fb[2])
        accel = body_to_earth(self.q, f)

        if touching and not self.on_ground and self.air_time >= 0.3:
            self.touchdown_speed = self.vel[2]
            self.touchdown_rpm = self.rotor_rpm
            self.touchdown_pos = (self.pos[0], self.pos[1])
        self.air_time = 0.0 if touching else self.air_time + dt
        self.on_ground = touching

        # Euler's equations with Ixz
        lx = mx - (izz - iyy) * q * r + ixz * p * q
        ly = my - (ixx - izz) * p * r - ixz * (p * p - r * r)
        lz = mz - (iyy - ixx) * p * q - ixz * q * r
        pd = (izz * lx + ixz * lz) * self.inv_det
        qd = ly / iyy
        rd = (ixz * lx + ixx * lz) * self.inv_det
        self.acc_pq = (pd, qd)
        self.rates = [p + pd * dt, q + qd * dt, r + rd * dt]
        self.vel = [self.vel[0] + accel[0] * dt, self.vel[1] + accel[1] * dt, self.vel[2] + (accel[2] + G) * dt]
        self.pos = [self.pos[i] + self.vel[i] * dt for i in range(3)]
        p, q, r = self.rates
        dq = (0.0, p * 0.5 * dt, q * 0.5 * dt, r * 0.5 * dt)
        self.q = qnorm(tuple(a + b for a, b in zip(self.q, qmul(self.q, dq))))
