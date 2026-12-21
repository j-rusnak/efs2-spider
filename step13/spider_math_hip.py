#!/usr/bin/env python3
"""Spider Robot | geometric calculations only. Standard library, Python 3.6+.

Run python3 spider_math_hip.py --help. No I2C, PWM, device, or motor access.
Lengths in mm, angles in rad, time in s, force in N, torque in N m.
See Spider_Robot_Hip_Frame.pdf. Functions take angles in radians even though the
terminal also displays degrees. All geometric parameters can be replaced.
Hip frame {H}: +x outward (left in the side view), +z up. A positive k
raises A near home. A positive a rotates the foot outward from the downward
normal to KA. To translate angles from the earlier file, negate k and a.
Leave hip yaw, positions and geometry unchanged. Re-express joint limits and
calibration angle samples in the new signs before using them.
"""
import argparse
import math
from collections import namedtuple
from math import atan2, cos, sin, pi, sqrt, hypot, isfinite

Geometry = namedtuple('Geometry', 'L0 L1 L2 dz dy')
Mount = namedtuple('Mount', 'bx by bz alpha')
Frame = namedtuple('Frame', 'world body angles stance')
# Dimensions from the sketch. dy is signed. Common hip height defines body z=0.
G = Geometry(L0=48.033, L1=71.99, L2=123.96, dz=20.912, dy=-2.472)


def mounts(fore=90.0, corner=72.0, middle=96.0, spread=pi / 4):
    """Symmetric chassis. Mount bearings measured from +X toward +Y."""
    result = {}
    for side, sign in [('R', -1), ('L', 1)]:
        result[side+'F'] = Mount(fore, sign*corner, 0., sign*spread)
        result[side+'M'] = Mount(0., sign*middle, 0., sign*pi/2)
        result[side+'R'] = Mount(-fore, sign*corner, 0., sign*(pi-spread))
    return result


MOUNTS = mounts()
ZERO = (0., 0., 0.)
EPS = 1e-12
WAVE = ('RF', 'LF', 'RM', 'LR', 'RR', 'LM')
TRIPOD_A = ('RF', 'LM', 'RR')


def require(valid, why):
    if not valid:
        raise ValueError(why)


def finite(*values):
    require(all(isfinite(x) for x in values), 'Expected finite inputs')


def check_geometry(g):
    finite(*g)
    require(g.L1 > 0 and g.L2 > 0, 'L1 and L2 must be positive')


def wrap(q):
    return atan2(sin(q), cos(q))


def add(u, v):
    return tuple(a+b for a, b in zip(u, v))


def sub(u, v):
    return tuple(a-b for a, b in zip(u, v))


def dot(u, v):
    return sum(a*b for a, b in zip(u, v))


def rz(angle, point):
    x, y, z = point
    c, s = cos(angle), sin(angle)
    return c*x-s*y, s*x+c*y, z


# 1. Side view in {H}. The straight-out thigh and vertical shin give k=a=0.
def ankle2(k, g=G):
    """Projected position (x_A, z_A) of the ankle relative to the hip."""
    check_geometry(g)
    finite(k)
    x_A = g.L0 + g.L1*cos(k)
    z_A = -g.dz + g.L1*sin(k)
    return x_A, z_A


def fk2(k, a, g=G):
    """Foot position (x_EE, z_EE). z_EE is signed, positive upward."""
    x_A, z_A = ankle2(k, g)
    finite(a)
    x_EE = x_A + g.L2*sin(k+a)
    z_EE = z_A - g.L2*cos(k+a)
    return x_EE, z_EE


def ik2(x_EE, z_EE, g=G, branch=1):
    """Return (k,a) in radians. branch selects the sign of cos(a).
    +1 includes the reference pose. -1 is the reflected solution.
    """
    check_geometry(g)
    finite(x_EE, z_EE)
    require(branch in (-1, 1), 'branch must be +1 or -1')
    u, v = x_EE-g.L0, z_EE+g.dz
    D = hypot(u, v)
    lo, hi = abs(g.L1-g.L2), g.L1+g.L2
    tol = EPS*hi
    require(lo-tol <= D <= hi+tol, 'Target outside the planar workspace')
    require(D > tol, 'Folded at the knee origin. k is indeterminate')
    s_a = (D*D-g.L1*g.L1-g.L2*g.L2)/(2*g.L1*g.L2)
    require(-1-EPS*10 <= s_a <= 1+EPS*10, 'No real ankle angle')
    s_a = min(1., max(-1., s_a))  # only roundoff at the reach boundaries
    c_a = branch * sqrt(max(0., (1-s_a)*(1+s_a)))
    a = atan2(s_a, c_a)
    P, Q = g.L1+g.L2*s_a, g.L2*c_a
    k = wrap(atan2(v, u)+atan2(Q, P))
    return k, a


# 2. L is fixed to a hip mount. The side plane turns with h.
def fk3(h, k, a, g=G):
    x_EE, z_EE = fk2(k, a, g)
    return rz(h, (x_EE, g.dy, z_EE))


def ik3(X, Y, Z, g=G, branch=1, side=1):
    """Return h,k,a in a fixed mount frame. side=+1 means outward x>=0."""
    check_geometry(g)
    finite(X, Y, Z)
    require(side in (-1, 1), 'side must be +1 or -1')
    rho = hypot(X, Y)
    tol = EPS*max(g.L1+g.L2, abs(g.dy))
    require(rho >= abs(g.dy)-tol, 'Target inside the lateral offset')
    require(rho > tol, 'Hip yaw is indeterminate on the rotation axis')
    x_EE = side*sqrt(max(0., (rho-abs(g.dy))*(rho+abs(g.dy))))
    h = wrap(atan2(Y, X)-atan2(g.dy, x_EE))
    k, a = ik2(x_EE, Z, g, branch)
    return h, k, a


def choose_ik(point, previous, limits, g=G, sides=(1,), branches=(1, -1)):
    """Nearest equivalent joint vector inside measured travel limits.
    Limits are three (low,high) radian intervals. Check speed separately.
    Use branches=(1,) for a leg whose linkage allows only the drawn bend.
    """
    require(len(limits) == len(previous) == 3, 'Need three joints')
    finite(*previous)
    choices = []
    for side in sides:
        for branch in branches:
            try:
                raw = ik3(*point, g=g, branch=branch, side=side)
            except ValueError:
                continue
            q = []
            for angle, old, (lo, hi) in zip(raw, previous, limits):
                finite(lo, hi)
                require(lo <= hi, 'Unordered joint limits')
                first = math.ceil((lo-angle)/(2*pi))
                last = math.floor((hi-angle)/(2*pi))
                if first > last:
                    break
                n = min(last, max(first, round((old-angle)/(2*pi))))
                q.append(angle+2*pi*n)
            if len(q) == 3:
                choices.append(tuple(q))
    require(choices, 'No permitted IK solution within joint limits')
    return min(choices, key=lambda q: sum(x*x for x in sub(q, previous)))


# 3. Mount, body and world frames. R_WB = Rz(yaw) Ry(pitch) Rx(roll).
def body_fk(m, q, g=G):
    return add(m[:3], rz(m.alpha, fk3(*q, g=g)))


def to_mount(m, body_point):
    return rz(-m.alpha, sub(body_point, m[:3]))


def body_ik(m, body_point, g=G, branch=1, side=1):
    return ik3(*to_mount(m, body_point), g=g, branch=branch, side=side)


def attitude(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (cos(roll), sin(roll), cos(pitch),
                              sin(pitch), cos(yaw), sin(yaw))
    return ((cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr),
            (sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr),
            (-sp, cp*sr, cp*cr))


def matvec(matrix, vector):
    return tuple(dot(row, vector) for row in matrix)


def world_to_body(point, origin=ZERO, rpy=ZERO):
    return matvec(zip(*attitude(*rpy)), sub(point, origin))


def body_to_world(point, origin=ZERO, rpy=ZERO):
    return add(origin, matvec(attitude(*rpy), point))


def solve_feet(world_feet, origin=ZERO, rpy=ZERO, g=G, layout=MOUNTS):
    """Six world-frame foot targets -> joint angles, drawn outward branch."""
    return {leg: body_ik(m, world_to_body(world_feet[leg], origin, rpy), g)
            for leg, m in layout.items()}


# 4. Position Jacobian in L. The Jacobian maps radians/s to mm/s.
def jacobian(q, g=G):
    h, k, a = q
    x, z = fk2(k, a, g)
    columns = ((-g.dy, x, 0.), (-(z+g.dz), 0., x-g.L0),
               (g.L2*cos(k+a), 0., g.L2*sin(k+a)))
    return tuple(zip(*(rz(h, col) for col in columns)))


def joint_rates(q, velocity, g=G, tol=1e-8):
    """Local foot velocity in mm/s -> rad/s. tol only guards numerics."""
    h, k, a = q
    x, z = fk2(k, a, g)
    require(abs(x) > tol*(g.L1+g.L2) and abs(cos(a)) > tol,
            'Singular or nearly singular Jacobian')
    wx, wy, wz = rz(-h, velocity)
    hd = wy/x
    xd = wx+g.dy*hd
    xk, xa = -(z+g.dz), g.L2*cos(k+a)
    zk, za = x-g.L0, g.L2*sin(k+a)
    det = xk*za-xa*zk
    return hd, (za*xd-xa*wz)/det, (xk*wz-zk*xd)/det


def load_torque(q, force_on_foot_L, g=G):
    """External torque in N m from a force ON the foot in mount coordinates.
    Static holding torque is its negative plus compensation for leg weight.
    """
    return tuple(val/1000. for val in matvec(zip(*jacobian(q, g)), force_on_foot_L))


def ticks(q, sample1, sample2, travel, tick_limits):
    """Evaluate two (angle_rad, ticks) measurements. No I/O or extrapolation."""
    q1, n1 = sample1
    q2, n2 = sample2
    finite(q, q1, n1, q2, n2, *travel, *tick_limits)
    require(q1 != q2 and n1 != n2, 'Need two distinct calibration points')
    require(travel[0] <= q <= travel[1], 'Outside measured joint range')
    require(min(q1, q2) <= q <= max(q1, q2), 'Outside calibration interval')
    n = round(n1+(q-q1)*(n2-n1)/(q2-q1))
    require(0 <= n <= 4095 and tick_limits[0] <= n <= tick_limits[1],
            'Outside tick limits')
    return n


def check_rates(q, old, dt, max_rates):
    require(dt > 0 and len(q) == len(old) == len(max_rates), 'Invalid rate inputs')
    rates = tuple(d/dt for d in sub(q, old))  # unwrapped commands
    require(all(abs(v) <= vmax for v, vmax in zip(rates, max_rates)),
            'Time scaling required. Reduce speed or increase duration')
    return rates


# 5. Slow, level-ground stance. All contacts and the COM use the same frame.
def center_of_mass(parts):
    """parts is an iterable of (mass, (x,y,z)) pairs for the current pose."""
    parts = list(parts)
    total = sum(m for m, p in parts)
    require(total > 0 and all(m >= 0 for m, p in parts), 'Invalid masses')
    return tuple(sum(m*p[j] for m, p in parts)/total for j in range(3))


def cross2(u, v):
    return u[0]*v[1]-u[1]*v[0]


def support_margin(feet, com):
    """Signed minimum edge clearance in mm. Positive means strictly inside."""
    pts = sorted(set(tuple(p[:2]) for p in feet))

    def half(seq):
        hull = []
        for p in seq:
            while len(hull) >= 2 and cross2(sub(hull[-1], hull[-2]),
                                             sub(p, hull[-1])) <= 0:
                hull.pop()
            hull.append(p)
        return hull[:-1]

    hull = half(pts) + half(reversed(pts))
    require(len(hull) >= 3, 'Need three noncollinear supporting feet')
    margins = []
    for a, b in zip(hull, hull[1:]+hull[:1]):
        edge = sub(b, a)
        margins.append(cross2(edge, sub(com[:2], a))/hypot(*edge))
    return min(margins)


def tripod_loads(feet, com, weight_N):
    """Three vertical reactions for static, flat ground. No other loads."""
    require(len(feet) == 3 and weight_N > 0, 'Need three contacts and weight')
    a, b, c = (p[:2] for p in feet)
    area2 = cross2(sub(b, a), sub(c, a))
    require(abs(area2) > EPS, 'Collinear tripod')
    u, v, w = (sub(p, com[:2]) for p in (a, b, c))
    weights = [cross2(v, w)/area2, cross2(w, u)/area2, cross2(u, v)/area2]
    require(min(weights) >= -EPS, 'Static contact would require pulling')
    return tuple(weight_N*max(0., f) for f in weights)


# 6. A constant body-frame twist over a steady gait. This predicts a path.
# For changing commands, retain actual stance anchors and latched swing targets.
def smooth(s):
    require(0 <= s <= 1, 'Normalized time must be in [0,1]')
    return s**3*(10+s*(-15+6*s))


def swing(start, end, s, lift):
    require(lift >= 0, 'Lift must be nonnegative')
    f = smooth(s)
    x, y, z = (a+(b-a)*f for a, b in zip(start, end))
    return x, y, z+64*lift*(s*(1-s))**3


def lift_path(lift, samples, g=G):
    """A straight lift from the reference pose, including both endpoints.
    Return (s, x, z, k, a) at equal fractions s=t/duration. Geometry only.
    """
    require(isinstance(samples, int) and samples >= 2, 'Need at least two samples')
    x0, z0 = fk2(0., 0., g)
    rows = []
    for j in range(samples):
        s = j/float(samples-1)
        z = z0 + lift*smooth(s)
        k, a = ik2(x0, z, g)
        rows.append((s, x0, z, k, a))
    return rows


def pose_at(t, twist):
    """World position of body origin and yaw at t. Starts at the identity."""
    vx, vy, omega = twist
    finite(t, vx, vy, omega)
    angle = omega*t
    if omega == 0:
        A, B = t, 0.
    else:
        A, B = sin(angle)/omega, 2*sin(angle/2)**2/omega
    return (A*vx-B*vy, B*vx+A*vy, 0.), angle


def planted_velocity(point_B, twist):
    x, y, z = point_B
    vx, vy, omega = twist
    return -vx+omega*y, -vy-omega*x, 0.


def gait_frame(t, period, duty, lift, twist, gait='wave', g=G,
               layout=MOUNTS, home=None):
    """Ideal constant-speed gait sample. The ground lies at nominal foot z.
    Starts in a periodic walk. Does not implement physical start/stop or sense
    contacts. A zero twist gives a stationary stance. Angles are unconstrained.
    """
    finite(t, period, duty, lift, *twist)
    require(gait in ('wave', 'tripod'), 'Use wave or tripod')
    require(period > 0 and lift >= 0, 'Check period and lift')
    require((5./6 if gait == 'wave' else .5) <= duty < 1, 'Invalid stance fraction')
    require(set(layout) == set(WAVE), 'Expected six named mounts')
    b, yaw = pose_at(t, twist)
    feet_w, feet_b, angles, stance = {}, {}, {}, []
    for name, m in layout.items():
        nominal = body_fk(m, ZERO, g) if home is None else home[name]
        if gait == 'wave':
            offset = WAVE.index(name)/6.
        else:
            offset = 0. if name in TRIPOD_A else .5
        phase = (t/period-offset) % 1.
        start = t-phase*period
        swing_time, stance_time = (1-duty)*period, duty*period

        def anchor(when):
            origin, psi = pose_at(when, twist)
            return add(origin, rz(psi, nominal))

        before = anchor(start-stance_time/2)
        after = anchor(start+swing_time+stance_time/2)
        if not any(twist):
            pw = nominal
            stance.append(name)
        elif phase < 1-duty:
            pw = swing(before, after, min(1., phase/(1-duty)), lift)
        else:
            pw = after
            stance.append(name)
        pb = rz(-yaw, sub(pw, b))
        feet_w[name], feet_b[name] = pw, pb
        try:
            angles[name] = body_ik(m, pb, g)
        except ValueError as exc:
            raise ValueError('{} at t={:.5g}: {}'.format(name, t, exc))
    return Frame(feet_w, feet_b, angles, tuple(stance))


# 7. Controller and IMU calculations. Inputs are already in robot axis order.
def drive(stick_xy, turn, dead, max_speed, max_yaw_rate, heading=None):
    """Normalized stick axes. +X forward, +Y left, +yaw CCW. None = body mode."""
    x, y = stick_xy
    require(0 <= dead < 1 and min(max_speed, max_yaw_rate) >= 0, 'Check stick limits')

    def rescale(r):
        return max(0., min(1., (r-dead)/(1-dead)))

    r = hypot(x, y)
    gain = max_speed*rescale(r)/r if r else 0.
    vx, vy, _ = rz(0. if heading is None else -heading, (x*gain, y*gain, 0.))
    return vx, vy, math.copysign(max_yaw_rate*rescale(abs(turn)), turn)


def estimate_rpy(old, gyro, bias, accel, dt, tau, use_gravity=True):
    """Body-aligned gyro rad/s, specific force +Z at level rest. Angles in rad.
    ZYX Euler rates, first-order integration, optional gravity correction.
    Set use_gravity=False during impacts/large linear accelerations. Yaw drifts.
    """
    require(dt > 0 and tau > 0, 'Positive sample time and filter time needed')
    r, p, y = old
    require(abs(p) < pi/2-1e-4, 'Outside upright Euler-angle range')
    gx, gy, gz = sub(gyro, bias)
    b = gy*sin(r)+gz*cos(r)
    rd, pd, yd = gx+b*math.tan(p), gy*cos(r)-gz*sin(r), b/cos(p)
    r, p, y = r+dt*rd, p+dt*pd, y+dt*yd
    if use_gravity:
        ax, ay, az = accel
        require(hypot(ay, az) > EPS, 'Gravity direction ambiguous')
        gain = dt/(tau+dt)
        r += gain*wrap(atan2(ay, az)-r)
        p += gain*wrap(atan2(-ax, hypot(ay, az))-p)
    return wrap(r), p, wrap(y)


def level_pid(error, measured_rate, integral, dt, gains, max_angle, max_integral):
    """Single-axis bounded correction for a fixed setpoint. User supplies gains."""
    kp, ki, kd = gains
    require(dt > 0 and min(max_angle, max_integral) >= 0, 'Check PID bounds')
    trial = min(max_integral, max(-max_integral, integral+dt*error))
    unsat = kp*error+ki*trial-kd*measured_rate
    if abs(unsat) > max_angle and unsat*ki*error > 0:
        trial = integral
    out = kp*error+ki*trial-kd*measured_rate
    return min(max_angle, max(-max_angle, out)), trial


# 8. Reproducible numerical checks without hardware.
def self_test():
    import random
    rng = random.Random(81)
    count = [0]

    def close(u, v, tol=1e-8):
        if len(u) != len(v) or not all(abs(a-b) <= tol for a, b in zip(u, v)):
            raise AssertionError((u, v))
        count[0] += 1

    def rejects(fn, *args):
        try:
            fn(*args)
        except ValueError:
            count[0] += 1
            return
        raise AssertionError('Expected rejection in '+fn.__name__)

    close(ik2(*fk2(0., 0.)), (0., 0.))
    close(ik3(*fk3(*ZERO)), ZERO)
    x0, z0 = fk2(0., 0.)
    close(ankle2(0.), (G.L0+G.L1, -G.dz))
    close((x0, z0), (G.L0+G.L1, -G.dz-G.L2))
    close(ankle2(pi/2), (G.L0, G.L1-G.dz))
    close(fk2(0., pi/2), (x0+G.L2, -G.dz))
    # independent check of the direction measured from the outward axis
    for k, a in [(.24, .28), (.52, -.14), (-.1, -.28)]:
        theta = k + a - pi/2
        foot = (G.L0+G.L1*cos(k)+G.L2*cos(theta),
                -G.dz+G.L1*sin(k)+G.L2*sin(theta))
        close(fk2(k, a), foot)
        close(ik2(*foot), (k, a))
    k_lift, a_lift = ik2(x0, z0+10.)
    if not k_lift > 0 > a_lift:
        raise AssertionError('Check the pitch signs for an upward lift')
    for s, x, z, k, a in lift_path(10., 101):
        close(fk2(k, a), (x0, z0+10*smooth(s)))
    close(choose_ik(fk3(.1, .2, .3), ZERO, [(-.6, .6)]*3), (.1, .2, .3))
    rejects(choose_ik, fk3(.3, .2, .3), ZERO, [(-.1, .1)]*3)
    folded = (0.3, -.4, -.8)
    close(ik3(*fk3(*folded), side=-1), folded)
    for g in (G, Geometry(45., 80., 105., 18., 4.), Geometry(33., 46., 50., 9., 0.)):
        for j in range(120):
            q = tuple(rng.uniform(-.48, .48) for _ in range(3))
            pt = fk3(*q, g=g)
            for branch in (-1, 1):
                sol = ik3(*pt, g=g, branch=branch)
                close(fk3(*sol, g=g), pt)
            close(ik3(*pt, g=g), q)
            m = list(MOUNTS.values())[j % 6]
            close(body_ik(m, body_fk(m, q, g), g), q)
            J = jacobian(q, g)
            delta = 1.e-6
            for i, col in enumerate(zip(*J)):
                dq = tuple(delta if b == i else 0. for b in range(3))
                p1 = fk3(*add(q, dq), g=g)
                p0 = fk3(*sub(q, dq), g=g)
                close(tuple(v/(2*delta) for v in sub(p1, p0)), col, 1.e-6)
            close(joint_rates(q, matvec(J, q), g), q)
            close(world_to_body(body_to_world(pt, pt, q), pt, q), pt)
    for distance in (G.L1+G.L2, abs(G.L1-G.L2)):
        p = (G.L0+distance, -G.dz)
        close(fk2(*ik2(*p)), p, 1e-5)
    rejects(ik2, G.L0, -G.dz)
    rejects(ik2, G.L0+2*(G.L1+G.L2), -G.dz)
    rejects(ik3, 0., 0., -G.dz)
    rejects(joint_rates, (0., 0., pi/2), ZERO)
    rejects(ticks, 2., (0., 500), (1., 200), (-1., 1.), (200, 500))
    close((ticks(.5, (0., 500), (1., 200), (0., 1.), (200, 500)),), (350,))
    close(tripod_loads([(0, 0), (4, 0), (0, 4)], (1, 1), 4), (2, 1, 1))
    close((support_margin([(0, 0), (4, 0), (0, 4)], (1, 1)),), (1.,))
    close(center_of_mass([(1, ZERO), (3, (4., 0., 0.))]), (3., 0., 0.))
    close(load_torque(ZERO, (0., 0., 1.)), (0., G.L1/1000., 0.))
    close(check_rates((.1, .2, .3), ZERO, .1, (2., 3., 4.)), (1., 2., 3.))
    rejects(check_rates, (1., 0., 0.), ZERO, .1, (1., 1., 1.))
    close(swing(ZERO, (2., 0., 0.), .5, 1.), (1., 0., 1.))
    close(level_pid(.3, 0., 0., .1, (2., 1., 0.), .5, 1.), (.5, 0.))
    close(planted_velocity((2., 3., 1.), (1., 0., 1.)), (2., -2., 0.))
    origin, rpy = (5., 1., 3.), (.1, .1, 0.)
    feet = {leg: body_to_world(body_fk(m, ZERO), origin, rpy)
            for leg, m in MOUNTS.items()}
    for q in solve_feet(feet, origin, rpy).values():
        close(q, ZERO)
    close(drive((1, 0), 0, .1, 1, 1, pi/2), (0., -1., 0.))
    close(estimate_rpy(ZERO, ZERO, ZERO, (0., 0., 1.), .01, 1.), ZERO)
    for gait, duty in (('wave', .86), ('tripod', .60)):
        for twist in ((18., 0., 0.), (0., 0., .08), (12., -6., .08)):
            last = None
            for j in range(201):
                frame = gait_frame(j/100., 2., duty, 16., twist, gait)
                if len(frame.stance) < (5 if gait == 'wave' else 3):
                    raise AssertionError('Insufficient planned contacts')
                for leg in frame.body:
                    close(body_fk(MOUNTS[leg], frame.angles[leg]), frame.body[leg])
                    if last and leg in frame.stance and leg in last.stance:
                        close(last.world[leg], frame.world[leg])
                last = frame
    print('Passed {} numerical checks. No hardware connected.'.format(count[0]))


def for_display(a):
    # Avoid printing a signed zero from floating-point roundoff at home.
    return 0. if abs(a) < EPS else a


def report_angles(q):
    q = tuple(for_display(a) for a in q)
    print('Angles (rad)  '+', '.join('{:+.9f}'.format(a) for a in q))
    print('Angles (deg)  '+', '.join('{:+.5f}'.format(math.degrees(a)) for a in q))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    op = ap.add_mutually_exclusive_group()
    op.add_argument('--test', action='store_true', help='Run offline checks')
    op.add_argument('--lift', type=float, metavar='MM', help='Vertical lift from drawing')
    op.add_argument('--target2', nargs=2, type=float, metavar=('x_EE', 'z_EE'))
    op.add_argument('--target3', nargs=3, type=float, metavar=('X', 'Y', 'Z'))
    op.add_argument('--gait', choices=['wave', 'tripod'], help='One ideal walking sample')
    ap.add_argument('--phase', type=float, default=.2, help='Cycle fraction')
    ap.add_argument('--twist', nargs=3, type=float, default=(15., 0., 0.),
                    metavar=('VX', 'VY', 'OMEGA'), help='mm/s, mm/s, rad/s')
    ap.add_argument('--period', type=float, default=2., help='Cycle time in seconds')
    ap.add_argument('--height', type=float, default=20., help='Swing height in mm')
    ap.add_argument('--samples', type=int, help='Include this many points along --lift')
    args = ap.parse_args()
    try:
        if args.samples is not None:
            require(args.lift is not None, 'Use --samples with --lift')
            rows = lift_path(args.lift, args.samples)
            print('Geometry only. No servo commands. s = elapsed time / duration.')
            print('      s    x_EE (mm)    z_EE (mm)      k (rad)      a (rad)')
            for row in rows:
                print('{:7.4f} {:12.5f} {:12.5f} {:12.7f} {:12.7f}'.format(
                    *(for_display(v) for v in row)))
            return
        if args.test:
            return self_test()
        print('Geometry only. No servo commands. Hip frame. At zero, L1 is horizontal and L2 points down.')
        if args.gait:
            duty = .86 if args.gait == 'wave' else .60
            f = gait_frame(args.phase*args.period, args.period, duty, args.height,
                           args.twist, args.gait)
            print('Leg  Contact      h (deg)     k (deg)     a (deg)')
            for leg in MOUNTS:
                state = 'stance' if leg in f.stance else 'swing'
                print('{:3s}  {:7s} {:11.4f} {:11.4f} {:11.4f}'.format(
                    leg, state, *(math.degrees(for_display(a)) for a in f.angles[leg])))
            return
        if args.target3:
            p = tuple(args.target3)
            q = ik3(*p)
            actual = fk3(*q)
            print('Mount coordinates X, Y, Z (mm) =', p, '  |  h, k, a')
        else:
            x0, z0 = fk2(0., 0.)
            p = tuple(args.target2) if args.target2 else (x0, z0+(args.lift or 0.))
            q = ik2(*p)
            actual = fk2(*q)
            print('Hip frame x_EE, z_EE (mm) = ({:.6f}, {:.6f})  |  k, a'.format(*p))
        report_angles(q)
        error = sub(actual, p)
        print('FK reconstruction error = {:.3g} mm'.format(sqrt(dot(error, error))))
    except ValueError as exc:
        ap.error(str(exc))


if __name__ == '__main__':
    main()
