"""Level-chassis statics for a six-legged robot. No device access.

In Python use radians, kg, mm, N, N m. Every contact force acts ON the robot.
Body frame B has forward X, left Y, and up Z. See docs/STEP75.md for CAD datums.
"""
from itertools import product
from math import sin, cos, sqrt, hypot, isfinite
from spider_math_hip import (G, MOUNTS, ZERO, add, sub, dot, rz, cross2,
                             body_fk, load_torque, center_of_mass, TRIPOD_A)
from leg_frames import LEGS

GRAVITY = 9.80665
TRIPOD_B = ('LF', 'RM', 'LR')
MM = 0.001
# Roundoff checks only. These are not physical tolerances or design margins.
EPS = 1e-9


def require(valid, message):
    if not valid:
        raise ValueError(message)


def number(value, name):
    require(type(value) in (int, float) and isfinite(value), name+' must be a finite number')
    return float(value)


def vector(v, name, size=3):
    require(isinstance(v, (list, tuple)) and len(v) == size,
            name+' must contain {} numbers'.format(size))
    return tuple(number(x, name) for x in v)


def cross(u, v):
    return (u[1]*v[2]-u[2]*v[1], u[2]*v[0]-u[0]*v[2], cross2(u,v))


def pitch(theta, c):
    """Rotate a home displacement in the positive k direction, Ry(-theta)."""
    u, v, w = c
    return (u*cos(theta)-w*sin(theta), v, u*sin(theta)+w*cos(theta))


def link_centers(q, offsets, geom=G):
    """Three assembly centers in yawed H. K and A datums use y_H=0."""
    h, k, a = q
    c0, c1, c2 = offsets
    knee = (geom.L0, 0., -geom.dz)
    ankle = add(knee, pitch(k, (geom.L1, 0., 0.)))
    return (c0, add(knee, pitch(k, c1)), add(ankle, pitch(k+a, c2)))


def in_body(mount, h, p_H):
    return add(mount[:3], rz(mount.alpha+h, p_H))


def gravity(q, masses, offsets, geom=G, g=GRAVITY):
    """Gradient of leg potential at fixed, level chassis. Returns N m."""
    _, k, a = q
    _, m1, m2 = masses
    d1 = pitch(k, offsets[1])[0]
    d2 = pitch(k+a, offsets[2])[0]
    return (0., MM*g*(m1*d1 + m2*(geom.L1*cos(k)+d2)), MM*g*m2*d2)


def mass_properties(poses, body_mass, body_center, masses, offsets,
                    geom=G, mounts=MOUNTS, g=GRAVITY):
    """Total mass, COM, each assembly's COM in B, and each leg's G."""
    parts = [(body_mass, body_center)]
    centers, torques = {}, {}
    for leg in LEGS:
        q = poses[leg]
        centers[leg] = tuple(in_body(mounts[leg], q[0], point)
                             for point in link_centers(q, offsets, geom))
        parts.extend(zip(masses, centers[leg]))
        torques[leg] = gravity(q, masses, offsets, geom, g)
    return (sum(m for m, _ in parts), center_of_mass(parts), centers, torques)


def external(q, mount, force_B, geom=G):
    """Undo the fixed mount yaw once. The Step 7 Jacobian already includes h."""
    return load_torque(q, rz(-mount.alpha, force_B), geom)


def support(feet, center):
    """Counterclockwise convex hull, signed minimum half-plane slack, edge in B."""
    require(len(feet) >= 3, 'Select at least three support feet')
    pts = sorted((tuple(p[:2]), name) for name, p in feet.items())
    require(len(set(p for p,_ in pts)) == len(pts), 'Coincident support points')
    def half(seq):
        out = []
        for p, leg in seq:
            while len(out) >= 2:
                u,v = out[-2][0],out[-1][0]
                if cross2(sub(v,u),sub(p,u)) > 1e-12*max(1.,hypot(*sub(v,u))*hypot(*sub(p,u))):
                    break
                out.pop()
            out.append((p,leg))
        return out[:-1]
    hull = half(pts)+half(reversed(pts))
    require(len(hull) >= 3, 'Support polygon has zero area')
    clearances = []
    for (a,i),(b,j) in zip(hull, hull[1:]+hull[:1]):
        e = sub(b,a)
        clearances.append((cross2(e,sub(center[:2],a))/hypot(*e), (i,j)))
    margin, limiting_edge = min(clearances)
    return tuple(leg for p,leg in hull), margin, limiting_edge


def _least_norm(rows, rhs):
    """Minimum norm solution on free variables, including dependent rows.

    Orthogonalize the three constraint rows and transform the RHS in lockstep.
    A dependent row with nonzero transformed RHS means this face is infeasible.
    """
    orth = []
    for row, b in zip(rows, rhs):
        u = list(row)
        for _ in range(2):
            for prev, beta in orth:
                projection = dot(prev,u)
                u = [x-projection*y for x,y in zip(u,prev)]
                b -= projection*beta
        norm = sqrt(dot(u,u))
        if norm > 1e-12:
            orth.append(([x/norm for x in u], b/norm))
        elif abs(b) > EPS:
            return None
    return [sum(beta*v[j] for v,beta in orth) for j in range(len(rows[0]))]


def load_shares(feet, center, bounds=None):
    """Return nonnegative vertical load fractions or None for no feasible split.

    Minimize sum_i (s_i-1/n)^2 with sum(s)=1, sum(s_i*(p_i-c)_xy)=0.
    Optional per-foot bounds are fractions of total weight. For 3-6 feet
    enumerate active bounds if necessary. Never clip a negative reaction
    into an unbalanced solution. The result is a model, not a sensor reading.
    """
    names = list(feet)
    require(3 <= len(names) <= 6, 'Expected three to six support feet')
    support(feet,center)
    n = len(names)
    pairs = [(0.,1.) if bounds is None else bounds[l] for l in names]
    if any(lo>hi+EPS or not (isfinite(lo) and isfinite(hi)) for lo,hi in pairs):
        return None
    require(all(lo >= -EPS and hi <= 1.+EPS for lo,hi in pairs), 'Invalid load fraction bounds')
    scale = max(1., max(hypot(*sub(feet[l][:2], center[:2])) for l in names))
    rows = [[1.]*n]+[[(feet[l][j]-center[j])/scale for l in names] for j in (0,1)]
    rhs = [1.,0.,0.]
    choices = [(None,lo) if lo==hi else (None,lo,hi) for lo,hi in pairs]
    best = None
    score = float('inf')
    for face in product(*choices):
        fixed = [i for i,v in enumerate(face) if v is not None]
        if sum(face[i]**2 for i in fixed) > score or sum(face[i] for i in fixed)>1.+EPS:
            continue
        free = [i for i,v in enumerate(face) if v is None]
        rhs_free = [b-sum(row[i]*face[i] for i in fixed) for b,row in zip(rhs,rows)]
        x = _least_norm([[row[i] for i in free] for row in rows], rhs_free)
        if x is None:
            continue
        s = list(face)
        for i,v in zip(free,x):
            s[i] = v
        if any(v<lo-EPS or v>hi+EPS for v,(lo,hi) in zip(s,pairs)):
            continue
        s = [max(0.,min(1.,v)) for v in s]
        if any(abs(dot(row,s)-b)>EPS for row,b in zip(rows,rhs)):
            continue
        if dot(s,s)<score:
            best,score = dict(zip(names,s)),dot(s,s)
        if not fixed:
            break
    return best


def torque_interval(grav, foot_unit, caps, weight):
    """Intersect 0 <= s <= 1 with |G_j - (J^T e_z)_j W s| <= cap_j."""
    lo,hi = 0.,1.
    for gj, arm, cap in zip(grav, foot_unit, caps):
        if cap is None:
            continue
        coeff = weight*arm
        if abs(coeff) <= 1e-14:
            if abs(gj) > cap + 1e-12:
                return (1.,0.)
        else:
            x,y = (gj-cap)/coeff, (gj+cap)/coeff
            lo,hi = max(lo,min(x,y)),min(hi,max(x,y))
    return lo,hi


def force_checks(feet, center, forces, weight, mu=None):
    """Check entered or computed ground-on-foot forces, all expressed in ground-aligned axes."""
    require(set(feet)==set(forces), 'Force keys must exactly match the support feet')
    if mu is not None:
        require(number(mu,'friction') >= 0., 'Friction cannot be negative')
    residual = (0.,0.,-weight)
    moment = ZERO
    issues, unknown, cone = [],[],{}
    scale = max(1.,weight)
    eps = 1e-8*scale
    for leg,p in feet.items():
        f = vector(forces[leg],leg+' force')
        residual = add(residual,f)
        moment = add(moment,tuple(MM*x for x in cross(sub(p,center),f)))
        shear = hypot(f[0],f[1])
        if f[2] < -eps:
            issues.append(leg+' would have to pull on the floor')
        if mu is None:
            cone[leg] = None
            if shear > eps:
                unknown.append(leg+' lateral load needs a friction coefficient')
        else:
            cone[leg] = mu*f[2]-shear
            if cone[leg] < -eps:
                issues.append(leg+' exceeds the friction cone')
    if max(map(abs,residual)) > eps:
        issues.append('Forces do not balance')
    radius = max(sqrt(dot(sub(p,center),sub(p,center)))*MM for p in feet.values())
    if max(map(abs,moment)) > eps*max(0.001,radius):
        issues.append('Moments about the center of mass do not balance')
    return dict(residual_N=residual, residual_Nm=moment, friction_slack_N=cone,
                issues=issues, unknown=unknown)
