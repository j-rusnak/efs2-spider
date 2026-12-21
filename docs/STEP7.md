# Spider Robot • Step 7

> Run commands from [`step13/`](../step13/). This guide describes an earlier stage of the build. Follow the [current setup](../README.md) for the assembled robot.

## Foot velocities and singularities

This is a standalone offline calculator for the six-leg model. It uses the
standard library on Python 3.6 and later.
Nothing connects to the PCA9685 or sends motor commands.

## First experiment

```sh
python3 step7.py --test
python3 step7.py --estimates --velocity 0 0 20
python3 step7.py --rates 0 15.91771 -15.91771
```

The second command asks for a vertical foot lift at 20 mm/s from h = k = a = 0.
The third runs the other way, using the rounded angular rates in degrees/s.
At the reference pose, the outward velocity from the knee cancels that from the
ankle when their angular rates are equal and opposite. The knee alone provides
the upward velocity. Expect about (0, 0, 20) mm/s. This relation applies at the
instant the lift begins. Recalculate as the leg moves.

## Compare a bent leg with a straight leg

```sh
python3 step7.py --pose 0 0 0  --velocity 20 0 0
python3 step7.py --pose 0 0 85 --velocity 20 0 0
python3 step7.py --pose 0 0 89 --velocity 20 0 0
python3 step7.py --pose 0 0 90 --velocity 20 0 0
python3 step7.py --pose 0 0 90 --rates 0 10 0
```

The requested outward velocity is fixed in the mount frame. At 90 degrees
the inverse command intentionally returns status 1. The forward calculation is
still well defined. Joint rates can produce vertical motion in this pose, but
there is no instantaneous motion directly outward with zero side velocity.

## Look for the other singularity

```sh
python3 step7.py --pose 0 -33 -27 --velocity 0 20 0 --estimates
python3 step7.py --pose 0 -33 -27.991454299127827 --velocity 0 20 0 --estimates
```

These are diagnostic inputs, not suggested physical test poses. At x_EE = 0
the hip column in the rotated basis is (-dy,0,0). It adds no independent
lateral velocity. This can happen inside the provisional knee and ankle
intervals. Whether the hardware can reach such a folded pose without
interference is unknown.

## Coordinate frames and units

The columns are h, k, a in that order. Their positive directions follow the
whiteboard convention. The foot point is the end effector. J is the 3 by 3
position Jacobian, not the six-row twist Jacobian. The command line works in
degrees, degrees/s, mm and mm/s. Python functions use radians, rad/s, mm and
mm/s. A force ON the foot is in N. Torques are in N m.

- L is the fixed leg mount, with +X outward at zero hip yaw, +Z up.
- H turns with hip yaw. The fixed offset dy is -2.472 mm in this frame.
- B is the robot body, with +X forward, +Y left, +Z up.
- Foot velocities supplied to --velocity are relative to the chassis. Use
  --frame body to express them in B. The default is --frame mount.
- --leg defaults to RM. Its mounting angle matters for body-frame quantities.
- --pose H K A is one current mathematical pose in degrees. No encoder
  readings are inferred. Omitting it selects the reference pose.
- --dy sets a different signed lateral displacement. Use it only when
  changing the geometry.

## Planted feet and support force

```sh
python3 step7.py --leg RF --frame body --velocity 20 0 0
python3 step7.py --stance 20 0 0 --estimates
python3 step7.py --stance 0 0 5 --estimates
python3 step7.py --leg RM --force 0 0 1 --velocity 0 0 0
```

The first example moves the RF foot forward relative to the chassis. The
second moves the chassis forward with all feet planted. The third asks for
body yaw at 5 degrees/s with all contacts fixed. These are instantaneous
stance calculations, not complete walking cycles. The CLI gives each leg
the same local pose. The function stance_rates accepts different angles
for each planted leg. The force example uses a 1 N upward external force.
Its torque contribution is J transpose times F divided by 1000 for mm to m.
The opposing torque for that load is its negative. Link gravity, dynamics,
friction, ground contact distribution and available torque are not modeled.

## Use measured limits when available

```sh
python3 workspace.py --estimates --make-limits limits.csv
python3 step7.py --limits limits.csv --velocity 0 0 20
python3 workspace.py --estimates
```

See [Step 6](STEP6.md) for the workspace equations.

--estimates opts into the shared provisional intervals from Step 6, knee -35
to +70 degrees and ankle -30 to +100 degrees. Hip limits depend on the mount. These
are position bounds. They say nothing about speed. Unknown intervals are
reported, and the solver flags rates pointing out of a known bound.
None of these tests checks an entire path. The Step 6 home branch ends at
x_EE = 0 or cos(a) = 0. The forward and local inverse equations can be
evaluated on the other side, but they cannot authorize crossing a singularity.

Use --caps HMAX KMAX AMAX with the three positive speed magnitudes in deg/s
once measured under load. The program finds a single reduction factor for all
requested joint rates. With --stance it applies the same factor to every leg,
so the desired velocity direction and relative timing are preserved.
--min-sigma supplies an optional minimum singular value in mm/rad. No physical
threshold is assumed. Without this option only numerical degeneracy is blocked.
Status 0 indicates completed math, 1 a blocked inverse or position issue, and
2 a bad request. A successful result is not hardware clearance.

## Python API

```python
from step7 import analyze, relative_rates, speed_factor, stance_rates
from spider_math_hip import joint_rates, matvec

def rates_in_mount(q, v_L):
    info = analyze(q)
    if info['inverse_blocks']:
        raise ValueError(info['inverse_blocks'])
    qdot = joint_rates(q, v_L)
    return qdot, matvec(info['J'], qdot), info['sv'][-1]
```

Analyze returns the foot's projected x and z, the matrix in L, its determinant,
singular values in descending order, the 2-norm condition number, and any
numerical inverse blocks. The small one-sided Jacobi iteration computes singular
values without external dependencies. The inverse uses the structured equations
in spider_math_hip.joint_rates. The numerical tolerance is independent of a
user-supplied physical margin.

## Checking the result

Run --test for central differences of all Jacobian columns, inverse and forward
consistency, singular cases, power balance, planted contacts with simultaneous
translation and rotation, and regression tests from Step 6.

Read Lynch and Park, Modern Robotics, Chapter 5 introduction and Figure 5.1,
sections 5.1.5, 5.1.6, 5.2, 5.3, 5.4 and 6.3.
[Authors' preprint](https://hades.mech.northwestern.edu/images/7/7f/MR.pdf)
