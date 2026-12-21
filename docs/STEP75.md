# Spider Robot • 7.5 and 7.6

> Run commands from [`step13/`](../step13/). This guide describes an earlier stage of the build. Follow the [current setup](../README.md) for the assembled robot.

## Static joint torque, foot loads and balance

Use this calculator to test one pose at a time. It runs offline with the Python 3.6+ standard library. No device, network or servo access is needed. The earlier kinematics, workspace and velocity code is included.

### Start before the mass measurements are available

```sh
python3 stance.py --test
python3 stance.py
python3 stance.py --support A --com-xy 20 30
python3 stance.py --support B --estimates
```

The first comparison uses the Step 7 home geometry, all six joint-angle triples at zero and an assumed center of mass over the body origin. The two tripods represent load transfer at floor height. The other three feet are assumed unloaded. There is no planned lift yet. Change the projection with --com-xy X Y in mm. The 20 and 30 mm displacement above is a test case.

The calculator prints ground reactions as shares of total weight and external torques per newton of total weight. To scale these to N and N m, supply --mass-kg with the total assembled robot mass including its battery. A single weight measurement cannot give the gravity contribution of individual links. Missing inputs stay unknown.

- The fixed body frame B has X forward, Y left and Z up. Its origin is the center of the hip plane.
- Support A is RF, LM, RR. Support B is LF, RM, LR. Use --support all, --support compare, or a comma-separated subset of 3 to 6 distinct feet. The default is compare.
- At the assumed centered home pose, A carries 28.96%, 42.07%, 28.97% in RF, LM, RR order. The signed geometric margin is 91.654 mm. The middle foot sees about 26% more vertical force than the equal-third estimate. These values depend on the current mount coordinates, signed foot offset and COM assumption.
- The rigid model assumes a level chassis, a horizontal floor, gravity and point contacts. Feet in the support set must have the same height. Unloaded feet may touch or be above the plane. If a foot is elevated, specify the actual support set instead of comparing all three sets.

### Use CAD data or measurements

```sh
python3 stance.py --template robot.json
# Fill in the component masses and centers in robot.json.
python3 stance.py --model robot.json --support A --estimates
python3 stance.py --model robot.json --support A --json
```

The template is also included as model_template.json. The --template command refuses to overwrite a file. Keep a separate copy for each pose. Every length is in mm, mass in kg, angles in degrees in the input file, N for forces and N m for torque. The Python calculation uses radians. Conversion to meters happens once in each energy or torque calculation.

In SolidWorks, obtain mass and center of mass with the assemblies in the mathematical zero pose. Check materials and any overridden servo mass properties. Express every center in the specified local axes, with signs. No assumption that the center is on a link or at the midpoint is needed.

| Input | Which items to count | Home coordinate origin and axes |
| --- | --- | --- |
| body | Chassis, battery, electronics, all hardware fixed to the chassis | Body origin, axes of B |
| hip | One assembly rotating only with hip yaw | H, with outward x, lateral y and upward z |
| upper | One assembly from knee to ankle rotating with k | Point on the knee axis at (L0, 0, -dz), axes parallel to H at home |
| lower | One distal assembly including the foot, rotating with k+a | Point on the ankle axis at (L0+L1, 0, -dz), axes parallel to H at home |

For each leg, y is measured from the hip plane y_H=0 even if the bearing center lies to the side. For the upper and lower links this uses the intersection of the rotation axis with that plane. The net offset dy is already in the foot kinematics. Do not add dy a second time to the CAD coordinates.

At home the upper link runs outward along +x. A center on its axis a distance r from K has input [r,0,0]. The lower link runs downward. An on-axis center r below A has input [0,0,-r]. A servo housing is part of the assembly it moves with. A horn or bracket that moves with a different link belongs to that link. Count every item once. Enter body once and one copy of each leg assembly. The program adds the six legs.

Each assembly can be a JSON object with keys kg and center_mm or a list of such objects in the same datum. A list is combined by mass-weighted averaging. This accommodates separate CAD masses for a bracket and servo. Missing component values in a full model cause an input error. Zero mass is allowed for a deliberately neglected leg assembly.

Other parameters are editable.

- geometry_mm has L0, L1, L2, dz, dy. mounts_mm_deg has [bx, by, bz, alpha_deg] for each leg. Verify all dimensions, signs and mounting angles on the assembled chassis.
- angles_deg has one [h,k,a] triple for each leg, including airborne legs. The home default is [0,0,0]. The default gravity magnitude is 9.80665 m/s².
- usable_torque_Nm has shared positive magnitudes [hip,knee,ankle] or null for each missing value. Use sustained joint-output limits appropriate to the voltage, temperature and duty, including any chosen derating. A stall rating alone is insufficient.
- friction_mu and min_margin_mm are optional. Missing values have no assumed engineering threshold. The default force model assumes zero traction. Enter lateral reactions to study slip.
- Use --estimates to opt into the provisional shared knee and ankle intervals. The mount-specific hip caps also apply. Use --limits limits.csv for measured position intervals. See STEP6.md.

### Reproduce the equations

Let each local center be (u,v,w). Define the pitch rotation P(t)(u,v,w) = (u cos t - w sin t, v, u sin t + w cos t). The rotating hip coordinates of the three centers are

```text
C0 = c0
K  = (L0,0,-dz)
C1 = K + P(k)c1
A  = K + P(k)(L1,0,0)
C2 = A + P(k+a)c2
```

Transform each to body axes as b_i + Rz(alpha_i + h_i) Cj. Include the body and all six legs in the mass-weighted mean. The leg potential relative to the body origin is 0.001 g times the sum of mass times height. Its gradient at fixed, level body gives the holding torque for an unloaded leg. Write d1 and d2 for the first components of P(k)c1 and P(k+a)c2.

```text
G_h = 0
G_k = 0.001 g [m1 d1 + m2 (L1 cos k + d2)]
G_a = 0.001 g m2 d2
external = 0.001 J_L^T Rz(-alpha_i) F_B
hold = G - external
```

F_B is the ground force ON the foot. The sign of hold is the sign of the joint in the drawing. The PWM calibration sign is separate. A positive vertical force N contributes 0.001 N [0, x_EE-L0, L2 sin(k+a)] to external. Even when a leg carries zero contact force its weight contributes to the whole robot and to the two pitch torques. There is no independent contact moment in this model.

### How balance is solved

Let s_i = N_i / W, W = total weight. For vertical reactions the three equations are sum(s_i)=1, sum(s_i X_i)=X_C and sum(s_i Y_i)=Y_C. A tripod has a unique solution if its contact triangle has nonzero area. The solver rejects a negative required reaction. At a boundary it reports zero margin.

For four to six feet, equilibrium usually permits many choices. The program minimizes sum((s_i-1/n)^2) subject to balance and s_i >= 0. If torque limits are provided, each absolute holding-torque inequality gives an interval for s_i. The solver intersects the intervals, then searches the active bounds to find the closest feasible split to equal loads. A feasible allocation is a prediction of what could work. Compliance and actual ground forces determine what happens on the robot. If no vertical distribution meets the specified torque bounds, the program flags it and prints the unconstrained split for diagnosis. A different set of tangential forces could change that result.

The convex hull uses the designated supporting feet. For a counterclockwise edge from a to b, the signed slack is cross2(b-a, COM_xy-a) / norm(b-a). The minimum is the distance to the nearest edge inside the polygon. Outside it measures violation of a supporting line. A positive value tests resistance to static tipping under gravity alone. Torque, slip, joint range and motion are separate checks.

### Check supplied contact forces

Use --model robot.json --support A --forces forces.json. The force file is one JSON object keyed exactly by the supporting legs. Each value is [Fx,Fy,Fz] in N in the body frame B. The program checks total force, total moment about the whole-robot COM, nonnegative normal force, and tangential magnitude <= friction_mu times normal force. Nonzero tangential force without a friction coefficient is flagged as unknown. No lateral-load optimization, terrain slope, external push, rolling contact, impact or acceleration is modeled.

Add --json for all component centers, leg energies, gravity torques, external torques, holding torques, margins, friction checks and equilibrium residuals. The exit code is 0 if no modeled violation was detected, 1 for a flagged issue and 2 for inconsistent inputs. Unknown data are reported separately. A zero exit code is not hardware clearance.

### Integration and tests

```sh
python3 step7.py --velocity 0 0 20
python3 workspace.py --estimates
python3 stance.py --test
```

The first two commands select the previous calculators. You can import stance.parse, stance.evaluate and statics.gravity in Python. The tests use synthetic data, finite differences of energy and virtual work, independent tripod formulas, redundant contacts, invalid poses, torque constraints and friction cases. No hardware is accessed.

### Reading

- Lynch and Park, [§5.2, Statics of Open Chains](https://modernrobotics.northwestern.edu/nu-gm-book-resource/5-2-statics-of-open-chains/), [§8.1, Lagrangian Formulation](https://modernrobotics.northwestern.edu/nu-gm-book-resource/chapter-8-1-lagrangian-formulation-of-dynamics-part-1-of-2/), [§8.7, Constrained Dynamics](https://modernrobotics.northwestern.edu/nu-gm-book-resource/8-7-constrained-dynamics/) and [§12.2.1, Friction](https://modernrobotics.northwestern.edu/nu-gm-book-resource/12-2-1-friction/).
- Orsolino et al., [Feasible Region](https://scaron.info/publications/tro-2020.html), IEEE Transactions on Robotics (2020). This explains why contact geometry and actuator feasibility are separate tests.
