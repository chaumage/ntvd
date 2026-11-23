# Conventions

Physical and geometric conventions for `ntvd`. Anything that crosses a frame boundary, a sign
or an angle order is written down here. The geometric rows of the sign table are pinned by tests
in `src/core/base/geometry.zig`; §4 says where the remaining rows are pinned.

## 1. Frames

All frames are **right-handed**. A positive rotation is counter-clockwise when looking from the
positive end of the axis towards the origin.

| Frame | Axes | Used by |
|---|---|---|
| **World (inertial)** | `x` north, `y` east, `z` **down** (NED) | externals, body position, gravity |
| **Body** | `x` forward, `y` right, `z` **down** | the vehicle's rigid body |
| **Local** | defined by each kind (see below) | a component's parameters and ports |

Gravity is the acceleration `(0, 0, +g)` in world coordinates; at level attitude the
gravitational force is `(0, 0, +m g)` in the body frame.

A component's **local** frame is its natural frame. Its parameters and its ports are expressed
there, never in world coordinates. Kinds define their axes in their module header; the first
ones are:

- **Wing / lifting surface:** `x` chordwise forward, `y` spanwise right, `z` normal down.
  Positive angle of attack gives lift along local `-z`; positive drag is along local `-x`;
  positive sideslip gives side force along local `+y`.
- **Thruster:** `x` along the thrust axis, positive forward. It consumes the same local airflow
  field as a wing; axial flow drives a local wrench along `+x` with an optional local moment.
- **Airflow source:** a body-frame field at the vehicle origin: velocity `v`, body rate `omega`,
  density and sound speed. It has no placement. The compiler supplies a local copy to each
  consumer, so a model never resolves body motion itself.

For a field source at the body origin and a consumer placed at `r` with body-to-local rotation
`R`, the compiler-inserted `flow_supply` node computes

```
v_local    = R^T (v + omega x r)
rate_local = R^T omega
```

A model samples the supplied field at any local point `p`:

```
v(p)     = v_local + rate_local x p
alpha    = atan2(v(p).z, v(p).x)
beta     = atan2(v(p).y, hypot(v(p).x, v(p).z))
airspeed = |v(p)|
```

Wire a body-frame field output to a local-field input with `.attachment = .airflow`; the
compiler inserts `flow_supply` using the **target** component's placement. A plain cross-frame
field wire is rejected, and the attachment gain must be `1.0`. The generic vector transform
still refuses a local destination because velocity alone cannot carry the `omega x r` shift.

## 2. Placements

A `ComponentSpec.placement` is **body-relative** and fixed for the whole run (relative motion
between components is out of scope for now):

- `position_m`: the origin of the local frame, in the body frame, metres.
- `attitude_rad`: intrinsic Z-Y-X `(roll, pitch, yaw)`, radians, giving **body ← local**.

The rotation matrix `R` maps local coordinates to the body frame: `p_body = R · p_local`.
A rigid attachment of a component to the vehicle transfers its local wrench to the body origin:

```
F_body = R · F_local
M_body = R · M_local + r_body × F_body
```

## 3. Orientation representation

- **Authoring and reporting:** intrinsic Z-Y-X Euler angles `(roll, pitch, yaw)`, radians.
- **Storage and computation:** unit quaternion `(w, x, y, z)`, Hamilton convention.
- `q` is the **pitch rate**; the orientation is always called `attitude` or `quat`. Never use
  `q` for a quaternion.
- `q` and `-q` denote the same rotation. Equality of orientations is up to sign.
- A quaternion state is renormalized after each accepted integration step. Its derivative is
  `attitude_dot = ½ attitude ⊗ (0, ω)`, with `ω` the body rate.

## 4. Sign table

Each row is an invariant. Geometric and rigid-body rows are pinned today by tests in
`src/core/base/geometry.zig`, `src/core/components/body.zig` and `src/core/model/compile.zig`;
aerodynamic rows are pinned by tests in `src/core/base/airflow.zig`,
`src/core/components/flow_supply.zig` and `src/core/components/wing.zig`.

| Operation | Expected result | Pinned by |
|---|---|---|
| sampled velocity along local `+z` | positive `alpha` | `base airflow: flow angles follow the documented signs` |
| sampled velocity along local `+y` | positive `beta` | `base airflow: flow angles follow the documented signs` |
| positive `alpha` on a wing | lift along local `-z` | `wing: positive alpha lifts along local -z and drags along local -x` |
| positive `beta` on a wing | side force along local `+y` | `wing: positive beta gives a side force along local +y` |
| positive roll rate `p` | right wing down | `Quat: positive body rates match the sign table` |
| positive pitch rate `q` | nose up | `Quat: positive body rates match the sign table` |
| positive yaw rate `r` | nose right | `Quat: positive body rates match the sign table` |
| force `F = (1, 0, 0)` at `r = (0, 0, -0.4)` (above the CG, z is down) | moment `-y` (`r × F`), nose down | `compile: a rigid wrench at an offset` |
| gravity at level attitude | body force `(0, 0, +m g)` | `body: gravity is world-down and rotates into the body frame` |
| envelope path angle `gamma > 0` | world velocity has `+z` (descending); body pitch is `alpha - gamma` | `envelope: glider vertical dive` |
| positive yaw of 90° | body `+x` maps to world `+y` | `Quat: identity and basis rotations` |
| positive pitch of 90° | body `+x` maps to world `-z` (up) | `Quat: identity and basis rotations` |
| positive roll of 90° | body `+y` maps to world `+z` (down) | `Quat: identity and basis rotations` |
| `toEuler(fromEuler(roll, pitch, yaw))` | `(roll, pitch, yaw)` for `\|pitch\| < 90°` | `Quat: Eulers round-trip` |

## 5. Rigid attachment

A component is attached to the vehicle with **one** connection:

```zig
.{ .from = "wing.wrench", .to = "body.mount", .attachment = .rigid },
```

- The source is a `wrench` output in the component's local frame.
- The destination is the designated body's wrench summing input, in the body frame.
- `compile` generates one mount node from the source's placement, applying the transform of
  §2. There is no implicit second link and no separate force/moment wiring. The node is
  ordinary and inspectable as `__x_<n>`; its `wrench` output is what drives `body.mount`.
- A component attaches at most once: a second `.rigid` wire from the same component is
  `MultiplyDriven`. Different components may all attach to the same mount, whose
  contributions add.
- A non-wrench source is `RigidAttachmentNotWrench`; a destination other than the body's mount
  is `RigidAttachmentToNonBody`; a rigid attachment with no designated body is `AmbiguousBody`.
- The connection `gain` is dimensionless and applies to the whole wrench; normally `1.0`.
  Reverse a sign in the component's local vectors, not in the attachment.

## 6. Airflow attachment

Every airflow-interacting kind has the same interface: a local `airflow` input and a local
`wrench` output. One body-frame source can feed many consumers:

```zig
.{ .from = "flow.airflow", .to = "wing.airflow", .attachment = .airflow },
.{ .from = "flow.airflow", .to = "motor.airflow", .attachment = .airflow },
```

- The source must be a body-frame field output; the target must be a local-frame field input.
- The compiler generates one `flow_supply` node per consumer with the target's placement. It is
  ordinary and inspectable as `__x_<n>`; the source field is unchanged and can be shared.
- The gain must be `1.0`: rotating and shifting a field is not a scalar scaling operation.
- A model may add probe points inside its own frame without changing its ports or wiring.

## 7. Body dynamics

A plan has at most one six-degree-of-freedom body. Its state order is velocity, rate, position,
attitude:

```
velocity_body (3)   rate_body (3)   position_world (3)   attitude (4)
```

Newton-Euler in the rotating body frame, with the origin at the CG and diagonal inertia:

```
g_body    = conj(attitude) · (0, 0, +g)
v_dot     = (F_mount + m g_body) / m - ω × v
ω_dot     = I⁻¹ (M_mount - ω × (I ω))
p_dot     = attitude · v
attitude_dot = ½ attitude · (0, ω)
```

- The body is not feedthrough: its outputs depend on the state alone, so reading the attitude
  cannot form an algebraic loop through the mount.
- `gravity_m_s2` defaults to `g0` and zero disables gravity. Only principal moments of inertia
  are modelled; products of inertia are a future extension.
- Acceleration transforms are refused entirely; the generic cross-frame velocity transform still
  refuses a local frame. Use the `airflow` source and an `.airflow` attachment (§6), whose
  generated supply node applies the rate shift `omega x r`. Pure rotations between world and
  body and the static placement transform of §2 are all the graph applies.

## 8. Spatial vectors

The multibody layer uses **linear-first** 6D vectors. Block indices 0..2 are linear/force, and
3..5 are angular/moment:

```
Motion6  = [ linear velocity or spatial linear, angular velocity or angular acceleration ]
Wrench6  = [ force, moment ]
```

This matches the flat order of `base.Wrench`. Power is `force . linear + moment . angular`.
Featherstone's texts often use angular-first order; convert block order once at the boundary and
never mix the two conventions in one expression.

A `Transform` maps **child coordinates to parent coordinates**. Its rotation `R` maps child axes
to parent axes, and its translation `p` is the child origin expressed in parent coordinates:

```
point_parent = R * point_child + p

motion.linear_parent  = R * motion.linear + p x (R * motion.angular)
motion.angular_parent = R * motion.angular

wrench.force_parent  = R * wrench.force
wrench.moment_parent = R * wrench.moment + p x (R * wrench.force)
```

These transforms preserve power. Spatial acceleration is not the classical acceleration of the
frame origin; the helper is:

```
classic.linear = spatial.linear + omega x linear_velocity
```

For a point at offset `r` in the frame:

```
a_point = classic.linear + alpha x r + omega x (omega x r)
```

The dual cross products used by recursive dynamics are defined so that
`power(crossMotion(v, m), w) = -power(m, crossWrench(v, w))`.

A `SpatialInertia` stores mass `m`, the COM offset `c` from the current frame origin expressed in
that frame, and the full symmetric inertia `I_C` about the COM in that frame. Its linear-first
matrix maps motion to wrench:

```
I_spatial = [ m I3,        -m [c]x                         ]
            [ m [c]x,      I_C + m (|c|^2 I3 - c c^T)      ]
```

The lower-right block applies the parallel-axis theorem, and the whole matrix is symmetric.
A point mass is stored with zero rotational inertia about its COM. Welded inertias are composed
about a common origin by moving each inertia to the combined COM; `I_C` is unchanged by a change
of frame origin, while a rigid transform rotates it as `R I_C R^T`.

Rank-deficient inertia is real for point masses and thin bodies. Report it with singularity
checks; never add an arbitrary epsilon to make an inertia matrix invertible.

### Multibody topology

Frame `0` is world and is massless. Every other frame declares exactly one parent joint and is
listed parent-before-child, so the graph is a tree. Revolute and prismatic axes are expressed in
the child frame.

Moving joints consume flat generalized-coordinate offsets:

| Joint | q slots | u slots | q layout |
|---|---:|---:|---|
| revolute, prismatic | 1 | 1 | scalar |
| spherical | 4 | 3 | quaternion, angular velocity |
| free | 7 | 6 | position and quaternion, linear and angular velocity |

Fixed and locked joints are eliminated. Their inertias are transformed into the nearest moving
ancestor and composed into a composite rigid body; a moving joint behind a weld is re-parented to
that body frame with the fixed chain folded into its transform. Free and spherical bodies require
nonsingular rotational inertia; a revolute body only requires positive inertia about its joint
axis. Singular inertia is reported, never regularized.

### Kinematics

Forward kinematics composes moving-joint transforms from world to each body and stores
`world_from_body`, which maps body coordinates to world coordinates. Generalized speeds are
body-frame spatial speeds: the free joint uses `[linear; angular]` in body coordinates, and the
spherical joint uses angular velocity in body coordinates. A free joint therefore has
`q = [position xyz, quaternion wxyz]` and `qdot.position = R(q) * u.linear`; its quaternion rate is
`Quat.derivative(q, u.angular)`.

A body Jacobian maps the flat speed vector `u` to that body's spatial velocity expressed in body
coordinates. A wrench `w` at a frame owned by a body projects through the transpose of that
body's Jacobian:

```
tau += J_body^T * w_body
```

`w_body` is the frame wrench shifted to the body frame by the frame's fixed transform. This makes
`power(w, v_body) = tau · u`.

The **child frame origin is the joint origin**. Revolute and prismatic axes pass through it and are
expressed in child coordinates. An offset centre of mass is encoded in the inertia's COM offset;
the child frame is not moved away from the pivot.

### Dynamics

Inverse dynamics uses the equation

```
tau = M(q) * u_dot + C(q, u) - sum(J_i^T * w_i)
```

where `w_i` are wrenches applied at frames. They are shifted to the owning body frame before
projection. World-frame wrenches contribute nothing.

`M(q)` is the dense joint-space mass matrix in flat `u` order. It is assembled with a composite
rigid-body pass: each moving body's composite inertia includes its welded and moving descendants.
For each generalized-speed column, the joint motion column is multiplied by that composite inertia
and the resulting wrench is shifted to each ancestor in turn. `C(q, u)` is inverse dynamics with
`u_dot = 0` and no applied wrenches.

Gravity is not built into the multibody core. It is supplied as an ordinary frame wrench at the
body COM. Singular inertia is reported by topology validation and is never regularized in the mass
matrix or bias.

Forward dynamics solves

```
M(q) * u_dot + C(q, u) = tau_applied
```

for the free and torque-driven DOFs. A `free` joint is solved with zero actuator force; a
`torque_driven` joint uses the caller's command. A `prescribed` joint is not solved: its
acceleration is supplied by the caller and the solver reports the required joint reaction. The
command input is ignored on free and prescribed joints. Frame wrenches are projected with
`J^T w` and included in `tau_applied`, so gravity is an ordinary external wrench.

The dense solve partitions the flat `u` layout into solved and prescribed rows. With sets `S` and
`P`, it solves `M_SS * udot_S = applied_S - C_S - M_SP * udot_P`, then reports
`reaction_P = M_PS * udot_S + M_PP * udot_P + C_P - applied_P`. Prescribed dynamics are supplied as
accelerations; the core does not evaluate motion laws. A singular reduced mass matrix is reported
to the caller with a pivot-ratio diagnostic and is never regularized.

The articulated-body algorithm (ABA) solves the same acceleration problem for trees without
prescribed joints. It builds articulated inertia operators from the leaves toward the root and
then propagates accelerations outward, avoiding assembly of the dense mass matrix. Prescribed
joints remain on the dense path so their reactions are reported by the existing partition.
ABA uses the same command, external-wrench and singular-reporting conventions as the dense solve;
it never regularizes a singular articulation.

An explicit `Spec.multibody` tree is opt-in. Its compiled topology is stored in the immutable
`Plan`; its generalized coordinates and speeds are appended to the flat state vector as `q`, then
`u`, after ordinary component states. Free and spherical joint quaternions are recorded as
attitude states and normalized after accepted integration steps. Torque commands, prescribed
accelerations and frame wrenches are read from external or component-output signal paths. A source
node is read after normal evaluation; invalid node output, non-finite values or a bad multibody
state invalidate the multibody step and leave derivatives finite and zero. An external wrench is
taken as expressed in the declared multibody frame. A component local wrench is transformed by the
component's `placement` before it enters the tree. World/body component wrench sources are
rejected for now, and legacy `rigid` attachments are rejected when `Spec.multibody` is present.
`MultibodySpec.gravity_world` is an optional uniform world-frame acceleration. Zero disables it.
When non-zero, `Plan.rhs` injects an implicit wrench per massive composite body at runtime:
`g_body = R_wb^T * gravity_world`, `force = m * g_body`, `moment = com x force`, expressed at the
body origin. This uses current kinematics, so it stays correct for rotating free bodies. Gravity
is configuration, not a component output signal. `Plan.rhs` evaluates the dense multibody solve,
writes `q_dot = derivativeQ(q, u)` and `u_dot` into the appended state slots, and lets RK4
integrate them with the usual attitude renormalization. Singular solves never regularize the mass
matrix. ABA remains internal and is not dispatched from `Plan`. Legacy single-body specs have no
compiled multibody tree and keep their existing behavior.

## 9. Reserved identifiers

- Generated nodes are named `__x_<n>`. User components and externals may not use the `__x_`
  prefix.
- SI everywhere inside the core. Unit conversion happens at the boundary (`base.units`).
