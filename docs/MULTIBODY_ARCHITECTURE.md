# Multibody architecture decision

Status: accepted for the `multibody-core` line of work. The implementation scope is
**open-tree multibody dynamics only**. Closed kinematic loops, couplers and other non-tree
constraints are explicitly out of scope.

## 1. Context

The current core is a compiled dataflow graph: `Spec` is checked by `compile` into an immutable
`Plan`, and evaluation is allocation-free. That structure stays.

The current dynamics model is single-body. `body` owns mass and inertia and integrates the
six-degree-of-freedom Newton-Euler equations. `point_mass` is a separate one-dimensional
component. This is sufficient for early sizing, but it does not extend naturally to vehicles
whose parts move relative to each other.

A previous redesign made the body massless, made mass a placed component, and had the compiler
generate acceleration supplies plus a mass-balance solve. That proved the importance of
separating inertia from the body, but it also tied dynamics to generated algebraic rewrites.
It would need increasingly complex special cases for joint reactions, rotating masses, free
joints, driven joints, prescribed motion and closed loops.

A concrete future case is a VTOL whose motor assemblies tilt:

```text
world
└── free joint: vehicle chassis
    ├── fixed weld: wing and payload inertias
    ├── revolute joint: left motor tilt
    │   └── rigid body: left motor and propeller
    └── revolute joint: right motor tilt
        └── rigid body: right motor and propeller
```

The chassis acceleration, tilt reactions and motor angular momentum should all come from one
dynamics formulation.

## 2. Decision

Adopt a **Featherstone-style reduced-coordinate multibody formulation** as the primary core
for open trees. The previous design reserved a later constraint layer; that layer is no longer
planned for this software.

The governing form for an open tree is:

```text
M(q) * u_dot + C(q, u) = tau
```

Here `q` are generalized coordinates, `u` are generalized speeds, `M(q)` is the joint-space
mass matrix, `C` contains velocity-dependent terms, and `tau` contains applied generalized
forces. There is no constraint Jacobian or Lagrange multiplier in the supported scope.

The split of responsibilities is:

| Concept | Responsibility |
|---|---|
| Frame | massless coordinate frame and attachment point |
| Rigid body | frame plus spatial inertia |
| Point mass | spatial inertia with mass and zero rotational inertia about its COM |
| Joint / mobilizer | allowed relative motion, generalized coordinates and speeds |
| Force element | applies a wrench or generalized force; owns no inertia |
| Solver | computes open-tree accelerations from inertia, joints and applied forces |

The important rule is:

> Mass does not compute its own acceleration. Mass contributes inertia; the system solver
> computes accelerations.

## 3. Consequences for `point_mass` and `body`

`point_mass` becomes an inertial element, not a force law with a force input and an acceleration
output. It carries mass, COM offset and optionally a full inertia about the COM. For a true point
mass the rotational inertia about the COM is zero.

At compile time:

- a point mass welded to its parent is merged into that parent's composite rigid-body inertia;
- a point mass behind a joint becomes a body attached by that joint;
- a massless attachment remains a frame only;
- a singular inertia is reported as a model error or resolved by explicit constraints, never
  hidden with an arbitrary epsilon.

`body` becomes the vehicle frame and the source of pose, velocity and rate outputs. It no longer
owns mass, gravity or Newton-Euler dynamics in the long term. Gravity becomes an explicit force
field applied at each inertial body's COM.

## 4. Joint semantics

Joints are first-class compiled objects. Each joint declares its parent frame, child frame,
type, state layout, motion subspace and drive mode.

| Mode | Meaning | Solver treatment |
|---|---|---|
| fixed | no relative motion | merge into composite inertia |
| free | relative motion, no actuator | unknown acceleration, zero actuator force |
| torque-driven | actuator applies force or torque | unknown acceleration, command supplies `tau` |
| prescribed | motion imposed as a function of time | solve for required reaction force or torque |
| locked | currently fixed | zero DOF, treated as a weld |

Torque-driven and prescribed joints are deliberately distinct. A torque command forms the
dynamics problem; a prescribed angle or rate constrains it and produces a reaction-torque
report.

Initial joint kinds should be fixed, revolute, prismatic, spherical and free-floating. New kinds
are added as motion subspaces, not as new force-balance rewrites.

## 5. Solver layering

Implementation proceeds in layers, each independently testable:

1. Spatial algebra: transforms, motion and wrench vectors, adjoints, cross operators.
2. Spatial inertia: point and rigid constructors, origin shifts, composition, rank checks.
3. Topology: named frames, joints, DOF offsets, fixed-weld merging, validation.
4. Kinematics: forward kinematics and Jacobians, including wrench-to-`tau` projection.
5. Inverse dynamics and mass matrix: RNEA and CRBA.
6. Open-tree forward dynamics: a dense solve first, then ABA as an optimization.
7. Plan integration: multibody `q` and `u` are the integrated state.
8. Force elements: ordinary components contribute wrenches or `tau` through signal paths.
9. Out of scope: loops, couplers, constraint Jacobians, Lagrange multipliers and
   post-integration closure projection.

Force elements remain ordinary components. Their wrenches are accumulated per frame and
projected through the joint Jacobians. The open-tree multibody solve then computes `u_dot`;
generalized positions are advanced from `u`, with quaternion normalization where needed.

`Spec.Multibody.frame_sensors` expose frame kinematics as normal signal nodes filled from
precomputed multibody kinematics before authored node evaluation. Supported dynamic world<->local
vector transforms are generated as frame-transform nodes driven by that kinematics. `flow_supply`
is a normal component wired from frame-sensor twist and atmosphere signals.

Component local wrenches are applied through `Spec.Multibody.frame_wrenches`; same-frame placement
transform is supported. Cross-frame wrench transport across different multibody frames remains
unsupported. Uniform gravity is configured on `MultibodySpec.gravity_world` and injected at
runtime as an equivalent body-origin wrench per massive body using current body attitude and
composite mass/COM.

## 6. First milestone

The first implementation milestone is:

> A free-floating vehicle root with one or more welded point masses, plus one revolute joint
> carrying a motor mass, with free and torque-driven modes.

That milestone proves spatial inertia, composite bodies, root free-flyer dynamics, joint
dynamics and reaction wrenches. It is the target open-tree capability for this line of work.

Minimum analytic checks:

1. constant force on one mass gives `a = F / m`;
2. off-center force gives moment `r x F`;
3. welded masses match a directly composed inertia;
4. pendulum under gravity and under applied torque matches hand-derived equations;
5. prescribed motor rate produces the expected centripetal reaction;
6. a free-floating root reproduces the current single-body model for equivalent data.

## 7. Explicit non-goals for this decision

- No symbolic generation of per-mass acceleration supplies or mass-balance equations.
- No arbitrary inertia regularization.
- No constrained-coordinate DAE as the default solver for ordinary tree joints.
- No port-Hamiltonian or bond-graph core in the first implementation.
- No closed kinematic loops, couplers, constraint Jacobians, Lagrange multipliers or
  post-integration closure projection. Open-tree reduced coordinates are the supported scope.

## 8. References

Sources used for this decision are freely available. Check the license of each artifact before
copying code; paper and software licenses can differ.

- Featherstone and Orin, *Robot Dynamics: Equations and Algorithms*:
  <http://royfeatherstone.org/papers/icra00.pdf>. RNEA, CRBA, ABA and articulated inertias.
- Featherstone, spatial vector documentation:
  <http://royfeatherstone.org/spatial/v1/documentation.html>. Spatial algebra and joint models.
- Pinocchio paper: <https://hal.science/hal-01866228>; software:
  <https://github.com/stack-of-tasks/pinocchio>, BSD-2-Clause. Joint types and constrained
  dynamics.
- RBDL: <https://github.com/rbdl/rbdl>, zlib. Featherstone algorithms and joint modelling.
- Simbody paper: <https://pmc.ncbi.nlm.nih.gov/articles/PMC4390141/>; software:
  <https://github.com/simbody/simbody>, Apache-2.0. Mobilizers and prescribed motion.
- Simbody minimal joint formulation: <https://pmc.ncbi.nlm.nih.gov/articles/PMC3002261>.
  Comparison of mobilizers and constraints (background only; constraints remain out of scope).
- Featherstone, sparse factorization for branched trees:
  <http://royfeatherstone.org/papers/sparse.pdf>.
