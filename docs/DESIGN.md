# Design

## 1. Purpose and scope

Evaluate and size vehicle architectures built from components described by physical
equations, and (later) optimize them against criteria the engineer defines.

Three requirements drive everything:

1. **Fidelity must be able to grow.** A component starts as a two-parameter formula and later
   becomes a table of measurements or the result of a detailed simulation, without touching
   the rest of the vehicle.
2. **Dynamics must fit.** The first uses are steady (forces, balance), but time-domain
   behavior (stability, maneuvering, transients) must not require redesigning the core.
3. **Wrong answers must be hard to produce.** A sizing tool is trusted for decisions. It must
   reject malformed models, flag results outside a model's validity, and never return NaN
   as if it were a number.

Out of scope for the core: user interface, file formats, plotting. They are shells around it.

## 2. Layers

```
src/analysis/           steady analyses (built today)
  L5  analysis      trim, directional envelope; (planned) mission segments
src/core/               the solver (built today)
  L4  solve        time integration, damped Newton; (planned) algebraic loops
  L3  model        Spec -> compile -> Plan (+ Workspace)
  L2  components   contract + kinds (air, airflow, body, gain, wing, ...)
  L1  multibody    spatial algebra, spatial inertia, joints, rigid-body dynamics
  L0  base         dim, units, geometry, validity, tables, linalg, rng, atmosphere, limits
```

Dependencies point down only. `build.zig` creates one Zig module per layer and passes each
only the lower layers it may use, so a violation does not compile. `test/tidy.zig` repeats the
rule as a check on import statements, and forbids relative imports across layers.

Frame, sign, orientation and placement conventions are in [`CONVENTIONS.md`](CONVENTIONS.md).
They are normative: a component author picks up its local axes from there. Its geometric sign
rows are pinned by tests in `src/core/base/geometry.zig`; the document says where the rest are
pinned as the corresponding phases land.

`src/analysis/` now holds trim and directional envelope; mission segments will join them.
Planned above it, each with its own directory under `src/`: `optimize/`, `io/`, `cli/`, `gui/`,
and eventually a C ABI. They are empty except for a README until the work that motivates them
lands.

### 2.1 Architecture assessment (Phase 8 review)

**Verdict: the architecture is relevant and stays.** It is a compiled dataflow graph with
algebraic data types, evaluated by a typed interpreter: `Spec` is a source program, `compile`
is the front end, `Plan` is bytecode, and `evaluate`/`rhs` are allocation-free flat loops.
Rewriting toward OO/vtables, a dynamic-storage ECS or a JIT would add complexity and failure
modes without buying measurable speed at this scale.

The real debt was never the compile/execute split. It was the scalar-only port model, the fixed
per-component port budget and the global worst-case arrays that made every plan pay for the
largest one. This extension replaced those with typed wide ports, one source of truth for
placement, transforms as ordinary graph nodes, and caller-provided exact storage. Physically
reordering nodes into execution order, fusing outputs with derivatives, and a lean `release`
evaluation path remain deferred until a 3D profile justifies them.

The selected direction for articulated dynamics is recorded in
[`MULTIBODY_ARCHITECTURE.md`](MULTIBODY_ARCHITECTURE.md). It keeps the compiled dataflow front
end, but makes inertia, joints and the multibody solver first-class.

## 3. Decisions

### D1. Components are plain `f64` functions; no generic scalar, no automatic differentiation

The first proposal made components generic over the scalar type so that forward-mode AD would
come for free. Zig has no operator overloading, so every equation would become method-call
chains (`a.mul(b).add(c)`), which defeats the point of readable, reviewable physics.

Instead, components are written as natural `f64` equations. Jacobians (for Newton, for
gradient-based optimization) come from finite differences in the solver layer. If a model
later needs exact derivatives, an optional `derivative` hook can be added per kind without
changing existing ones. Decide when a real need appears, with measurements of the cost.

### D2. Kinds and models: the fidelity ladder

A **kind** is a physical role with a fixed signature (a wing takes a local airflow field and
returns a local wrench). A **model** is one implementation of a kind. In code a kind is a
`union(enum)` whose variants are its models:

```zig
.wing = .{ .linear = .{ ... } }        // first estimate
.wing = .{ .polar_table = .{ ... } }   // measured or simulated polars
```

All models of a kind share its signature, so changing the model never changes the wiring.
Fidelity is a *dimension of the data*, not a property of the architecture. Adding a model is
adding one variant and its tests; adding a kind is adding one file and one line in
`registry.zig` (see `ADDING_A_COMPONENT.md`).

Measured data enters through `base.interp` tables, validated at construction (finite, strictly
increasing axes). Outside the measured range a lookup clamps and flags the result
`beyond_envelope`; it never extrapolates silently.

### D3. The contract: signature, feedthrough, states

Each kind declares in a `signature`: inputs, outputs and continuous states, each with a
**port type**, and whether outputs depend algebraically on inputs (`feedthrough`).

A port type is a `Shape` (how many flat slots it occupies), a physical `Dim`, a `Quantity`
(what it physically carries) and a `Frame` (which frame a vector is expressed in):

| shape    | slots | field type | example quantity        | dimension           |
|----------|-------|------------|-------------------------|---------------------|
| `scalar` | 1     | `f64`      | `.scalar`               | any (e.g. speed)    |
| `vec3`   | 3     | `Vec3`     | `.velocity`, `.force`   | implied by quantity |
| `quat`   | 4     | `Quat`     | `.quaternion`           | none                |
| `wrench` | 6     | `Wrench`   | `.wrench`               | force + moment      |
| `airflow` | 8    | `Airflow`  | `.airflow`              | velocity, density, sound speed, rate |

The shape is derived from the field type; the other properties are authored with helpers:
`scalar(dim.speed)`, `vec3(dim.force, .force, .body)`, `quat(.body)`, `wrench(.local)`,
`airflow(.local)`.
A scalar has no frame; every wide port must name one. A physical vector quantity fixes its
dimension, so a `velocity` port cannot be declared in metres. The compiler rejects a
connection whose ports disagree on shape, quantity, frame or dimension.

Wide ports occupy consecutive slots in the flat signal and state arrays. One port has one
wiring entry, carrying `width` slots; a summing input adds every source slot by slot. The
plan stores slot offsets and widths, so evaluation stays a flat loop.

Every component function also receives a `contract.Context`, which is empty: placement and frame
resolution belong to generated nodes, not to the kind. The compiler turns a spec placement into
`frame_transform`, `flow_supply` and rigid mount nodes, so a kind works only in its own local
frame and never parses Euler angles or keeps its own copy.

- A **static** kind has no states; its outputs depend on its inputs (`feedthrough = true`).
- A **dynamic** kind has states with `dx/dt = f(x, u)`. If its outputs depend on the states
  only (`feedthrough = false`), it breaks algebraic loops. This is what lets
  `velocity -> drag -> force -> acceleration -> velocity` compile with no solver.

This is the extension point for dynamics: richer bodies, battery and motor transients,
actuators are all more states and more ports on the same contract.
`contract.expectKindContract` is a property test every model must pass (finite for any
finite input, deterministic, and no dependence on inputs when `feedthrough = false`).

Input ports are either `single` (exactly one source) or `sum` (any number, added; used for
forces so that every contribution is wired explicitly with its sign). Every element is 3D by
default, and every airflow-interacting kind exposes the same interface: one local airflow field
in, one local wrench out. A model samples the supplied field at points in its own frame; adding
a spanwise probe changes no port or wire. A 1D or 2D study fixes parameters in the same 3D
model, never a separate kind. Scalar mirrors are not ports next to a wrench.

### D4. Spec -> compile -> Plan

- **Spec**: plain data, unvalidated; what a person, a file or an editor produces.
- **compile**: checks counts against limits, names, parameters, initial states, that every
  path resolves, that connected ports agree on **shape, quantity, frame and dimension**, that
  every `single` input has exactly one source, and orders components so feedthrough ones
  follow their sources. Every failure is an error code (stable, testable) plus a
  human-readable diagnostic ("`speed [m*s^-1] cannot drive body.force [m*kg*s^-2]`").
- **Plan**: immutable and fully resolved; evaluation is flat loops over indices with no
  lookups and no error paths.

Connections are signal-only. Components with frame-bearing ports declare an explicit multibody
frame; placement is resolved relative to that frame. Static local frame transforms may be
generated as ordinary `frame_transform` nodes (`__x_<n>`).

`Spec.Multibody.frame_sensors` declare frame-sensor nodes. Their outputs (world position/attitude,
frame-local linear velocity and angular rate) are filled from precomputed multibody kinematics
before authored node evaluation, and are wired like normal signals. World<->local vector
transforms for multibody-local frames are generated as dynamic `frame_transform` nodes driven by
that kinematics. `flow_supply` is a normal component wired from frame-sensor twist and atmosphere
signals; it applies placement `omega x r` and outputs a local `Airflow`.

Component wrenches are applied to multibody through `Spec.Multibody.frame_wrenches`, targeting
an explicit multibody frame. Cross-frame wrench transport across different multibody frames is
unsupported. There is no magic body frame, no rigid attachment, and no airflow attachment.

Structural mistakes are therefore caught once, when the model is built, never in a hot loop.

### D5. Evaluation is total; validity is explicit

`Plan.evaluate/derivatives/rhs` accept any `f64` input, NaN and infinity included, and always
return finite signals plus a `Validity`:

- `valid`: inside the model's calibrated range
- `beyond_envelope`: finite result obtained by clamping (stall, end of a table, ISA ceiling)
- `invalid`: physically impossible input, or a non-finite value reached a component; outputs
  are zero and carry no meaning

Optimizers and solvers will probe nonsense. They get a flagged, finite answer they can
penalize, instead of a crash or a silent NaN.

Assertions inside components protect against *programmer* error (a component called directly
with a non-finite input). The plan guards the boundary so that operating conditions (a
diverging simulation, a wild optimizer step) never reach them. The integrator likewise never
returns a non-finite state: it fails with `error.Diverged` and keeps the last good one.

### D6. Dimensions are checked when the model is compiled, not by the type system

Every port carries a `Dim` (exponents of m, kg, s, K, A, plus radian as its own dimension, so
an angle cannot be confused with a plain ratio). `compile` rejects connections between unequal
dimensions. Compile-time dimensional types for *values* inside component code were considered
and rejected for now: they add friction to every equation for a class of error that the
port-level check already catches at the seams where it actually occurs. Revisit if internal
unit mistakes appear.

All values are SI inside the core. Conversion from knots, feet and the like happens at the
boundary (`base.units`).

### D7. Caller-provided exact storage

`src/core/base/limits.zig` keeps only the widths of the encoding (indices are `u16`; a port has
at most `max_ports` slots) and solver policies. There are no global capacities: the size of a
plan and a workspace are computed from the spec.

Nothing in `src/core/` allocates. A plan and a workspace are carved out of a byte buffer the
caller owns, aligned to `model.storage_alignment`:

```zig
const needed = model.bytesNeeded(&spec);           // exact for this spec
const plan = try model.compileInto(buffer, &spec, &diag);
const ws = model.Workspace.into(plan, ws_buffer);
```

`Plan` and `Workspace` are headers of slices into that buffer, so passing a plan by pointer is
cheap and evaluation touches only caller-owned memory. Undersized storage is refused up front
with `error.BufferTooSmall` and a diagnostic stating the size difference. Reusing memory means
recompiling into the same buffer, outside the solver.

### D8. Determinism

No wall-clock, no global state, no hash-map iteration order. The random generator is
implemented in `src/core/base/rng.zig` (xoshiro256++ seeded by SplitMix64) rather than taken
from `std`, because the standard library may change its generators between releases and
golden tests need a sequence that never moves. A test pins it to the standard library's
today. The same input gives bit-identical output, so every failure reproduces from a seed.

### D9. Algebraic loops are rejected for now

Feedthrough components feeding each other in a cycle are reported (`AlgebraicLoop`, naming
the components). The damped Newton solver can now solve residual systems, but the compiler
still rejects loops: routing them through it needs a safe choice of unknowns and residuals per
topology. Until then, break the loop with a dynamic component or turn the loop variable into
an external that an analysis solves for.

## 4. How fidelity evolves on a real project

1. Wire the vehicle with first-order models (`linear` wing, `linear_decay` thruster).
2. Size and explore: sweeps, trim, optimization on that cheap model.
3. A wind-tunnel or CFD campaign produces polars: load them into a `polar_table`, swap the
   one value. The connections, analyses and optimization setup are unchanged.
4. Compare the two models on the same architecture; the difference is the quantified cost
   of the early assumption.
5. Where a detailed solver is too slow to call directly, sample it into a table (or, later,
   a surrogate variant) and use that.

## 5. Testing

| Kind | Where | What it protects |
|---|---|---|
| Unit | each file | analytic cases, hand calculations, tables reproduce linear/bilinear data exactly |
| Contract property | `contract.expectKindContract` | every model of every kind: finite, deterministic, feedthrough honest |
| Scenario | `src/core/model/scenarios.zig` | physical loop compiles; model swap leaves wiring identical; totality under NaN/inf |
| Dynamics | `src/core/solve/integrate.zig` | RK4 vs analytic terminal-velocity solution; measured 4th-order convergence; divergence handling |
| Newton | `src/core/solve/newton.zig` | linear and nonlinear roots, singular/bounded/divergent probes, step limit, bit-identical determinism |
| Trim | `src/analysis/trim.zig` | level-flight lift/thrust balance, flight-condition binding, validity propagation, determinism |
| Envelope | `src/analysis/envelope.zig` | glider terminal speed, thrust and lift limits, sweep symmetry, bit-reproducible ordering |
| Fuzz | `test/fuzz_model.zig` | random valid and invalid architectures: compile never crashes, plans are sound, evaluation is total; generates placements, vector/wrench/airflow ports, cross-frame, rigid and airflow wires, and checks that its generator reaches every reachable error class |
| Style | `test/tidy.zig` | the rules in `TIGER_STYLE.md`, including the reserved `__x_` generated-node prefix |

The fuzzer has run 800 000 random architectures across several seeds in ReleaseSafe
(about 110 000 compiled into plans) without a failure. Two compiler errors are intentionally
outside its reach: `BodyHasNoAttitude` (the closed kind set has no body without an attitude
output) and `TooManyGeneratedNodes` (64 connections cannot exceed the `u16` ceiling). They stay
as defensive checks in `compile.zig`.

## 6. Status and roadmap

Done: base layer; component contract with dynamics and fidelity variants; ten kinds
(`air`, `airflow`, `body`, `flow_supply`, `frame_transform`, `gain`, `load`, `point_mass`,
`thruster`, `wing`); spec/compile/plan; RK4 integration; fuzzer; style checker;
frame/placement conventions and geometry primitives (`Vec3`, `Quat`, `Rotation`); placements in
the spec, generated cross-frame vector and airflow supply transforms, and single-wire rigid
attachment (Phase 3); the 6-DOF body with Newton-Euler dynamics, gravity, quaternion kinematics
and post-step normalization (Phase 4); field-supplied local airflow, `wing` linear and
polar-table models that sample it, and a 3D thruster with a uniform local-airflow-to-wrench
interface (Phase 5);
a damped Newton solver and reduced level-flight trim (Phase 6); directional envelope with a glider terminal-velocity
case, thrust/lift limits and a deterministic sweep driver (Phase 7); a fuzzer that generates
placements, frames, airflow attachments and rigid wires and asserts error-class coverage, plus a style rule that
protects the generated-node name prefix and the recorded architecture verdict (Phase 8).

Next, roughly in order:

1. **Algebraic loops** (`solve`, `model`): choose unknowns and residuals per topology, then
   route feedthrough cycles to the Newton solver (D9).
2. **Mission segments and design studies** (`analysis`): climb, cruise, foiling and range as
   energy/mass-closed compositions of trim points and envelope points.
3. **Optimizer** (`optimize`): design variables bound to spec parameters by path, objectives
   and constraints over analysis outputs; Nelder-Mead and CMA-ES first, NSGA-II later.
   Infeasible or `beyond_envelope` points penalized, never NaN.
4. **More kinds** to prove the core is vehicle-agnostic: hull resistance, foil with ground and
   surface effect, motor, battery, aero moments from measured tables. The real test is that
   foils and hulls fit without touching `model` or `solve`.
5. **Model variants** beyond tables: 2D tables for propeller maps are in `base.interp` but not
   yet used by a kind; a surrogate variant; a bridge to external simulation results.
6. **I/O and C ABI**: JSON (strictly validated) for specs and results; a stable C interface,
   once the spec format has settled.

## 7. Known limitations

- The 6-DOF body models principal inertia only (no products of inertia). Multibody frame
  sensors expose frame-local twist and world pose; dynamic world<->local vector transforms are
  supported for multibody-local frames. Same-multibody-frame wrench/airflow connections with
  identical local placement/orientation pass through; different placements/orientations require
  explicit transform/`flow_supply`. Cross-different-multibody-frame transforms and cross-frame
  wrench transport remain unsupported. `flow_supply` is a normal component that takes frame-local
  twist + atmosphere and applies `ω × r` at placement. Trim/envelope analyses operate on
  multibody root-joint `q/u` bindings and `u_dot` residuals.
- A `wing` has no intrinsic pitching moment: `wrench.moment` is zero. A measured moment model
  is a future extension. Flow sampling is currently uniform at the field rate; non-uniform
  atmospheric fields are not modelled.
- The set of kinds is closed (a tagged union): adding one means editing `registry.zig`.
  Third-party kinds would need a separate C-ABI variant.
- Time integration is fixed-step explicit RK4 with externals held constant over a step. Stiff
  systems and event handling (touchdown, takeoff) are not covered.
- Trim v1 solves only symmetric, wings-level flight: α and one external at fixed speed, or α and
  speed for a glider, against body x/z force derivatives. Side force and moments are assumed zero
  by symmetry, not solved; full six-residual trim needs independent moment controls.
- Envelope v1 trims along a single world direction at a time and classifies the limit from the
  final binding values. It scans speed before refining locally, but a disconnected feasible set
  beyond the first gap is not reported. Directions are NED, so a vertical dive is `+z`.
- The fuzzer's coverage assertions exclude the two defensive compiler errors described in §5;
  adding a body kind without an attitude, or raising the connection budget near the `u16`
  ceiling, would make them reachable and should update that list.
- Tables are piecewise linear (1D and 2D). Smoother interpolation can be added behind the same
  `Lookup` interface.
- Capacity limits are compile-time constants in `limits.zig`; raising them is a rebuild.
