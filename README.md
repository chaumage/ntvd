# ntvd

**Non-terrestrial vehicle design.** An independent computation core, in Zig, for sizing and
evaluating vehicle architectures (aircraft, boats, foilers, anything built from components
with physical equations), with room around it for the tools that will use it.

An engineer describes a vehicle as **components wired together**, picks for each component a
**model** (a first-order formula today, measured data or a detailed simulation tomorrow), and
the core evaluates it: instantaneous forces, time histories, and (planned) trim points and
optimization.

Zero dependencies beyond the Zig standard library. No allocation after startup. Deterministic.

## Quick start

Requires Zig **0.17.1** (the `std` API moves between releases; the version is pinned in
`build.zig.zon`).

```sh
zig build test                  # everything: unit, property, scenario, fuzz, style
zig build tidy                  # style rules only
zig build fuzz -Dfuzz-iterations=200000 -Dfuzz-seed=42 -Dfuzz-verbose=true -Doptimize=ReleaseSafe
zig build check                 # compile without running
```

Use `-Doptimize=ReleaseSafe` for anything long-running: it keeps the assertions, which are
part of this project's safety model. `ReleaseFast` removes them, for benchmarking only.
`-Dfuzz-seed` takes a decimal number.

## What it looks like

A small open-tree multibody aircraft: a free root body, frame sensors for kinematics, explicit
`flow_supply` components for local airflow, and wing/thruster wrenches applied through
`Spec.Multibody.frame_wrenches`. (Full version in `src/core/model/scenarios.zig`.)

```zig
const spec: model.Spec = .{
    .components = &.{
        .{ .name = "air", .component = .{ .air = .{ .fixed = .{
            .density_kg_m3 = 1.225, .speed_of_sound_ms = 340.0,
        } } } },
        .{ .name = "flow", .frame = "body",
          .component = .{ .flow_supply = .{ .apply = .{} } } },
        .{ .name = "wing", .frame = "body",
          .component = .{ .wing = .{ .linear = .{ ... } } } },
    },
    .externals = &.{ .{ .name = "altitude", .dim = base.dim.length } },
    .connections = &.{
        .{ .from = "altitude", .to = "air.altitude" },
        .{ .from = "fs.linear_velocity", .to = "flow.linear_velocity" },
        .{ .from = "fs.angular_rate", .to = "flow.angular_rate" },
        .{ .from = "air.density", .to = "flow.density" },
        .{ .from = "air.speed_of_sound", .to = "flow.speed_of_sound" },
        .{ .from = "flow.airflow", .to = "wing.airflow" },
    },
    .multibody = .{
        .frames = &.{ .{ .name = "world" }, .{ .name = "body", .inertia = ... } },
        .joints = &.{ .{ .name = "root", .kind = .free, .mode = .free,
                         .parent = "world", .child = "body", ... } },
        .frame_sensors = &.{ .{ .name = "fs", .frame = "body" } },
        .frame_wrenches = &.{ .{ .frame = "body", .from = "wing.wrench" } },
        .gravity_world = .{ .z = 9.80665 },
    },
};

// Storage is caller-owned and exactly sized: ask first, then carve. Nothing is allocated by
// the core, and evaluation never allocates.
const needed = model.bytesNeeded(&spec);   // exact byte count for this architecture
var plan_storage: [256 * 1024]u8 align(model.storage_alignment) = undefined;
std.debug.assert(needed <= plan_storage.len); // an embedder may size its buffer from `needed`
var diag: model.Diagnostic = .{};
const plan = model.compileInto(&plan_storage, &spec, &diag) catch |err| {
    // `diag.message()` says what is wrong; `error.BufferTooSmall` means `needed` did not fit.
    return err;
};

var ws_storage: [16 * 1024]u8 align(model.storage_alignment) = undefined;
const ws = model.Workspace.into(plan, &ws_storage);
```

To replace the analytic wing by measured wind-tunnel data, change **one value**, from
`.wing = .{ .linear = ... }` to `.wing = .{ .polar_table = ... }`. The connections do not change.
That is the whole mechanism for gaining fidelity over a project.

## Layout

The core solver is isolated under `src/core/`. Everything that will sit above it gets its own
top-level directory, so adding a GUI or a CLI never disturbs the solver.

| Directory | Layer | Role |
|---|---|---|
| `src/core/base` | L0 | dimensions, units, geometry, lookup tables, linear algebra, rng, atmosphere |
| `src/core/multibody` | L1 | spatial algebra, spatial inertia, joints, rigid-body dynamics |
| `src/core/components` | L2 | the component contract and the physical models |
| `src/core/model` | L3 | architecture spec, compiler, immutable evaluation plan |
| `src/core/solve` | L4 | numerical methods acting on a plan (time integration, damped Newton) |
| `src/analysis/` | L5 | trim points, directional envelope, mission segments |
| `src/optimize/` | planned | design-variable optimization over analyses |
| `src/io/` | planned | spec and result file formats |
| `src/cli/` | planned | command-line front end |
| `src/gui/` | planned | desktop graphical front end |
| `test/` | | architecture fuzzer (multibody, frames, signals, transforms), style checker |
| `docs/` | | design decisions, style rules, how to add a component |

Core layers depend only downward, and the build graph enforces it: a layer can import only the
modules it is given in `build.zig`. The same rule is reserved for the planned layers in
`test/tidy.zig`; each placeholder directory has a README describing its intended role.

## Documents

- [`docs/DESIGN.md`](docs/DESIGN.md): architecture, decisions and their rationale, roadmap
- [`docs/MULTIBODY_ARCHITECTURE.md`](docs/MULTIBODY_ARCHITECTURE.md): selected direction for
  multibody inertia, joints and articulated dynamics
- [`docs/CONVENTIONS.md`](docs/CONVENTIONS.md): frames, signs, orientation and placement rules
- [`docs/TIGER_STYLE.md`](docs/TIGER_STYLE.md): the coding rules and which ones a machine checks
- [`docs/ADDING_A_COMPONENT.md`](docs/ADDING_A_COMPONENT.md): add a kind or a new model

## Status

Early. The skeleton is complete and tested end to end; the physics library is small. See the
roadmap in `docs/DESIGN.md` for what exists and what is next (mission analysis, optimizer, file
formats, more components). Open-tree multibody dynamics, trim, and directional envelope are available; algebraic loops and
closed kinematic loops are out of scope. Components are 3D by default: local airflow in, local
wrench out, with frame sensors and `flow_supply` providing moving-frame airflow. The fuzzer
covers multibody specs, signal wiring, frame transforms, and total evaluation; the style checker
protects the compiler's reserved generated-node name prefix.
