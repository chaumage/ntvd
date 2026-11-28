//! Fixed-step explicit time integration of a compiled plan.
//!
//! Classic fourth-order Runge-Kutta. Externals are held constant over a step (zero-order
//! hold); the caller updates them between steps to follow a schedule or a control law.
//!
//! The integrator is the guardian of the numerical-health invariant: it never hands a
//! non-finite state back. A step that would produce one fails with `error.Diverged` and
//! leaves the state untouched, so the caller keeps the last good point to report.
//!
//! Storage follows the model layer: `Workspace` is a header carved from caller-provided
//! storage, holding the model workspace plus the RK4 stage scratch.

const std = @import("std");
const assert = std.debug.assert;
const base = @import("base");
const multibody = @import("multibody");
const model = @import("model");
const storage = model.storage;

const Plan = model.Plan;
const Validity = base.Validity;

/// Scratch of one integration: the model workspace and five state vectors (four stages plus
/// the trial state).
pub const Workspace = struct {
    model: model.Workspace,
    scratch: []f64,

    /// Bytes needed for `plan`, including this header.
    pub fn bytesNeeded(plan: *const Plan) usize {
        var sizer: storage.Sizer = .{};
        sizer.add(Workspace, 1);
        addTo(plan, &sizer);
        return sizer.bytes();
    }

    /// Contributes the sizes of the arrays, for a workspace embedded in a larger struct.
    pub fn addTo(plan: *const Plan, sizer: *storage.Sizer) void {
        model.Workspace.addTo(plan, sizer);
        sizer.add(f64, 5 * plan.n_states);
    }

    /// Builds a workspace in `buffer`, which must be at least `bytesNeeded(plan)` long.
    pub fn into(plan: *const Plan, buffer: storage.Buffer) *Workspace {
        var carver = storage.Carver.init(buffer);
        const ws = carver.takeOne(Workspace);
        ws.* = .{
            .model = model.Workspace.carve(plan, &carver),
            .scratch = carver.take(f64, 5 * plan.n_states),
        };
        assert(carver.cursor == bytesNeeded(plan));
        return ws;
    }
};

pub const storage_alignment = storage.alignment;

pub const StepError = error{
    /// The step produced a non-finite state (or `dt` made no sense). State unchanged.
    Diverged,
};

/// Advances `x` by one step of length `dt` seconds. Returns the worst validity met in any
/// of the four stage evaluations.
pub fn rk4Step(
    plan: *const Plan,
    x: []f64,
    externals: []const f64,
    dt: f64,
    ws: *Workspace,
) StepError!Validity {
    const n: usize = plan.n_states;
    assert(x.len == n and externals.len == plan.n_external_slots);
    assert(ws.model.signals.len == plan.n_signals);
    assert(ws.scratch.len == 5 * n);
    if (!(dt > 0.0) or !std.math.isFinite(dt)) return error.Diverged;

    const k1 = ws.scratch[0..n];
    const k2 = ws.scratch[n..][0..n];
    const k3 = ws.scratch[2 * n ..][0..n];
    const k4 = ws.scratch[3 * n ..][0..n];
    const stage = ws.scratch[4 * n ..][0..n];

    var worst = plan.rhs(x, externals, &ws.model, k1);
    axpy(stage, x, 0.5 * dt, k1);
    worst = worst.worst(plan.rhs(stage, externals, &ws.model, k2));
    axpy(stage, x, 0.5 * dt, k2);
    worst = worst.worst(plan.rhs(stage, externals, &ws.model, k3));
    axpy(stage, x, dt, k3);
    worst = worst.worst(plan.rhs(stage, externals, &ws.model, k4));

    for (stage, x, k1, k2, k3, k4) |*out, xi, a, b, c, d| {
        out.* = xi + dt / 6.0 * (a + 2.0 * b + 2.0 * c + d);
        if (!std.math.isFinite(out.*)) return error.Diverged;
    }
    try normalizeAttitudes(plan, stage);
    @memcpy(x, stage);
    return worst;
}

/// out = x + h * k
fn axpy(out: []f64, x: []const f64, h: f64, k: []const f64) void {
    for (out, x, k) |*o, xi, ki| o.* = xi + h * ki;
}

/// Renormalizes every multibody quaternion in `state`. On a zero or non-finite norm the step is
/// refused before the caller's state is touched.
fn normalizeAttitudes(plan: *const Plan, state: []f64) StepError!void {
    const mb = plan.multibody orelse return;
    const topo = &mb.topology;
    for (topo.joints[0..topo.n_joints]) |joint| {
        if (joint.kind == .spherical) {
            const off: usize = mb.q_offset + joint.q_offset;
            const q = base.Quat.normalized(.{
                .w = state[off],
                .x = state[off + 1],
                .y = state[off + 2],
                .z = state[off + 3],
            }) orelse return error.Diverged;
            state[off] = q.w;
            state[off + 1] = q.x;
            state[off + 2] = q.y;
            state[off + 3] = q.z;
        } else if (joint.kind == .free) {
            const off: usize = mb.q_offset + joint.q_offset + 3;
            const q = base.Quat.normalized(.{
                .w = state[off],
                .x = state[off + 1],
                .y = state[off + 2],
                .z = state[off + 3],
            }) orelse return error.Diverged;
            state[off] = q.w;
            state[off + 1] = q.x;
            state[off + 2] = q.y;
            state[off + 3] = q.z;
        }
    }
}

// ---------------------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------------------

/// Comfortably larger than any integration fixture; the exact size is `bytesNeeded(spec)`.
const test_plan_bytes = 256 * 1024;
const test_ws_bytes = 8 * 1024;
const test_mb_ws_bytes = 512 * 1024;

const mb_milestone = struct {
    const n_states = 15;
    const chassis = multibody.inertia.SpatialInertia.fromRigidBody(2.0, .{}, .{
        .{ 2.0, 0.0, 0.0 },
        .{ 0.0, 2.0, 0.0 },
        .{ 0.0, 0.0, 2.0 },
    });
    const payload = multibody.inertia.SpatialInertia.fromPointMass(1.0, .{});
    const motor = multibody.inertia.SpatialInertia.fromPointMass(1.0, .{ .y = 1.0 });
    const root_q = [_]f64{ 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0 };
    const root_u = [_]f64{ 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
    const tilt_q = [_]f64{0.0};
    const tilt_u = [_]f64{0.0};

    const frames = [_]model.MultibodyFrameSpec{
        .{ .name = "world" },
        .{ .name = "chassis", .inertia = chassis },
        .{ .name = "payload", .inertia = payload },
        .{ .name = "motor", .inertia = motor },
    };
    const joints = [_]model.MultibodyJointSpec{
        .{
            .name = "root",
            .kind = .free,
            .mode = .free,
            .parent = "world",
            .child = "chassis",
            .initial_q = &root_q,
            .initial_u = &root_u,
        },
        .{
            .name = "weld",
            .kind = .fixed,
            .mode = .fixed,
            .parent = "chassis",
            .child = "payload",
            .parent_from_child = .{ .translation = .{ .y = 0.5 } },
        },
        .{
            .name = "tilt",
            .kind = .revolute,
            .mode = .torque_driven,
            .parent = "chassis",
            .child = "motor",
            .axis_child = .{ .z = 1.0 },
            .initial_q = &tilt_q,
            .initial_u = &tilt_u,
            .command_from = "tau",
        },
    };
    const externals = [_]model.ExternalSpec{.{
        .name = "tau",
        .dim = base.dim.moment,
    }};

    const Built = struct { plan: *const Plan, ws: *Workspace };

    fn build(
        plan_storage: storage.Buffer,
        ws_storage: storage.Buffer,
        diag: *model.Diagnostic,
    ) !Built {
        const spec: model.Spec = .{
            .components = &.{},
            .externals = &externals,
            .multibody = .{
                .frames = &frames,
                .joints = &joints,
            },
        };
        const plan = try model.compileInto(plan_storage, &spec, diag);
        return .{ .plan = plan, .ws = Workspace.into(plan, ws_storage) };
    }
};

test "rk4 integrates the tilting-motor milestone through the plan" {
    var plan_storage: [test_plan_bytes]u8 align(storage.alignment) = undefined;
    var ws_storage: [test_mb_ws_bytes]u8 align(storage.alignment) = undefined;
    var diag: model.Diagnostic = .{};
    const built = try mb_milestone.build(&plan_storage, &ws_storage, &diag);
    const plan = built.plan;

    var x: [mb_milestone.n_states]f64 = undefined;
    plan.copyInitialState(&x);
    const ext = [_]f64{1.0};
    for (0..100) |_| {
        try std.testing.expectEqual(
            Validity.valid,
            try rk4Step(plan, &x, &ext, 1.0e-3, built.ws),
        );
    }
    for (x) |value| try std.testing.expect(std.math.isFinite(value));

    // Internal motor torque accelerates the motor relative to the chassis and pushes the free
    // chassis the other way; both are visible in the flat multibody state.
    try std.testing.expect(x[7] > 0.0);
    try std.testing.expect(x[14] > 0.0);
    try std.testing.expect(x[0] > 0.0);

    const attitude = base.Quat{
        .w = x[3],
        .x = x[4],
        .y = x[5],
        .z = x[6],
    };
    const norm = @sqrt(
        attitude.w * attitude.w + attitude.x * attitude.x +
            attitude.y * attitude.y + attitude.z * attitude.z,
    );
    try std.testing.expectApproxEqAbs(1.0, norm, 1.0e-9);
}
