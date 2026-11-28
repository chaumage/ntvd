//! Dense open-tree forward dynamics of the compiled multibody tree.
//!
//! The solver uses the inverse dynamics and mass matrix from `dynamics.zig`, then solves
//! `M(q) * u_dot + C(q, u) = tau_applied` for the free and torque-driven DOFs. Prescribed DOFs
//! are supplied by the caller and their required joint reactions are reported. Singular mass
//! systems are reported; they are never regularized.

const std = @import("std");
const assert = std.debug.assert;
const base = @import("base");
const linalg = base.linalg;
const dynamics_mod = @import("dynamics.zig");
const kinematics_mod = @import("kinematics.zig");
const topology_mod = @import("topology.zig");

const Topology = topology_mod.Topology;
const Kinematics = kinematics_mod.Kinematics;
const DriveMode = topology_mod.DriveMode;
const limits = topology_mod.limits;

/// Outcome of the dense acceleration solve.
pub const ForwardDynamicsResult = struct {
    /// True when the reduced mass matrix is numerically singular.
    singular: bool,
    /// `min|pivot| / max|pivot|` from the dense solve.
    pivot_ratio: f64,
};

fn assertLength(values: []const f64, count: usize) void {
    assert(values.len >= count);
    for (values[0..count]) |value| assert(std.math.isFinite(value));
}

fn zeroRange(values: []f64, count: usize) void {
    for (values[0..count]) |*value| value.* = 0.0;
}

const DofSets = struct {
    solved: [limits.max_u]usize = undefined,
    n_solved: usize = 0,
    prescribed: [limits.max_u]usize = undefined,
    n_prescribed: usize = 0,
};

fn classifyDofs(topology: *const Topology) DofSets {
    var result: DofSets = .{};
    for (topology.joints[0..topology.n_joints]) |joint| {
        for (0..joint.u_count) |local| {
            const dof: usize = joint.u_offset + local;
            switch (joint.mode) {
                .free, .torque_driven => {
                    result.solved[result.n_solved] = dof;
                    result.n_solved += 1;
                },
                .prescribed => {
                    result.prescribed[result.n_prescribed] = dof;
                    result.n_prescribed += 1;
                },
                .fixed, .locked => unreachable,
            }
        }
    }
    return result;
}

fn appliedForces(
    topology: *const Topology,
    kinematics: *const Kinematics,
    tau_command: []const f64,
    wrenches: []const dynamics_mod.FrameWrench,
    out: []f64,
) bool {
    zeroRange(out, topology.n_u);
    for (wrenches) |item| if (!item.wrench.isFinite()) return false;
    dynamics_mod.projectFrameWrenches(topology, kinematics, wrenches, out);
    for (out[0..topology.n_u]) |v| if (!std.math.isFinite(v)) return false;
    for (topology.joints[0..topology.n_joints]) |joint| {
        if (joint.mode != .torque_driven) continue;
        for (0..joint.u_count) |local| {
            const dof: usize = joint.u_offset + local;
            const v = tau_command[dof];
            if (!std.math.isFinite(v)) return false;
            out[dof] += v;
        }
    }
    for (out[0..topology.n_u]) |v| if (!std.math.isFinite(v)) return false;
    return true;
}

/// Solve for generalized accelerations.
///
/// `tau_command`, `prescribed_udot`, `u_dot` and `reactions` are indexed by the flat `u` layout
/// and must have length at least `topology.n_u`. Only torque-driven rows of `tau_command` and
/// prescribed rows of `prescribed_udot` are read. Reactions are written only on prescribed rows;
/// all other rows are zeroed. A singular solve zeroes both outputs.
pub fn forwardDynamics(
    topology: *const Topology,
    kinematics: *const Kinematics,
    tau_command: []const f64,
    prescribed_udot: []const f64,
    wrenches: []const dynamics_mod.FrameWrench,
    u_dot: []f64,
    reactions: []f64,
) ForwardDynamicsResult {
    assertLength(tau_command, topology.n_u);
    assertLength(prescribed_udot, topology.n_u);
    assert(u_dot.len >= topology.n_u);
    assert(reactions.len >= topology.n_u);
    zeroRange(u_dot, topology.n_u);
    zeroRange(reactions, topology.n_u);

    if (topology.n_u == 0) return .{ .singular = false, .pivot_ratio = 1.0 };

    var mass: dynamics_mod.MassMatrix = .{};
    var bias: [limits.max_u]f64 = @splat(0.0);
    var applied: [limits.max_u]f64 = @splat(0.0);
    dynamics_mod.massMatrix(topology, kinematics, &mass);
    dynamics_mod.bias(topology, kinematics, &bias);
    if (!appliedForces(topology, kinematics, tau_command, wrenches, &applied)) {
        return .{ .singular = true, .pivot_ratio = 0.0 };
    }

    const sets = classifyDofs(topology);
    var pivot_ratio: f64 = 1.0;

    if (sets.n_solved > 0) {
        var reduced: linalg.Mat = @splat(@splat(0.0));
        var rhs: linalg.Vec = @splat(0.0);
        for (sets.solved[0..sets.n_solved], 0..) |row, reduced_row| {
            rhs[reduced_row] = applied[row] - bias[row];
            for (sets.prescribed[0..sets.n_prescribed]) |prescribed| {
                rhs[reduced_row] -= mass.data[row][prescribed] * prescribed_udot[prescribed];
            }
            for (sets.solved[0..sets.n_solved], 0..) |col, reduced_col| {
                reduced[reduced_row][reduced_col] = mass.data[row][col];
            }
        }

        for (0..sets.n_solved) |i| {
            if (!std.math.isFinite(rhs[i])) {
                return .{ .singular = true, .pivot_ratio = 0.0 };
            }
            for (0..sets.n_solved) |j| {
                if (!std.math.isFinite(reduced[i][j])) {
                    return .{ .singular = true, .pivot_ratio = 0.0 };
                }
            }
        }
        const solved = linalg.solve(@intCast(sets.n_solved), &reduced, &rhs);
        if (solved.singular) {
            return .{ .singular = true, .pivot_ratio = solved.pivot_ratio };
        }
        pivot_ratio = solved.pivot_ratio;
        for (sets.solved[0..sets.n_solved], 0..) |dof, reduced_row| {
            u_dot[dof] = rhs[reduced_row];
        }
    }

    for (sets.prescribed[0..sets.n_prescribed]) |dof| {
        u_dot[dof] = prescribed_udot[dof];
    }

    for (sets.prescribed[0..sets.n_prescribed]) |dof| {
        var required = bias[dof] - applied[dof];
        for (sets.solved[0..sets.n_solved]) |solved_dof| {
            required += mass.data[dof][solved_dof] * u_dot[solved_dof];
        }
        for (sets.prescribed[0..sets.n_prescribed]) |prescribed_dof| {
            required += mass.data[dof][prescribed_dof] * prescribed_udot[prescribed_dof];
        }
        reactions[dof] = required;
    }

    return .{ .singular = false, .pivot_ratio = pivot_ratio };
}

// ---------------------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------------------

const tolerance = 1.0e-9;
const FrameWrench = dynamics_mod.FrameWrench;
const FrameInput = topology_mod.FrameInput;
const JointInput = topology_mod.JointInput;
const SpatialInertia = @import("inertia.zig").SpatialInertia;
const kinematics_evaluate = kinematics_mod.evaluate;

fn expectValue(expected: f64, actual: f64) !void {
    try std.testing.expectApproxEqAbs(expected, actual, tolerance);
}

fn expectVec(expected: base.Vec3, actual: base.Vec3) !void {
    try expectValue(expected.x, actual.x);
    try expectValue(expected.y, actual.y);
    try expectValue(expected.z, actual.z);
}

fn solid(mass: f64) SpatialInertia {
    return SpatialInertia.fromRigidBody(mass, .{}, .{
        .{ mass, 0.0, 0.0 },
        .{ 0.0, mass, 0.0 },
        .{ 0.0, 0.0, mass },
    });
}

fn pointAt(mass: f64, x: f64, y: f64, z: f64) SpatialInertia {
    return SpatialInertia.fromPointMass(mass, .{ .x = x, .y = y, .z = z });
}

fn translation(x: f64, y: f64, z: f64) @import("spatial.zig").Transform {
    return .{ .translation = .{ .x = x, .y = y, .z = z } };
}

fn freeRoot() JointInput {
    return .{ .name = "root", .kind = .free, .mode = .free, .parent = 0, .child = 1 };
}

fn makeTopology(frames: []const FrameInput, joints: []const JointInput) Topology {
    return topology_mod.build(.{ .frames = frames, .joints = joints });
}

fn freeTopology(inertia: SpatialInertia) Topology {
    return makeTopology(
        &.{ .{ .name = "world" }, .{ .name = "body", .inertia = inertia } },
        &.{freeRoot()},
    );
}

fn freeRootTopology() Topology {
    return freeTopology(solid(1.0));
}

fn hingeTopology(mode: DriveMode) Topology {
    return makeTopology(&.{
        .{ .name = "world" },
        .{ .name = "pendulum", .inertia = pointAt(2.0, 0.0, 1.0, 0.0) },
    }, &.{.{
        .name = "hinge",
        .kind = .revolute,
        .mode = mode,
        .parent = 0,
        .child = 1,
        .axis_child = .{ .z = 1.0 },
    }});
}

fn mixedTopology() Topology {
    return makeTopology(&.{
        .{ .name = "world" },
        .{ .name = "chassis", .inertia = solid(2.0) },
        .{ .name = "arm", .inertia = pointAt(1.0, 0.0, 0.5, 0.0) },
        .{ .name = "slider", .inertia = pointAt(1.0, 1.0, 0.0, 0.0) },
    }, &.{
        freeRoot(),
        .{
            .name = "hinge",
            .kind = .revolute,
            .mode = .torque_driven,
            .parent = 1,
            .child = 2,
            .axis_child = .{ .z = 1.0 },
        },
        .{
            .name = "slide",
            .kind = .prismatic,
            .mode = .prescribed,
            .parent = 2,
            .child = 3,
            .axis_child = .{ .x = 1.0 },
        },
    });
}

fn motorTopology() Topology {
    return makeTopology(&.{
        .{ .name = "world" },
        .{ .name = "chassis", .inertia = solid(3.0) },
        .{ .name = "motor", .inertia = pointAt(1.0, 1.0, 0.0, 0.0) },
    }, &.{
        freeRoot(),
        .{
            .name = "tilt",
            .kind = .revolute,
            .mode = .prescribed,
            .parent = 1,
            .child = 2,
            .axis_child = .{ .z = 1.0 },
        },
    });
}

fn state(position: base.Vec3, attitude: base.Quat) [limits.max_q]f64 {
    var q: [limits.max_q]f64 = @splat(0.0);
    q[0] = position.x;
    q[1] = position.y;
    q[2] = position.z;
    q[3] = attitude.w;
    q[4] = attitude.x;
    q[5] = attitude.y;
    q[6] = attitude.z;
    return q;
}

fn vector(values: []const f64) [limits.max_u]f64 {
    var result: [limits.max_u]f64 = @splat(0.0);
    for (values, 0..) |value, i| result[i] = value;
    return result;
}

fn evaluate(topology: *const Topology, q: []const f64, u: []const f64) Kinematics {
    var result: Kinematics = undefined;
    kinematics_evaluate(topology, q, u, &result);
    return result;
}

fn solve(
    topology: *const Topology,
    kinematics: *const Kinematics,
    command: []const f64,
    prescribed: []const f64,
    wrenches: []const FrameWrench,
    u_dot: []f64,
    reactions: []f64,
) ForwardDynamicsResult {
    return forwardDynamics(topology, kinematics, command, prescribed, wrenches, u_dot, reactions);
}

test "free body at rest stays at rest" {
    const topology = freeTopology(solid(2.0));
    const q = state(.{}, .{});
    const u = vector(&.{});
    const kinematics = evaluate(&topology, &q, &u);
    const command = vector(&.{});
    const prescribed = vector(&.{});
    var u_dot: [limits.max_u]f64 = @splat(0.0);
    var reactions: [limits.max_u]f64 = @splat(0.0);

    const result = solve(&topology, &kinematics, &command, &prescribed, &.{}, &u_dot, &reactions);
    try std.testing.expect(!result.singular);
    for (0..topology.n_u) |i| {
        try expectValue(0.0, u_dot[i]);
        try expectValue(0.0, reactions[i]);
    }
}

test "constant force gives a = F / m" {
    const topology = freeTopology(solid(2.0));
    const q = state(.{}, .{});
    const u = vector(&.{});
    const kinematics = evaluate(&topology, &q, &u);
    const command = vector(&.{});
    const prescribed = vector(&.{});
    const wrenches = [_]FrameWrench{.{ .frame = 1, .wrench = .{
        .force = .{ .x = 6.0 },
    } }};
    var u_dot: [limits.max_u]f64 = @splat(0.0);
    var reactions: [limits.max_u]f64 = @splat(0.0);

    const result = solve(
        &topology,
        &kinematics,
        &command,
        &prescribed,
        &wrenches,
        &u_dot,
        &reactions,
    );
    try std.testing.expect(!result.singular);
    try expectValue(3.0, u_dot[0]);
    for (1..6) |i| try expectValue(0.0, u_dot[i]);
}

test "off-center force gives linear and angular acceleration" {
    const topology = makeTopology(&.{
        .{ .name = "world" },
        .{ .name = "chassis", .inertia = solid(2.0) },
        .{ .name = "sensor" },
    }, &.{
        freeRoot(),
        .{
            .name = "mount",
            .kind = .fixed,
            .mode = .fixed,
            .parent = 1,
            .child = 2,
            .parent_from_child = translation(0.0, 1.0, 0.0),
        },
    });
    const q = state(.{}, .{});
    const u = vector(&.{});
    const kinematics = evaluate(&topology, &q, &u);
    const command = vector(&.{});
    const prescribed = vector(&.{});
    const wrenches = [_]FrameWrench{.{
        .frame = 2,
        .wrench = .{ .force = .{ .x = 2.0 } },
    }};
    var u_dot: [limits.max_u]f64 = @splat(0.0);
    var reactions: [limits.max_u]f64 = @splat(0.0);
    var residual: [limits.max_u]f64 = @splat(0.0);

    const result = solve(
        &topology,
        &kinematics,
        &command,
        &prescribed,
        &wrenches,
        &u_dot,
        &reactions,
    );
    try std.testing.expect(!result.singular);
    try expectValue(1.0, u_dot[0]);
    try expectValue(-1.0, u_dot[5]);
    dynamics_mod.inverseDynamics(&topology, &kinematics, &u_dot, &wrenches, &residual);
    for (0..topology.n_u) |i| try expectValue(0.0, residual[i]);
}

test "torque-driven revolute pendulum accelerates from applied torque" {
    const topology = hingeTopology(.torque_driven);
    const q = state(.{}, .{});
    const u = vector(&.{});
    const kinematics = evaluate(&topology, &q, &u);
    const command = vector(&.{4.0});
    const prescribed = vector(&.{});
    var u_dot: [limits.max_u]f64 = @splat(0.0);
    var reactions: [limits.max_u]f64 = @splat(0.0);

    const result = solve(&topology, &kinematics, &command, &prescribed, &.{}, &u_dot, &reactions);
    try std.testing.expect(!result.singular);
    try expectValue(2.0, u_dot[0]);
    try expectValue(0.0, reactions[0]);
}

test "free joint ignores torque command" {
    const topology = hingeTopology(.free);
    const q = state(.{}, .{});
    const u = vector(&.{});
    const kinematics = evaluate(&topology, &q, &u);
    const command = vector(&.{4.0});
    const prescribed = vector(&.{});
    var u_dot: [limits.max_u]f64 = @splat(0.0);
    var reactions: [limits.max_u]f64 = @splat(0.0);

    const result = solve(&topology, &kinematics, &command, &prescribed, &.{}, &u_dot, &reactions);
    try std.testing.expect(!result.singular);
    try expectValue(0.0, u_dot[0]);
}

test "gravity is an ordinary external wrench" {
    const topology = freeTopology(solid(2.0));
    const q = state(.{}, .{});
    const u = vector(&.{});
    const kinematics = evaluate(&topology, &q, &u);
    const command = vector(&.{});
    const prescribed = vector(&.{});
    const g = 9.81;
    const wrenches = [_]FrameWrench{.{ .frame = 1, .wrench = .{
        .force = .{ .y = -2.0 * g },
    } }};
    var u_dot: [limits.max_u]f64 = @splat(0.0);
    var reactions: [limits.max_u]f64 = @splat(0.0);

    const result = solve(
        &topology,
        &kinematics,
        &command,
        &prescribed,
        &wrenches,
        &u_dot,
        &reactions,
    );
    try std.testing.expect(!result.singular);
    try expectValue(-g, u_dot[1]);
}

test "all-prescribed revolute joint reports reaction torque" {
    const topology = hingeTopology(.prescribed);
    var q = state(.{}, .{});
    q[0] = 0.4;
    const u = vector(&.{3.0});
    const kinematics = evaluate(&topology, &q, &u);
    const command = vector(&.{999.0});
    const prescribed = vector(&.{3.0});
    var u_dot: [limits.max_u]f64 = @splat(0.0);
    var reactions: [limits.max_u]f64 = @splat(0.0);

    const result = solve(&topology, &kinematics, &command, &prescribed, &.{}, &u_dot, &reactions);
    try std.testing.expect(!result.singular);
    try expectValue(3.0, u_dot[0]);
    try expectValue(6.0, reactions[0]);
}

test "prescribed motor rate produces centripetal reaction" {
    const topology = motorTopology();
    const q = state(.{}, .{});
    const u = vector(&.{ 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 4.0 });
    const kinematics = evaluate(&topology, &q, &u);
    const command = vector(&.{});
    const prescribed = vector(&.{});
    var u_dot: [limits.max_u]f64 = @splat(0.0);
    var reactions: [limits.max_u]f64 = @splat(0.0);

    const result = solve(&topology, &kinematics, &command, &prescribed, &.{}, &u_dot, &reactions);
    try std.testing.expect(!result.singular);
    try expectValue(4.0, u_dot[0]);
    try expectValue(0.0, u_dot[6]);
    try expectValue(0.0, reactions[6]);
}

test "mixed free, torque-driven and prescribed drive modes agree with inverse dynamics" {
    const topology = mixedTopology();
    var q = state(.{}, .{});
    q[7] = 0.3;
    q[8] = 0.7;
    const u = vector(&.{ 0.3, -0.2, 0.5, 0.1, -0.4, 0.6, 0.7, -0.8 });
    const kinematics = evaluate(&topology, &q, &u);
    var command = vector(&.{});
    command[6] = 1.25;
    var prescribed = vector(&.{});
    prescribed[7] = -0.6;
    const wrenches = [_]FrameWrench{.{ .frame = 3, .wrench = .{
        .force = .{ .x = 0.5, .y = -0.2, .z = 0.3 },
        .moment = .{ .x = 0.1, .y = 0.2, .z = -0.1 },
    } }};
    var u_dot: [limits.max_u]f64 = @splat(0.0);
    var reactions: [limits.max_u]f64 = @splat(0.0);
    var residual: [limits.max_u]f64 = @splat(0.0);

    const result = solve(
        &topology,
        &kinematics,
        &command,
        &prescribed,
        &wrenches,
        &u_dot,
        &reactions,
    );
    try std.testing.expect(!result.singular);
    try std.testing.expect(result.pivot_ratio > 0.0);
    try std.testing.expect(std.math.isFinite(result.pivot_ratio));
    try expectValue(-0.6, u_dot[7]);

    dynamics_mod.inverseDynamics(&topology, &kinematics, &u_dot, &wrenches, &residual);
    for (0..7) |i| try expectValue(command[i], residual[i]);
    try expectValue(reactions[7], residual[7]);
    for (0..topology.n_u) |i| {
        if (i != 7) try expectValue(0.0, reactions[i]);
    }
}

test "non-finite reduced system reports singular without asserting" {
    const topology = freeRootTopology();
    const q = state(.{ .z = 1.0 }, .{});
    const u = vector(&.{});
    const kinematics = evaluate(&topology, &q, &u);
    const command = vector(&.{});
    const prescribed = vector(&.{});
    const wrenches = [_]FrameWrench{.{ .frame = 1, .wrench = .{
        .force = .{ .x = std.math.nan(f64), .y = 0.0, .z = 0.0 },
        .moment = .{ .x = 0.0, .y = 0.0, .z = 0.0 },
    } }};
    var u_dot: [limits.max_u]f64 = @splat(1.0);
    var reactions: [limits.max_u]f64 = @splat(1.0);

    const result = solve(
        &topology,
        &kinematics,
        &command,
        &prescribed,
        &wrenches,
        &u_dot,
        &reactions,
    );
    try std.testing.expect(result.singular);
    try std.testing.expectEqual(@as(f64, 0.0), result.pivot_ratio);
    for (u_dot[0..topology.n_u]) |v| try std.testing.expectEqual(@as(f64, 0.0), v);
    for (reactions[0..topology.n_u]) |v| try std.testing.expectEqual(@as(f64, 0.0), v);
}
