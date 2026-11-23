//! Articulated-body forward dynamics of the compiled multibody tree.
//!
//! ABA solves the same acceleration problem as the dense solver in O(n_bodies) for a tree.
//! It supports free and torque-driven joints; prescribed joints stay on the dense path because
//! their reaction partition is already handled there. No gravity field is built in: gravity is an
//! ordinary caller-supplied frame wrench. Singular articulated blocks are reported, never
//! regularized.

const std = @import("std");
const assert = std.debug.assert;
const base = @import("base");
const linalg = base.linalg;
const spatial = @import("spatial.zig");
const dynamics_mod = @import("dynamics.zig");
const kinematics_mod = @import("kinematics.zig");
const topology_mod = @import("topology.zig");

const Mat6 = spatial.Mat6;
const Motion6 = spatial.Motion6;
const Wrench6 = spatial.Wrench6;
const Transform = spatial.Transform;
const SpatialInertia = @import("inertia.zig").SpatialInertia;
const Topology = topology_mod.Topology;
const Kinematics = kinematics_mod.Kinematics;
const Subspace = kinematics_mod.Subspace;
const limits = topology_mod.limits;

/// Outcome of the articulated-body acceleration solve.
pub const AbaResult = struct {
    /// True when a joint articulation matrix is numerically singular.
    singular: bool,
    /// Worst `min|pivot| / max|pivot|` from the small dense joint-space solves.
    pivot_ratio: f64,
};

fn assertLength(values: []const f64, count: usize) void {
    assert(values.len >= count);
    for (values[0..count]) |value| assert(std.math.isFinite(value));
}

fn zeroRange(values: []f64, count: usize) void {
    for (values[0..count]) |*value| value.* = 0.0;
}

fn mat6Zero() Mat6 {
    return @splat(@splat(0.0));
}

fn mat6Add(a: Mat6, b: Mat6) Mat6 {
    var out: Mat6 = undefined;
    for (0..6) |i| {
        for (0..6) |j| out[i][j] = a[i][j] + b[i][j];
    }
    return out;
}

fn mat6Sub(a: Mat6, b: Mat6) Mat6 {
    var out: Mat6 = undefined;
    for (0..6) |i| {
        for (0..6) |j| out[i][j] = a[i][j] - b[i][j];
    }
    return out;
}

fn zeroWrenches() [limits.max_bodies]Wrench6 {
    var result: [limits.max_bodies]Wrench6 = undefined;
    for (&result) |*slot| slot.* = .zero;
    return result;
}

fn motionArray(motion: Motion6) [6]f64 {
    return .{
        motion.linear.x,
        motion.linear.y,
        motion.linear.z,
        motion.angular.x,
        motion.angular.y,
        motion.angular.z,
    };
}

fn motionFromArray(values: [6]f64) Motion6 {
    return .{
        .linear = .{ .x = values[0], .y = values[1], .z = values[2] },
        .angular = .{ .x = values[3], .y = values[4], .z = values[5] },
    };
}

fn wrenchArray(wrench: Wrench6) [6]f64 {
    return .{
        wrench.force.x,
        wrench.force.y,
        wrench.force.z,
        wrench.moment.x,
        wrench.moment.y,
        wrench.moment.z,
    };
}

fn wrenchFromArray(values: [6]f64) Wrench6 {
    return .{
        .force = .{ .x = values[0], .y = values[1], .z = values[2] },
        .moment = .{ .x = values[3], .y = values[4], .z = values[5] },
    };
}

fn inertiaWrench(inertia: SpatialInertia, motion: Motion6) Wrench6 {
    return wrenchFromArray(spatial.mat6MulVec(inertia.matrix(), motionArray(motion)));
}

/// Shift a child inertia operator to the parent frame: `X^T I_child X` in this code's dual
/// transform convention. Each parent motion basis vector is transformed into the child frame,
/// multiplied by the child operator, then its wrench is transformed back to the parent.
fn shiftInertia(ia: Mat6, parent_from_child: Transform) Mat6 {
    const child_from_parent = parent_from_child.inverse();
    var out = mat6Zero();
    for (0..6) |column| {
        var basis: [6]f64 = @splat(0.0);
        basis[column] = 1.0;
        const child_motion = child_from_parent.transformMotion(motionFromArray(basis));
        const child_wrench = wrenchFromArray(spatial.mat6MulVec(ia, motionArray(child_motion)));
        const at_parent = wrenchArray(parent_from_child.transformWrench(child_wrench));
        for (0..6) |row| out[row][column] = at_parent[row];
    }
    return out;
}

fn jointColumns(ia: Mat6, subspace: Subspace) [6][6]f64 {
    var out: [6][6]f64 = @splat(@splat(0.0));
    for (0..subspace.n_cols) |column| {
        const column_values = motionArray(subspace.column(column));
        const wrench = spatial.mat6MulVec(ia, column_values);
        for (0..6) |row| out[row][column] = wrench[row];
    }
    return out;
}

fn articulationMatrix(subspace: Subspace, columns: [6][6]f64) [6][6]f64 {
    var out: [6][6]f64 = @splat(@splat(0.0));
    for (0..subspace.n_cols) |row| {
        for (0..subspace.n_cols) |column| {
            var sum: f64 = 0.0;
            for (0..6) |i| sum += subspace.data[i][row] * columns[i][column];
            out[row][column] = sum;
        }
    }
    return out;
}

fn inverseSmall(matrix: [6][6]f64, n: usize, pivot_ratio: *f64) ?[6][6]f64 {
    var inverse: [6][6]f64 = @splat(@splat(0.0));
    var worst = std.math.inf(f64);
    for (0..n) |column| {
        var a: linalg.Mat = @splat(@splat(0.0));
        for (0..n) |row| {
            for (0..n) |inner| a[row][inner] = matrix[row][inner];
        }
        var b: linalg.Vec = @splat(0.0);
        b[column] = 1.0;
        const solved = linalg.solve(@intCast(n), &a, &b);
        if (solved.singular) {
            pivot_ratio.* = if (solved.pivot_ratio >= 1.0) 0.0 else solved.pivot_ratio;
            return null;
        }
        worst = @min(worst, solved.pivot_ratio);
        for (0..n) |row| inverse[row][column] = b[row];
    }
    pivot_ratio.* = worst;
    return inverse;
}

fn outerProduct(columns: [6][6]f64, inverse: [6][6]f64, n: usize) Mat6 {
    var out = mat6Zero();
    for (0..6) |row| {
        for (0..6) |column| {
            var sum: f64 = 0.0;
            for (0..n) |a| {
                var inner: f64 = 0.0;
                for (0..n) |b| inner += inverse[a][b] * columns[column][b];
                sum += columns[row][a] * inner;
            }
            out[row][column] = sum;
        }
    }
    return out;
}

fn multiplyColumns(columns: [6][6]f64, inverse: [6][6]f64, values: [6]f64, n: usize) [6]f64 {
    var out: [6]f64 = @splat(0.0);
    for (0..6) |row| {
        var sum: f64 = 0.0;
        for (0..n) |a| {
            var coefficient: f64 = 0.0;
            for (0..n) |b| coefficient += inverse[a][b] * values[b];
            sum += columns[row][a] * coefficient;
        }
        out[row] = sum;
    }
    return out;
}

fn multiplyInverse(inverse: [6][6]f64, values: [6]f64, n: usize) [6]f64 {
    var out: [6]f64 = @splat(0.0);
    for (0..n) |row| {
        for (0..n) |column| out[row] += inverse[row][column] * values[column];
    }
    return out;
}

fn columnsTimesMotion(columns: [6][6]f64, n: usize, motion: Motion6) [6]f64 {
    const values = motionArray(motion);
    var out: [6]f64 = @splat(0.0);
    for (0..n) |column| {
        for (0..6) |row| out[column] += columns[row][column] * values[row];
    }
    return out;
}

fn jointCommand(joint: topology_mod.Joint, tau_command: []const f64) [6]f64 {
    assert(joint.mode == .free or joint.mode == .torque_driven);
    var out: [6]f64 = @splat(0.0);
    if (joint.mode == .torque_driven) {
        for (0..joint.u_count) |i| out[i] = tau_command[joint.u_offset + i];
    }
    return out;
}

/// Solve generalized accelerations with the articulated-body algorithm.
///
/// Precondition: the topology has no prescribed joints. Free joints receive zero command;
/// torque-driven joints use `tau_command`. On a singular articulation, `u_dot[0..n_u]` is zeroed.
pub fn forwardDynamicsAba(
    topology: *const Topology,
    kinematics: *const Kinematics,
    tau_command: []const f64,
    wrenches: []const dynamics_mod.FrameWrench,
    u_dot: []f64,
) AbaResult {
    assertLength(tau_command, topology.n_u);
    assert(u_dot.len >= topology.n_u);
    zeroRange(u_dot, topology.n_u);

    for (topology.joints[0..topology.n_joints]) |joint| {
        assert(joint.mode == .free or joint.mode == .torque_driven);
    }

    if (topology.n_u == 0) return .{ .singular = false, .pivot_ratio = 1.0 };

    var articulated: [limits.max_bodies]Mat6 = undefined;
    articulated[0] = mat6Zero();
    for (1..topology.n_bodies) |i| articulated[i] = topology.bodies[i].inertia.?.matrix();

    var external = zeroWrenches();
    dynamics_mod.accumulateBodyWrenches(topology, wrenches, &external);

    var pA = zeroWrenches();
    var coriolis: [limits.max_bodies]Motion6 = undefined;
    coriolis[0] = .zero;
    for (1..topology.n_bodies) |i| {
        const body = topology.bodies[i];
        const joint_index = body.parent_joint.?;
        const velocity = kinematics.body_velocity[i];
        pA[i] = spatial.crossWrench(velocity, inertiaWrench(body.inertia.?, velocity))
            .sub(external[i]);
        coriolis[i] = spatial.crossMotion(velocity, kinematics.joint_motion[joint_index]);
    }

    var joint_columns: [limits.max_bodies][6][6]f64 = undefined;
    var joint_inverse: [limits.max_bodies][6][6]f64 = undefined;
    var joint_force: [limits.max_bodies][6]f64 = undefined;
    var pivot_ratio = std.math.inf(f64);

    var i = topology.n_bodies;
    while (i > 1) {
        i -= 1;
        const body = topology.bodies[i];
        const joint_index = body.parent_joint.?;
        const joint = topology.joints[joint_index];
        const subspace = kinematics_mod.motionSubspace(joint);
        const n = subspace.n_cols;

        joint_columns[i] = jointColumns(articulated[i], subspace);
        const d = articulationMatrix(subspace, joint_columns[i]);
        var block_ratio: f64 = 1.0;
        const inverse = inverseSmall(d, n, &block_ratio) orelse {
            return .{ .singular = true, .pivot_ratio = block_ratio };
        };
        pivot_ratio = @min(pivot_ratio, block_ratio);
        joint_inverse[i] = inverse;

        var projected: [6]f64 = @splat(0.0);
        subspace.generalizedForce(pA[i], &projected);
        const command = jointCommand(joint, tau_command);
        for (0..n) |column| joint_force[i][column] = command[column] - projected[column];

        const schur = mat6Sub(articulated[i], outerProduct(joint_columns[i], inverse, n));
        const inertia_bias = wrenchFromArray(spatial.mat6MulVec(schur, motionArray(coriolis[i])));
        const force_bias = wrenchFromArray(
            multiplyColumns(joint_columns[i], inverse, joint_force[i], n),
        );
        const pa = pA[i].add(inertia_bias).add(force_bias);

        const parent = body.parent_body.?;
        if (parent != 0) {
            const transform = kinematics.joint_transform[joint_index];
            articulated[parent] = mat6Add(articulated[parent], shiftInertia(schur, transform));
            pA[parent] = pA[parent].add(transform.transformWrench(pa));
        }
    }

    var acceleration: [limits.max_bodies]Motion6 = undefined;
    acceleration[0] = .zero;
    for (1..topology.n_bodies) |body_index| {
        const body = topology.bodies[body_index];
        const joint_index = body.parent_joint.?;
        const joint = topology.joints[joint_index];
        const subspace = kinematics_mod.motionSubspace(joint);
        const parent = body.parent_body.?;
        const transform = kinematics.joint_transform[joint_index];

        const a_prime = transform.inverse()
            .transformMotion(acceleration[parent])
            .add(coriolis[body_index]);
        const projected = columnsTimesMotion(joint_columns[body_index], subspace.n_cols, a_prime);
        var rhs: [6]f64 = @splat(0.0);
        for (0..subspace.n_cols) |column| {
            rhs[column] = joint_force[body_index][column] - projected[column];
        }
        const qdd = multiplyInverse(joint_inverse[body_index], rhs, subspace.n_cols);
        for (0..subspace.n_cols) |column| u_dot[joint.u_offset + column] = qdd[column];
        acceleration[body_index] = a_prime.add(subspace.motion(qdd[0..subspace.n_cols]));
    }

    return .{ .singular = false, .pivot_ratio = pivot_ratio };
}

// ---------------------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------------------

const FrameWrench = dynamics_mod.FrameWrench;
const FrameInput = topology_mod.FrameInput;
const JointInput = topology_mod.JointInput;
const DriveMode = topology_mod.DriveMode;
const kinematics_evaluate = kinematics_mod.evaluate;
const forwardDynamicsDense = @import("forward_dynamics.zig").forwardDynamics;

fn expectValueWithTolerance(expected: f64, actual: f64, tolerance: f64) !void {
    try std.testing.expectApproxEqAbs(expected, actual, tolerance);
}

fn expectValue(expected: f64, actual: f64) !void {
    try expectValueWithTolerance(expected, actual, 1.0e-9);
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

fn translation(x: f64, y: f64, z: f64) Transform {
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

fn offCenterTopology() Topology {
    return makeTopology(&.{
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
}

fn branchedTopology() Topology {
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
            .mode = .torque_driven,
            .parent = 1,
            .child = 3,
            .axis_child = .{ .x = 1.0 },
        },
    });
}

fn sphericalTopology() Topology {
    return makeTopology(&.{
        .{ .name = "world" },
        .{ .name = "body", .inertia = solid(1.5) },
    }, &.{.{
        .name = "ball",
        .kind = .spherical,
        .mode = .torque_driven,
        .parent = 0,
        .child = 1,
    }});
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

fn quaternionState(attitude: base.Quat) [limits.max_q]f64 {
    var q: [limits.max_q]f64 = @splat(0.0);
    q[0] = attitude.w;
    q[1] = attitude.x;
    q[2] = attitude.y;
    q[3] = attitude.z;
    return q;
}

fn vector(values: []const f64) [limits.max_u]f64 {
    var result: [limits.max_u]f64 = @splat(0.0);
    for (values, 0..) |value, index| result[index] = value;
    return result;
}

fn evaluate(topology: *const Topology, q: []const f64, u: []const f64) Kinematics {
    var result: Kinematics = undefined;
    kinematics_evaluate(topology, q, u, &result);
    return result;
}

fn solveAba(
    topology: *const Topology,
    kinematics: *const Kinematics,
    command: []const f64,
    wrenches: []const FrameWrench,
    u_dot: []f64,
) AbaResult {
    return forwardDynamicsAba(topology, kinematics, command, wrenches, u_dot);
}

fn solveDense(
    topology: *const Topology,
    kinematics: *const Kinematics,
    command: []const f64,
    wrenches: []const FrameWrench,
    u_dot: []f64,
) void {
    const prescribed: [limits.max_u]f64 = @splat(0.0);
    _ = forwardDynamicsDense(topology, kinematics, command, &prescribed, wrenches, u_dot, u_dot);
}

fn expectMatchesDense(
    topology: *const Topology,
    kinematics: *const Kinematics,
    command: []const f64,
    wrenches: []const FrameWrench,
) !void {
    var aba_dot: [limits.max_u]f64 = @splat(0.0);
    var dense_dot: [limits.max_u]f64 = @splat(0.0);
    const result = solveAba(topology, kinematics, command, wrenches, &aba_dot);
    try std.testing.expect(!result.singular);
    try std.testing.expect(result.pivot_ratio > 0.0);
    try std.testing.expect(std.math.isFinite(result.pivot_ratio));

    solveDense(topology, kinematics, command, wrenches, &dense_dot);
    for (0..topology.n_u) |i| {
        try expectValueWithTolerance(dense_dot[i], aba_dot[i], 1.0e-8);
    }
}

test "free body at rest stays at rest" {
    const topology = freeTopology(solid(2.0));
    const q = state(.{}, .{});
    const u = vector(&.{});
    const kinematics = evaluate(&topology, &q, &u);
    const command = vector(&.{});
    var u_dot: [limits.max_u]f64 = @splat(0.0);

    const result = solveAba(&topology, &kinematics, &command, &.{}, &u_dot);
    try std.testing.expect(!result.singular);
    for (0..topology.n_u) |i| try expectValue(0.0, u_dot[i]);
}

test "constant force gives a = F / m" {
    const topology = freeTopology(solid(2.0));
    const q = state(.{}, .{});
    const u = vector(&.{});
    const kinematics = evaluate(&topology, &q, &u);
    const command = vector(&.{});
    const wrenches = [_]FrameWrench{.{ .frame = 1, .wrench = .{
        .force = .{ .x = 6.0 },
    } }};
    var u_dot: [limits.max_u]f64 = @splat(0.0);

    const result = solveAba(&topology, &kinematics, &command, &wrenches, &u_dot);
    try std.testing.expect(!result.singular);
    try expectValue(3.0, u_dot[0]);
    for (1..6) |i| try expectValue(0.0, u_dot[i]);
}

test "off-center force gives linear and angular acceleration" {
    const topology = offCenterTopology();
    const q = state(.{}, .{});
    const u = vector(&.{});
    const kinematics = evaluate(&topology, &q, &u);
    const command = vector(&.{});
    const wrenches = [_]FrameWrench{.{ .frame = 2, .wrench = .{
        .force = .{ .x = 2.0 },
    } }};
    var u_dot: [limits.max_u]f64 = @splat(0.0);
    var residual: [limits.max_u]f64 = @splat(0.0);

    const result = solveAba(&topology, &kinematics, &command, &wrenches, &u_dot);
    try std.testing.expect(!result.singular);
    try expectValue(1.0, u_dot[0]);
    try expectValue(-1.0, u_dot[5]);
    dynamics_mod.inverseDynamics(&topology, &kinematics, &u_dot, &wrenches, &residual);
    for (0..topology.n_u) |i| try expectValue(0.0, residual[i]);
}

test "gravity is an ordinary external wrench" {
    const topology = freeTopology(solid(2.0));
    const q = state(.{}, .{});
    const u = vector(&.{});
    const kinematics = evaluate(&topology, &q, &u);
    const command = vector(&.{});
    const g = 9.81;
    const wrenches = [_]FrameWrench{.{ .frame = 1, .wrench = .{
        .force = .{ .y = -2.0 * g },
    } }};
    var u_dot: [limits.max_u]f64 = @splat(0.0);

    const result = solveAba(&topology, &kinematics, &command, &wrenches, &u_dot);
    try std.testing.expect(!result.singular);
    try expectValue(-g, u_dot[1]);
}

test "torque-driven revolute pendulum accelerates from applied torque" {
    const topology = hingeTopology(.torque_driven);
    const q = state(.{}, .{});
    const u = vector(&.{});
    const kinematics = evaluate(&topology, &q, &u);
    const command = vector(&.{4.0});
    var u_dot: [limits.max_u]f64 = @splat(0.0);

    const result = solveAba(&topology, &kinematics, &command, &.{}, &u_dot);
    try std.testing.expect(!result.singular);
    try expectValue(2.0, u_dot[0]);
}

test "revolute joint with nonzero speed agrees with dense" {
    const topology = hingeTopology(.torque_driven);
    const q = state(.{}, .{});
    const u = vector(&.{3.0});
    const kinematics = evaluate(&topology, &q, &u);
    const command = vector(&.{1.25});

    try expectMatchesDense(&topology, &kinematics, &command, &.{});
}

test "free revolute joint ignores torque command" {
    const topology = hingeTopology(.free);
    const q = state(.{}, .{});
    const u = vector(&.{});
    const kinematics = evaluate(&topology, &q, &u);
    const command = vector(&.{4.0});
    var u_dot: [limits.max_u]f64 = @splat(0.0);

    const result = solveAba(&topology, &kinematics, &command, &.{}, &u_dot);
    try std.testing.expect(!result.singular);
    try expectValue(0.0, u_dot[0]);
}

test "free root agrees with the dense solver" {
    const topology = freeTopology(solid(2.0));
    const q = state(.{ .x = 0.2, .y = -0.4, .z = 1.0 }, base.Quat.fromEuler(0.3, -0.2, 0.7));
    const u = vector(&.{ 0.3, -0.2, 0.4, 0.6, -0.1, 0.8 });
    const kinematics = evaluate(&topology, &q, &u);
    const command = vector(&.{});
    const wrenches = [_]FrameWrench{.{ .frame = 1, .wrench = .{
        .force = .{ .x = 0.5, .y = -0.3, .z = 0.2 },
        .moment = .{ .x = -0.1, .y = 0.4, .z = 0.2 },
    } }};

    try expectMatchesDense(&topology, &kinematics, &command, &wrenches);
}

test "spherical joint agrees with the dense solver" {
    const topology = sphericalTopology();
    const q = quaternionState(base.Quat.fromEuler(0.2, -0.3, 0.4));
    const u = vector(&.{ 0.5, -0.7, 0.9 });
    const kinematics = evaluate(&topology, &q, &u);
    const command = vector(&.{ 0.3, -0.6, 1.1 });
    const wrenches = [_]FrameWrench{.{ .frame = 1, .wrench = .{
        .force = .{ .x = 0.2, .y = 0.1, .z = -0.4 },
        .moment = .{ .x = -0.3, .y = 0.5, .z = 0.2 },
    } }};

    try expectMatchesDense(&topology, &kinematics, &command, &wrenches);
}

test "free root with hinge child agrees with dense" {
    const topology = makeTopology(&.{
        .{ .name = "world" },
        .{ .name = "chassis", .inertia = solid(2.0) },
        .{ .name = "arm", .inertia = pointAt(1.0, 0.0, 0.5, 0.0) },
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
    });
    const q = state(.{}, base.Quat.fromEuler(0.1, -0.2, 0.3));
    const u = vector(&.{ 0.1, -0.3, 0.5, 0.2, -0.4, 0.6, 0.7 });
    const kinematics = evaluate(&topology, &q, &u);
    var command: [limits.max_u]f64 = @splat(0.0);
    command[6] = 1.25;

    try expectMatchesDense(&topology, &kinematics, &command, &.{});
}

test "branched tree agrees with the dense solver" {
    const topology = branchedTopology();
    var q = state(.{}, base.Quat.fromEuler(0.1, -0.2, 0.3));
    q[7] = 0.4;
    q[8] = -0.2;
    const u = vector(&.{ 0.1, -0.3, 0.5, 0.2, -0.4, 0.6, 0.7, -0.8 });
    const kinematics = evaluate(&topology, &q, &u);
    var command = vector(&.{});
    command[6] = 1.25;
    command[7] = -0.5;
    const wrenches = [_]FrameWrench{.{ .frame = 3, .wrench = .{
        .force = .{ .x = 0.4, .y = -0.2, .z = 0.3 },
        .moment = .{ .x = 0.1, .y = 0.2, .z = -0.1 },
    } }};

    try expectMatchesDense(&topology, &kinematics, &command, &wrenches);

    var u_dot: [limits.max_u]f64 = @splat(0.0);
    var residual: [limits.max_u]f64 = @splat(0.0);
    _ = solveAba(&topology, &kinematics, &command, &wrenches, &u_dot);
    dynamics_mod.inverseDynamics(&topology, &kinematics, &u_dot, &wrenches, &residual);
    for (0..6) |i| try expectValue(0.0, residual[i]);
    try expectValue(command[6], residual[6]);
    try expectValue(command[7], residual[7]);
}

test "deterministic random tree agrees with the dense solver" {
    const topology = branchedTopology();
    var rng = base.Rng.init(0xABA);
    for (0..24) |_| {
        var q = state(
            .{
                .x = 0.4 * rng.range(-1.0, 1.0),
                .y = 0.4 * rng.range(-1.0, 1.0),
                .z = 0.4 * rng.range(-1.0, 1.0),
            },
            base.Quat.fromEuler(
                0.5 * rng.range(-1.0, 1.0),
                0.5 * rng.range(-1.0, 1.0),
                0.5 * rng.range(-1.0, 1.0),
            ),
        );
        q[7] = 0.6 * rng.range(-1.0, 1.0);
        q[8] = 0.6 * rng.range(-1.0, 1.0);

        var u: [limits.max_u]f64 = @splat(0.0);
        for (0..topology.n_u) |i| u[i] = 0.8 * rng.range(-1.0, 1.0);
        const kinematics = evaluate(&topology, &q, &u);

        var command: [limits.max_u]f64 = @splat(0.0);
        command[6] = 2.0 * rng.range(-1.0, 1.0);
        command[7] = 2.0 * rng.range(-1.0, 1.0);
        const wrenches = [_]FrameWrench{.{ .frame = 3, .wrench = .{
            .force = .{
                .x = rng.range(-1.0, 1.0),
                .y = rng.range(-1.0, 1.0),
                .z = rng.range(-1.0, 1.0),
            },
            .moment = .{
                .x = 0.5 * rng.range(-1.0, 1.0),
                .y = 0.5 * rng.range(-1.0, 1.0),
                .z = 0.5 * rng.range(-1.0, 1.0),
            },
        } }};

        try expectMatchesDense(&topology, &kinematics, &command, &wrenches);
    }
}
