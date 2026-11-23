//! Recursive dynamics of the compiled multibody tree.
//!
//! Dynamics consumes a `Kinematics` value. RNEA computes required joint forces, bias forces and
//! the effect of applied frame wrenches. CRBA assembles the dense joint-space mass matrix. No
//! gravity field is built in: gravity is an ordinary wrench supplied by the caller.

const std = @import("std");
const assert = std.debug.assert;
const base = @import("base");
const spatial = @import("spatial.zig");
const inertia_mod = @import("inertia.zig");
const kinematics_mod = @import("kinematics.zig");
const topology_mod = @import("topology.zig");

const Motion6 = spatial.Motion6;
const Wrench6 = spatial.Wrench6;
const SpatialInertia = inertia_mod.SpatialInertia;
const Topology = topology_mod.Topology;
const Kinematics = kinematics_mod.Kinematics;
const FrameIndex = topology_mod.FrameIndex;
const BodyIndex = topology_mod.BodyIndex;
const JointIndex = topology_mod.JointIndex;
const limits = topology_mod.limits;

/// A wrench applied at a named frame, expressed in that frame.
pub const FrameWrench = struct {
    frame: FrameIndex,
    wrench: Wrench6,
};

/// Dense joint-space mass matrix in flat `u` order.
pub const MassMatrix = struct {
    data: [limits.max_u][limits.max_u]f64 = @splat(@splat(0.0)),

    pub fn get(self: *const MassMatrix, row: usize, col: usize) f64 {
        assert(row < limits.max_u and col < limits.max_u);
        return self.data[row][col];
    }
};

fn zeroValues(values: []f64) void {
    for (values) |*value| value.* = 0.0;
}

fn zeroWrenches() [limits.max_bodies]Wrench6 {
    var result: [limits.max_bodies]Wrench6 = undefined;
    for (&result) |*slot| slot.* = .zero;
    return result;
}

fn assertLength(values: []const f64, count: usize) void {
    assert(values.len >= count);
    for (values[0..count]) |value| assert(std.math.isFinite(value));
}

fn inertiaWrench(inertia: SpatialInertia, motion: Motion6) Wrench6 {
    const input: [6]f64 = .{
        motion.linear.x,
        motion.linear.y,
        motion.linear.z,
        motion.angular.x,
        motion.angular.y,
        motion.angular.z,
    };
    const output = spatial.mat6MulVec(inertia.matrix(), input);
    return .{
        .force = .{ .x = output[0], .y = output[1], .z = output[2] },
        .moment = .{ .x = output[3], .y = output[4], .z = output[5] },
    };
}

fn writeGeneralizedForce(
    subspace: kinematics_mod.Subspace,
    wrench: Wrench6,
    out: []f64,
    offset: usize,
) void {
    var local: [6]f64 = undefined;
    subspace.generalizedForce(wrench, &local);
    for (0..subspace.n_cols) |i| out[offset + i] += local[i];
}

/// Accumulate frame wrenches per owning body, expressed in that body's frame.
pub fn accumulateBodyWrenches(
    topology: *const Topology,
    wrenches: []const FrameWrench,
    external: *[limits.max_bodies]Wrench6,
) void {
    external.* = zeroWrenches();
    for (wrenches) |item| {
        assert(item.frame < topology.n_frames);
        assert(item.wrench.isFinite());
        const frame = topology.frames[item.frame];
        const at_body = frame.body_from_frame.transformWrench(item.wrench);
        external[frame.body] = external[frame.body].add(at_body);
    }
}

fn forwardAcceleration(
    topology: *const Topology,
    kinematics: *const Kinematics,
    u_dot: []const f64,
    acceleration: *[limits.max_bodies]Motion6,
) void {
    acceleration[0] = .zero;
    for (1..topology.n_bodies) |i| {
        const body = topology.bodies[i];
        const joint_index = body.parent_joint.?;
        const joint = topology.joints[joint_index];
        const offset: usize = joint.u_offset;
        const subspace = kinematics_mod.motionSubspace(joint);
        const joint_acceleration = subspace.motion(u_dot[offset .. offset + joint.u_count]);
        const transported = kinematics.joint_transform[joint_index]
            .inverse()
            .transformMotion(acceleration[body.parent_body.?]);
        const transport = spatial.crossMotion(
            kinematics.body_velocity[i],
            kinematics.joint_motion[joint_index],
        );
        acceleration[i] = transported.add(joint_acceleration).add(transport);
    }
}

fn backwardForces(
    topology: *const Topology,
    kinematics: *const Kinematics,
    acceleration: *const [limits.max_bodies]Motion6,
    external: *const [limits.max_bodies]Wrench6,
    force: *[limits.max_bodies]Wrench6,
    tau: []f64,
) void {
    force.* = zeroWrenches();
    var i = topology.n_bodies;
    while (i > 1) {
        i -= 1;
        const body = topology.bodies[i];
        const joint_index = body.parent_joint.?;
        const joint = topology.joints[joint_index];
        const velocity = kinematics.body_velocity[i];
        const body_force = inertiaWrench(body.inertia.?, acceleration[i])
            .add(spatial.crossWrench(velocity, inertiaWrench(body.inertia.?, velocity)))
            .sub(external[i]);
        const total = force[i].add(body_force);
        force[i] = total;
        writeGeneralizedForce(
            kinematics_mod.motionSubspace(joint),
            total,
            tau,
            joint.u_offset,
        );
        const parent = body.parent_body.?;
        if (parent != 0) {
            const at_parent = kinematics.joint_transform[joint_index].transformWrench(total);
            force[parent] = force[parent].add(at_parent);
        }
    }
}

fn runRnea(
    topology: *const Topology,
    kinematics: *const Kinematics,
    u_dot: []const f64,
    wrenches: []const FrameWrench,
    tau: []f64,
) void {
    assertLength(u_dot, topology.n_u);
    assert(tau.len >= topology.n_u);
    zeroValues(tau[0..topology.n_u]);

    var acceleration: [limits.max_bodies]Motion6 = undefined;
    var external: [limits.max_bodies]Wrench6 = undefined;
    var force: [limits.max_bodies]Wrench6 = undefined;
    forwardAcceleration(topology, kinematics, u_dot, &acceleration);
    accumulateBodyWrenches(topology, wrenches, &external);
    backwardForces(topology, kinematics, &acceleration, &external, &force, tau);
}

/// Required joint forces: `tau = M(q) u_dot + C(q, u) - sum(J^T w)`.
pub fn inverseDynamics(
    topology: *const Topology,
    kinematics: *const Kinematics,
    u_dot: []const f64,
    wrenches: []const FrameWrench,
    tau: []f64,
) void {
    runRnea(topology, kinematics, u_dot, wrenches, tau);
}

/// Velocity-dependent generalized forces `C(q, u)`.
pub fn bias(
    topology: *const Topology,
    kinematics: *const Kinematics,
    out: []f64,
) void {
    const zero: [limits.max_u]f64 = @splat(0.0);
    runRnea(topology, kinematics, &zero, &.{}, out);
}

/// Accumulate frame wrenches into generalized forces.
pub fn projectFrameWrenches(
    topology: *const Topology,
    kinematics: *const Kinematics,
    wrenches: []const FrameWrench,
    tau: []f64,
) void {
    assert(tau.len >= topology.n_u);
    for (wrenches) |item| {
        assert(item.frame < topology.n_frames);
        assert(item.wrench.isFinite());
        kinematics_mod.projectWrench(topology, kinematics, item.frame, item.wrench, tau);
    }
}

fn compositeInertias(
    topology: *const Topology,
    kinematics: *const Kinematics,
) [limits.max_bodies]SpatialInertia {
    var result: [limits.max_bodies]SpatialInertia = undefined;
    for (1..topology.n_bodies) |i| result[i] = topology.bodies[i].inertia.?;
    var i = topology.n_bodies;
    while (i > 1) {
        i -= 1;
        const body = topology.bodies[i];
        const parent = body.parent_body.?;
        if (parent == 0) continue;
        const moved = result[i].transform(kinematics.joint_transform[body.parent_joint.?]);
        result[parent] = SpatialInertia.compose(result[parent], moved);
    }
    return result;
}

fn bodyForJoint(topology: *const Topology, joint_index: JointIndex) BodyIndex {
    for (topology.bodies[1..topology.n_bodies], 1..) |body, i| {
        if (body.parent_joint.? == joint_index) return @intCast(i);
    }
    unreachable;
}

fn writeMassRow(
    subspace: kinematics_mod.Subspace,
    wrench: Wrench6,
    mass: *MassMatrix,
    row_offset: usize,
    column: usize,
) void {
    var local: [6]f64 = undefined;
    subspace.generalizedForce(wrench, &local);
    for (0..subspace.n_cols) |i| mass.data[row_offset + i][column] += local[i];
}

/// One column of the mass matrix. The composite inertia at the column's body already includes
/// every moving descendant, so accelerating only this joint moves that entire subtree rigidly.
fn fillMassColumn(
    topology: *const Topology,
    kinematics: *const Kinematics,
    composite: *const [limits.max_bodies]SpatialInertia,
    mass: *MassMatrix,
    joint_index: JointIndex,
    local_column: usize,
    global_column: usize,
) void {
    const body_index = bodyForJoint(topology, joint_index);
    var wrench = inertiaWrench(
        composite[body_index],
        kinematics_mod.motionSubspace(topology.joints[joint_index]).column(local_column),
    );
    var child = body_index;
    while (true) {
        const child_joint_index = topology.bodies[child].parent_joint.?;
        const row_joint = topology.joints[child_joint_index];
        writeMassRow(
            kinematics_mod.motionSubspace(row_joint),
            wrench,
            mass,
            row_joint.u_offset,
            global_column,
        );
        const parent = topology.bodies[child].parent_body.?;
        if (parent == 0) break;
        wrench = kinematics.joint_transform[child_joint_index].transformWrench(wrench);
        child = parent;
    }
}

fn symmetrizeMass(mass: *MassMatrix, n_u: usize) void {
    // Columns write their own joint row and ancestor rows, so the upper triangle is complete.
    for (0..n_u) |row| {
        for (row + 1..n_u) |col| mass.data[col][row] = mass.data[row][col];
    }
}

/// Dense `M(q)` via composite rigid-body assembly.
pub fn massMatrix(
    topology: *const Topology,
    kinematics: *const Kinematics,
    out: *MassMatrix,
) void {
    out.* = .{};
    const composite = compositeInertias(topology, kinematics);
    for (topology.joints[0..topology.n_joints], 0..) |joint, joint_index| {
        for (0..joint.u_count) |local_column| {
            const global_column: usize = joint.u_offset + local_column;
            fillMassColumn(
                topology,
                kinematics,
                &composite,
                out,
                @intCast(joint_index),
                local_column,
                global_column,
            );
        }
    }
    symmetrizeMass(out, topology.n_u);
}

// ---------------------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------------------

const tolerance = 1.0e-9;
const DriveMode = topology_mod.DriveMode;
const JointInput = topology_mod.JointInput;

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

fn offsetBody(mass: f64, x: f64, y: f64, z: f64) SpatialInertia {
    return SpatialInertia.fromRigidBody(mass, .{ .x = x, .y = y, .z = z }, .{
        .{ mass, 0.0, 0.0 },
        .{ 0.0, mass, 0.0 },
        .{ 0.0, 0.0, mass },
    });
}

fn pointAt(mass: f64, x: f64, y: f64, z: f64) SpatialInertia {
    return SpatialInertia.fromPointMass(mass, .{ .x = x, .y = y, .z = z });
}

fn translation(x: f64, y: f64, z: f64) spatial.Transform {
    return .{ .translation = .{ .x = x, .y = y, .z = z } };
}

fn freeRoot() JointInput {
    return .{ .name = "root", .kind = .free, .mode = .free, .parent = 0, .child = 1 };
}

fn makeTopology(
    frames: []const topology_mod.FrameInput,
    joints: []const JointInput,
) Topology {
    return topology_mod.build(.{ .frames = frames, .joints = joints });
}

fn freeTopology(inertia: SpatialInertia) Topology {
    return makeTopology(
        &.{ .{ .name = "world" }, .{ .name = "body", .inertia = inertia } },
        &.{freeRoot()},
    );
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
    kinematics_mod.evaluate(topology, q, u, &result);
    return result;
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
            .mode = .free,
            .parent = 1,
            .child = 2,
            .axis_child = .{ .z = 1.0 },
        },
        .{
            .name = "slide",
            .kind = .prismatic,
            .mode = .torque_driven,
            .parent = 2,
            .child = 3,
            .axis_child = .{ .x = 1.0 },
        },
    });
}

fn massTimes(mass: *const MassMatrix, values: []const f64, out: []f64) void {
    for (0..values.len) |row| {
        out[row] = 0.0;
        for (0..values.len) |col| out[row] += mass.data[row][col] * values[col];
    }
}

test "free body mass matrix equals its spatial inertia matrix" {
    const topology = freeTopology(solid(2.0));
    const q = state(.{}, .{});
    const u = vector(&.{});
    const kinematics = evaluate(&topology, &q, &u);
    var mass: MassMatrix = .{};

    massMatrix(&topology, &kinematics, &mass);
    const expected = solid(2.0).matrix();
    for (0..6) |row| {
        for (0..6) |col| try expectValue(expected[row][col], mass.data[row][col]);
    }
}

test "free body inverse dynamics maps acceleration through inertia" {
    const topology = freeTopology(solid(2.0));
    const q = state(.{}, .{});
    const u = vector(&.{});
    const kinematics = evaluate(&topology, &q, &u);
    var tau: [limits.max_u]f64 = @splat(0.0);

    const linear = vector(&.{3.0});
    inverseDynamics(&topology, &kinematics, &linear, &.{}, &tau);
    try expectValue(6.0, tau[0]);
    for (1..6) |i| try expectValue(0.0, tau[i]);

    const angular = vector(&.{ 0.0, 0.0, 0.0, 0.0, 2.0, 0.0 });
    inverseDynamics(&topology, &kinematics, &angular, &.{}, &tau);
    const matrix = solid(2.0).matrix();
    for (0..6) |row| try expectValue(matrix[row][4] * 2.0, tau[row]);
}

test "welded point mass shifts the free body mass matrix" {
    const topology = makeTopology(&.{
        .{ .name = "world" },
        .{ .name = "chassis", .inertia = solid(2.0) },
        .{ .name = "mass", .inertia = pointAt(3.0, 0.0, 0.0, 0.0) },
    }, &.{
        freeRoot(),
        .{
            .name = "weld",
            .kind = .fixed,
            .mode = .fixed,
            .parent = 1,
            .child = 2,
            .parent_from_child = translation(1.0, 0.0, 0.0),
        },
    });
    const q = state(.{}, .{});
    const u = vector(&.{});
    const kinematics = evaluate(&topology, &q, &u);
    var mass: MassMatrix = .{};

    massMatrix(&topology, &kinematics, &mass);
    const expected = SpatialInertia.compose(
        solid(2.0),
        pointAt(3.0, 1.0, 0.0, 0.0),
    ).matrix();
    for (0..6) |row| {
        for (0..6) |col| try expectValue(expected[row][col], mass.data[row][col]);
    }
}

test "revolute pendulum mass and inverse dynamics use axis inertia" {
    const topology = hingeTopology(.free);
    const q = state(.{}, .{});
    const u = vector(&.{});
    const udot = vector(&.{1.0});
    const kinematics = evaluate(&topology, &q, &u);
    var mass: MassMatrix = .{};
    var tau: [limits.max_u]f64 = @splat(0.0);

    massMatrix(&topology, &kinematics, &mass);
    try expectValue(2.0, mass.data[0][0]);
    inverseDynamics(&topology, &kinematics, &udot, &.{}, &tau);
    try expectValue(2.0, tau[0]);
}

test "bias contains centripetal force for an offset free body" {
    const topology = freeTopology(offsetBody(2.0, 0.0, 1.0, 0.0));
    const q = state(.{}, .{});
    const u = vector(&.{ 0.0, 0.0, 0.0, 0.0, 0.0, 3.0 });
    const kinematics = evaluate(&topology, &q, &u);
    var result: [limits.max_u]f64 = @splat(0.0);

    bias(&topology, &kinematics, &result);
    try expectVec(.{ .x = 0.0, .y = -18.0, .z = 0.0 }, .{
        .x = result[0],
        .y = result[1],
        .z = result[2],
    });
    for (3..6) |i| try expectValue(0.0, result[i]);
}

test "revolute axis has no bias torque for a rigid pendulum" {
    const topology = hingeTopology(.free);
    const q = state(.{}, .{});
    const u = vector(&.{ 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 3.0 });
    const kinematics = evaluate(&topology, &q, &u);
    var result: [limits.max_u]f64 = @splat(0.0);

    bias(&topology, &kinematics, &result);
    try expectValue(0.0, result[0]);
}

test "applied wrench subtracts from required joint force" {
    const topology = freeTopology(solid(2.0));
    const q = state(.{}, .{});
    const u = vector(&.{});
    const udot = vector(&.{});
    const kinematics = evaluate(&topology, &q, &u);
    const wrenches = [_]FrameWrench{.{ .frame = 1, .wrench = .{
        .force = .{ .x = 1.0, .y = 2.0, .z = 3.0 },
        .moment = .{ .x = 4.0, .y = 5.0, .z = 6.0 },
    } }};
    var tau: [limits.max_u]f64 = @splat(0.0);

    inverseDynamics(&topology, &kinematics, &udot, &wrenches, &tau);
    for (0..6) |i| try expectValue(-@as(f64, @floatFromInt(i + 1)), tau[i]);
}

test "off-center welded frame wrench shifts the moment" {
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
    const udot = vector(&.{});
    const kinematics = evaluate(&topology, &q, &u);
    const wrenches = [_]FrameWrench{.{
        .frame = 2,
        .wrench = .{ .force = .{ .x = 1.0 } },
    }};
    var tau: [limits.max_u]f64 = @splat(0.0);

    inverseDynamics(&topology, &kinematics, &udot, &wrenches, &tau);
    try expectValue(-1.0, tau[0]);
    try expectValue(1.0, tau[5]);
}

test "CRBA, RNEA, bias and projected wrenches agree" {
    const topology = mixedTopology();
    var q = state(.{}, .{});
    q[7] = 0.3;
    q[8] = 0.7;
    const u = vector(&.{ 0.3, -0.2, 0.5, 0.1, -0.4, 0.6, 0.7, -0.8 });
    const udot = vector(&.{ 1.0, 0.5, -0.3, 0.2, -0.1, 0.4, 0.6, -0.5 });
    const kinematics = evaluate(&topology, &q, &u);
    const wrenches = [_]FrameWrench{.{ .frame = 3, .wrench = .{
        .force = .{ .x = 0.5, .y = -0.2, .z = 0.3 },
        .moment = .{ .x = 0.1, .y = 0.2, .z = -0.1 },
    } }};
    var mass: MassMatrix = .{};
    var bias_force: [limits.max_u]f64 = @splat(0.0);
    var projected: [limits.max_u]f64 = @splat(0.0);
    var expected: [limits.max_u]f64 = @splat(0.0);
    var direct: [limits.max_u]f64 = @splat(0.0);
    var acceleration_force: [limits.max_u]f64 = @splat(0.0);

    massMatrix(&topology, &kinematics, &mass);
    bias(&topology, &kinematics, &bias_force);
    projectFrameWrenches(&topology, &kinematics, &wrenches, &projected);
    inverseDynamics(&topology, &kinematics, &udot, &wrenches, &direct);
    massTimes(&mass, &udot, &acceleration_force);
    for (0..topology.n_u) |i| {
        expected[i] = acceleration_force[i] + bias_force[i] - projected[i];
        try expectValue(expected[i], direct[i]);
    }
}

test "drive mode does not change mass or inverse dynamics" {
    const free = hingeTopology(.free);
    const driven = hingeTopology(.torque_driven);
    const q = state(.{}, .{});
    const u = vector(&.{});
    const free_kinematics = evaluate(&free, &q, &u);
    const driven_kinematics = evaluate(&driven, &q, &u);
    var free_mass: MassMatrix = .{};
    var driven_mass: MassMatrix = .{};

    massMatrix(&free, &free_kinematics, &free_mass);
    massMatrix(&driven, &driven_kinematics, &driven_mass);
    for (0..limits.max_u) |row| {
        for (0..limits.max_u) |col| {
            try expectValue(free_mass.data[row][col], driven_mass.data[row][col]);
        }
    }

    const udot = vector(&.{1.0});
    var free_tau: [limits.max_u]f64 = @splat(0.0);
    var driven_tau: [limits.max_u]f64 = @splat(0.0);
    inverseDynamics(&free, &free_kinematics, &udot, &.{}, &free_tau);
    inverseDynamics(&driven, &driven_kinematics, &udot, &.{}, &driven_tau);
    try expectValue(free_tau[0], driven_tau[0]);
}

test "wrench on the world frame has no generalized force" {
    const topology = freeTopology(solid(2.0));
    const q = state(.{}, .{});
    const u = vector(&.{});
    const udot = vector(&.{});
    const kinematics = evaluate(&topology, &q, &u);
    const wrenches = [_]FrameWrench{.{ .frame = 0, .wrench = .{
        .force = .{ .x = 9.0 },
        .moment = .{ .y = 7.0 },
    } }};
    var tau: [limits.max_u]f64 = @splat(0.0);

    inverseDynamics(&topology, &kinematics, &udot, &wrenches, &tau);
    for (tau) |value| try expectValue(0.0, value);
}
