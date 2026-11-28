//! Kinematics of the compiled multibody tree.
//!
//! Joint speeds are body-frame spatial speeds. A `Kinematics` value stores transforms from each
//! body to world, body-frame spatial velocities, and Jacobians mapping the flat speed vector `u`
//! to each body's spatial velocity. Evaluation is allocation-free and writes into caller storage.

const std = @import("std");
const assert = std.debug.assert;
const base = @import("base");
const spatial = @import("spatial.zig");
const spatial_inertia = @import("inertia.zig");
const topology_mod = @import("topology.zig");

const Vec3 = base.Vec3;
const Quat = base.Quat;
const Motion6 = spatial.Motion6;
const Wrench6 = spatial.Wrench6;
const Transform = spatial.Transform;
const Topology = topology_mod.Topology;
const Joint = topology_mod.Joint;

const tolerance = 1.0e-12;

/// Columns of a joint motion subspace, with components 0..2 linear and 3..5 angular.
pub const Subspace = struct {
    n_cols: u8,
    /// `data[component][column]`.
    data: [6][6]f64 = @splat(@splat(0.0)),

    pub fn motion(self: Subspace, speeds: []const f64) Motion6 {
        assert(speeds.len >= self.n_cols);
        var linear = Vec3.zero;
        var angular = Vec3.zero;
        for (0..self.n_cols) |column_index| {
            const speed = speeds[column_index];
            linear.x += self.data[0][column_index] * speed;
            linear.y += self.data[1][column_index] * speed;
            linear.z += self.data[2][column_index] * speed;
            angular.x += self.data[3][column_index] * speed;
            angular.y += self.data[4][column_index] * speed;
            angular.z += self.data[5][column_index] * speed;
        }
        return .{ .linear = linear, .angular = angular };
    }

    /// One motion column, expressed in the joint's child frame.
    pub fn column(self: Subspace, index: usize) Motion6 {
        assert(index < self.n_cols);
        return .{
            .linear = .{
                .x = self.data[0][index],
                .y = self.data[1][index],
                .z = self.data[2][index],
            },
            .angular = .{
                .x = self.data[3][index],
                .y = self.data[4][index],
                .z = self.data[5][index],
            },
        };
    }

    /// The transpose action `S^T w`, written to `out[0..n_cols]`.
    pub fn generalizedForce(self: Subspace, wrench: Wrench6, out: []f64) void {
        assert(out.len >= self.n_cols);
        for (0..self.n_cols) |column_index| {
            out[column_index] = self.data[0][column_index] * wrench.force.x +
                self.data[1][column_index] * wrench.force.y +
                self.data[2][column_index] * wrench.force.z +
                self.data[3][column_index] * wrench.moment.x +
                self.data[4][column_index] * wrench.moment.y +
                self.data[5][column_index] * wrench.moment.z;
        }
    }
};

pub const StateCode = enum {
    q_too_short,
    u_too_short,
    non_finite_q,
    non_finite_u,
    invalid_quaternion,
};

pub const Kinematics = struct {
    /// Maps each body frame to world.
    world_from_body: [topology_mod.limits.max_bodies]Transform = undefined,
    /// Spatial velocity of each body frame, expressed in that body frame.
    body_velocity: [topology_mod.limits.max_bodies]Motion6 = undefined,
    /// Columns map generalized speeds to body-frame spatial motion.
    jacobian: [topology_mod.limits.max_bodies][topology_mod.limits.max_u]Motion6 = undefined,

    joint_transform: [topology_mod.limits.max_joints]Transform = undefined,
    joint_motion: [topology_mod.limits.max_joints]Motion6 = undefined,
};

fn readQuat(q: []const f64, offset: usize) Quat {
    return .{ .w = q[offset], .x = q[offset + 1], .y = q[offset + 2], .z = q[offset + 3] };
}

fn readVec(values: []const f64, offset: usize) Vec3 {
    return .{ .x = values[offset], .y = values[offset + 1], .z = values[offset + 2] };
}

fn writeQuat(dest: []f64, offset: usize, q: Quat) void {
    dest[offset] = q.w;
    dest[offset + 1] = q.x;
    dest[offset + 2] = q.y;
    dest[offset + 3] = q.z;
}

fn unitQuat(q: []const f64, offset: usize) Quat {
    return Quat.normalized(readQuat(q, offset)).?;
}

pub fn validateState(
    topology: *const Topology,
    q: []const f64,
    u: []const f64,
) ?StateCode {
    if (q.len < topology.n_q) return .q_too_short;
    if (u.len < topology.n_u) return .u_too_short;
    for (q[0..topology.n_q]) |value| {
        if (!std.math.isFinite(value)) return .non_finite_q;
    }
    for (u[0..topology.n_u]) |value| {
        if (!std.math.isFinite(value)) return .non_finite_u;
    }
    for (topology.joints[0..topology.n_joints]) |joint| {
        const offset: usize = joint.q_offset;
        switch (joint.kind) {
            .spherical => if (Quat.normalized(readQuat(q, offset)) == null) {
                return .invalid_quaternion;
            },
            .free => if (Quat.normalized(readQuat(q, offset + 3)) == null) {
                return .invalid_quaternion;
            },
            else => {},
        }
    }
    return null;
}

pub fn motionSubspace(joint: Joint) Subspace {
    var result: Subspace = .{ .n_cols = switch (joint.kind) {
        .fixed => 0,
        .revolute, .prismatic => 1,
        .spherical => 3,
        .free => 6,
    } };

    switch (joint.kind) {
        .revolute => {
            result.data[3][0] = joint.axis_child.x;
            result.data[4][0] = joint.axis_child.y;
            result.data[5][0] = joint.axis_child.z;
        },
        .prismatic => {
            result.data[0][0] = joint.axis_child.x;
            result.data[1][0] = joint.axis_child.y;
            result.data[2][0] = joint.axis_child.z;
        },
        .spherical => {
            result.data[3][0] = 1.0;
            result.data[4][1] = 1.0;
            result.data[5][2] = 1.0;
        },
        .free => {
            for (0..3) |i| {
                result.data[i][i] = 1.0;
                result.data[i + 3][i + 3] = 1.0;
            }
        },
        .fixed => {},
    }
    return result;
}

pub fn jointTransform(joint: Joint, q: []const f64) Transform {
    const fixed_transform = joint.parent_from_child;
    const offset: usize = joint.q_offset;
    return switch (joint.kind) {
        .fixed => fixed_transform,
        .revolute => Transform.compose(fixed_transform, .{
            .rotation = Quat.fromAxisAngle(joint.axis_child, q[offset]).?.toRotation(),
        }),
        .prismatic => Transform.compose(fixed_transform, .{
            .translation = joint.axis_child.scale(q[offset]),
        }),
        .spherical => Transform.compose(fixed_transform, .{
            .rotation = unitQuat(q, offset).toRotation(),
        }),
        .free => Transform.compose(fixed_transform, .{
            .rotation = unitQuat(q, offset + 3).toRotation(),
            .translation = readVec(q, offset),
        }),
    };
}

pub fn jointMotion(joint: Joint, u: []const f64) Motion6 {
    const offset: usize = joint.u_offset;
    const count: usize = joint.u_count;
    return motionSubspace(joint).motion(u[offset .. offset + count]);
}

fn initializeRoot(out: *Kinematics, n_u: usize) void {
    out.world_from_body[0] = .identity;
    out.body_velocity[0] = .zero;
    for (0..n_u) |column| out.jacobian[0][column] = .zero;
}

fn evaluateBody(
    topology: *const Topology,
    q: []const f64,
    u: []const f64,
    body_index: usize,
    out: *Kinematics,
) void {
    const body = topology.bodies[body_index];
    const parent = body.parent_body.?;
    const joint_index = body.parent_joint.?;
    const joint = topology.joints[joint_index];
    const transform = jointTransform(joint, q);
    const inverse = transform.inverse();
    const relative = jointMotion(joint, u);

    out.joint_transform[joint_index] = transform;
    out.joint_motion[joint_index] = relative;
    out.world_from_body[body_index] = Transform.compose(
        out.world_from_body[parent],
        transform,
    );
    out.body_velocity[body_index] = inverse
        .transformMotion(out.body_velocity[parent])
        .add(relative);

    const subspace = motionSubspace(joint);
    const first: usize = joint.u_offset;
    const last: usize = first + subspace.n_cols;
    for (0..topology.n_u) |column| {
        var motion = inverse.transformMotion(out.jacobian[parent][column]);
        if (column >= first and column < last) {
            motion = motion.add(subspace.column(column - first));
        }
        out.jacobian[body_index][column] = motion;
    }
}

pub fn evaluate(
    topology: *const Topology,
    q: []const f64,
    u: []const f64,
    out: *Kinematics,
) void {
    assert(validateState(topology, q, u) == null);
    const n_u: usize = topology.n_u;
    const n_bodies: usize = topology.n_bodies;
    initializeRoot(out, n_u);
    for (1..n_bodies) |body_index| {
        evaluateBody(topology, q, u, body_index, out);
    }
}

fn angularSpeed(u: []const f64, offset: usize, free: bool) Vec3 {
    return readVec(u, if (free) offset + 3 else offset);
}

fn writeQuaternionDerivative(qdot: []f64, offset: usize, q: Quat, omega: Vec3) void {
    writeQuat(qdot, offset, Quat.derivative(q, omega));
}

fn derivativeJoint(joint: Joint, q: []const f64, u: []const f64, qdot: []f64) void {
    const q_offset: usize = joint.q_offset;
    const u_offset: usize = joint.u_offset;
    switch (joint.kind) {
        .revolute, .prismatic => qdot[q_offset] = u[u_offset],
        .spherical => writeQuaternionDerivative(
            qdot,
            q_offset,
            unitQuat(q, q_offset),
            angularSpeed(u, u_offset, false),
        ),
        .free => {
            const rotation = unitQuat(q, q_offset + 3);
            const position_rate = rotation.rotate(readVec(u, u_offset));
            qdot[q_offset] = position_rate.x;
            qdot[q_offset + 1] = position_rate.y;
            qdot[q_offset + 2] = position_rate.z;
            writeQuaternionDerivative(
                qdot,
                q_offset + 3,
                rotation,
                angularSpeed(u, u_offset, true),
            );
        },
        .fixed => {},
    }
}

pub fn derivativeQ(
    topology: *const Topology,
    q: []const f64,
    u: []const f64,
    qdot: []f64,
) void {
    assert(validateState(topology, q, u) == null);
    assert(qdot.len >= topology.n_q);
    for (topology.joints[0..topology.n_joints]) |joint| {
        derivativeJoint(joint, q, u, qdot);
    }
}

pub fn worldFromFrame(
    topology: *const Topology,
    kinematics: *const Kinematics,
    frame: topology_mod.FrameIndex,
) Transform {
    const stored = topology.frames[frame];
    return Transform.compose(kinematics.world_from_body[stored.body], stored.body_from_frame);
}

/// Spatial velocity of a frame, expressed in that frame.
pub fn frameVelocity(
    topology: *const Topology,
    kinematics: *const Kinematics,
    frame: topology_mod.FrameIndex,
) Motion6 {
    const stored = topology.frames[frame];
    return stored.body_from_frame.inverse().transformMotion(kinematics.body_velocity[stored.body]);
}

pub fn projectWrench(
    topology: *const Topology,
    kinematics: *const Kinematics,
    frame: topology_mod.FrameIndex,
    wrench: Wrench6,
    tau: []f64,
) void {
    assert(tau.len >= topology.n_u);
    const stored = topology.frames[frame];
    const at_body = stored.body_from_frame.transformWrench(wrench);
    for (0..topology.n_u) |column| {
        tau[column] += spatial.power(at_body, kinematics.jacobian[stored.body][column]);
    }
}

// ---------------------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------------------

fn expectVec(expected: Vec3, actual: Vec3) !void {
    try std.testing.expectApproxEqAbs(expected.x, actual.x, tolerance);
    try std.testing.expectApproxEqAbs(expected.y, actual.y, tolerance);
    try std.testing.expectApproxEqAbs(expected.z, actual.z, tolerance);
}

fn expectMotion(expected: Motion6, actual: Motion6) !void {
    try expectVec(expected.linear, actual.linear);
    try expectVec(expected.angular, actual.angular);
}

fn expectRotation(expected: base.Rotation, actual: base.Rotation) !void {
    for (0..9) |i| {
        try std.testing.expectApproxEqAbs(expected.m[i], actual.m[i], tolerance);
    }
}

fn solid(mass: f64) spatial_inertia.SpatialInertia {
    return spatial_inertia.SpatialInertia.fromRigidBody(mass, .{}, .{
        .{ mass, 0.0, 0.0 },
        .{ 0.0, mass, 0.0 },
        .{ 0.0, 0.0, mass },
    });
}

fn pointAt(mass: f64, x: f64, y: f64, z: f64) spatial_inertia.SpatialInertia {
    return spatial_inertia.SpatialInertia.fromPointMass(mass, .{ .x = x, .y = y, .z = z });
}

fn translation(x: f64, y: f64, z: f64) Transform {
    return .{ .translation = .{ .x = x, .y = y, .z = z } };
}

fn freeRoot() topology_mod.JointInput {
    return .{ .name = "root", .kind = .free, .mode = .free, .parent = 0, .child = 1 };
}

fn makeTopology(
    frames: []const topology_mod.FrameInput,
    joints: []const topology_mod.JointInput,
) Topology {
    return topology_mod.build(.{ .frames = frames, .joints = joints });
}

fn freeTopology() Topology {
    return makeTopology(
        &.{ .{ .name = "world" }, .{ .name = "body", .inertia = solid(2.0) } },
        &.{freeRoot()},
    );
}

fn freeState(position: Vec3, attitude: Quat) [topology_mod.limits.max_q]f64 {
    var q: [topology_mod.limits.max_q]f64 = @splat(0.0);
    q[0] = position.x;
    q[1] = position.y;
    q[2] = position.z;
    writeQuat(&q, 3, attitude);
    return q;
}

fn jacobianMotion(
    kinematics: *const Kinematics,
    body: topology_mod.BodyIndex,
    u: []const f64,
) Motion6 {
    var result = Motion6.zero;
    for (0..u.len) |column| {
        result = result.add(kinematics.jacobian[body][column].scale(u[column]));
    }
    return result;
}

test "free root forward kinematics matches its q and u" {
    const topology = freeTopology();
    const position: Vec3 = .{ .x = 1.0, .y = -2.0, .z = 3.0 };
    const attitude = Quat.fromEuler(0.3, -0.4, 0.7);
    const q = freeState(position, attitude);
    const u: [6]f64 = .{ 0.1, 0.2, -0.3, 0.4, -0.5, 0.6 };
    var kinematics: Kinematics = undefined;

    evaluate(&topology, &q, &u, &kinematics);
    try expectVec(position, kinematics.world_from_body[1].translation);
    try expectRotation(attitude.toRotation(), kinematics.world_from_body[1].rotation);
    try expectMotion(.{ .linear = .{
        .x = u[0],
        .y = u[1],
        .z = u[2],
    }, .angular = .{
        .x = u[3],
        .y = u[4],
        .z = u[5],
    } }, kinematics.body_velocity[1]);
    try expectMotion(kinematics.body_velocity[1], jacobianMotion(&kinematics, 1, &u));
}

test "free root Jacobian columns are the body-frame identity" {
    const topology = freeTopology();
    const q = freeState(.{}, .{});
    const u: [6]f64 = .{ 0, 0, 0, 0, 0, 0 };
    var kinematics: Kinematics = undefined;
    evaluate(&topology, &q, &u, &kinematics);

    for (0..6) |column| {
        var expected = Motion6.zero;
        if (column < 3) {
            expected.linear = switch (column) {
                0 => .{ .x = 1.0 },
                1 => .{ .y = 1.0 },
                else => .{ .z = 1.0 },
            };
        } else {
            expected.angular = switch (column - 3) {
                0 => .{ .x = 1.0 },
                1 => .{ .y = 1.0 },
                else => .{ .z = 1.0 },
            };
        }
        try expectMotion(expected, kinematics.jacobian[1][column]);
    }
}

test "free qdot maps body speeds to position and quaternion rates" {
    const topology = freeTopology();
    const position: Vec3 = .{ .x = -1.0, .y = 2.0, .z = 0.5 };
    const attitude = Quat.fromEuler(0.2, -0.3, 1.1);
    const u: [6]f64 = .{ 0.4, -0.2, 0.7, 0.3, 0.8, -0.6 };
    const q = freeState(position, attitude);
    var qdot: [7]f64 = undefined;

    derivativeQ(&topology, &q, &u, &qdot);
    try expectVec(attitude.rotate(.{
        .x = u[0],
        .y = u[1],
        .z = u[2],
    }), .{ .x = qdot[0], .y = qdot[1], .z = qdot[2] });
    const expected = Quat.derivative(attitude, .{
        .x = u[3],
        .y = u[4],
        .z = u[5],
    });
    try std.testing.expectApproxEqAbs(expected.w, qdot[3], tolerance);
    try std.testing.expectApproxEqAbs(expected.x, qdot[4], tolerance);
    try std.testing.expectApproxEqAbs(expected.y, qdot[5], tolerance);
    try std.testing.expectApproxEqAbs(expected.z, qdot[6], tolerance);
}

test "revolute joint rotates about its child axis" {
    const topology = makeTopology(&.{
        .{ .name = "world" },
        .{ .name = "chassis", .inertia = solid(2.0) },
        .{ .name = "motor", .inertia = pointAt(1.0, 0.0, 0.5, 0.0) },
    }, &.{
        freeRoot(),
        .{
            .name = "tilt",
            .kind = .revolute,
            .mode = .free,
            .parent = 1,
            .child = 2,
            .parent_from_child = translation(0.5, 0.0, 0.0),
            .axis_child = .{ .z = 1.0 },
        },
    });
    var q = freeState(.{}, .{});
    q[7] = std.math.pi / 2.0;
    const u: [7]f64 = .{ 0, 0, 0, 0, 0, 0, 1.0 };
    var kinematics: Kinematics = undefined;

    evaluate(&topology, &q, &u, &kinematics);
    const direction = kinematics.joint_transform[1].rotation.apply(.{ .x = 1.0 });
    try expectVec(.{ .x = 0.0, .y = 1.0, .z = 0.0 }, direction);
    try expectVec(.{ .x = 0.5, .y = 0.0, .z = 0.0 }, kinematics.joint_transform[1].translation);
    try expectMotion(.{ .angular = .{ .z = 1.0 } }, kinematics.joint_motion[1]);
    try expectMotion(kinematics.joint_motion[1], kinematics.body_velocity[2]);
    try expectMotion(kinematics.body_velocity[2], kinematics.jacobian[2][6]);
}

test "prismatic joint translates along its child axis" {
    const topology = makeTopology(&.{
        .{ .name = "world" },
        .{ .name = "chassis", .inertia = solid(2.0) },
        .{ .name = "slider", .inertia = pointAt(1.0, 1.0, 0.0, 0.0) },
    }, &.{
        freeRoot(),
        .{
            .name = "slide",
            .kind = .prismatic,
            .mode = .free,
            .parent = 1,
            .child = 2,
            .axis_child = .{ .x = 1.0 },
        },
    });
    var q = freeState(.{}, .{});
    q[7] = 2.5;
    const u: [7]f64 = .{ 0, 0, 0, 0, 0, 0, 1.0 };
    var kinematics: Kinematics = undefined;

    evaluate(&topology, &q, &u, &kinematics);
    try expectVec(.{ .x = 2.5, .y = 0.0, .z = 0.0 }, kinematics.joint_transform[1].translation);
    try expectMotion(.{ .linear = .{ .x = 1.0 } }, kinematics.joint_motion[1]);
    try expectMotion(kinematics.joint_motion[1], kinematics.body_velocity[2]);
}

test "spherical joint uses body-frame angular velocity" {
    const topology = makeTopology(&.{
        .{ .name = "world" },
        .{ .name = "chassis", .inertia = solid(2.0) },
        .{ .name = "wrist", .inertia = solid(1.0) },
    }, &.{
        freeRoot(),
        .{
            .name = "wrist_joint",
            .kind = .spherical,
            .mode = .free,
            .parent = 1,
            .child = 2,
        },
    });
    var q = freeState(.{}, .{});
    const attitude = Quat.fromEuler(0.1, 0.2, -0.3);
    writeQuat(&q, 7, attitude);
    const u: [9]f64 = .{ 0, 0, 0, 0, 0, 0, 0.2, -0.4, 0.6 };
    var kinematics: Kinematics = undefined;

    evaluate(&topology, &q, &u, &kinematics);
    try expectRotation(attitude.toRotation(), kinematics.joint_transform[1].rotation);
    try expectMotion(.{ .angular = .{
        .x = u[6],
        .y = u[7],
        .z = u[8],
    } }, kinematics.body_velocity[2]);
}

test "welded frame transform composes body and fixed-chain transforms" {
    const topology = makeTopology(&.{
        .{ .name = "world" },
        .{ .name = "chassis", .inertia = solid(2.0) },
        .{ .name = "wing" },
    }, &.{
        freeRoot(),
        .{
            .name = "wing_weld",
            .kind = .fixed,
            .mode = .fixed,
            .parent = 1,
            .child = 2,
            .parent_from_child = translation(1.0, 2.0, -0.5),
        },
    });
    const q = freeState(.{ .x = 3.0, .y = 0.0, .z = 0.0 }, .{});
    const u: [6]f64 = .{ 0, 0, 0, 0, 0, 0 };
    var kinematics: Kinematics = undefined;
    evaluate(&topology, &q, &u, &kinematics);

    const expected = Transform.compose(kinematics.world_from_body[1], .{
        .translation = .{ .x = 1.0, .y = 2.0, .z = -0.5 },
    });
    const actual = worldFromFrame(&topology, &kinematics, 2);
    try expectVec(expected.translation, actual.translation);
    try expectRotation(expected.rotation, actual.rotation);
}

test "body velocities equal their Jacobian times u" {
    const topology = makeTopology(&.{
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
            .mode = .free,
            .parent = 2,
            .child = 3,
            .axis_child = .{ .x = 1.0 },
        },
    });
    const attitude = Quat.fromEuler(0.2, 0.3, -0.4);
    var q = freeState(.{ .x = 1.0, .y = 2.0, .z = 3.0 }, attitude);
    q[7] = 0.4;
    q[8] = 2.0;
    const u: [8]f64 = .{ 0.3, -0.2, 0.5, 0.1, -0.4, 0.6, 0.7, -0.8 };
    var kinematics: Kinematics = undefined;

    evaluate(&topology, &q, &u, &kinematics);
    for (1..topology.n_bodies) |body_i| {
        const body: topology_mod.BodyIndex = @intCast(body_i);
        try expectMotion(kinematics.body_velocity[body], jacobianMotion(&kinematics, body, &u));
    }
}

test "wrench projection produces generalized forces" {
    const topology = freeTopology();
    const q = freeState(.{}, .{});
    const u: [6]f64 = .{ 0, 0, 0, 0, 0, 0 };
    var kinematics: Kinematics = undefined;
    var tau: [6]f64 = @splat(0.0);
    evaluate(&topology, &q, &u, &kinematics);

    projectWrench(&topology, &kinematics, 1, .{
        .force = .{ .x = 1.0, .y = 2.0, .z = 3.0 },
        .moment = .{ .x = 4.0, .y = 5.0, .z = 6.0 },
    }, &tau);
    for (0..6) |i| {
        const expected: f64 = @floatFromInt(i + 1);
        try std.testing.expectApproxEqAbs(expected, tau[i], tolerance);
    }
}

test "wrench at a welded frame shifts its moment into the body" {
    const topology = makeTopology(&.{
        .{ .name = "world" },
        .{ .name = "chassis", .inertia = solid(2.0) },
        .{ .name = "sensor" },
    }, &.{
        freeRoot(),
        .{
            .name = "sensor_mount",
            .kind = .fixed,
            .mode = .fixed,
            .parent = 1,
            .child = 2,
            .parent_from_child = translation(0.0, 1.0, 0.0),
        },
    });
    const q = freeState(.{}, .{});
    const u: [6]f64 = .{ 0, 0, 0, 0, 0, 0 };
    var kinematics: Kinematics = undefined;
    var tau: [6]f64 = @splat(0.0);
    evaluate(&topology, &q, &u, &kinematics);

    projectWrench(&topology, &kinematics, 2, .{
        .force = .{ .x = 1.0 },
    }, &tau);
    try expectVec(.{ .x = 1.0, .y = 0.0, .z = 0.0 }, .{
        .x = tau[0],
        .y = tau[1],
        .z = tau[2],
    });
    try expectVec(.{ .x = 0.0, .y = 0.0, .z = -1.0 }, .{
        .x = tau[3],
        .y = tau[4],
        .z = tau[5],
    });
}

test "revolute projection selects the axis torque" {
    const topology = makeTopology(&.{
        .{ .name = "world" },
        .{ .name = "chassis", .inertia = solid(2.0) },
        .{ .name = "motor", .inertia = pointAt(1.0, 0.0, 0.5, 0.0) },
    }, &.{
        freeRoot(),
        .{
            .name = "tilt",
            .kind = .revolute,
            .mode = .free,
            .parent = 1,
            .child = 2,
            .axis_child = .{ .z = 1.0 },
        },
    });
    const q = freeState(.{}, .{});
    const u: [7]f64 = .{ 0, 0, 0, 0, 0, 0, 0 };
    var kinematics: Kinematics = undefined;
    evaluate(&topology, &q, &u, &kinematics);

    var off_axis: [7]f64 = @splat(0.0);
    projectWrench(&topology, &kinematics, 2, .{
        .moment = .{ .x = 5.0 },
    }, &off_axis);
    try std.testing.expectApproxEqAbs(0.0, off_axis[6], tolerance);

    var on_axis: [7]f64 = @splat(0.0);
    projectWrench(&topology, &kinematics, 2, .{
        .moment = .{ .z = 5.0 },
    }, &on_axis);
    try std.testing.expectApproxEqAbs(5.0, on_axis[6], tolerance);
}

test "state validation rejects malformed q and u" {
    const topology = makeTopology(&.{
        .{ .name = "world" },
        .{ .name = "body", .inertia = solid(2.0) },
    }, &.{freeRoot()});
    const q = freeState(.{}, .{});
    const u: [6]f64 = .{ 0, 0, 0, 0, 0, 0 };

    try std.testing.expectEqual(StateCode.q_too_short, validateState(&topology, q[0..6], &u).?);
    try std.testing.expectEqual(StateCode.u_too_short, validateState(&topology, &q, u[0..5]).?);

    var bad_q = q;
    bad_q[0] = std.math.inf(f64);
    try std.testing.expectEqual(StateCode.non_finite_q, validateState(&topology, &bad_q, &u).?);

    var bad_u = u;
    bad_u[1] = std.math.nan(f64);
    try std.testing.expectEqual(StateCode.non_finite_u, validateState(&topology, &q, &bad_u).?);

    bad_q = q;
    bad_q[3] = 0.0;
    bad_q[4] = 0.0;
    bad_q[5] = 0.0;
    bad_q[6] = 0.0;
    const state = validateState(&topology, &bad_q, &u).?;
    try std.testing.expectEqual(StateCode.invalid_quaternion, state);
}

test "non-unit quaternion is normalized on use without mutating q" {
    const topology = freeTopology();
    var q = freeState(.{}, .{});
    q[3] *= 1.05;
    q[4] *= 1.05;
    q[5] *= 1.05;
    q[6] *= 1.05;
    const original = q;
    const attitude = Quat.normalized(readQuat(&q, 3)).?;
    const u: [6]f64 = .{ 0, 0, 0, 0, 0, 0 };
    var kinematics: Kinematics = undefined;

    evaluate(&topology, &q, &u, &kinematics);
    try expectRotation(attitude.toRotation(), kinematics.world_from_body[1].rotation);
    try std.testing.expectEqualSlices(f64, &original, &q);
}
