//! Spatial algebra on statically sized 6D vectors and rigid transforms.
//!
//! Block order is linear/force first, angular/moment second. This matches `base.Wrench` and
//! makes the power inner product `force . linear + moment . angular`. A `Transform` maps child
//! coordinates into parent coordinates: its rotation maps child axes to parent axes, and its
//! translation is the child origin expressed in parent coordinates.
//!
//! The convention is linear-first, while many Featherstone texts are angular-first. The
//! equations are the same after swapping block order; do not mix the two in one expression.

const std = @import("std");
const base = @import("base");

pub const Vec3 = base.Vec3;
pub const Rotation = base.Rotation;

pub const Mat3 = [3][3]f64;
pub const Mat6 = [6][6]f64;

const tolerance = 1.0e-12;

/// `skew(v) * a = v cross a`.
pub fn skew(v: Vec3) Mat3 {
    return .{
        .{ 0.0, -v.z, v.y },
        .{ v.z, 0.0, -v.x },
        .{ -v.y, v.x, 0.0 },
    };
}

pub fn mat3MulVec(m: Mat3, v: Vec3) Vec3 {
    return .{
        .x = m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
        .y = m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
        .z = m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z,
    };
}

pub fn mat3Transpose(m: Mat3) Mat3 {
    return .{
        .{ m[0][0], m[1][0], m[2][0] },
        .{ m[0][1], m[1][1], m[2][1] },
        .{ m[0][2], m[1][2], m[2][2] },
    };
}

pub fn mat3Identity() Mat3 {
    return .{
        .{ 1.0, 0.0, 0.0 },
        .{ 0.0, 1.0, 0.0 },
        .{ 0.0, 0.0, 1.0 },
    };
}

pub fn mat3Zero() Mat3 {
    return @splat(@splat(0.0));
}

pub fn mat3Add(a: Mat3, b: Mat3) Mat3 {
    return mat3Map2(a, b, add2);
}

pub fn mat3Sub(a: Mat3, b: Mat3) Mat3 {
    return mat3Map2(a, b, sub2);
}

pub fn mat3Scale(a: Mat3, k: f64) Mat3 {
    var out: Mat3 = undefined;
    for (0..3) |i| {
        for (0..3) |j| out[i][j] = a[i][j] * k;
    }
    return out;
}

pub fn mat6FromBlocks(m00: Mat3, m01: Mat3, m10: Mat3, m11: Mat3) Mat6 {
    var out: Mat6 = undefined;
    for (0..3) |i| {
        for (0..3) |j| {
            out[i][j] = m00[i][j];
            out[i][j + 3] = m01[i][j];
            out[i + 3][j] = m10[i][j];
            out[i + 3][j + 3] = m11[i][j];
        }
    }
    return out;
}

pub fn mat6MulVec(m: Mat6, v: [6]f64) [6]f64 {
    var out: [6]f64 = undefined;
    for (0..6) |i| {
        var sum: f64 = 0.0;
        for (0..6) |j| sum += m[i][j] * v[j];
        out[i] = sum;
    }
    return out;
}

/// A spatial velocity or spatial acceleration in linear-first order.
///
/// For velocity, `linear` is the linear velocity of the frame origin expressed in that frame.
/// For acceleration, `linear` is the spatial linear component; use `classicAcceleration` when
/// the ordinary acceleration of the origin is needed.
pub const Motion6 = struct {
    linear: Vec3 = .{},
    angular: Vec3 = .{},

    pub const zero: Motion6 = .{};

    pub fn add(a: Motion6, b: Motion6) Motion6 {
        return .{ .linear = a.linear.add(b.linear), .angular = a.angular.add(b.angular) };
    }

    pub fn sub(a: Motion6, b: Motion6) Motion6 {
        return .{ .linear = a.linear.sub(b.linear), .angular = a.angular.sub(b.angular) };
    }

    pub fn scale(a: Motion6, k: f64) Motion6 {
        return .{ .linear = a.linear.scale(k), .angular = a.angular.scale(k) };
    }

    pub fn isFinite(a: Motion6) bool {
        return a.linear.isFinite() and a.angular.isFinite();
    }
};

/// A spatial wrench in linear-first order. Equivalent to `base.Wrench`.
pub const Wrench6 = struct {
    force: Vec3 = .{},
    moment: Vec3 = .{},

    pub const zero: Wrench6 = .{};

    pub fn fromBase(w: base.Wrench) Wrench6 {
        return .{ .force = w.force, .moment = w.moment };
    }

    pub fn toBase(self: Wrench6) base.Wrench {
        return .{ .force = self.force, .moment = self.moment };
    }

    pub fn add(a: Wrench6, b: Wrench6) Wrench6 {
        return .{ .force = a.force.add(b.force), .moment = a.moment.add(b.moment) };
    }

    pub fn sub(a: Wrench6, b: Wrench6) Wrench6 {
        return .{ .force = a.force.sub(b.force), .moment = a.moment.sub(b.moment) };
    }

    pub fn scale(a: Wrench6, k: f64) Wrench6 {
        return .{ .force = a.force.scale(k), .moment = a.moment.scale(k) };
    }

    pub fn isFinite(a: Wrench6) bool {
        return a.force.isFinite() and a.moment.isFinite();
    }
};

/// Instantaneous power of `w` acting through motion `v`.
pub fn power(w: Wrench6, v: Motion6) f64 {
    return w.force.dot(v.linear) + w.moment.dot(v.angular);
}

/// Wrench produced by `force` applied at `point`, both in the same frame.
pub fn forceWrenchAt(force: Vec3, point: Vec3) Wrench6 {
    return .{ .force = force, .moment = point.cross(force) };
}

/// A rigid transform from child coordinates to parent coordinates.
pub const Transform = struct {
    rotation: Rotation = .identity,
    translation: Vec3 = .{},

    pub const identity: Transform = .{};

    pub fn fromPlacement(p: base.Placement) Transform {
        return .{ .rotation = p.rotation(), .translation = p.position };
    }

    pub fn compose(parent_from_child: Transform, child_from_grandchild: Transform) Transform {
        return .{
            .rotation = parent_from_child.rotation.mul(child_from_grandchild.rotation),
            .translation = parent_from_child.translation.add(
                parent_from_child.rotation.apply(child_from_grandchild.translation),
            ),
        };
    }

    pub fn inverse(self: Transform) Transform {
        const r_t = self.rotation.transpose();
        return .{ .rotation = r_t, .translation = r_t.apply(self.translation.scale(-1.0)) };
    }

    pub fn applyPoint(self: Transform, point: Vec3) Vec3 {
        return self.rotation.apply(point).add(self.translation);
    }

    pub fn applyDirection(self: Transform, direction: Vec3) Vec3 {
        return self.rotation.apply(direction);
    }

    pub fn transformMotion(self: Transform, motion: Motion6) Motion6 {
        const angular = self.rotation.apply(motion.angular);
        const linear = self.rotation.apply(motion.linear).add(self.translation.cross(angular));
        return .{ .linear = linear, .angular = angular };
    }

    pub fn transformWrench(self: Transform, wrench: Wrench6) Wrench6 {
        const force = self.rotation.apply(wrench.force);
        const moment = self.rotation.apply(wrench.moment).add(self.translation.cross(force));
        return .{ .force = force, .moment = moment };
    }

    pub fn motionMatrix(self: Transform) Mat6 {
        const r = mat3FromRotation(self.rotation);
        const shift = mat3Mul(skew(self.translation), r);
        return mat6FromBlocks(r, shift, mat3Zero(), r);
    }

    pub fn wrenchMatrix(self: Transform) Mat6 {
        const r = mat3FromRotation(self.rotation);
        const shift = mat3Mul(skew(self.translation), r);
        return mat6FromBlocks(r, mat3Zero(), shift, r);
    }

    pub fn isFinite(self: Transform) bool {
        return self.rotation.isFinite() and self.translation.isFinite();
    }
};

/// Spatial cross product of two motion vectors. `crossMotion(v, v)` is zero.
pub fn crossMotion(a: Motion6, b: Motion6) Motion6 {
    return .{
        .linear = a.angular.cross(b.linear).add(a.linear.cross(b.angular)),
        .angular = a.angular.cross(b.angular),
    };
}

/// Dual spatial cross product of motion `v` acting on wrench `w`.
pub fn crossWrench(v: Motion6, w: Wrench6) Wrench6 {
    return .{
        .force = v.angular.cross(w.force),
        .moment = v.linear.cross(w.force).add(v.angular.cross(w.moment)),
    };
}

pub fn crossMotionMatrix(v: Motion6) Mat6 {
    const omega = skew(v.angular);
    const linear = skew(v.linear);
    return mat6FromBlocks(omega, linear, mat3Zero(), omega);
}

pub fn crossWrenchMatrix(v: Motion6) Mat6 {
    const omega = skew(v.angular);
    const linear = skew(v.linear);
    return mat6FromBlocks(omega, mat3Zero(), linear, omega);
}

/// Classical acceleration of the frame origin, from spatial velocity and acceleration.
pub fn classicAcceleration(v: Motion6, a: Motion6) Vec3 {
    return a.linear.add(v.angular.cross(v.linear));
}

/// Classical acceleration of a point at `offset` in the frame's coordinates.
pub fn pointAcceleration(v: Motion6, a: Motion6, offset: Vec3) Vec3 {
    const origin = classicAcceleration(v, a);
    const tangential = a.angular.cross(offset);
    const centrifugal = v.angular.cross(v.angular.cross(offset));
    return origin.add(tangential).add(centrifugal);
}

pub fn mat3FromRotation(r: Rotation) Mat3 {
    return .{
        r.m[0..3].*,
        r.m[3..6].*,
        r.m[6..9].*,
    };
}

pub fn mat3Mul(a: Mat3, b: Mat3) Mat3 {
    var out: Mat3 = undefined;
    for (0..3) |i| {
        for (0..3) |j| {
            var sum: f64 = 0.0;
            for (0..3) |k| sum += a[i][k] * b[k][j];
            out[i][j] = sum;
        }
    }
    return out;
}

fn mat3Map2(a: Mat3, b: Mat3, comptime f: fn (f64, f64) f64) Mat3 {
    var out: Mat3 = undefined;
    for (0..3) |i| {
        for (0..3) |j| out[i][j] = f(a[i][j], b[i][j]);
    }
    return out;
}

fn add2(a: f64, b: f64) f64 {
    return a + b;
}

fn sub2(a: f64, b: f64) f64 {
    return a - b;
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

fn expectWrench(expected: Wrench6, actual: Wrench6) !void {
    try expectVec(expected.force, actual.force);
    try expectVec(expected.moment, actual.moment);
}

fn expectF64Array(expected: []const f64, actual: []const f64) !void {
    try std.testing.expectEqual(expected.len, actual.len);
    for (expected, actual) |e, a| try std.testing.expectApproxEqAbs(e, a, tolerance);
}

fn motionArray(m: Motion6) [6]f64 {
    return .{ m.linear.x, m.linear.y, m.linear.z, m.angular.x, m.angular.y, m.angular.z };
}

fn wrenchArray(w: Wrench6) [6]f64 {
    return .{ w.force.x, w.force.y, w.force.z, w.moment.x, w.moment.y, w.moment.z };
}

fn sampleTransform() Transform {
    return .{
        .rotation = base.Quat.fromEuler(0.3, -0.4, 1.2).toRotation(),
        .translation = .{ .x = 0.5, .y = -0.2, .z = 1.3 },
    };
}

fn sampleMotion() Motion6 {
    return .{
        .linear = .{ .x = 1.0, .y = -2.0, .z = 0.5 },
        .angular = .{ .x = 0.2, .y = 1.5, .z = -0.7 },
    };
}

fn sampleWrench() Wrench6 {
    return .{
        .force = .{ .x = -3.0, .y = 0.25, .z = 2.0 },
        .moment = .{ .x = 0.8, .y = -1.2, .z = 0.4 },
    };
}

test "skew: matrix multiplication is the cross product" {
    const v: Vec3 = .{ .x = 1.0, .y = -2.0, .z = 3.0 };
    const a: Vec3 = .{ .x = 4.0, .y = 5.0, .z = -6.0 };
    const sk = skew(v);
    const tr = mat3Transpose(sk);
    try expectVec(v.cross(a), mat3MulVec(sk, a));
    for (0..3) |i| {
        for (0..3) |j| try std.testing.expectApproxEqAbs(-sk[i][j], tr[i][j], tolerance);
    }
}

test "Transform: identity leaves points, directions, motion and wrench unchanged" {
    const point: Vec3 = .{ .x = 1.0, .y = 2.0, .z = 3.0 };
    const motion = sampleMotion();
    const wrench = sampleWrench();
    try expectVec(point, Transform.identity.applyPoint(point));
    try expectVec(point, Transform.identity.applyDirection(point));
    try expectMotion(motion, Transform.identity.transformMotion(motion));
    try expectWrench(wrench, Transform.identity.transformWrench(wrench));
}

test "Transform: inverse and composition round-trip" {
    const a = sampleTransform();
    const b = Transform{
        .rotation = base.Quat.fromEuler(-0.5, 0.8, 0.1).toRotation(),
        .translation = .{ .x = -1.0, .y = 0.7, .z = 0.2 },
    };
    const c = Transform{
        .rotation = base.Quat.fromEuler(0.9, 0.0, -0.3).toRotation(),
        .translation = .{ .x = 0.4, .y = 1.1, .z = -0.6 },
    };
    const left = Transform.compose(Transform.compose(a, b), c);
    const right = Transform.compose(a, Transform.compose(b, c));
    try expectF64Array(&left.rotation.m, &right.rotation.m);
    try expectVec(left.translation, right.translation);

    const round_trip = Transform.compose(a, a.inverse());
    const identity = Transform.identity;
    try expectF64Array(&identity.rotation.m, &round_trip.rotation.m);
    try expectVec(Vec3.zero, round_trip.translation);
}

test "Transform: motion shift gives the velocity at the parent origin" {
    const yaw = base.Quat.fromEuler(0.0, 0.0, std.math.pi / 2.0);
    const t = Transform{
        .rotation = yaw.toRotation(),
        .translation = .{ .x = 1.0, .y = 0.0, .z = 0.0 },
    };
    const child = Motion6{
        .linear = .{ .x = 1.0, .y = 0.0, .z = 0.0 },
        .angular = .{ .x = 0.0, .y = 0.0, .z = 1.0 },
    };
    const parent = t.transformMotion(child);
    try expectVec(Vec3.zero, parent.linear);
    try expectVec(child.angular, parent.angular);
}

test "Transform: wrench shift matches the rigid attachment formula" {
    const t = Transform{ .translation = .{ .x = 0.0, .y = 1.0, .z = 0.0 } };
    const force: Vec3 = .{ .x = 1.0, .y = 0.0, .z = 0.0 };
    const expected: Wrench6 = .{ .force = force, .moment = .{ .z = -1.0 } };
    try expectWrench(expected, t.transformWrench(.{ .force = force }));
    try expectWrench(expected, forceWrenchAt(force, t.translation));
}

test "Transform: wrench and motion matrices reproduce the direct transforms" {
    const t = sampleTransform();
    const motion = sampleMotion();
    const wrench = sampleWrench();
    const expected_motion = motionArray(t.transformMotion(motion));
    const matrix_motion = mat6MulVec(t.motionMatrix(), motionArray(motion));
    const expected_wrench = wrenchArray(t.transformWrench(wrench));
    const matrix_wrench = mat6MulVec(t.wrenchMatrix(), wrenchArray(wrench));
    try expectF64Array(&expected_motion, &matrix_motion);
    try expectF64Array(&expected_wrench, &matrix_wrench);
}

test "power is invariant under a rigid transform" {
    const t = sampleTransform();
    const motion = sampleMotion();
    const wrench = sampleWrench();
    const before = power(wrench, motion);
    const after = power(t.transformWrench(wrench), t.transformMotion(motion));
    try std.testing.expectApproxEqAbs(before, after, tolerance);
}

test "cross: spatial cross of a motion with itself is zero" {
    const v = sampleMotion();
    try expectMotion(Motion6.zero, crossMotion(v, v));
}

test "cross: matrices reproduce the direct spatial cross products" {
    const v = sampleMotion();
    const other = Motion6{
        .linear = .{ .x = -0.5, .y = 2.0, .z = 1.0 },
        .angular = .{ .x = 1.2, .y = -0.3, .z = 0.6 },
    };
    const wrench = sampleWrench();
    const expected_motion = motionArray(crossMotion(v, other));
    const matrix_motion = mat6MulVec(crossMotionMatrix(v), motionArray(other));
    const expected_wrench = wrenchArray(crossWrench(v, wrench));
    const matrix_wrench = mat6MulVec(crossWrenchMatrix(v), wrenchArray(wrench));
    try expectF64Array(&expected_motion, &matrix_motion);
    try expectF64Array(&expected_wrench, &matrix_wrench);
}

test "cross: motion and wrench cross products are reciprocal up to sign" {
    const v = sampleMotion();
    const motion = sampleMotion();
    const wrench = sampleWrench();
    const left = power(wrench, crossMotion(v, motion));
    const right = power(crossWrench(v, wrench), motion);
    try std.testing.expectApproxEqAbs(0.0, left + right, tolerance);
}

test "acceleration: classical and point formulas follow the sign table" {
    const spinning = Motion6{ .angular = .{ .z = 2.0 } };
    const offset: Vec3 = .{ .x = 1.0, .y = 0.0, .z = 0.0 };
    try expectVec(.{ .x = -4.0 }, pointAcceleration(spinning, Motion6.zero, offset));

    const accelerating = Motion6{ .angular = .{ .z = 2.0 } };
    try expectVec(.{ .y = 2.0 }, pointAcceleration(Motion6.zero, accelerating, offset));

    const translating_and_spinning = Motion6{
        .linear = .{ .x = 1.0, .y = 0.0, .z = 0.0 },
        .angular = .{ .z = 2.0 },
    };
    try expectVec(.{ .y = 2.0 }, classicAcceleration(translating_and_spinning, Motion6.zero));
}

test "acceleration: origin acceleration adds to point acceleration" {
    const origin: Vec3 = .{ .x = 1.0, .y = 2.0, .z = 3.0 };
    const a = Motion6{ .linear = origin };
    const offset: Vec3 = .{ .x = 0.5, .y = -1.0, .z = 2.0 };
    try expectVec(origin, classicAcceleration(Motion6.zero, a));
    try expectVec(origin, pointAcceleration(Motion6.zero, a, offset));
}

test "Wrench6: conversion to and from the base wrench is exact" {
    const base_wrench: base.Wrench = .{
        .force = .{ .x = 1.0, .y = 2.0, .z = 3.0 },
        .moment = .{ .x = -4.0, .y = 5.0, .z = -6.0 },
    };
    const converted = Wrench6.fromBase(base_wrench);
    try expectWrench(converted, Wrench6.fromBase(converted.toBase()));
}

test "finite checks reject NaN and infinity" {
    const nan = std.math.nan(f64);
    const inf = std.math.inf(f64);
    const bad_motion = Motion6{ .linear = .{ .x = nan } };
    const bad_wrench = Wrench6{ .moment = .{ .z = inf } };
    const bad_transform = Transform{ .translation = .{ .y = nan } };
    try std.testing.expect(!bad_motion.isFinite());
    try std.testing.expect(!bad_wrench.isFinite());
    try std.testing.expect(!bad_transform.isFinite());
}
