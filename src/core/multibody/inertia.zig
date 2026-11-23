//! Spatial inertia for point masses and rigid bodies.
//!
//! Stored as mass, COM offset and full 3x3 inertia about the COM. The 6x6 matrix uses the same
//! linear-first order as `spatial.zig`:
//!
//!   [ m I,        -m [c]x                         ]
//!   [ m [c]x,      I_C + m (|c|^2 I - c c^T)      ]
//!
//! Point masses are valid with zero rotational inertia about their COM. Rank deficiency is
//! reported by `isRotationallySingular`; it is never repaired with an arbitrary epsilon.

const std = @import("std");
const assert = std.debug.assert;
const base = @import("base");
const spatial = @import("spatial.zig");

const Vec3 = base.Vec3;
const Mat3 = spatial.Mat3;
const Mat6 = spatial.Mat6;
const Transform = spatial.Transform;

const tolerance = 1.0e-12;
const singular_tolerance = 1.0e-12;

pub const SpatialInertia = struct {
    mass_kg: f64,
    com: Vec3 = .{},
    inertia_at_com: Mat3 = spatial.mat3Zero(),

    pub fn fromPointMass(mass_kg: f64, point: Vec3) SpatialInertia {
        const result: SpatialInertia = .{
            .mass_kg = mass_kg,
            .com = point,
        };
        assert(check(result) == .valid);
        return result;
    }

    pub fn fromRigidBody(
        mass_kg: f64,
        com: Vec3,
        inertia_at_com: Mat3,
    ) SpatialInertia {
        const result: SpatialInertia = .{
            .mass_kg = mass_kg,
            .com = com,
            .inertia_at_com = inertia_at_com,
        };
        assert(check(result) == .valid);
        return result;
    }

    pub fn isFinite(self: SpatialInertia) bool {
        if (!std.math.isFinite(self.mass_kg) or !self.com.isFinite()) return false;
        for (self.inertia_at_com) |row| {
            for (row) |value| {
                if (!std.math.isFinite(value)) return false;
            }
        }
        return true;
    }

    pub fn check(self: SpatialInertia) Check {
        if (!self.isFinite()) return .non_finite;
        if (!(self.mass_kg > 0.0)) return .non_positive_mass;
        if (!isSymmetric(self.inertia_at_com)) return .asymmetric_inertia;
        if (!isPositiveSemidefinite(self.inertia_at_com)) return .negative_inertia;
        return .valid;
    }

    pub fn isRotationallySingular(self: SpatialInertia) bool {
        assert(check(self) == .valid);
        const scale = maxAbs3(self.inertia_at_com);
        if (scale == 0.0) return true;
        const det = @abs(determinant3(self.inertia_at_com));
        return det <= singular_tolerance * scale * scale * scale;
    }

    pub fn shiftOrigin(self: SpatialInertia, new_origin_in_self: Vec3) SpatialInertia {
        assert(check(self) == .valid);
        assert(new_origin_in_self.isFinite());
        return .{
            .mass_kg = self.mass_kg,
            .com = self.com.sub(new_origin_in_self),
            .inertia_at_com = self.inertia_at_com,
        };
    }

    pub fn transform(self: SpatialInertia, x: Transform) SpatialInertia {
        assert(check(self) == .valid);
        assert(x.isFinite());
        const r = spatial.mat3FromRotation(x.rotation);
        return .{
            .mass_kg = self.mass_kg,
            .com = x.applyPoint(self.com),
            .inertia_at_com = rotate3(r, self.inertia_at_com),
        };
    }

    pub fn compose(a: SpatialInertia, b: SpatialInertia) SpatialInertia {
        assert(check(a) == .valid);
        assert(check(b) == .valid);
        const mass = a.mass_kg + b.mass_kg;
        assert(std.math.isFinite(mass) and mass > 0.0);
        const weighted = a.com.scale(a.mass_kg).add(b.com.scale(b.mass_kg));
        const com = weighted.scale(1.0 / mass);
        const shift_a = a.com.sub(com);
        const shift_b = b.com.sub(com);
        const inertia = spatial.mat3Add(
            spatial.mat3Add(a.inertia_at_com, parallelAxis(a.mass_kg, shift_a)),
            spatial.mat3Add(b.inertia_at_com, parallelAxis(b.mass_kg, shift_b)),
        );
        const result: SpatialInertia = .{
            .mass_kg = mass,
            .com = com,
            .inertia_at_com = inertia,
        };
        assert(check(result) == .valid);
        return result;
    }

    pub fn matrix(self: SpatialInertia) Mat6 {
        assert(check(self) == .valid);
        const skew_com = spatial.skew(self.com);
        return spatial.mat6FromBlocks(
            spatial.mat3Scale(spatial.mat3Identity(), self.mass_kg),
            spatial.mat3Scale(skew_com, -self.mass_kg),
            spatial.mat3Scale(skew_com, self.mass_kg),
            spatial.mat3Add(self.inertia_at_com, parallelAxis(self.mass_kg, self.com)),
        );
    }

    /// Inertia about a unit axis through `pivot`, both expressed in this frame.
    ///
    /// The axis is normalized internally; it only supplies a direction. This is the scalar used to
    /// validate revolute joints and later to build their joint-space mass-matrix entries.
    pub fn axisInertia(self: SpatialInertia, axis: Vec3, pivot: Vec3) f64 {
        assert(check(self) == .valid);
        assert(axis.isFinite() and pivot.isFinite());
        const n2 = axis.normSquared();
        assert(std.math.isFinite(n2) and n2 > 0.0);
        const unit = axis.scale(1.0 / @sqrt(n2));
        const offset = self.com.sub(pivot);
        const at_pivot = spatial.mat3Add(self.inertia_at_com, parallelAxis(self.mass_kg, offset));
        return unit.dot(spatial.mat3MulVec(at_pivot, unit));
    }
};

pub const Check = enum {
    valid,
    non_finite,
    non_positive_mass,
    asymmetric_inertia,
    negative_inertia,
};

/// Parallel-axis term for mass `mass_kg` at offset `r` from the reference point.
pub fn parallelAxis(mass_kg: f64, r: Vec3) Mat3 {
    const scaled_identity = spatial.mat3Scale(spatial.mat3Identity(), mass_kg * r.normSquared());
    return spatial.mat3Sub(scaled_identity, spatial.mat3Scale(outer(r, r), mass_kg));
}

fn outer(a: Vec3, b: Vec3) Mat3 {
    return .{
        .{ a.x * b.x, a.x * b.y, a.x * b.z },
        .{ a.y * b.x, a.y * b.y, a.y * b.z },
        .{ a.z * b.x, a.z * b.y, a.z * b.z },
    };
}

fn rotate3(r: Mat3, m: Mat3) Mat3 {
    return spatial.mat3Mul(spatial.mat3Mul(r, m), spatial.mat3Transpose(r));
}

fn maxAbs3(m: Mat3) f64 {
    var result: f64 = 0.0;
    for (m) |row| {
        for (row) |value| result = @max(result, @abs(value));
    }
    return result;
}

fn isSymmetric(m: Mat3) bool {
    const tol = tolerance * @max(1.0, maxAbs3(m));
    for (0..3) |i| {
        for (i + 1..3) |j| {
            if (@abs(m[i][j] - m[j][i]) > tol) return false;
        }
    }
    return true;
}

fn determinant3(m: Mat3) f64 {
    return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
        m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
        m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
}

fn isPositiveSemidefinite(m: Mat3) bool {
    const scale = @max(1.0, maxAbs3(m));
    const first = tolerance * scale;
    const second = first * scale;
    const third = second * scale;
    for (0..3) |i| {
        if (m[i][i] < -first) return false;
    }
    for (0..3) |i| {
        for (i + 1..3) |j| {
            const minor = m[i][i] * m[j][j] - m[i][j] * m[i][j];
            if (minor < -second) return false;
        }
    }
    return determinant3(m) >= -third;
}

// ---------------------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------------------

fn expectVec(expected: Vec3, actual: Vec3) !void {
    try std.testing.expectApproxEqAbs(expected.x, actual.x, tolerance);
    try std.testing.expectApproxEqAbs(expected.y, actual.y, tolerance);
    try std.testing.expectApproxEqAbs(expected.z, actual.z, tolerance);
}

fn expectMat3(expected: Mat3, actual: Mat3) !void {
    for (0..3) |i| {
        for (0..3) |j| {
            try std.testing.expectApproxEqAbs(expected[i][j], actual[i][j], tolerance);
        }
    }
}

fn expectMat6(expected: Mat6, actual: Mat6) !void {
    for (0..6) |i| {
        for (0..6) |j| {
            try std.testing.expectApproxEqAbs(expected[i][j], actual[i][j], tolerance);
        }
    }
}

fn expectInertia(expected: SpatialInertia, actual: SpatialInertia) !void {
    try std.testing.expectApproxEqAbs(expected.mass_kg, actual.mass_kg, tolerance);
    try expectVec(expected.com, actual.com);
    try expectMat3(expected.inertia_at_com, actual.inertia_at_com);
}

fn mat6Add(a: Mat6, b: Mat6) Mat6 {
    var out: Mat6 = undefined;
    for (0..6) |i| {
        for (0..6) |j| out[i][j] = a[i][j] + b[i][j];
    }
    return out;
}

fn diag3(a: f64, b: f64, c: f64) Mat3 {
    return .{
        .{ a, 0.0, 0.0 },
        .{ 0.0, b, 0.0 },
        .{ 0.0, 0.0, c },
    };
}

fn motionArray(m: spatial.Motion6) [6]f64 {
    return .{ m.linear.x, m.linear.y, m.linear.z, m.angular.x, m.angular.y, m.angular.z };
}

fn motionFromArray(a: [6]f64) spatial.Motion6 {
    return .{
        .linear = .{ .x = a[0], .y = a[1], .z = a[2] },
        .angular = .{ .x = a[3], .y = a[4], .z = a[5] },
    };
}

fn wrenchArray(w: spatial.Wrench6) [6]f64 {
    return .{ w.force.x, w.force.y, w.force.z, w.moment.x, w.moment.y, w.moment.z };
}

fn wrenchFromArray(a: [6]f64) spatial.Wrench6 {
    return .{
        .force = .{ .x = a[0], .y = a[1], .z = a[2] },
        .moment = .{ .x = a[3], .y = a[4], .z = a[5] },
    };
}

fn sampleTransform() Transform {
    return .{
        .rotation = base.Quat.fromEuler(0.4, -0.2, 1.1).toRotation(),
        .translation = .{ .x = 0.7, .y = -0.3, .z = 1.2 },
    };
}

fn sampleRigid() SpatialInertia {
    return SpatialInertia.fromRigidBody(
        3.0,
        .{ .x = 0.2, .y = -0.4, .z = 0.5 },
        .{
            .{ 2.0, 0.1, -0.2 },
            .{ 0.1, 3.0, 0.3 },
            .{ -0.2, 0.3, 4.0 },
        },
    );
}

test "point mass at origin has zero rotational inertia" {
    const point = SpatialInertia.fromPointMass(2.0, Vec3.zero);
    try std.testing.expectEqual(@as(f64, 2.0), point.mass_kg);
    try expectVec(Vec3.zero, point.com);
    try expectMat3(spatial.mat3Zero(), point.inertia_at_com);
    try expectMat6(spatial.mat6FromBlocks(
        diag3(2.0, 2.0, 2.0),
        spatial.mat3Zero(),
        spatial.mat3Zero(),
        spatial.mat3Zero(),
    ), point.matrix());
}

test "point mass matrix uses the parallel-axis and skew blocks" {
    const c: Vec3 = .{ .x = 1.0, .y = 2.0, .z = -0.5 };
    const point = SpatialInertia.fromPointMass(4.0, c);
    const expected = spatial.mat6FromBlocks(
        diag3(4.0, 4.0, 4.0),
        spatial.mat3Scale(spatial.skew(c), -4.0),
        spatial.mat3Scale(spatial.skew(c), 4.0),
        parallelAxis(4.0, c),
    );
    try expectMat6(expected, point.matrix());
}

test "spatial inertia matrix is symmetric" {
    const matrix = sampleRigid().matrix();
    for (0..6) |i| {
        for (i + 1..6) |j| {
            try std.testing.expectApproxEqAbs(matrix[i][j], matrix[j][i], tolerance);
        }
    }
}

test "transform moves COM and rotates inertia" {
    const x = sampleTransform();
    const body = sampleRigid();
    const moved = body.transform(x);
    const r = spatial.mat3FromRotation(x.rotation);
    const expected_inertia = spatial.mat3Mul(
        spatial.mat3Mul(r, body.inertia_at_com),
        spatial.mat3Transpose(r),
    );
    try std.testing.expectApproxEqAbs(body.mass_kg, moved.mass_kg, tolerance);
    try expectVec(x.applyPoint(body.com), moved.com);
    try expectMat3(expected_inertia, moved.inertia_at_com);
}

test "transform matrix is covariant" {
    const x = sampleTransform();
    const body = sampleRigid();
    const moved = body.transform(x);
    const motion: spatial.Motion6 = .{
        .linear = .{ .x = 1.0, .y = -2.0, .z = 0.5 },
        .angular = .{ .x = 0.3, .y = 0.8, .z = -0.6 },
    };
    const child_wrench = spatial.mat6MulVec(body.matrix(), motionArray(motion));
    const parent_motion = motionArray(x.transformMotion(motion));
    const parent_wrench = spatial.mat6MulVec(moved.matrix(), parent_motion);
    const expected = wrenchArray(x.transformWrench(wrenchFromArray(child_wrench)));
    try std.testing.expectApproxEqAbs(expected[0], parent_wrench[0], tolerance);
    try std.testing.expectApproxEqAbs(expected[1], parent_wrench[1], tolerance);
    try std.testing.expectApproxEqAbs(expected[2], parent_wrench[2], tolerance);
    try std.testing.expectApproxEqAbs(expected[3], parent_wrench[3], tolerance);
    try std.testing.expectApproxEqAbs(expected[4], parent_wrench[4], tolerance);
    try std.testing.expectApproxEqAbs(expected[5], parent_wrench[5], tolerance);
}

test "shift origin moves COM only" {
    const body = sampleRigid();
    const origin: Vec3 = .{ .x = 0.5, .y = -1.0, .z = 2.0 };
    const shifted = body.shiftOrigin(origin);
    try std.testing.expectApproxEqAbs(body.mass_kg, shifted.mass_kg, tolerance);
    try expectVec(body.com.sub(origin), shifted.com);
    try expectMat3(body.inertia_at_com, shifted.inertia_at_com);
}

test "composition of two equal point masses has the midpoint COM" {
    const left = SpatialInertia.fromPointMass(2.0, .{ .x = -3.0 });
    const right = SpatialInertia.fromPointMass(2.0, .{ .x = 3.0 });
    const combined = SpatialInertia.compose(left, right);
    try std.testing.expectApproxEqAbs(@as(f64, 4.0), combined.mass_kg, tolerance);
    try expectVec(Vec3.zero, combined.com);
    try expectMat3(diag3(0.0, 36.0, 36.0), combined.inertia_at_com);
}

test "composed matrix equals the sum of source matrices" {
    const a = sampleRigid();
    const b = SpatialInertia.fromPointMass(1.5, .{ .x = -0.8, .y = 0.4, .z = 0.2 });
    const combined = SpatialInertia.compose(a, b);
    try expectMat6(mat6Add(a.matrix(), b.matrix()), combined.matrix());
}

test "composition commutes with a common transform" {
    const x = sampleTransform();
    const a = sampleRigid();
    const b = SpatialInertia.fromPointMass(1.5, .{ .x = 0.4, .y = -0.7, .z = 0.1 });
    const direct = SpatialInertia.compose(a, b).transform(x);
    const transformed = SpatialInertia.compose(a.transform(x), b.transform(x));
    try expectInertia(direct, transformed);
}

test "validation rejects malformed inertia" {
    const nan = std.math.nan(f64);
    const bad_mass: SpatialInertia = .{ .mass_kg = 0.0 };
    const bad_finite: SpatialInertia = .{ .mass_kg = nan };
    var asymmetric = sampleRigid();
    asymmetric.inertia_at_com[0][1] += 0.25;
    const negative: SpatialInertia = .{
        .mass_kg = 1.0,
        .inertia_at_com = diag3(-1.0, 2.0, 3.0),
    };
    try std.testing.expectEqual(Check.non_positive_mass, bad_mass.check());
    try std.testing.expectEqual(Check.non_finite, bad_finite.check());
    try std.testing.expectEqual(Check.asymmetric_inertia, asymmetric.check());
    try std.testing.expectEqual(Check.negative_inertia, negative.check());
}

test "singularity detection distinguishes point, collinear and spatial clusters" {
    const point = SpatialInertia.fromPointMass(1.0, Vec3.zero);
    const left = SpatialInertia.fromPointMass(1.0, .{ .x = -1.0 });
    const right = SpatialInertia.fromPointMass(1.0, .{ .x = 1.0 });
    const line = SpatialInertia.compose(left, right);
    const px = SpatialInertia.fromPointMass(1.0, .{ .x = 1.0 });
    const py = SpatialInertia.fromPointMass(1.0, .{ .y = 1.0 });
    const pz = SpatialInertia.fromPointMass(1.0, .{ .z = 1.0 });
    const spatial_cluster = SpatialInertia.compose(SpatialInertia.compose(px, py), pz);
    try std.testing.expect(point.isRotationallySingular());
    try std.testing.expect(line.isRotationallySingular());
    try std.testing.expect(!spatial_cluster.isRotationallySingular());
}

test "axis inertia follows the parallel-axis theorem" {
    const point = SpatialInertia.fromPointMass(2.0, .{ .x = 1.0, .y = 3.0 });
    try std.testing.expectApproxEqAbs(
        18.0,
        point.axisInertia(.{ .x = 1.0 }, Vec3.zero),
        tolerance,
    );
    try std.testing.expectApproxEqAbs(
        18.0,
        point.axisInertia(.{ .x = 2.0 }, Vec3.zero),
        tolerance,
    );
    try std.testing.expectApproxEqAbs(
        2.0,
        point.axisInertia(.{ .y = 1.0 }, Vec3.zero),
        tolerance,
    );
    try std.testing.expectApproxEqAbs(
        0.0,
        point.axisInertia(.{ .x = 1.0 }, .{ .x = 1.0, .y = 3.0 }),
        tolerance,
    );
}
