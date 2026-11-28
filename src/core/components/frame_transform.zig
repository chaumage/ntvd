//! Frame transform: expresses a vector or a wrench in another frame.
//!
//! Generated/compiled nodes. Supports static transforms and dynamic transforms driven by a
//! quaternion signal (from a frame sensor).

const std = @import("std");
const base = @import("base");
const contract = @import("contract.zig");

pub const Mode = enum { rotate, mount };
pub const Dynamic = enum { none, direct, conjugate };

/// The transform an instance applies. Resolved at compile time, except optional dynamic quat.
pub const Apply = struct {
    mode: Mode,
    pre: base.Quat = .{},
    post: base.Quat = .{},
    dynamic: Dynamic = .none,
    /// Multibody frame whose world attitude drives `dynamic`; filled by plan before eval.
    frame: ?u16 = null,
    /// Position of the source origin in destination coordinates; used by `mount`.
    r: base.Vec3 = .{},

    pub fn validate(self: *const Apply) contract.ParamCheck {
        if (!self.pre.isFinite() or !self.post.isFinite()) return "rotation must be finite";
        if (base.Quat.normalized(self.pre) == null) return "pre-rotation must be non-zero";
        if (base.Quat.normalized(self.post) == null) return "post-rotation must be non-zero";
        if (!self.r.isFinite()) return "offset must be finite";
        return null;
    }

    pub fn outputs(
        self: *const Apply,
        u: Model.In,
        ctx: contract.Context,
    ) contract.Evaluated(Model.Out) {
        _ = ctx;
        contract.assertFiniteFields(u);
        const mid = switch (self.dynamic) {
            .none => base.Quat.identity,
            .direct => base.Quat.normalized(u.q) orelse base.Quat.identity,
            .conjugate => base.Quat.conjugate(base.Quat.normalized(u.q) orelse base.Quat.identity),
        };
        const q = self.pre.mul(mid).mul(self.post);
        return switch (self.mode) {
            .rotate => .{ .value = .{ .v = q.rotate(u.v) } },
            .mount => blk: {
                const force = q.rotate(u.wrench.force);
                const moment = q.rotate(u.wrench.moment).add(self.r.cross(force));
                break :blk .{ .value = .{ .wrench = .{ .force = force, .moment = moment } } };
            },
        };
    }
};

pub const Model = union(enum) {
    apply: Apply,

    pub const In = struct {
        v: base.Vec3 = .{},
        q: base.Quat = .{},
        wrench: base.Wrench = .{},
    };
    pub const Out = struct {
        v: base.Vec3 = .{},
        wrench: base.Wrench = .{},
    };

    pub const signature = contract.signature(Model, .{
        .in = .{
            .v = contract.vec3(base.dim.length, .scalar, .local),
            .q = contract.quat(.world),
            .wrench = contract.wrench(.local),
        },
        .in_sum = .{ .v = true, .q = true, .wrench = true },
        .out = .{
            .v = contract.vec3(base.dim.length, .scalar, .local),
            .wrench = contract.wrench(.local),
        },
    });

    pub fn validate(self: *const Model) contract.ParamCheck {
        return switch (self.*) {
            inline else => |*m| m.validate(),
        };
    }

    pub fn outputs(
        self: *const Model,
        u: In,
        ctx: contract.Context,
    ) contract.Evaluated(Out) {
        return switch (self.*) {
            inline else => |*m| m.outputs(u, ctx),
        };
    }
};

// ---------------------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------------------

fn expectVec(expected: base.Vec3, actual: base.Vec3) !void {
    try std.testing.expectApproxEqAbs(expected.x, actual.x, 1.0e-12);
    try std.testing.expectApproxEqAbs(expected.y, actual.y, 1.0e-12);
    try std.testing.expectApproxEqAbs(expected.z, actual.z, 1.0e-12);
}

test "rotate applies the pre-rotation to a vector" {
    const m: Model = .{ .apply = .{
        .mode = .rotate,
        .pre = base.Quat.fromEuler(0.0, 0.0, std.math.pi / 2.0),
    } };
    const r = m.outputs(.{ .v = .{ .x = 1.0 } }, .{});
    try expectVec(.{ .y = 1.0 }, r.value.v);
    try std.testing.expectEqual(base.Validity.valid, r.validity);
}

test "static rotation composes pre and post" {
    const yaw = base.Quat.fromEuler(0.0, 0.0, std.math.pi / 2.0);
    const m: Model = .{ .apply = .{ .mode = .rotate, .pre = yaw } };
    try expectVec(.{ .y = 1.0 }, m.outputs(.{ .v = .{ .x = 1.0 } }, .{}).value.v);
}

test "mount rotates the force and translates the moment by r cross F" {
    // A local +x force under a 90 degree yaw becomes body +y. At r = (0, 0, -0.4),
    // r x F = (0.8, 0, 0): a force above the origin pitches the body.
    const m: Model = .{ .apply = .{
        .mode = .mount,
        .pre = base.Quat.fromEuler(0.0, 0.0, std.math.pi / 2.0),
        .r = .{ .z = -0.4 },
    } };
    const r = m.outputs(.{ .wrench = .{ .force = .{ .x = 2.0 } } }, .{});
    try expectVec(.{ .y = 2.0 }, r.value.wrench.force);
    try expectVec(.{ .x = 0.8 }, r.value.wrench.moment);
}

test "transform parameters are validated" {
    const ok: Apply = .{ .mode = .rotate };
    try std.testing.expectEqual(@as(contract.ParamCheck, null), ok.validate());
    const zero_q: Apply = .{ .mode = .rotate, .pre = .{ .w = 0.0 } };
    try std.testing.expect(zero_q.validate() != null);
    const bad_offset: Apply = .{ .mode = .mount, .r = .{ .x = std.math.nan(f64) } };
    try std.testing.expect(bad_offset.validate() != null);
}

test "frame transform honors the component contract" {
    contract.assertKind(Model);
    var rng = base.Rng.init(61);
    const models = [_]Model{
        .{ .apply = .{ .mode = .rotate, .pre = base.Quat.fromEuler(0.1, 0.0, 0.3) } },
        .{ .apply = .{
            .mode = .mount,
            .pre = base.Quat.fromEuler(0.1, -0.2, 0.3),
            .r = .{ .x = 0.3, .z = -0.4 },
        } },
    };
    for (&models) |*m| try contract.expectKindContract(Model, m, &rng, 500);
}
