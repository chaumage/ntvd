//! Frame-driven flow supply: builds a local airflow field from frame kinematics.
//!
//! Inputs are frame-local linear velocity and angular rate (from a frame sensor),
//! plus atmosphere scalars. Compile-time placement shifts/rates the field to the
//! consumer origin. Output is a local `Airflow`.

const std = @import("std");
const base = @import("base");
const contract = @import("contract.zig");

pub const Apply = struct {
    placement: base.Placement = .{},

    pub fn validate(self: *const Apply) contract.ParamCheck {
        if (!self.placement.isFinite()) return "flow supply placement must be finite";
        return null;
    }

    pub fn outputs(
        self: *const Apply,
        u: Model.In,
        ctx: contract.Context,
    ) contract.Evaluated(Model.Out) {
        _ = ctx;
        contract.assertFiniteFields(u);
        const p = self.placement;
        const at_origin = u.linear_velocity.add(u.angular_rate.cross(p.position));
        const rotation = p.orientation.conjugate();
        return .{ .value = .{ .airflow = .{
            .origin = .{
                .velocity = rotation.rotate(at_origin),
                .density = u.density,
                .speed_of_sound = u.speed_of_sound,
            },
            .rate = rotation.rotate(u.angular_rate),
        } } };
    }
};

pub const Model = union(enum) {
    apply: Apply,

    pub const In = struct {
        linear_velocity: base.Vec3 = .{},
        angular_rate: base.Vec3 = .{},
        density: f64 = 0.0,
        speed_of_sound: f64 = 0.0,
    };
    pub const Out = struct { airflow: base.Airflow };

    pub const signature = contract.signature(Model, .{
        .in = .{
            .linear_velocity = contract.vec3(base.dim.speed, .velocity, .local),
            .angular_rate = contract.vec3(base.dim.angular_rate, .angular_rate, .local),
            .density = contract.scalar(base.dim.density),
            .speed_of_sound = contract.scalar(base.dim.speed),
        },
        .out = .{ .airflow = contract.airflow(.local) },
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

fn expectVec(expected: base.Vec3, actual: base.Vec3) !void {
    try std.testing.expectApproxEqAbs(expected.x, actual.x, 1.0e-12);
    try std.testing.expectApproxEqAbs(expected.y, actual.y, 1.0e-12);
    try std.testing.expectApproxEqAbs(expected.z, actual.z, 1.0e-12);
}

test "flow supply adds rate shift at offset placement" {
    const model: Model = .{ .apply = .{ .placement = .{ .position = .{ .x = 1.0 } } } };
    const out = model.outputs(.{
        .linear_velocity = .{ .x = 20.0 },
        .angular_rate = .{ .z = 2.0 },
        .density = 1.2,
        .speed_of_sound = 340.0,
    }, .{}).value.airflow;
    try expectVec(.{ .x = 20.0, .y = 2.0 }, out.origin.velocity);
    try expectVec(.{ .z = 2.0 }, out.rate);
    try std.testing.expectEqual(@as(f64, 1.2), out.origin.density);
}

test "flow supply rotates field into local frame" {
    const yaw = base.Quat.fromEuler(0.0, 0.0, std.math.pi / 2.0);
    const model: Model = .{ .apply = .{ .placement = .{ .orientation = yaw } } };
    const out = model.outputs(.{
        .linear_velocity = .{ .x = 20.0 },
        .angular_rate = .{ .z = 2.0 },
        .density = 1.2,
        .speed_of_sound = 340.0,
    }, .{}).value.airflow;
    try expectVec(.{ .y = -20.0 }, out.origin.velocity);
    try expectVec(.{ .z = 2.0 }, out.rate);
}

test "flow supply honors the component contract" {
    contract.assertKind(Model);
    const models = [_]Model{
        .{ .apply = .{} },
        .{ .apply = .{ .placement = .{
            .position = .{ .x = 1.0, .y = -0.5 },
            .orientation = base.Quat.fromEuler(0.1, 0.2, -0.3),
        } } },
    };
    for (&models) |*m| {
        var rng = base.Rng.init(63);
        try contract.expectKindContract(Model, m, &rng, 500);
    }
}
