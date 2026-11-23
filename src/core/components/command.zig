//! Command: stateless scalar adapter for multibody command/acceleration signal paths.
//!
//! These models echo one scalar input to one scalar output with an explicit physical type.
//! They make component-driven multibody commands readable and testable: a controller or test
//! source can produce a typed scalar, and the multibody joint consumes it through its
//! `command_from` / `prescribed_acceleration_from` signal path.
//!
//! Models
//!   moment        scalar moment [N*m]
//!   force         scalar force [N]
//!   acceleration  scalar acceleration [m/s^2]

const std = @import("std");
const base = @import("base");
const contract = @import("contract.zig");

pub const Moment = struct {
    pub const In = struct { value: f64 };
    pub const Out = struct { value: f64 };
    pub const State = struct {};

    pub const signature = contract.signature(Moment, .{
        .in = .{ .value = contract.scalar(base.dim.moment) },
        .out = .{ .value = contract.scalar(base.dim.moment) },
        .feedthrough = true,
    });

    pub fn validate(self: *const Moment) contract.ParamCheck {
        _ = self;
        return null;
    }

    pub fn outputs(
        self: *const Moment,
        x: State,
        u: In,
        ctx: contract.Context,
    ) contract.Evaluated(Out) {
        _ = self;
        _ = x;
        _ = ctx;
        contract.assertFiniteFields(u);
        return .{ .value = .{ .value = u.value } };
    }
};

pub const Force = struct {
    pub const In = struct { value: f64 };
    pub const Out = struct { value: f64 };
    pub const State = struct {};

    pub const signature = contract.signature(Force, .{
        .in = .{ .value = contract.scalar(base.dim.force) },
        .out = .{ .value = contract.scalar(base.dim.force) },
        .feedthrough = true,
    });

    pub fn validate(self: *const Force) contract.ParamCheck {
        _ = self;
        return null;
    }

    pub fn outputs(
        self: *const Force,
        x: State,
        u: In,
        ctx: contract.Context,
    ) contract.Evaluated(Out) {
        _ = self;
        _ = x;
        _ = ctx;
        contract.assertFiniteFields(u);
        return .{ .value = .{ .value = u.value } };
    }
};

pub const Acceleration = struct {
    pub const In = struct { value: f64 };
    pub const Out = struct { value: f64 };
    pub const State = struct {};

    pub const signature = contract.signature(Acceleration, .{
        .in = .{ .value = contract.scalar(base.dim.acceleration) },
        .out = .{ .value = contract.scalar(base.dim.acceleration) },
        .feedthrough = true,
    });

    pub fn validate(self: *const Acceleration) contract.ParamCheck {
        _ = self;
        return null;
    }

    pub fn outputs(
        self: *const Acceleration,
        x: State,
        u: In,
        ctx: contract.Context,
    ) contract.Evaluated(Out) {
        _ = self;
        _ = x;
        _ = ctx;
        contract.assertFiniteFields(u);
        return .{ .value = .{ .value = u.value } };
    }
};

pub const Model = union(enum) {
    moment: Moment,
    force: Force,
    acceleration: Acceleration,

    pub const In = struct { value: f64 };
    pub const Out = struct { value: f64 };
    pub const State = struct {};

    // Variants have identical width/shape; dim differs by variant. The registry uses the
    // variant signature at runtime. This satisfies the kind contract's static checks.
    pub const signature = contract.signature(Model, .{
        .in = .{ .value = contract.scalar(base.dim.moment) },
        .out = .{ .value = contract.scalar(base.dim.moment) },
        .feedthrough = true,
    });

    pub fn validate(self: *const Model) contract.ParamCheck {
        return switch (self.*) {
            inline else => |*m| m.validate(),
        };
    }

    pub fn outputs(
        self: *const Model,
        x: State,
        u: In,
        ctx: contract.Context,
    ) contract.Evaluated(Out) {
        _ = x;
        contract.assertFiniteFields(u);
        const value = switch (self.*) {
            inline else => |*m| blk: {
                const r = m.outputs(.{}, .{ .value = u.value }, ctx);
                break :blk r.value.value;
            },
        };
        return .{ .value = .{ .value = value } };
    }
};

test "command models echo their input" {
    const moment: Model = .{ .moment = .{} };
    const moment_out = moment.outputs(.{}, .{ .value = 3.0 }, .{}).value.value;
    try std.testing.expectEqual(@as(f64, 3.0), moment_out);
    const force: Model = .{ .force = .{} };
    const force_out = force.outputs(.{}, .{ .value = -2.0 }, .{}).value.value;
    try std.testing.expectEqual(@as(f64, -2.0), force_out);
    const accel: Model = .{ .acceleration = .{} };
    const accel_out = accel.outputs(.{}, .{ .value = 1.5 }, .{}).value.value;
    try std.testing.expectEqual(@as(f64, 1.5), accel_out);
}

test "command honors the component contract" {
    contract.assertKind(Model);
    var rng = base.Rng.init(91);
    const m: Model = .{ .moment = .{} };
    try contract.expectKindContract(Model, &m, &rng, 200);
}
