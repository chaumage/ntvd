//! Frame sensor: exposes multibody frame kinematics as signal outputs.
//!
//! Generated/declared as a normal component node. The plan fills its outputs from
//! precomputed multibody kinematics before authored node evaluation.

const std = @import("std");
const base = @import("base");
const contract = @import("contract.zig");

pub const Model = union(enum) {
    frame: Frame,

    pub const In = struct {};
    pub const Out = struct {
        position_world: base.Vec3 = .{},
        attitude_world: base.Quat = .{},
        linear_velocity: base.Vec3 = .{},
        angular_rate: base.Vec3 = .{},
    };

    pub const signature = contract.signature(Model, .{
        .in = .{},
        .out = .{
            .position_world = contract.vec3(base.dim.length, .position, .world),
            .attitude_world = contract.quat(.world),
            .linear_velocity = contract.vec3(base.dim.speed, .velocity, .local),
            .angular_rate = contract.vec3(base.dim.angular_rate, .angular_rate, .local),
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

pub const Frame = struct {
    pub fn validate(self: *const Frame) contract.ParamCheck {
        _ = self;
        return null;
    }

    pub fn outputs(
        self: *const Frame,
        u: Model.In,
        ctx: contract.Context,
    ) contract.Evaluated(Model.Out) {
        _ = self;
        _ = u;
        _ = ctx;
        return .{ .value = .{} };
    }
};

test "frame sensor honors the component contract" {
    contract.assertKind(Model);
    const m: Model = .{ .frame = .{} };
    var rng = base.Rng.init(91);
    try contract.expectKindContract(Model, &m, &rng, 200);
}
