//! Airflow field source: packages frame velocity, rate and atmospheric state as one field.
//!
//! Inputs   velocity [m/s], rate [rad/s], density [kg/m^3], sound speed [m/s]
//! Output   airflow field: origin velocity, density, sound speed and rate
//!
//! U2: no magic body frame. The field is expressed in the frame its signals come from; use
//! multibody frame sensors (U3) to supply those signals for a moving frame. The model has no
//! parameters.

const std = @import("std");
const base = @import("base");
const contract = @import("contract.zig");

pub const Model = union(enum) {
    freestream: Freestream,

    pub const In = struct {
        velocity: base.Vec3 = .{},
        rate: base.Vec3 = .{},
        density: f64 = 0.0,
        speed_of_sound: f64 = 0.0,
    };
    pub const Out = struct { airflow: base.Airflow };

    pub const signature = contract.signature(Model, .{
        .in = .{
            .velocity = contract.vec3(base.dim.speed, .velocity, .local),
            .rate = contract.vec3(base.dim.angular_rate, .angular_rate, .local),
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

pub const Freestream = struct {
    pub fn validate(self: *const Freestream) contract.ParamCheck {
        _ = self;
        return null;
    }

    pub fn outputs(
        self: *const Freestream,
        u: Model.In,
        ctx: contract.Context,
    ) contract.Evaluated(Model.Out) {
        _ = self;
        _ = ctx;
        contract.assertFiniteFields(u);
        return .{ .value = .{ .airflow = .{
            .origin = .{
                .velocity = u.velocity,
                .density = u.density,
                .speed_of_sound = u.speed_of_sound,
            },
            .rate = u.rate,
        } } };
    }
};

// ---------------------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------------------

fn source() Model {
    return .{ .freestream = .{} };
}

test "the source packages the flow field" {
    const u: Model.In = .{
        .velocity = .{ .x = 10.0, .y = 2.0, .z = 1.0 },
        .rate = .{ .z = 0.25 },
        .density = 1.225,
        .speed_of_sound = 340.0,
    };
    const field = source().outputs(u, .{}).value.airflow;
    try std.testing.expectEqualDeep(u.velocity, field.origin.velocity);
    try std.testing.expectEqualDeep(u.rate, field.rate);
    try std.testing.expectEqual(u.density, field.origin.density);
    try std.testing.expectEqual(u.speed_of_sound, field.origin.speed_of_sound);
}

test "the flow port is local frame" {
    const sig = Model.signature;
    try std.testing.expectEqual(contract.Frame.local, sig.outputs[0].ptype.frame);
}

test "airflow honors the component contract" {
    contract.assertKind(Model);
    const m = source();
    var rng = base.Rng.init(51);
    try contract.expectKindContract(Model, &m, &rng, 2000);
}
