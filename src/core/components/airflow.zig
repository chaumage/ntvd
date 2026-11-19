//! Airflow field source: packages body motion and atmospheric state as one shared field.
//!
//! Inputs   velocity_body [m/s], rate_body [rad/s], density [kg/m^3], sound speed [m/s]
//! Output   airflow field in the body frame: origin velocity, density, sound speed and rate
//!
//! This kind has no placement. It describes the flow at the body origin; the compiler inserts
//! a generated `flow_supply` node for every consumer, which resolves that field into the
//! consumer's local frame using its placement and adds the `omega x r` rate shift.
//!
//! The field is deliberately not an alpha/beta/airspeed tuple: those are derived quantities,
//! and a model may need to sample the field away from its origin. A model calls
//! `airflow.sample(p_local)` and derives what it needs from the returned `Flow`.
//!
//! Validity: always valid for finite inputs. Non-finite inputs are rejected by the plan before
//! the model sees them. The model has no parameters.

const std = @import("std");
const base = @import("base");
const contract = @import("contract.zig");

pub const Model = union(enum) {
    freestream: Freestream,

    pub const In = struct {
        velocity_body: base.Vec3 = .{},
        rate_body: base.Vec3 = .{},
        density: f64 = 0.0,
        speed_of_sound: f64 = 0.0,
    };
    pub const Out = struct { airflow: base.Airflow };
    pub const State = struct {};

    pub const signature = contract.signature(Model, .{
        .in = .{
            .velocity_body = contract.vec3(base.dim.speed, .velocity, .body),
            .rate_body = contract.vec3(base.dim.angular_rate, .angular_rate, .body),
            .density = contract.scalar(base.dim.density),
            .speed_of_sound = contract.scalar(base.dim.speed),
        },
        .out = .{ .airflow = contract.airflow(.body) },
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
        return switch (self.*) {
            inline else => |*m| m.outputs(x, u, ctx),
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
        x: Model.State,
        u: Model.In,
        ctx: contract.Context,
    ) contract.Evaluated(Model.Out) {
        _ = self;
        _ = x;
        _ = ctx;
        contract.assertFiniteFields(u);
        return .{ .value = .{ .airflow = .{
            .origin = .{
                .velocity = u.velocity_body,
                .density = u.density,
                .speed_of_sound = u.speed_of_sound,
            },
            .rate = u.rate_body,
        } } };
    }
};

// ---------------------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------------------

fn source() Model {
    return .{ .freestream = .{} };
}

test "the source packages the body flow field without a placement" {
    const u: Model.In = .{
        .velocity_body = .{ .x = 10.0, .y = 2.0, .z = 1.0 },
        .rate_body = .{ .z = 0.25 },
        .density = 1.225,
        .speed_of_sound = 340.0,
    };
    const field = source().outputs(.{}, u, .{}).value.airflow;
    try std.testing.expectEqualDeep(u.velocity_body, field.origin.velocity);
    try std.testing.expectEqualDeep(u.rate_body, field.rate);
    try std.testing.expectEqual(u.density, field.origin.density);
    try std.testing.expectEqual(u.speed_of_sound, field.origin.speed_of_sound);
}

test "the flow port is body frame and there are no scalar angle outputs" {
    const sig = Model.signature;
    try std.testing.expectEqual(@as(u16, 8), sig.outputSlots());
    try std.testing.expectEqual(@as(?u32, 0), sig.outputIndex("airflow"));
    try std.testing.expect(sig.outputIndex("alpha") == null);
    try std.testing.expectEqual(contract.Frame.body, sig.outputs[0].ptype.frame);
}

test "airflow honors the component contract" {
    contract.assertKind(Model);
    const m = source();
    var rng = base.Rng.init(51);
    try contract.expectKindContract(Model, &m, &rng, 2000);
}
