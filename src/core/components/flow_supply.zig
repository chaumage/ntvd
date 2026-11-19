//! Generated flow supply: resolves a body-frame airflow field into one component's local frame.
//!
//! Instances are created by `compile`, never authored. The compiler configures each instance
//! with the consuming component's placement `(r, R)`, where `r` is the local origin in body
//! coordinates and `R` maps local vectors to body vectors. With field origin velocity `v` and
//! body-frame field rate `omega`:
//!
//!   v_local    = R^T (v + omega x r)
//!   rate_local = R^T omega
//!
//! Density and sound speed pass through unchanged. This node is the only place that applies the
//! rate shift, so a model receives local airflow and needs neither its placement nor the body
//! state.

const std = @import("std");
const base = @import("base");
const contract = @import("contract.zig");

/// The compile-time-resolved placement of the consumer this node supplies.
pub const Apply = struct {
    placement: base.Placement = .{},

    pub fn validate(self: *const Apply) contract.ParamCheck {
        if (!self.placement.isFinite()) return "flow supply placement must be finite";
        return null;
    }

    pub fn outputs(
        self: *const Apply,
        x: Model.State,
        u: Model.In,
        ctx: contract.Context,
    ) contract.Evaluated(Model.Out) {
        _ = x;
        _ = ctx;
        contract.assertFiniteFields(u);
        const p = self.placement;
        const at_origin = u.airflow.origin.velocity.add(u.airflow.rate.cross(p.position));
        const rotation = p.orientation.conjugate();
        return .{ .value = .{ .airflow = .{
            .origin = .{
                .velocity = rotation.rotate(at_origin),
                .density = u.airflow.origin.density,
                .speed_of_sound = u.airflow.origin.speed_of_sound,
            },
            .rate = rotation.rotate(u.airflow.rate),
        } } };
    }
};

pub const Model = union(enum) {
    apply: Apply,

    pub const In = struct { airflow: base.Airflow };
    pub const Out = struct { airflow: base.Airflow };
    pub const State = struct {};

    pub const signature = contract.signature(Model, .{
        .in = .{ .airflow = contract.airflow(.body) },
        .out = .{ .airflow = contract.airflow(.local) },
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

// ---------------------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------------------

fn bodyField() base.Airflow {
    return .{
        .origin = .{ .velocity = .{ .x = 20.0 }, .density = 1.2, .speed_of_sound = 340.0 },
        .rate = .{ .z = 2.0 },
    };
}

fn expectVec(expected: base.Vec3, actual: base.Vec3) !void {
    try std.testing.expectApproxEqAbs(expected.x, actual.x, 1.0e-12);
    try std.testing.expectApproxEqAbs(expected.y, actual.y, 1.0e-12);
    try std.testing.expectApproxEqAbs(expected.z, actual.z, 1.0e-12);
}

test "the supply adds the rate shift at an offset placement" {
    const model: Model = .{ .apply = .{ .placement = .{ .position = .{ .x = 1.0 } } } };
    const out = model.outputs(.{}, .{ .airflow = bodyField() }, .{}).value.airflow;
    // omega = +z, r = +x: omega x r = +y.
    try expectVec(.{ .x = 20.0, .y = 2.0 }, out.origin.velocity);
    try expectVec(.{ .z = 2.0 }, out.rate);
    try std.testing.expectEqual(@as(f64, 1.2), out.origin.density);
}

test "the supply rotates the field and rate into the local frame" {
    const yaw = base.Quat.fromEuler(0.0, 0.0, std.math.pi / 2.0);
    const model: Model = .{ .apply = .{ .placement = .{ .orientation = yaw } } };
    const out = model.outputs(.{}, .{ .airflow = bodyField() }, .{}).value.airflow;
    // Local +x is body +y, so body +x flow is local -y flow.
    try expectVec(.{ .y = -20.0 }, out.origin.velocity);
    try expectVec(.{ .z = 2.0 }, out.rate);
}

test "a sampled section differs from the origin under a local rate" {
    const yaw = base.Quat.fromEuler(0.0, 0.0, std.math.pi / 2.0);
    const model: Model = .{ .apply = .{ .placement = .{ .orientation = yaw } } };
    const field = model.outputs(.{}, .{ .airflow = bodyField() }, .{}).value.airflow;
    // Local +x is body +y; omega x p = (+z) x (+x) = +y.
    try expectVec(.{ .y = -20.0 }, field.sample(.{}).velocity);
    try expectVec(.{ .y = -18.0 }, field.sample(.{ .x = 1.0 }).velocity);
}

test "flow supply parameters are validated" {
    const ok: Model = .{ .apply = .{} };
    try std.testing.expectEqual(@as(contract.ParamCheck, null), ok.validate());
    const bad: Model = .{ .apply = .{ .placement = .{
        .position = .{ .x = std.math.nan(f64) },
    } } };
    try std.testing.expect(bad.validate() != null);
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
        var rng = base.Rng.init(61);
        try contract.expectKindContract(Model, m, &rng, 500);
    }
}
