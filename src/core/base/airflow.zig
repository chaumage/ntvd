//! Airflow field and point samples.
//!
//! An `Airflow` value describes the flow around one component in that component's own frame.
//! It carries the flow at the local origin and the angular rate of the field, so a model can
//! sample it at any point `p` with `v(p) = v_origin + rate x p`. This is what lets one supplied
//! field describe different sections of a long wing without the wing knowing where it is
//! mounted or how the body is moving.
//!
//! `Flow` is the value at one point. The angles follow the local-axis convention: positive
//! alpha means the velocity points along `+z`, positive beta along `+y`.
//!
//! Everything is a fixed-size value type: no allocation, no recursion, no hidden callbacks.

const std = @import("std");
const assert = std.debug.assert;
const geometry = @import("geometry.zig");

const Vec3 = geometry.Vec3;

/// The flow at one point, expressed in the sampling component's local frame.
pub const Flow = struct {
    velocity: Vec3 = .{},
    density: f64 = 0.0,
    speed_of_sound: f64 = 0.0,

    pub fn airspeed(self: Flow) f64 {
        // A scaled hypot keeps finite but very large velocity components finite.
        return std.math.hypot(
            std.math.hypot(self.velocity.x, self.velocity.y),
            self.velocity.z,
        );
    }

    /// Positive when the local velocity points along `+z`.
    pub fn alpha(self: Flow) f64 {
        return std.math.atan2(self.velocity.z, self.velocity.x);
    }

    /// Positive when the local velocity points along `+y`.
    pub fn beta(self: Flow) f64 {
        const horizontal = std.math.hypot(self.velocity.x, self.velocity.z);
        return std.math.atan2(self.velocity.y, horizontal);
    }

    pub fn isFinite(self: Flow) bool {
        return self.velocity.isFinite() and std.math.isFinite(self.density) and
            std.math.isFinite(self.speed_of_sound);
    }
};

/// A local airflow field. `rate` is the field's angular rate in the local axes; for a rigid
/// body in a uniform atmosphere it is the body rate rotated into this component's frame.
pub const Airflow = struct {
    origin: Flow = .{},
    rate: Vec3 = .{},

    /// Samples the field at `p_local`, in the component's own frame.
    pub fn sample(self: Airflow, p_local: Vec3) Flow {
        assert(self.isFinite());
        assert(p_local.isFinite());
        return .{
            .velocity = self.origin.velocity.add(self.rate.cross(p_local)),
            .density = self.origin.density,
            .speed_of_sound = self.origin.speed_of_sound,
        };
    }

    pub fn isFinite(self: Airflow) bool {
        return self.origin.isFinite() and self.rate.isFinite();
    }
};

test "sampling at the origin returns the origin flow" {
    const field: Airflow = .{
        .origin = .{ .velocity = .{ .x = 12.0 }, .density = 1.2, .speed_of_sound = 340.0 },
        .rate = .{ .z = 0.5 },
    };
    try std.testing.expectEqualDeep(field.origin, field.sample(.{}));
}

test "a local rate makes different sections see different flow" {
    const field: Airflow = .{ .rate = .{ .z = 2.0 } };
    // omega x p = (+z) x (+x) = +y.
    const tip = field.sample(.{ .x = 1.0 });
    try std.testing.expectApproxEqAbs(@as(f64, 2.0), tip.velocity.y, 1e-12);
    try std.testing.expectApproxEqAbs(@as(f64, 0.0), field.sample(.{}).velocity.y, 1e-12);
}

test "flow angles follow the documented signs" {
    const up: Flow = .{ .velocity = .{ .x = 1.0, .z = 1.0 } };
    try std.testing.expect(up.alpha() > 0.0);
    try std.testing.expectApproxEqAbs(@as(f64, 0.0), up.beta(), 1e-12);
    const right: Flow = .{ .velocity = .{ .x = 1.0, .y = 1.0 } };
    try std.testing.expect(right.beta() > 0.0);
    try std.testing.expectApproxEqAbs(@as(f64, 0.0), right.alpha(), 1e-12);
}

test "derived quantities stay finite for large finite velocities" {
    const huge: Flow = .{
        .velocity = .{
            .x = 1.0e308,
            .y = 1.0e308,
            .z = 1.0e308,
        },
    };
    try std.testing.expect(std.math.isFinite(huge.airspeed()));
    try std.testing.expect(std.math.isFinite(huge.beta()));
    try std.testing.expect(std.math.isFinite(huge.alpha()));
}
