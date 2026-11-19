//! Thruster: a propeller, a fan or a water jet producing a force in its local frame.
//!
//! Inputs   local airflow field, throttle [-] in 0..1
//! Output   a local wrench [N, N*m]
//!
//! The compiler supplies the airflow field in the thruster's own frame, including the
//! `omega x r` rate shift and the placement rotation. The model only samples it at its local
//! origin and pushes along local `+x`; the compiler mounts that wrench on the body and adds
//! `r x F` automatically.
//!
//! Models, from first estimate to measured data
//!   linear_decay  T = throttle * T0 * max(0, 1 - v_local.x / Vmax)
//!   speed_table   full-throttle thrust versus axial speed, scaled by the throttle
//!
//! Both models take `max_crossflow_ms`: flow perpendicular to the thrust axis beyond that limit
//! gives a `beyond_envelope` result, with the axial thrust still reported. `moment_nm` is an
//! optional local moment (zero by default), so the output is a full 3D wrench.
//!
//! Validity: throttle outside 0..1 is clamped and flagged; reverse axial flow, axial speed past
//! the model's end and crossflow past the limit are flagged but stay finite. A 1D or 2D study is
//! this same model with lateral flow components fixed to zero.

const std = @import("std");
const assert = std.debug.assert;
const base = @import("base");
const contract = @import("contract.zig");

pub const Table = base.interp.Table1D(base.limits.max_table_points);

pub const Model = union(enum) {
    linear_decay: LinearDecay,
    speed_table: SpeedTable,

    pub const In = struct {
        airflow: base.Airflow = .{},
        throttle: f64 = 0.0,
    };
    pub const Out = struct { wrench: base.Wrench };
    pub const State = struct {};

    pub const signature = contract.signature(Model, .{
        .in = .{
            .airflow = contract.airflow(.local),
            .throttle = contract.scalar(base.dim.dimensionless),
        },
        .out = .{ .wrench = contract.wrench(.local) },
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

/// The axial component of the local flow and the validity implied by its direction.
const Flow = struct { axial: f64, validity: base.Validity };

/// A force along local `+x` and the configured local moment, grouped as a wrench.
fn evaluated(
    magnitude: f64,
    moment: base.Vec3,
    validity: base.Validity,
) contract.Evaluated(Model.Out) {
    return .{ .value = .{ .wrench = .{
        .force = .{ .x = magnitude },
        .moment = moment,
    } }, .validity = validity };
}

/// Throttle clamped into 0..1 and the validity that clamping implies.
fn throttleOf(u: Model.In) struct { value: f64, validity: base.Validity } {
    const clamped = std.math.clamp(u.throttle, 0.0, 1.0);
    return .{
        .value = clamped,
        .validity = if (clamped == u.throttle) .valid else .beyond_envelope,
    };
}

/// Samples the supplied field at the intake and checks the flow's direction.
fn flowOf(u: Model.In, max_crossflow_ms: f64) Flow {
    contract.assertFiniteFields(u);
    const local = u.airflow.sample(.{}).velocity;
    const cross = @sqrt(local.y * local.y + local.z * local.z);
    const reverse: base.Validity = if (local.x < 0.0) .beyond_envelope else .valid;
    const lateral: base.Validity = if (cross > max_crossflow_ms) .beyond_envelope else .valid;
    return .{ .axial = local.x, .validity = reverse.worst(lateral) };
}

pub const LinearDecay = struct {
    static_thrust_n: f64,
    max_speed_ms: f64,
    max_crossflow_ms: f64,
    moment_nm: base.Vec3 = .{},

    pub fn validate(self: *const LinearDecay) contract.ParamCheck {
        if (!contract.isPositive(self.static_thrust_n)) return "static_thrust_n must be positive";
        if (!contract.isPositive(self.max_speed_ms)) return "max_speed_ms must be positive";
        if (!contract.isNonNegative(self.max_crossflow_ms)) {
            return "max_crossflow_ms must be non-negative";
        }
        if (!self.moment_nm.isFinite()) return "moment_nm must be finite";
        return null;
    }

    pub fn outputs(
        self: *const LinearDecay,
        x: Model.State,
        u: Model.In,
        ctx: contract.Context,
    ) contract.Evaluated(Model.Out) {
        _ = x;
        _ = ctx;
        assert(contract.isPositive(self.static_thrust_n));
        assert(contract.isPositive(self.max_speed_ms));
        assert(contract.isNonNegative(self.max_crossflow_ms));
        assert(self.moment_nm.isFinite());

        const flow = flowOf(u, self.max_crossflow_ms);
        const throttle = throttleOf(u);
        const axial = @max(0.0, flow.axial); // reverse flow still gives static thrust
        const speed_ratio = axial / self.max_speed_ms;
        const full = self.static_thrust_n * @max(0.0, 1.0 - speed_ratio);
        const speed: base.Validity =
            if (flow.axial > self.max_speed_ms) .beyond_envelope else .valid;
        return evaluated(
            throttle.value * full,
            self.moment_nm,
            throttle.validity.worst(flow.validity).worst(speed),
        );
    }
};

pub const SpeedTable = struct {
    /// Full-throttle thrust [N] versus axial speed [m/s].
    thrust_n: Table,
    max_crossflow_ms: f64,
    moment_nm: base.Vec3 = .{},

    pub fn validate(self: *const SpeedTable) contract.ParamCheck {
        for (self.thrust_n.ys[0..self.thrust_n.len]) |t| {
            if (t < 0.0) return "thrust table contains a negative thrust";
        }
        if (self.thrust_n.xMin() < 0.0) return "thrust table starts at a negative speed";
        if (!contract.isNonNegative(self.max_crossflow_ms)) {
            return "max_crossflow_ms must be non-negative";
        }
        if (!self.moment_nm.isFinite()) return "moment_nm must be finite";
        return null;
    }

    pub fn outputs(
        self: *const SpeedTable,
        x: Model.State,
        u: Model.In,
        ctx: contract.Context,
    ) contract.Evaluated(Model.Out) {
        _ = x;
        _ = ctx;
        assert(contract.isNonNegative(self.max_crossflow_ms));
        assert(self.moment_nm.isFinite());

        const flow = flowOf(u, self.max_crossflow_ms);
        const throttle = throttleOf(u);
        // The table clamps and flags an axial speed outside its measured range, including a
        // negative one (its axis starts at zero).
        const full = self.thrust_n.lookup(flow.axial);
        return evaluated(
            throttle.value * full.value,
            self.moment_nm,
            throttle.validity.worst(flow.validity).worst(full.validity),
        );
    }
};

// ---------------------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------------------

const crossflow_limit = 5.0;

fn sampleThruster() LinearDecay {
    return .{
        .static_thrust_n = 40.0,
        .max_speed_ms = 60.0,
        .max_crossflow_ms = crossflow_limit,
    };
}

fn axialFlight(speed: f64, throttle: f64) Model.In {
    return .{ .airflow = .{ .origin = .{ .velocity = .{ .x = speed } } }, .throttle = throttle };
}

fn flowAt(velocity: base.Vec3, throttle: f64) Model.In {
    return .{ .airflow = .{ .origin = .{ .velocity = velocity } }, .throttle = throttle };
}

test "linear decay along the local axis at known points" {
    const m: Model = .{ .linear_decay = sampleThruster() };
    const static = m.outputs(.{}, axialFlight(0.0, 1.0), .{});
    try std.testing.expectEqual(@as(f64, 40.0), static.value.wrench.force.x);
    try std.testing.expectEqual(base.Validity.valid, static.validity);
    const half = m.outputs(.{}, axialFlight(30.0, 1.0), .{});
    try std.testing.expectApproxEqAbs(@as(f64, 20.0), half.value.wrench.force.x, 1e-12);
    const at_vmax = m.outputs(.{}, axialFlight(60.0, 1.0), .{});
    try std.testing.expectApproxEqAbs(@as(f64, 0.0), at_vmax.value.wrench.force.x, 1e-12);
    try std.testing.expectEqual(base.Validity.valid, at_vmax.validity);
}

test "the input is local airflow and the output is a wrench" {
    const sig = Model.signature;
    try std.testing.expectEqual(@as(u16, 6), sig.outputSlots());
    try std.testing.expectEqual(@as(u16, 9), sig.inputSlots());
    try std.testing.expectEqual(@as(?u32, 0), sig.inputIndex("airflow"));
    try std.testing.expectEqual(@as(?u32, 1), sig.inputIndex("throttle"));
    try std.testing.expect(sig.inputIndex("velocity_body") == null);
    try std.testing.expect(sig.inputIndex("rate_body") == null);
    try std.testing.expectEqual(contract.Frame.local, sig.inputs[0].ptype.frame);

    const m: Model = .{ .linear_decay = sampleThruster() };
    const r = m.outputs(.{}, flowAt(.{ .x = 30.0, .y = 2.0, .z = 1.0 }, 1.0), .{});
    try std.testing.expectEqual(@as(f64, 0.0), r.value.wrench.force.y);
    try std.testing.expectEqual(@as(f64, 0.0), r.value.wrench.force.z);
    try std.testing.expectEqualDeep(base.Wrench.zero.moment, r.value.wrench.moment);
}

test "lateral flow leaves axial thrust alone until the crossflow limit" {
    const m: Model = .{ .linear_decay = sampleThruster() };
    const axial = m.outputs(.{}, axialFlight(30.0, 1.0), .{});
    const mild = m.outputs(.{}, flowAt(.{ .x = 30.0, .y = 2.0, .z = 1.0 }, 1.0), .{});
    try std.testing.expectEqual(axial.value.wrench.force.x, mild.value.wrench.force.x);
    try std.testing.expectEqual(base.Validity.valid, mild.validity);

    const strong = m.outputs(.{}, flowAt(.{ .x = 30.0, .y = 10.0 }, 1.0), .{});
    try std.testing.expectEqual(base.Validity.beyond_envelope, strong.validity);
    try std.testing.expectEqual(axial.value.wrench.force.x, strong.value.wrench.force.x);
}

test "the field rate is irrelevant at the intake origin" {
    const m: Model = .{ .linear_decay = sampleThruster() };
    var u = axialFlight(30.0, 1.0);
    u.airflow.rate = .{ .z = 50.0 };
    const r = m.outputs(.{}, u, .{});
    try std.testing.expectApproxEqAbs(@as(f64, 20.0), r.value.wrench.force.x, 1e-12);
    try std.testing.expectEqual(base.Validity.valid, r.validity);
}

test "the configured local moment reaches the output wrench" {
    var m = sampleThruster();
    m.moment_nm = .{ .x = 1.0, .y = -2.0, .z = 0.5 };
    const r = (Model{ .linear_decay = m }).outputs(.{}, axialFlight(30.0, 1.0), .{});
    try std.testing.expectEqualDeep(m.moment_nm, r.value.wrench.moment);
}

test "reverse and over-speed axial flow are flagged and clamped" {
    const m: Model = .{ .linear_decay = sampleThruster() };
    const back = m.outputs(.{}, axialFlight(-5.0, 1.0), .{});
    try std.testing.expectEqual(base.Validity.beyond_envelope, back.validity);
    try std.testing.expectEqual(@as(f64, 40.0), back.value.wrench.force.x);
    const fast = m.outputs(.{}, axialFlight(90.0, 1.0), .{});
    try std.testing.expectEqual(base.Validity.beyond_envelope, fast.validity);
    try std.testing.expectEqual(@as(f64, 0.0), fast.value.wrench.force.x);
}

test "thrust scales with throttle and clamps an out of range setting" {
    const m: Model = .{ .linear_decay = sampleThruster() };
    var rng = base.Rng.init(4);
    for (0..2000) |_| {
        const v = rng.range(0.0, 100.0);
        const k = rng.range(0.0, 1.0);
        const full = m.outputs(.{}, axialFlight(v, 1.0), .{}).value.wrench.force.x;
        const part = m.outputs(.{}, axialFlight(v, k), .{}).value.wrench.force.x;
        try std.testing.expectApproxEqAbs(k * full, part, 1e-12);
        try std.testing.expect(part >= 0.0);
    }
    const over = m.outputs(.{}, axialFlight(10.0, 1.5), .{});
    try std.testing.expectEqual(base.Validity.beyond_envelope, over.validity);
    const full = m.outputs(.{}, axialFlight(10.0, 1.0), .{});
    try std.testing.expectEqual(full.value.wrench.force.x, over.value.wrench.force.x);
}

fn sampledTable() !SpeedTable {
    // Samples the linear model at 6 speeds: it is linear, so a table reproduces it exactly.
    const t = sampleThruster();
    var vs: [6]f64 = undefined;
    var ts: [6]f64 = undefined;
    for (0..6) |i| {
        vs[i] = t.max_speed_ms * @as(f64, @floatFromInt(i)) / 5.0;
        ts[i] = t.static_thrust_n * (1.0 - vs[i] / t.max_speed_ms);
    }
    return .{
        .thrust_n = try Table.init(&vs, &ts),
        .max_crossflow_ms = t.max_crossflow_ms,
    };
}

test "a measured table reproduces the analytic model it was sampled from" {
    const analytic: Model = .{ .linear_decay = sampleThruster() };
    const measured: Model = .{ .speed_table = try sampledTable() };
    var rng = base.Rng.init(6);
    for (0..2000) |_| {
        const u = axialFlight(rng.range(0.0, 60.0), rng.range(0.0, 1.0));
        const a = analytic.outputs(.{}, u, .{});
        const b = measured.outputs(.{}, u, .{});
        try std.testing.expectApproxEqAbs(
            a.value.wrench.force.x,
            b.value.wrench.force.x,
            1e-9,
        );
        try std.testing.expectEqual(base.Validity.valid, b.validity);
    }
    const reverse = measured.outputs(.{}, axialFlight(-1.0, 1.0), .{});
    try std.testing.expectEqual(base.Validity.beyond_envelope, reverse.validity);
    try std.testing.expectEqual(@as(f64, 40.0), reverse.value.wrench.force.x);
}

test "thruster parameters are validated" {
    const bad: Model = .{ .linear_decay = .{
        .static_thrust_n = 0.0,
        .max_speed_ms = 10.0,
        .max_crossflow_ms = 1.0,
    } };
    try std.testing.expect(bad.validate() != null);
    var table = try sampledTable();
    try std.testing.expectEqual(
        @as(contract.ParamCheck, null),
        (Model{ .speed_table = table }).validate(),
    );
    table.max_crossflow_ms = -1.0;
    try std.testing.expect((Model{ .speed_table = table }).validate() != null);
    table = try sampledTable();
    table.thrust_n.ys[2] = -5.0;
    try std.testing.expect((Model{ .speed_table = table }).validate() != null);
    var with_moment = sampleThruster();
    with_moment.moment_nm.x = std.math.nan(f64);
    try std.testing.expect((Model{ .linear_decay = with_moment }).validate() != null);
}

test "every thruster model honors the component contract" {
    contract.assertKind(Model);
    var rng = base.Rng.init(41);
    const models = [_]Model{
        .{ .linear_decay = sampleThruster() },
        .{ .speed_table = try sampledTable() },
    };
    for (&models) |*m| try contract.expectKindContract(Model, m, &rng, 2000);
}
