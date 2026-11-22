//! Wing: a lifting surface in its own natural frame, output as a local wrench.
//!
//! Input   local airflow field
//! Output  wrench [N, N*m] in the local frame
//!
//! Local axes: x chord-forward, y span-right, z normal-down. A positive angle of attack gives
//! positive lift along local `-z`; drag is positive along local `-x`; a positive sideslip angle
//! gives a side force along local `+y` when `cy_beta_per_rad` is positive. The force part of the
//! wrench is therefore `(-drag, side_force, -lift)` and its moment is zero: this model has no
//! intrinsic pitching moment.
//!
//! The compiler supplies the airflow field in the wing's own frame, including the placement
//! rotation and the `omega x r` rate shift. The model samples it at its reference point, derives
//! alpha, beta, airspeed and density from the sample, and never reads body state or placement.
//! A higher-fidelity wing can sample the same field at several spanwise points without changing
//! its ports or its wiring.
//!
//! Models, from first estimate to measured data
//!   linear        CL = CL0 + CLa * alpha (limited to the stall angle),
//!                 CD = CD0 + CL^2 / (pi * e * AR), CY = CY_beta * beta
//!   polar_table   CL(alpha) and CD(alpha) from a wind-tunnel, towing-tank or CFD campaign;
//!                 the side force stays linear in beta
//!
//! Validity: |alpha| above the stall angle (linear) or outside the measured alpha range
//! (polar_table) gives a clamped result flagged `beyond_envelope`. Negative density gives a zero
//! wrench flagged `invalid`.

const std = @import("std");
const assert = std.debug.assert;
const base = @import("base");
const contract = @import("contract.zig");

pub const Table = base.interp.Table1D(base.limits.max_table_points);

pub const Model = union(enum) {
    linear: Linear,
    polar_table: PolarTable,

    pub const In = struct { airflow: base.Airflow = .{} };
    pub const Out = struct { wrench: base.Wrench };
    pub const State = struct {};

    pub const signature = contract.signature(Model, .{
        .in = .{ .airflow = contract.airflow(.local) },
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

/// The reference point this wing samples. Higher-fidelity models can replace this with a small
/// fixed array of spanwise points; the supplied field supports it without a signature change.
const reference_point = base.Vec3.zero;

const Coefficients = struct {
    lift: f64 = 0.0,
    drag: f64 = 0.0,
    validity: base.Validity = .invalid,
};

const impossible: contract.Evaluated(Model.Out) = .{
    .value = .{ .wrench = .{} },
    .validity = .invalid,
};

/// Dynamic pressure times reference area, q * S.
fn dynamicForce(area: f64, flow: base.Flow) f64 {
    const speed = flow.airspeed();
    return 0.5 * flow.density * speed * speed * area;
}

/// Groups the coefficients of the lifting part into the local wrench.
fn evaluated(coefficients: Coefficients, side_force: f64) contract.Evaluated(Model.Out) {
    if (coefficients.validity == .invalid) return impossible;
    return .{ .value = .{ .wrench = .{ .force = .{
        .x = -coefficients.drag,
        .y = side_force,
        .z = -coefficients.lift,
    } } }, .validity = coefficients.validity };
}

fn validateLinear(
    area_m2: f64,
    aspect_ratio: f64,
    cl_alpha_per_rad: f64,
    cd0: f64,
    oswald: f64,
    alpha_stall_rad: f64,
    cl0: f64,
) contract.ParamCheck {
    if (!contract.isPositive(area_m2)) return "area_m2 must be positive";
    if (!contract.isPositive(aspect_ratio)) return "aspect_ratio must be positive";
    if (!contract.isPositive(cl_alpha_per_rad)) return "cl_alpha_per_rad must be positive";
    if (!contract.isNonNegative(cd0)) return "cd0 must be non-negative";
    if (!contract.isPositive(oswald)) return "oswald must be positive";
    if (oswald > 1.2) return "oswald above 1.2 is not physical for a single surface";
    if (!contract.isPositive(alpha_stall_rad)) return "alpha_stall_rad must be positive";
    if (!contract.isFinite(cl0)) return "cl0 must be finite";
    return null;
}

fn validatePolar(area_m2: f64, cd: Table) contract.ParamCheck {
    if (!contract.isPositive(area_m2)) return "area_m2 must be positive";
    for (cd.ys[0..cd.len]) |c| {
        if (c < 0.0) return "cd table contains a negative drag coefficient";
    }
    return null;
}

fn validateSideForce(cy_beta_per_rad: f64) contract.ParamCheck {
    if (!contract.isFinite(cy_beta_per_rad)) return "cy_beta_per_rad must be finite";
    return null;
}

pub const Linear = struct {
    area_m2: f64,
    aspect_ratio: f64,
    cl_alpha_per_rad: f64,
    cd0: f64,
    /// Span efficiency factor e of the induced drag, 1.0 for an elliptic lift distribution.
    oswald: f64,
    alpha_stall_rad: f64,
    cl0: f64 = 0.0,
    /// Side-force coefficient slope, positive for a force along local `+y` with positive beta.
    cy_beta_per_rad: f64 = 0.0,

    pub fn validate(self: *const Linear) contract.ParamCheck {
        if (validateLinear(
            self.area_m2,
            self.aspect_ratio,
            self.cl_alpha_per_rad,
            self.cd0,
            self.oswald,
            self.alpha_stall_rad,
            self.cl0,
        )) |message| return message;
        return validateSideForce(self.cy_beta_per_rad);
    }

    fn coefficients(self: *const Linear, flow: base.Flow) Coefficients {
        assert(self.area_m2 > 0.0 and self.aspect_ratio > 0.0 and self.oswald > 0.0);
        assert(contract.isFinite(self.cl0));
        if (flow.density < 0.0) return .{};

        const alpha = flow.alpha();
        const limited = std.math.clamp(alpha, -self.alpha_stall_rad, self.alpha_stall_rad);
        const speed = flow.airspeed();
        const q_s = 0.5 * flow.density * speed * speed * self.area_m2;
        const cl = self.cl0 + self.cl_alpha_per_rad * limited;
        const cd = self.cd0 + cl * cl / (std.math.pi * self.oswald * self.aspect_ratio);
        return .{
            .lift = q_s * cl,
            .drag = q_s * cd,
            .validity = if (@abs(alpha) > self.alpha_stall_rad) .beyond_envelope else .valid,
        };
    }

    pub fn outputs(
        self: *const Linear,
        x: Model.State,
        u: Model.In,
        ctx: contract.Context,
    ) contract.Evaluated(Model.Out) {
        _ = x;
        _ = ctx;
        contract.assertFiniteFields(u);
        assert(contract.isFinite(self.cy_beta_per_rad));
        const flow = u.airflow.sample(reference_point);
        const c = self.coefficients(flow);
        const side_force = dynamicForce(self.area_m2, flow) * self.cy_beta_per_rad *
            flow.beta();
        return evaluated(c, side_force);
    }
};

pub const PolarTable = struct {
    area_m2: f64,
    /// Lift coefficient versus angle of attack [rad].
    cl: Table,
    /// Drag coefficient versus angle of attack [rad].
    cd: Table,
    /// Side-force coefficient slope, positive for a force along local `+y` with positive beta.
    cy_beta_per_rad: f64 = 0.0,

    pub fn validate(self: *const PolarTable) contract.ParamCheck {
        if (validatePolar(self.area_m2, self.cd)) |message| return message;
        return validateSideForce(self.cy_beta_per_rad);
    }

    fn coefficients(self: *const PolarTable, flow: base.Flow) Coefficients {
        assert(self.area_m2 > 0.0);
        if (flow.density < 0.0) return .{};

        const cl = self.cl.lookup(flow.alpha());
        const cd = self.cd.lookup(flow.alpha());
        const speed = flow.airspeed();
        const q_s = 0.5 * flow.density * speed * speed * self.area_m2;
        return .{
            .lift = q_s * cl.value,
            .drag = q_s * cd.value,
            .validity = cl.validity.worst(cd.validity),
        };
    }

    pub fn outputs(
        self: *const PolarTable,
        x: Model.State,
        u: Model.In,
        ctx: contract.Context,
    ) contract.Evaluated(Model.Out) {
        _ = x;
        _ = ctx;
        contract.assertFiniteFields(u);
        assert(contract.isFinite(self.cy_beta_per_rad));
        const flow = u.airflow.sample(reference_point);
        const c = self.coefficients(flow);
        const side_force = dynamicForce(self.area_m2, flow) * self.cy_beta_per_rad *
            flow.beta();
        return evaluated(c, side_force);
    }
};

// ---------------------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------------------

fn sampleWing() Linear {
    return .{
        .area_m2 = 1.2,
        .aspect_ratio = 8.0,
        .cl_alpha_per_rad = 5.0,
        .cd0 = 0.02,
        .oswald = 0.9,
        .alpha_stall_rad = 0.3,
    };
}

/// Builds the local flow that has the requested alpha, beta, speed and density.
fn flowInput(alpha: f64, beta: f64, speed: f64, density: f64) Model.In {
    const horizontal = speed * @cos(beta);
    return .{ .airflow = .{ .origin = .{
        .velocity = .{
            .x = horizontal * @cos(alpha),
            .y = speed * @sin(beta),
            .z = horizontal * @sin(alpha),
        },
        .density = density,
        .speed_of_sound = 340.0,
    } } };
}

const sample_flow = flowInput(0.05, 0.0, 30.0, 1.225);

fn forceOf(r: contract.Evaluated(Model.Out)) base.Vec3 {
    return r.value.wrench.force;
}

test "a linear wing matches the hand calculation and builds a local wrench" {
    const m: Model = .{ .linear = sampleWing() };
    const r = m.outputs(.{}, sample_flow, .{});
    const q_s = 0.5 * 1.225 * 30.0 * 30.0 * 1.2;
    const cl = 5.0 * 0.05;
    const cd = 0.02 + cl * cl / (std.math.pi * 0.9 * 8.0);
    const lift = q_s * cl;
    const drag = q_s * cd;

    try std.testing.expectApproxEqAbs(-drag, forceOf(r).x, 1e-9);
    try std.testing.expectApproxEqAbs(@as(f64, 0.0), forceOf(r).y, 1e-12);
    try std.testing.expectApproxEqAbs(-lift, forceOf(r).z, 1e-9);
    try std.testing.expectEqualDeep(base.Wrench.zero.moment, r.value.wrench.moment);
    try std.testing.expectEqual(base.Validity.valid, r.validity);
}

test "positive alpha lifts along local -z and drags along local -x" {
    const m: Model = .{ .linear = sampleWing() };
    const r = m.outputs(.{}, sample_flow, .{});
    try std.testing.expect(forceOf(r).z < 0.0);
    try std.testing.expect(forceOf(r).x < 0.0);
}

test "positive beta gives a side force along local +y" {
    var wing = sampleWing();
    wing.cy_beta_per_rad = 0.5;
    const m: Model = .{ .linear = wing };
    const beta = 0.1;
    const u = flowInput(0.05, beta, 30.0, 1.225);
    const r = m.outputs(.{}, u, .{});
    const expected = 0.5 * 1.225 * 30.0 * 30.0 * wing.area_m2 *
        wing.cy_beta_per_rad * beta;
    try std.testing.expectApproxEqRel(expected, forceOf(r).y, 1e-12);
    try std.testing.expect(m.outputs(.{}, flowInput(0.05, -beta, 30.0, 1.225), .{})
        .value.wrench.force.y < 0.0);
}

test "an elliptic wing has induced drag CL^2 / (pi AR)" {
    var wing = sampleWing();
    wing.cd0 = 0.0;
    wing.oswald = 1.0;
    const m: Model = .{ .linear = wing };
    const u = flowInput(0.1, 0.0, 25.0, 1.1);
    const r = m.outputs(.{}, u, .{});
    const q_s = 0.5 * 1.1 * 25.0 * 25.0 * wing.area_m2;
    const cl = -forceOf(r).z / q_s;
    const cdi = -forceOf(r).x / q_s;
    try std.testing.expectApproxEqRel(cl * cl / (std.math.pi * wing.aspect_ratio), cdi, 1e-12);
}

test "forces scale with area, density and speed squared" {
    var rng = base.Rng.init(3);
    const base_wing = sampleWing();
    for (0..1000) |_| {
        const speed = rng.range(1.0, 80.0);
        const alpha = rng.range(-0.25, 0.25);
        const density = rng.range(0.5, 1100.0);
        const u = flowInput(alpha, 0.0, speed, density);
        const k = rng.range(0.5, 4.0);
        const one: Model = .{ .linear = base_wing };
        var bigger = base_wing;
        bigger.area_m2 *= k;
        const scaled_area: Model = .{ .linear = bigger };

        const a = one.outputs(.{}, u, .{}).value.wrench.force;
        const b = scaled_area.outputs(.{}, u, .{}).value.wrench.force;
        try std.testing.expectApproxEqRel(k * a.x, b.x, 1e-12);
        try std.testing.expectApproxEqRel(k * a.z, b.z, 1e-12);

        const faster = flowInput(alpha, 0.0, speed * k, density);
        const c = one.outputs(.{}, faster, .{}).value.wrench.force;
        try std.testing.expectApproxEqRel(k * k * a.x, c.x, 1e-12);
    }
}

test "negative density clears the wrench and flags it" {
    var wing = sampleWing();
    wing.cy_beta_per_rad = 1.0;
    const m: Model = .{ .linear = wing };
    const r = m.outputs(.{}, flowInput(0.05, 0.1, 30.0, -1.0), .{});
    try std.testing.expectEqual(base.Validity.invalid, r.validity);
    try std.testing.expectEqualDeep(base.Wrench.zero, r.value.wrench);
}

test "beyond stall the result is clamped and flagged" {
    const m: Model = .{ .linear = sampleWing() };
    const past = m.outputs(.{}, flowInput(0.6, 0.0, 30.0, 1.225), .{});
    try std.testing.expectEqual(base.Validity.beyond_envelope, past.validity);
    const at_stall = m.outputs(.{}, flowInput(0.3, 0.0, 30.0, 1.225), .{});
    try std.testing.expectApproxEqAbs(
        at_stall.value.wrench.force.x,
        past.value.wrench.force.x,
        1e-9,
    );
    try std.testing.expectApproxEqAbs(
        at_stall.value.wrench.force.z,
        past.value.wrench.force.z,
        1e-9,
    );
}

test "a local rate gives different flow at spanwise stations" {
    var field = sample_flow.airflow;
    field.rate = .{ .z = 0.5 };
    // omega x p = (+z) x (+y) = -x, so the right tip sees less axial flow than the root.
    const root = field.sample(.{});
    const tip = field.sample(.{ .y = 1.0 });
    try std.testing.expect(tip.velocity.x < root.velocity.x);
    try std.testing.expect(tip.airspeed() < root.airspeed());
}

/// A polar table sampled from the analytic wing: the "measured" data of these tests.
fn sampledPolar(wing: Linear) !PolarTable {
    const n = 25;
    var alphas: [n]f64 = undefined;
    var cls: [n]f64 = undefined;
    var cds: [n]f64 = undefined;
    for (0..n) |i| {
        const a = -wing.alpha_stall_rad + 2.0 * wing.alpha_stall_rad *
            @as(f64, @floatFromInt(i)) / (n - 1);
        alphas[i] = a;
        cls[i] = wing.cl0 + wing.cl_alpha_per_rad * a;
        cds[i] = wing.cd0 + cls[i] * cls[i] / (std.math.pi * wing.oswald * wing.aspect_ratio);
    }
    return .{
        .area_m2 = wing.area_m2,
        .cl = try Table.init(&alphas, &cls),
        .cd = try Table.init(&alphas, &cds),
        .cy_beta_per_rad = wing.cy_beta_per_rad,
    };
}

test "a table sampled from the analytic model gives nearly the same answer" {
    const wing = sampleWing();
    const analytic: Model = .{ .linear = wing };
    const measured: Model = .{ .polar_table = try sampledPolar(wing) };
    var rng = base.Rng.init(81);
    for (0..2000) |_| {
        const u = flowInput(
            rng.range(-0.3, 0.3),
            rng.range(-0.2, 0.2),
            rng.range(5.0, 60.0),
            rng.range(0.8, 1.3),
        );
        const a = analytic.outputs(.{}, u, .{});
        const b = measured.outputs(.{}, u, .{});
        try std.testing.expectEqual(base.Validity.valid, b.validity);
        try std.testing.expectApproxEqAbs(-forceOf(a).z, -forceOf(b).z, 1e-9);
        try std.testing.expectApproxEqRel(-forceOf(a).x, -forceOf(b).x, 0.01);
        try std.testing.expectEqual(forceOf(a).y, forceOf(b).y);
    }
}

test "outside the measured alpha range the table flags the result" {
    const measured: Model = .{ .polar_table = try sampledPolar(sampleWing()) };
    try std.testing.expectEqual(
        base.Validity.beyond_envelope,
        measured.outputs(.{}, flowInput(0.9, 0.0, 30.0, 1.225), .{}).validity,
    );
}

test "wing parameters are validated" {
    const ok: Model = .{ .linear = sampleWing() };
    try std.testing.expectEqual(@as(contract.ParamCheck, null), ok.validate());

    var wing = sampleWing();
    wing.area_m2 = -1.0;
    const negative_area: Model = .{ .linear = wing };
    try std.testing.expectEqualStrings("area_m2 must be positive", negative_area.validate().?);

    wing = sampleWing();
    wing.oswald = 2.0;
    const too_efficient: Model = .{ .linear = wing };
    try std.testing.expectEqualStrings(
        "oswald above 1.2 is not physical for a single surface",
        too_efficient.validate().?,
    );

    wing = sampleWing();
    wing.cy_beta_per_rad = std.math.nan(f64);
    const bad_slope: Model = .{ .linear = wing };
    try std.testing.expectEqualStrings("cy_beta_per_rad must be finite", bad_slope.validate().?);

    var polar = try sampledPolar(sampleWing());
    polar.cd.ys[3] = -0.01;
    const negative_drag: Model = .{ .polar_table = polar };
    try std.testing.expect(negative_drag.validate() != null);
}

test "every wing model honors the component contract" {
    contract.assertKind(Model);
    var rng = base.Rng.init(91);
    const models = [_]Model{
        .{ .linear = sampleWing() },
        .{ .polar_table = try sampledPolar(sampleWing()) },
    };
    for (&models) |*m| try contract.expectKindContract(Model, m, &rng, 2000);
}
