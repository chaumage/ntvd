//! End-to-end architectures that exercise the model layer the way an engineer will.
//!
//! These are the tests that prove the abstractions hold together: a physical feedback loop
//! compiles without a solver, a measured table replaces an analytic model without touching
//! the wiring, and evaluation survives garbage.

const std = @import("std");
const base = @import("base");
const spec_mod = @import("spec.zig");
const storage_mod = @import("storage.zig");
const plan_mod = @import("plan.zig");
const compile_mod = @import("compile.zig");
const Diagnostic = @import("diagnostic.zig").Diagnostic;
const components_mod = @import("components");

const Spec = spec_mod.Spec;
const Plan = plan_mod.Plan;
const Workspace = plan_mod.Workspace;

/// Comfortably larger than any scenario plan; the exact size is `bytesNeeded(spec)`.
const test_plan_bytes = 256 * 1024;
const test_ws_bytes = 8 * 1024;

fn airflowSource() spec_mod.ComponentSpec {
    return .{ .name = "flow", .component = .{ .airflow = .{ .freestream = .{} } } };
}

/// Every powered/glider scenario shares one body-frame field source.
fn bodyAirflowWires() [4]spec_mod.ConnectionSpec {
    return .{
        .{ .from = "body.velocity_body", .to = "flow.velocity_body" },
        .{ .from = "body.rate_body", .to = "flow.rate_body" },
        .{ .from = "air.density", .to = "flow.density" },
        .{ .from = "air.speed_of_sound", .to = "flow.speed_of_sound" },
    };
}

fn airflowFrom(ws: *const Workspace, index: u16) base.Airflow {
    const s = ws.signals[index..][0..8];
    return .{
        .origin = .{
            .velocity = .{ .x = s[0], .y = s[1], .z = s[2] },
            .density = s[3],
            .speed_of_sound = s[4],
        },
        .rate = .{ .x = s[5], .y = s[6], .z = s[7] },
    };
}

/// Reads the generated supply output that actually drives a component's airflow input.
fn suppliedFlow(plan: *const Plan, ws: *const Workspace, name: []const u8) base.Airflow {
    const node = &plan.nodes[plan.nodeIndex(name).?];
    const sig = node.component.signature();
    const port = sig.inputIndex("airflow").?;
    const link = plan.links[node.inputs[port].first];
    return airflowFrom(ws, link.source);
}

fn compileOrFail(spec: *const Spec, buffer: storage_mod.Buffer, diag: *Diagnostic) !*Plan {
    return compile_mod.compileInto(buffer, spec, diag) catch |err| {
        std.debug.print("compile failed: {s}\n", .{diag.message()});
        return err;
    };
}

test "random architectures of gains evaluate to the product of their gains" {
    // A property test of the plan machinery: a random chain, declared in random order,
    // must evaluate to x * k1 * k2 * ... regardless of declaration order.
    var plan_storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var ws_storage: [test_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var rng = base.Rng.init(2468);
    for (0..200) |_| {
        const n = 1 + rng.below(20);
        var order: [20]u32 = undefined;
        for (0..n) |i| order[i] = @intCast(i);
        for (0..n) |i| std.mem.swap(u32, &order[i], &order[rng.below(n)]);

        var names: [20][8]u8 = undefined;
        var name_len: [20]usize = undefined;
        var specs: [20]spec_mod.ComponentSpec = undefined;
        var gains: [20]f64 = undefined;
        var conns: [20]spec_mod.ConnectionSpec = undefined;
        var from_buf: [20][12]u8 = undefined;
        var to_buf: [20][12]u8 = undefined;

        for (0..n) |i| gains[i] = rng.range(0.5, 1.5);
        // Component `order[slot]` holds chain position `slot`'s gain in declaration slot.
        for (0..n) |slot| {
            const label = std.fmt.bufPrint(&names[slot], "g{d}", .{slot}) catch unreachable;
            name_len[slot] = label.len;
            specs[slot] = .{
                .name = names[slot][0..name_len[slot]],
                .component = .{ .gain = .{ .linear = .{ .k = gains[slot] } } },
            };
        }
        // Chain follows the shuffled order: order[0] -> order[1] -> ...
        var expected: f64 = 3.0;
        var n_conn: usize = 0;
        const first = std.fmt.bufPrint(&to_buf[0], "g{d}.x", .{order[0]}) catch unreachable;
        conns[0] = .{ .from = "x", .to = first };
        n_conn = 1;
        for (0..n) |i| expected *= gains[order[i]];
        for (1..n) |i| {
            const f = std.fmt.bufPrint(&from_buf[i], "g{d}.y", .{order[i - 1]}) catch unreachable;
            const t = std.fmt.bufPrint(&to_buf[i], "g{d}.x", .{order[i]}) catch unreachable;
            conns[n_conn] = .{ .from = f, .to = t };
            n_conn += 1;
        }

        const spec: Spec = .{
            .components = specs[0..n],
            .externals = &.{.{ .name = "x", .dim = base.dim.dimensionless }},
            .connections = conns[0..n_conn],
        };
        var diag: Diagnostic = .{};
        const plan = try compileOrFail(&spec, &plan_storage, &diag);
        const ws = Workspace.into(plan, &ws_storage);
        _ = plan.evaluate(&.{}, &.{3.0}, ws);
        var tail_buf: [12]u8 = undefined;
        const tail = std.fmt.bufPrint(&tail_buf, "g{d}.y", .{order[n - 1]}) catch unreachable;
        try std.testing.expectApproxEqRel(expected, ws.signals[plan.signalIndex(tail).?], 1e-12);
    }
}

/// A small 3D aircraft: two wings, one thruster and one shared airflow field source.
/// Gravity is off so the test isolates the aerodynamic and propulsive forces.
pub const aircraft = struct {
    pub const mass_kg = 2.0;
    pub const area_m2 = 1.2;
    pub const thrust_n = 40.0;
    pub const v_max_ms = 60.0;
    pub const density = 1.225;
    pub const velocity = base.Vec3{ .x = 30.0, .z = 2.0 };

    pub const externals = [_]spec_mod.ExternalSpec{
        .{ .name = "altitude", .dim = base.dim.length },
        .{ .name = "throttle", .dim = base.dim.dimensionless },
    };

    const initial = components_mod.body.initialState(.{ .velocity_body = velocity });

    pub fn wingModel() components_mod.wing.Model {
        return .{ .linear = .{
            .area_m2 = area_m2,
            .aspect_ratio = 8.0,
            .cl_alpha_per_rad = 5.0,
            .cd0 = 0.02,
            .oswald = 0.9,
            .alpha_stall_rad = 0.3,
        } };
    }

    pub fn components() [6]spec_mod.ComponentSpec {
        const left: spec_mod.Placement = .{ .position_m = .{ .y = 1.0 } };
        const right: spec_mod.Placement = .{ .position_m = .{ .y = -1.0 } };
        return .{
            .{
                .name = "body",
                .component = .{ .body = .{ .six_dof = .{
                    .mass_kg = mass_kg,
                    .inertia_kg_m2 = .{ .x = 0.5, .y = 1.0, .z = 1.5 },
                    .gravity_m_s2 = 0.0,
                } } },
                .initial_state = &initial,
            },
            .{
                .name = "air",
                .component = .{ .air = .{ .fixed = .{
                    .density_kg_m3 = density,
                    .speed_of_sound_ms = 340.0,
                } } },
            },
            airflowSource(),
            .{ .name = "left_wing", .component = .{ .wing = wingModel() }, .placement = left },
            .{ .name = "right_wing", .component = .{ .wing = wingModel() }, .placement = right },
            .{
                .name = "motor",
                .component = .{ .thruster = .{ .linear_decay = .{
                    .static_thrust_n = thrust_n,
                    .max_speed_ms = v_max_ms,
                    .max_crossflow_ms = 10.0,
                } } },
            },
        };
    }

    pub const connections = [_]spec_mod.ConnectionSpec{
        .{ .from = "altitude", .to = "air.altitude" },
    } ++ bodyAirflowWires() ++ [_]spec_mod.ConnectionSpec{
        .{ .from = "throttle", .to = "motor.throttle" },
        .{ .from = "flow.airflow", .to = "left_wing.airflow", .attachment = .airflow },
        .{ .from = "flow.airflow", .to = "right_wing.airflow", .attachment = .airflow },
        .{ .from = "flow.airflow", .to = "motor.airflow", .attachment = .airflow },
        .{ .from = "left_wing.wrench", .to = "body.mount", .attachment = .rigid },
        .{ .from = "right_wing.wrench", .to = "body.mount", .attachment = .rigid },
        .{ .from = "motor.wrench", .to = "body.mount", .attachment = .rigid },
    };

    pub fn spec(comps: *const [6]spec_mod.ComponentSpec) Spec {
        return .{ .components = comps, .externals = &externals, .connections = &connections };
    }

    pub const forces = struct { lift: f64, drag: f64, thrust: f64 };

    pub fn forcesAt(throttle: f64) forces {
        const speed = velocity.norm();
        const axial = velocity.x; // the thruster sits on the body axis
        const alpha = std.math.atan2(velocity.z, velocity.x);
        const q_s = 0.5 * density * speed * speed * area_m2;
        const cl = 5.0 * alpha;
        const cd = 0.02 + cl * cl / (std.math.pi * 0.9 * 8.0);
        return .{
            .lift = q_s * cl,
            .drag = q_s * cd,
            .thrust = throttle * thrust_n * @max(0.0, 1.0 - axial / v_max_ms),
        };
    }
};

test "a 3D aircraft: local airflow drives wings whose forces reach the body" {
    var plan_storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var ws_storage: [test_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const comps = aircraft.components();
    const plan = try compileOrFail(&aircraft.spec(&comps), &plan_storage, &diag);
    const ws = Workspace.into(plan, &ws_storage);

    try std.testing.expectEqual(@as(u16, 12), plan.n_nodes);
    try std.testing.expectEqual(@as(u16, 13), plan.n_states);

    var x: [13]f64 = undefined;
    plan.copyInitialState(&x);
    var dx: [13]f64 = undefined;
    const externals = [_]f64{ 0.0, 1.0 };
    const validity = plan.rhs(&x, &externals, ws, &dx);
    try std.testing.expectEqual(base.Validity.valid, validity);

    // One field is supplied locally to every consumer; each sees the same undisturbed flow.
    const alpha = std.math.atan2(aircraft.velocity.z, aircraft.velocity.x);
    const speed = aircraft.velocity.norm();
    for ([_][]const u8{ "left_wing", "right_wing", "motor" }) |name| {
        const field = suppliedFlow(plan, ws, name);
        const flow: base.Flow = .{ .velocity = field.origin.velocity };
        try std.testing.expectApproxEqAbs(alpha, flow.alpha(), 1e-12);
        try std.testing.expectApproxEqAbs(@as(f64, 0.0), flow.beta(), 1e-12);
        try std.testing.expectApproxEqAbs(speed, flow.airspeed(), 1e-12);
        try std.testing.expectApproxEqAbs(aircraft.density, field.origin.density, 1e-12);
    }

    const f = aircraft.forcesAt(1.0);
    const left = plan.signalSlots("left_wing.wrench").?;
    try std.testing.expectApproxEqRel(-f.drag, ws.signals[left.index], 1e-12);
    try std.testing.expectApproxEqRel(-f.lift, ws.signals[left.index + 2], 1e-12);
    const motor = plan.signalSlots("motor.wrench").?;
    try std.testing.expectApproxEqRel(f.thrust, ws.signals[motor.index], 1e-12);

    // Gravity is off: Newton-Euler reduces to F/m in the body frame.
    const v = plan.stateIndex("body.velocity_body").?;
    try std.testing.expectApproxEqRel(
        (f.thrust - 2.0 * f.drag) / aircraft.mass_kg,
        dx[v],
        1e-12,
    );
    try std.testing.expectApproxEqAbs(@as(f64, 0.0), dx[v + 1], 1e-12);
    try std.testing.expectApproxEqRel(-f.lift, dx[v + 2], 1e-12);

    // Symmetry: the two wings cancel their roll moments and the motor is on the axis.
    const rate = plan.stateIndex("body.rate_body").?;
    for (dx[rate..][0..3]) |d| try std.testing.expectApproxEqAbs(@as(f64, 0.0), d, 1e-12);

    // A level body: position rate is body velocity and the attitude does not move.
    const position = plan.stateIndex("body.position_world").?;
    for (0..3) |i| try std.testing.expectEqual(x[v + i], dx[position + i]);
    const attitude = plan.stateIndex("body.attitude").?;
    for (dx[attitude..][0..4]) |d| try std.testing.expectEqual(@as(f64, 0.0), d);
}

test "the 3D aircraft stays total under non-finite inputs" {
    var plan_storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var ws_storage: [test_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const comps = aircraft.components();
    const plan = try compileOrFail(&aircraft.spec(&comps), &plan_storage, &diag);
    const ws = Workspace.into(plan, &ws_storage);

    const bad_values = [_]f64{ std.math.nan(f64), std.math.inf(f64), -std.math.inf(f64), 1e308 };
    var dx: [13]f64 = undefined;
    for (bad_values) |bad| {
        var x: [13]f64 = undefined;
        plan.copyInitialState(&x);
        const cases = [_]struct { x: [13]f64, ext: [2]f64 }{
            .{ .x = x, .ext = .{ bad, 1.0 } },
            .{ .x = x, .ext = .{ 0.0, bad } },
            .{ .x = x, .ext = .{ 0.0, 1.0 } },
            .{ .x = blk: {
                var poisoned = x;
                poisoned[0] = bad;
                break :blk poisoned;
            }, .ext = .{ 0.0, 1.0 } },
        };
        for (cases) |c| {
            _ = plan.rhs(&c.x, &c.ext, ws, &dx);
            for (ws.signals[plan.n_external_slots..plan.n_signals]) |s| {
                try std.testing.expect(std.math.isFinite(s));
            }
            for (dx) |d| try std.testing.expect(std.math.isFinite(d));
        }
    }
}

fn sampledWingPolar(wing: components_mod.wing.Linear) !components_mod.wing.Model {
    const Table = components_mod.wing.Table;
    const n = 25;
    var alphas: [n]f64 = undefined;
    var cls: [n]f64 = undefined;
    var cds: [n]f64 = undefined;
    for (0..n) |i| {
        const a = -wing.alpha_stall_rad + 2.0 * wing.alpha_stall_rad *
            @as(f64, @floatFromInt(i)) / (n - 1);
        alphas[i] = a;
        cls[i] = wing.cl0 + wing.cl_alpha_per_rad * a;
        cds[i] = wing.cd0 + cls[i] * cls[i] /
            (std.math.pi * wing.oswald * wing.aspect_ratio);
    }
    return .{ .polar_table = .{
        .area_m2 = wing.area_m2,
        .cl = try Table.init(&alphas, &cls),
        .cd = try Table.init(&alphas, &cds),
        .cy_beta_per_rad = wing.cy_beta_per_rad,
    } };
}

test "swapping the wing model for measured data leaves the wiring untouched" {
    const analytic = aircraft.wingModel();
    const measured = try sampledWingPolar(analytic.linear);
    var storage_a: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var storage_m: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var ws_storage_a: [test_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var ws_storage_m: [test_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag_a: Diagnostic = .{};
    var diag_m: Diagnostic = .{};
    var comps_a = aircraft.components();
    var comps_m = aircraft.components();
    comps_m[3].component = .{ .wing = measured };
    comps_m[4].component = .{ .wing = measured };
    const plan_a = try compileOrFail(&aircraft.spec(&comps_a), &storage_a, &diag_a);
    const plan_m = try compileOrFail(&aircraft.spec(&comps_m), &storage_m, &diag_m);
    const ws_a = Workspace.into(plan_a, &ws_storage_a);
    const ws_m = Workspace.into(plan_m, &ws_storage_m);

    // Same connections, layout and order: only the model inside two nodes differs.
    try std.testing.expectEqual(plan_a.n_nodes, plan_m.n_nodes);
    try std.testing.expectEqual(plan_a.n_links, plan_m.n_links);
    try std.testing.expectEqual(plan_a.n_signals, plan_m.n_signals);
    try std.testing.expectEqualSlices(
        u16,
        plan_a.order[0..plan_a.n_nodes],
        plan_m.order[0..plan_m.n_nodes],
    );
    const left_a = plan_a.nodeIndex("left_wing").?;
    const left_m = plan_m.nodeIndex("left_wing").?;
    try std.testing.expectEqualStrings("linear", plan_a.nodes[left_a].component.modelName());
    try std.testing.expectEqualStrings("polar_table", plan_m.nodes[left_m].component.modelName());

    var x_a: [13]f64 = undefined;
    var x_m: [13]f64 = undefined;
    plan_a.copyInitialState(&x_a);
    plan_m.copyInitialState(&x_m);
    // Alpha zero is a table node, so the sampled polar reproduces the analytic model exactly.
    const v_idx = plan_a.stateIndex("body.velocity_body").?;
    x_a[v_idx + 2] = 0.0;
    x_m[v_idx + 2] = 0.0;
    var dx_a: [13]f64 = undefined;
    var dx_m: [13]f64 = undefined;
    const ext = [_]f64{ 0.0, 1.0 };
    const v_a = plan_a.rhs(&x_a, &ext, ws_a, &dx_a);
    const v_m = plan_m.rhs(&x_m, &ext, ws_m, &dx_m);
    try std.testing.expectEqual(base.Validity.valid, v_a);
    try std.testing.expectEqual(base.Validity.valid, v_m);

    const wing_a = plan_a.signalSlots("left_wing.wrench").?;
    const wing_m = plan_m.signalSlots("left_wing.wrench").?;
    try std.testing.expectApproxEqRel(
        ws_a.signals[wing_a.index],
        ws_m.signals[wing_m.index],
        1.0e-9,
    );
    try std.testing.expectApproxEqRel(
        ws_a.signals[wing_a.index + 2],
        ws_m.signals[wing_m.index + 2],
        1.0e-9,
    );
    try std.testing.expectApproxEqRel(dx_a[v_idx], dx_m[v_idx], 1.0e-9);
}

test "leaving the measured wing range is reported through the architecture" {
    const Table = components_mod.wing.Table;
    const alphas = [_]f64{ -0.01, 0.0, 0.01 };
    const narrow: components_mod.wing.Model = .{ .polar_table = .{
        .area_m2 = aircraft.area_m2,
        .cl = try Table.init(&alphas, &.{ -0.05, 0.0, 0.05 }),
        .cd = try Table.init(&alphas, &.{ 0.02, 0.02, 0.02 }),
    } };
    var plan_storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var ws_storage: [test_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    var comps = aircraft.components();
    comps[3].component = .{ .wing = narrow };
    comps[4].component = .{ .wing = narrow };
    const plan = try compileOrFail(&aircraft.spec(&comps), &plan_storage, &diag);
    const ws = Workspace.into(plan, &ws_storage);

    var x: [13]f64 = undefined;
    plan.copyInitialState(&x);
    var dx: [13]f64 = undefined;
    const ext = [_]f64{ 0.0, 1.0 };
    const v_idx = plan.stateIndex("body.velocity_body").?;

    x[v_idx + 2] = 0.0;
    const inside = plan.rhs(&x, &ext, ws, &dx);
    try std.testing.expectEqual(base.Validity.valid, inside);

    x[v_idx + 2] = aircraft.velocity.z;
    const outside = plan.rhs(&x, &ext, ws, &dx);
    try std.testing.expectEqual(base.Validity.beyond_envelope, outside);
    try std.testing.expectEqual(
        base.Validity.beyond_envelope,
        ws.validity[plan.nodeIndex("left_wing").?],
    );
    try std.testing.expectEqual(base.Validity.valid, ws.validity[plan.nodeIndex("air").?]);
}

/// A gravity-on aircraft for trim: two symmetric wings, an axial thruster and fixed air.
/// The trim analysis binds alpha to the body velocity and attitude states, leaving throttle as
/// the one control external. Parameters are chosen so the level-flight equilibrium is inside
/// the linear wing envelope and the throttle is mid-range.
pub const trim_aircraft = struct {
    pub const mass_kg = 50.0;
    pub const area_m2 = 1.2;
    pub const aspect_ratio = 8.0;
    pub const cl_alpha_per_rad = 5.0;
    pub const cd0 = 0.02;
    pub const oswald = 0.9;
    pub const alpha_stall_rad = 0.3;
    pub const static_thrust_n = 200.0;
    pub const max_speed_ms = 60.0;
    pub const density = 1.225;
    pub const speed_ms = 20.0;
    pub const gravity_m_s2 = base.units.g0;

    pub const externals = [_]spec_mod.ExternalSpec{
        .{ .name = "altitude", .dim = base.dim.length },
        .{ .name = "throttle", .dim = base.dim.dimensionless },
    };

    pub fn wingModel() components_mod.wing.Model {
        return .{ .linear = .{
            .area_m2 = area_m2,
            .aspect_ratio = aspect_ratio,
            .cl_alpha_per_rad = cl_alpha_per_rad,
            .cd0 = cd0,
            .oswald = oswald,
            .alpha_stall_rad = alpha_stall_rad,
        } };
    }

    pub fn components() [6]spec_mod.ComponentSpec {
        const left: spec_mod.Placement = .{ .position_m = .{ .y = 1.0 } };
        const right: spec_mod.Placement = .{ .position_m = .{ .y = -1.0 } };
        return .{
            .{ .name = "body", .component = .{ .body = .{ .six_dof = .{
                .mass_kg = mass_kg,
                .inertia_kg_m2 = .{ .x = 2.0, .y = 3.0, .z = 4.0 },
            } } } },
            .{
                .name = "air",
                .component = .{ .air = .{ .fixed = .{
                    .density_kg_m3 = density,
                    .speed_of_sound_ms = 340.0,
                } } },
            },
            airflowSource(),
            .{ .name = "left_wing", .component = .{ .wing = wingModel() }, .placement = left },
            .{ .name = "right_wing", .component = .{ .wing = wingModel() }, .placement = right },
            .{
                .name = "motor",
                .component = .{ .thruster = .{ .linear_decay = .{
                    .static_thrust_n = static_thrust_n,
                    .max_speed_ms = max_speed_ms,
                    .max_crossflow_ms = 10.0,
                } } },
            },
        };
    }

    pub const connections = [_]spec_mod.ConnectionSpec{
        .{ .from = "altitude", .to = "air.altitude" },
    } ++ bodyAirflowWires() ++ [_]spec_mod.ConnectionSpec{
        .{ .from = "throttle", .to = "motor.throttle" },
        .{ .from = "flow.airflow", .to = "left_wing.airflow", .attachment = .airflow },
        .{ .from = "flow.airflow", .to = "right_wing.airflow", .attachment = .airflow },
        .{ .from = "flow.airflow", .to = "motor.airflow", .attachment = .airflow },
        .{ .from = "left_wing.wrench", .to = "body.mount", .attachment = .rigid },
        .{ .from = "right_wing.wrench", .to = "body.mount", .attachment = .rigid },
        .{ .from = "motor.wrench", .to = "body.mount", .attachment = .rigid },
    };

    pub fn spec(comps: *const [6]spec_mod.ComponentSpec) Spec {
        return .{ .components = comps, .externals = &externals, .connections = &connections };
    }

    pub const Forces = struct {
        lift: f64,
        drag: f64,
        thrust: f64,
    };

    /// Per-wing lift and drag, and total thrust, at the scenario's reference speed.
    pub fn forces(alpha: f64, throttle: f64) Forces {
        return .{
            .lift = wingLift(alpha, speed_ms),
            .drag = wingDrag(alpha, speed_ms),
            .thrust = thrust(throttle, axialSpeed(alpha, speed_ms)),
        };
    }

    /// Per-wing lift at a given alpha and airspeed.
    pub fn wingLift(alpha: f64, airspeed_ms: f64) f64 {
        return 0.5 * density * airspeed_ms * airspeed_ms * area_m2 * cl_alpha_per_rad * alpha;
    }

    /// Per-wing drag at a given alpha and airspeed.
    pub fn wingDrag(alpha: f64, airspeed_ms: f64) f64 {
        const cl = cl_alpha_per_rad * alpha;
        const cd = cd0 + cl * cl / (std.math.pi * oswald * aspect_ratio);
        return 0.5 * density * airspeed_ms * airspeed_ms * area_m2 * cd;
    }

    /// Axial component of the body-frame velocity for a flight path at `alpha`.
    pub fn axialSpeed(alpha: f64, airspeed_ms: f64) f64 {
        return airspeed_ms * @cos(alpha);
    }

    /// Available thrust at a throttle setting and axial speed.
    pub fn thrust(throttle: f64, axial_ms: f64) f64 {
        return throttle * static_thrust_n * (1.0 - axial_ms / max_speed_ms);
    }

    /// Body-frame velocity derivatives when pitch equals alpha and rate is zero.
    pub fn balance(alpha: f64, throttle: f64) base.Vec3 {
        const f = forces(alpha, throttle);
        return .{
            .x = (f.thrust - 2.0 * f.drag) / mass_kg - gravity_m_s2 * @sin(alpha),
            .y = 0.0,
            .z = -2.0 * f.lift / mass_kg + gravity_m_s2 * @cos(alpha),
        };
    }
};

/// An unpowered aircraft for envelope tests: two symmetric wings, fixed air and gravity.
/// The two wings share `area_m2` equally, so `forces` and `terminalSpeed` use total area.
pub const glider = struct {
    pub const mass_kg = 12.0;
    pub const area_m2 = 1.0;
    pub const aspect_ratio = 8.0;
    pub const cl_alpha_per_rad = 5.0;
    pub const cd0 = 0.05;
    pub const oswald = 0.9;
    pub const alpha_stall_rad = 0.3;
    pub const density = 1.225;
    pub const gravity_m_s2 = base.units.g0;

    pub const externals = [_]spec_mod.ExternalSpec{
        .{ .name = "altitude", .dim = base.dim.length },
    };

    pub fn wingModel() components_mod.wing.Model {
        return .{ .linear = .{
            .area_m2 = area_m2 / 2.0,
            .aspect_ratio = aspect_ratio,
            .cl_alpha_per_rad = cl_alpha_per_rad,
            .cd0 = cd0,
            .oswald = oswald,
            .alpha_stall_rad = alpha_stall_rad,
        } };
    }

    pub fn components() [5]spec_mod.ComponentSpec {
        const left: spec_mod.Placement = .{ .position_m = .{ .y = 1.0 } };
        const right: spec_mod.Placement = .{ .position_m = .{ .y = -1.0 } };
        return .{
            .{ .name = "body", .component = .{ .body = .{ .six_dof = .{
                .mass_kg = mass_kg,
                .inertia_kg_m2 = .{ .x = 1.0, .y = 2.0, .z = 2.5 },
            } } } },
            .{
                .name = "air",
                .component = .{ .air = .{ .fixed = .{
                    .density_kg_m3 = density,
                    .speed_of_sound_ms = 340.0,
                } } },
            },
            airflowSource(),
            .{ .name = "left_wing", .component = .{ .wing = wingModel() }, .placement = left },
            .{ .name = "right_wing", .component = .{ .wing = wingModel() }, .placement = right },
        };
    }

    pub const connections = [_]spec_mod.ConnectionSpec{
        .{ .from = "altitude", .to = "air.altitude" },
    } ++ bodyAirflowWires() ++ [_]spec_mod.ConnectionSpec{
        .{ .from = "flow.airflow", .to = "left_wing.airflow", .attachment = .airflow },
        .{ .from = "flow.airflow", .to = "right_wing.airflow", .attachment = .airflow },
        .{ .from = "left_wing.wrench", .to = "body.mount", .attachment = .rigid },
        .{ .from = "right_wing.wrench", .to = "body.mount", .attachment = .rigid },
    };

    pub fn spec(comps: *const [5]spec_mod.ComponentSpec) Spec {
        return .{ .components = comps, .externals = &externals, .connections = &connections };
    }

    pub const Forces = struct { lift: f64, drag: f64 };

    /// Total lift and drag of both wings at a given alpha and airspeed.
    pub fn forces(alpha: f64, speed_ms: f64) Forces {
        const q = 0.5 * density * speed_ms * speed_ms;
        const cl = cl_alpha_per_rad * alpha;
        const cd = cd0 + cl * cl / (std.math.pi * oswald * aspect_ratio);
        return .{
            .lift = q * area_m2 * cl,
            .drag = q * area_m2 * cd,
        };
    }

    /// Terminal speed in a vertical NED `+z` dive, where drag balances weight at alpha zero.
    pub fn terminalSpeed() f64 {
        return @sqrt(2.0 * mass_kg * gravity_m_s2 / (density * area_m2 * cd0));
    }
};
