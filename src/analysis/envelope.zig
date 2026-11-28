//! Directional envelope of a trimmed multibody aircraft.
//!
//! For a powered plan this sweeps airspeed, trims alpha and the control at each speed, brackets
//! the last feasible point, refines locally and verifies it with a final trim. For a glider the
//! trim itself solves alpha and speed, so the envelope is that single equilibrium.
//!
//! Directions are unit vectors in world NED (`+z` is down). Beyond-envelope trims are reported,
//! never treated as a hard failure. Scratch belongs to the caller's `trim.Problem`.

const std = @import("std");
const assert = std.debug.assert;
const base = @import("base");
const model = @import("model");
const trim = @import("trim.zig");
const solve_layer = @import("solve");

const newton = solve_layer.newton;

pub const Limit = enum { none, thrust, lift, speed_bounds, validity };

pub const Options = struct {
    v_min: f64 = 5.0,
    v_max: f64 = 120.0,
    scan_steps: u16 = 32,
    refine_steps: u16 = 24,
    newton: newton.Options = .{},
};

pub const Point = struct {
    direction: base.Vec3,
    v_max: f64,
    limiting: Limit,
    feasible: bool,
    trim: trim.Result,
};

pub fn sweep(
    problem: *trim.Problem,
    directions: []const base.Vec3,
    dest: []Point,
    opts: Options,
) usize {
    assert(dest.len >= directions.len);
    for (directions, 0..) |direction, i| dest[i] = solve(problem, direction, opts);
    return directions.len;
}

pub fn solve(problem: *trim.Problem, direction: base.Vec3, opts: Options) Point {
    assert(opts.v_min > 0.0 and opts.v_max > opts.v_min);
    assert(opts.scan_steps >= 1 and opts.refine_steps >= 1);
    problem.setDirection(direction);
    if (problem.mode == .glider) return solveGlider(problem, direction, opts);
    return solvePowered(problem, direction, opts);
}

fn solveGlider(problem: *trim.Problem, direction: base.Vec3, opts: Options) Point {
    const bounds = problem.speedBounds();
    const mid = 0.5 * (bounds.lower + bounds.upper);
    const initial_speed = std.math.clamp(mid, bounds.lower, bounds.upper);
    const result = problem.solve(&.{ 0.0, initial_speed }, opts.newton);
    const speed = if (isFeasible(result)) problem.speed_ms else 0.0;
    return makePoint(problem, direction, speed, result, opts);
}

fn solvePowered(problem: *trim.Problem, direction: base.Vec3, opts: Options) Point {
    var alpha: f64 = 0.0;
    var control: f64 = 0.5;
    var lo = opts.v_min;
    var hi = opts.v_max;
    var best = trimAt(problem, lo, alpha, control, opts);
    remember(best, &alpha, &control);

    if (!isFeasible(best)) {
        return makePoint(problem, direction, 0.0, best, opts);
    }

    const steps: f64 = @floatFromInt(opts.scan_steps);
    for (1..opts.scan_steps + 1) |k| {
        const v = opts.v_min + (opts.v_max - opts.v_min) * @as(f64, @floatFromInt(k)) / steps;
        const result = trimAt(problem, v, alpha, control, opts);
        remember(result, &alpha, &control);
        if (isFeasible(result)) {
            lo = v;
            best = result;
        } else {
            hi = v;
            break;
        }
    }

    for (0..opts.refine_steps) |_| {
        const mid = 0.5 * (lo + hi);
        const result = trimAt(problem, mid, alpha, control, opts);
        remember(result, &alpha, &control);
        if (isFeasible(result)) {
            lo = mid;
            best = result;
        } else {
            hi = mid;
        }
    }

    const verified = trimAt(problem, lo, alpha, control, opts);
    return makePoint(problem, direction, lo, verified, opts);
}

fn trimAt(problem: *trim.Problem, speed: f64, alpha: f64, control: f64, opts: Options) trim.Result {
    problem.setSpeed(speed);
    if (problem.mode == .glider) return problem.solve(&.{ alpha, speed }, opts.newton);
    return problem.solve(&.{ alpha, control }, opts.newton);
}

fn remember(result: trim.Result, alpha: *f64, control: *f64) void {
    if (std.math.isFinite(result.unknowns[0])) alpha.* = result.unknowns[0];
    if (std.math.isFinite(result.unknowns[1])) control.* = result.unknowns[1];
}

fn isFeasible(result: trim.Result) bool {
    return result.outcome.status == .converged and result.outcome.validity != .invalid;
}

fn makePoint(
    problem: *const trim.Problem,
    direction: base.Vec3,
    speed: f64,
    result: trim.Result,
    opts: Options,
) Point {
    return .{
        .direction = unit(direction),
        .v_max = speed,
        .limiting = classify(problem, result, speed, opts),
        .feasible = isFeasible(result),
        .trim = result,
    };
}

fn classify(problem: *const trim.Problem, result: trim.Result, speed: f64, opts: Options) Limit {
    const control_tol = 1.0e-6;
    const alpha_limit = problem.bindings[0].upper;
    const alpha_tol = 1.0e-3 * @max(1.0, alpha_limit);
    if (!isFeasible(result)) {
        if (alphaAtBound(result, alpha_limit, alpha_tol)) return .lift;
        if (problem.mode == .powered and result.outcome.status == .outside_envelope) return .thrust;
        return .validity;
    }
    if (alphaAtBound(result, alpha_limit, alpha_tol)) return .lift;
    if (problem.mode == .glider) {
        if (speed >= problem.speedBounds().upper - control_tol) return .speed_bounds;
    } else {
        const control = result.unknowns[problem.control_index];
        if (control >= 1.0 - control_tol) return .thrust;
    }
    if (speed >= opts.v_max - control_tol) return .speed_bounds;
    return .none;
}

fn alphaAtBound(result: trim.Result, alpha_limit: f64, tol: f64) bool {
    return @abs(result.unknowns[0]) >= alpha_limit - tol;
}

fn unit(direction: base.Vec3) base.Vec3 {
    assert(direction.isFinite() and direction.norm() > 0.0);
    return direction.normalized().?;
}

// U4: multibody scenario tests added below.

const test_plan_bytes = 256 * 1024;
const test_ws_bytes = 256 * 1024;

const Fixture = struct {
    plan_storage: [test_plan_bytes]u8 align(model.storage_alignment) = undefined,
    ws_storage: [test_ws_bytes]u8 align(model.storage_alignment) = undefined,
    state: [32]f64 = undefined,
    ext: [4]f64 = undefined,
    dx: [32]f64 = undefined,
    baseline_powered: [2]f64 = .{ 0.0, 0.5 },
    baseline_glider: [1]f64 = .{0.0},
    diag: model.Diagnostic = .{},

    fn compile(self: *Fixture, spec: *const model.Spec) !*const model.Plan {
        return model.compileInto(&self.plan_storage, spec, &self.diag) catch |err| {
            std.debug.print("DIAG: {s}\n", .{self.diag.message()});
            return err;
        };
    }

    fn ws(self: *Fixture, plan: *const model.Plan) *model.Workspace {
        return model.Workspace.into(plan, &self.ws_storage);
    }

    fn makePowered(self: *Fixture, plan: *const model.Plan, direction: base.Vec3) !trim.Problem {
        var problem = try trim.Problem.init(
            plan,
            self.ws(plan),
            self.state[0..plan.n_states],
            self.ext[0..plan.n_external_slots],
            self.dx[0..plan.n_states],
            self.baseline_powered[0..plan.n_external_slots],
            model.scenarios.trim_aircraft.speed_ms,
        );
        const throttle = plan.signalIndex("throttle").?;
        const limit = model.scenarios.trim_aircraft.alpha_stall_rad;
        problem.configureDirection(direction, throttle, limit);
        return problem;
    }

    fn makeGlider(self: *Fixture, plan: *const model.Plan, direction: base.Vec3) !trim.Problem {
        var problem = try trim.Problem.init(
            plan,
            self.ws(plan),
            self.state[0..plan.n_states],
            self.ext[0..plan.n_external_slots],
            self.dx[0..plan.n_states],
            self.baseline_glider[0..plan.n_external_slots],
            20.0,
        );
        problem.configureGlide(direction, model.scenarios.glider.alpha_stall_rad, 10.0, 120.0);
        return problem;
    }
};

const default_opts: Options = .{ .newton = .{ .tolerance = 1e-10 } };

test "multibody glider dive matches terminal velocity" {
    var f = Fixture{};
    const spec = model.scenarios.glider.spec();
    const plan = try f.compile(&spec);
    const down = base.Vec3{ .z = 1.0 };
    var problem = try f.makeGlider(plan, down);
    const point = solve(&problem, down, default_opts);

    try std.testing.expect(point.feasible);
    try std.testing.expectEqual(newton.Status.converged, point.trim.outcome.status);
    try std.testing.expectApproxEqRel(model.scenarios.glider.terminalSpeed(), point.v_max, 1e-5);
    try std.testing.expectEqual(Limit.none, point.limiting);
}

test "multibody powered envelope is thrust-limited" {
    var f = Fixture{};
    const spec = model.scenarios.trim_aircraft.spec();
    const plan = try f.compile(&spec);
    const forward = base.Vec3{ .x = 1.0 };
    var problem = try f.makePowered(plan, forward);
    const point = solve(
        &problem,
        forward,
        .{ .v_min = 20.0, .v_max = 59.0, .newton = .{ .tolerance = 1e-10 } },
    );

    try std.testing.expect(point.feasible);
    try std.testing.expectEqual(Limit.thrust, point.limiting);
    try std.testing.expect(point.v_max > 35.0 and point.v_max < 59.0);
    const control = point.trim.unknowns[problem.control_index];
    try std.testing.expectApproxEqAbs(@as(f64, 1.0), control, 1e-6);
}

test "multibody envelope sweep is deterministic and symmetric" {
    var f = Fixture{};
    const spec = model.scenarios.trim_aircraft.spec();
    const plan = try f.compile(&spec);
    const directions = [_]base.Vec3{
        .{ .x = 1.0 },
        .{ .y = 1.0 },
        .{ .y = -1.0 },
    };
    var a: [3]Point = undefined;
    var b: [3]Point = undefined;
    var p = try f.makePowered(plan, directions[0]);
    const o: Options = .{ .v_min = 20.0, .v_max = 59.0, .newton = .{ .tolerance = 1e-10 } };
    _ = sweep(&p, &directions, &a, o);
    _ = sweep(&p, &directions, &b, o);
    for (a, b) |pa, pb| {
        try std.testing.expectEqualDeep(pa.trim.outcome, pb.trim.outcome);
        try std.testing.expectEqual(pa.v_max, pb.v_max);
        try std.testing.expectEqual(pa.limiting, pb.limiting);
    }
    try std.testing.expectEqual(a[1].v_max, a[2].v_max);
    try std.testing.expectEqual(a[1].limiting, a[2].limiting);
}
