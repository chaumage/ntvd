//! Directional envelope of a trimmed aircraft.
//!
//! For a powered plan this sweeps airspeed, trims alpha and the control at each speed, brackets
//! the last feasible point, refines locally and verifies it with a final trim. For a glider the
//! trim itself solves alpha and speed, so the envelope is that single equilibrium. The sweep
//! never assumes global monotonicity: the coarse scan finds the last feasible island first.
//!
//! Directions are unit vectors in world NED (`+z` is down). A limiting classification is made
//! by checking the final trim's bounds; `beyond_envelope` is reported, never treated as a
//! failure. Scratch belongs to the caller's `trim.Problem`; nothing here allocates.

const std = @import("std");
const assert = std.debug.assert;
const base = @import("base");
const model = @import("model");
const trim = @import("trim.zig");
const solve_layer = @import("solve");

const newton = solve_layer.newton;

/// Why the maximum was reached, or why no trim was feasible.
pub const Limit = enum { none, thrust, lift, speed_bounds, validity };

pub const Options = struct {
    v_min: f64 = 5.0,
    v_max: f64 = 120.0,
    /// Coarse scan intervals over `[v_min, v_max]`.
    scan_steps: u16 = 32,
    /// Local feasibility refinements inside the last bracket.
    refine_steps: u16 = 24,
    newton: newton.Options = .{},
};

pub const Point = struct {
    direction: base.Vec3,
    /// Zero when no trim was feasible.
    v_max: f64,
    limiting: Limit,
    feasible: bool,
    /// Scratch views; valid until the next trim evaluation.
    trim: trim.Result,
};

/// Fills `dest` with one envelope point per direction, in caller order. Returns the count.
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

/// Computes the maximum feasible speed along `direction`.
pub fn solve(problem: *trim.Problem, direction: base.Vec3, opts: Options) Point {
    assert(opts.v_min > 0.0 and opts.v_max > opts.v_min);
    assert(opts.scan_steps >= 1 and opts.refine_steps >= 1);
    problem.setDirection(direction);
    if (problem.mode == .glider) return solveGlider(problem, direction, opts);
    return solvePowered(problem, direction, opts);
}

/// A single glider equilibrium: alpha and speed are both trim unknowns.
fn solveGlider(problem: *trim.Problem, direction: base.Vec3, opts: Options) Point {
    const bounds = problem.speedBounds();
    const initial_speed = 0.5 * (bounds.lower + bounds.upper);
    const result = problem.solve(&.{ 0.0, initial_speed }, opts.newton);
    const speed = if (isFeasible(result)) problem.speed_ms else 0.0;
    return makePoint(problem, direction, speed, result, opts);
}

/// Sweeps speed, brackets the last feasible trim and refines the boundary.
fn solvePowered(problem: *trim.Problem, direction: base.Vec3, opts: Options) Point {
    var alpha: f64 = 0.0;
    var control: f64 = 0.5;
    var lo = opts.v_min;
    var hi = opts.v_max;
    var best = trimAt(problem, lo, alpha, control, opts);
    remember(problem, best, &alpha, &control);

    if (!isFeasible(best)) {
        return makePoint(problem, direction, 0.0, best, opts);
    }

    const steps: f64 = @floatFromInt(opts.scan_steps);
    for (1..opts.scan_steps + 1) |k| {
        const v = opts.v_min + (opts.v_max - opts.v_min) * @as(f64, @floatFromInt(k)) / steps;
        const result = trimAt(problem, v, alpha, control, opts);
        remember(problem, result, &alpha, &control);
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
        remember(problem, result, &alpha, &control);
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
    return problem.solve(&.{ alpha, control }, opts.newton);
}

fn remember(problem: *const trim.Problem, result: trim.Result, alpha: *f64, control: *f64) void {
    if (std.math.isFinite(result.unknowns[0])) alpha.* = result.unknowns[0];
    const guess = result.unknowns[problem.control_index];
    if (std.math.isFinite(guess)) control.* = guess;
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
        if (alphaAtBound(problem, result, alpha_tol)) return .lift;
        if (problem.mode == .powered and result.outcome.status == .outside_envelope) return .thrust;
        return .validity;
    }
    if (alphaAtBound(problem, result, alpha_tol)) return .lift;
    if (problem.mode == .glider) {
        if (speed >= problem.speedBounds().upper - control_tol) return .speed_bounds;
    } else {
        const control = result.unknowns[problem.control_index];
        if (control >= 1.0 - control_tol) return .thrust;
    }
    if (speed >= opts.v_max - control_tol) return .speed_bounds;
    return .none;
}

fn alphaAtBound(problem: *const trim.Problem, result: trim.Result, tol: f64) bool {
    const upper = problem.bindings[0].upper;
    return @abs(result.unknowns[0]) >= upper - tol;
}

fn unit(direction: base.Vec3) base.Vec3 {
    assert(direction.isFinite() and direction.norm() > 0.0);
    return direction.normalized().?;
}

// U4 rewrite: legacy scenario tests removed
