//! Steady-flight trim of a compiled 6-DOF plan.
//!
//! A trim point is a state and a set of externals whose body velocity and rate derivatives
//! vanish. This version solves the reduced, symmetric case: wings-level flight along a given
//! world direction with an axial thruster and one control external (or an unpowered glider).
//! `alpha` is a *binding* rather than an external: for path angle `gamma` and speed `V` it
//! writes body velocity `V (cos a, 0, sin a)` and attitude `yaw(chi) pitch(a - gamma)`.
//! Controls remain externals; for a glider the second unknown is `V` itself. Side-force and
//! moment derivatives are not solved; they are checked to be zero by symmetry in the tests.
//!
//! Every evaluation copies the plan's initial state and the caller's baseline externals,
//! applies the bindings, calls `plan.rhs` once, and returns only the selected residual slots.
//! Scratch storage is caller-provided; the analysis allocates nothing.

const std = @import("std");
const assert = std.debug.assert;
const base = @import("base");
const model = @import("model");
const solve = @import("solve");

const Plan = model.Plan;
const Workspace = model.Workspace;
const Validity = base.Validity;
const newton = solve.newton;
const limits = base.limits;

pub const Error = error{BadProblem};

/// Which model input one unknown drives.
pub const Binding = struct {
    pub const Kind = enum { external, alpha, speed };

    kind: Kind = .external,
    /// External slot, used by `.external`.
    slot: u16 = 0,
    lower: f64 = -std.math.inf(f64),
    upper: f64 = std.math.inf(f64),
};

/// Offsets of the body state ports the flight condition writes.
pub const StateMap = struct {
    velocity: u16,
    rate: u16,
    attitude: u16,

    pub fn fromPlan(plan: *const Plan) Error!StateMap {
        return .{
            .velocity = plan.stateIndex("body.velocity_body") orelse return error.BadProblem,
            .rate = plan.stateIndex("body.rate_body") orelse return error.BadProblem,
            .attitude = plan.stateIndex("body.attitude") orelse return error.BadProblem,
        };
    }
};

/// Powered flight fixes speed and solves alpha plus a control; a glider solves alpha and speed.
pub const Mode = enum { powered, glider };

pub const Problem = struct {
    plan: *const Plan,
    ws: *Workspace,
    /// Scratch state, externals and derivatives, all caller-owned.
    state: []f64,
    externals: []f64,
    derivatives: []f64,
    /// Baseline external values, also caller-owned; copied before each evaluation.
    baseline: []const f64,
    body: StateMap,
    speed_ms: f64,
    /// World flight direction: `chi` is yaw, `gamma` is the path angle (positive down).
    chi: f64 = 0.0,
    gamma: f64 = 0.0,
    mode: Mode = .powered,
    control_index: usize = 1,
    speed_index: usize = 1,

    n: usize = 0,
    bindings: [limits.max_unknowns]Binding = @splat(.{}),
    residual_slots: [limits.max_unknowns]u16 = @splat(0),

    pub fn init(
        plan: *const Plan,
        ws: *Workspace,
        state: []f64,
        externals: []f64,
        derivatives: []f64,
        baseline: []const f64,
        speed_ms: f64,
    ) Error!Problem {
        if (state.len != plan.n_states or derivatives.len != plan.n_states) {
            return error.BadProblem;
        }
        if (externals.len != plan.n_external_slots or baseline.len != externals.len) {
            return error.BadProblem;
        }
        if (!(speed_ms > 0.0) or !std.math.isFinite(speed_ms)) return error.BadProblem;
        @memcpy(state, plan.initial_state);
        @memcpy(externals, baseline);
        return .{
            .plan = plan,
            .ws = ws,
            .state = state,
            .externals = externals,
            .derivatives = derivatives,
            .baseline = baseline,
            .body = try StateMap.fromPlan(plan),
            .speed_ms = speed_ms,
        };
    }

    /// Level flight is the special case `gamma = 0`, `chi = 0`.
    pub fn configureLevelFlight(self: *Problem, control_slot: u16, alpha_limit: f64) void {
        self.configureDirection(.{ .x = 1.0, .y = 0.0, .z = 0.0 }, control_slot, alpha_limit);
    }

    /// Powered flight along a world direction: alpha and one control are the unknowns.
    pub fn configureDirection(
        self: *Problem,
        direction: base.Vec3,
        control_slot: u16,
        alpha_limit: f64,
    ) void {
        self.setDirection(direction);
        self.mode = .powered;
        self.control_index = 1;
        self.n = 2;
        self.bindings[0] = .{ .kind = .alpha, .lower = -alpha_limit, .upper = alpha_limit };
        self.bindings[1] = .{
            .kind = .external,
            .slot = control_slot,
            .lower = 0.0,
            .upper = 1.0,
        };
        self.selectForceResiduals();
    }

    /// Unpowered flight: alpha and speed are the unknowns.
    pub fn configureGlide(
        self: *Problem,
        direction: base.Vec3,
        alpha_limit: f64,
        v_min: f64,
        v_max: f64,
    ) void {
        self.setDirection(direction);
        self.mode = .glider;
        self.speed_index = 1;
        self.n = 2;
        self.bindings[0] = .{ .kind = .alpha, .lower = -alpha_limit, .upper = alpha_limit };
        self.bindings[1] = .{ .kind = .speed, .lower = v_min, .upper = v_max };
        self.selectForceResiduals();
    }

    /// Sets the world direction from a NED vector. `gamma` is positive when descending.
    pub fn setDirection(self: *Problem, direction: base.Vec3) void {
        const unit = direction.normalized() orelse {
            assert(false);
            return;
        };
        self.gamma = std.math.asin(std.math.clamp(unit.z, -1.0, 1.0));
        self.chi = std.math.atan2(unit.y, unit.x);
    }

    /// Fixes the speed for a powered problem. Gliders bind speed as an unknown instead.
    pub fn setSpeed(self: *Problem, speed_ms: f64) void {
        assert(speed_ms > 0.0 and std.math.isFinite(speed_ms));
        self.speed_ms = speed_ms;
    }

    /// Speed interval for a glider binding.
    pub fn speedBounds(self: *const Problem) struct { lower: f64, upper: f64 } {
        const bound = self.bindings[self.speed_index];
        return .{ .lower = bound.lower, .upper = bound.upper };
    }

    /// Newton residual. Out-of-bound or non-finite unknowns are `invalid`; the plan's own
    /// validity (including `beyond_envelope`) is carried through.
    pub fn residual(self: *Problem, x: []const f64, r: []f64) Validity {
        assert(x.len == self.n and r.len == self.n);
        for (0..self.n) |i| {
            const bound = self.bindings[i];
            if (!std.math.isFinite(x[i]) or x[i] < bound.lower or x[i] > bound.upper) {
                return .invalid;
            }
        }

        @memcpy(self.state, self.plan.initial_state);
        @memcpy(self.externals, self.baseline);
        // Speed and controls are applied first; alpha closes the flight condition last.
        for (0..self.n) |i| {
            switch (self.bindings[i].kind) {
                .external => self.externals[self.bindings[i].slot] = x[i],
                .speed => self.speed_ms = x[i],
                .alpha => {},
            }
        }
        for (0..self.n) |i| {
            if (self.bindings[i].kind == .alpha) self.applyAlpha(x[i]);
        }

        const validity = self.plan.rhs(self.state, self.externals, self.ws, self.derivatives);
        for (0..self.n) |i| r[i] = self.derivatives[self.residual_slots[i]];
        return validity;
    }

    /// Runs the trim. `x0` has one entry per binding, in binding order.
    pub fn solve(self: *Problem, x0: []const f64, options: newton.Options) Result {
        assert(x0.len == self.n);
        var x: [limits.max_unknowns]f64 = undefined;
        var r: [limits.max_unknowns]f64 = undefined;
        @memcpy(x[0..self.n], x0);
        const outcome = newton.solve(Problem.residual, self, x[0..self.n], r[0..self.n], options);
        return .{
            .outcome = outcome,
            .unknowns = x,
            .state = self.state,
            .externals = self.externals,
            .derivatives = self.derivatives,
        };
    }

    fn selectForceResiduals(self: *Problem) void {
        self.residual_slots[0] = self.body.velocity;
        self.residual_slots[1] = self.body.velocity + 2;
    }

    fn applyAlpha(self: *Problem, alpha: f64) void {
        const v = self.body.velocity;
        self.state[v] = self.speed_ms * @cos(alpha);
        self.state[v + 1] = 0.0;
        self.state[v + 2] = self.speed_ms * @sin(alpha);

        // Body pitch is alpha minus the path angle, so q.rotate(v_body) follows the direction.
        const q = base.Quat.fromEuler(0.0, alpha - self.gamma, self.chi);
        const a = self.body.attitude;
        self.state[a] = q.w;
        self.state[a + 1] = q.x;
        self.state[a + 2] = q.y;
        self.state[a + 3] = q.z;
        @memset(self.state[self.body.rate..][0..3], 0.0);
    }
};

pub const Result = struct {
    outcome: newton.Outcome,
    /// Only the first `Problem.n` entries are meaningful.
    unknowns: [limits.max_unknowns]f64,
    /// Views of the caller's scratch; valid until the next residual evaluation.
    state: []const f64,
    externals: []const f64,
    derivatives: []const f64,
};

// U4 rewrite: legacy scenario tests removed
