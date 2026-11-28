//! Steady-flight trim of a compiled multibody plan.
//!
//! A trim point is a state and a set of externals whose selected multibody generalized
//! accelerations/derivatives vanish. U4 supports symmetric flight along a world direction:
//! powered solves alpha plus one control external; glider solves alpha plus speed.
//!
//! The flight condition binds a declared free root joint: position in q is left at initial
//! value, attitude is `yaw(chi) * pitch(alpha-gamma)`, body linear velocity is
//! `V*(cos alpha, 0, sin alpha)`, body angular velocity is zero. Residuals default to root
//! free-joint linear `u_dot` x/z slots.
//!
//! Every evaluation copies the plan's initial state and baseline externals, applies bindings,
//! calls `plan.rhs`, and returns selected derivative slots. Scratch is caller-provided.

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

pub const Error = error{ BadProblem, NoMultibody };

pub const Binding = struct {
    pub const Kind = enum { external, alpha, speed };

    kind: Kind = .external,
    slot: u16 = 0,
    lower: f64 = -std.math.inf(f64),
    upper: f64 = std.math.inf(f64),
};

pub const RootMap = struct {
    q_offset: u16,
    u_offset: u16,

    pub fn fromPlan(plan: *const Plan) Error!RootMap {
        const mb = plan.multibody orelse return error.NoMultibody;
        for (mb.topology.joints[0..mb.topology.n_joints]) |joint| {
            if (joint.kind == .free) return .{
                .q_offset = joint.q_offset,
                .u_offset = joint.u_offset,
            };
        }
        return error.BadProblem;
    }
};

pub const Mode = enum { powered, glider };

pub const Problem = struct {
    plan: *const Plan,
    ws: *Workspace,
    state: []f64,
    externals: []f64,
    derivatives: []f64,
    baseline: []const f64,
    root: RootMap,
    speed_ms: f64,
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
        if (state.len != plan.n_states or derivatives.len != plan.n_states) return error.BadProblem;
        if (externals.len != plan.n_external_slots or baseline.len != externals.len)
            return error.BadProblem;
        if (!(speed_ms > 0.0) or !std.math.isFinite(speed_ms)) return error.BadProblem;
        plan.copyInitialState(state);
        @memcpy(externals, baseline);
        return .{
            .plan = plan,
            .ws = ws,
            .state = state,
            .externals = externals,
            .derivatives = derivatives,
            .baseline = baseline,
            .root = try RootMap.fromPlan(plan),
            .speed_ms = speed_ms,
        };
    }

    pub fn configureLevelFlight(self: *Problem, control_slot: u16, alpha_limit: f64) void {
        self.configureDirection(.{ .x = 1.0, .y = 0.0, .z = 0.0 }, control_slot, alpha_limit);
    }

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
        self.bindings[1] = .{ .kind = .external, .slot = control_slot, .lower = 0.0, .upper = 1.0 };
        self.selectDefaultResiduals();
    }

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
        self.selectDefaultResiduals();
    }

    pub fn setDirection(self: *Problem, direction: base.Vec3) void {
        const unit = direction.normalized() orelse {
            assert(false);
            return;
        };
        self.gamma = std.math.asin(std.math.clamp(unit.z, -1.0, 1.0));
        self.chi = std.math.atan2(unit.y, unit.x);
    }

    pub fn setSpeed(self: *Problem, speed_ms: f64) void {
        assert(speed_ms > 0.0 and std.math.isFinite(speed_ms));
        self.speed_ms = speed_ms;
    }

    pub fn speedBounds(self: *const Problem) struct { lower: f64, upper: f64 } {
        const bound = self.bindings[self.speed_index];
        return .{ .lower = bound.lower, .upper = bound.upper };
    }

    pub fn residual(self: *Problem, x: []const f64, r: []f64) Validity {
        assert(x.len == self.n and r.len == self.n);
        for (0..self.n) |i| {
            const bound = self.bindings[i];
            if (!std.math.isFinite(x[i]) or x[i] < bound.lower or x[i] > bound.upper)
                return .invalid;
        }

        self.plan.copyInitialState(self.state);
        @memcpy(self.externals, self.baseline);
        for (0..self.n) |i| switch (self.bindings[i].kind) {
            .external => self.externals[self.bindings[i].slot] = x[i],
            .speed => self.speed_ms = x[i],
            .alpha => {},
        };
        for (0..self.n) |i| if (self.bindings[i].kind == .alpha) self.applyAlpha(x[i]);

        const validity = self.plan.rhs(self.state, self.externals, self.ws, self.derivatives);
        for (0..self.n) |i| r[i] = self.derivatives[self.residual_slots[i]];
        return validity;
    }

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

    fn selectDefaultResiduals(self: *Problem) void {
        const mb = self.plan.multibody.?;
        const udot = mb.u_offset + self.root.u_offset;
        self.residual_slots[0] = udot; // linear x
        self.residual_slots[1] = udot + 2; // linear z
    }

    fn applyAlpha(self: *Problem, alpha: f64) void {
        const mb = self.plan.multibody.?;
        const q = self.state[mb.q_offset + self.root.q_offset ..][0..7];
        const u = self.state[mb.u_offset + self.root.u_offset ..][0..6];
        // Keep root position from initial state; set attitude from flight condition.
        const att = base.Quat.fromEuler(0.0, alpha - self.gamma, self.chi);
        q[3] = att.w;
        q[4] = att.x;
        q[5] = att.y;
        q[6] = att.z;
        // Free joint u is body linear velocity then body angular velocity.
        u[0] = self.speed_ms * @cos(alpha);
        u[1] = 0.0;
        u[2] = self.speed_ms * @sin(alpha);
        u[3] = 0.0;
        u[4] = 0.0;
        u[5] = 0.0;
    }
};

pub const Result = struct {
    outcome: newton.Outcome,
    unknowns: [limits.max_unknowns]f64,
    state: []const f64,
    externals: []const f64,
    derivatives: []const f64,
};

// U4: tests below use multibody scenarios.

const test_plan_bytes = 256 * 1024;
const test_ws_bytes = 256 * 1024;

const Fixture = struct {
    plan_storage: [test_plan_bytes]u8 align(model.storage_alignment) = undefined,
    ws_storage: [test_ws_bytes]u8 align(model.storage_alignment) = undefined,
    state: [32]f64 = undefined,
    ext: [4]f64 = undefined,
    dx: [32]f64 = undefined,
    baseline: [2]f64 = .{ 0.0, 0.5 },
    diag: model.Diagnostic = .{},

    fn compile(self: *Fixture, spec: *const model.Spec) !*const Plan {
        return model.compileInto(&self.plan_storage, spec, &self.diag) catch |err| {
            std.debug.print("DIAG: {s}\n", .{self.diag.message()});
            return err;
        };
    }

    fn makePowered(self: *Fixture, plan: *const Plan) !Problem {
        const ws = Workspace.into(plan, &self.ws_storage);
        var p = try Problem.init(
            plan,
            ws,
            self.state[0..plan.n_states],
            self.ext[0..plan.n_external_slots],
            self.dx[0..plan.n_states],
            self.baseline[0..plan.n_external_slots],
            model.scenarios.trim_aircraft.speed_ms,
        );
        const throttle = plan.signalIndex("throttle").?;
        p.configureLevelFlight(throttle, model.scenarios.trim_aircraft.alpha_stall_rad);
        return p;
    }
};

test "multibody level-flight trim balances lift and thrust" {
    var f = Fixture{};
    const spec = model.scenarios.trim_aircraft.spec();
    const plan = try f.compile(&spec);
    var problem = try f.makePowered(plan);
    const result = problem.solve(&.{ 0.0, 0.5 }, .{ .tolerance = 1e-11 });

    try std.testing.expectEqual(newton.Status.converged, result.outcome.status);
    try std.testing.expect(result.outcome.validity != .invalid);
    const alpha = result.unknowns[0];
    const throttle = result.unknowns[1];
    try std.testing.expect(@abs(alpha) < model.scenarios.trim_aircraft.alpha_stall_rad);

    const ta = model.scenarios.trim_aircraft;
    const lift = 2.0 * ta.wingLift(alpha, ta.speed_ms);
    const drag = 2.0 * ta.wingDrag(alpha, ta.speed_ms);
    const thrust = ta.thrust(throttle, ta.speed_ms * @cos(alpha));
    const weight = ta.mass_kg * ta.gravity_m_s2;
    try std.testing.expectApproxEqRel(weight * @cos(alpha), lift, 1e-8);
    try std.testing.expectApproxEqRel(drag + weight * @sin(alpha), thrust, 1e-8);

    const mb = plan.multibody.?;
    const udot = mb.u_offset + problem.root.u_offset;
    try std.testing.expectApproxEqAbs(@as(f64, 0.0), result.derivatives[udot], 1e-8);
    try std.testing.expectApproxEqAbs(@as(f64, 0.0), result.derivatives[udot + 2], 1e-8);
}

test "multibody trim is deterministic and total for bad probes" {
    var f = Fixture{};
    const spec = model.scenarios.trim_aircraft.spec();
    const plan = try f.compile(&spec);
    var problem = try f.makePowered(plan);
    const opts: newton.Options = .{ .tolerance = 1e-11 };
    const a = problem.solve(&.{ 0.0, 0.5 }, opts);
    const b = problem.solve(&.{ 0.0, 0.5 }, opts);
    try std.testing.expectEqualDeep(a.outcome, b.outcome);
    try std.testing.expectEqual(a.unknowns[0], b.unknowns[0]);

    const nan = problem.solve(&.{ std.math.nan(f64), 0.5 }, opts);
    try std.testing.expectEqual(newton.Status.diverged, nan.outcome.status);
    const inf = problem.solve(&.{ 0.0, std.math.inf(f64) }, opts);
    try std.testing.expectEqual(newton.Status.diverged, inf.outcome.status);
    for (problem.state) |v| try std.testing.expect(std.math.isFinite(v));
}
