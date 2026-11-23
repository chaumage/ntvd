//! Spec -> Plan. Rejects every structural mistake with a precise error and a diagnostic.
//!
//! Stages (each a small function, run in this order):
//!   1. measure       exact layout and byte count of the plan
//!   2. externals     names and typed boundary signals
//!   3. nodes         authored components, placements and initial states
//!   4. connections   paths resolve, types agree; rigid attachments and cross-frame vectors
//!                    become generated nodes
//!   5. drivers       every `single` input has exactly one source
//!   6. links         connections laid out per input port
//!   7. order         feedthrough components sorted after their sources
//!
//! The plan is carved from a caller-owned buffer. `bytesNeeded` and `compileInto` share the
//! same spec-only connection classifier, so the required size and the actual layout cannot
//! drift. A connection between two different frames becomes an ordinary `frame_transform`
//! node, which inherits evaluation, validity and ordering from the rest of the graph.
//!
//! Algebraic loops (feedthrough components feeding each other in a cycle) are rejected for
//! now. The way to break one is to make a state of it (a dynamic component) or to turn the
//! loop variable into an external that an analysis solves for.

const std = @import("std");
const assert = std.debug.assert;
const base = @import("base");
const components = @import("components");
const multibody = @import("multibody");
const contract = components.contract;
const flow_supply = components.flow_supply;
const frame_transform = components.frame_transform;
const spec_mod = @import("spec.zig");
const plan_mod = @import("plan.zig");
const storage_mod = @import("storage.zig");
const path = @import("path.zig");
const Diagnostic = @import("diagnostic.zig").Diagnostic;

const mb_topology = multibody.topology;
const limits = base.limits;
const Spec = spec_mod.Spec;
const Plan = plan_mod.Plan;
const Node = plan_mod.Node;
const Link = plan_mod.Link;
const Name = base.Name;
const Sizer = storage_mod.Sizer;
const Carver = storage_mod.Carver;

pub const CompileError = error{
    BufferTooSmall,
    TooManyComponents,
    TooManyExternals,
    TooManyConnections,
    TooManyStates,
    TooManySignals,
    TooManyGeneratedNodes,
    InvalidName,
    DuplicateName,
    InvalidParameter,
    BadInitialState,
    BadPlacement,
    BadPath,
    UnknownComponent,
    UnknownExternal,
    UnknownPort,
    FrameMismatch,
    DimensionMismatch,
    InvalidGain,
    MultiplyDriven,
    UnconnectedInput,
    AlgebraicLoop,
    AmbiguousBody,
    BodyHasNoAttitude,
    RigidAttachmentNotWrench,
    RigidAttachmentToNonBody,
    InvalidMultibody,
    TooManyMultibodyFrames,
    TooManyMultibodyJoints,
    TooManyMultibodyStates,
    DuplicateMultibodyName,
    UnknownMultibodyFrame,
    BadMultibodyInitialState,
};

/// A connection with all names resolved and its frame transform decided, if any.
const Resolved = struct {
    to_node: u16,
    to_port: u8,
    source: u16,
    /// Producing node, null when the source is an external.
    from_node: ?u16,
    gain: f64,
};

comptime {
    if (@alignOf(Resolved) > storage_mod.alignment) {
        @compileError("Resolved alignment exceeds storage");
    }
    if (@alignOf(Name) > storage_mod.alignment) {
        @compileError("Name alignment exceeds storage");
    }
    if (@alignOf(contract.PortType) > storage_mod.alignment) {
        @compileError("PortType alignment exceeds storage");
    }
}

const MultibodyCounts = struct {
    q: usize = 0,
    u: usize = 0,
    attitudes: usize = 0,
};

/// Upper-bound state counts from the spec alone, so `measure` stays total for invalid input.
fn multibodyCounts(mb_spec: spec_mod.MultibodySpec) MultibodyCounts {
    var result: MultibodyCounts = .{};
    for (mb_spec.joints) |joint| {
        if (!mb_topology.isMoving(joint.kind, joint.mode)) continue;
        const counts = mb_topology.dof(joint.kind);
        result.q += counts.q;
        result.u += counts.u;
        if (joint.kind == .spherical or joint.kind == .free) result.attitudes += 1;
    }
    return result;
}

/// Counts and byte size of one plan. `usize` so the size can be computed before any ceiling
/// check; `compileInto` rejects anything that does not fit the `u16` encoding.
pub const Layout = struct {
    n_externals: usize,
    n_external_slots: usize,
    n_nodes: usize,
    n_generated: usize,
    n_links: usize,
    n_states: usize,
    n_signals: usize,
    n_attitude_states: usize,
    bytes: usize,
};

/// Exact byte count for `spec` if it compiles; a safe upper bound otherwise.
pub fn bytesNeeded(spec: *const Spec) usize {
    return measure(spec).bytes;
}

/// Builds a plan in `storage` and returns a pointer to the header at its start. The storage
/// must outlive the plan and must not be reused while the plan is alive.
pub fn compileInto(
    storage: storage_mod.Buffer,
    spec: *const Spec,
    diag: *Diagnostic,
) CompileError!*Plan {
    diag.* = .{};
    const layout = measure(spec);
    if (storage.len < layout.bytes) {
        diag.set("plan storage needs {d} bytes, got {d}", .{ layout.bytes, storage.len });
        return error.BufferTooSmall;
    }
    try checkCounts(layout, diag);

    var carver = Carver.init(storage);
    const plan = carver.takeOne(Plan);
    const external_names = carver.take(Name, layout.n_externals);
    const external_ptypes = carver.take(contract.PortType, layout.n_externals);
    const external_offsets = carver.take(u16, layout.n_externals);
    const nodes = carver.take(Node, layout.n_nodes);
    const order = carver.take(u16, layout.n_nodes);
    const links = carver.take(Link, layout.n_links);
    const initial_state = carver.take(f64, layout.n_states);
    const attitude_states = carver.take(u16, layout.n_attitude_states);
    const multibody_plan = if (spec.multibody != null)
        carver.takeOne(plan_mod.MultibodyPlan)
    else
        null;
    const mb_frame_wrenches = carver.take(
        plan_mod.MultibodyFrameWrench,
        if (spec.multibody) |mb_spec| mb_spec.frame_wrenches.len else 0,
    );
    const resolved = carver.take(Resolved, layout.n_links);
    const waiting = carver.take(u16, layout.n_nodes);
    const placed = carver.take(bool, layout.n_nodes);
    assert(carver.cursor == layout.bytes);

    plan.* = .{
        .external_names = external_names,
        .external_ptypes = external_ptypes,
        .external_offsets = external_offsets,
        .nodes = nodes,
        .order = order,
        .links = links,
        .initial_state = initial_state,
        .attitude_states = attitude_states,
        .multibody = multibody_plan,
        .n_externals = @intCast(layout.n_externals),
        .n_external_slots = @intCast(layout.n_external_slots),
        .n_nodes = @intCast(layout.n_nodes),
        .n_links = @intCast(layout.n_links),
        .n_states = @intCast(layout.n_states),
        .n_signals = @intCast(layout.n_signals),
    };

    try buildExternals(spec, plan, diag);
    const state_cursor = try buildNodes(spec, plan, initial_state, attitude_states, diag);
    try buildMultibody(
        spec,
        plan,
        initial_state,
        attitude_states,
        mb_frame_wrenches,
        state_cursor,
        diag,
    );
    const body = try findBody(spec, diag);
    try checkMultibodyAttachments(spec, diag);
    try checkRigidAttachments(spec, diag);
    const n = try buildResolved(spec, plan, body, resolved, diag);
    assert(n == plan.n_links);
    try checkDrivers(plan, resolved[0..n], diag);
    layoutLinks(plan, resolved[0..n]);
    try orderNodes(plan, resolved[0..n], waiting, placed, diag);
    return plan;
}

const Count = struct { nodes: usize, links: usize, output_slots: usize };

/// Counts and byte size only. Never fails: an invalid spec still has a computable footprint.
/// A connection that cannot be classified is charged the largest generated footprint, so the
/// estimate is never below what `compileInto` would need.
fn measure(spec: *const Spec) Layout {
    var n_states: usize = 0;
    var n_outputs: usize = 0;
    var n_attitude_states: usize = 0;
    for (spec.components) |cs| {
        const sig = cs.component.signature();
        n_states += @as(usize, sig.stateSlots());
        n_outputs += @as(usize, sig.outputSlots());
        for (sig.states) |p| {
            if (p.ptype.quantity == .quaternion) n_attitude_states += 1;
        }
    }
    var n_mb_frame_wrenches: usize = 0;
    if (spec.multibody) |mb_spec| {
        const mb_counts = multibodyCounts(mb_spec);
        n_states += mb_counts.q + mb_counts.u;
        n_attitude_states += mb_counts.attitudes;
        n_mb_frame_wrenches = mb_spec.frame_wrenches.len;
    }
    var n_external_slots: usize = 0;
    for (spec.externals) |ext| n_external_slots += @as(usize, externalType(ext).width());

    const body = findBodyLenient(spec);
    var n_generated: usize = 0;
    var n_links: usize = 0;
    var generated_outputs: usize = 0;
    for (spec.connections) |c| {
        const count = countOne(spec, c, body) orelse largestGeneratedCount();
        n_generated += count.nodes;
        n_links += count.links;
        generated_outputs += count.output_slots;
    }
    const n_nodes = spec.components.len + n_generated;
    const n_signals = n_external_slots + n_outputs + generated_outputs;

    var sizer: Sizer = .{};
    sizer.add(Plan, 1);
    sizer.add(Name, spec.externals.len);
    sizer.add(contract.PortType, spec.externals.len);
    sizer.add(u16, spec.externals.len);
    sizer.add(Node, n_nodes);
    sizer.add(u16, n_nodes);
    sizer.add(Link, n_links);
    sizer.add(f64, n_states);
    sizer.add(u16, n_attitude_states);
    if (spec.multibody != null) sizer.add(plan_mod.MultibodyPlan, 1);
    sizer.add(plan_mod.MultibodyFrameWrench, n_mb_frame_wrenches);
    sizer.add(Resolved, n_links);
    sizer.add(u16, n_nodes);
    sizer.add(bool, n_nodes);

    return .{
        .n_externals = spec.externals.len,
        .n_external_slots = n_external_slots,
        .n_nodes = n_nodes,
        .n_generated = n_generated,
        .n_links = n_links,
        .n_states = n_states,
        .n_signals = n_signals,
        .n_attitude_states = n_attitude_states,
        .bytes = sizer.bytes(),
    };
}

fn countOne(spec: *const Spec, c: spec_mod.ConnectionSpec, body: ?Body) ?Count {
    var diag: Diagnostic = .{};
    const cl = classifyOne(spec, c, body, &diag) catch return null;
    if (cl.generated) |g| {
        return .{ .nodes = 1, .links = g.links(), .output_slots = g.outputSlots() };
    }
    return .{ .nodes = 0, .links = 1, .output_slots = 0 };
}

fn largestGeneratedCount() Count {
    return .{
        .nodes = 1,
        .links = 3,
        .output_slots = @max(
            frame_transform.Model.signature.outputSlots(),
            flow_supply.Model.signature.outputSlots(),
        ),
    };
}

fn checkCounts(layout: Layout, diag: *Diagnostic) CompileError!void {
    const ceiling: usize = limits.max_index;
    if (layout.n_externals > ceiling) {
        diag.set("{d} externals exceed the u16 encoding limit of {d}", .{
            layout.n_externals, ceiling,
        });
        return error.TooManyExternals;
    }
    if (layout.n_external_slots > ceiling) {
        diag.set("{d} external slots exceed the u16 encoding limit of {d}", .{
            layout.n_external_slots, ceiling,
        });
        return error.TooManyExternals;
    }
    if (layout.n_nodes > ceiling) {
        diag.set("{d} components exceed the u16 encoding limit of {d}", .{
            layout.n_nodes, ceiling,
        });
        return error.TooManyComponents;
    }
    if (layout.n_generated > ceiling) {
        diag.set("{d} generated nodes exceed the u16 encoding limit of {d}", .{
            layout.n_generated, ceiling,
        });
        return error.TooManyGeneratedNodes;
    }
    if (layout.n_links > ceiling) {
        diag.set("{d} links exceed the u16 encoding limit of {d}", .{
            layout.n_links, ceiling,
        });
        return error.TooManyConnections;
    }
    if (layout.n_states > ceiling) {
        diag.set("{d} states exceed the u16 encoding limit of {d}", .{
            layout.n_states, ceiling,
        });
        return error.TooManyStates;
    }
    if (layout.n_signals > ceiling) {
        diag.set("{d} signals exceed the u16 encoding limit of {d}", .{
            layout.n_signals, ceiling,
        });
        return error.TooManySignals;
    }
}

fn makeName(text: []const u8, what: []const u8, diag: *Diagnostic) CompileError!base.Name {
    if (std.mem.startsWith(u8, text, "__x_")) {
        diag.set("invalid {s} name '{s}': the '__x_' prefix is reserved", .{ what, text });
        return error.InvalidName;
    }
    return base.Name.init(text) catch |err| {
        diag.set("invalid {s} name '{s}': {s}", .{ what, text, @errorName(err) });
        return error.InvalidName;
    };
}

fn externalType(ext: spec_mod.ExternalSpec) contract.PortType {
    return .{ .dim = ext.dim, .shape = ext.shape, .quantity = ext.quantity, .frame = ext.frame };
}

fn buildExternals(spec: *const Spec, plan: *Plan, diag: *Diagnostic) CompileError!void {
    var slot: u16 = 0;
    for (spec.externals, 0..) |ext, i| {
        plan.external_names[i] = try makeName(ext.name, "external", diag);
        for (spec.externals[0..i]) |other| {
            if (std.mem.eql(u8, other.name, ext.name)) {
                diag.set("external '{s}' is declared twice", .{ext.name});
                return error.DuplicateName;
            }
        }
        const pt = externalType(ext);
        if (!contract.isValidPortType(pt)) {
            diag.set("external '{s}' has an invalid shape, quantity or frame", .{ext.name});
            return error.FrameMismatch;
        }
        plan.external_ptypes[i] = pt;
        plan.external_offsets[i] = slot;
        slot += pt.width();
    }
    assert(slot == plan.n_external_slots);
}

fn buildNodes(
    spec: *const Spec,
    plan: *Plan,
    initial_state: []f64,
    attitude_states: []u16,
    diag: *Diagnostic,
) CompileError!u16 {
    var state_cursor: u16 = 0;
    var out_cursor: u16 = 0;
    for (spec.components, 0..) |cs, i| {
        const name = try makeName(cs.name, "component", diag);
        for (spec.components[0..i]) |other| {
            if (std.mem.eql(u8, other.name, cs.name)) {
                diag.set("component '{s}' is declared twice", .{cs.name});
                return error.DuplicateName;
            }
        }
        if (cs.component.validate()) |problem| {
            diag.set("component '{s}' ({s}/{s}): {s}", .{
                cs.name, cs.component.kindName(), cs.component.modelName(), problem,
            });
            return error.InvalidParameter;
        }
        const placement = resolvePlacement(cs.placement) orelse {
            diag.set("component '{s}' has a non-finite placement", .{cs.name});
            return error.BadPlacement;
        };

        const sig = cs.component.signature();
        const node = &plan.nodes[i];
        const in_slots = sig.inputSlots();
        const out_slots = sig.outputSlots();
        const state_slots = sig.stateSlots();
        node.name = name;
        node.component = cs.component;
        node.placement = placement;
        node.n_in = @intCast(in_slots);
        node.n_out = @intCast(out_slots);
        node.n_state = @intCast(state_slots);
        node.state_offset = state_cursor;
        node.out_offset = out_cursor;
        node.inputs = @splat(.{});

        try copyInitialState(cs, sig, initial_state, state_cursor, diag);
        state_cursor += state_slots;
        out_cursor += out_slots;
    }
    _ = fillAttitudeStates(plan, spec.components.len, attitude_states);
    return state_cursor;
}

fn fillAttitudeStates(plan: *const Plan, n_authored: usize, out: []u16) usize {
    var cursor: usize = 0;
    for (plan.nodes[0..n_authored]) |*node| {
        const sig = node.component.signature();
        for (sig.states, 0..) |p, si| {
            if (p.ptype.quantity != .quaternion) continue;
            out[cursor] = node.state_offset + contract.slotsBefore(sig.states, @intCast(si));
            cursor += 1;
        }
    }
    return cursor;
}

fn findMultibodyFrame(mb_spec: spec_mod.MultibodySpec, name: []const u8) ?u16 {
    for (mb_spec.frames, 0..) |frame, i| {
        if (std.mem.eql(u8, frame.name, name)) return @intCast(i);
    }
    return null;
}

fn findMultibodyJoint(mb_spec: spec_mod.MultibodySpec, name: []const u8) ?u16 {
    for (mb_spec.joints, 0..) |joint, i| {
        if (std.mem.eql(u8, joint.name, name)) return @intCast(i);
    }
    return null;
}

const MbExpectation = struct {
    dim: base.Dim,
    shape: contract.Shape,
    quantity: contract.Quantity,
    label: []const u8,
};

const MbResolvedWrench = struct {
    signal: plan_mod.MultibodySignal,
    transform: frame_transform.Apply,
};

fn commandExpectation(joint: spec_mod.MultibodyJointSpec) ?MbExpectation {
    return switch (joint.kind) {
        .revolute => .{
            .dim = base.dim.moment,
            .shape = .scalar,
            .quantity = .scalar,
            .label = "a scalar moment",
        },
        .prismatic => .{
            .dim = base.dim.force,
            .shape = .scalar,
            .quantity = .scalar,
            .label = "a scalar force",
        },
        .spherical => .{
            .dim = base.dim.moment,
            .shape = .vec3,
            .quantity = .moment,
            .label = "a moment vector",
        },
        .free => .{
            .dim = .{},
            .shape = .wrench,
            .quantity = .wrench,
            .label = "a wrench",
        },
        else => null,
    };
}

fn prescribedExpectation(joint: spec_mod.MultibodyJointSpec) ?MbExpectation {
    return switch (joint.kind) {
        .revolute, .prismatic => .{
            .dim = base.dim.acceleration,
            .shape = .scalar,
            .quantity = .scalar,
            .label = "a scalar acceleration",
        },
        .spherical => .{
            .dim = base.dim.acceleration,
            .shape = .vec3,
            .quantity = .acceleration,
            .label = "an acceleration vector",
        },
        else => null,
    };
}

fn checkMbSourceType(
    endpoint: SpecEndpoint,
    expected: MbExpectation,
    text: []const u8,
    diag: *Diagnostic,
) CompileError!void {
    const pt = endpoint.ptype;
    const dim_ok = expected.shape == .wrench or pt.dim.eql(expected.dim);
    if (pt.shape == expected.shape and pt.quantity == expected.quantity and dim_ok) {
        return;
    }
    diag.set("multibody source '{s}' needs {s}", .{ text, expected.label });
    return error.InvalidMultibody;
}

fn resolveMbSignal(
    spec: *const Spec,
    plan: *const Plan,
    text: []const u8,
    expected: MbExpectation,
    diag: *Diagnostic,
) CompileError!plan_mod.MultibodySignal {
    const endpoint = try specSource(spec, text, diag);
    try checkMbSourceType(endpoint, expected, text, diag);
    const slots = plan.signalSlots(text) orelse {
        diag.set("multibody source '{s}' is not a signal", .{text});
        return error.InvalidMultibody;
    };
    if (slots.width != endpoint.ptype.width()) {
        diag.set("internal signal width mismatch for '{s}'", .{text});
        return error.InvalidMultibody;
    }
    return .{ .index = slots.index, .width = slots.width, .node = endpoint.node };
}

fn resolveMbCommand(
    spec: *const Spec,
    plan: *const Plan,
    joint: spec_mod.MultibodyJointSpec,
    text: []const u8,
    diag: *Diagnostic,
) CompileError!plan_mod.MultibodySignal {
    const expected = commandExpectation(joint).?;
    const signal = try resolveMbSignal(spec, plan, text, expected, diag);
    if (joint.kind == .free and signal.node != null) {
        diag.set("a free joint command must be an external wrench", .{});
        return error.InvalidMultibody;
    }
    return signal;
}

fn mbWrenchTransform(
    spec: *const Spec,
    endpoint: SpecEndpoint,
) frame_transform.Apply {
    const node = endpoint.node orelse return .{ .mode = .mount };
    const placement = resolvePlacement(spec.components[node].placement).?;
    return .{
        .mode = .mount,
        .pre = placement.orientation,
        .r = placement.position,
    };
}

fn resolveMbWrench(
    spec: *const Spec,
    plan: *const Plan,
    source: spec_mod.MultibodyWrenchSpec,
    diag: *Diagnostic,
) CompileError!MbResolvedWrench {
    if (findMultibodyFrame(spec.multibody.?, source.frame) == null) {
        diag.set("frame wrench names unknown frame '{s}'", .{source.frame});
        return error.InvalidMultibody;
    }
    const expected = MbExpectation{
        .dim = .{},
        .shape = .wrench,
        .quantity = .wrench,
        .label = "a wrench",
    };
    const endpoint = try specSource(spec, source.from, diag);
    try checkMbSourceType(endpoint, expected, source.from, diag);
    if (endpoint.node != null and endpoint.frame != .local) {
        diag.set("a component wrench source must be in the local frame", .{});
        return error.InvalidMultibody;
    }
    const signal = try resolveMbSignal(spec, plan, source.from, expected, diag);
    return .{ .signal = signal, .transform = mbWrenchTransform(spec, endpoint) };
}

fn reportMultibodyProblem(
    frames: []const spec_mod.MultibodyFrameSpec,
    joints: []const spec_mod.MultibodyJointSpec,
    problem: mb_topology.Diagnostic,
    diag: *Diagnostic,
) void {
    if (problem.frame) |index| {
        if (index < frames.len) {
            diag.set("multibody frame '{s}': {s}", .{
                frames[index].name, @tagName(problem.code),
            });
            return;
        }
    }
    if (problem.joint) |index| {
        if (index < joints.len) {
            diag.set("multibody joint '{s}': {s}", .{
                joints[index].name, @tagName(problem.code),
            });
            return;
        }
    }
    diag.set("multibody topology: {s}", .{@tagName(problem.code)});
}

fn validateMultibodyInitialState(
    mb_spec: spec_mod.MultibodySpec,
    diag: *Diagnostic,
) CompileError!void {
    for (mb_spec.joints) |joint| {
        const counts = mb_topology.dof(joint.kind);
        const expected_q: usize = if (mb_topology.isMoving(joint.kind, joint.mode)) counts.q else 0;
        const expected_u: usize = if (mb_topology.isMoving(joint.kind, joint.mode)) counts.u else 0;
        if (joint.initial_q.len != expected_q or joint.initial_u.len != expected_u) {
            diag.set("multibody joint '{s}' needs {d} initial q and {d} initial u values", .{
                joint.name, expected_q, expected_u,
            });
            return error.BadMultibodyInitialState;
        }
        for (joint.initial_q) |value| {
            if (!std.math.isFinite(value)) {
                diag.set("multibody joint '{s}' has a non-finite initial q", .{joint.name});
                return error.BadMultibodyInitialState;
            }
        }
        for (joint.initial_u) |value| {
            if (!std.math.isFinite(value)) {
                diag.set("multibody joint '{s}' has a non-finite initial u", .{joint.name});
                return error.BadMultibodyInitialState;
            }
        }
        if (joint.kind == .spherical or joint.kind == .free) {
            if (!mb_topology.isMoving(joint.kind, joint.mode)) continue;
            const quaternion_offset: usize = if (joint.kind == .free) 3 else 0;
            const q = base.Quat{
                .w = joint.initial_q[quaternion_offset],
                .x = joint.initial_q[quaternion_offset + 1],
                .y = joint.initial_q[quaternion_offset + 2],
                .z = joint.initial_q[quaternion_offset + 3],
            };
            if (base.Quat.normalized(q) == null) {
                diag.set("multibody joint '{s}' has a zero initial attitude", .{joint.name});
                return error.BadMultibodyInitialState;
            }
        }
    }
}

fn validateMultibodySources(
    spec: *const Spec,
    plan: *const Plan,
    diag: *Diagnostic,
) CompileError!void {
    for (spec.multibody.?.joints) |joint| {
        if (joint.mode == .torque_driven) {
            const text = joint.command_from orelse {
                diag.set("torque-driven joint '{s}' needs a command source", .{joint.name});
                return error.InvalidMultibody;
            };
            _ = try resolveMbCommand(spec, plan, joint, text, diag);
        }
        if (joint.mode == .prescribed) {
            const text = joint.prescribed_acceleration_from orelse {
                diag.set("prescribed joint '{s}' needs an acceleration source", .{joint.name});
                return error.InvalidMultibody;
            };
            if (prescribedExpectation(joint) == null) {
                diag.set("prescribed joint '{s}' kind is not supported", .{joint.name});
                return error.InvalidMultibody;
            }
            const expected = prescribedExpectation(joint).?;
            _ = try resolveMbSignal(spec, plan, text, expected, diag);
        }
    }
    for (spec.multibody.?.frame_wrenches) |wrench| {
        _ = try resolveMbWrench(spec, plan, wrench, diag);
    }
}

fn copyMultibodyInitialState(
    topology: *const mb_topology.Topology,
    mb_spec: spec_mod.MultibodySpec,
    mb_plan: *const plan_mod.MultibodyPlan,
    initial_state: []f64,
    attitude_states: []u16,
    attitude_cursor: usize,
    diag: *Diagnostic,
) CompileError!void {
    var q_cursor: usize = mb_plan.q_offset;
    var u_cursor: usize = mb_plan.u_offset;
    var attitudes = attitude_cursor;
    for (topology.joints[0..topology.n_joints]) |joint| {
        const spec_index = findMultibodyJoint(mb_spec, joint.name.slice()) orelse unreachable;
        const source = mb_spec.joints[spec_index];
        const q_count: usize = joint.q_count;
        const u_count: usize = joint.u_count;

        var q: [7]f64 = @splat(0.0);
        @memcpy(q[0..q_count], source.initial_q);
        if (joint.kind == .spherical or joint.kind == .free) {
            const offset: usize = if (joint.kind == .free) 3 else 0;
            const unit = base.Quat.normalized(.{
                .w = q[offset],
                .x = q[offset + 1],
                .y = q[offset + 2],
                .z = q[offset + 3],
            }).?;
            q[offset] = unit.w;
            q[offset + 1] = unit.x;
            q[offset + 2] = unit.y;
            q[offset + 3] = unit.z;
            attitude_states[attitudes] = @intCast(q_cursor + offset);
            attitudes += 1;
        }
        @memcpy(initial_state[q_cursor..][0..q_count], q[0..q_count]);
        @memcpy(initial_state[u_cursor..][0..u_count], source.initial_u);
        q_cursor += q_count;
        u_cursor += u_count;
    }
    if (q_cursor != mb_plan.u_offset or u_cursor != initial_state.len) {
        diag.set("internal multibody state layout mismatch", .{});
        return error.InvalidMultibody;
    }
    if (attitudes != attitude_states.len) {
        diag.set("internal multibody attitude layout mismatch", .{});
        return error.InvalidMultibody;
    }
}

fn buildMultibody(
    spec: *const Spec,
    plan: *Plan,
    initial_state: []f64,
    attitude_states: []u16,
    mb_frame_wrenches: []plan_mod.MultibodyFrameWrench,
    state_cursor: u16,
    diag: *Diagnostic,
) CompileError!void {
    const attitude_cursor = fillAttitudeStates(plan, spec.components.len, attitude_states);
    const mb_spec = spec.multibody orelse {
        assert(state_cursor == plan.n_states);
        assert(attitude_cursor == attitude_states.len);
        assert(mb_frame_wrenches.len == 0);
        return;
    };
    if (mb_spec.frames.len == 0 or mb_spec.frames.len > mb_topology.limits.max_frames) {
        diag.set("multibody tree needs between 1 and {d} frames, has {d}", .{
            mb_topology.limits.max_frames, mb_spec.frames.len,
        });
        return error.TooManyMultibodyFrames;
    }
    if (mb_spec.joints.len > mb_topology.limits.max_joints) {
        diag.set("multibody tree supports at most {d} joints, has {d}", .{
            mb_topology.limits.max_joints, mb_spec.joints.len,
        });
        return error.TooManyMultibodyJoints;
    }
    const counts = multibodyCounts(mb_spec);
    if (counts.q > mb_topology.limits.max_q or counts.u > mb_topology.limits.max_u) {
        diag.set("multibody tree has {d} q and {d} u values, over the {d}/{d} limit", .{
            counts.q, counts.u, mb_topology.limits.max_q, mb_topology.limits.max_u,
        });
        return error.TooManyMultibodyStates;
    }
    if (mb_spec.frame_wrenches.len > mb_topology.limits.max_bodies) {
        diag.set("multibody tree supports at most {d} frame wrenches, has {d}", .{
            mb_topology.limits.max_bodies, mb_spec.frame_wrenches.len,
        });
        return error.InvalidMultibody;
    }
    if (!mb_spec.gravity_world.isFinite()) {
        diag.set("multibody gravity_world must be finite", .{});
        return error.InvalidMultibody;
    }
    try validateMultibodyInitialState(mb_spec, diag);
    try validateMultibodySources(spec, plan, diag);

    var frames: [mb_topology.limits.max_frames]mb_topology.FrameInput = undefined;
    var joints: [mb_topology.limits.max_joints]mb_topology.JointInput = undefined;

    for (mb_spec.frames, 0..) |frame, i| {
        _ = try makeName(frame.name, "multibody frame", diag);
        for (mb_spec.frames[0..i]) |other| {
            if (std.mem.eql(u8, other.name, frame.name)) {
                diag.set("multibody frame '{s}' is declared twice", .{frame.name});
                return error.DuplicateMultibodyName;
            }
        }
        frames[i] = .{ .name = frame.name, .inertia = frame.inertia };
    }
    for (mb_spec.joints, 0..) |joint, i| {
        _ = try makeName(joint.name, "multibody joint", diag);
        for (mb_spec.joints[0..i]) |other| {
            if (std.mem.eql(u8, other.name, joint.name)) {
                diag.set("multibody joint '{s}' is declared twice", .{joint.name});
                return error.DuplicateMultibodyName;
            }
        }
        const parent = findMultibodyFrame(mb_spec, joint.parent) orelse {
            diag.set("joint '{s}' has unknown parent frame '{s}'", .{ joint.name, joint.parent });
            return error.UnknownMultibodyFrame;
        };
        const child = findMultibodyFrame(mb_spec, joint.child) orelse {
            diag.set("joint '{s}' has unknown child frame '{s}'", .{ joint.name, joint.child });
            return error.UnknownMultibodyFrame;
        };
        joints[i] = .{
            .name = joint.name,
            .kind = joint.kind,
            .mode = joint.mode,
            .parent = parent,
            .child = child,
            .parent_from_child = joint.parent_from_child,
            .axis_child = joint.axis_child,
        };
    }

    const input: mb_topology.Input = .{
        .frames = frames[0..mb_spec.frames.len],
        .joints = joints[0..mb_spec.joints.len],
    };
    if (mb_topology.validate(input)) |problem| {
        reportMultibodyProblem(mb_spec.frames, mb_spec.joints, problem, diag);
        return error.InvalidMultibody;
    }
    const topology = mb_topology.build(input);

    if (mb_spec.frame_wrenches.len + topology.n_bodies - 1 > mb_topology.limits.max_bodies) {
        diag.set(
            "multibody explicit and gravity wrenches exceed the {d}-wrench limit",
            .{mb_topology.limits.max_bodies},
        );
        return error.InvalidMultibody;
    }

    const mb_plan = plan.multibody.?;
    mb_plan.* = .{
        .topology = topology,
        .q_offset = state_cursor,
        .u_offset = state_cursor + topology.n_q,
        .frame_wrenches = mb_frame_wrenches,
        .gravity_world = mb_spec.gravity_world,
    };
    for (topology.joints[0..topology.n_joints]) |joint| {
        const spec_index = findMultibodyJoint(mb_spec, joint.name.slice()).?;
        const source = mb_spec.joints[spec_index];
        if (joint.mode == .torque_driven) {
            const signal = try resolveMbCommand(
                spec,
                plan,
                source,
                source.command_from.?,
                diag,
            );
            for (0..joint.u_count) |local| {
                mb_plan.tau_sources[joint.u_offset + local] = .{
                    .signal = signal,
                    .index = @intCast(local),
                    .present = true,
                };
            }
        }
        if (joint.mode == .prescribed) {
            const expected = prescribedExpectation(source).?;
            const signal = try resolveMbSignal(
                spec,
                plan,
                source.prescribed_acceleration_from.?,
                expected,
                diag,
            );
            for (0..joint.u_count) |local| {
                mb_plan.prescribed_sources[joint.u_offset + local] = .{
                    .signal = signal,
                    .index = @intCast(local),
                    .present = true,
                };
            }
        }
    }
    for (mb_spec.frame_wrenches, 0..) |wrench, i| {
        const resolved = try resolveMbWrench(spec, plan, wrench, diag);
        mb_frame_wrenches[i] = .{
            .frame = findMultibodyFrame(mb_spec, wrench.frame).?,
            .signal = resolved.signal,
            .transform = resolved.transform,
        };
    }

    try copyMultibodyInitialState(
        &mb_plan.topology,
        mb_spec,
        mb_plan,
        initial_state,
        attitude_states,
        attitude_cursor,
        diag,
    );
}

fn copyInitialState(
    cs: spec_mod.ComponentSpec,
    sig: *const contract.Signature,
    state: []f64,
    offset: u16,
    diag: *Diagnostic,
) CompileError!void {
    const n: usize = sig.stateSlots();
    const dest = state[offset..][0..n];
    if (cs.initial_state.len == 0) {
        fillStateDefaults(sig, dest);
        return;
    }
    if (cs.initial_state.len != n) {
        diag.set("component '{s}' has {d} states but {d} initial values", .{
            cs.name, n, cs.initial_state.len,
        });
        return error.BadInitialState;
    }
    for (cs.initial_state) |v| {
        if (!std.math.isFinite(v)) {
            diag.set("component '{s}' has a non-finite initial state", .{cs.name});
            return error.BadInitialState;
        }
    }
    @memcpy(dest, cs.initial_state);
    try normalizeQuaternions(cs.name, sig, dest, diag);
}

fn fillStateDefaults(sig: *const contract.Signature, dest: []f64) void {
    var cursor: usize = 0;
    for (sig.states) |p| {
        const width: usize = p.ptype.width();
        @memset(dest[cursor..][0..width], 0.0);
        // A quaternion defaults to the identity rotation, (w, x, y, z) = (1, 0, 0, 0).
        if (p.ptype.quantity == .quaternion) dest[cursor] = 1.0;
        cursor += width;
    }
}

fn normalizeQuaternions(
    name: []const u8,
    sig: *const contract.Signature,
    dest: []f64,
    diag: *Diagnostic,
) CompileError!void {
    var cursor: usize = 0;
    for (sig.states) |p| {
        const width: usize = p.ptype.width();
        if (p.ptype.quantity == .quaternion) {
            const q: base.Quat = .{
                .w = dest[cursor],
                .x = dest[cursor + 1],
                .y = dest[cursor + 2],
                .z = dest[cursor + 3],
            };
            const unit = base.Quat.normalized(q) orelse {
                diag.set("component '{s}' has a zero or non-finite initial '{s}'", .{
                    name, p.name,
                });
                return error.BadInitialState;
            };
            dest[cursor] = unit.w;
            dest[cursor + 1] = unit.x;
            dest[cursor + 2] = unit.y;
            dest[cursor + 3] = unit.z;
        }
        cursor += width;
    }
}

// ---------------------------------------------------------------------------------------
// Frame resolution: the same classifier backs `measure` and `compileInto`.
// ---------------------------------------------------------------------------------------

const FrameRef = union(enum) {
    none,
    world,
    body,
    local: u16,
};

const SpecEndpoint = struct {
    /// Owning component, null for an external signal.
    node: ?u16,
    /// Output port index, input port index, or external index when `node` is null.
    index: u16,
    ptype: contract.PortType,
    frame: FrameRef,
};

const Transform = struct {
    apply: frame_transform.Apply,
    /// True when the transform reads the body attitude through its `q` input.
    needs_attitude: bool,
};

const FlowSupply = struct {
    placement: base.Placement,
};

/// A node the compiler inserts so authored models stay free of placement and frame math.
const Generated = union(enum) {
    transform: Transform,
    flow_supply: FlowSupply,

    fn outputSlots(self: Generated) usize {
        return switch (self) {
            .transform => frame_transform.Model.signature.outputSlots(),
            .flow_supply => flow_supply.Model.signature.outputSlots(),
        };
    }

    /// All generated nodes have one link from the source and one to the target; a world-frame
    /// transform also reads the body attitude.
    fn links(self: Generated) usize {
        return switch (self) {
            .transform => |t| if (t.needs_attitude) 3 else 2,
            .flow_supply => 2,
        };
    }
};

const Classified = struct {
    from: SpecEndpoint,
    to: SpecEndpoint,
    gain: f64,
    generated: ?Generated,
};

const Body = struct {
    node: u16,
    /// Index of the body's wrench summing input `mount`.
    mount_port: u8,
    attitude_port: ?u32,
};

fn classifyOne(
    spec: *const Spec,
    c: spec_mod.ConnectionSpec,
    body: ?Body,
    diag: *Diagnostic,
) CompileError!Classified {
    if (!std.math.isFinite(c.gain)) {
        diag.set("connection {s} -> {s} has a non-finite gain", .{ c.from, c.to });
        return error.InvalidGain;
    }
    if (c.attachment == .rigid) return classifyRigid(spec, c, body, diag);
    if (c.attachment == .airflow) return classifyAirflow(spec, c, diag);
    const from = try specSource(spec, c.from, diag);
    const to = try specTarget(spec, c.to, diag);
    try checkTypes(c, from, to, diag);
    const transform = try frameTransform(spec, from, to, body, diag);
    return .{
        .from = from,
        .to = to,
        .gain = c.gain,
        .generated = if (transform) |t| .{ .transform = t } else null,
    };
}

/// A rigid attachment is one wire: a component's local wrench output to the designated
/// body's `mount` input. It becomes a single `mount` node, placed at the source.
fn classifyRigid(
    spec: *const Spec,
    c: spec_mod.ConnectionSpec,
    body: ?Body,
    diag: *Diagnostic,
) CompileError!Classified {
    const from = try specSource(spec, c.from, diag);
    const to = try specTarget(spec, c.to, diag);
    const source_node = from.node orelse {
        diag.set("rigid attachment {s} -> {s} needs a component's wrench output", .{
            c.from, c.to,
        });
        return error.RigidAttachmentNotWrench;
    };
    if (from.ptype.shape != .wrench) {
        diag.set("rigid attachment {s} -> {s} needs a wrench output", .{ c.from, c.to });
        return error.RigidAttachmentNotWrench;
    }
    if (from.ptype.frame != .local) {
        diag.set("rigid attachment {s} -> {s} needs a local-frame wrench output", .{
            c.from, c.to,
        });
        return error.FrameMismatch;
    }
    const b = body orelse {
        diag.set("rigid attachment {s} -> {s} needs exactly one body", .{ c.from, c.to });
        return error.AmbiguousBody;
    };
    if (to.node != b.node or to.index != b.mount_port) {
        diag.set("rigid attachment {s} -> {s} must target the body's mount input", .{
            c.from, c.to,
        });
        return error.RigidAttachmentToNonBody;
    }
    const placement = try placementOf(spec, source_node, diag);
    return .{
        .from = from,
        .to = to,
        .gain = c.gain,
        .generated = .{ .transform = .{
            .apply = .{
                .mode = .mount,
                .pre = placement.orientation,
                .dynamic = .none,
                .r = placement.position,
            },
            .needs_attitude = false,
        } },
    };
}

/// An airflow attachment is one field wire from a body-frame source to a component's local
/// input. It becomes a `flow_supply` node placed at the target.
fn classifyAirflow(
    spec: *const Spec,
    c: spec_mod.ConnectionSpec,
    diag: *Diagnostic,
) CompileError!Classified {
    const from = try specSource(spec, c.from, diag);
    const to = try specTarget(spec, c.to, diag);
    if (from.ptype.shape != .airflow or from.ptype.frame != .body) {
        diag.set("airflow attachment {s} -> {s} needs a body-frame airflow output", .{
            c.from, c.to,
        });
        return error.FrameMismatch;
    }
    if (to.ptype.shape != .airflow or to.ptype.frame != .local) {
        diag.set("airflow attachment {s} -> {s} needs a local-frame airflow input", .{
            c.from, c.to,
        });
        return error.FrameMismatch;
    }
    if (c.gain != 1.0) {
        diag.set("airflow attachment {s} -> {s} cannot use a gain", .{ c.from, c.to });
        return error.InvalidGain;
    }
    const target = to.node orelse unreachable;
    return .{
        .from = from,
        .to = to,
        .gain = 1.0,
        .generated = .{ .flow_supply = .{
            .placement = try placementOf(spec, target, diag),
        } },
    };
}

fn checkTypes(
    c: spec_mod.ConnectionSpec,
    from: SpecEndpoint,
    to: SpecEndpoint,
    diag: *Diagnostic,
) CompileError!void {
    if (from.ptype.shape != to.ptype.shape) {
        diag.set("{s} cannot drive {s}: incompatible shape", .{ c.from, c.to });
        return error.FrameMismatch;
    }
    if (from.ptype.quantity != to.ptype.quantity) {
        diag.set("{s} cannot drive {s}: incompatible quantity", .{ c.from, c.to });
        return error.FrameMismatch;
    }
    if (from.ptype.shape != .wrench and !from.ptype.dim.eql(to.ptype.dim)) {
        diag.set("{s} [{f}] cannot drive {s} [{f}]", .{
            c.from, from.ptype.dim, c.to, to.ptype.dim,
        });
        return error.DimensionMismatch;
    }
}

fn frameTransform(
    spec: *const Spec,
    from: SpecEndpoint,
    to: SpecEndpoint,
    body: ?Body,
    diag: *Diagnostic,
) CompileError!?Transform {
    if (sameFrame(from.frame, to.frame)) return null;
    if (isNone(from.frame) or isNone(to.frame)) {
        diag.set("a scalar signal has no frame and cannot cross a frame boundary", .{});
        return error.FrameMismatch;
    }
    switch (from.ptype.shape) {
        .scalar => {
            diag.set("a scalar signal has no frame and cannot cross a frame boundary", .{});
            return error.FrameMismatch;
        },
        .quat => {
            diag.set("quaternion frame transforms are not implemented yet", .{});
            return error.FrameMismatch;
        },
        .wrench => {
            diag.set("a wrench may only be driven by a rigid attachment", .{});
            return error.FrameMismatch;
        },
        .airflow => {
            diag.set("an airflow field may only be driven by an airflow attachment", .{});
            return error.FrameMismatch;
        },
        .vec3 => {},
    }
    if (from.ptype.quantity == .position) {
        diag.set("position transforms are not implemented yet", .{});
        return error.FrameMismatch;
    }
    if (from.ptype.quantity == .acceleration) {
        diag.set("acceleration transforms are not implemented yet", .{});
        return error.FrameMismatch;
    }
    // A local frame has an origin offset, so a velocity needs `omega x r` in addition to the
    // rotation. The body now has a rate, but the rate-shift mode is deferred: reject the
    // wiring rather than silently dropping an inertial term.
    if (from.ptype.quantity == .velocity and
        (localNode(from.frame) != null or localNode(to.frame) != null))
    {
        diag.set("velocity transforms involving a local frame need rate_shift", .{});
        return error.FrameMismatch;
    }

    var pre = base.Quat.identity;
    var post = base.Quat.identity;
    if (localNode(to.frame)) |n| {
        pre = base.Quat.conjugate(try orientationOf(spec, n, diag));
    }
    if (localNode(from.frame)) |n| post = try orientationOf(spec, n, diag);

    const dynamic: frame_transform.Dynamic =
        if (isNonWorld(from.frame) and isNonWorld(to.frame))
            .none
        else if (isNonWorld(from.frame))
            .direct
        else if (isNonWorld(to.frame))
            .conjugate
        else
            .none;
    if (dynamic != .none) {
        const b = body orelse {
            diag.set("a world-frame transform needs exactly one body component", .{});
            return error.AmbiguousBody;
        };
        if (b.attitude_port == null) {
            diag.set("the body has no 'attitude' output for world-frame transforms", .{});
            return error.BodyHasNoAttitude;
        }
    }
    return .{
        .apply = .{
            .mode = .rotate,
            .pre = pre,
            .post = post,
            .dynamic = dynamic,
        },
        .needs_attitude = dynamic != .none,
    };
}

fn sameFrame(a: FrameRef, b: FrameRef) bool {
    if (std.meta.activeTag(a) != std.meta.activeTag(b)) return false;
    return switch (a) {
        .none, .world, .body => true,
        .local => |na| na == b.local,
    };
}

fn isNone(f: FrameRef) bool {
    return std.meta.activeTag(f) == .none;
}

fn isNonWorld(f: FrameRef) bool {
    return switch (f) {
        .none, .world => false,
        .body, .local => true,
    };
}

fn localNode(f: FrameRef) ?u16 {
    return switch (f) {
        .local => |n| n,
        else => null,
    };
}

fn resolvePlacement(p: spec_mod.Placement) ?base.Placement {
    if (!p.position_m.isFinite() or !p.attitude_rad.isFinite()) return null;
    return .{
        .position = p.position_m,
        .orientation = base.Quat.fromEuler(p.attitude_rad.x, p.attitude_rad.y, p.attitude_rad.z),
    };
}

fn placementOf(spec: *const Spec, node: u16, diag: *Diagnostic) CompileError!base.Placement {
    return resolvePlacement(spec.components[node].placement) orelse {
        diag.set("component '{s}' has a non-finite placement", .{
            spec.components[node].name,
        });
        return error.BadPlacement;
    };
}

fn orientationOf(spec: *const Spec, node: u16, diag: *Diagnostic) CompileError!base.Quat {
    return (try placementOf(spec, node, diag)).orientation;
}

fn frameOf(
    pt: contract.PortType,
    node: ?u16,
    text: []const u8,
    diag: *Diagnostic,
) CompileError!FrameRef {
    return switch (pt.frame) {
        .none => .none,
        .world => .world,
        .body => .body,
        .local => if (node) |n| .{ .local = n } else {
            diag.set("'{s}' is in a local frame but has no owning component", .{text});
            return error.FrameMismatch;
        },
    };
}

fn specSource(spec: *const Spec, text: []const u8, diag: *Diagnostic) CompileError!SpecEndpoint {
    const p = path.parse(text) catch {
        diag.set("malformed source path '{s}'", .{text});
        return error.BadPath;
    };
    const port = p.port orelse {
        const ei = specExternalIndex(spec, p.head) orelse {
            diag.set("unknown external signal '{s}'", .{p.head});
            return error.UnknownExternal;
        };
        const pt = externalType(spec.externals[ei]);
        return .{
            .node = null,
            .index = ei,
            .ptype = pt,
            .frame = try frameOf(pt, null, text, diag),
        };
    };
    const ni = specNodeIndex(spec, p.head) orelse {
        diag.set("unknown component '{s}' in '{s}'", .{ p.head, text });
        return error.UnknownComponent;
    };
    const sig = spec.components[ni].component.signature();
    const oi = sig.outputIndex(port) orelse {
        diag.set("component '{s}' has no output '{s}'", .{ p.head, port });
        return error.UnknownPort;
    };
    const pt = sig.outputs[oi].ptype;
    return .{
        .node = ni,
        .index = @intCast(oi),
        .ptype = pt,
        .frame = try frameOf(pt, ni, text, diag),
    };
}

fn specTarget(spec: *const Spec, text: []const u8, diag: *Diagnostic) CompileError!SpecEndpoint {
    const p = path.parse(text) catch {
        diag.set("malformed target path '{s}'", .{text});
        return error.BadPath;
    };
    const port = p.port orelse {
        diag.set("target '{s}' must be written component.input", .{text});
        return error.BadPath;
    };
    const ni = specNodeIndex(spec, p.head) orelse {
        diag.set("unknown component '{s}' in '{s}'", .{ p.head, text });
        return error.UnknownComponent;
    };
    const sig = spec.components[ni].component.signature();
    const ii = sig.inputIndex(port) orelse {
        diag.set("component '{s}' has no input '{s}'", .{ p.head, port });
        return error.UnknownPort;
    };
    const pt = sig.inputs[ii].ptype;
    return .{
        .node = ni,
        .index = @intCast(ii),
        .ptype = pt,
        .frame = try frameOf(pt, ni, text, diag),
    };
}

fn specNodeIndex(spec: *const Spec, name: []const u8) ?u16 {
    for (spec.components, 0..) |cs, i| {
        if (std.mem.eql(u8, cs.name, name)) return @intCast(i);
    }
    return null;
}

fn specExternalIndex(spec: *const Spec, name: []const u8) ?u16 {
    for (spec.externals, 0..) |ext, i| {
        if (std.mem.eql(u8, ext.name, name)) return @intCast(i);
    }
    return null;
}

fn findBody(spec: *const Spec, diag: *Diagnostic) CompileError!?Body {
    var found: ?Body = null;
    for (spec.components, 0..) |cs, i| {
        const sig = cs.component.signature();
        const mi = sig.inputIndex("mount") orelse continue;
        if (sig.inputs[mi].ptype.shape != .wrench) continue;
        if (found != null) {
            diag.set("more than one component has a wrench mount input; body is ambiguous", .{});
            return error.AmbiguousBody;
        }
        found = .{
            .node = @intCast(i),
            .mount_port = @intCast(mi),
            .attitude_port = sig.outputIndex("attitude"),
        };
    }
    return found;
}

fn findBodyLenient(spec: *const Spec) ?Body {
    for (spec.components, 0..) |cs, i| {
        const sig = cs.component.signature();
        const mi = sig.inputIndex("mount") orelse continue;
        if (sig.inputs[mi].ptype.shape != .wrench) continue;
        return .{
            .node = @intCast(i),
            .mount_port = @intCast(mi),
            .attitude_port = sig.outputIndex("attitude"),
        };
    }
    return null;
}

/// Multibody specs carry their own inertias and frame wrenches. A legacy rigid attachment would
/// add the same force to a second, unrelated body model, so reject the mixture outright.
fn checkMultibodyAttachments(spec: *const Spec, diag: *Diagnostic) CompileError!void {
    if (spec.multibody == null) return;
    for (spec.connections) |c| {
        if (c.attachment != .rigid) continue;
        diag.set("rigid attachment '{s}' cannot be used with a multibody spec", .{c.from});
        return error.InvalidMultibody;
    }
}

/// A component may be rigidly attached once. `body.mount` sums, so a second wire would
/// otherwise be silently added a second time. Reject it like any other multiply-driven input.
fn checkRigidAttachments(spec: *const Spec, diag: *Diagnostic) CompileError!void {
    for (spec.connections, 0..) |c, i| {
        if (c.attachment != .rigid) continue;
        const node = rigidSourceNode(spec, c.from) orelse continue;
        for (spec.connections[0..i]) |earlier| {
            if (earlier.attachment != .rigid) continue;
            if (rigidSourceNode(spec, earlier.from) != node) continue;
            diag.set("component '{s}' is rigidly attached more than once", .{
                spec.components[node].name,
            });
            return error.MultiplyDriven;
        }
    }
}

fn rigidSourceNode(spec: *const Spec, text: []const u8) ?u16 {
    const p = path.parse(text) catch return null;
    if (p.port == null) return null;
    return specNodeIndex(spec, p.head);
}

// ---------------------------------------------------------------------------------------
// Resolved links, including the generated transform nodes.
// ---------------------------------------------------------------------------------------

const BuildState = struct {
    resolved: []Resolved,
    cursor: u16 = 0,
    node_cursor: u16,
    out_cursor: u16,
    generated: u16 = 0,
};

fn buildResolved(
    spec: *const Spec,
    plan: *Plan,
    body: ?Body,
    resolved: []Resolved,
    diag: *Diagnostic,
) CompileError!u32 {
    var st: BuildState = .{
        .resolved = resolved,
        .node_cursor = @intCast(spec.components.len),
        .out_cursor = authoredOutputSlots(plan, spec.components.len),
    };
    for (spec.connections) |c| {
        const cl = try classifyOne(spec, c, body, diag);
        if (cl.generated) |g| {
            switch (g) {
                .transform => |t| try appendTransform(spec, plan, body, cl, t, &st, diag),
                .flow_supply => |f| try appendFlowSupply(plan, cl, f, &st, diag),
            }
        } else {
            append(&st, .{
                .to_node = cl.to.node.?,
                .to_port = @intCast(cl.to.index),
                .source = sourceSlot(plan, cl.from),
                .from_node = cl.from.node,
                .gain = cl.gain,
            });
        }
    }
    assert(st.node_cursor == plan.n_nodes);
    assert(plan.n_external_slots + st.out_cursor == plan.n_signals);
    return st.cursor;
}

fn append(st: *BuildState, r: Resolved) void {
    st.resolved[st.cursor] = r;
    st.cursor += 1;
}

fn authoredOutputSlots(plan: *const Plan, n_authored: usize) u16 {
    var n: u16 = 0;
    for (plan.nodes[0..n_authored]) |node| n = node.out_offset + node.n_out;
    return n;
}

fn appendTransform(
    spec: *const Spec,
    plan: *Plan,
    body: ?Body,
    cl: Classified,
    t: Transform,
    st: *BuildState,
    diag: *Diagnostic,
) CompileError!void {
    const sig = frame_transform.Model.signature;
    const x_node = st.node_cursor;
    const x = &plan.nodes[x_node];
    x.* = .{
        .name = try generatedName(st.generated, diag),
        .component = .{ .frame_transform = .{ .apply = t.apply } },
        .placement = .{},
        .n_in = @intCast(sig.inputSlots()),
        .n_out = @intCast(sig.outputSlots()),
        .n_state = 0,
        .state_offset = 0,
        .out_offset = st.out_cursor,
        .inputs = @splat(.{}),
    };
    const port_name = if (t.apply.mode == .rotate) "v" else "wrench";
    append(st, .{
        .to_node = x_node,
        .to_port = @intCast(sig.inputIndex(port_name).?),
        .source = sourceSlot(plan, cl.from),
        .from_node = cl.from.node,
        .gain = cl.gain,
    });
    append(st, .{
        .to_node = cl.to.node.?,
        .to_port = @intCast(cl.to.index),
        .source = plan.n_external_slots + st.out_cursor +
            contract.slotsBefore(sig.outputs, sig.outputIndex(port_name).?),
        .from_node = x_node,
        .gain = 1.0,
    });
    if (t.needs_attitude) try appendAttitude(spec, plan, body.?, x_node, sig, st, diag);
    st.generated += 1;
    st.node_cursor += 1;
    st.out_cursor += sig.outputSlots();
}

fn appendFlowSupply(
    plan: *Plan,
    cl: Classified,
    f: FlowSupply,
    st: *BuildState,
    diag: *Diagnostic,
) CompileError!void {
    const sig = flow_supply.Model.signature;
    const x_node = st.node_cursor;
    plan.nodes[x_node] = .{
        .name = try generatedName(st.generated, diag),
        .component = .{ .flow_supply = .{ .apply = .{ .placement = f.placement } } },
        .placement = .{},
        .n_in = @intCast(sig.inputSlots()),
        .n_out = @intCast(sig.outputSlots()),
        .n_state = 0,
        .state_offset = 0,
        .out_offset = st.out_cursor,
        .inputs = @splat(.{}),
    };
    const port = sig.inputIndex("airflow").?;
    append(st, .{
        .to_node = x_node,
        .to_port = @intCast(port),
        .source = sourceSlot(plan, cl.from),
        .from_node = cl.from.node,
        .gain = cl.gain,
    });
    append(st, .{
        .to_node = cl.to.node.?,
        .to_port = @intCast(cl.to.index),
        .source = plan.n_external_slots + st.out_cursor +
            contract.slotsBefore(sig.outputs, sig.outputIndex("airflow").?),
        .from_node = x_node,
        .gain = 1.0,
    });
    st.generated += 1;
    st.node_cursor += 1;
    st.out_cursor += sig.outputSlots();
}

fn appendAttitude(
    spec: *const Spec,
    plan: *Plan,
    b: Body,
    x_node: u16,
    sig: contract.Signature,
    st: *BuildState,
    diag: *Diagnostic,
) CompileError!void {
    _ = spec;
    const b_node = &plan.nodes[b.node];
    const b_sig = b_node.component.signature();
    const b_port = b.attitude_port orelse {
        diag.set("the body has no 'attitude' output for world-frame transforms", .{});
        return error.BodyHasNoAttitude;
    };
    append(st, .{
        .to_node = x_node,
        .to_port = @intCast(sig.inputIndex("q").?),
        .source = plan.n_external_slots + b_node.out_offset +
            contract.slotsBefore(b_sig.outputs, b_port),
        .from_node = b.node,
        .gain = 1.0,
    });
}

fn sourceSlot(plan: *const Plan, ep: SpecEndpoint) u16 {
    if (ep.node) |ni| {
        const node = &plan.nodes[ni];
        const sig = node.component.signature();
        return plan.n_external_slots + node.out_offset +
            contract.slotsBefore(sig.outputs, ep.index);
    }
    return plan.external_offsets[ep.index];
}

fn generatedName(n: u16, diag: *Diagnostic) CompileError!base.Name {
    var buf: [limits.max_name_len]u8 = undefined;
    const text = std.fmt.bufPrint(&buf, "__x_{d}", .{n}) catch {
        diag.set("cannot name generated node {d}", .{n});
        return error.TooManyGeneratedNodes;
    };
    return base.Name.init(text) catch {
        diag.set("generated node name '{s}' is invalid", .{text});
        return error.TooManyGeneratedNodes;
    };
}

// ---------------------------------------------------------------------------------------
// Drivers, links and order.
// ---------------------------------------------------------------------------------------

/// Counts the sources of every input port using the (zeroed) wiring table, then rejects a
/// `single` port with zero or several sources. `layoutLinks` overwrites the table afterwards.
fn checkDrivers(plan: *Plan, resolved: []const Resolved, diag: *Diagnostic) CompileError!void {
    for (plan.nodes) |*node| node.inputs = @splat(.{});
    for (resolved) |r| plan.nodes[r.to_node].inputs[r.to_port].count += 1;

    for (plan.nodes) |*node| {
        const sig = node.component.signature();
        for (sig.inputs, 0..) |port, pi| {
            const count = node.inputs[pi].count;
            if (port.ptype.fan_in == .sum) continue;
            if (count == 0) {
                diag.set("input '{s}.{s}' is not connected", .{ node.name.slice(), port.name });
                return error.UnconnectedInput;
            }
            if (count > 1) {
                diag.set("input '{s}.{s}' is driven {d} times (only summing ports take several)", .{
                    node.name.slice(), port.name, count,
                });
                return error.MultiplyDriven;
            }
        }
    }
}

fn layoutLinks(plan: *Plan, resolved: []const Resolved) void {
    var cursor: u16 = 0;
    for (plan.nodes, 0..) |*node, ni| {
        const sig = node.component.signature();
        var slot: u16 = 0;
        for (sig.inputs, 0..) |port, pi| {
            const first = cursor;
            for (resolved) |r| {
                if (r.to_node != ni or r.to_port != pi) continue;
                plan.links[cursor] = .{ .source = r.source, .gain = r.gain };
                cursor += 1;
            }
            node.inputs[pi] = .{
                .first = first,
                .count = cursor - first,
                .slot = slot,
                .width = port.ptype.width(),
            };
            slot += @as(u16, port.ptype.width());
        }
        assert(slot == @as(u16, node.n_in));
    }
    assert(cursor == plan.n_links);
}

/// Kahn's algorithm. Only links into feedthrough components constrain the order: a component
/// without feedthrough computes its outputs from its states alone.
fn orderNodes(
    plan: *Plan,
    resolved: []const Resolved,
    waiting: []u16,
    placed: []bool,
    diag: *Diagnostic,
) CompileError!void {
    const n: usize = plan.n_nodes;
    assert(waiting.len == n and placed.len == n);
    @memset(waiting, 0);
    @memset(placed, false);

    for (resolved) |r| {
        if (constrains(plan, r)) waiting[r.to_node] += 1;
    }
    for (0..n) |step| {
        const next = firstReady(n, waiting, placed) orelse {
            reportLoop(plan, placed, diag);
            return error.AlgebraicLoop;
        };
        placed[next] = true;
        plan.order[step] = @intCast(next);
        for (resolved) |r| {
            if (r.from_node == @as(u16, @intCast(next)) and constrains(plan, r)) {
                waiting[r.to_node] -= 1;
            }
        }
    }
}

fn constrains(plan: *const Plan, r: Resolved) bool {
    return r.from_node != null and plan.nodes[r.to_node].component.signature().feedthrough;
}

fn firstReady(n: usize, waiting: []const u16, placed: []const bool) ?usize {
    for (0..n) |i| {
        if (!placed[i] and waiting[i] == 0) return i;
    }
    return null;
}

fn reportLoop(plan: *const Plan, placed: []const bool, diag: *Diagnostic) void {
    var buf: [200]u8 = undefined;
    var w = std.Io.Writer.fixed(&buf);
    for (plan.nodes, 0..) |*node, i| {
        if (placed[i]) continue;
        w.print("{s}{s}", .{ if (w.end == 0) "" else ", ", node.name.slice() }) catch break;
    }
    diag.set("algebraic loop among components: {s}", .{w.buffered()});
}

// ---------------------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------------------

const ComponentSpec = spec_mod.ComponentSpec;
const ConnectionSpec = spec_mod.ConnectionSpec;
const ExternalSpec = spec_mod.ExternalSpec;

const test_plan_bytes = 256 * 1024;
const test_ws_bytes = 8 * 1024;
const test_mb_ws_bytes = 512 * 1024;

const gain2: spec_mod.Component = .{ .gain = .{ .linear = .{ .k = 2.0 } } };
const mass1: spec_mod.Component = .{ .point_mass = .{ .rigid = .{ .mass_kg = 1.0 } } };

fn compileForTest(
    spec: *const Spec,
    storage: []align(plan_mod.storage_alignment) u8,
    diag: *Diagnostic,
) !*Plan {
    try std.testing.expect(bytesNeeded(spec) <= storage.len);
    return compileInto(storage, spec, diag);
}

fn expectFails(spec: Spec, expected: CompileError) !void {
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    try std.testing.expectError(expected, compileForTest(&spec, &storage, &diag));
    try std.testing.expect(diag.message().len > 0);
}

test "a chain of gains compiles in dependency order" {
    // Declared out of order on purpose: c depends on b depends on a.
    const spec: Spec = .{
        .components = &.{
            .{ .name = "c", .component = gain2 },
            .{ .name = "b", .component = gain2 },
            .{ .name = "a", .component = gain2 },
        },
        .externals = &.{.{ .name = "x", .dim = base.dim.dimensionless }},
        .connections = &.{
            .{ .from = "x", .to = "a.x" },
            .{ .from = "a.y", .to = "b.x" },
            .{ .from = "b.y", .to = "c.x" },
        },
    };
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    try std.testing.expectEqual(@as(u16, 3), plan.n_nodes);
    const names = [_][]const u8{
        plan.nodes[plan.order[0]].name.slice(),
        plan.nodes[plan.order[1]].name.slice(),
        plan.nodes[plan.order[2]].name.slice(),
    };
    try std.testing.expectEqualStrings("a", names[0]);
    try std.testing.expectEqualStrings("b", names[1]);
    try std.testing.expectEqualStrings("c", names[2]);

    var ws_storage: [test_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    const ws = plan_mod.Workspace.into(plan, &ws_storage);
    const v = plan.evaluate(&.{}, &.{3.0}, ws);
    try std.testing.expectEqual(base.Validity.valid, v);
    try std.testing.expectEqual(@as(f64, 24.0), ws.signals[plan.signalIndex("c.y").?]);
    try std.testing.expectEqual(@as(f64, 6.0), ws.signals[plan.signalIndex("a.y").?]);
}

test "structural errors are caught with a diagnostic" {
    const x = ExternalSpec{ .name = "x", .dim = base.dim.dimensionless };
    const wired_a = [_]ConnectionSpec{.{ .from = "x", .to = "a.x" }};

    const bad_name: [1]ComponentSpec = .{.{ .name = "bad name", .component = gain2 }};
    try expectFails(.{ .components = &bad_name }, error.InvalidName);
    try expectFails(.{ .components = &.{
        .{ .name = "a", .component = gain2 },
        .{ .name = "a", .component = gain2 },
    } }, error.DuplicateName);
    try expectFails(.{
        .components = &.{.{ .name = "a", .component = gain2 }},
        .externals = &.{ x, x },
    }, error.DuplicateName);
    const lone_gain: [1]ComponentSpec = .{.{ .name = "a", .component = gain2 }};
    try expectFails(.{ .components = &lone_gain }, error.UnconnectedInput);
    try expectFails(.{
        .components = &.{.{ .name = "a", .component = gain2 }},
        .externals = &.{x},
        .connections = &(wired_a ++ wired_a),
    }, error.MultiplyDriven);
    try expectFails(.{
        .components = &.{.{ .name = "a", .component = gain2 }},
        .externals = &.{x},
        .connections = &.{.{ .from = "nope", .to = "a.x" }},
    }, error.UnknownExternal);
    try expectFails(.{
        .components = &.{.{ .name = "a", .component = gain2 }},
        .externals = &.{x},
        .connections = &.{.{ .from = "x", .to = "ghost.x" }},
    }, error.UnknownComponent);
    try expectFails(.{
        .components = &.{.{ .name = "a", .component = gain2 }},
        .externals = &.{x},
        .connections = &.{.{ .from = "x", .to = "a.z" }},
    }, error.UnknownPort);
    try expectFails(.{
        .components = &.{.{ .name = "a", .component = gain2 }},
        .externals = &.{x},
        .connections = &.{.{ .from = "x", .to = "a" }},
    }, error.BadPath);
    try expectFails(.{
        .components = &.{.{ .name = "a", .component = gain2 }},
        .externals = &.{x},
        .connections = &.{.{ .from = "x", .to = "a.x", .gain = std.math.nan(f64) }},
    }, error.InvalidGain);
}

test "connecting mismatched dimensions is rejected and explained" {
    const spec: Spec = .{
        .components = &.{.{ .name = "body", .component = mass1 }},
        .externals = &.{.{ .name = "speed", .dim = base.dim.speed }},
        .connections = &.{.{ .from = "speed", .to = "body.force" }},
    };
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    try std.testing.expectError(
        error.DimensionMismatch,
        compileForTest(&spec, &storage, &diag),
    );
    try std.testing.expectEqualStrings(
        "speed [m*s^-1] cannot drive body.force [m*kg*s^-2]",
        diag.message(),
    );
}

test "bad parameters and initial states are rejected" {
    const bad_mass: spec_mod.Component = .{ .point_mass = .{ .rigid = .{ .mass_kg = -1.0 } } };
    const bad: [1]ComponentSpec = .{.{ .name = "m", .component = bad_mass }};
    try expectFails(.{ .components = &bad }, error.InvalidParameter);
    try expectFails(.{ .components = &.{
        .{ .name = "m", .component = mass1, .initial_state = &.{1.0} },
    } }, error.BadInitialState);
    try expectFails(.{ .components = &.{
        .{ .name = "m", .component = mass1, .initial_state = &.{ 1.0, std.math.nan(f64) } },
    } }, error.BadInitialState);
}

test "an algebraic loop is detected and named" {
    const spec: Spec = .{
        .components = &.{
            .{ .name = "a", .component = gain2 },
            .{ .name = "b", .component = gain2 },
        },
        .connections = &.{
            .{ .from = "a.y", .to = "b.x" },
            .{ .from = "b.y", .to = "a.x" },
        },
    };
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    try std.testing.expectError(error.AlgebraicLoop, compileForTest(&spec, &storage, &diag));
    try std.testing.expectEqualStrings("algebraic loop among components: a, b", diag.message());

    // A component feeding itself is the smallest loop.
    const selfie: Spec = .{
        .components = &.{.{ .name = "a", .component = gain2 }},
        .connections = &.{.{ .from = "a.y", .to = "a.x" }},
    };
    try std.testing.expectError(error.AlgebraicLoop, compileForTest(&selfie, &storage, &diag));
}

test "the old component cap is gone and an undersized buffer is refused" {
    // 65 summing nodes: more than the old `max_components`, and each `force` input may be
    // legally unconnected.
    var comps: [65]ComponentSpec = undefined;
    var names: [65][8]u8 = undefined;
    for (&comps, 0..) |*c, i| {
        const name = std.fmt.bufPrint(&names[i], "m{d}", .{i}) catch unreachable;
        c.* = .{ .name = name, .component = mass1 };
    }
    const spec: Spec = .{ .components = &comps };
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    try std.testing.expectEqual(@as(u16, 65), plan.n_nodes);

    var small: [8]u8 align(plan_mod.storage_alignment) = undefined;
    var small_diag: Diagnostic = .{};
    try std.testing.expectError(error.BufferTooSmall, compileInto(&small, &spec, &small_diag));
    try std.testing.expect(small_diag.message().len > 0);
}

test "summing ports accept several sources and none" {
    const spec: Spec = .{
        .components = &.{.{ .name = "mass", .component = mass1 }},
        .externals = &.{
            .{ .name = "f1", .dim = base.dim.force },
            .{ .name = "f2", .dim = base.dim.force },
        },
        .connections = &.{
            .{ .from = "f1", .to = "mass.force" },
            .{ .from = "f2", .to = "mass.force", .gain = -1.0 },
        },
    };
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    var ws_storage: [test_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    const ws = plan_mod.Workspace.into(plan, &ws_storage);
    var dx: [2]f64 = undefined;
    _ = plan.rhs(&.{ 0.0, 0.0 }, &.{ 10.0, 4.0 }, ws, &dx);
    try std.testing.expectEqual(@as(f64, 6.0), dx[0]); // (10 - 4) / 1 kg

    const unloaded: Spec = .{ .components = &.{.{ .name = "mass", .component = mass1 }} };
    const plan2 = try compileForTest(&unloaded, &storage, &diag);
    const ws2 = plan_mod.Workspace.into(plan2, &ws_storage);
    _ = plan2.rhs(&.{ 0.0, 0.0 }, &.{}, ws2, &dx);
    try std.testing.expectEqual(@as(f64, 0.0), dx[0]);
}

test "initial states land in the right place" {
    const spec: Spec = .{ .components = &.{
        .{ .name = "m1", .component = mass1, .initial_state = &.{ 1.5, 2.5 } },
        .{ .name = "m2", .component = mass1 },
        .{ .name = "m3", .component = mass1, .initial_state = &.{ -1.0, 9.0 } },
    } };
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    try std.testing.expectEqual(@as(u16, 6), plan.n_states);
    const expected = [_]f64{ 1.5, 2.5, 0.0, 0.0, -1.0, 9.0 };
    try std.testing.expectEqualSlices(f64, &expected, plan.initial_state[0..6]);
    try std.testing.expectEqual(@as(?u16, 5), plan.stateIndex("m3.position"));
    try std.testing.expectEqual(@as(?u16, 2), plan.signalIndex("m2.velocity"));
}

/// One gain wired to one external: no states, so the workspace is header plus two slices.
const gain_spec: Spec = .{
    .components = &.{.{ .name = "a", .component = gain2 }},
    .externals = &.{.{ .name = "x", .dim = base.dim.dimensionless }},
    .connections = &.{.{ .from = "x", .to = "a.x" }},
};

test "bytesNeeded is exact and one byte less is refused" {
    const needed = comptime bytesNeeded(&gain_spec);
    var exact: [needed]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileInto(&exact, &gain_spec, &diag);

    // Every slice is exactly as long as its count, and the header sits at offset 0.
    try std.testing.expectEqual(@as(usize, 1), plan.external_names.len);
    try std.testing.expectEqual(@as(usize, 1), plan.nodes.len);
    try std.testing.expectEqual(@as(usize, 1), plan.order.len);
    try std.testing.expectEqual(@as(usize, 1), plan.links.len);
    try std.testing.expectEqual(@as(usize, 2), plan.n_signals);
    try std.testing.expectEqual(@as(usize, 0), plan.n_states);
    // The header sits at offset 0 of the caller's buffer.
    try std.testing.expectEqual(@intFromPtr(&exact), @intFromPtr(plan));

    var short_diag: Diagnostic = .{};
    try std.testing.expectError(
        error.BufferTooSmall,
        compileInto(exact[0 .. needed - 1], &gain_spec, &short_diag),
    );
    try std.testing.expect(short_diag.message().len > 0);

    // A zero-state workspace still carries its header, signals and validity slices.
    const ws_bytes = plan_mod.Workspace.bytesNeeded(plan);
    try std.testing.expect(ws_bytes >= @sizeOf(plan_mod.Workspace));
    var ws_storage: [test_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    const ws = plan_mod.Workspace.into(plan, &ws_storage);
    try std.testing.expectEqual(@as(usize, 2), ws.signals.len);
    try std.testing.expectEqual(@as(usize, 1), ws.validity.len);
    _ = plan.evaluate(&.{}, &.{3.0}, ws);
    try std.testing.expectEqual(@as(f64, 6.0), ws.signals[1]);
}

test "the same spec in two buffers gives identical plans and signals" {
    const needed = comptime bytesNeeded(&gain_spec);
    var buffer_a: [needed]u8 align(plan_mod.storage_alignment) = undefined;
    var buffer_b: [needed]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan_a = try compileInto(&buffer_a, &gain_spec, &diag);
    const plan_b = try compileInto(&buffer_b, &gain_spec, &diag);

    try std.testing.expectEqualSlices(u16, plan_a.order, plan_b.order);
    try std.testing.expectEqual(plan_a.n_links, plan_b.n_links);
    try std.testing.expectEqualSlices(f64, plan_a.initial_state, plan_b.initial_state);

    var ws_a_storage: [test_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var ws_b_storage: [test_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    const ws_a = plan_mod.Workspace.into(plan_a, &ws_a_storage);
    const ws_b = plan_mod.Workspace.into(plan_b, &ws_b_storage);
    _ = plan_a.evaluate(&.{}, &.{1.5}, ws_a);
    _ = plan_b.evaluate(&.{}, &.{1.5}, ws_b);
    try std.testing.expectEqualSlices(f64, ws_a.signals, ws_b.signals);
}

test "one buffer can hold plan A, then plan B" {
    const spec_b: Spec = .{
        .components = &.{.{ .name = "b", .component = gain2 }},
        .externals = &.{.{ .name = "y", .dim = base.dim.dimensionless }},
        .connections = &.{.{ .from = "y", .to = "b.x" }},
    };
    var buffer: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var ws_storage: [test_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};

    const plan_a = try compileForTest(&gain_spec, &buffer, &diag);
    const ws_a = plan_mod.Workspace.into(plan_a, &ws_storage);
    _ = plan_a.evaluate(&.{}, &.{2.0}, ws_a);
    const value_a = ws_a.signals[plan_a.signalIndex("a.y").?];

    // Recompiling overwrites `buffer`; `plan_a` is dead from here on.
    const plan_b = try compileForTest(&spec_b, &buffer, &diag);
    try std.testing.expectEqual(@as(f64, 4.0), value_a);
    const ws_b = plan_mod.Workspace.into(plan_b, &ws_storage);
    _ = plan_b.evaluate(&.{}, &.{5.0}, ws_b);
    try std.testing.expectEqual(@as(f64, 10.0), ws_b.signals[plan_b.signalIndex("b.y").?]);
}

const body_6dof: spec_mod.Component = .{ .body = .{ .six_dof = .{
    .mass_kg = 1.0,
    .inertia_kg_m2 = .{ .x = 1.0, .y = 1.0, .z = 1.0 },
} } };
const load_point: spec_mod.Component = .{ .load = .{ .point = .{} } };
const world_force: ExternalSpec = .{
    .name = "f",
    .dim = base.dim.force,
    .shape = .vec3,
    .quantity = .force,
    .frame = .world,
};

fn vecAt(ws: *const plan_mod.Workspace, slots: plan_mod.Plan.SignalSlots) base.Vec3 {
    return .{
        .x = ws.signals[slots.index],
        .y = ws.signals[slots.index + 1],
        .z = ws.signals[slots.index + 2],
    };
}

fn expectVec(expected: base.Vec3, actual: base.Vec3) !void {
    try std.testing.expectApproxEqAbs(expected.x, actual.x, 1.0e-12);
    try std.testing.expectApproxEqAbs(expected.y, actual.y, 1.0e-12);
    try std.testing.expectApproxEqAbs(expected.z, actual.z, 1.0e-12);
}

test "a world vector reaches an identity local port unchanged" {
    const spec: Spec = .{
        .components = &.{
            .{ .name = "body", .component = body_6dof },
            .{ .name = "l", .component = load_point },
        },
        .externals = &.{world_force},
        .connections = &.{.{ .from = "f", .to = "l.force" }},
    };
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var ws_storage: [test_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    try std.testing.expectEqual(@as(u16, 3), plan.n_nodes);
    try std.testing.expectEqual(@as(u16, 3), plan.n_links);
    try std.testing.expectEqual(@as(u16, 3), plan.n_external_slots);

    const ws = plan_mod.Workspace.into(plan, &ws_storage);
    _ = plan.evaluate(plan.initial_state, &.{ 1.0, 2.0, 3.0 }, ws);
    try expectVec(.{ .x = 1.0, .y = 2.0, .z = 3.0 }, vecAt(ws, plan.signalSlots("l.force").?));
}

test "the body attitude rotates world into body" {
    // Yaw of 90 degrees: body +x maps to world +y, so world +x is body -y.
    const yaw = base.Quat.fromEuler(0.0, 0.0, std.math.pi / 2.0);
    const initial = components.body.initialState(.{ .attitude = yaw });
    const spec: Spec = .{
        .components = &.{
            .{
                .name = "body",
                .component = body_6dof,
                .initial_state = &initial,
            },
            .{ .name = "l", .component = load_point },
        },
        .externals = &.{world_force},
        .connections = &.{.{ .from = "f", .to = "l.force" }},
    };
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var ws_storage: [test_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    const ws = plan_mod.Workspace.into(plan, &ws_storage);
    _ = plan.evaluate(plan.initial_state, &.{ 1.0, 0.0, 0.0 }, ws);
    try expectVec(.{ .y = -1.0 }, vecAt(ws, plan.signalSlots("l.force").?));
}

test "world to local composes the placement with the body attitude" {
    // Level body, local frame yawed 90 degrees: world +x becomes local -y.
    const placement: spec_mod.Placement = .{ .attitude_rad = .{ .z = std.math.pi / 2.0 } };
    const spec: Spec = .{
        .components = &.{
            .{ .name = "body", .component = body_6dof },
            .{ .name = "l", .component = load_point, .placement = placement },
        },
        .externals = &.{world_force},
        .connections = &.{.{ .from = "f", .to = "l.force" }},
    };
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var ws_storage: [test_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    const ws = plan_mod.Workspace.into(plan, &ws_storage);
    _ = plan.evaluate(plan.initial_state, &.{ 1.0, 0.0, 0.0 }, ws);
    try expectVec(.{ .y = -1.0 }, vecAt(ws, plan.signalSlots("l.force").?));
}

test "a local vector rotates between two component frames" {
    const a_place: spec_mod.Placement = .{ .attitude_rad = .{ .z = 0.3 } };
    const b_place: spec_mod.Placement = .{ .attitude_rad = .{ .z = -0.5 } };
    const spec: Spec = .{
        .components = &.{
            .{ .name = "body", .component = body_6dof },
            .{ .name = "a", .component = load_point, .placement = a_place },
            .{ .name = "b", .component = load_point, .placement = b_place },
        },
        .externals = &.{.{
            .name = "f",
            .dim = base.dim.force,
            .shape = .vec3,
            .quantity = .force,
            .frame = .body,
        }},
        .connections = &.{
            .{ .from = "f", .to = "a.force" },
            .{ .from = "a.force", .to = "b.force" },
        },
    };
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var ws_storage: [test_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    const ws = plan_mod.Workspace.into(plan, &ws_storage);
    const input: base.Vec3 = .{ .x = 1.0, .y = 2.0, .z = 3.0 };
    _ = plan.evaluate(plan.initial_state, &.{ input.x, input.y, input.z }, ws);

    // f is body-frame, so a.force is already conj(q_a) * input; the A -> B node then gives
    // conj(q_b) * q_a * (conj(q_a) * input) = conj(q_b) * input.
    const qb = base.Quat.fromEuler(0.0, 0.0, -0.5);
    const expected = base.Quat.conjugate(qb).rotate(input);
    try expectVec(expected, vecAt(ws, plan.signalSlots("b.force").?));
}

test "velocity transforms involving a local frame need rate_shift" {
    const empty: Spec = .{ .components = &.{} };
    const from: SpecEndpoint = .{
        .node = null,
        .index = 0,
        .ptype = contract.vec3(base.dim.speed, .velocity, .body),
        .frame = .body,
    };
    const to: SpecEndpoint = .{
        .node = 1,
        .index = 0,
        .ptype = contract.vec3(base.dim.speed, .velocity, .local),
        .frame = .{ .local = 1 },
    };
    var diag: Diagnostic = .{};
    try std.testing.expectError(
        error.FrameMismatch,
        frameTransform(&empty, from, to, null, &diag),
    );
    try std.testing.expect(std.mem.indexOf(u8, diag.message(), "rate_shift") != null);
}

test "acceleration transforms are refused" {
    const empty: Spec = .{ .components = &.{} };
    const from: SpecEndpoint = .{
        .node = null,
        .index = 0,
        .ptype = contract.vec3(base.dim.acceleration, .acceleration, .body),
        .frame = .body,
    };
    const to: SpecEndpoint = .{
        .node = 1,
        .index = 0,
        .ptype = contract.vec3(base.dim.acceleration, .acceleration, .local),
        .frame = .{ .local = 1 },
    };
    var diag: Diagnostic = .{};
    try std.testing.expectError(
        error.FrameMismatch,
        frameTransform(&empty, from, to, null, &diag),
    );
    try std.testing.expect(std.mem.indexOf(u8, diag.message(), "acceleration") != null);
}

test "a vec3 external occupies three slots" {
    const spec: Spec = .{
        .components = &.{
            .{ .name = "body", .component = body_6dof },
            .{ .name = "l", .component = load_point },
        },
        .externals = &.{world_force},
        .connections = &.{.{ .from = "f", .to = "l.force" }},
    };
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    try std.testing.expectEqual(@as(u16, 3), plan.n_external_slots);
    try std.testing.expectEqual(@as(usize, 3), plan.external_ptypes[0].width());
    try std.testing.expectEqual(@as(u16, 0), plan.signalIndex("f").?);
    const slots = plan.signalSlots("f").?;
    try std.testing.expectEqual(@as(u16, 0), slots.index);
    try std.testing.expectEqual(@as(u8, 3), slots.width);
}

test "a transformed spec fits exactly in bytesNeeded" {
    const spec: Spec = .{
        .components = &.{
            .{ .name = "body", .component = body_6dof },
            .{ .name = "l", .component = load_point },
        },
        .externals = &.{world_force},
        .connections = &.{.{ .from = "f", .to = "l.force" }},
    };
    const needed = bytesNeeded(&spec);
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    _ = try compileInto(storage[0..needed], &spec, &diag);
    try std.testing.expectError(
        error.BufferTooSmall,
        compileInto(storage[0 .. needed - 1], &spec, &diag),
    );
}

test "a scalar with a frame is refused" {
    try expectFails(.{
        .components = &.{},
        .externals = &.{.{ .name = "x", .dim = base.dim.force, .frame = .body }},
    }, error.FrameMismatch);
}

test "a non-finite placement is refused" {
    try expectFails(.{ .components = &.{.{
        .name = "a",
        .component = gain2,
        .placement = .{ .position_m = .{ .x = std.math.nan(f64) } },
    }} }, error.BadPlacement);
}

test "two bodies are ambiguous" {
    try expectFails(.{ .components = &.{
        .{ .name = "b1", .component = body_6dof },
        .{ .name = "b2", .component = body_6dof },
    } }, error.AmbiguousBody);
}

test "the generated-node prefix is reserved" {
    try expectFails(.{
        .components = &.{.{ .name = "__x_0", .component = gain2 }},
    }, error.InvalidName);
}

test "an empty body state defaults to zero and identity" {
    const spec: Spec = .{
        .components = &.{.{ .name = "body", .component = body_6dof }},
    };
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    const expected = components.body.initialState(.{});
    try std.testing.expectEqualSlices(f64, &expected, plan.initial_state);
    try std.testing.expectEqual(@as(usize, 1), plan.attitude_states.len);
    try std.testing.expectEqual(plan.stateIndex("body.attitude").?, plan.attitude_states[0]);
}

test "an initial body quaternion is normalized at compile time" {
    const initial = components.body.initialState(.{ .attitude = .{ .w = 2.0 } });
    const spec: Spec = .{
        .components = &.{.{
            .name = "body",
            .component = body_6dof,
            .initial_state = &initial,
        }},
    };
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    const expected = components.body.initialState(.{});
    try std.testing.expectEqualSlices(f64, &expected, plan.initial_state);
}

test "a zero initial quaternion is refused" {
    const initial = components.body.initialState(.{ .attitude = .{ .w = 0.0 } });
    try expectFails(.{
        .components = &.{.{
            .name = "body",
            .component = body_6dof,
            .initial_state = &initial,
        }},
    }, error.BadInitialState);
}

test "the generated-node prefix is reserved for externals too" {
    try expectFails(.{
        .components = &.{},
        .externals = &.{.{ .name = "__x_0", .dim = base.dim.dimensionless }},
    }, error.InvalidName);
}

fn wrenchAt(ws: *const plan_mod.Workspace, slots: plan_mod.Plan.SignalSlots) base.Wrench {
    return .{
        .force = vecAt(ws, slots),
        .moment = .{
            .x = ws.signals[slots.index + 3],
            .y = ws.signals[slots.index + 4],
            .z = ws.signals[slots.index + 5],
        },
    };
}

test "a rigid wrench at an offset produces body force and moment" {
    // A +x force 0.4 m above the CG (z is down) pitches the body nose down: M = r x F = -y.
    const place: spec_mod.Placement = .{ .position_m = .{ .z = -0.4 } };
    const spec: Spec = .{
        .components = &.{
            .{ .name = "body", .component = body_6dof },
            .{ .name = "l", .component = load_point, .placement = place },
        },
        .externals = &.{world_force},
        .connections = &.{
            .{ .from = "f", .to = "l.force" },
            .{ .from = "l.wrench", .to = "body.mount", .attachment = .rigid },
        },
    };
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var ws_storage: [test_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);

    // One rotate for f -> l.force, one mount for l.wrench -> body.mount.
    try std.testing.expectEqual(@as(u16, 4), plan.n_nodes);
    const mount_slots = plan.signalSlots("__x_1.wrench").?;
    const body_mount = plan.nodes[0].inputs[0];
    try std.testing.expectEqual(@as(u16, 1), body_mount.count);
    try std.testing.expectEqual(mount_slots.index, plan.links[body_mount.first].source);

    const ws = plan_mod.Workspace.into(plan, &ws_storage);
    _ = plan.evaluate(plan.initial_state, &.{ 2.0, 0.0, 0.0 }, ws);
    const w = wrenchAt(ws, mount_slots);
    try expectVec(.{ .x = 2.0 }, w.force);
    try expectVec(.{ .y = -0.8 }, w.moment);
}

test "a component cannot be rigidly attached twice" {
    try expectFails(.{
        .components = &.{
            .{ .name = "body", .component = body_6dof },
            .{ .name = "l", .component = load_point },
        },
        .connections = &.{
            .{ .from = "l.wrench", .to = "body.mount", .attachment = .rigid },
            .{ .from = "l.wrench", .to = "body.mount", .attachment = .rigid },
        },
    }, error.MultiplyDriven);
}

test "a rigid attachment from a non-wrench output is refused" {
    try expectFails(.{
        .components = &.{
            .{ .name = "body", .component = body_6dof },
            .{ .name = "l", .component = load_point },
        },
        .connections = &.{
            .{ .from = "l.force", .to = "body.mount", .attachment = .rigid },
        },
    }, error.RigidAttachmentNotWrench);
}

test "a rigid attachment from an external is refused" {
    try expectFails(.{
        .components = &.{.{ .name = "body", .component = body_6dof }},
        .externals = &.{.{
            .name = "w",
            .dim = base.dim.force,
            .shape = .wrench,
            .quantity = .wrench,
            .frame = .world,
        }},
        .connections = &.{
            .{ .from = "w", .to = "body.mount", .attachment = .rigid },
        },
    }, error.RigidAttachmentNotWrench);
}

test "a rigid attachment to something other than the mount is refused" {
    try expectFails(.{
        .components = &.{
            .{ .name = "body", .component = body_6dof },
            .{ .name = "a", .component = load_point },
            .{ .name = "b", .component = load_point },
        },
        .connections = &.{
            .{ .from = "a.wrench", .to = "b.moment", .attachment = .rigid },
        },
    }, error.RigidAttachmentToNonBody);
}

test "a rigid attachment needs a body" {
    try expectFails(.{
        .components = &.{.{
            .name = "l",
            .component = load_point,
        }},
        .connections = &.{
            .{ .from = "l.wrench", .to = "l.moment", .attachment = .rigid },
        },
    }, error.AmbiguousBody);
}

test "a rigid spec fits exactly in bytesNeeded" {
    const place: spec_mod.Placement = .{ .position_m = .{ .z = -0.4 } };
    const spec: Spec = .{
        .components = &.{
            .{ .name = "body", .component = body_6dof },
            .{ .name = "l", .component = load_point, .placement = place },
        },
        .externals = &.{world_force},
        .connections = &.{
            .{ .from = "f", .to = "l.force" },
            .{ .from = "l.wrench", .to = "body.mount", .attachment = .rigid },
        },
    };
    const needed = bytesNeeded(&spec);
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    _ = try compileInto(storage[0..needed], &spec, &diag);
    try std.testing.expectError(
        error.BufferTooSmall,
        compileInto(storage[0 .. needed - 1], &spec, &diag),
    );
}

test "two components attach rigidly to the same mount" {
    const spec: Spec = .{
        .components = &.{
            .{ .name = "body", .component = body_6dof },
            .{
                .name = "a",
                .component = load_point,
                .placement = .{ .position_m = .{ .z = -0.4 } },
            },
            .{
                .name = "b",
                .component = load_point,
                .placement = .{ .position_m = .{ .x = 0.3 } },
            },
        },
        .connections = &.{
            .{ .from = "a.wrench", .to = "body.mount", .attachment = .rigid },
            .{ .from = "b.wrench", .to = "body.mount", .attachment = .rigid },
        },
    };
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    try std.testing.expectEqual(@as(u16, 5), plan.n_nodes);
    const mount = plan.nodes[0].inputs[0];
    try std.testing.expectEqual(@as(u16, 2), mount.count);
    try std.testing.expectEqual(@as(u8, 6), mount.width);
    // Both links carry a wrench, from the two generated mount nodes.
    for (plan.links[mount.first..][0..mount.count]) |link| {
        try std.testing.expect(link.source >= plan.n_external_slots);
    }
}

const body_force: ExternalSpec = .{
    .name = "fb",
    .dim = base.dim.force,
    .shape = .vec3,
    .quantity = .force,
    .frame = .body,
};

test "a rigid mount uses the source's orientation and offset" {
    // Local +x is yawed 90 degrees, so it points along body +y. The offset is 0.4 m above
    // the CG, so body M = r x F = +x.
    const place: spec_mod.Placement = .{
        .position_m = .{ .z = -0.4 },
        .attitude_rad = .{ .z = std.math.pi / 2.0 },
    };
    const spec: Spec = .{
        .components = &.{
            .{ .name = "body", .component = body_6dof },
            .{ .name = "l", .component = load_point, .placement = place },
        },
        .externals = &.{body_force},
        .connections = &.{
            .{ .from = "fb", .to = "l.force" },
            .{ .from = "l.wrench", .to = "body.mount", .attachment = .rigid },
        },
    };
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var ws_storage: [test_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    const ws = plan_mod.Workspace.into(plan, &ws_storage);
    _ = plan.evaluate(plan.initial_state, &.{ 0.0, 2.0, 0.0 }, ws);
    const w = wrenchAt(ws, plan.signalSlots("__x_1.wrench").?);
    try expectVec(.{ .y = 2.0 }, w.force);
    try expectVec(.{ .x = 0.8 }, w.moment);
}

const wing_linear: spec_mod.Component = .{ .wing = .{ .linear = .{
    .area_m2 = 1.2,
    .aspect_ratio = 8.0,
    .cl_alpha_per_rad = 5.0,
    .cd0 = 0.02,
    .oswald = 0.9,
    .alpha_stall_rad = 0.3,
} } };
const airflow_source: spec_mod.Component = .{ .airflow = .{ .freestream = .{} } };
const air_externals = [_]ExternalSpec{
    .{ .name = "rho", .dim = base.dim.density },
    .{ .name = "a", .dim = base.dim.speed },
};

fn wingCoefficients(alpha: f64) struct { lift: f64, drag: f64 } {
    const cl = 5.0 * alpha;
    const cd = 0.02 + cl * cl / (std.math.pi * 0.9 * 8.0);
    const q_s = 0.5 * 1.225 * 101.0 * 1.2;
    return .{ .lift = q_s * cl, .drag = q_s * cd };
}

fn mountedWrench(plan: *const Plan, ws: *const plan_mod.Workspace) !base.Wrench {
    const body = plan.nodeIndex("body").?;
    const mount = plan.nodes[body].inputs[0];
    try std.testing.expect(mount.count > 0);
    var total: base.Wrench = .{};
    for (plan.links[mount.first..][0..mount.count]) |link| {
        total = total.add(wrenchAt(ws, .{ .index = link.source, .width = 6 }));
    }
    return total;
}

fn airflowAt(ws: *const plan_mod.Workspace, slots: plan_mod.Plan.SignalSlots) base.Airflow {
    return .{
        .origin = .{
            .velocity = vecAt(ws, slots),
            .density = ws.signals[slots.index + 3],
            .speed_of_sound = ws.signals[slots.index + 4],
        },
        .rate = .{
            .x = ws.signals[slots.index + 5],
            .y = ws.signals[slots.index + 6],
            .z = ws.signals[slots.index + 7],
        },
    };
}

fn bodyAirflowWires() [4]ConnectionSpec {
    return .{
        .{ .from = "body.velocity_body", .to = "flow.velocity_body" },
        .{ .from = "body.rate_body", .to = "flow.rate_body" },
        .{ .from = "rho", .to = "flow.density" },
        .{ .from = "a", .to = "flow.speed_of_sound" },
    };
}

test "a supplied airflow field and a wing drive the mount with a pitch moment" {
    const place: spec_mod.Placement = .{ .position_m = .{ .x = 0.4 } };
    const initial = components.body.initialState(.{ .velocity_body = .{ .x = 10.0, .z = 1.0 } });
    const spec: Spec = .{
        .components = &.{
            .{
                .name = "body",
                .component = .{ .body = .{ .six_dof = .{
                    .mass_kg = 1.0,
                    .inertia_kg_m2 = .{ .x = 1.0, .y = 1.0, .z = 1.0 },
                    .gravity_m_s2 = 0.0,
                } } },
                .initial_state = &initial,
            },
            .{ .name = "flow", .component = airflow_source },
            .{ .name = "wing", .component = wing_linear, .placement = place },
        },
        .externals = &air_externals,
        .connections = &(bodyAirflowWires() ++ [_]ConnectionSpec{
            .{ .from = "flow.airflow", .to = "wing.airflow", .attachment = .airflow },
            .{ .from = "wing.wrench", .to = "body.mount", .attachment = .rigid },
        }),
    };
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var ws_storage: [test_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    const ws = plan_mod.Workspace.into(plan, &ws_storage);
    _ = plan.evaluate(plan.initial_state, &.{ 1.225, 340.0 }, ws);

    const field = airflowAt(ws, plan.signalSlots("__x_0.airflow").?);
    const flow: base.Flow = .{ .velocity = field.origin.velocity };
    try std.testing.expectApproxEqAbs(
        std.math.atan2(@as(f64, 1.0), 10.0),
        flow.alpha(),
        1e-12,
    );
    try std.testing.expectApproxEqAbs(@as(f64, 0.0), flow.beta(), 1e-12);
    try std.testing.expectApproxEqAbs(@sqrt(101.0), flow.airspeed(), 1e-12);
    const alpha = flow.alpha();

    const c = wingCoefficients(alpha);
    const local = wrenchAt(ws, plan.signalSlots("wing.wrench").?);
    try expectVec(.{ .x = -c.drag, .z = -c.lift }, local.force);
    try expectVec(.{}, local.moment);
    const mounted = try mountedWrench(plan, ws);
    try expectVec(.{ .x = -c.drag, .z = -c.lift }, mounted.force);
    try expectVec(.{ .y = 0.4 * c.lift }, mounted.moment);
}

test "a rotated placement turns body flow into local lift" {
    const place: spec_mod.Placement = .{ .attitude_rad = .{ .z = std.math.pi / 2.0 } };
    const initial = components.body.initialState(.{ .velocity_body = .{ .y = 10.0, .z = 1.0 } });
    const spec: Spec = .{
        .components = &.{
            .{
                .name = "body",
                .component = .{ .body = .{ .six_dof = .{
                    .mass_kg = 1.0,
                    .inertia_kg_m2 = .{ .x = 1.0, .y = 1.0, .z = 1.0 },
                    .gravity_m_s2 = 0.0,
                } } },
                .initial_state = &initial,
            },
            .{ .name = "flow", .component = airflow_source },
            .{ .name = "wing", .component = wing_linear, .placement = place },
        },
        .externals = &air_externals,
        .connections = &(bodyAirflowWires() ++ [_]ConnectionSpec{
            .{ .from = "flow.airflow", .to = "wing.airflow", .attachment = .airflow },
            .{ .from = "wing.wrench", .to = "body.mount", .attachment = .rigid },
        }),
    };
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var ws_storage: [test_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    const ws = plan_mod.Workspace.into(plan, &ws_storage);
    _ = plan.evaluate(plan.initial_state, &.{ 1.225, 340.0 }, ws);

    const field = airflowAt(ws, plan.signalSlots("__x_0.airflow").?);
    // Local +x is body +y, so the supplied field sees 10 m/s of axial flow and +z of alpha.
    try expectVec(.{ .x = 10.0, .z = 1.0 }, field.origin.velocity);
    const alpha = (@as(base.Flow, .{ .velocity = field.origin.velocity })).alpha();
    const c = wingCoefficients(alpha);
    const mounted = try mountedWrench(plan, ws);
    try expectVec(.{ .y = -c.drag, .z = -c.lift }, mounted.force);
    try expectVec(.{}, mounted.moment);
}

test "the generated supply adds the body rate shift at the target placement" {
    const initial = components.body.initialState(.{
        .velocity_body = .{ .x = 20.0 },
        .rate_body = .{ .z = 2.0 },
    });
    const spec: Spec = .{
        .components = &.{
            .{
                .name = "body",
                .component = .{ .body = .{ .six_dof = .{
                    .mass_kg = 1.0,
                    .inertia_kg_m2 = .{ .x = 1.0, .y = 1.0, .z = 1.0 },
                    .gravity_m_s2 = 0.0,
                } } },
                .initial_state = &initial,
            },
            .{ .name = "flow", .component = airflow_source },
            .{
                .name = "wing",
                .component = wing_linear,
                .placement = .{ .position_m = .{ .x = 1.0 } },
            },
        },
        .externals = &air_externals,
        .connections = &(bodyAirflowWires() ++ [_]ConnectionSpec{
            .{ .from = "flow.airflow", .to = "wing.airflow", .attachment = .airflow },
            .{ .from = "wing.wrench", .to = "body.mount", .attachment = .rigid },
        }),
    };
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var ws_storage: [test_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    const ws = plan_mod.Workspace.into(plan, &ws_storage);
    _ = plan.evaluate(plan.initial_state, &.{ 1.225, 340.0 }, ws);

    const field = airflowAt(ws, plan.signalSlots("__x_0.airflow").?);
    try expectVec(.{ .x = 20.0, .y = 2.0 }, field.origin.velocity);
    try expectVec(.{ .z = 2.0 }, field.rate);
    // omega x p = (+z) x (+x) = +y, so a section 1 m out sees a different local flow.
    try expectVec(.{ .x = 20.0, .y = 4.0 }, field.sample(.{ .x = 1.0 }).velocity);
}

const flight_externals = [_]ExternalSpec{
    .{
        .name = "velocity_body",
        .dim = base.dim.speed,
        .shape = .vec3,
        .quantity = .velocity,
        .frame = .body,
    },
    .{
        .name = "rate_body",
        .dim = base.dim.angular_rate,
        .shape = .vec3,
        .quantity = .angular_rate,
        .frame = .body,
    },
    .{ .name = "rho", .dim = base.dim.density },
    .{ .name = "a", .dim = base.dim.speed },
};

const flight_source_wires = [_]ConnectionSpec{
    .{ .from = "velocity_body", .to = "flow.velocity_body" },
    .{ .from = "rate_body", .to = "flow.rate_body" },
    .{ .from = "rho", .to = "flow.density" },
    .{ .from = "a", .to = "flow.speed_of_sound" },
};

test "symmetric wings cancel their moments and add their forces" {
    const left: spec_mod.Placement = .{ .position_m = .{ .y = 0.4 } };
    const right: spec_mod.Placement = .{ .position_m = .{ .y = -0.4 } };
    const spec: Spec = .{
        .components = &.{
            .{ .name = "body", .component = body_6dof },
            .{ .name = "flow", .component = airflow_source },
            .{ .name = "left", .component = wing_linear, .placement = left },
            .{ .name = "right", .component = wing_linear, .placement = right },
        },
        .externals = &flight_externals,
        .connections = &(flight_source_wires ++ [_]ConnectionSpec{
            .{ .from = "flow.airflow", .to = "left.airflow", .attachment = .airflow },
            .{ .from = "flow.airflow", .to = "right.airflow", .attachment = .airflow },
            .{ .from = "left.wrench", .to = "body.mount", .attachment = .rigid },
            .{ .from = "right.wrench", .to = "body.mount", .attachment = .rigid },
        }),
    };
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var ws_storage: [test_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    const ws = plan_mod.Workspace.into(plan, &ws_storage);
    const alpha = 0.1;
    const speed = @sqrt(101.0);
    _ = plan.evaluate(plan.initial_state, &.{
        speed * @cos(alpha),
        0.0,
        speed * @sin(alpha),
        0.0,
        0.0,
        0.0,
        1.225,
        340.0,
    }, ws);

    const c = wingCoefficients(alpha);
    const mounted = try mountedWrench(plan, ws);
    try expectVec(.{ .x = -2.0 * c.drag, .z = -2.0 * c.lift }, mounted.force);
    try expectVec(.{}, mounted.moment);
}

test "airflow must use an attachment into a local port" {
    const components_ok = [_]ComponentSpec{
        .{ .name = "body", .component = body_6dof },
        .{ .name = "flow", .component = airflow_source },
        .{ .name = "wing", .component = wing_linear },
    };
    const source_wires = bodyAirflowWires();
    try expectFails(.{
        .components = &components_ok,
        .externals = &air_externals,
        .connections = &(source_wires ++ [_]ConnectionSpec{.{
            .from = "flow.airflow",
            .to = "wing.airflow",
        }}),
    }, error.FrameMismatch);
    try expectFails(.{
        .components = &components_ok,
        .externals = &air_externals,
        .connections = &(source_wires ++ [_]ConnectionSpec{.{
            .from = "rho",
            .to = "wing.airflow",
            .attachment = .airflow,
        }}),
    }, error.FrameMismatch);
    try expectFails(.{
        .components = &components_ok,
        .externals = &air_externals,
        .connections = &(source_wires ++ [_]ConnectionSpec{.{
            .from = "flow.airflow",
            .to = "wing.airflow",
            .attachment = .airflow,
            .gain = 2.0,
        }}),
    }, error.InvalidGain);
}

const thruster_externals = [_]spec_mod.ExternalSpec{
    .{ .name = "throttle", .dim = base.dim.dimensionless },
    .{
        .name = "velocity_body",
        .dim = base.dim.speed,
        .shape = .vec3,
        .quantity = .velocity,
        .frame = .body,
    },
    .{
        .name = "rate_body",
        .dim = base.dim.angular_rate,
        .shape = .vec3,
        .quantity = .angular_rate,
        .frame = .body,
    },
    .{ .name = "rho", .dim = base.dim.density },
    .{ .name = "a", .dim = base.dim.speed },
};

const thruster_wires = [_]spec_mod.ConnectionSpec{
    .{ .from = "velocity_body", .to = "flow.velocity_body" },
    .{ .from = "rate_body", .to = "flow.rate_body" },
    .{ .from = "rho", .to = "flow.density" },
    .{ .from = "a", .to = "flow.speed_of_sound" },
    .{ .from = "throttle", .to = "motor.throttle" },
    .{ .from = "flow.airflow", .to = "motor.airflow", .attachment = .airflow },
    .{ .from = "motor.wrench", .to = "body.mount", .attachment = .rigid },
};

fn thrusterComponent() components.Component {
    return .{ .thruster = .{ .linear_decay = .{
        .static_thrust_n = 40.0,
        .max_speed_ms = 60.0,
        .max_crossflow_ms = 10.0,
    } } };
}

test "a thruster wrench at a lateral offset produces a yaw moment" {
    const spec: Spec = .{
        .components = &.{
            .{ .name = "body", .component = body_6dof },
            .{ .name = "flow", .component = airflow_source },
            .{
                .name = "motor",
                .component = thrusterComponent(),
                .placement = .{ .position_m = .{ .y = 1.0 } },
            },
        },
        .externals = &thruster_externals,
        .connections = &thruster_wires,
    };
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var ws_storage: [test_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    const ws = plan_mod.Workspace.into(plan, &ws_storage);
    _ = plan.evaluate(plan.initial_state, &.{
        1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.225, 340.0,
    }, ws);

    const local = wrenchAt(ws, plan.signalSlots("motor.wrench").?);
    try expectVec(.{ .x = 40.0 }, local.force);
    try expectVec(.{}, local.moment);
    const mounted = try mountedWrench(plan, ws);
    // r x F = (+y) x (+x * T) = -z * T: a yaw moment to the left.
    try expectVec(.{ .x = 40.0 }, mounted.force);
    try expectVec(.{ .z = -40.0 }, mounted.moment);
}

test "a rotated thruster sends its force along the aimed body axis" {
    const spec: Spec = .{
        .components = &.{
            .{ .name = "body", .component = body_6dof },
            .{ .name = "flow", .component = airflow_source },
            .{
                .name = "motor",
                .component = thrusterComponent(),
                .placement = .{ .attitude_rad = .{ .z = std.math.pi / 2.0 } },
            },
        },
        .externals = &thruster_externals,
        .connections = &thruster_wires,
    };
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var ws_storage: [test_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    const ws = plan_mod.Workspace.into(plan, &ws_storage);
    // Local +x is body +y, so a 30 m/s body velocity along +y is pure axial flow.
    _ = plan.evaluate(plan.initial_state, &.{
        1.0, 0.0, 30.0, 0.0, 0.0, 0.0, 0.0, 1.225, 340.0,
    }, ws);

    const mounted = try mountedWrench(plan, ws);
    try expectVec(.{ .y = 20.0 }, mounted.force);
    try expectVec(.{}, mounted.moment);
}

test "a supplied airflow spec fits exactly in bytesNeeded" {
    const place: spec_mod.Placement = .{ .position_m = .{ .x = 0.4 } };
    const initial = components.body.initialState(.{ .velocity_body = .{ .x = 10.0 } });
    const spec: Spec = .{
        .components = &.{
            .{
                .name = "body",
                .component = body_6dof,
                .initial_state = &initial,
            },
            .{ .name = "flow", .component = airflow_source },
            .{ .name = "wing", .component = wing_linear, .placement = place },
        },
        .externals = &air_externals,
        .connections = &(bodyAirflowWires() ++ [_]ConnectionSpec{
            .{ .from = "flow.airflow", .to = "wing.airflow", .attachment = .airflow },
            .{ .from = "wing.wrench", .to = "body.mount", .attachment = .rigid },
        }),
    };
    const needed = bytesNeeded(&spec);
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    _ = try compileInto(storage[0..needed], &spec, &diag);
    try std.testing.expectError(
        error.BufferTooSmall,
        compileInto(storage[0 .. needed - 1], &spec, &diag),
    );
}

// ---------------------------------------------------------------------------------------
// Explicit multibody specs
// ---------------------------------------------------------------------------------------

const MbInertia = multibody.inertia.SpatialInertia;
const MbDynamicsFrameWrench = multibody.dynamics.FrameWrench;
const MbFrame = spec_mod.MultibodyFrameSpec;
const MbJoint = spec_mod.MultibodyJointSpec;
const MbWrench = spec_mod.MultibodyWrenchSpec;

const mb_chassis_inertia = MbInertia.fromRigidBody(2.0, .{}, .{
    .{ 2.0, 0.0, 0.0 },
    .{ 0.0, 2.0, 0.0 },
    .{ 0.0, 0.0, 2.0 },
});
const mb_payload_inertia = MbInertia.fromPointMass(1.0, .{});
const mb_motor_inertia = MbInertia.fromPointMass(1.0, .{ .y = 1.0 });

const mb_root_q = [_]f64{ 1.0, 2.0, 3.0, 2.0, 0.0, 0.0, 0.0 };
const mb_zero_u = [_]f64{ 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
const mb_motor_q = [_]f64{0.5};
const mb_motor_u = [_]f64{0.2};

const mb_frames = [_]MbFrame{
    .{ .name = "world" },
    .{ .name = "chassis", .inertia = mb_chassis_inertia },
    .{ .name = "payload", .inertia = mb_payload_inertia },
    .{ .name = "motor", .inertia = mb_motor_inertia },
};

const mb_joints = [_]MbJoint{
    .{
        .name = "root",
        .kind = .free,
        .mode = .free,
        .parent = "world",
        .child = "chassis",
        .initial_q = &mb_root_q,
        .initial_u = &mb_zero_u,
    },
    .{
        .name = "weld",
        .kind = .fixed,
        .mode = .fixed,
        .parent = "chassis",
        .child = "payload",
        .parent_from_child = .{ .translation = .{ .y = 0.5 } },
    },
    .{
        .name = "tilt",
        .kind = .revolute,
        .mode = .torque_driven,
        .parent = "chassis",
        .child = "motor",
        .axis_child = .{ .z = 1.0 },
        .initial_q = &mb_motor_q,
        .initial_u = &mb_motor_u,
        .command_from = "tau",
    },
};

const mb_externals = [_]ExternalSpec{
    .{ .name = "tau", .dim = base.dim.moment },
    .{
        .name = "w",
        .dim = .{},
        .shape = .wrench,
        .quantity = .wrench,
        .frame = .body,
    },
};

const test_mb_frame_wrenches = [_]MbWrench{
    .{ .frame = "motor", .from = "w" },
};

fn multibodySpec() Spec {
    return .{
        .components = &.{},
        .externals = &mb_externals,
        .multibody = .{
            .frames = &mb_frames,
            .joints = &mb_joints,
            .frame_wrenches = &test_mb_frame_wrenches,
        },
    };
}

test "a multibody spec compiles into plan states and topology" {
    const spec = multibodySpec();
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    const mb = plan.multibody.?;

    try std.testing.expectEqual(@as(usize, 0), plan.nodes.len);
    try std.testing.expectEqual(@as(u16, 15), plan.n_states);
    try std.testing.expectEqual(@as(u16, 0), mb.q_offset);
    try std.testing.expectEqual(@as(u16, 8), mb.u_offset);
    try std.testing.expectEqual(@as(u16, 8), mb.topology.n_q);
    try std.testing.expectEqual(@as(u16, 7), mb.topology.n_u);
    try std.testing.expectEqual(@as(u16, 2), mb.topology.n_joints);
    try std.testing.expectEqual(@as(u16, 3), mb.topology.n_bodies);

    try std.testing.expectEqual(@as(usize, 1), plan.attitude_states.len);
    try std.testing.expectEqual(@as(u16, 3), plan.attitude_states[0]);
    try std.testing.expectEqual(@as(f64, 1.0), plan.initial_state[3]);
    try std.testing.expectEqual(@as(f64, 0.0), plan.initial_state[4]);
    try std.testing.expectEqual(@as(f64, 0.5), plan.initial_state[7]);
    try std.testing.expectEqual(@as(f64, 0.2), plan.initial_state[14]);

    try std.testing.expect(mb.tau_sources[6].present);
    try std.testing.expectEqual(@as(u16, 0), mb.tau_sources[6].signal.index);
    try std.testing.expect(mb.tau_sources[6].signal.node == null);
    try std.testing.expect(!mb.tau_sources[0].present);
    try std.testing.expectEqual(@as(usize, 1), mb.frame_wrenches.len);
    try std.testing.expectEqual(@as(u16, 3), mb.frame_wrenches[0].frame);
    try std.testing.expectEqual(@as(u16, 1), mb.frame_wrenches[0].signal.index);
}

test "a multibody plan fits exactly in bytesNeeded" {
    const spec = multibodySpec();
    const needed = bytesNeeded(&spec);
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    _ = try compileInto(storage[0..needed], &spec, &diag);
    try std.testing.expectError(
        error.BufferTooSmall,
        compileInto(storage[0 .. needed - 1], &spec, &diag),
    );
}

test "legacy specs have no compiled multibody tree" {
    const spec: Spec = .{ .components = &.{
        .{ .name = "body", .component = body_6dof },
    } };
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    try std.testing.expect(plan.multibody == null);
}

test "invalid multibody topology is reported" {
    var bad_frames = mb_frames;
    bad_frames[0].inertia = mb_chassis_inertia;
    var spec = multibodySpec();
    spec.multibody.?.frames = &bad_frames;

    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    try std.testing.expectError(
        error.InvalidMultibody,
        compileForTest(&spec, &storage, &diag),
    );
    try std.testing.expect(std.mem.indexOf(u8, diag.message(), "world_has_inertia") != null);
}

test "bad multibody initial state is reported" {
    var bad_joints = mb_joints;
    bad_joints[0].initial_q = mb_root_q[0..6];
    var spec = multibodySpec();
    spec.multibody.?.joints = &bad_joints;

    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    try std.testing.expectError(
        error.BadMultibodyInitialState,
        compileForTest(&spec, &storage, &diag),
    );
}

test "a frame wrench on an unknown frame is reported" {
    const bad_wrenches = [_]MbWrench{
        .{ .frame = "missing", .from = "w" },
    };
    var spec = multibodySpec();
    spec.multibody.?.frame_wrenches = &bad_wrenches;

    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    try std.testing.expectError(
        error.InvalidMultibody,
        compileForTest(&spec, &storage, &diag),
    );
}

test "multibody gravity config is compiled" {
    var spec = multibodySpec();
    spec.multibody.?.gravity_world = .{ .z = base.units.g0 };

    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    try expectVec(.{ .z = base.units.g0 }, plan.multibody.?.gravity_world);
}

test "non-finite multibody gravity is rejected" {
    var spec = multibodySpec();
    spec.multibody.?.gravity_world = .{ .z = std.math.nan(f64) };

    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    try std.testing.expectError(
        error.InvalidMultibody,
        compileForTest(&spec, &storage, &diag),
    );
}

test "multibody gravity accelerates a free body" {
    const frames = [_]MbFrame{
        .{ .name = "world" },
        .{
            .name = "body",
            .inertia = MbInertia.fromRigidBody(2.0, .{}, .{
                .{ 1.0, 0.0, 0.0 },
                .{ 0.0, 1.0, 0.0 },
                .{ 0.0, 0.0, 1.0 },
            }),
        },
    };
    const root_q = [_]f64{ 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0 };
    const root_u = [_]f64{ 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
    const joints = [_]MbJoint{.{
        .name = "root",
        .kind = .free,
        .mode = .free,
        .parent = "world",
        .child = "body",
        .initial_q = &root_q,
        .initial_u = &root_u,
    }};
    const spec = Spec{
        .components = &.{},
        .multibody = .{
            .frames = &frames,
            .joints = &joints,
            .gravity_world = .{ .z = base.units.g0 },
        },
    };

    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var ws_storage: [test_mb_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    const ws = plan_mod.Workspace.into(plan, &ws_storage);

    var x: [13]f64 = undefined;
    plan.copyInitialState(&x);
    var dx: [13]f64 = @splat(std.math.nan(f64));
    try std.testing.expectEqual(base.Validity.valid, plan.rhs(&x, &[_]f64{}, ws, &dx));

    const u_offset = plan.multibody.?.u_offset;
    try expectValueClose(base.units.g0, dx[u_offset + 2]);
    try expectValueClose(0.0, dx[u_offset + 0]);
    try expectValueClose(0.0, dx[u_offset + 1]);
    for (3..6) |i| try expectValueClose(0.0, dx[u_offset + i]);
}

test "multibody gravity uses COM-equivalent wrench for offset COM" {
    const mass = 2.0;
    const com = base.Vec3{ .x = 0.5 };
    const frames = [_]MbFrame{
        .{ .name = "world" },
        .{
            .name = "body",
            .inertia = MbInertia.fromRigidBody(mass, com, .{
                .{ 1.0, 0.0, 0.0 },
                .{ 0.0, 1.0, 0.0 },
                .{ 0.0, 0.0, 1.0 },
            }),
        },
    };
    const root_q = [_]f64{ 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0 };
    const root_u = [_]f64{ 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
    const joints = [_]MbJoint{.{
        .name = "root",
        .kind = .free,
        .mode = .free,
        .parent = "world",
        .child = "body",
        .initial_q = &root_q,
        .initial_u = &root_u,
    }};
    const gravity = base.Vec3{ .z = base.units.g0 };
    const spec = Spec{
        .components = &.{},
        .multibody = .{
            .frames = &frames,
            .joints = &joints,
            .gravity_world = gravity,
        },
    };

    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var ws_storage: [test_mb_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    const ws = plan_mod.Workspace.into(plan, &ws_storage);

    var x: [13]f64 = undefined;
    plan.copyInitialState(&x);
    var dx: [13]f64 = @splat(std.math.nan(f64));
    try std.testing.expectEqual(base.Validity.valid, plan.rhs(&x, &[_]f64{}, ws, &dx));

    const u_offset = plan.multibody.?.u_offset;
    try expectValueClose(base.units.g0, dx[u_offset + 2]);
    // Uniform gravity acts at COM. The equivalent body-origin wrench carries com x m*g, but a
    // free body still has no angular acceleration.
    const expected_moment = com.cross(gravity.scale(mass));
    const mb_ws = ws.multibody.?;
    try std.testing.expectEqual(@as(usize, 1), mb_ws.n_frame_wrenches);
    const wrench = mb_ws.frame_wrenches[0].wrench;
    try expectValueClose(expected_moment.x, wrench.moment.x);
    try expectValueClose(expected_moment.y, wrench.moment.y);
    try expectValueClose(expected_moment.z, wrench.moment.z);
    for (3..6) |i| try expectValueClose(0.0, dx[u_offset + i]);
}

test "multibody gravity rotates with body attitude" {
    const frames = [_]MbFrame{
        .{ .name = "world" },
        .{
            .name = "body",
            .inertia = MbInertia.fromRigidBody(2.0, .{}, .{
                .{ 1.0, 0.0, 0.0 },
                .{ 0.0, 1.0, 0.0 },
                .{ 0.0, 0.0, 1.0 },
            }),
        },
    };
    const yaw_90 = std.math.pi / 2.0;
    const q = base.Quat.fromEuler(0.0, 0.0, yaw_90);
    const root_q = [_]f64{ 0.0, 0.0, 0.0, q.w, q.x, q.y, q.z };
    const root_u = [_]f64{ 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
    const joints = [_]MbJoint{.{
        .name = "root",
        .kind = .free,
        .mode = .free,
        .parent = "world",
        .child = "body",
        .initial_q = &root_q,
        .initial_u = &root_u,
    }};
    const spec = Spec{
        .components = &.{},
        .multibody = .{
            .frames = &frames,
            .joints = &joints,
            .gravity_world = .{ .z = base.units.g0 },
        },
    };

    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var ws_storage: [test_mb_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    const ws = plan_mod.Workspace.into(plan, &ws_storage);

    var x: [13]f64 = undefined;
    plan.copyInitialState(&x);
    var dx: [13]f64 = @splat(std.math.nan(f64));
    try std.testing.expectEqual(base.Validity.valid, plan.rhs(&x, &[_]f64{}, ws, &dx));

    const u_offset = plan.multibody.?.u_offset;
    // Gravity is world +z; rotating body yaw does not change body z axis.
    try expectValueClose(base.units.g0, dx[u_offset + 2]);
    try expectValueClose(0.0, dx[u_offset + 0]);
    try expectValueClose(0.0, dx[u_offset + 1]);
}

test "multibody gravity capacity is checked" {
    var frame_wrenches: [mb_topology.limits.max_bodies]MbWrench = undefined;
    const body_frame = [_]MbFrame{
        .{ .name = "world" },
        .{
            .name = "b",
            .inertia = MbInertia.fromRigidBody(1.0, .{}, .{
                .{ 1.0, 0.0, 0.0 },
                .{ 0.0, 1.0, 0.0 },
                .{ 0.0, 0.0, 1.0 },
            }),
        },
    };
    const q = [_]f64{ 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0 };
    const u = [_]f64{ 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
    const joint = [_]MbJoint{.{
        .name = "r",
        .kind = .free,
        .mode = .free,
        .parent = "world",
        .child = "b",
        .initial_q = &q,
        .initial_u = &u,
    }};
    // max_bodies explicit wrenches + 1 implicit gravity body = limit+1.
    var externals: [mb_topology.limits.max_bodies]ExternalSpec = undefined;
    for (0..externals.len) |i| {
        externals[i] = .{
            .name = "w",
            .dim = base.dim.force,
            .shape = .wrench,
            .quantity = .wrench,
            .frame = .body,
        };
        frame_wrenches[i] = .{ .frame = "b", .from = "w" };
    }
    // Give each external a unique name.
    var names: [mb_topology.limits.max_bodies][4]u8 = undefined;
    for (0..externals.len) |i| {
        names[i] = .{ 'w', @intCast('0' + (i / 10) % 10), @intCast('0' + i % 10), 0 };
        externals[i].name = names[i][0..3];
        frame_wrenches[i].from = names[i][0..3];
    }
    const spec = Spec{
        .components = &.{},
        .externals = externals[0..],
        .multibody = .{
            .frames = &body_frame,
            .joints = &joint,
            .frame_wrenches = frame_wrenches[0..],
            .gravity_world = .{ .z = base.units.g0 },
        },
    };

    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    try std.testing.expectError(error.InvalidMultibody, compileForTest(&spec, &storage, &diag));
    try std.testing.expect(std.mem.indexOf(u8, diag.message(), "gravity wrenches exceed") != null);
}

const mb_reference_tolerance = 1.0e-9;

const MbReferenceDerivatives = struct {
    q_dot: [multibody.topology.limits.max_q]f64 = @splat(0.0),
    u_dot: [multibody.topology.limits.max_u]f64 = @splat(0.0),
};

fn referenceMultibodyRhs(
    plan: *const Plan,
    x: []const f64,
    externals: []const f64,
) MbReferenceDerivatives {
    const mb = plan.multibody.?;
    const topology = &mb.topology;
    const q = x[mb.q_offset..][0..topology.n_q];
    const u = x[mb.u_offset..][0..topology.n_u];

    var kinematics: multibody.kinematics.Kinematics = undefined;
    multibody.kinematics.evaluate(topology, q, u, &kinematics);

    var tau: [multibody.topology.limits.max_u]f64 = @splat(0.0);
    var prescribed: [multibody.topology.limits.max_u]f64 = @splat(0.0);
    for (0..topology.n_u) |i| {
        const source = mb.tau_sources[i];
        if (source.present) {
            tau[i] = externals[source.signal.index + source.index];
        }
        const accel_source = mb.prescribed_sources[i];
        if (accel_source.present) {
            prescribed[i] = externals[accel_source.signal.index + accel_source.index];
        }
    }

    var frame_wrenches: [multibody.topology.limits.max_bodies]MbDynamicsFrameWrench = undefined;
    for (mb.frame_wrenches, 0..) |source, i| {
        const offset: usize = source.signal.index;
        const local: base.Wrench = .{
            .force = .{
                .x = externals[offset],
                .y = externals[offset + 1],
                .z = externals[offset + 2],
            },
            .moment = .{
                .x = externals[offset + 3],
                .y = externals[offset + 4],
                .z = externals[offset + 5],
            },
        };
        const transformed = source.transform.outputs(.{}, .{ .wrench = local }, .{});
        frame_wrenches[i] = .{
            .frame = source.frame,
            .wrench = multibody.spatial.Wrench6.fromBase(transformed.value.wrench),
        };
    }

    var result: MbReferenceDerivatives = .{};
    var reactions: [multibody.topology.limits.max_u]f64 = @splat(0.0);
    _ = multibody.forward_dynamics.forwardDynamics(
        topology,
        &kinematics,
        &tau,
        &prescribed,
        frame_wrenches[0..mb.frame_wrenches.len],
        &result.u_dot,
        &reactions,
    );
    multibody.kinematics.derivativeQ(topology, q, u, &result.q_dot);
    return result;
}

fn expectMbSlicesClose(expected: []const f64, actual: []const f64) !void {
    try std.testing.expectEqual(expected.len, actual.len);
    for (expected, actual) |e, a| {
        try std.testing.expectApproxEqAbs(e, a, mb_reference_tolerance);
    }
}

test "plan rhs matches direct multibody forward dynamics" {
    const spec = multibodySpec();
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var ws_storage: [test_mb_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    const ws = plan_mod.Workspace.into(plan, &ws_storage);

    var x: [15]f64 = undefined;
    plan.copyInitialState(&x);
    var externals: [7]f64 = @splat(0.0);
    externals[0] = 2.0;
    externals[1] = 3.0;
    externals[4] = 5.0;
    var dx: [15]f64 = @splat(std.math.nan(f64));

    const validity = plan.rhs(&x, &externals, ws, &dx);
    try std.testing.expectEqual(base.Validity.valid, validity);

    const reference = referenceMultibodyRhs(plan, &x, &externals);
    const mb = plan.multibody.?;
    try expectMbSlicesClose(reference.q_dot[0..mb.topology.n_q], dx[0..mb.topology.n_q]);
    try expectMbSlicesClose(reference.u_dot[0..mb.topology.n_u], dx[mb.u_offset..]);
    try std.testing.expectApproxEqAbs(
        @as(f64, 0.2),
        dx[mb.q_offset + 7],
        mb_reference_tolerance,
    );
}

test "invalid multibody inputs yield finite zero derivatives" {
    const spec = multibodySpec();
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var ws_storage: [test_mb_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    const ws = plan_mod.Workspace.into(plan, &ws_storage);

    var x: [15]f64 = undefined;
    plan.copyInitialState(&x);
    var externals: [7]f64 = @splat(0.0);
    externals[0] = std.math.nan(f64);
    var dx: [15]f64 = @splat(std.math.nan(f64));

    const validity = plan.rhs(&x, &externals, ws, &dx);
    try std.testing.expectEqual(base.Validity.invalid, validity);
    try std.testing.expect(!ws.multibody.?.state_valid);
    for (dx) |value| {
        try std.testing.expect(std.math.isFinite(value));
        try std.testing.expectEqual(@as(f64, 0.0), value);
    }

    externals[0] = 0.0;
    x[3] = std.math.nan(f64);
    const state_validity = plan.rhs(&x, &externals, ws, &dx);
    try std.testing.expectEqual(base.Validity.invalid, state_validity);
    for (dx) |value| {
        try std.testing.expect(std.math.isFinite(value));
        try std.testing.expectEqual(@as(f64, 0.0), value);
    }
}

test "legacy plan rhs leaves multibody scratch unused" {
    const spec: Spec = .{ .components = &.{
        .{ .name = "body", .component = body_6dof },
    } };
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var ws_storage: [test_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    const ws = plan_mod.Workspace.into(plan, &ws_storage);
    try std.testing.expect(ws.multibody == null);

    var x: [13]f64 = undefined;
    plan.copyInitialState(&x);
    const externals: [0]f64 = .{};
    var dx: [13]f64 = undefined;
    try std.testing.expectEqual(
        base.Validity.valid,
        plan.rhs(&x, &externals, ws, &dx),
    );
}

const mb_prescribed_frames = [_]MbFrame{
    .{ .name = "world" },
    .{ .name = "link", .inertia = MbInertia.fromPointMass(1.0, .{ .y = 1.0 }) },
};
const mb_prescribed_q = [_]f64{0.0};
const mb_prescribed_u = [_]f64{0.0};
const mb_prescribed_joints = [_]MbJoint{.{
    .name = "drive",
    .kind = .revolute,
    .mode = .prescribed,
    .parent = "world",
    .child = "link",
    .axis_child = .{ .z = 1.0 },
    .initial_q = &mb_prescribed_q,
    .initial_u = &mb_prescribed_u,
    .prescribed_acceleration_from = "a",
}};
const mb_prescribed_externals = [_]ExternalSpec{.{
    .name = "a",
    .dim = base.dim.acceleration,
}};

test "a prescribed multibody acceleration reaches the plan rhs" {
    const spec: Spec = .{
        .components = &.{},
        .externals = &mb_prescribed_externals,
        .multibody = .{
            .frames = &mb_prescribed_frames,
            .joints = &mb_prescribed_joints,
        },
    };
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var ws_storage: [test_mb_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    const ws = plan_mod.Workspace.into(plan, &ws_storage);
    const mb = plan.multibody.?;
    try std.testing.expect(mb.prescribed_sources[0].present);
    try std.testing.expect(!mb.tau_sources[0].present);

    var x: [2]f64 = undefined;
    plan.copyInitialState(&x);
    const externals = [_]f64{3.0};
    var dx: [2]f64 = @splat(std.math.nan(f64));
    try std.testing.expectEqual(base.Validity.valid, plan.rhs(&x, &externals, ws, &dx));
    try std.testing.expectEqual(@as(f64, 0.0), dx[0]);
    try std.testing.expectApproxEqAbs(@as(f64, 3.0), dx[1], mb_reference_tolerance);
    try std.testing.expectApproxEqAbs(
        @as(f64, 3.0),
        ws.multibody.?.reactions[0],
        mb_reference_tolerance,
    );
}

const mb_source_frames = [_]MbFrame{
    .{ .name = "world" },
    .{
        .name = "link",
        .inertia = MbInertia.fromRigidBody(1.0, .{ .y = 1.0 }, .{
            .{ 1.0, 0.0, 0.0 },
            .{ 0.0, 1.0, 0.0 },
            .{ 0.0, 0.0, 1.0 },
        }),
    },
};
const mb_source_q = [_]f64{ 1.0, 0.0, 0.0, 0.0 };
const mb_source_u = [_]f64{ 0.0, 0.0, 0.0 };
const mb_source_joint = MbJoint{
    .name = "drive",
    .kind = .spherical,
    .mode = .torque_driven,
    .parent = "world",
    .child = "link",
    .initial_q = &mb_source_q,
    .initial_u = &mb_source_u,
    .command_from = "load.moment",
};
const mb_source_externals = [_]ExternalSpec{
    .{
        .name = "f",
        .dim = base.dim.force,
        .shape = .vec3,
        .quantity = .force,
        .frame = .body,
    },
    .{
        .name = "m",
        .dim = base.dim.moment,
        .shape = .vec3,
        .quantity = .moment,
        .frame = .body,
    },
};
const mb_source_connections = [_]ConnectionSpec{
    .{ .from = "f", .to = "load.force" },
    .{ .from = "m", .to = "load.moment" },
};

fn multibodySourceSpec(
    components_in: []const ComponentSpec,
    connections: []const ConnectionSpec,
    joints: []const MbJoint,
) Spec {
    return .{
        .components = components_in,
        .externals = &mb_source_externals,
        .connections = connections,
        .multibody = .{
            .frames = &mb_source_frames,
            .joints = joints,
            .frame_wrenches = &[_]MbWrench{.{ .frame = "link", .from = "load.wrench" }},
        },
    };
}

fn sourceComponents(placement: spec_mod.Placement) [2]ComponentSpec {
    return .{
        .{ .name = "body", .component = body_6dof },
        .{ .name = "load", .component = load_point, .placement = placement },
    };
}

fn expectValueClose(expected: f64, actual: f64) !void {
    try std.testing.expectApproxEqAbs(expected, actual, mb_reference_tolerance);
}

test "component outputs feed multibody commands and frame wrenches" {
    const components_in = sourceComponents(.{});
    const joints = [_]MbJoint{mb_source_joint};
    const spec = multibodySourceSpec(&components_in, &mb_source_connections, &joints);
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var ws_storage: [test_mb_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    const ws = plan_mod.Workspace.into(plan, &ws_storage);
    const mb = plan.multibody.?;
    const load_node = plan.nodeIndex("load").?;
    try std.testing.expectEqual(load_node, mb.tau_sources[0].signal.node.?);
    try std.testing.expectEqual(load_node, mb.frame_wrenches[0].signal.node.?);

    var x: [20]f64 = undefined;
    plan.copyInitialState(&x);
    const externals = [_]f64{ 1.0, 2.0, 3.0, 4.0, 5.0, 6.0 };
    var dx: [20]f64 = @splat(std.math.nan(f64));
    try std.testing.expectEqual(base.Validity.valid, plan.rhs(&x, &externals, ws, &dx));

    const mb_ws = ws.multibody.?;
    const force_expected = [_]f64{ 1.0, 2.0, 3.0 };
    const moment_expected = [_]f64{ 4.0, 5.0, 6.0 };
    const force_actual = [_]f64{
        mb_ws.frame_wrenches[0].wrench.force.x,
        mb_ws.frame_wrenches[0].wrench.force.y,
        mb_ws.frame_wrenches[0].wrench.force.z,
    };
    const moment_actual = [_]f64{
        mb_ws.frame_wrenches[0].wrench.moment.x,
        mb_ws.frame_wrenches[0].wrench.moment.y,
        mb_ws.frame_wrenches[0].wrench.moment.z,
    };
    for (0..3) |i| {
        try expectValueClose(moment_expected[i], mb_ws.tau_command[i]);
        try expectValueClose(force_expected[i], force_actual[i]);
        try expectValueClose(moment_expected[i], moment_actual[i]);
    }
}

test "a component wrench uses its placement in the declared frame" {
    const yaw = std.math.pi / 2.0;
    const components_in = sourceComponents(.{
        .position_m = .{ .x = 0.25 },
        .attitude_rad = .{ .z = yaw },
    });
    const joints = [_]MbJoint{mb_source_joint};
    const spec = multibodySourceSpec(&components_in, &mb_source_connections, &joints);
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    const transform = plan.multibody.?.frame_wrenches[0].transform;
    try expectVec(.{ .x = 0.25 }, transform.r);
    const direction = transform.pre.rotate(.{ .x = 1.0 });
    try expectVec(.{ .x = 0.0, .y = 1.0, .z = 0.0 }, direction);
}

test "an invalid component output invalidates multibody derivatives" {
    const components_in = sourceComponents(.{});
    const joints = [_]MbJoint{mb_source_joint};
    const spec = multibodySourceSpec(&components_in, &mb_source_connections, &joints);
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var ws_storage: [test_mb_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    const ws = plan_mod.Workspace.into(plan, &ws_storage);

    var x: [20]f64 = undefined;
    plan.copyInitialState(&x);
    const externals = [_]f64{ std.math.nan(f64), 0.0, 0.0, 0.0, 0.0, 0.0 };
    var dx: [20]f64 = @splat(std.math.nan(f64));
    const validity = plan.rhs(&x, &externals, ws, &dx);
    try std.testing.expectEqual(base.Validity.invalid, validity);
    try std.testing.expect(!ws.multibody.?.state_valid);
    const u_offset = plan.multibody.?.u_offset;
    for (dx[u_offset..]) |value| try std.testing.expectEqual(@as(f64, 0.0), value);
}

test "unknown multibody source paths are reported" {
    const components_in = sourceComponents(.{});
    var joint = mb_source_joint;
    joint.command_from = "missing.output";
    const joints = [_]MbJoint{joint};
    const spec = multibodySourceSpec(&components_in, &mb_source_connections, &joints);
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    try std.testing.expectError(
        error.UnknownComponent,
        compileForTest(&spec, &storage, &diag),
    );
}

test "wrong multibody source shapes are reported" {
    const components_in = sourceComponents(.{});
    var joint = mb_source_joint;
    joint.command_from = "load.wrench";
    const joints = [_]MbJoint{joint};
    const spec = multibodySourceSpec(&components_in, &mb_source_connections, &joints);
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    try std.testing.expectError(
        error.InvalidMultibody,
        compileForTest(&spec, &storage, &diag),
    );
}

test "a rigid attachment is rejected with a multibody spec" {
    const components_in = sourceComponents(.{});
    var connections: [3]ConnectionSpec = undefined;
    @memcpy(connections[0..2], &mb_source_connections);
    connections[2] = .{
        .from = "load.wrench",
        .to = "body.mount",
        .attachment = .rigid,
    };
    const joints = [_]MbJoint{mb_source_joint};
    const spec = multibodySourceSpec(&components_in, &connections, &joints);
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    try std.testing.expectError(
        error.InvalidMultibody,
        compileForTest(&spec, &storage, &diag),
    );
}
