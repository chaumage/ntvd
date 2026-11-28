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
    const multibody_plan = if (spec.multibody != null)
        carver.takeOne(plan_mod.MultibodyPlan)
    else
        null;
    const mb_frame_wrenches = carver.take(
        plan_mod.MultibodyFrameWrench,
        if (spec.multibody) |mb_spec| mb_spec.frame_wrenches.len else 0,
    );
    const mb_frame_sensors = carver.take(
        plan_mod.MultibodyFrameSensor,
        if (spec.multibody) |mb_spec| mb_spec.frame_sensors.len else 0,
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
        .multibody = multibody_plan,
        .n_externals = @intCast(layout.n_externals),
        .n_external_slots = @intCast(layout.n_external_slots),
        .n_nodes = @intCast(layout.n_nodes),
        .n_links = @intCast(layout.n_links),
        .n_states = @intCast(layout.n_states),
        .n_signals = @intCast(layout.n_signals),
    };

    try buildExternals(spec, plan, diag);
    try buildNodes(spec, plan, diag);
    try buildMultibody(spec, plan, mb_frame_wrenches, mb_frame_sensors, diag);
    const n = try buildResolved(spec, plan, resolved, diag);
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
    var n_outputs: usize = 0;
    for (spec.components) |cs| n_outputs += @as(usize, cs.component.signature().outputSlots());

    var n_states: usize = 0;
    var n_mb_frame_wrenches: usize = 0;
    var n_mb_frame_sensors: usize = 0;
    var n_mb_sensor_outputs: usize = 0;
    if (spec.multibody) |mb_spec| {
        const mb_counts = multibodyCounts(mb_spec);
        n_states = mb_counts.q + mb_counts.u;
        n_mb_frame_wrenches = mb_spec.frame_wrenches.len;
        n_mb_frame_sensors = mb_spec.frame_sensors.len;
        n_mb_sensor_outputs = mb_spec.frame_sensors.len * 13;
    }
    var n_external_slots: usize = 0;
    for (spec.externals) |ext| n_external_slots += @as(usize, externalType(ext).width());

    var n_generated: usize = 0;
    var n_links: usize = 0;
    var generated_outputs: usize = 0;
    for (spec.connections) |c| {
        const count = countOne(spec, c) orelse largestGeneratedCount();
        n_generated += count.nodes;
        n_links += count.links;
        generated_outputs += count.output_slots;
    }
    const n_nodes = spec.components.len + n_mb_frame_sensors + n_generated;
    const n_signals = n_external_slots + n_outputs + n_mb_sensor_outputs + generated_outputs;

    var sizer: Sizer = .{};
    sizer.add(Plan, 1);
    sizer.add(Name, spec.externals.len);
    sizer.add(contract.PortType, spec.externals.len);
    sizer.add(u16, spec.externals.len);
    sizer.add(Node, n_nodes);
    sizer.add(u16, n_nodes);
    sizer.add(Link, n_links);
    if (spec.multibody != null) sizer.add(plan_mod.MultibodyPlan, 1);
    sizer.add(plan_mod.MultibodyFrameWrench, n_mb_frame_wrenches);
    sizer.add(plan_mod.MultibodyFrameSensor, n_mb_frame_sensors);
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
        .bytes = sizer.bytes(),
    };
}

fn countOne(spec: *const Spec, c: spec_mod.ConnectionSpec) ?Count {
    var diag: Diagnostic = .{};
    const cl = classifyOne(spec, c, &diag) catch return null;
    if (cl.generated) |g| {
        return .{ .nodes = 1, .links = g.links(), .output_slots = g.outputSlots() };
    }
    return .{ .nodes = 0, .links = 1, .output_slots = 0 };
}

fn largestGeneratedCount() Count {
    return .{
        .nodes = 1,
        .links = 3,
        .output_slots = frame_transform.Model.signature.outputSlots(),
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
    diag: *Diagnostic,
) CompileError!void {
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
        const parent_frame: ?u16 = if (cs.frame) |frame_name| blk: {
            const mb_spec = spec.multibody orelse {
                diag.set("component '{s}' references frame '{s}' but spec has no multibody", .{
                    cs.name, frame_name,
                });
                return error.InvalidMultibody;
            };
            break :blk findMultibodyFrame(mb_spec, frame_name) orelse {
                diag.set("component '{s}' references unknown multibody frame '{s}'", .{
                    cs.name, frame_name,
                });
                return error.UnknownMultibodyFrame;
            };
        } else null;
        if (parent_frame == null and spec.multibody != null) {
            for (sig.inputs) |p| {
                const frame_bearing = p.ptype.frame == .local or
                    p.ptype.shape == .wrench or p.ptype.shape == .airflow;
                if (frame_bearing) {
                    diag.set(
                        "component '{s}' needs an explicit frame in multibody specs",
                        .{cs.name},
                    );
                    return error.InvalidMultibody;
                }
            }
            for (sig.outputs) |p| {
                const frame_bearing = p.ptype.frame == .local or
                    p.ptype.shape == .wrench or p.ptype.shape == .airflow;
                if (frame_bearing) {
                    diag.set(
                        "component '{s}' needs an explicit frame in multibody specs",
                        .{cs.name},
                    );
                    return error.InvalidMultibody;
                }
            }
        }
        const node = &plan.nodes[i];
        node.name = name;
        node.component = cs.component;
        node.placement = placement;
        node.parent_frame = parent_frame;
        node.n_in = @intCast(sig.inputSlots());
        node.n_out = @intCast(sig.outputSlots());
        node.out_offset = out_cursor;
        node.inputs = @splat(.{});
        out_cursor += @intCast(sig.outputSlots());
    }

    if (spec.multibody) |mb_spec| {
        for (mb_spec.frame_sensors, 0..) |fs, si| {
            const node_index = spec.components.len + si;
            const name = try makeName(fs.name, "frame sensor", diag);
            for (spec.components) |cs| {
                if (std.mem.eql(u8, cs.name, fs.name)) {
                    diag.set("frame sensor '{s}' conflicts with component name", .{fs.name});
                    return error.DuplicateName;
                }
            }
            for (mb_spec.frame_sensors[0..si]) |other| {
                if (std.mem.eql(u8, other.name, fs.name)) {
                    diag.set("frame sensor '{s}' is declared twice", .{fs.name});
                    return error.DuplicateName;
                }
            }
            _ = findMultibodyFrame(mb_spec, fs.frame) orelse {
                diag.set("frame sensor '{s}' references unknown frame '{s}'", .{
                    fs.name, fs.frame,
                });
                return error.UnknownMultibodyFrame;
            };
            const node = &plan.nodes[node_index];
            const component: spec_mod.Component = .{ .frame_sensor = .{ .frame = .{} } };
            const sig = component.signature();
            node.* = .{
                .name = name,
                .component = component,
                .placement = .{},
                .parent_frame = null,
                .n_in = @intCast(sig.inputSlots()),
                .n_out = @intCast(sig.outputSlots()),
                .out_offset = out_cursor,
                .inputs = @splat(.{}),
            };
            out_cursor += @intCast(sig.outputSlots());
        }
    }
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
    if (node >= spec.components.len) return .{ .mode = .mount };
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
    const target = findMultibodyFrame(spec.multibody.?, source.frame) orelse {
        diag.set("frame wrench names unknown frame '{s}'", .{source.frame});
        return error.InvalidMultibody;
    };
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
    if (endpoint.node) |node_index| {
        const cs = spec.components[node_index];
        const parent = cs.frame orelse {
            diag.set("component '{s}' wrench source needs an explicit frame", .{cs.name});
            return error.InvalidMultibody;
        };
        const parent_idx = findMultibodyFrame(spec.multibody.?, parent) orelse {
            diag.set("component '{s}' references unknown multibody frame '{s}'", .{
                cs.name, parent,
            });
            return error.UnknownMultibodyFrame;
        };
        if (parent_idx != target) {
            diag.set(
                "component wrench '{s}' in frame '{s}' cannot target different " ++
                    "multibody frame '{s}'; cross-frame wrench transport is unsupported",
                .{ source.from, parent, source.frame },
            );
            return error.InvalidMultibody;
        }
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

// (component initial state removed in U1: multibody q/u are the only states)

fn buildMultibody(
    spec: *const Spec,
    plan: *Plan,
    mb_frame_wrenches: []plan_mod.MultibodyFrameWrench,
    mb_frame_sensors: []plan_mod.MultibodyFrameSensor,
    diag: *Diagnostic,
) CompileError!void {
    const mb_spec = spec.multibody orelse {
        assert(mb_frame_wrenches.len == 0);
        assert(mb_frame_sensors.len == 0);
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
    var q_init: [mb_topology.limits.max_q]f64 = @splat(0.0);
    var u_init: [mb_topology.limits.max_u]f64 = @splat(0.0);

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
    var q_cursor: usize = 0;
    var u_cursor: usize = 0;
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
        const counts_j = mb_topology.dof(joint.kind);
        if (joint.initial_q.len != 0 and joint.initial_q.len != counts_j.q) {
            diag.set("multibody joint '{s}' needs {d} q initial values, got {d}", .{
                joint.name, counts_j.q, joint.initial_q.len,
            });
            return error.BadMultibodyInitialState;
        }
        if (joint.initial_u.len != 0 and joint.initial_u.len != counts_j.u) {
            diag.set("multibody joint '{s}' needs {d} u initial values, got {d}", .{
                joint.name, counts_j.u, joint.initial_u.len,
            });
            return error.BadMultibodyInitialState;
        }
        if (joint.initial_q.len > 0) @memcpy(q_init[q_cursor..][0..counts_j.q], joint.initial_q);
        if (joint.initial_u.len > 0) @memcpy(u_init[u_cursor..][0..counts_j.u], joint.initial_u);
        // normalize quaternion in q0 for spherical/free
        if (joint.kind == .spherical or joint.kind == .free) {
            const off: usize = if (joint.kind == .free) 3 else 0;
            const qn = base.Quat.normalized(.{
                .w = q_init[q_cursor + off],
                .x = q_init[q_cursor + off + 1],
                .y = q_init[q_cursor + off + 2],
                .z = q_init[q_cursor + off + 3],
            }) orelse {
                diag.set("multibody joint '{s}' has a zero initial attitude", .{joint.name});
                return error.BadMultibodyInitialState;
            };
            q_init[q_cursor + off] = qn.w;
            q_init[q_cursor + off + 1] = qn.x;
            q_init[q_cursor + off + 2] = qn.y;
            q_init[q_cursor + off + 3] = qn.z;
        }
        joints[i] = .{
            .name = joint.name,
            .kind = joint.kind,
            .mode = joint.mode,
            .parent = parent,
            .child = child,
            .parent_from_child = joint.parent_from_child,
            .axis_child = joint.axis_child,
        };
        q_cursor += counts_j.q;
        u_cursor += counts_j.u;
    }

    const input: mb_topology.Input = .{
        .frames = frames[0..mb_spec.frames.len],
        .joints = joints[0..mb_spec.joints.len],
    };
    if (mb_topology.validate(input)) |problem| {
        reportMultibodyProblem(mb_spec.frames, mb_spec.joints, problem, diag);
        return error.InvalidMultibody;
    }
    var topology = mb_topology.build(input);
    @memcpy(topology.q0[0..topology.n_q], q_init[0..topology.n_q]);
    @memcpy(topology.u0[0..topology.n_u], u_init[0..topology.n_u]);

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
        .q_offset = 0,
        .u_offset = @intCast(topology.n_q),
        .frame_wrenches = mb_frame_wrenches,
        .frame_sensors = mb_frame_sensors,
        .gravity_world = mb_spec.gravity_world,
    };
    for (mb_spec.frame_sensors, 0..) |fs, i| {
        mb_frame_sensors[i] = .{
            .node = @intCast(spec.components.len + i),
            .frame = findMultibodyFrame(mb_spec, fs.frame).?,
        };
    }
    for (topology.joints[0..topology.n_joints]) |joint| {
        const spec_index = findMultibodyJoint(mb_spec, joint.name.slice()).?;
        const source = mb_spec.joints[spec_index];
        if (joint.mode == .torque_driven) {
            const signal = try resolveMbCommand(spec, plan, source, source.command_from.?, diag);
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
            const from = source.prescribed_acceleration_from.?;
            const signal = try resolveMbSignal(spec, plan, from, expected, diag);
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
}

// component initial state removed in U1

// ---------------------------------------------------------------------------------------
// Frame resolution: the same classifier backs `measure` and `compileInto`.
// ---------------------------------------------------------------------------------------

const FrameRef = union(enum) {
    none,
    world,
    /// Component-local frame; resolved at compile to a multibody frame via component.frame.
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
};

/// A node the compiler inserts so authored models stay free of frame math.
const Generated = union(enum) {
    transform: Transform,

    fn outputSlots(self: Generated) usize {
        return switch (self) {
            .transform => frame_transform.Model.signature.outputSlots(),
        };
    }

    fn links(self: Generated) usize {
        return switch (self) {
            .transform => 2,
        };
    }
};

const Classified = struct {
    from: SpecEndpoint,
    to: SpecEndpoint,
    gain: f64,
    generated: ?Generated,
};

fn classifyOne(
    spec: *const Spec,
    c: spec_mod.ConnectionSpec,
    diag: *Diagnostic,
) CompileError!Classified {
    if (!std.math.isFinite(c.gain)) {
        diag.set("connection {s} -> {s} has a non-finite gain", .{ c.from, c.to });
        return error.InvalidGain;
    }
    // connections are signal-only in U2; rigid/airflow attachments removed.
    const from = try specSource(spec, c.from, diag);
    const to = try specTarget(spec, c.to, diag);
    try checkTypes(c, from, to, diag);
    const transform = try frameTransform(spec, from, to, diag);
    return .{
        .from = from,
        .to = to,
        .gain = c.gain,
        .generated = if (transform) |t| .{ .transform = t } else null,
    };
}

// rigid/airflow attachments removed in U1-U3 unification; connections are signal-only.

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
            diag.set(
                "cross-frame quat connections are not supported in stateless signal wiring",
                .{},
            );
            return error.FrameMismatch;
        },
        .wrench, .airflow, .vec3 => {},
    }
    if (from.ptype.shape == .vec3 and
        (from.ptype.quantity == .position or from.ptype.quantity == .acceleration))
    {
        diag.set("{s} transforms are not implemented yet", .{@tagName(from.ptype.quantity)});
        return error.FrameMismatch;
    }
    const mb_spec = spec.multibody orelse {
        if (from.ptype.quantity == .velocity and
            (localNode(from.frame) != null or localNode(to.frame) != null))
        {
            diag.set("velocity transforms involving a local frame need rate_shift", .{});
            return error.FrameMismatch;
        }
        if (isWorld(from.frame) or isWorld(to.frame)) {
            diag.set("world frame transforms require a multibody frame sensor in the spec", .{});
            return error.FrameMismatch;
        }
        var pre = base.Quat.identity;
        var post = base.Quat.identity;
        if (localNode(to.frame)) |n| pre = base.Quat.conjugate(try orientationOf(spec, n, diag));
        if (localNode(from.frame)) |n| post = try orientationOf(spec, n, diag);
        return .{ .apply = .{ .mode = .rotate, .pre = pre, .post = post } };
    };

    const from_mb = try localMbFrame(spec, mb_spec, from.frame, diag);
    const to_mb = try localMbFrame(spec, mb_spec, to.frame, diag);

    // Same multibody frame.
    if (from_mb != null and to_mb != null and from_mb.? == to_mb.?) {
        var pre = base.Quat.identity;
        var post = base.Quat.identity;
        const to_node = localNode(to.frame);
        const from_node = localNode(from.frame);
        if (to_node) |n| pre = base.Quat.conjugate(try orientationOf(spec, n, diag));
        if (from_node) |n| post = try orientationOf(spec, n, diag);
        const qi = base.Quat.identity;
        const same_orientation =
            pre.w == qi.w and pre.x == qi.x and pre.y == qi.y and pre.z == qi.z and
            post.w == qi.w and post.x == qi.x and post.y == qi.y and post.z == qi.z;

        if (from.ptype.quantity == .velocity and !same_orientation) {
            diag.set(
                "velocity transforms involving different local placements need rate_shift",
                .{},
            );
            return error.FrameMismatch;
        }

        return switch (from.ptype.shape) {
            .vec3 => if (same_orientation)
                null
            else
                .{ .apply = .{ .mode = .rotate, .pre = pre, .post = post } },
            .wrench => blk: {
                const tn = to_node orelse {
                    if (same_orientation) break :blk null;
                    diag.set("cross-frame wrench to non-local frame is unsupported", .{});
                    return error.FrameMismatch;
                };
                const fnn = from_node orelse {
                    if (same_orientation) break :blk null;
                    diag.set("cross-frame wrench from non-local frame is unsupported", .{});
                    return error.FrameMismatch;
                };
                const to_p = try placementOf(spec, tn, diag);
                const from_p = try placementOf(spec, fnn, diag);
                const q_to_from = to_p.orientation.conjugate().mul(from_p.orientation);
                const r = to_p.orientation.conjugate().rotate(from_p.position.sub(to_p.position));
                const r_zero = r.x == 0 and r.y == 0 and r.z == 0;
                if (same_orientation and r_zero) break :blk null;
                break :blk .{ .apply = .{ .mode = .mount, .pre = q_to_from, .r = r } };
            },
            .airflow => {
                const tn = to_node orelse {
                    if (same_orientation) return null;
                    diag.set("cross-frame airflow to non-local frame is unsupported", .{});
                    return error.FrameMismatch;
                };
                const fnn = from_node orelse {
                    if (same_orientation) return null;
                    diag.set("cross-frame airflow from non-local frame is unsupported", .{});
                    return error.FrameMismatch;
                };
                const to_p = try placementOf(spec, tn, diag);
                const from_p = try placementOf(spec, fnn, diag);
                const same_pos = to_p.position.x == from_p.position.x and
                    to_p.position.y == from_p.position.y and
                    to_p.position.z == from_p.position.z;
                if (same_orientation and same_pos) return null;
                diag.set(
                    "cross-frame airflow with different local placements/orientations " ++
                        "is unsupported; use flow_supply",
                    .{},
                );
                return error.FrameMismatch;
            },
            else => unreachable,
        };
    }

    if (from.ptype.quantity == .velocity and
        (localNode(from.frame) != null or localNode(to.frame) != null))
    {
        diag.set("velocity transforms involving a local frame need rate_shift", .{});
        return error.FrameMismatch;
    }

    // World <-> local on a multibody frame: dynamic quaternion from kinematics.
    if (from.ptype.shape == .vec3 and isWorld(from.frame) and to_mb != null) {
        const to_node = localNode(to.frame).?;
        const pre_q = if (to_node < spec.components.len)
            base.Quat.conjugate(try orientationOf(spec, to_node, diag))
        else
            base.Quat.identity;
        return .{ .apply = .{
            .mode = .rotate,
            .pre = pre_q,
            .post = .{},
            .dynamic = .conjugate,
            .frame = to_mb.?,
        } };
    }
    if (from.ptype.shape == .vec3 and from_mb != null and isWorld(to.frame)) {
        const from_node = localNode(from.frame).?;
        const post_q = if (from_node < spec.components.len)
            try orientationOf(spec, from_node, diag)
        else
            base.Quat.identity;
        return .{ .apply = .{
            .mode = .rotate,
            .pre = .{},
            .post = post_q,
            .dynamic = .direct,
            .frame = from_mb.?,
        } };
    }

    if (from.ptype.shape != .vec3) {
        diag.set("cross-frame {s} connections are not supported in stateless signal wiring", .{
            @tagName(from.ptype.shape),
        });
        return error.FrameMismatch;
    }

    diag.set(
        "cross-frame transforms across different multibody frames are unsupported",
        .{},
    );
    return error.FrameMismatch;
}

fn localMbFrame(
    spec: *const Spec,
    mb_spec: spec_mod.MultibodySpec,
    frame: FrameRef,
    diag: *Diagnostic,
) CompileError!?u16 {
    const node = localNode(frame) orelse return null;
    if (node < spec.components.len) {
        const name = spec.components[node].frame orelse return null;
        return findMultibodyFrame(mb_spec, name) orelse {
            diag.set("component '{s}' references unknown multibody frame '{s}'", .{
                spec.components[node].name, name,
            });
            return error.UnknownMultibodyFrame;
        };
    }
    const si = node - spec.components.len;
    if (si < mb_spec.frame_sensors.len) {
        return findMultibodyFrame(mb_spec, mb_spec.frame_sensors[si].frame);
    }
    return null;
}

fn sameFrame(a: FrameRef, b: FrameRef) bool {
    if (std.meta.activeTag(a) != std.meta.activeTag(b)) return false;
    return switch (a) {
        .none, .world => true,
        .local => |na| na == b.local,
    };
}

fn isNone(f: FrameRef) bool {
    return std.meta.activeTag(f) == .none;
}
fn isWorld(f: FrameRef) bool {
    return std.meta.activeTag(f) == .world;
}
fn isLocal(f: FrameRef) bool {
    return std.meta.activeTag(f) == .local;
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
    if (node >= spec.components.len) return .{};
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
    const sig = nodeSignature(spec, ni);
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
    const sig = nodeSignature(spec, ni);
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
    if (spec.multibody) |mb| {
        for (mb.frame_sensors, 0..) |fs, i| {
            if (std.mem.eql(u8, fs.name, name)) return @intCast(spec.components.len + i);
        }
    }
    return null;
}

fn nodeSignature(spec: *const Spec, ni: u16) contract.Signature {
    if (ni < spec.components.len) return spec.components[ni].component.signature().*;
    return components.frame_sensor.Model.signature;
}

fn specExternalIndex(spec: *const Spec, name: []const u8) ?u16 {
    for (spec.externals, 0..) |ext, i| {
        if (std.mem.eql(u8, ext.name, name)) return @intCast(i);
    }
    return null;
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
    resolved: []Resolved,
    diag: *Diagnostic,
) CompileError!u32 {
    const n_authored = authoredNodeCount(spec);
    var st: BuildState = .{
        .resolved = resolved,
        .node_cursor = @intCast(n_authored),
        .out_cursor = authoredOutputSlots(plan, n_authored),
    };
    for (spec.connections) |c| {
        const cl = try classifyOne(spec, c, diag);
        if (cl.generated) |g| {
            switch (g) {
                .transform => |t| try appendTransform(spec, plan, cl, t, &st, diag),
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

fn authoredNodeCount(spec: *const Spec) usize {
    const sensors = if (spec.multibody) |mb| mb.frame_sensors.len else 0;
    return spec.components.len + sensors;
}

fn appendTransform(
    _: *const Spec,
    plan: *Plan,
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
    st.generated += 1;
    st.node_cursor += 1;
    st.out_cursor += sig.outputSlots();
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

/// Kahn's algorithm. All component input dependencies constrain order; cycles are algebraic loops.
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

fn constrains(_: *const Plan, r: Resolved) bool {
    return r.from_node != null;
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
const mass1: spec_mod.Component = .{ .gain = .{ .linear = .{ .k = 1.0 } } };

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
        .components = &.{.{ .name = "g", .component = gain2 }},
        .externals = &.{.{ .name = "speed", .dim = base.dim.speed }},
        .connections = &.{.{ .from = "speed", .to = "g.x" }},
    };
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    try std.testing.expectError(
        error.DimensionMismatch,
        compileForTest(&spec, &storage, &diag),
    );
    try std.testing.expectEqualStrings(
        "speed [m*s^-1] cannot drive g.x [1]",
        diag.message(),
    );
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
    // 65 nodes with summing inputs: more than the old `max_components`, inputs may be unconnected.
    var comps: [65]ComponentSpec = undefined;
    var names: [65][8]u8 = undefined;
    const load1: spec_mod.Component = .{ .load = .{ .point = .{} } };
    for (&comps, 0..) |*c, i| {
        const name = std.fmt.bufPrint(&names[i], "m{d}", .{i}) catch unreachable;
        c.* = .{ .name = name, .component = load1 };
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

test "velocity transforms involving a local frame need rate_shift" {
    const empty: Spec = .{ .components = &.{} };
    const from: SpecEndpoint = .{
        .node = 0,
        .index = 0,
        .ptype = contract.vec3(base.dim.speed, .velocity, .local),
        .frame = .{ .local = 0 },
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
        frameTransform(&empty, from, to, &diag),
    );
    try std.testing.expect(std.mem.indexOf(u8, diag.message(), "rate_shift") != null);
}

test "acceleration transforms are refused" {
    const empty: Spec = .{ .components = &.{} };
    const from: SpecEndpoint = .{
        .node = 0,
        .index = 0,
        .ptype = contract.vec3(base.dim.acceleration, .acceleration, .local),
        .frame = .{ .local = 0 },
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
        frameTransform(&empty, from, to, &diag),
    );
    try std.testing.expect(std.mem.indexOf(u8, diag.message(), "acceleration") != null);
}

test "a scalar with a frame is refused" {
    try expectFails(.{
        .components = &.{},
        .externals = &.{.{ .name = "x", .dim = base.dim.force, .frame = .local }},
    }, error.FrameMismatch);
}

test "a non-finite placement is refused" {
    try expectFails(.{ .components = &.{.{
        .name = "a",
        .component = gain2,
        .placement = .{ .position_m = .{ .x = std.math.nan(f64) } },
    }} }, error.BadPlacement);
}

test "the generated-node prefix is reserved" {
    try expectFails(.{
        .components = &.{.{ .name = "__x_0", .component = gain2 }},
    }, error.InvalidName);
}

test "frame sensor exposes multibody frame kinematics as signals" {
    const mb_spec: spec_mod.MultibodySpec = .{
        .frames = &.{
            .{ .name = "world" },
            .{
                .name = "body",
                .inertia = .{
                    .mass_kg = 1.0,
                    .inertia_at_com = .{ .{ 1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, 1 } },
                    .com = .{},
                },
            },
        },
        .joints = &.{
            .{
                .name = "root",
                .kind = .free,
                .mode = .free,
                .parent = "world",
                .child = "body",
                .initial_q = &.{ 0, 0, 0, 1, 0, 0, 0 },
                .initial_u = &.{ 0, 0, 0, 0, 0, 0 },
            },
        },
        .frame_sensors = &.{
            .{ .name = "fs", .frame = "body" },
        },
    };
    const spec: Spec = .{ .components = &.{}, .multibody = mb_spec };
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    const slots = plan.signalSlots("fs.position_world").?;
    try std.testing.expectEqual(@as(u16, 3), slots.width);
    var ws_storage: [test_mb_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    const ws = plan_mod.Workspace.into(plan, &ws_storage);
    var x = [_]f64{ 1.0, 2.0, 3.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
    const v = plan.evaluate(&x, &.{}, ws);
    try std.testing.expectEqual(base.Validity.valid, v);
    try std.testing.expectApproxEqAbs(@as(f64, 1.0), ws.signals[slots.index + 0], 1e-12);
    try std.testing.expectApproxEqAbs(@as(f64, 2.0), ws.signals[slots.index + 1], 1e-12);
    try std.testing.expectApproxEqAbs(@as(f64, 3.0), ws.signals[slots.index + 2], 1e-12);
}

test "world to multibody local vector transform uses frame sensor kinematics" {
    const mb_spec: spec_mod.MultibodySpec = .{
        .frames = &.{
            .{ .name = "world" },
            .{
                .name = "body",
                .inertia = .{
                    .mass_kg = 1.0,
                    .inertia_at_com = .{ .{ 1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, 1 } },
                    .com = .{},
                },
            },
        },
        .joints = &.{
            .{
                .name = "root",
                .kind = .free,
                .mode = .free,
                .parent = "world",
                .child = "body",
                .initial_q = &.{ 0, 0, 0, 1, 0, 0, 0 },
                .initial_u = &.{ 0, 0, 0, 0, 0, 0 },
            },
        },
        .frame_sensors = &.{
            .{ .name = "fs", .frame = "body" },
        },
    };
    const spec: Spec = .{
        .components = &.{
            .{ .name = "g", .component = .{ .load = .{ .point = .{} } }, .frame = "body" },
        },
        .externals = &.{
            .{
                .name = "v_w",
                .shape = .vec3,
                .dim = base.dim.force,
                .quantity = .force,
                .frame = .world,
            },
        },
        .connections = &.{
            .{ .from = "v_w", .to = "g.force" },
        },
        .multibody = mb_spec,
    };
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    var ws_storage: [test_mb_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    const ws = plan_mod.Workspace.into(plan, &ws_storage);
    // yaw 90deg: R_world_from_body maps body x->world y; world (1,0,0) in body is (0,-1,0)
    const q = base.Quat.fromEuler(0, 0, std.math.pi / 2.0);
    var x = [_]f64{ 0, 0, 0, q.w, q.x, q.y, q.z, 0, 0, 0, 0, 0, 0 };
    const ext = [_]f64{ 1.0, 0.0, 0.0 };
    const v = plan.evaluate(&x, &ext, ws);
    try std.testing.expectEqual(base.Validity.valid, v);
    const out = plan.signalSlots("g.force").?;
    try std.testing.expectApproxEqAbs(@as(f64, 0.0), ws.signals[out.index + 0], 1e-9);
    try std.testing.expectApproxEqAbs(@as(f64, -1.0), ws.signals[out.index + 1], 1e-9);
    try std.testing.expectApproxEqAbs(@as(f64, 0.0), ws.signals[out.index + 2], 1e-9);
}

test "flow supply wired from frame sensor produces moving-frame local airflow" {
    const mb_spec: spec_mod.MultibodySpec = .{
        .frames = &.{
            .{ .name = "world" },
            .{
                .name = "body",
                .inertia = .{
                    .mass_kg = 1.0,
                    .inertia_at_com = .{ .{ 1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, 1 } },
                    .com = .{},
                },
            },
        },
        .joints = &.{
            .{
                .name = "root",
                .kind = .free,
                .mode = .free,
                .parent = "world",
                .child = "body",
                .initial_q = &.{ 0, 0, 0, 1, 0, 0, 0 },
                .initial_u = &.{ 0, 0, 0, 0, 0, 0 },
            },
        },
        .frame_sensors = &.{.{ .name = "fs", .frame = "body" }},
    };
    const spec: Spec = .{
        .components = &.{
            .{
                .name = "fsup",
                .component = .{ .flow_supply = .{ .apply = .{
                    .placement = .{ .position = .{ .x = 1.0 } },
                } } },
                .frame = "body",
            },
        },
        .externals = &.{
            .{ .name = "rho", .dim = base.dim.density },
            .{ .name = "a", .dim = base.dim.speed },
        },
        .connections = &.{
            .{ .from = "fs.linear_velocity", .to = "fsup.linear_velocity" },
            .{ .from = "fs.angular_rate", .to = "fsup.angular_rate" },
            .{ .from = "rho", .to = "fsup.density" },
            .{ .from = "a", .to = "fsup.speed_of_sound" },
        },
        .multibody = mb_spec,
    };
    var storage: [test_plan_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    var diag: Diagnostic = .{};
    const plan = try compileForTest(&spec, &storage, &diag);
    var ws_storage: [test_mb_ws_bytes]u8 align(plan_mod.storage_alignment) = undefined;
    const ws = plan_mod.Workspace.into(plan, &ws_storage);
    // body moving +x at 20 m/s, yaw rate 2 rad/s about z; offset x=1 => omega x r = +y
    var x = [_]f64{ 0, 0, 0, 1, 0, 0, 0, 20, 0, 0, 0, 0, 2 };
    const ext = [_]f64{ 1.2, 340.0 };
    const v = plan.evaluate(&x, &ext, ws);
    try std.testing.expectEqual(base.Validity.valid, v);
    const out = plan.signalSlots("fsup.airflow").?;
    // Airflow layout: origin.velocity(3), origin.density, origin.speed_of_sound, rate(3)
    try std.testing.expectApproxEqAbs(@as(f64, 20.0), ws.signals[out.index + 0], 1e-9);
    try std.testing.expectApproxEqAbs(@as(f64, 2.0), ws.signals[out.index + 1], 1e-9);
    try std.testing.expectApproxEqAbs(@as(f64, 1.2), ws.signals[out.index + 3], 1e-9);
    try std.testing.expectApproxEqAbs(@as(f64, 2.0), ws.signals[out.index + 7], 1e-9);
}

test "frame sensor duplicate/conflict and unknown frame are rejected" {
    const mb_spec: spec_mod.MultibodySpec = .{
        .frames = &.{ .{ .name = "world" }, .{ .name = "body" } },
        .joints = &.{.{
            .name = "root",
            .kind = .free,
            .mode = .free,
            .parent = "world",
            .child = "body",
            .initial_q = &.{ 0, 0, 0, 1, 0, 0, 0 },
            .initial_u = &.{ 0, 0, 0, 0, 0, 0 },
        }},
        .frame_sensors = &.{
            .{ .name = "fs", .frame = "body" },
            .{ .name = "fs", .frame = "body" },
        },
    };
    try expectFails(.{ .components = &.{}, .multibody = mb_spec }, error.DuplicateName);

    const mb_bad: spec_mod.MultibodySpec = .{
        .frames = &.{ .{ .name = "world" }, .{ .name = "body" } },
        .joints = &.{.{
            .name = "root",
            .kind = .free,
            .mode = .free,
            .parent = "world",
            .child = "body",
            .initial_q = &.{ 0, 0, 0, 1, 0, 0, 0 },
            .initial_u = &.{ 0, 0, 0, 0, 0, 0 },
        }},
        .frame_sensors = &.{.{ .name = "fs", .frame = "nope" }},
    };
    try expectFails(.{ .components = &.{}, .multibody = mb_bad }, error.UnknownMultibodyFrame);
}
