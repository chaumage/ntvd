//! The compiled model: immutable, fully resolved, evaluated as flat loops over indices.
//!
//! Produced by `compile`; never built by hand. All structural problems were rejected at
//! compile time, so evaluation has no error paths:
//!
//!   * every input port is wired as its signature demands,
//!   * every connection joins ports of compatible shape and quantity; a cross-frame vector
//!     passes through a generated `frame_transform` node,
//!   * the nodes are in an order where every feedthrough component comes after its sources.
//!
//! Evaluation is *total*: for any input, even NaN or infinity, it returns finite signals and
//! a `Validity`. A component never sees a non-finite value; if one would reach it, the
//! component is skipped, its outputs are zero and the result is flagged `invalid`. This is
//! what lets solvers and optimizers probe nonsense without crashing the process.
//!
//! Signals and states
//!   signals   one flat array: the externals first, then the outputs of each authored
//!             component in declaration order, then those of generated nodes
//!   states    one flat array: the states of each component in declaration order
//!
//! Dynamics are split in two phases so that an integrator or a nonlinear solver can use
//! either: `evaluate` (outputs, may include algebraic chains) then `derivatives`.
//! The time derivative of the whole model is `rhs`.
//!
//! Storage is caller-provided and exactly sized: `Plan` is a header of slices into the buffer
//! passed to `compileInto`, and `Workspace` is built the same way. See `storage.zig`.

const std = @import("std");
const assert = std.debug.assert;
const base = @import("base");
const components = @import("components");
const multibody = @import("multibody");
const path = @import("path.zig");
const storage_mod = @import("storage.zig");

const limits = base.limits;
const Name = base.Name;
const Dim = base.Dim;
const Validity = base.Validity;
const Component = components.Component;
const contract = components.contract;
const MbFrameTransform = components.frame_transform.Apply;
const MbFrameWrench = multibody.dynamics.FrameWrench;
const Sizer = storage_mod.Sizer;
const Carver = storage_mod.Carver;

pub const Link = struct {
    /// Index of the first slot in the signal array.
    source: u16,
    /// Factor applied to every slot of the source, typically 1 or -1.
    gain: f64,
};

/// The links driving one input port: `links[first .. first + count]`.
/// A wide port occupies `width` consecutive slots starting at `slot` in the node's input
/// buffer; every link carries that same width.
pub const InputWiring = struct {
    first: u16 = 0,
    count: u16 = 0,
    /// Offset of the port's first slot in the component input buffer.
    slot: u16 = 0,
    /// Number of consecutive slots the port occupies.
    width: u8 = 1,
};

pub const Node = struct {
    name: Name,
    component: Component,
    /// Placement of the component's local frame in its resolved parent frame. Generated nodes
    /// use identity; the transform itself is stored in the component value.
    placement: base.Placement,
    /// Resolved multibody frame index for local placement, if compiled against multibody.
    parent_frame: ?u16 = null,
    /// Total input slots of this node, the sum of the port widths.
    n_in: u8,
    /// Total output slots, the sum of the port widths.
    n_out: u8,
    /// Offset of this node's first output slot; the signal index is
    /// `n_external_slots + out_offset`.
    out_offset: u16,
    inputs: [limits.max_ports]InputWiring,
};

/// A flat signal that supplies multibody inputs. `node` is null for an external, otherwise it
/// identifies the owning component so a failed node invalidates the dynamics too.
pub const MultibodySignal = struct {
    index: u16,
    width: u8,
    node: ?u16,
};

/// One flat `u` DOF that reads its applied value from one slot of a signal.
pub const MultibodyScalarSource = struct {
    signal: MultibodySignal = .{ .index = 0, .width = 1, .node = null },
    index: u8 = 0,
    present: bool = false,
};

/// One wrench signal and the frame in which it is expressed.
pub const MultibodyFrameWrench = struct {
    frame: multibody.topology.FrameIndex,
    signal: MultibodySignal,
    transform: MbFrameTransform,
};

/// Generated frame sensor node: outputs filled from multibody kinematics.
pub const MultibodyFrameSensor = struct {
    node: u16,
    frame: multibody.topology.FrameIndex,
};

/// Compiled multibody tree, its flat state layout and its signal sources.
pub const MultibodyPlan = struct {
    topology: multibody.topology.Topology,
    q_offset: u16,
    u_offset: u16,
    frame_wrenches: []MultibodyFrameWrench,
    frame_sensors: []MultibodyFrameSensor,
    /// Uniform world-frame acceleration applied at each massive composite body's COM.
    gravity_world: base.Vec3 = .{},
    /// Actuator commands indexed by flat `u`. Free DOFs have `present = false`.
    tau_sources: [multibody.topology.limits.max_u]MultibodyScalarSource = @splat(.{}),
    /// Prescribed accelerations indexed by flat `u`.
    prescribed_sources: [multibody.topology.limits.max_u]MultibodyScalarSource = @splat(.{}),
};

/// Scratch for one multibody acceleration solve. All storage is caller-provided through
/// `Workspace`; evaluation never allocates.
pub const MultibodyWorkspace = struct {
    kinematics: multibody.kinematics.Kinematics = undefined,
    kinematics_valid: bool = false,
    tau_command: [multibody.topology.limits.max_u]f64 = @splat(0.0),
    prescribed: [multibody.topology.limits.max_u]f64 = @splat(0.0),
    u_dot: [multibody.topology.limits.max_u]f64 = @splat(0.0),
    reactions: [multibody.topology.limits.max_u]f64 = @splat(0.0),
    frame_wrenches: [multibody.topology.limits.max_bodies]MbFrameWrench = undefined,
    n_frame_wrenches: usize = 0,
    state_valid: bool = true,
    result: multibody.forward_dynamics.ForwardDynamicsResult = .{
        .singular = false,
        .pivot_ratio = 1.0,
    },
};

/// Only the first `n_*` entries of each array are meaningful. The arrays themselves are carved
/// from the caller's storage by `compileInto`.
pub const Plan = struct {
    external_names: []Name,
    external_ptypes: []contract.PortType,
    /// Offset of each external's first slot in the signal array.
    external_offsets: []u16,

    nodes: []Node,
    /// Node indices in evaluation order.
    order: []u16,
    links: []Link,

    /// Optional reduced-coordinate tree compiled from `Spec.multibody`.
    multibody: ?*MultibodyPlan = null,

    n_externals: u16,
    /// Total slots occupied by all externals; the first component output follows them.
    n_external_slots: u16,
    n_nodes: u16,
    n_links: u16,
    n_states: u16,
    n_signals: u16,

    /// Computes every signal. Returns the worst validity among the nodes; per node details
    /// are in `ws.validity`.
    pub fn evaluate(
        plan: *const Plan,
        x: []const f64,
        externals: []const f64,
        ws: *Workspace,
    ) Validity {
        assert(x.len == plan.n_states);
        assert(externals.len == plan.n_external_slots);
        assert(ws.signals.len == plan.n_signals);
        assert(ws.validity.len == plan.n_nodes);
        @memcpy(ws.signals[0..plan.n_external_slots], externals);

        var worst: Validity = evaluateMultibodyKinematics(plan, x, ws);
        for (plan.order[0..plan.n_nodes]) |index| {
            const node = &plan.nodes[index];
            if (node.component == .frame_sensor) {
                worst = worst.worst(ws.validity[index]);
                continue;
            }
            const v = plan.evaluateNode(node, ws);
            ws.validity[index] = v;
            worst = worst.worst(v);
        }
        return worst.worst(evaluateMultibodyDynamics(plan, x, ws));
    }

    /// Time derivative of multibody states. Requires `evaluate` to have filled `ws` for the
    /// same `x` and externals.
    pub fn derivatives(
        plan: *const Plan,
        x: []const f64,
        ws: *const Workspace,
        dx: []f64,
    ) Validity {
        assert(x.len == plan.n_states);
        assert(dx.len == plan.n_states);
        @memset(dx, 0.0);
        return plan.multibodyDerivatives(x, ws, dx);
    }

    /// `evaluate` followed by `derivatives`: dx/dt = f(x, externals).
    pub fn rhs(
        plan: *const Plan,
        x: []const f64,
        externals: []const f64,
        ws: *Workspace,
        dx: []f64,
    ) Validity {
        const outputs = plan.evaluate(x, externals, ws);
        return outputs.worst(plan.derivatives(x, ws, dx));
    }

    /// Copies the compiled initial multibody state into a caller-owned vector of exactly
    /// `n_states`.
    pub fn copyInitialState(plan: *const Plan, dest: []f64) void {
        assert(dest.len == plan.n_states);
        @memset(dest, 0.0);
        if (plan.multibody) |mb| {
            const topo = &mb.topology;
            @memcpy(dest[mb.q_offset..][0..topo.n_q], topo.q0[0..topo.n_q]);
            @memcpy(dest[mb.u_offset..][0..topo.n_u], topo.u0[0..topo.n_u]);
        }
    }

    fn evaluateNode(plan: *const Plan, node: *const Node, ws: *Workspace) Validity {
        const n_in: usize = node.n_in;
        var u: [limits.max_slots]f64 = @splat(0.0);
        plan.gather(node, ws, u[0..n_in]);

        if (node.component == .frame_transform) {
            const apply = node.component.frame_transform.apply;
            if (apply.dynamic != .none) {
                const out_slice =
                    ws.signals[plan.n_external_slots + node.out_offset ..][0..node.n_out];
                const mb_ws = ws.multibody orelse {
                    @memset(out_slice, 0.0);
                    return .invalid;
                };
                const frame = apply.frame orelse {
                    @memset(out_slice, 0.0);
                    return .invalid;
                };
                if (!mb_ws.kinematics_valid) {
                    @memset(out_slice, 0.0);
                    return .invalid;
                }
                const tf = multibody.kinematics.worldFromFrame(
                    &plan.multibody.?.topology,
                    &mb_ws.kinematics,
                    frame,
                );
                const q = base.Quat.fromRotation(tf.rotation);
                // frame_transform inputs: v(3), q(4), wrench(6)
                u[3] = q.w;
                u[4] = q.x;
                u[5] = q.y;
                u[6] = q.z;
            }
        }

        const out = ws.signals[plan.n_external_slots + node.out_offset ..][0..node.n_out];
        if (!allFinite(u[0..n_in])) {
            @memset(out, 0.0);
            return .invalid;
        }
        const v = node.component.outputs(u[0..n_in], out, .{});
        if (!allFinite(out)) {
            @memset(out, 0.0);
            return .invalid;
        }
        return v;
    }

    fn multibodyDerivatives(
        plan: *const Plan,
        x: []const f64,
        ws: *const Workspace,
        dx: []f64,
    ) Validity {
        const mb = plan.multibody orelse return .valid;
        const mb_ws = ws.multibody.?;
        const topology = &mb.topology;
        const q = x[mb.q_offset..][0..topology.n_q];
        const u = x[mb.u_offset..][0..topology.n_u];
        const q_dot = dx[mb.q_offset..][0..topology.n_q];
        const u_dot = dx[mb.u_offset..][0..topology.n_u];
        @memset(q_dot, 0.0);
        @memset(u_dot, 0.0);
        if (!mb_ws.state_valid) return .invalid;

        multibody.kinematics.derivativeQ(topology, q, u, q_dot);
        @memcpy(u_dot, mb_ws.u_dot[0..topology.n_u]);
        if (!allFinite(q_dot) or !allFinite(u_dot)) {
            @memset(q_dot, 0.0);
            @memset(u_dot, 0.0);
            return .invalid;
        }
        return .valid;
    }

    fn gather(plan: *const Plan, node: *const Node, ws: *const Workspace, u: []f64) void {
        assert(u.len == node.n_in);
        @memset(u, 0.0);
        const sig = node.component.signature();
        for (0..sig.inputs.len) |pi| {
            const wiring = node.inputs[pi];
            const width: usize = wiring.width;
            const dest: usize = wiring.slot;
            assert(dest + width <= u.len);
            for (plan.links[wiring.first..][0..wiring.count]) |link| {
                const source: usize = link.source;
                for (0..width) |k| {
                    u[dest + k] += link.gain * ws.signals[source + k];
                }
            }
        }
    }

    // -----------------------------------------------------------------------------------
    // Lookup by name, for analyses and reports. Not meant for inner loops.
    // -----------------------------------------------------------------------------------

    pub fn nodeIndex(plan: *const Plan, name: []const u8) ?u16 {
        for (plan.nodes, 0..) |*node, i| {
            if (node.name.eql(name)) return @intCast(i);
        }
        return null;
    }

    pub fn externalIndex(plan: *const Plan, name: []const u8) ?u16 {
        for (plan.external_names, 0..) |*n, i| {
            if (n.eql(name)) return @intCast(i);
        }
        return null;
    }

    /// Signal index of "external" or "component.output". For a wide output this is its first
    /// slot; use `signalSlots` when the width matters.
    pub fn signalIndex(plan: *const Plan, text: []const u8) ?u16 {
        const p = path.parse(text) catch return null;
        const port = p.port orelse return plan.externalOffsets(p.head);
        const ni = plan.nodeIndex(p.head) orelse return null;
        const node = &plan.nodes[ni];
        const sig = node.component.signature();
        const oi = sig.outputIndex(port) orelse return null;
        const slot = contract.slotsBefore(sig.outputs, oi);
        return plan.n_external_slots + node.out_offset + slot;
    }

    /// First signal index and slot width of "external" or "component.output".
    pub const SignalSlots = struct { index: u16, width: u8 };

    pub fn signalSlots(plan: *const Plan, text: []const u8) ?SignalSlots {
        const p = path.parse(text) catch return null;
        const port = p.port orelse {
            const i = plan.externalIndex(p.head) orelse return null;
            return .{ .index = plan.external_offsets[i], .width = plan.external_ptypes[i].width() };
        };
        const ni = plan.nodeIndex(p.head) orelse return null;
        const node = &plan.nodes[ni];
        const sig = node.component.signature();
        const oi = sig.outputIndex(port) orelse return null;
        const slot = contract.slotsBefore(sig.outputs, oi);
        return .{
            .index = plan.n_external_slots + node.out_offset + slot,
            .width = sig.outputs[oi].ptype.width(),
        };
    }

    fn externalOffsets(plan: *const Plan, name: []const u8) ?u16 {
        const i = plan.externalIndex(name) orelse return null;
        return plan.external_offsets[i];
    }

    /// Index of "joint.q"/"joint.u"/"joint.qdot"/"joint.udot" in the flat multibody state/
    /// derivative array.
    pub fn stateIndex(plan: *const Plan, text: []const u8) ?u16 {
        const mb = plan.multibody orelse return null;
        const p = path.parse(text) catch return null;
        const port = p.port orelse return null;
        const joint_index = findMultibodyJoint(&mb.topology, p.head) orelse return null;
        const joint = &mb.topology.joints[joint_index];
        if (std.mem.eql(u8, port, "q")) return mb.q_offset + joint.q_offset;
        if (std.mem.eql(u8, port, "u")) return mb.u_offset + joint.u_offset;
        if (std.mem.eql(u8, port, "qdot")) return mb.q_offset + joint.q_offset;
        if (std.mem.eql(u8, port, "udot")) return mb.u_offset + joint.u_offset;
        return null;
    }

    fn findMultibodyJoint(topo: *const multibody.topology.Topology, name: []const u8) ?usize {
        for (topo.joints[0..topo.n_joints], 0..) |*joint, i| {
            if (joint.name.eql(name)) return i;
        }
        return null;
    }
};

/// Scratch memory of one evaluation. Reusable across evaluations; owns the results. The
/// arrays are carved from caller-provided storage by `into`.
pub const Workspace = struct {
    signals: []f64,
    /// Validity of each node in the last `evaluate`, indexed by node.
    validity: []Validity,
    /// Scratch for the compiled multibody tree, when present.
    multibody: ?*MultibodyWorkspace = null,

    /// Bytes needed for a workspace, including its header.
    pub fn bytesNeeded(plan: *const Plan) usize {
        var sizer: Sizer = .{};
        sizer.add(Workspace, 1);
        addTo(plan, &sizer);
        return sizer.bytes();
    }

    /// Contributes the sizes of the arrays, for a workspace embedded in a larger struct.
    pub fn addTo(plan: *const Plan, sizer: *Sizer) void {
        sizer.add(f64, plan.n_signals);
        sizer.add(Validity, plan.n_nodes);
        if (plan.multibody != null) sizer.add(MultibodyWorkspace, 1);
    }

    /// Carves the arrays, initialized, and returns them as a value, for embedding.
    pub fn carve(plan: *const Plan, carver: *Carver) Workspace {
        var ws: Workspace = .{
            .signals = carver.take(f64, plan.n_signals),
            .validity = carver.take(Validity, plan.n_nodes),
        };
        if (plan.multibody) |mb_plan| {
            const mb_ws = carver.takeOne(MultibodyWorkspace);
            mb_ws.* = .{ .n_frame_wrenches = mb_plan.frame_wrenches.len };
            ws.multibody = mb_ws;
        }
        @memset(ws.signals, 0.0);
        @memset(ws.validity, .valid);
        return ws;
    }

    /// Builds a workspace in `storage`, which must be at least `bytesNeeded(plan)` long.
    pub fn into(plan: *const Plan, storage: storage_mod.Buffer) *Workspace {
        var carver = Carver.init(storage);
        const ws = carver.takeOne(Workspace);
        ws.* = carve(plan, &carver);
        assert(carver.cursor == bytesNeeded(plan));
        return ws;
    }
};

pub const storage_alignment = storage_mod.alignment;

comptime {
    if (@alignOf(Plan) > storage_alignment) @compileError("Plan alignment exceeds storage");
    if (@alignOf(Workspace) > storage_alignment) {
        @compileError("Workspace alignment exceeds storage");
    }
    if (@alignOf(Node) > storage_alignment) @compileError("Node alignment exceeds storage");
    if (@alignOf(Link) > storage_alignment) @compileError("Link alignment exceeds storage");
    if (@alignOf(Validity) > storage_alignment) @compileError("Validity alignment exceeds storage");
    if (@alignOf(MultibodyPlan) > storage_alignment) {
        @compileError("MultibodyPlan alignment exceeds storage");
    }
    if (@alignOf(MultibodyWorkspace) > storage_alignment) {
        @compileError("MultibodyWorkspace alignment exceeds storage");
    }
}

fn sourceSignalValid(ws: *const Workspace, node: ?u16) bool {
    const index = node orelse return true;
    return ws.validity[index].isValid();
}

fn readScalarSignal(ws: *const Workspace, source: MultibodyScalarSource, dest: *f64) bool {
    if (!source.present) {
        dest.* = 0.0;
        return true;
    }
    if (!sourceSignalValid(ws, source.signal.node)) return false;
    assert(source.index < source.signal.width);
    const index: usize = source.signal.index + source.index;
    const value = ws.signals[index];
    if (!std.math.isFinite(value)) return false;
    dest.* = value;
    return true;
}

fn readFrameWrench(
    ws: *const Workspace,
    source: MultibodyFrameWrench,
    dest: *MbFrameWrench,
) bool {
    if (!sourceSignalValid(ws, source.signal.node)) return false;
    assert(source.signal.width == 6);
    const offset: usize = source.signal.index;
    const local: base.Wrench = .{
        .force = .{
            .x = ws.signals[offset],
            .y = ws.signals[offset + 1],
            .z = ws.signals[offset + 2],
        },
        .moment = .{
            .x = ws.signals[offset + 3],
            .y = ws.signals[offset + 4],
            .z = ws.signals[offset + 5],
        },
    };
    if (!local.isFinite()) return false;
    const evaluated = source.transform.outputs(.{ .wrench = local }, .{});
    if (!evaluated.value.wrench.isFinite()) return false;
    dest.wrench = multibody.spatial.Wrench6.fromBase(evaluated.value.wrench);
    dest.frame = source.frame;
    return true;
}

fn invalidateMultibody(mb_ws: *MultibodyWorkspace, n_u: usize) void {
    mb_ws.kinematics_valid = false;
    mb_ws.state_valid = false;
    @memset(mb_ws.u_dot[0..n_u], 0.0);
    @memset(mb_ws.reactions[0..n_u], 0.0);
}

fn appendGravityWrenches(mb: *const MultibodyPlan, mb_ws: *MultibodyWorkspace) bool {
    const gravity = mb.gravity_world;
    if (gravity.x == 0.0 and gravity.y == 0.0 and gravity.z == 0.0) return true;
    if (!gravity.isFinite()) return false;

    const topology = &mb.topology;
    for (1..topology.n_bodies) |i| {
        const body = topology.bodies[i];
        const inertia = body.inertia orelse continue;
        if (inertia.mass_kg == 0.0) continue;
        if (mb_ws.n_frame_wrenches >= mb_ws.frame_wrenches.len) return false;

        const world_from_body = mb_ws.kinematics.world_from_body[i].rotation;
        const g_body = world_from_body.transpose().apply(gravity);
        const force = g_body.scale(inertia.mass_kg);
        const moment = inertia.com.cross(force);
        if (!force.isFinite() or !moment.isFinite()) return false;

        mb_ws.frame_wrenches[mb_ws.n_frame_wrenches] = .{
            .frame = body.frame,
            .wrench = multibody.spatial.Wrench6.fromBase(.{
                .force = force,
                .moment = moment,
            }),
        };
        mb_ws.n_frame_wrenches += 1;
    }
    return true;
}

fn writeFrameSensor(plan: *const Plan, ws: *Workspace, sensor: MultibodyFrameSensor) Validity {
    const mb_ws = ws.multibody.?;
    const node = &plan.nodes[sensor.node];
    const out = ws.signals[plan.n_external_slots + node.out_offset ..][0..node.n_out];
    assert(node.n_out == 13);
    if (!mb_ws.kinematics_valid) {
        @memset(out, 0.0);
        return .invalid;
    }
    const topo = &plan.multibody.?.topology;
    const tf = multibody.kinematics.worldFromFrame(topo, &mb_ws.kinematics, sensor.frame);
    const vel = multibody.kinematics.frameVelocity(topo, &mb_ws.kinematics, sensor.frame);
    const q = base.Quat.fromRotation(tf.rotation);
    out[0] = tf.translation.x;
    out[1] = tf.translation.y;
    out[2] = tf.translation.z;
    out[3] = q.w;
    out[4] = q.x;
    out[5] = q.y;
    out[6] = q.z;
    out[7] = vel.linear.x;
    out[8] = vel.linear.y;
    out[9] = vel.linear.z;
    out[10] = vel.angular.x;
    out[11] = vel.angular.y;
    out[12] = vel.angular.z;
    return if (allFinite(out)) .valid else blk: {
        @memset(out, 0.0);
        break :blk .invalid;
    };
}

fn evaluateMultibodyKinematics(plan: *const Plan, x: []const f64, ws: *Workspace) Validity {
    const mb = plan.multibody orelse return .valid;
    const mb_ws = ws.multibody.?;
    const topology = &mb.topology;
    mb_ws.kinematics_valid = false;
    mb_ws.state_valid = false;
    const q = x[mb.q_offset..][0..topology.n_q];
    const u = x[mb.u_offset..][0..topology.n_u];
    if (multibody.kinematics.validateState(topology, q, u) != null) {
        for (mb.frame_sensors) |sensor|
            ws.validity[sensor.node] = writeFrameSensor(plan, ws, sensor);
        invalidateMultibody(mb_ws, topology.n_u);
        return .invalid;
    }
    multibody.kinematics.evaluate(topology, q, u, &mb_ws.kinematics);
    mb_ws.kinematics_valid = true;
    var worst: Validity = .valid;
    for (mb.frame_sensors) |sensor| {
        const v = writeFrameSensor(plan, ws, sensor);
        ws.validity[sensor.node] = v;
        worst = worst.worst(v);
    }
    return worst;
}

fn evaluateMultibodyDynamics(plan: *const Plan, x: []const f64, ws: *Workspace) Validity {
    const mb = plan.multibody orelse return .valid;
    const mb_ws = ws.multibody.?;
    const topology = &mb.topology;

    @memset(mb_ws.tau_command[0..topology.n_u], 0.0);
    @memset(mb_ws.prescribed[0..topology.n_u], 0.0);
    mb_ws.result = .{ .singular = false, .pivot_ratio = 1.0 };
    for (ws.validity[0..plan.n_nodes]) |v| {
        if (v == .invalid) {
            invalidateMultibody(mb_ws, topology.n_u);
            return .invalid;
        }
    }
    if (!mb_ws.kinematics_valid) {
        invalidateMultibody(mb_ws, topology.n_u);
        return .invalid;
    }

    _ = x;
    for (0..topology.n_u) |i| {
        if (!readScalarSignal(ws, mb.tau_sources[i], &mb_ws.tau_command[i])) {
            invalidateMultibody(mb_ws, topology.n_u);
            return .invalid;
        }
        if (!readScalarSignal(ws, mb.prescribed_sources[i], &mb_ws.prescribed[i])) {
            invalidateMultibody(mb_ws, topology.n_u);
            return .invalid;
        }
    }
    mb_ws.n_frame_wrenches = mb.frame_wrenches.len;
    for (mb.frame_wrenches, 0..) |source, i| {
        if (!readFrameWrench(ws, source, &mb_ws.frame_wrenches[i])) {
            invalidateMultibody(mb_ws, topology.n_u);
            return .invalid;
        }
    }

    if (!appendGravityWrenches(mb, mb_ws)) {
        invalidateMultibody(mb_ws, topology.n_u);
        return .invalid;
    }
    const result = multibody.forward_dynamics.forwardDynamics(
        topology,
        &mb_ws.kinematics,
        &mb_ws.tau_command,
        &mb_ws.prescribed,
        mb_ws.frame_wrenches[0..mb_ws.n_frame_wrenches],
        &mb_ws.u_dot,
        &mb_ws.reactions,
    );
    mb_ws.result = result;
    mb_ws.state_valid = !result.singular;
    return if (result.singular) .invalid else .valid;
}

fn allFinite(values: []const f64) bool {
    for (values) |v| {
        if (!std.math.isFinite(v)) return false;
    }
    return true;
}

test "allFinite" {
    try std.testing.expect(allFinite(&.{}));
    try std.testing.expect(allFinite(&.{ 1.0, -2.0 }));
    try std.testing.expect(!allFinite(&.{ 1.0, std.math.nan(f64) }));
    try std.testing.expect(!allFinite(&.{std.math.inf(f64)}));
}
