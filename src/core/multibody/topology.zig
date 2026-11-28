//! Compiled multibody tree topology.
//!
//! Input is a parent-before-child frame tree with one joint per non-world frame. Compilation
//! validates names, structure and inertias, lays out generalized coordinates, eliminates fixed
//! and locked joints, and merges welded inertias into composite rigid bodies.
//!
//! The output still uses the `parent_from_child` transform convention from `spatial.zig`. After
//! weld elimination, a moving joint's parent is the frame of the composite body that owns the
//! original parent, and its transform includes the whole fixed chain from that body frame.

const std = @import("std");
const assert = std.debug.assert;
const base = @import("base");
const spatial = @import("spatial.zig");
const inertia_mod = @import("inertia.zig");

const Name = base.Name;
const Vec3 = base.Vec3;
const Transform = spatial.Transform;
const SpatialInertia = inertia_mod.SpatialInertia;

const tolerance = 1.0e-12;

pub const limits = struct {
    pub const max_frames: usize = 64;
    pub const max_joints: usize = 63;
    pub const max_bodies: usize = 64;
    pub const max_q: usize = 64;
    pub const max_u: usize = @intCast(base.limits.max_unknowns);
};

pub const FrameIndex = u16;
pub const JointIndex = u16;
pub const BodyIndex = u16;

pub const JointKind = enum {
    fixed,
    revolute,
    prismatic,
    spherical,
    free,
};

pub const DriveMode = enum {
    fixed,
    free,
    torque_driven,
    prescribed,
    locked,
};

pub const Dof = struct {
    q: u8,
    u: u8,
};

pub fn dof(kind: JointKind) Dof {
    return switch (kind) {
        .fixed => .{ .q = 0, .u = 0 },
        .revolute, .prismatic => .{ .q = 1, .u = 1 },
        .spherical => .{ .q = 4, .u = 3 },
        .free => .{ .q = 7, .u = 6 },
    };
}

pub fn isMoving(kind: JointKind, mode: DriveMode) bool {
    return kind != .fixed and mode != .locked;
}

fn modeAllowed(kind: JointKind, mode: DriveMode) bool {
    if (kind == .fixed) return mode == .fixed;
    return mode != .fixed;
}

pub const FrameInput = struct {
    name: []const u8,
    /// Inertia attached at this frame's origin, expressed in this frame.
    inertia: ?SpatialInertia = null,
};

pub const JointInput = struct {
    name: []const u8,
    kind: JointKind,
    mode: DriveMode,
    parent: FrameIndex,
    child: FrameIndex,
    parent_from_child: Transform = .identity,
    /// Unit direction for revolute and prismatic joints, expressed in the child frame.
    axis_child: Vec3 = .{},
};

pub const Input = struct {
    /// `frames[0]` is world. Every later frame must have a parent with a smaller index.
    frames: []const FrameInput,
    joints: []const JointInput,
};

pub const Code = enum {
    too_many_frames,
    too_many_joints,
    invalid_name,
    duplicate_frame_name,
    duplicate_joint_name,
    world_has_inertia,
    child_is_world,
    parent_not_before_child,
    missing_parent_joint,
    multiple_parent_joints,
    invalid_transform,
    invalid_inertia,
    static_inertia,
    invalid_axis,
    incompatible_mode,
    dof_overflow,
    body_without_inertia,
    singular_body_inertia,
    singular_joint_axis,
};

pub const Diagnostic = struct {
    code: Code,
    frame: ?FrameIndex = null,
    joint: ?JointIndex = null,
};

pub const Frame = struct {
    name: Name,
    /// Composite body that owns this frame's welded inertia.
    body: BodyIndex,
    /// Maps coordinates in this frame to coordinates in the owning body frame.
    body_from_frame: Transform,
};

pub const Joint = struct {
    name: Name,
    kind: JointKind,
    mode: DriveMode,
    /// Composite body frame after fixed-weld elimination.
    parent: FrameIndex,
    child: FrameIndex,
    parent_from_child: Transform,
    axis_child: Vec3 = .{},
    q_offset: u16,
    u_offset: u16,
    q_count: u8,
    u_count: u8,
};

pub const Body = struct {
    frame: FrameIndex,
    /// Composite inertia at `frame`. Only the world body at index 0 has none.
    inertia: ?SpatialInertia = null,
    parent_body: ?BodyIndex = null,
    parent_joint: ?JointIndex = null,
};

pub const Topology = struct {
    frames: [limits.max_frames]Frame = undefined,
    /// Only moving joints; fixed and locked input joints are eliminated.
    joints: [limits.max_joints]Joint = undefined,
    /// `bodies[0]` is the static world body.
    bodies: [limits.max_bodies]Body = undefined,
    q0: [limits.max_q]f64 = @splat(0.0),
    u0: [limits.max_u]f64 = @splat(0.0),

    n_frames: u16,
    n_joints: u16,
    n_bodies: u16,
    n_q: u16,
    n_u: u16,
};

const Result = union(enum) {
    ok: Topology,
    err: Diagnostic,
};

fn problem(code: Code, frame: ?FrameIndex, joint: ?JointIndex) Diagnostic {
    return .{ .code = code, .frame = frame, .joint = joint };
}

fn fail(code: Code, frame: ?FrameIndex, joint: ?JointIndex) Result {
    return .{ .err = problem(code, frame, joint) };
}

fn nameText(name: *const Name) []const u8 {
    return name.buf[0..name.len];
}

fn sameName(a: *const Name, b: *const Name) bool {
    return std.mem.eql(u8, nameText(a), nameText(b));
}

fn normalizedAxis(v: Vec3) ?Vec3 {
    if (!v.isFinite()) return null;
    const n2 = v.normSquared();
    if (!std.math.isFinite(n2) or !(n2 > 0.0)) return null;
    return v.scale(1.0 / @sqrt(n2));
}

pub fn validate(input: Input) ?Diagnostic {
    return switch (compileInternal(input)) {
        .ok => null,
        .err => |diagnostic| diagnostic,
    };
}

/// Build an already validated topology. Call `validate` first; invalid input is unreachable.
pub fn build(input: Input) Topology {
    return switch (compileInternal(input)) {
        .ok => |topology| topology,
        .err => unreachable,
    };
}

const Layout = struct {
    joints: [limits.max_joints]Joint = undefined,
    output_index: [limits.max_joints]?JointIndex = undefined,
    n_joints: usize = 0,
    q_total: u32 = 0,
    u_total: u32 = 0,
};

const BuiltBodies = struct {
    values: [limits.max_bodies]Body = undefined,
    owner: [limits.max_frames]BodyIndex = undefined,
    from_frame: [limits.max_frames]Transform = undefined,
    n_bodies: usize = 1,
};

fn validateFrameData(input: Input, frame_names: *[limits.max_frames]Name) ?Diagnostic {
    if (input.frames[0].inertia != null) {
        return problem(.world_has_inertia, 0, null);
    }
    for (input.frames, 0..) |frame, i| {
        const name = Name.init(frame.name) catch {
            return problem(.invalid_name, @intCast(i), null);
        };
        for (0..i) |j| {
            if (sameName(&frame_names[j], &name)) {
                return problem(.duplicate_frame_name, @intCast(i), null);
            }
        }
        frame_names[i] = name;
    }
    return null;
}

fn validateJointNames(input: Input, joint_names: *[limits.max_joints]Name) ?Diagnostic {
    for (input.joints, 0..) |joint, i| {
        const name = Name.init(joint.name) catch {
            return problem(.invalid_name, null, @intCast(i));
        };
        for (0..i) |j| {
            if (sameName(&joint_names[j], &name)) {
                return problem(.duplicate_joint_name, null, @intCast(i));
            }
        }
        joint_names[i] = name;
    }
    return null;
}

fn validateGraph(input: Input, incoming: *[limits.max_frames]?JointIndex) ?Diagnostic {
    for (input.joints, 0..) |joint, i| {
        const joint_index: JointIndex = @intCast(i);
        if (joint.child == 0) return problem(.child_is_world, joint.child, joint_index);
        if (joint.parent >= input.frames.len or joint.child >= input.frames.len) {
            return problem(.parent_not_before_child, joint.child, joint_index);
        }
        if (joint.parent >= joint.child) {
            return problem(.parent_not_before_child, joint.child, joint_index);
        }
        if (!modeAllowed(joint.kind, joint.mode)) {
            return problem(.incompatible_mode, joint.child, joint_index);
        }
        if (!joint.parent_from_child.isFinite()) {
            return problem(.invalid_transform, joint.child, joint_index);
        }
        if ((joint.kind == .revolute or joint.kind == .prismatic) and
            normalizedAxis(joint.axis_child) == null)
        {
            return problem(.invalid_axis, joint.child, joint_index);
        }
        if (incoming[joint.child] != null) {
            return problem(.multiple_parent_joints, joint.child, joint_index);
        }
        incoming[joint.child] = joint_index;
    }
    for (1..input.frames.len) |i| {
        if (incoming[i] == null) return problem(.missing_parent_joint, @intCast(i), null);
    }
    return null;
}

fn validateInertias(input: Input) ?Diagnostic {
    for (input.frames, 0..) |frame, i| {
        if (frame.inertia) |value| {
            if (value.check() != .valid) {
                return problem(.invalid_inertia, @intCast(i), null);
            }
        }
    }
    return null;
}

fn layoutJoints(
    input: Input,
    joint_names: *const [limits.max_joints]Name,
    incoming: *const [limits.max_frames]?JointIndex,
    layout: *Layout,
) ?Diagnostic {
    // Joint layout follows frame order, not the order joints happen to be declared in.
    for (1..input.frames.len) |frame_i| {
        const input_joint_index = incoming[frame_i].?;
        const joint = input.joints[input_joint_index];
        if (!isMoving(joint.kind, joint.mode)) continue;
        const counts = dof(joint.kind);
        const q_offset: u16 = @intCast(layout.q_total);
        const u_offset: u16 = @intCast(layout.u_total);
        layout.q_total += counts.q;
        layout.u_total += counts.u;
        if (layout.q_total > limits.max_q or layout.u_total > limits.max_u) {
            return problem(.dof_overflow, joint.child, input_joint_index);
        }

        const axis = normalizedAxis(joint.axis_child) orelse Vec3.zero;
        layout.output_index[input_joint_index] = @intCast(layout.n_joints);
        layout.joints[layout.n_joints] = .{
            .name = joint_names[input_joint_index],
            .kind = joint.kind,
            .mode = joint.mode,
            .parent = joint.parent,
            .child = joint.child,
            .parent_from_child = joint.parent_from_child,
            .axis_child = axis,
            .q_offset = q_offset,
            .u_offset = u_offset,
            .q_count = counts.q,
            .u_count = counts.u,
        };
        layout.n_joints += 1;
    }
    return null;
}

fn buildBodyData(
    input: Input,
    incoming: *const [limits.max_frames]?JointIndex,
    layout: *Layout,
    bodies: *BuiltBodies,
) ?Diagnostic {
    bodies.values[0] = .{ .frame = 0 };
    for (0..input.frames.len) |i| {
        bodies.owner[i] = 0;
        bodies.from_frame[i] = .identity;
    }

    for (1..input.frames.len) |frame_i| {
        const frame_index: FrameIndex = @intCast(frame_i);
        const input_joint_index = incoming[frame_i].?;
        const joint = input.joints[input_joint_index];

        if (isMoving(joint.kind, joint.mode)) {
            addMovingBody(input, frame_i, frame_index, input_joint_index, layout, bodies);
        } else if (mergeWeldedFrame(input, frame_i, joint, bodies)) {
            return problem(.static_inertia, frame_index, input_joint_index);
        }
    }
    return null;
}

fn addMovingBody(
    input: Input,
    frame_i: usize,
    frame_index: FrameIndex,
    input_joint_index: JointIndex,
    layout: *Layout,
    bodies: *BuiltBodies,
) void {
    const joint = input.joints[input_joint_index];
    const parent_body = bodies.owner[joint.parent];
    const new_body_index: BodyIndex = @intCast(bodies.n_bodies);
    bodies.values[bodies.n_bodies] = .{
        .frame = frame_index,
        .inertia = input.frames[frame_i].inertia,
        .parent_body = parent_body,
        .parent_joint = layout.output_index[input_joint_index].?,
    };
    bodies.n_bodies += 1;
    bodies.owner[frame_i] = new_body_index;
    bodies.from_frame[frame_i] = .identity;

    const out = &layout.joints[layout.output_index[input_joint_index].?];
    out.parent = bodies.values[parent_body].frame;
    out.parent_from_child = Transform.compose(
        bodies.from_frame[joint.parent],
        joint.parent_from_child,
    );
}

fn mergeWeldedFrame(
    input: Input,
    frame_i: usize,
    joint: JointInput,
    bodies: *BuiltBodies,
) bool {
    bodies.owner[frame_i] = bodies.owner[joint.parent];
    bodies.from_frame[frame_i] = Transform.compose(
        bodies.from_frame[joint.parent],
        joint.parent_from_child,
    );
    const attached = input.frames[frame_i].inertia orelse return false;
    const target = bodies.owner[frame_i];
    if (target == 0) return true;

    const moved = attached.transform(bodies.from_frame[frame_i]);
    if (bodies.values[target].inertia) |current| {
        bodies.values[target].inertia = SpatialInertia.compose(current, moved);
    } else {
        bodies.values[target].inertia = moved;
    }
    return false;
}

fn validateBodies(bodies: *const BuiltBodies, layout: *const Layout) ?Diagnostic {
    for (1..bodies.n_bodies) |body_i| {
        const body = bodies.values[body_i];
        const combined = body.inertia orelse {
            return problem(.body_without_inertia, body.frame, null);
        };
        if (combined.check() != .valid) {
            return problem(.invalid_inertia, body.frame, null);
        }

        const parent_joint_index = body.parent_joint orelse {
            return problem(.missing_parent_joint, body.frame, null);
        };
        const parent_joint = layout.joints[parent_joint_index];
        const joint_check = validateBodyJoint(
            body.frame,
            combined,
            parent_joint,
            parent_joint_index,
        );
        if (joint_check) |diagnostic| return diagnostic;
    }
    return null;
}

fn validateBodyJoint(
    frame: FrameIndex,
    combined: SpatialInertia,
    joint: Joint,
    joint_index: JointIndex,
) ?Diagnostic {
    switch (joint.kind) {
        .free, .spherical => {
            if (combined.isRotationallySingular()) {
                return problem(.singular_body_inertia, frame, joint_index);
            }
        },
        .revolute => {
            const effective = combined.axisInertia(joint.axis_child, Vec3.zero);
            const ix = combined.axisInertia(.{ .x = 1.0 }, Vec3.zero);
            const iy = combined.axisInertia(.{ .y = 1.0 }, Vec3.zero);
            const iz = combined.axisInertia(.{ .z = 1.0 }, Vec3.zero);
            const scale = @max(ix, @max(iy, iz));
            if (!std.math.isFinite(effective) or !(effective > tolerance * scale)) {
                return problem(.singular_joint_axis, frame, joint_index);
            }
        },
        else => {},
    }
    return null;
}

fn compileInternal(input: Input) Result {
    const n_frames = input.frames.len;
    if (n_frames == 0 or n_frames > limits.max_frames) {
        return fail(.too_many_frames, null, null);
    }
    if (input.joints.len > limits.max_joints) {
        return fail(.too_many_joints, null, null);
    }

    var frame_names: [limits.max_frames]Name = undefined;
    var joint_names: [limits.max_joints]Name = undefined;
    var incoming: [limits.max_frames]?JointIndex = undefined;
    for (&incoming) |*slot| slot.* = null;

    if (validateFrameData(input, &frame_names)) |diagnostic| return .{ .err = diagnostic };
    if (validateJointNames(input, &joint_names)) |diagnostic| return .{ .err = diagnostic };
    if (validateGraph(input, &incoming)) |diagnostic| return .{ .err = diagnostic };
    if (validateInertias(input)) |diagnostic| return .{ .err = diagnostic };

    var layout: Layout = .{};
    for (&layout.output_index) |*slot| slot.* = null;
    if (layoutJoints(input, &joint_names, &incoming, &layout)) |diagnostic| {
        return .{ .err = diagnostic };
    }

    var bodies: BuiltBodies = .{};
    if (buildBodyData(input, &incoming, &layout, &bodies)) |diagnostic| {
        return .{ .err = diagnostic };
    }
    if (validateBodies(&bodies, &layout)) |diagnostic| {
        return .{ .err = diagnostic };
    }

    var frames: [limits.max_frames]Frame = undefined;
    for (0..n_frames) |i| {
        frames[i] = .{
            .name = frame_names[i],
            .body = bodies.owner[i],
            .body_from_frame = bodies.from_frame[i],
        };
    }

    return .{ .ok = .{
        .frames = frames,
        .joints = layout.joints,
        .bodies = bodies.values,
        .n_frames = @intCast(n_frames),
        .n_joints = @intCast(layout.n_joints),
        .n_bodies = @intCast(bodies.n_bodies),
        .n_q = @intCast(layout.q_total),
        .n_u = @intCast(layout.u_total),
    } };
}

// ---------------------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------------------

fn expectVec(expected: Vec3, actual: Vec3) !void {
    try std.testing.expectApproxEqAbs(expected.x, actual.x, tolerance);
    try std.testing.expectApproxEqAbs(expected.y, actual.y, tolerance);
    try std.testing.expectApproxEqAbs(expected.z, actual.z, tolerance);
}

fn expectInertia(expected: SpatialInertia, actual: SpatialInertia) !void {
    try std.testing.expectApproxEqAbs(expected.mass_kg, actual.mass_kg, tolerance);
    try expectVec(expected.com, actual.com);
    for (0..3) |i| {
        for (0..3) |j| {
            try std.testing.expectApproxEqAbs(
                expected.inertia_at_com[i][j],
                actual.inertia_at_com[i][j],
                tolerance,
            );
        }
    }
}

fn solid(mass: f64) SpatialInertia {
    return SpatialInertia.fromRigidBody(mass, .{}, .{
        .{ mass, 0.0, 0.0 },
        .{ 0.0, mass, 0.0 },
        .{ 0.0, 0.0, mass },
    });
}

fn pointAt(mass: f64, x: f64, y: f64, z: f64) SpatialInertia {
    return SpatialInertia.fromPointMass(mass, .{ .x = x, .y = y, .z = z });
}

fn translation(x: f64, y: f64, z: f64) Transform {
    return .{ .translation = .{ .x = x, .y = y, .z = z } };
}

fn freeRoot() JointInput {
    return .{ .name = "root", .kind = .free, .mode = .free, .parent = 0, .child = 1 };
}

fn expectDiagnostic(input: Input, expected: Code) !void {
    const diagnostic = validate(input) orelse return error.ExpectedDiagnostic;
    try std.testing.expectEqual(expected, diagnostic.code);
}

test "single free-floating body has one body and full DOF" {
    const input = Input{
        .frames = &.{
            .{ .name = "world" },
            .{ .name = "chassis", .inertia = solid(2.0) },
        },
        .joints = &.{freeRoot()},
    };
    const topology = build(input);
    try std.testing.expectEqual(@as(u16, 2), topology.n_frames);
    try std.testing.expectEqual(@as(u16, 1), topology.n_joints);
    try std.testing.expectEqual(@as(u16, 2), topology.n_bodies);
    try std.testing.expectEqual(@as(u16, 7), topology.n_q);
    try std.testing.expectEqual(@as(u16, 6), topology.n_u);
    try std.testing.expectEqual(@as(u16, 0), topology.joints[0].q_offset);
    try std.testing.expectEqual(@as(u16, 0), topology.joints[0].u_offset);
    try expectInertia(solid(2.0), topology.bodies[1].inertia.?);
}

test "fixed welds merge into a composite body" {
    const input = Input{
        .frames = &.{
            .{ .name = "world" },
            .{ .name = "chassis", .inertia = solid(2.0) },
            .{ .name = "left" },
            .{ .name = "right" },
        },
        .joints = &.{
            freeRoot(),
            .{
                .name = "left_weld",
                .kind = .fixed,
                .mode = .fixed,
                .parent = 1,
                .child = 2,
                .parent_from_child = translation(1.0, 0.0, 0.0),
            },
            .{
                .name = "right_weld",
                .kind = .fixed,
                .mode = .fixed,
                .parent = 1,
                .child = 3,
                .parent_from_child = translation(0.0, 2.0, 0.0),
            },
        },
    };
    const input_with_masses = Input{
        .frames = &.{
            input.frames[0],
            input.frames[1],
            .{ .name = "left", .inertia = pointAt(1.0, 0.0, 0.0, 0.0) },
            .{ .name = "right", .inertia = pointAt(3.0, 0.0, 0.0, 0.0) },
        },
        .joints = input.joints,
    };
    const topology = build(input_with_masses);
    try std.testing.expectEqual(@as(u16, 1), topology.n_joints);
    try std.testing.expectEqual(@as(u16, 2), topology.n_bodies);
    try std.testing.expectEqual(@as(BodyIndex, 1), topology.frames[2].body);
    try std.testing.expectEqual(@as(BodyIndex, 1), topology.frames[3].body);

    const expected = SpatialInertia.compose(
        SpatialInertia.compose(solid(2.0), pointAt(1.0, 1.0, 0.0, 0.0)),
        pointAt(3.0, 0.0, 2.0, 0.0),
    );
    try expectInertia(expected, topology.bodies[1].inertia.?);
}

test "locked joint is treated as a weld" {
    const input = Input{
        .frames = &.{
            .{ .name = "world" },
            .{ .name = "chassis", .inertia = solid(2.0) },
            .{ .name = "payload" },
        },
        .joints = &.{
            freeRoot(),
            .{
                .name = "payload_lock",
                .kind = .revolute,
                .mode = .locked,
                .parent = 1,
                .child = 2,
                .parent_from_child = translation(0.0, 0.0, 1.5),
                .axis_child = .{ .z = 1.0 },
            },
        },
    };
    const with_mass = Input{
        .frames = &.{
            input.frames[0],
            input.frames[1],
            .{ .name = "payload", .inertia = pointAt(2.0, 0.0, 0.0, 0.0) },
        },
        .joints = input.joints,
    };
    const topology = build(with_mass);
    try std.testing.expectEqual(@as(u16, 1), topology.n_joints);
    try std.testing.expectEqual(@as(u16, 2), topology.n_bodies);
    try expectVec(
        .{ .x = 0.0, .y = 0.0, .z = 1.5 },
        topology.frames[2].body_from_frame.translation,
    );
    try expectInertia(
        SpatialInertia.compose(solid(2.0), pointAt(2.0, 0.0, 0.0, 1.5)),
        topology.bodies[1].inertia.?,
    );
}

test "moving joint behind a welded frame is re-parented to the body frame" {
    const input = Input{
        .frames = &.{
            .{ .name = "world" },
            .{ .name = "chassis", .inertia = solid(5.0) },
            .{ .name = "wing" },
            .{ .name = "motor", .inertia = pointAt(2.0, 0.0, 0.5, 0.0) },
        },
        .joints = &.{
            freeRoot(),
            .{
                .name = "wing_weld",
                .kind = .fixed,
                .mode = .fixed,
                .parent = 1,
                .child = 2,
                .parent_from_child = translation(1.0, 0.0, 0.0),
            },
            .{
                .name = "motor_tilt",
                .kind = .revolute,
                .mode = .torque_driven,
                .parent = 2,
                .child = 3,
                .parent_from_child = translation(0.0, 0.5, 0.0),
                .axis_child = .{ .z = 1.0 },
            },
        },
    };
    const topology = build(input);
    try std.testing.expectEqual(@as(u16, 2), topology.n_joints);
    try std.testing.expectEqual(@as(u16, 3), topology.n_bodies);
    try std.testing.expectEqual(@as(FrameIndex, 1), topology.joints[1].parent);
    try expectVec(
        .{ .x = 1.0, .y = 0.5, .z = 0.0 },
        topology.joints[1].parent_from_child.translation,
    );
    try expectVec(
        .{ .x = 1.0, .y = 0.0, .z = 0.0 },
        topology.frames[2].body_from_frame.translation,
    );
    try std.testing.expectEqual(@as(BodyIndex, 1), topology.frames[2].body);
    try std.testing.expectEqual(@as(BodyIndex, 2), topology.frames[3].body);
    try std.testing.expectEqual(@as(BodyIndex, 1), topology.bodies[2].parent_body.?);
}

test "mixed joint kinds have deterministic q and u offsets" {
    const input = Input{
        .frames = &.{
            .{ .name = "world" },
            .{ .name = "chassis", .inertia = solid(1.0) },
            .{ .name = "arm", .inertia = pointAt(1.0, 0.0, 0.5, 0.0) },
            .{ .name = "slider", .inertia = pointAt(1.0, 1.0, 0.0, 0.0) },
            .{ .name = "wrist", .inertia = solid(1.0) },
        },
        .joints = &.{
            freeRoot(),
            .{
                .name = "arm_hinge",
                .kind = .revolute,
                .mode = .free,
                .parent = 1,
                .child = 2,
                .axis_child = .{ .z = 1.0 },
            },
            .{
                .name = "slider_joint",
                .kind = .prismatic,
                .mode = .torque_driven,
                .parent = 2,
                .child = 3,
                .axis_child = .{ .x = 1.0 },
            },
            .{
                .name = "wrist_joint",
                .kind = .spherical,
                .mode = .prescribed,
                .parent = 3,
                .child = 4,
            },
        },
    };
    const topology = build(input);
    try std.testing.expectEqual(@as(u16, 13), topology.n_q);
    try std.testing.expectEqual(@as(u16, 11), topology.n_u);
    try std.testing.expectEqual(@as(u16, 0), topology.joints[0].q_offset);
    try std.testing.expectEqual(@as(u16, 7), topology.joints[1].q_offset);
    try std.testing.expectEqual(@as(u16, 8), topology.joints[2].q_offset);
    try std.testing.expectEqual(@as(u16, 9), topology.joints[3].q_offset);
    try std.testing.expectEqual(@as(u16, 0), topology.joints[0].u_offset);
    try std.testing.expectEqual(@as(u16, 6), topology.joints[1].u_offset);
    try std.testing.expectEqual(@as(u16, 7), topology.joints[2].u_offset);
    try std.testing.expectEqual(@as(u16, 8), topology.joints[3].u_offset);
    try std.testing.expectEqual(DriveMode.prescribed, topology.joints[3].mode);
}

test "DOF layout follows frame order rather than joint declaration order" {
    const input = Input{
        .frames = &.{
            .{ .name = "world" },
            .{ .name = "chassis", .inertia = solid(1.0) },
            .{ .name = "arm", .inertia = pointAt(1.0, 0.0, 0.5, 0.0) },
            .{ .name = "slider", .inertia = pointAt(1.0, 1.0, 0.0, 0.0) },
        },
        .joints = &.{
            .{
                .name = "slider_joint",
                .kind = .prismatic,
                .mode = .free,
                .parent = 2,
                .child = 3,
                .axis_child = .{ .x = 1.0 },
            },
            .{
                .name = "arm_hinge",
                .kind = .revolute,
                .mode = .free,
                .parent = 1,
                .child = 2,
                .axis_child = .{ .z = 1.0 },
            },
            freeRoot(),
        },
    };
    const topology = build(input);
    try std.testing.expectEqualStrings("root", nameText(&topology.joints[0].name));
    try std.testing.expectEqualStrings("arm_hinge", nameText(&topology.joints[1].name));
    try std.testing.expectEqualStrings("slider_joint", nameText(&topology.joints[2].name));
    try std.testing.expectEqual(@as(u16, 0), topology.joints[0].q_offset);
    try std.testing.expectEqual(@as(u16, 7), topology.joints[1].q_offset);
    try std.testing.expectEqual(@as(u16, 8), topology.joints[2].q_offset);
}

test "revolute axis inertia rejects a point mass on the axis" {
    const on_axis = Input{
        .frames = &.{
            .{ .name = "world" },
            .{ .name = "chassis", .inertia = solid(1.0) },
            .{ .name = "motor", .inertia = pointAt(1.0, 0.0, 0.0, 0.0) },
        },
        .joints = &.{
            freeRoot(),
            .{
                .name = "tilt",
                .kind = .revolute,
                .mode = .free,
                .parent = 1,
                .child = 2,
                .axis_child = .{ .z = 1.0 },
            },
        },
    };
    try expectDiagnostic(on_axis, .singular_joint_axis);

    const off_axis = Input{
        .frames = &.{
            on_axis.frames[0],
            on_axis.frames[1],
            .{ .name = "motor", .inertia = pointAt(1.0, 0.0, 0.5, 0.0) },
        },
        .joints = on_axis.joints,
    };
    const topology = build(off_axis);
    try std.testing.expectEqual(@as(u16, 3), topology.n_bodies);
}

test "free bodies reject singular inertia but revolute bodies need only axis inertia" {
    const rod = SpatialInertia.fromRigidBody(1.0, .{}, .{
        .{ 0.0, 0.0, 0.0 },
        .{ 0.0, 1.0, 0.0 },
        .{ 0.0, 0.0, 1.0 },
    });
    const free_rod = Input{
        .frames = &.{
            .{ .name = "world" },
            .{ .name = "rod", .inertia = rod },
        },
        .joints = &.{freeRoot()},
    };
    try expectDiagnostic(free_rod, .singular_body_inertia);

    const hinged_rod = Input{
        .frames = free_rod.frames,
        .joints = &.{.{
            .name = "rod_hinge",
            .kind = .revolute,
            .mode = .free,
            .parent = 0,
            .child = 1,
            .axis_child = .{ .y = 1.0 },
        }},
    };
    try std.testing.expectEqual(@as(u16, 2), build(hinged_rod).n_bodies);
}

test "three welded point masses form a nonsingular free body" {
    const input = Input{
        .frames = &.{
            .{ .name = "world" },
            .{ .name = "cluster" },
            .{ .name = "px" },
            .{ .name = "py" },
            .{ .name = "pz" },
        },
        .joints = &.{
            freeRoot(),
            .{
                .name = "wx",
                .kind = .fixed,
                .mode = .fixed,
                .parent = 1,
                .child = 2,
                .parent_from_child = translation(1.0, 0.0, 0.0),
            },
            .{
                .name = "wy",
                .kind = .fixed,
                .mode = .fixed,
                .parent = 1,
                .child = 3,
                .parent_from_child = translation(0.0, 2.0, 0.0),
            },
            .{
                .name = "wz",
                .kind = .fixed,
                .mode = .fixed,
                .parent = 1,
                .child = 4,
                .parent_from_child = translation(0.0, 0.0, 3.0),
            },
        },
    };
    const with_masses = Input{
        .frames = &.{
            input.frames[0],
            input.frames[1],
            .{ .name = "px", .inertia = pointAt(1.0, 0.0, 0.0, 0.0) },
            .{ .name = "py", .inertia = pointAt(1.0, 0.0, 0.0, 0.0) },
            .{ .name = "pz", .inertia = pointAt(1.0, 0.0, 0.0, 0.0) },
        },
        .joints = input.joints,
    };
    const topology = build(with_masses);
    try std.testing.expect(!topology.bodies[1].inertia.?.isRotationallySingular());
}

test "structural validation reports precise diagnostics" {
    try expectDiagnostic(.{
        .frames = &.{.{ .name = "" }},
        .joints = &.{},
    }, .invalid_name);

    try expectDiagnostic(.{
        .frames = &.{.{ .name = "world", .inertia = solid(1.0) }},
        .joints = &.{},
    }, .world_has_inertia);

    try expectDiagnostic(.{
        .frames = &.{ .{ .name = "world" }, .{ .name = "a" }, .{ .name = "a" } },
        .joints = &.{ freeRoot(), .{
            .name = "weld",
            .kind = .fixed,
            .mode = .fixed,
            .parent = 1,
            .child = 2,
        } },
    }, .duplicate_frame_name);

    try expectDiagnostic(.{
        .frames = &.{ .{ .name = "world" }, .{ .name = "a" }, .{ .name = "b" } },
        .joints = &.{
            freeRoot(),
            .{
                .name = "duplicate",
                .kind = .fixed,
                .mode = .fixed,
                .parent = 1,
                .child = 2,
            },
            .{
                .name = "duplicate",
                .kind = .fixed,
                .mode = .fixed,
                .parent = 1,
                .child = 2,
            },
        },
    }, .duplicate_joint_name);

    try expectDiagnostic(.{
        .frames = &.{.{ .name = "world" }},
        .joints = &.{.{
            .name = "bad",
            .kind = .fixed,
            .mode = .fixed,
            .parent = 0,
            .child = 0,
        }},
    }, .child_is_world);

    try expectDiagnostic(.{
        .frames = &.{ .{ .name = "world" }, .{ .name = "a" }, .{ .name = "b" } },
        .joints = &.{
            freeRoot(),
            .{
                .name = "bad_order",
                .kind = .fixed,
                .mode = .fixed,
                .parent = 2,
                .child = 1,
            },
        },
    }, .parent_not_before_child);

    try expectDiagnostic(.{
        .frames = &.{ .{ .name = "world" }, .{ .name = "a" }, .{ .name = "orphan" } },
        .joints = &.{freeRoot()},
    }, .missing_parent_joint);

    try expectDiagnostic(.{
        .frames = &.{ .{ .name = "world" }, .{ .name = "a" } },
        .joints = &.{
            freeRoot(),
            .{
                .name = "second_parent",
                .kind = .free,
                .mode = .free,
                .parent = 0,
                .child = 1,
            },
        },
    }, .multiple_parent_joints);

    try expectDiagnostic(.{
        .frames = &.{ .{ .name = "world" }, .{ .name = "a", .inertia = solid(1.0) } },
        .joints = &.{.{
            .name = "bad_transform",
            .kind = .free,
            .mode = .free,
            .parent = 0,
            .child = 1,
            .parent_from_child = .{
                .translation = .{ .x = std.math.inf(f64) },
            },
        }},
    }, .invalid_transform);

    try expectDiagnostic(.{
        .frames = &.{ .{ .name = "world" }, .{ .name = "a", .inertia = solid(1.0) } },
        .joints = &.{.{
            .name = "bad_axis",
            .kind = .revolute,
            .mode = .free,
            .parent = 0,
            .child = 1,
            .axis_child = Vec3.zero,
        }},
    }, .invalid_axis);

    try expectDiagnostic(.{
        .frames = &.{ .{ .name = "world" }, .{ .name = "a", .inertia = solid(1.0) } },
        .joints = &.{.{
            .name = "bad_mode",
            .kind = .fixed,
            .mode = .free,
            .parent = 0,
            .child = 1,
        }},
    }, .incompatible_mode);

    try expectDiagnostic(.{
        .frames = &.{ .{ .name = "world" }, .{ .name = "a", .inertia = .{ .mass_kg = 0.0 } } },
        .joints = &.{freeRoot()},
    }, .invalid_inertia);

    try expectDiagnostic(.{
        .frames = &.{ .{ .name = "world" }, .{ .name = "massless" } },
        .joints = &.{freeRoot()},
    }, .body_without_inertia);

    try expectDiagnostic(.{
        .frames = &.{ .{ .name = "world" }, .{ .name = "static_mass", .inertia = solid(1.0) } },
        .joints = &.{.{
            .name = "ground",
            .kind = .fixed,
            .mode = .fixed,
            .parent = 0,
            .child = 1,
        }},
    }, .static_inertia);
}

test "DOF limit overflow is reported" {
    var frames: [7]FrameInput = undefined;
    var joints: [6]JointInput = undefined;
    frames[0] = .{ .name = "world" };
    for (1..7) |i| {
        frames[i] = .{ .name = switch (i) {
            1 => "b1",
            2 => "b2",
            3 => "b3",
            4 => "b4",
            5 => "b5",
            else => "b6",
        }, .inertia = solid(1.0) };
        joints[i - 1] = .{
            .name = switch (i) {
                1 => "j1",
                2 => "j2",
                3 => "j3",
                4 => "j4",
                5 => "j5",
                else => "j6",
            },
            .kind = .free,
            .mode = .free,
            .parent = @intCast(i - 1),
            .child = @intCast(i),
        };
    }
    try expectDiagnostic(.{ .frames = &frames, .joints = &joints }, .dof_overflow);
}
