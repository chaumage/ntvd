//! Declarative description of a vehicle architecture: plain data, no behavior.
//!
//! This is what an engineer, a file or a graphical editor produces. It is deliberately
//! unvalidated: `compile` turns it into a checked, immutable `Plan` or explains precisely
//! what is wrong.
//!
//! Wiring is written with paths:
//!   "wing.wrench"   output port `wrench` of the component named `wing`
//!   "wing.airflow"  input port `airflow` of the component named `wing`
//!   "altitude"      an external signal (no dot), driven from outside the model
//!
//! Swapping a model for a better one means replacing the `component` value of one entry;
//! the connections do not change.

const base = @import("base");
const components = @import("components");
const multibody = @import("multibody");

const contract = components.contract;
const mb_topology = multibody.topology;

pub const Component = components.Component;

/// Where a component sits in the vehicle, and how it is turned. Both are relative to the body
/// frame: the vehicle's pose is the body's state, and the assembly is fixed.
pub const Placement = struct {
    /// Position of the component's origin in the body frame, metres.
    position_m: base.Vec3 = .{},
    /// Orientation of the local frame relative to the body frame, radians, intrinsic Z-Y-X
    /// (roll, pitch, yaw).
    attitude_rad: base.Vec3 = .{},
};

pub const ComponentSpec = struct {
    name: []const u8,
    component: Component,
    placement: Placement = .{},
    /// Initial values of the component's states, in declaration order. Empty means defaults:
    /// zero for scalars and vectors, identity for quaternions.
    initial_state: []const f64 = &.{},
};

/// A boundary signal: an operating condition or a trim variable chosen by the analysis.
pub const ExternalSpec = struct {
    name: []const u8,
    dim: base.Dim,
    /// Layout of the signal. A vector external declares its shape, quantity and frame; a
    /// scalar leaves the defaults.
    shape: contract.Shape = .scalar,
    quantity: contract.Quantity = .scalar,
    frame: contract.Frame = .none,
};

/// How a connection attaches its source to its target.
pub const Attachment = enum {
    /// A plain signal link. Cross-frame vectors are rotated by a generated node.
    signal,
    /// A rigid attachment of the source component to the vehicle: a wrench delivered to the
    /// body's mount point and translated by the source's placement.
    rigid,
    /// A shared airflow field delivered to a component's local frame. The compiler inserts a
    /// supply node using the target's placement; the model never resolves body motion itself.
    airflow,
};

pub const ConnectionSpec = struct {
    /// An external name, or "component.output".
    from: []const u8,
    /// "component.input".
    to: []const u8,
    /// Dimensionless factor applied to the signal, typically -1 to turn a drag magnitude into
    /// a force along the axis. Applied to every source of a summing input individually.
    gain: f64 = 1.0,
    attachment: Attachment = .signal,
};

/// A frame in an explicitly declared multibody tree. `frames[0]` is the static world frame.
pub const MultibodyFrameSpec = struct {
    name: []const u8,
    /// Inertia attached at this frame's origin, expressed in this frame. Welded inertias are
    /// merged by the multibody topology compiler.
    inertia: ?multibody.inertia.SpatialInertia = null,
};

/// A mobilizer between two declared frames. Joint order follows frame order at compile time.
pub const MultibodyJointSpec = struct {
    name: []const u8,
    kind: mb_topology.JointKind,
    mode: mb_topology.DriveMode,
    parent: []const u8,
    child: []const u8,
    parent_from_child: multibody.spatial.Transform = .identity,
    /// Unit direction for revolute and prismatic joints, expressed in the child frame.
    axis_child: base.Vec3 = .{},

    /// Initial generalized coordinates in joint order: scalar for revolute/prismatic,
    /// quaternion for spherical, position followed by quaternion for free.
    initial_q: []const f64 = &.{},
    /// Initial generalized speeds in joint order.
    initial_u: []const f64 = &.{},

    /// Signal supplying the actuator command: "external" or "component.output". Required for
    /// torque-driven joints, ignored elsewhere. Scalar for revolute/prismatic, 3-vector moment
    /// for spherical, wrench for free.
    command_from: ?[]const u8 = null,
    /// Signal supplying prescribed generalized acceleration: "external" or "component.output".
    /// Required for prescribed joints.
    prescribed_acceleration_from: ?[]const u8 = null,
};

/// Maps a wrench signal to a declared multibody frame. An external is already expressed in the
/// frame; a component's local output is transformed by its placement. Slots are force xyz, then
/// moment xyz.
pub const MultibodyWrenchSpec = struct {
    frame: []const u8,
    from: []const u8,
};

pub const MultibodySpec = struct {
    frames: []const MultibodyFrameSpec,
    joints: []const MultibodyJointSpec,
    frame_wrenches: []const MultibodyWrenchSpec = &.{},
    /// Uniform world-frame acceleration applied at each massive composite body's COM.
    /// Zero disables gravity. World +z down matches `body.six_dof`.
    gravity_world: base.Vec3 = .{},
};

pub const Spec = struct {
    components: []const ComponentSpec,
    externals: []const ExternalSpec = &.{},
    connections: []const ConnectionSpec = &.{},
    /// Opt-in reduced-coordinate multibody tree. Existing single-body specs leave this null.
    multibody: ?MultibodySpec = null,
};
