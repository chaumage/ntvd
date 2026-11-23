//! Layer 1: multibody foundations. Depends only on `base`.
//!
//! Spatial algebra, spatial inertia, joints and recursive dynamics live here. Force elements
//! remain in `components`; the multibody core owns no aerodynamics or control policy.

pub const spatial = @import("spatial.zig");
pub const inertia = @import("inertia.zig");
pub const topology = @import("topology.zig");
pub const kinematics = @import("kinematics.zig");
pub const dynamics = @import("dynamics.zig");
pub const forward_dynamics = @import("forward_dynamics.zig");
pub const aba = @import("aba.zig");

test {
    _ = @import("spatial.zig");
    _ = @import("inertia.zig");
    _ = @import("topology.zig");
    _ = @import("kinematics.zig");
    _ = @import("dynamics.zig");
    _ = @import("forward_dynamics.zig");
    _ = @import("aba.zig");
}
