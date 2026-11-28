//! Multibody scenarios for analysis tests.
//!
//! Small, deterministic open-tree aircraft models. They use explicit multibody frames,
//! frame sensors and frame-driven flow supply; no legacy body/point_mass components.

const std = @import("std");
const base = @import("base");
const spec_mod = @import("spec.zig");

pub const Spec = spec_mod.Spec;

const g = base.units.g0;

fn mbFrames() [2]spec_mod.MultibodyFrameSpec {
    return .{
        .{ .name = "world" },
        .{
            .name = "body",
            .inertia = .{
                .mass_kg = 50.0,
                .inertia_at_com = .{ .{ 2, 0, 0 }, .{ 0, 3, 0 }, .{ 0, 0, 4 } },
                .com = .{},
            },
        },
    };
}

fn rootJoint() spec_mod.MultibodyJointSpec {
    return .{
        .name = "root",
        .kind = .free,
        .mode = .free,
        .parent = "world",
        .child = "body",
        .initial_q = &.{ 0, 0, 0, 1, 0, 0, 0 },
        .initial_u = &.{ 0, 0, 0, 0, 0, 0 },
    };
}

fn frameSensor() spec_mod.MultibodyFrameSensorSpec {
    return .{ .name = "fs", .frame = "body" };
}

fn flowSupply(name: []const u8, pos: base.Vec3) spec_mod.ComponentSpec {
    return .{
        .name = name,
        .frame = "body",
        .placement = .{ .position_m = pos },
        .component = .{ .flow_supply = .{ .apply = .{} } },
    };
}

fn wing(name: []const u8, pos: base.Vec3) spec_mod.ComponentSpec {
    return .{
        .name = name,
        .frame = "body",
        .placement = .{ .position_m = pos },
        .component = .{ .wing = .{ .linear = .{
            .area_m2 = 1.2,
            .aspect_ratio = 8.0,
            .cl_alpha_per_rad = 5.0,
            .cd0 = 0.02,
            .oswald = 0.9,
            .alpha_stall_rad = 0.3,
        } } },
    };
}

pub const trim_aircraft = struct {
    pub const mass_kg = 50.0;
    pub const speed_ms = 20.0;
    pub const gravity_m_s2 = g;
    pub const density = 1.225;
    pub const area_m2 = 1.2;
    pub const cl_alpha_per_rad = 5.0;
    pub const cd0 = 0.02;
    pub const oswald = 0.9;
    pub const aspect_ratio = 8.0;
    pub const alpha_stall_rad = 0.3;
    pub const static_thrust_n = 200.0;
    pub const max_speed_ms = 60.0;

    pub fn spec() Spec {
        const frames = comptime mbFrames();
        const joints = comptime [_]spec_mod.MultibodyJointSpec{rootJoint()};
        const sensors = comptime [_]spec_mod.MultibodyFrameSensorSpec{frameSensor()};
        const components = comptime [_]spec_mod.ComponentSpec{
            .{ .name = "air", .component = .{ .air = .{ .fixed = .{
                .density_kg_m3 = density,
                .speed_of_sound_ms = 340.0,
            } } } },
            flowSupply("flow_l", .{ .y = 1.0 }),
            flowSupply("flow_r", .{ .y = -1.0 }),
            flowSupply("flow_t", .{}),
            wing("left_wing", .{ .y = 1.0 }),
            wing("right_wing", .{ .y = -1.0 }),
            .{
                .name = "motor",
                .frame = "body",
                .component = .{ .thruster = .{ .linear_decay = .{
                    .static_thrust_n = static_thrust_n,
                    .max_speed_ms = max_speed_ms,
                    .max_crossflow_ms = 10.0,
                } } },
            },
        };
        const externals = comptime [_]spec_mod.ExternalSpec{
            .{ .name = "altitude", .dim = base.dim.length },
            .{ .name = "throttle", .dim = base.dim.dimensionless },
        };
        const connections = comptime [_]spec_mod.ConnectionSpec{
            .{ .from = "altitude", .to = "air.altitude" },
            .{ .from = "fs.linear_velocity", .to = "flow_l.linear_velocity" },
            .{ .from = "fs.angular_rate", .to = "flow_l.angular_rate" },
            .{ .from = "air.density", .to = "flow_l.density" },
            .{ .from = "air.speed_of_sound", .to = "flow_l.speed_of_sound" },
            .{ .from = "fs.linear_velocity", .to = "flow_r.linear_velocity" },
            .{ .from = "fs.angular_rate", .to = "flow_r.angular_rate" },
            .{ .from = "air.density", .to = "flow_r.density" },
            .{ .from = "air.speed_of_sound", .to = "flow_r.speed_of_sound" },
            .{ .from = "fs.linear_velocity", .to = "flow_t.linear_velocity" },
            .{ .from = "fs.angular_rate", .to = "flow_t.angular_rate" },
            .{ .from = "air.density", .to = "flow_t.density" },
            .{ .from = "air.speed_of_sound", .to = "flow_t.speed_of_sound" },
            .{ .from = "flow_l.airflow", .to = "left_wing.airflow" },
            .{ .from = "flow_r.airflow", .to = "right_wing.airflow" },
            .{ .from = "flow_t.airflow", .to = "motor.airflow" },
            .{ .from = "throttle", .to = "motor.throttle" },
        };
        const wrenches = comptime [_]spec_mod.MultibodyWrenchSpec{
            .{ .frame = "body", .from = "left_wing.wrench" },
            .{ .frame = "body", .from = "right_wing.wrench" },
            .{ .frame = "body", .from = "motor.wrench" },
        };
        return .{
            .components = &components,
            .externals = &externals,
            .connections = &connections,
            .multibody = .{
                .frames = &frames,
                .joints = &joints,
                .frame_wrenches = &wrenches,
                .frame_sensors = &sensors,
                .gravity_world = .{ .z = gravity_m_s2 },
            },
        };
    }

    pub fn wingLift(alpha: f64, airspeed_ms: f64) f64 {
        return 0.5 * density * airspeed_ms * airspeed_ms * area_m2 * cl_alpha_per_rad * alpha;
    }

    pub fn wingDrag(alpha: f64, airspeed_ms: f64) f64 {
        const cl = cl_alpha_per_rad * alpha;
        const cd = cd0 + cl * cl / (std.math.pi * oswald * aspect_ratio);
        return 0.5 * density * airspeed_ms * airspeed_ms * area_m2 * cd;
    }

    pub fn thrust(throttle: f64, axial_ms: f64) f64 {
        return throttle * static_thrust_n * (1.0 - axial_ms / max_speed_ms);
    }
};

pub const glider = struct {
    pub const mass_kg = 12.0;
    pub const gravity_m_s2 = g;
    pub const density = 1.225;
    pub const area_m2 = 1.0; // total
    pub const cl_alpha_per_rad = 5.0;
    pub const cd0 = 0.05;
    pub const oswald = 0.9;
    pub const aspect_ratio = 8.0;
    pub const alpha_stall_rad = 0.3;

    fn frames() [2]spec_mod.MultibodyFrameSpec {
        return .{
            .{ .name = "world" },
            .{
                .name = "body",
                .inertia = .{
                    .mass_kg = mass_kg,
                    .inertia_at_com = .{ .{ 1, 0, 0 }, .{ 0, 2, 0 }, .{ 0, 0, 2.5 } },
                    .com = .{},
                },
            },
        };
    }

    fn components() [5]spec_mod.ComponentSpec {
        const wing_model: spec_mod.Component = .{ .wing = .{ .linear = .{
            .area_m2 = area_m2 / 2.0,
            .aspect_ratio = aspect_ratio,
            .cl_alpha_per_rad = cl_alpha_per_rad,
            .cd0 = cd0,
            .oswald = oswald,
            .alpha_stall_rad = alpha_stall_rad,
        } } };
        return .{
            .{ .name = "air", .component = .{ .air = .{ .fixed = .{
                .density_kg_m3 = density,
                .speed_of_sound_ms = 340.0,
            } } } },
            flowSupply("flow_l", .{ .y = 1.0 }),
            flowSupply("flow_r", .{ .y = -1.0 }),
            .{
                .name = "left_wing",
                .frame = "body",
                .placement = .{ .position_m = .{ .y = 1.0 } },
                .component = wing_model,
            },
            .{
                .name = "right_wing",
                .frame = "body",
                .placement = .{ .position_m = .{ .y = -1.0 } },
                .component = wing_model,
            },
        };
    }

    fn connections() [11]spec_mod.ConnectionSpec {
        return .{
            .{ .from = "altitude", .to = "air.altitude" },
            .{ .from = "fs.linear_velocity", .to = "flow_l.linear_velocity" },
            .{ .from = "fs.angular_rate", .to = "flow_l.angular_rate" },
            .{ .from = "air.density", .to = "flow_l.density" },
            .{ .from = "air.speed_of_sound", .to = "flow_l.speed_of_sound" },
            .{ .from = "fs.linear_velocity", .to = "flow_r.linear_velocity" },
            .{ .from = "fs.angular_rate", .to = "flow_r.angular_rate" },
            .{ .from = "air.density", .to = "flow_r.density" },
            .{ .from = "air.speed_of_sound", .to = "flow_r.speed_of_sound" },
            .{ .from = "flow_l.airflow", .to = "left_wing.airflow" },
            .{ .from = "flow_r.airflow", .to = "right_wing.airflow" },
        };
    }

    pub fn spec() Spec {
        const f = comptime frames();
        const j = comptime [_]spec_mod.MultibodyJointSpec{rootJoint()};
        const s = comptime [_]spec_mod.MultibodyFrameSensorSpec{frameSensor()};
        const c = comptime components();
        const e = comptime [_]spec_mod.ExternalSpec{
            .{ .name = "altitude", .dim = base.dim.length },
        };
        const conn = comptime connections();
        const w = comptime [_]spec_mod.MultibodyWrenchSpec{
            .{ .frame = "body", .from = "left_wing.wrench" },
            .{ .frame = "body", .from = "right_wing.wrench" },
        };
        return .{
            .components = &c,
            .externals = &e,
            .connections = &conn,
            .multibody = .{
                .frames = &f,
                .joints = &j,
                .frame_wrenches = &w,
                .frame_sensors = &s,
                .gravity_world = .{ .z = gravity_m_s2 },
            },
        };
    }

    pub fn forces(alpha: f64, speed_ms: f64) struct { lift: f64, drag: f64 } {
        const q = 0.5 * density * speed_ms * speed_ms;
        const cl = cl_alpha_per_rad * alpha;
        const cd = cd0 + cl * cl / (std.math.pi * oswald * aspect_ratio);
        return .{ .lift = q * area_m2 * cl, .drag = q * area_m2 * cd };
    }

    pub fn terminalSpeed() f64 {
        return @sqrt(2.0 * mass_kg * gravity_m_s2 / (density * area_m2 * cd0));
    }
};
