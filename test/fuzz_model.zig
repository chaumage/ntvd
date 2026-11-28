//! Architecture fuzzer: random valid and invalid multibody specs against the compiler.
//!
//! Contract under test, for every generated spec:
//!   * `bytesNeeded` yields a size, and `compileInto` given that much storage either returns
//!     a plan or an error with a diagnostic; it never crashes, hangs, or asserts on bad input.
//!   * A returned plan is internally consistent: order is a permutation, every feedthrough
//!     node comes after producers of its inputs.
//!   * Evaluating a returned plan is total: finite signals and derivatives for any input,
//!     including NaN and infinity.
//!   * Compilation is deterministic for the same spec.
//!
//! The generator covers current open-tree multibody specs, frame sensors/wrenches, scalar and
//! wide ports, and cross-frame connections. Error coverage is asserted; any intentionally
//! unreachable defensive compile errors are listed in `defensive_unreachable`.
//!
//! Deterministic: reproduce with
//! `zig build fuzz -Dfuzz-seed=<seed> -Dfuzz-iterations=<n> -Dfuzz-verbose=true`.

const std = @import("std");
const base = @import("base");
const components = @import("components");
const model = @import("model");
const multibody = @import("multibody");
const options = @import("fuzz_options");

const Rng = base.Rng;
const Dim = base.Dim;
const PortType = components.contract.PortType;

const max_comps = 8;
const max_ext = 8;
const max_conn = 24;
const max_mb_frames = 4;
const max_mb_joints = 3;
const max_mb_wrenches = 4;
const max_mb_sensors = 2;
const max_nodes = max_comps + max_conn + max_mb_sensors;
const path_len = 32;

const ExtDef = struct {
    dim: Dim,
    shape: components.contract.Shape = .scalar,
    quantity: components.contract.Quantity = .scalar,
    frame: components.contract.Frame = .none,
};

const ext_defs = [max_ext]ExtDef{
    .{ .dim = base.dim.length },
    .{ .dim = base.dim.speed },
    .{ .dim = base.dim.dimensionless },
    .{ .dim = base.dim.density },
    .{ .dim = base.dim.moment },
    .{ .dim = base.dim.force, .shape = .vec3, .quantity = .force, .frame = .local },
    .{ .dim = base.dim.speed, .shape = .vec3, .quantity = .velocity, .frame = .local },
    .{ .dim = .{}, .shape = .wrench, .quantity = .wrench, .frame = .local },
};

const Generated = struct {
    components: [max_comps]model.ComponentSpec = undefined,
    externals: [max_ext]model.ExternalSpec = undefined,
    connections: [max_conn]model.ConnectionSpec = undefined,
    frames: [max_mb_frames]model.MultibodyFrameSpec = undefined,
    joints: [max_mb_joints]model.MultibodyJointSpec = undefined,
    mb_wrenches: [max_mb_wrenches]model.MultibodyWrenchSpec = undefined,
    mb_sensors: [max_mb_sensors]model.MultibodyFrameSensorSpec = undefined,
    comp_names: [max_comps][8]u8 = undefined,
    ext_names: [max_ext][8]u8 = undefined,
    frame_names: [max_mb_frames][8]u8 = undefined,
    joint_names: [max_mb_joints][8]u8 = undefined,
    sensor_names: [max_mb_sensors][8]u8 = undefined,
    from_text: [max_conn][path_len]u8 = undefined,
    to_text: [max_conn][path_len]u8 = undefined,
    wrench_text: [max_mb_wrenches][path_len]u8 = undefined,
    n_comps: u32 = 0,
    n_ext: u32 = 0,
    n_conn: u32 = 0,
    n_frames: u32 = 0,
    n_joints: u32 = 0,
    n_mb_wrenches: u32 = 0,
    n_mb_sensors: u32 = 0,
    has_mb: bool = false,

    fn spec(self: *const Generated) model.Spec {
        const mb: ?model.MultibodySpec = if (self.has_mb) .{
            .frames = self.frames[0..self.n_frames],
            .joints = self.joints[0..self.n_joints],
            .frame_wrenches = self.mb_wrenches[0..self.n_mb_wrenches],
            .frame_sensors = self.mb_sensors[0..self.n_mb_sensors],
            .gravity_world = .{ .z = 9.80665 },
        } else null;
        return .{
            .components = self.components[0..self.n_comps],
            .externals = self.externals[0..self.n_ext],
            .connections = self.connections[0..self.n_conn],
            .multibody = mb,
        };
    }
};

fn name(buf: []u8, prefix: u8, i: usize) []const u8 {
    return std.fmt.bufPrint(buf, "{c}{d}", .{ prefix, i }) catch unreachable;
}

fn randomComponent(rng: *Rng) model.Component {
    const sane = rng.below(10) != 0;
    const pos = if (sane) rng.range(0.1, 10.0) else rng.range(-5.0, 0.0);
    return switch (rng.below(10)) {
        0 => .{ .air = .{ .fixed = .{
            .density_kg_m3 = pos,
            .speed_of_sound_ms = rng.range(200.0, 400.0),
        } } },
        1 => .{ .gain = .{ .linear = .{ .k = rng.range(-3.0, 3.0) } } },
        2 => .{ .wing = .{ .linear = .{
            .area_m2 = pos,
            .aspect_ratio = rng.range(2.0, 12.0),
            .cl_alpha_per_rad = rng.range(2.0, 7.0),
            .cd0 = rng.range(0.0, 0.1),
            .oswald = rng.range(0.5, 1.0),
            .alpha_stall_rad = rng.range(0.1, 0.5),
        } } },
        3 => .{ .thruster = .{ .linear_decay = .{
            .static_thrust_n = pos,
            .max_speed_ms = rng.range(10.0, 80.0),
            .max_crossflow_ms = rng.range(0.0, 20.0),
        } } },
        4 => .{ .load = .{ .point = .{} } },
        5 => .{ .flow_supply = .{ .apply = .{} } },
        6 => .{ .command = .{ .moment = .{} } },
        7 => .{ .frame_transform = .{ .apply = .{
            .mode = .rotate,
            .pre = base.Quat.identity,
            .post = base.Quat.identity,
        } } },
        8 => .{ .load = .{ .point = .{} } },
        else => .{ .command = .{ .force = .{} } },
    };
}

fn randomPlacement(rng: *Rng) model.Placement {
    if (rng.below(40) == 0) return .{ .position_m = .{ .x = std.math.nan(f64) } };
    return .{
        .position_m = .{
            .x = rng.range(-1.0, 1.0),
            .y = rng.range(-1.0, 1.0),
            .z = rng.range(-1.0, 1.0),
        },
        .attitude_rad = .{
            .x = rng.range(-0.3, 0.3),
            .y = rng.range(-0.3, 0.3),
            .z = rng.range(-1.0, 1.0),
        },
    };
}

fn setJointInitialState(
    joint: *model.MultibodyJointSpec,
    kind: multibody.topology.JointKind,
    rng: *Rng,
) void {
    if (kind == .revolute or kind == .prismatic) {
        joint.axis_child = .{ .y = 1.0 };
        joint.initial_q = &.{0.0};
        joint.initial_u = &.{0.0};
        if (rng.below(12) == 0) joint.initial_q = &.{ 0.0, 0.0 };
        if (rng.below(12) == 0) joint.initial_u = &.{ 0.0, 0.0 };
        if (rng.below(12) == 0) joint.initial_q = &.{std.math.nan(f64)};
        if (rng.below(6) == 0) joint.mode = .prescribed;
        if (rng.below(8) == 0) joint.mode = .free;
        return;
    }
    if (kind == .free) {
        joint.initial_q = &.{ 0, 0, 0, 1, 0, 0, 0 };
        joint.initial_u = &.{ 0, 0, 0, 0, 0, 0 };
        if (rng.below(12) == 0) joint.initial_q = &.{ 0, 0, 0, 0, 0, 0, 0 };
        if (rng.below(12) == 0) joint.initial_u = &.{ 0, 0, 0, 0, 0 };
        if (rng.below(12) == 0) joint.initial_q = &.{ 0, 0, 0, 1, 0, 0 };
    }
}

fn generateMultibody(g: *Generated, rng: *Rng) void {
    g.has_mb = rng.below(6) != 0;
    if (!g.has_mb) return;

    g.n_frames = 2 + rng.below(max_mb_frames - 1);
    for (0..g.n_frames) |i| {
        const nm = name(&g.frame_names[i], 'f', i);
        g.frames[i] = .{ .name = nm };
        if (i > 0 and rng.below(4) != 0) {
            g.frames[i].inertia = .{
                .mass_kg = rng.range(0.5, 20.0),
                .inertia_at_com = .{ .{ 0.2, 0, 0 }, .{ 0, 0.3, 0 }, .{ 0, 0, 0.4 } },
                .com = .{},
            };
        }
    }
    const w = "world";
    @memcpy(g.frame_names[0][0..w.len], w);
    g.frames[0].name = g.frame_names[0][0..w.len];
    g.frames[0].inertia = null;

    g.n_joints = @min(g.n_frames - 1, 1 + rng.below(max_mb_joints));
    for (0..g.n_joints) |i| {
        const child = i + 1;
        const parent = if (i == 0) 0 else rng.below(@intCast(child));
        const kind: multibody.topology.JointKind = if (i == 0 and rng.below(3) != 0)
            .free
        else switch (rng.below(4)) {
            0 => .fixed,
            1 => .revolute,
            2 => .prismatic,
            else => .fixed,
        };
        const mode: multibody.topology.DriveMode = if (kind == .free)
            .free
        else if (kind == .fixed)
            .locked
        else
            .torque_driven;
        var joint: model.MultibodyJointSpec = .{
            .name = name(&g.joint_names[i], 'j', i),
            .kind = kind,
            .mode = mode,
            .parent = g.frames[parent].name,
            .child = g.frames[child].name,
        };
        setJointInitialState(&joint, kind, rng);
        g.joints[i] = joint;
    }

    g.n_mb_sensors = rng.below(max_mb_sensors + 1);
    for (0..g.n_mb_sensors) |i| {
        const frame_idx = 1 + rng.below(@intCast(@max(g.n_frames - 1, 1)));
        g.mb_sensors[i] = .{
            .name = name(&g.sensor_names[i], 's', i),
            .frame = g.frames[@min(frame_idx, g.n_frames - 1)].name,
        };
        if (rng.below(20) == 0) g.mb_sensors[i].frame = "nope";
    }
}

fn generateExternals(g: *Generated, rng: *Rng) void {
    g.n_ext = 1 + rng.below(max_ext);
    for (0..g.n_ext) |i| {
        const def = ext_defs[i];
        const nm = name(&g.ext_names[i], 'e', i);
        g.externals[i] = .{
            .name = nm,
            .dim = def.dim,
            .shape = def.shape,
            .quantity = def.quantity,
            .frame = def.frame,
        };
    }
}

fn generateComponents(g: *Generated, rng: *Rng) void {
    g.n_comps = rng.below(max_comps + 1);
    for (0..g.n_comps) |i| {
        const nm = name(&g.comp_names[i], 'c', i);
        var cs: model.ComponentSpec = .{
            .name = nm,
            .component = randomComponent(rng),
            .placement = randomPlacement(rng),
        };
        if (g.has_mb and g.n_frames > 1 and rng.below(4) != 0) {
            const fi = 1 + rng.below(@intCast(g.n_frames - 1));
            cs.frame = g.frames[fi].name;
        } else if (g.has_mb and rng.below(10) == 0) {
            cs.frame = "missing";
        }
        g.components[i] = cs;
    }
}

fn addConnection(g: *Generated, from: []const u8, to: []const u8, gain: f64) void {
    if (g.n_conn == max_conn) return;
    const i = g.n_conn;
    @memcpy(g.from_text[i][0..from.len], from);
    @memcpy(g.to_text[i][0..to.len], to);
    g.connections[i] = .{
        .from = g.from_text[i][0..from.len],
        .to = g.to_text[i][0..to.len],
        .gain = gain,
    };
    g.n_conn += 1;
}

const Source = struct { text: []const u8, ptype: PortType };

fn pickSource(g: *const Generated, rng: *Rng, want: PortType, out: *[path_len]u8) ?Source {
    const cap = max_ext + max_comps * 4 + max_mb_sensors * 4;
    var texts: [cap][]const u8 = undefined;
    var types: [cap]PortType = undefined;
    var scratch: [cap][path_len]u8 = undefined;
    var n: usize = 0;

    for (g.externals[0..g.n_ext]) |e| {
        texts[n] = e.name;
        types[n] = .{
            .dim = e.dim,
            .shape = e.shape,
            .quantity = e.quantity,
            .frame = e.frame,
        };
        n += 1;
    }
    for (g.components[0..g.n_comps]) |c| {
        for (c.component.signature().outputs) |port| {
            texts[n] = std.fmt.bufPrint(&scratch[n], "{s}.{s}", .{
                c.name, port.name,
            }) catch unreachable;
            types[n] = port.ptype;
            n += 1;
        }
    }
    for (g.mb_sensors[0..g.n_mb_sensors]) |s| {
        const sig = components.frame_sensor.Model.signature;
        for (sig.outputs) |port| {
            texts[n] = std.fmt.bufPrint(&scratch[n], "{s}.{s}", .{
                s.name, port.name,
            }) catch unreachable;
            types[n] = port.ptype;
            n += 1;
        }
    }
    if (n == 0) return null;

    // Prefer compatible; occasionally any.
    const want_compat = rng.below(5) != 0;
    var count: usize = 0;
    for (types[0..n]) |pt| {
        if (!want_compat or components.contract.compatibility(pt, want) == null) count += 1;
    }
    if (count == 0) return null;
    var pick_i = rng.below(@intCast(count));
    for (texts[0..n], types[0..n]) |t, pt| {
        if (want_compat and components.contract.compatibility(pt, want) != null) continue;
        if (pick_i == 0) {
            @memcpy(out[0..t.len], t);
            return .{ .text = out[0..t.len], .ptype = pt };
        }
        pick_i -= 1;
    }
    unreachable;
}

fn wireInputs(g: *Generated, rng: *Rng) void {
    for (g.components[0..g.n_comps]) |c| {
        for (c.component.signature().inputs) |port| {
            const copies: u32 = if (rng.below(8) == 0) 0 else if (rng.below(12) == 0) 2 else 1;
            for (0..copies) |_| {
                var from_buf: [path_len]u8 = undefined;
                var to_buf: [path_len]u8 = undefined;
                const to = std.fmt.bufPrint(&to_buf, "{s}.{s}", .{
                    c.name, port.name,
                }) catch unreachable;
                const src = pickSource(g, rng, port.ptype, &from_buf) orelse continue;
                const gain: f64 = if (rng.below(15) == 0)
                    std.math.nan(f64)
                else if (rng.below(4) == 0)
                    -1.0
                else
                    1.0;
                addConnection(g, src.text, to, gain);
            }
        }
    }
}

fn generateMbWrenches(g: *Generated, rng: *Rng) void {
    if (!g.has_mb or g.n_frames < 2) return;
    g.n_mb_wrenches = rng.below(max_mb_wrenches + 1);
    for (0..g.n_mb_wrenches) |i| {
        const frame_idx = 1 + rng.below(@intCast(g.n_frames - 1));
        // pick a wrench-producing output when possible
        var found = false;
        var tries: usize = 0;
        while (tries < 20) : (tries += 1) {
            if (g.n_comps == 0) break;
            const ci = rng.below(g.n_comps);
            const c = g.components[ci];
            const sig = c.component.signature();
            if (sig.outputs.len == 0) continue;
            const pi = rng.below(@intCast(sig.outputs.len));
            const port = sig.outputs[pi];
            if (port.ptype.shape != .wrench) continue;
            const txt = std.fmt.bufPrint(&g.wrench_text[i], "{s}.{s}", .{
                c.name, port.name,
            }) catch unreachable;
            g.mb_wrenches[i] = .{ .frame = g.frames[frame_idx].name, .from = txt };
            found = true;
            break;
        }
        if (!found) {
            const txt = std.fmt.bufPrint(&g.wrench_text[i], "e{d}", .{0}) catch unreachable;
            g.mb_wrenches[i] = .{ .frame = g.frames[frame_idx].name, .from = txt };
        }
        if (rng.below(15) == 0) g.mb_wrenches[i].frame = "nope";
    }
}

fn addBadPaths(g: *Generated, rng: *Rng) void {
    if (rng.below(6) != 0) return;
    switch (rng.below(5)) {
        0 => addConnection(g, "", "e0", 1.0),
        1 => addConnection(g, "e0.", "e0", 1.0),
        2 => addConnection(g, "missing.port", "e0", 1.0),
        3 => addConnection(g, "e0", "missing.port", 1.0),
        else => addConnection(g, "e0", "c0.nope", 1.0),
    }
}

fn generate(g: *Generated, rng: *Rng) void {
    g.* = .{};
    generateMultibody(g, rng);
    generateExternals(g, rng);
    generateComponents(g, rng);
    generateMbWrenches(g, rng);
    wireInputs(g, rng);
    addBadPaths(g, rng);
}

fn checkPlan(plan: *const model.Plan, rng: *Rng) !void {
    const allocator = std.testing.allocator;
    const n = plan.n_nodes;

    var position: [max_nodes]u32 = undefined;
    var seen: [max_nodes]bool = @splat(false);
    for (plan.order[0..n], 0..) |ni, pos| {
        try std.testing.expect(ni < n and !seen[ni]);
        seen[ni] = true;
        position[ni] = @intCast(pos);
    }

    for (plan.nodes[0..n], 0..) |*node, ni| {
        const sig = node.component.signature();
        try std.testing.expectEqual(sig.inputSlots(), @as(u16, node.n_in));
        try std.testing.expectEqual(sig.outputSlots(), @as(u16, node.n_out));
        for (sig.inputs, 0..) |port, pi| {
            try std.testing.expectEqual(port.ptype.width(), node.inputs[pi].width);
        }
        for (node.inputs[0..sig.inputs.len]) |wiring| {
            for (plan.links[wiring.first..][0..wiring.count]) |link| {
                if (link.source < plan.n_external_slots) continue;
                const producer = producerOf(plan, link.source);
                try std.testing.expect(position[producer] < position[ni]);
            }
        }
    }

    const ws_bytes = model.Workspace.bytesNeeded(plan);
    const ws_storage = try allocator.alignedAlloc(
        u8,
        .fromByteUnits(model.storage_alignment),
        ws_bytes,
    );
    defer allocator.free(ws_storage);
    const ws = model.Workspace.into(plan, ws_storage);

    const x = try allocator.alloc(f64, plan.n_states);
    defer allocator.free(x);
    const dx = try allocator.alloc(f64, plan.n_states);
    defer allocator.free(dx);
    const ext = try allocator.alloc(f64, plan.n_external_slots);
    defer allocator.free(ext);

    const inf = std.math.inf(f64);
    const specials = [_]f64{ std.math.nan(f64), inf, -inf, 1.0e308, -1.0e308, 0.0 };
    for (0..4) |round| {
        for (x) |*v| v.* = if (round == 0) rng.range(-50.0, 50.0) else pick(&specials, rng, round);
        for (ext) |*v| v.* = if (round < 2) rng.range(-20.0, 20.0) else pick(&specials, rng, round);
        _ = plan.rhs(x, ext, ws, dx);
        for (ws.signals[plan.n_external_slots..plan.n_signals]) |v|
            try std.testing.expect(std.math.isFinite(v));
        for (dx) |v| try std.testing.expect(std.math.isFinite(v));
    }
}

fn pick(values: []const f64, rng: *Rng, round: usize) f64 {
    if (rng.below(3) == 0) return rng.range(-10.0, 10.0);
    return values[(rng.below(@intCast(values.len)) + round) % values.len];
}

fn producerOf(plan: *const model.Plan, signal: u16) u32 {
    const offset = signal - plan.n_external_slots;
    for (plan.nodes[0..plan.n_nodes], 0..) |*node, ni| {
        const end = node.out_offset + @as(u16, node.n_out);
        if (offset >= node.out_offset and offset < end) return @intCast(ni);
    }
    unreachable;
}

const ErrorCounts = struct {
    names: [48][]const u8 = undefined,
    counts: [48]u32 = @splat(0),
    len: usize = 0,

    fn add(self: *ErrorCounts, err: anyerror) void {
        const nm = @errorName(err);
        for (self.names[0..self.len], 0..) |known, i| {
            if (std.mem.eql(u8, known, nm)) {
                self.counts[i] += 1;
                return;
            }
        }
        self.names[self.len] = nm;
        self.counts[self.len] = 1;
        self.len += 1;
    }

    fn count(self: *const ErrorCounts, err: anyerror) u32 {
        const nm = @errorName(err);
        for (self.names[0..self.len], 0..) |known, i| {
            if (std.mem.eql(u8, known, nm)) return self.counts[i];
        }
        return 0;
    }
};

fn printSummary(compiled: u32, seen: *const ErrorCounts) void {
    std.debug.print("fuzz: seed=0x{x} iterations={d} compiled={d}\n", .{
        options.seed, options.iterations, compiled,
    });
    for (seen.names[0..seen.len], seen.counts[0..seen.len]) |nm, c| {
        std.debug.print("  {s}: {d}\n", .{ nm, c });
    }
}

// Defensive/structural errors that are hard or impossible to reach with the current bounded
// generator and closed kind set. Keep this list explicit and review when generator changes.
const defensive_unreachable = [_]model.CompileError{
    error.BufferTooSmall,
    error.TooManyComponents,
    error.TooManyExternals,
    error.TooManyConnections,
    error.TooManyStates,
    error.TooManySignals,
    error.TooManyGeneratedNodes,
    error.DuplicateName,
    error.DuplicateMultibodyName,
    error.TooManyMultibodyFrames,
    error.TooManyMultibodyJoints,
    error.TooManyMultibodyStates,
    error.UnknownExternal,
};

test "random architectures: compile is total and plans are sound" {
    const allocator = std.testing.allocator;
    var rng = Rng.init(options.seed);
    var gen: Generated = undefined;
    var compiled: u32 = 0;
    var seen_errors: ErrorCounts = .{};

    for (0..options.iterations) |_| {
        generate(&gen, &rng);
        const spec = gen.spec();
        var diag: model.Diagnostic = .{};
        const storage_a = try allocator.alignedAlloc(
            u8,
            .fromByteUnits(model.storage_alignment),
            model.bytesNeeded(&spec),
        );
        defer allocator.free(storage_a);

        if (model.compileInto(storage_a, &spec, &diag)) |plan_a| {
            compiled += 1;
            try checkPlan(plan_a, &rng);

            var diag_b: model.Diagnostic = .{};
            const storage_b = try allocator.alignedAlloc(
                u8,
                .fromByteUnits(model.storage_alignment),
                model.bytesNeeded(&spec),
            );
            defer allocator.free(storage_b);
            const plan_b = try model.compileInto(storage_b, &spec, &diag_b);
            try std.testing.expectEqual(plan_a.n_nodes, plan_b.n_nodes);
            try std.testing.expectEqual(plan_a.n_links, plan_b.n_links);
            try std.testing.expectEqualSlices(
                u16,
                plan_a.order[0..plan_a.n_nodes],
                plan_b.order[0..plan_b.n_nodes],
            );
        } else |err| {
            seen_errors.add(err);
            if (diag.message().len == 0) {
                std.debug.print("error {s} without a diagnostic\n", .{@errorName(err)});
                return error.MissingDiagnostic;
            }
        }
    }

    if (options.iterations >= 500) {
        try std.testing.expect(compiled > 0);
        for ([_]model.CompileError{
            error.InvalidParameter,
            error.BadPlacement,
            error.BadPath,
            error.UnknownComponent,
            error.UnknownPort,
            error.FrameMismatch,
            error.DimensionMismatch,
            error.InvalidGain,
            error.MultiplyDriven,
            error.UnconnectedInput,
            error.InvalidMultibody,
            error.UnknownMultibodyFrame,
            error.BadMultibodyInitialState,
        }) |expected| {
            if (seen_errors.count(expected) == 0) {
                std.debug.print("fuzzer never produced {s}\n", .{@errorName(expected)});
                return error.CoverageGap;
            }
        }
    }
    for (defensive_unreachable) |e| {
        if (seen_errors.count(e) != 0) {
            std.debug.print("defensive error unexpectedly reachable: {s}\n", .{@errorName(e)});
            return error.UnexpectedCoverage;
        }
    }
    if (options.verbose) printSummary(compiled, &seen_errors);
}
