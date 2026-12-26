// GPU granular particle simulation (Phase 2 — DX12 FXC SM 5.0 & Vulkan compatible).
// Uses at most 4 read_write storage buffers in any compute entry point.

const KIND_GRAVEL: u32 = 0u;
const KIND_SOIL: u32 = 1u;
const KIND_MUD_CLUMP: u32 = 2u;
const KIND_SNOW_CHUNK: u32 = 3u;
const KIND_SNOW_POWDER: u32 = 4u;
const KIND_WATER_DROP: u32 = 5u;
const KIND_GRASS_LEAF: u32 = 6u;
const KIND_SPARK: u32 = 7u;
const KIND_GLASS_SHARD: u32 = 8u;
const KIND_PAINT_CHIP: u32 = 9u;
const KIND_MUD_WATER_DROP: u32 = 10u;

const FLAG_ALLOW_LENS_SPLASH: u32 = 2u;

struct GpuParticle {
    pos_age: vec4<f32>,
    vel_life: vec4<f32>,
    color_temp: vec4<f32>,
    meta_rot: vec4<f32>,
};

struct GpuSpawnEmitter {
    pos_count: vec4<f32>,
    vel_spread: vec4<f32>,
    dir_radius: vec4<f32>,
    color_alpha: vec4<f32>,
    params_a: vec4<f32>,
    params_b: vec4<f32>,
};

struct ParticleSimUniforms {
    dt_time_flags: vec4<f32>,
    counts: vec4<u32>,
    height_ring: vec4<f32>,
    wind_gravity: vec4<f32>,
    camera_pos_rad: vec4<f32>,
    camera_right: vec4<f32>,
    camera_up: vec4<f32>,
    camera_fwd: vec4<f32>,
    car_inv_mat: mat4x4<f32>,
    car_fwd_mat: mat4x4<f32>,
    car_vel_speed: vec4<f32>,
    car_box_center: vec4<f32>,
    car_box_half: vec4<f32>,
    wheels: array<vec4<f32>, 4>,
    wake_pos_speed: array<vec4<f32>, 16>,
    wake_fwd_age: array<vec4<f32>, 16>,
    obs_a: array<vec4<f32>, 16>,
    obs_b: array<vec4<f32>, 16>,
};

struct IndirectSlot {
    index_count: u32,
    instance_count: atomic<u32>,
    first_index: u32,
    base_vertex: i32,
    first_instance: u32,
    pad0: u32,
    pad1: u32,
    pad2: u32,
};

struct LensSplash {
    uv_age: vec4<f32>,
    color_radius: vec4<f32>,
};

struct LensSplashBuffer {
    cursor: atomic<u32>,
    pad0: u32,
    pad1: u32,
    pad2: u32,
    splashes: array<LensSplash, 16>,
};

// Spawn pass bindings (1 UAV total)
@group(0) @binding(0)
var<uniform> u_sim: ParticleSimUniforms;

@group(1) @binding(0)
var<storage, read> emitters: array<GpuSpawnEmitter>;
@group(1) @binding(1)
var<storage, read_write> spawn_particles: array<GpuParticle>;

// Sim / Clear / Reset pass bindings (4 UAVs total: u0..u3)
@group(2) @binding(0)
var<storage, read_write> sim_particles: array<GpuParticle>;
@group(2) @binding(1)
var<storage, read_write> alive_lists: array<u32>;
@group(2) @binding(2)
var<storage, read_write> indirect_args: array<IndirectSlot>;
@group(2) @binding(3)
var<storage, read_write> lens_splashes: LensSplashBuffer;
@group(2) @binding(4)
var t_height_ring: texture_2d<f32>;
@group(2) @binding(5)
var s_height_ring: sampler;

fn pcg32_next(state: ptr<function, u32>) -> u32 {
    let old = *state;
    *state = old * 747796405u + 2891336453u;
    let shifted = ((old >> ((old >> 28u) + 4u)) ^ old) * 277803737u;
    return (shifted >> 22u) ^ shifted;
}

fn rand01(state: ptr<function, u32>) -> f32 {
    return f32(pcg32_next(state)) * (1.0 / 4294967296.0);
}

fn rand_range(state: ptr<function, u32>, lo: f32, hi: f32) -> f32 {
    return lo + (hi - lo) * rand01(state);
}

fn rand_unit(state: ptr<function, u32>) -> vec3<f32> {
    let z = rand01(state) * 2.0 - 1.0;
    let phi = rand01(state) * 6.28318530718;
    let r = sqrt(max(1.0 - z * z, 0.0));
    return vec3<f32>(r * cos(phi), z, r * sin(phi));
}

fn smootherstep_f(e0: f32, e1: f32, x: f32) -> f32 {
    let t = clamp((x - e0) / max(e1 - e0, 1e-5), 0.0, 1.0);
    return t * t * t * (t * (t * 6.0 - 15.0) + 10.0);
}

fn is_translucent_kind(kind: u32) -> bool {
    return kind == KIND_SNOW_POWDER
        || kind == KIND_WATER_DROP
        || kind == KIND_SPARK
        || kind == KIND_MUD_WATER_DROP;
}

fn make_basis(axis: vec3<f32>) -> mat3x3<f32> {
    let up = safe_axis(axis);
    var ref_v = vec3<f32>(0.0, 1.0, 0.0);
    if (abs(up.y) > 0.92) {
        ref_v = vec3<f32>(1.0, 0.0, 0.0);
    }
    let right = safe_axis(cross(ref_v, up));
    let fwd = cross(up, right);
    return mat3x3<f32>(right, up, fwd);
}

fn safe_axis(v: vec3<f32>) -> vec3<f32> {
    let len_sq = dot(v, v);
    if (len_sq <= 1e-10) {
        return vec3<f32>(0.0, 1.0, 0.0);
    }
    return v * inverseSqrt(len_sq);
}

fn init_indirect_slot(slot: u32, idx_count: u32, first_idx: u32) {
    indirect_args[slot].index_count = idx_count;
    atomicStore(&indirect_args[slot].instance_count, 0u);
    indirect_args[slot].first_index = first_idx;
    indirect_args[slot].base_vertex = 0;
    indirect_args[slot].first_instance = 0u;
    indirect_args[slot].pad0 = 0u;
    indirect_args[slot].pad1 = 0u;
    indirect_args[slot].pad2 = 0u;
}

@compute @workgroup_size(64)
fn cs_particle_reset(@builtin(global_invocation_id) gid: vec3<u32>) {
    let idx = gid.x;
    let max_p = u_sim.counts.x;
    if (idx < max_p) {
        sim_particles[idx].pos_age = vec4<f32>(0.0, -1000.0, 0.0, 1.0);
        sim_particles[idx].vel_life = vec4<f32>(0.0, 0.0, 0.0, 0.0);
        sim_particles[idx].color_temp = vec4<f32>(0.0);
        sim_particles[idx].meta_rot = vec4<f32>(0.0);
    }
    if (idx == 0u) {
        init_indirect_slot(0u, 24u, 0u);
        init_indirect_slot(1u, 6u, 24u);
        init_indirect_slot(2u, 24u, 0u);
        atomicStore(&lens_splashes.cursor, 0u);
        lens_splashes.pad0 = 0u;
        lens_splashes.pad1 = 0u;
        lens_splashes.pad2 = 0u;
    }
    if (idx < 16u) {
        lens_splashes.splashes[idx].uv_age = vec4<f32>(-10.0, -10.0, 0.0, 0.0);
        lens_splashes.splashes[idx].color_radius = vec4<f32>(0.0);
    }
}

@compute @workgroup_size(16)
fn cs_particle_clear_args(@builtin(global_invocation_id) gid: vec3<u32>) {
    let idx = gid.x;
    if (idx == 0u) {
        init_indirect_slot(0u, 24u, 0u);
        init_indirect_slot(1u, 6u, 24u);
        init_indirect_slot(2u, 24u, 0u);
    }
    if (idx < 16u) {
        let dt = u_sim.dt_time_flags.x;
        let is_cockpit = u_sim.camera_fwd.w > 0.5;
        var sp = lens_splashes.splashes[idx];
        if (is_cockpit) {
            sp.uv_age.w = 0.0;
        } else if (sp.uv_age.w > 0.0) {
            let new_age = sp.uv_age.z + dt;
            if (new_age >= sp.uv_age.w) {
                sp.uv_age.w = 0.0;
            } else {
                sp.uv_age.z = new_age;
                let luma = dot(sp.color_radius.rgb, vec3<f32>(0.2126, 0.7152, 0.0722));
                // Water droplets slide faster down the lens than sticky mud blobs.
                let slide = select(0.012, 0.055, luma > 0.42);
                sp.uv_age.y += slide * dt * (0.4 + 0.6 * (new_age / max(sp.uv_age.w, 0.01)));
            }
        }
        lens_splashes.splashes[idx] = sp;
    }
}

@compute @workgroup_size(64)
fn cs_particle_spawn(
    @builtin(workgroup_id) wid: vec3<u32>,
    @builtin(local_invocation_id) lid: vec3<u32>,
) {
    let em_idx = wid.x;
    if (em_idx >= u_sim.counts.y) {
        return;
    }
    let max_p = u_sim.counts.x;
    if (max_p == 0u) {
        return;
    }
    let em = emitters[em_idx];
    let count = bitcast<u32>(em.pos_count.w);
    if (lid.x >= count) {
        return;
    }

    let cursor_start = bitcast<u32>(em.params_b.x);
    let packed_base = bitcast<u32>(em.params_b.y);
    let drag_coeff = em.params_b.z;
    let seed_base = bitcast<u32>(em.params_b.w);

    var rng = seed_base ^ ((em_idx + 1u) * 73856093u) ^ ((lid.x + 1u) * 19349663u);
    let _warm = pcg32_next(&rng);

    let kind = packed_base & 0xFu;
    let p_seed = pcg32_next(&rng) & 0xFFFu;
    let packed_meta = (packed_base & 0xFFFFFu) | (p_seed << 20u);

    let origin = em.pos_count.xyz;
    let base_vel = em.vel_spread.xyz;
    let vel_spread = em.vel_spread.w;
    let axis = safe_axis(em.dir_radius.xyz);
    let pos_radius = em.dir_radius.w;

    let basis = make_basis(axis);
    let r_off = rand_unit(&rng) * (pos_radius * sqrt(rand01(&rng)));
    let pos = origin + r_off;

    // Velocity spread biased slightly around the emitter axis.
    let raw_jitter = rand_unit(&rng);
    var v_jit = (basis[0] * raw_jitter.x + basis[1] * (raw_jitter.y * 0.65) + basis[2] * raw_jitter.z)
        * (vel_spread * (0.25 + 0.75 * rand01(&rng)));
    if (kind != KIND_SPARK && kind != KIND_GLASS_SHARD && kind != KIND_PAINT_CHIP) {
        v_jit.y *= 0.45;
    }
    let vel = base_vel + v_jit;

    let size = rand_range(&rng, em.params_a.x, em.params_a.y);
    let life = max(rand_range(&rng, em.params_a.z, em.params_a.w), 0.05);
    let rot = rand01(&rng) * 6.28318530718;

    // Slight per-grain brightness variation so gravel/mud isn't uniform.
    let shade = rand_range(&rng, 0.80, 1.16);
    var col_temp = em.color_alpha;
    if (kind != KIND_SPARK) {
        col_temp = vec4<f32>(em.color_alpha.rgb * shade, em.color_alpha.w);
    } else {
        col_temp.w = em.color_alpha.w * rand_range(&rng, 0.88, 1.08);
    }

    let slot = (cursor_start + lid.x) % max_p;
    var p: GpuParticle;
    p.pos_age = vec4<f32>(pos, 0.0);
    p.vel_life = vec4<f32>(vel, life);
    p.color_temp = col_temp;
    p.meta_rot = vec4<f32>(size, rot, bitcast<f32>(packed_meta), drag_coeff);
    spawn_particles[slot] = p;
}

fn sd_round_box(p: vec3<f32>, half_e: vec3<f32>, rad: f32) -> f32 {
    let q = abs(p) - half_e + vec3<f32>(rad);
    return length(max(q, vec3<f32>(0.0))) + min(max(q.x, max(q.y, q.z)), 0.0) - rad;
}

fn sd_wheel_cyl(p: vec3<f32>, hub: vec3<f32>, radius: f32, half_width: f32) -> f32 {
    let rel = p - hub;
    let d_rad = length(rel.yz) - radius;
    let d_ax = abs(rel.x) - half_width;
    return length(max(vec2<f32>(d_rad, d_ax), vec2<f32>(0.0))) + min(max(d_rad, d_ax), 0.0);
}

fn sd_mudflap(p: vec3<f32>, hub: vec3<f32>, radius: f32) -> f32 {
    let flap_center = vec3<f32>(hub.x, hub.y - radius * 0.14, hub.z - radius * 1.18);
    let flap_half = vec3<f32>(0.21, radius * 0.62, 0.035);
    return sd_round_box(p - flap_center, flap_half, 0.015);
}

fn sd_vehicle_local(p: vec3<f32>) -> f32 {
    var d = sd_round_box(p - u_sim.car_box_center.xyz, u_sim.car_box_half.xyz, u_sim.car_box_center.w);
    let do_flaps = u_sim.car_box_half.w > 0.5;
    for (var i = 0u; i < 4u; i = i + 1u) {
        let w = u_sim.wheels[i];
        d = min(d, sd_wheel_cyl(p, w.xyz, w.w, 0.14));
        if (do_flaps) {
            d = min(d, sd_mudflap(p, w.xyz, w.w));
        }
    }
    return d;
}

fn sd_vehicle_normal(p: vec3<f32>) -> vec3<f32> {
    let eps = 0.035;
    let dx = sd_vehicle_local(p + vec3<f32>(eps, 0.0, 0.0)) - sd_vehicle_local(p - vec3<f32>(eps, 0.0, 0.0));
    let dy = sd_vehicle_local(p + vec3<f32>(0.0, eps, 0.0)) - sd_vehicle_local(p - vec3<f32>(0.0, eps, 0.0));
    let dz = sd_vehicle_local(p + vec3<f32>(0.0, 0.0, eps)) - sd_vehicle_local(p - vec3<f32>(0.0, 0.0, eps));
    return safe_axis(vec3<f32>(dx, dy, dz));
}

fn sample_wake_accel(pos: vec3<f32>, ground_y: f32) -> vec3<f32> {
    let count = u_sim.counts.z;
    if (count == 0u) {
        return vec3<f32>(0.0);
    }
    var best_idx = 0u;
    var best_d2 = 1e9;
    var found = false;
    for (var i = 0u; i < count; i = i + 1u) {
        let n_age = u_sim.wake_fwd_age[i].w;
        if (n_age > 2.2) {
            continue;
        }
        let d_vec = pos - u_sim.wake_pos_speed[i].xyz;
        let d2 = dot(d_vec, d_vec);
        if (d2 < best_d2) {
            best_d2 = d2;
            best_idx = i;
            found = true;
        }
    }
    if (!found) {
        return vec3<f32>(0.0);
    }
    let n_pos = u_sim.wake_pos_speed[best_idx].xyz;
    let n_spd = u_sim.wake_pos_speed[best_idx].w;
    if (n_spd <= 5.5) {
        return vec3<f32>(0.0);
    }
    let n_fwd = u_sim.wake_fwd_age[best_idx].xyz;
    let n_age = u_sim.wake_fwd_age[best_idx].w;
    let n_right = -cross(vec3<f32>(0.0, 1.0, 0.0), n_fwd);

    let rel = pos - n_pos;
    let x_lat = dot(rel, n_right);
    let y_up = rel.y;
    let z_along = dot(rel, n_fwd);

    let max_r = 2.6 + n_age * 1.15;
    let radial = sqrt(x_lat * x_lat + y_up * y_up);
    if (radial > max_r || abs(z_along) > 3.2) {
        return vec3<f32>(0.0);
    }

    let v_excess = clamp((n_spd - 5.5) / 22.0, 0.0, 1.8);
    let v2 = v_excess * v_excess;
    let age_decay = exp(-n_age * 1.35);
    let radial_env = 1.0 - smootherstep_f(0.4, max_r, radial);
    let strength = v2 * age_decay * radial_env;
    if (strength <= 1e-4) {
        return vec3<f32>(0.0);
    }

    let h_above = max(pos.y - ground_y, 0.0);
    let ceiling_fade = 1.0 - smootherstep_f(1.15, 1.85, h_above);

    let near_tail = exp(-n_age * 3.2);
    let center_suction = exp(-((x_lat / 1.10) * (x_lat / 1.10) + ((y_up - 0.12) / 0.85) * ((y_up - 0.12) / 0.85)));
    let suction_s = v2 * near_tail * center_suction;
    let suction = n_fwd * (n_spd * 0.28 * suction_s * 2.2) + vec3<f32>(0.0, 1.85 * suction_s * ceiling_fade, 0.0);

    let core_r2 = 0.36;
    let gamma = min(2.8 * strength, 5.5);
    var vx_lat = 0.0;
    var vy = 0.0;
    for (var s = 0u; s < 2u; s = s + 1u) {
        let cx = select(-0.78, 0.78, s == 0u);
        let sign_v = select(-1.0, 1.0, s == 0u);
        let dx = x_lat - cx;
        let dy = y_up - 0.28;
        let r2 = dx * dx + dy * dy + core_r2;
        let factor = sign_v * gamma / r2;
        vx_lat += dy * factor;
        vy += -dx * factor;
    }
    let vy_c = select(max(vy, -3.0), min(vy, 2.6) * ceiling_fade, vy > 0.0);
    let vortex = n_right * clamp(vx_lat, -4.5, 4.5) + vec3<f32>(0.0, vy_c, 0.0);
    return suction + vortex * 1.15;
}

fn apply_bounce(
    vel: ptr<function, vec3<f32>>,
    pos: ptr<function, vec3<f32>>,
    age: ptr<function, f32>,
    life: f32,
    hit_pt: vec3<f32>,
    hit_n: vec3<f32>,
    surf_vel: vec3<f32>,
    radius: f32,
    kind: u32,
    restitution: f32,
    is_ground: bool,
) {
    let rel = *vel - surf_vel;
    let vn = dot(rel, hit_n);
    if (vn >= 0.0) {
        return;
    }
    if (kind == KIND_WATER_DROP || kind == KIND_MUD_WATER_DROP) {
        if (is_ground) {
            *age = life;
        } else {
            let tang = rel - hit_n * vn;
            *vel = surf_vel + tang * 0.65 - hit_n * (vn * 0.12);
            *pos = hit_pt + hit_n * (radius + 0.005);
        }
        return;
    }
    if (kind == KIND_MUD_CLUMP) {
        // Mud clumps splat and stick instead of bouncing like marbles.
        let tang = rel - hit_n * vn;
        *vel = surf_vel + tang * (select(0.45, 0.16, is_ground)) - hit_n * (vn * restitution);
        *pos = hit_pt + hit_n * (radius * 0.65);
        if (is_ground && *age > 0.14) {
            *age = max(*age, life * 0.72);
        }
        return;
    }
    if (kind == KIND_SNOW_CHUNK || kind == KIND_SNOW_POWDER) {
        let tang = rel - hit_n * vn;
        *vel = surf_vel + tang * 0.38 - hit_n * (vn * min(restitution, 0.16));
        *pos = hit_pt + hit_n * radius;
        if (is_ground && abs(vn) < 1.0 && *age > 0.18) {
            *age = max(*age, life * 0.78);
        }
        return;
    }
    // Gravel, soil, glass, paint, sparks: crisp elastic/semi-elastic bounce.
    let min_thresh = select(0.55, 0.35, kind == KIND_SPARK);
    if (is_ground && -vn < min_thresh && *age > 0.18) {
        *age = life;
        return;
    }
    let tang = rel - hit_n * vn;
    let friction = select(0.58, 0.74, kind == KIND_SPARK);
    *vel = surf_vel + tang * friction - hit_n * (vn * restitution);
    *pos = hit_pt + hit_n * (radius + 0.006);
}

fn try_record_lens_splash(pos: vec3<f32>, kind: u32, col_rgb: vec3<f32>, radius_m: f32) {
    let allow = (bitcast<u32>(u_sim.dt_time_flags.w) & FLAG_ALLOW_LENS_SPLASH) != 0u;
    if (!allow || u_sim.camera_fwd.w > 0.5) {
        return;
    }
    if (kind != KIND_WATER_DROP && kind != KIND_MUD_WATER_DROP && kind != KIND_MUD_CLUMP) {
        return;
    }
    let to_p = pos - u_sim.camera_pos_rad.xyz;
    let hit_r = u_sim.camera_pos_rad.w;
    if (dot(to_p, to_p) > hit_r * hit_r) {
        return;
    }
    let forward = u_sim.camera_fwd.xyz;
    let z = dot(to_p, forward);
    if (z <= 0.02) {
        return;
    }
    let right = u_sim.camera_right.xyz;
    let up = u_sim.camera_up.xyz;
    let aspect = max(u_sim.camera_right.w, 0.5);
    let tan_half = max(u_sim.camera_up.w, 0.1);
    let ndc_x = dot(to_p, right) / (z * tan_half * aspect);
    let ndc_y = dot(to_p, up) / (z * tan_half);
    if (abs(ndc_x) > 0.96 || abs(ndc_y) > 0.96) {
        return;
    }
    let u = ndc_x * 0.5 + 0.5;
    let v = 0.5 - ndc_y * 0.5;
    let slot = atomicAdd(&lens_splashes.cursor, 1u) & 15u;
    let is_mud = kind == KIND_MUD_CLUMP;
    let is_mud_water = kind == KIND_MUD_WATER_DROP;
    var sp_col = vec3<f32>(0.85, 0.92, 0.98);
    var max_life = 1.65;
    var sp_rad = clamp(0.028 + radius_m * 0.55, 0.026, 0.068);
    if (is_mud) {
        sp_col = clamp(col_rgb * 0.65, vec3<f32>(0.04, 0.03, 0.02), vec3<f32>(0.24, 0.16, 0.10));
        max_life = 3.2;
        sp_rad = clamp(0.045 + radius_m * 0.95, 0.045, 0.095);
    } else if (is_mud_water) {
        sp_col = clamp(mix(col_rgb, vec3<f32>(0.36, 0.27, 0.18), 0.55), vec3<f32>(0.10), vec3<f32>(0.42));
        max_life = 2.2;
        sp_rad = clamp(0.032 + radius_m * 0.65, 0.030, 0.072);
    }
    lens_splashes.splashes[slot].uv_age = vec4<f32>(u, v, 0.0, max_life);
    lens_splashes.splashes[slot].color_radius = vec4<f32>(sp_col, sp_rad);
}

@compute @workgroup_size(64)
fn cs_particle_sim(@builtin(global_invocation_id) gid: vec3<u32>) {
    let idx = gid.x;
    let max_p = u_sim.counts.x;
    if (idx >= max_p) {
        return;
    }
    var p = sim_particles[idx];
    var age = p.pos_age.w;
    let life = p.vel_life.w;
    if (life <= 0.0 || age >= life) {
        return;
    }
    let dt = u_sim.dt_time_flags.x;
    if (dt <= 0.0) {
        return;
    }

    age += dt;
    if (age >= life) {
        p.pos_age.w = life;
        p.vel_life.w = 0.0;
        sim_particles[idx] = p;
        return;
    }

    let packed = bitcast<u32>(p.meta_rot.z);
    let kind = packed & 0xFu;
    let restitution = f32((packed >> 4u) & 0xFFu) * (1.0 / 255.0);
    let wake_coupling = f32((packed >> 12u) & 0xFFu) * (2.0 / 255.0);
    let radius = max(p.meta_rot.x, 0.002);
    let drag_coeff = max(p.meta_rot.w, 0.0);

    var pos = p.pos_age.xyz;
    var vel = p.vel_life.xyz;
    var rot = p.meta_rot.y;

    // Sample local TerrainHeightRing (96m x 96m toroidal heightmap).
    let ring_cx = u_sim.height_ring.x;
    let ring_cz = u_sim.height_ring.y;
    let ring_span = max(u_sim.height_ring.z, 16.0);
    let ring_base_y = u_sim.height_ring.w;
    let inside_ring = abs(pos.x - ring_cx) < ring_span * 0.48
        && abs(pos.z - ring_cz) < ring_span * 0.48;
    var ground_h = -1e6;
    var ground_n = vec3<f32>(0.0, 1.0, 0.0);
    if (inside_ring) {
        let uv = fract(pos.xz / ring_span);
        let tex = textureSampleLevel(t_height_ring, s_height_ring, uv, 0.0);
        ground_h = ring_base_y + tex.r;
        let nx = clamp(tex.g, -0.98, 0.98);
        let nz = clamp(tex.b, -0.98, 0.98);
        let ny = sqrt(max(1.0 - nx * nx - nz * nz, 0.01));
        ground_n = safe_axis(vec3<f32>(nx, ny, nz));
    }

    // Gravity + air drag + aerodynamic wake (weighted by wake_coupling ~ 1/mass).
    let grav_scale = select(1.0, 0.42, kind == KIND_SNOW_POWDER);
    vel.y -= u_sim.wind_gravity.w * grav_scale * dt;

    let wind = u_sim.wind_gravity.xyz;
    let rel_air = vel - wind;
    vel -= rel_air * min(drag_coeff * dt, 0.85);

    if (wake_coupling > 0.01) {
        let ref_gy = select(pos.y - 0.5, ground_h, inside_ring);
        let wake_acc = sample_wake_accel(pos, ref_gy);
        vel += wake_acc * (wake_coupling * dt);
    }

    pos += vel * dt;

    // Spin in flight proportional to speed.
    let spd = length(vel);
    let spin_sign = select(-1.0, 1.0, ((packed >> 20u) & 1u) == 0u);
    rot += spin_sign * clamp(spd * 0.95, 1.5, 14.0) * dt;

    // 1. Terrain collision from toroidal TerrainHeightRing (short grace window so wheel ejections clear the patch).
    if (age > 0.05 && inside_ring && pos.y - radius <= ground_h && ground_h > -900.0) {
        let hit_pt = vec3<f32>(pos.x, ground_h, pos.z);
        apply_bounce(&vel, &pos, &age, life, hit_pt, ground_n, vec3<f32>(0.0), radius, kind, restitution, true);
    }

    // 2. Analytic vehicle SDF + 4 wheels + 4 mudflap planes (skip right after tire spawn).
    if (age > 0.05) {
        let p_local = (u_sim.car_inv_mat * vec4<f32>(pos, 1.0)).xyz;
        if (abs(p_local.x) < 1.5 && abs(p_local.y) < 1.4 && abs(p_local.z) < 2.6) {
            let sd = sd_vehicle_local(p_local);
            if (sd < radius) {
                let n_local = sd_vehicle_normal(p_local);
                let n_world = safe_axis((u_sim.car_fwd_mat * vec4<f32>(n_local, 0.0)).xyz);
                let hit_local = p_local - n_local * sd;
                let hit_world = (u_sim.car_fwd_mat * vec4<f32>(hit_local, 1.0)).xyz;
                apply_bounce(&vel, &pos, &age, life, hit_world, n_world, u_sim.car_vel_speed.xyz, radius, kind, restitution, false);
            }
        }
    }

    // 3. Nearby scenery obstacles (capsules & boxes from obstacles.rs).
    let obs_count = u_sim.counts.w;
    for (var i = 0u; i < obs_count; i = i + 1u) {
        let oa = u_sim.obs_a[i];
        let ob = u_sim.obs_b[i];
        if (oa.w > 0.0) {
            // Vertical/tilted capsule: base=oa.xyz, radius=oa.w, top=ob.xyz, rest=ob.w
            let ab = ob.xyz - oa.xyz;
            let ab2 = max(dot(ab, ab), 1e-5);
            let t = clamp(dot(pos - oa.xyz, ab) / ab2, 0.0, 1.0);
            let closest = oa.xyz + ab * t;
            let diff = pos - closest;
            let d = length(diff);
            if (d < oa.w + radius) {
                let n = safe_axis(diff);
                let hit_pt = closest + n * oa.w;
                apply_bounce(&vel, &pos, &age, life, hit_pt, n, vec3<f32>(0.0), radius, kind, min(restitution, ob.w), false);
            }
        } else {
            // AABB: center=oa.xyz, half=ob.xyz, rest=ob.w
            let rel = pos - oa.xyz;
            let half_e = ob.xyz;
            let q = abs(rel) - half_e;
            let outside = max(q, vec3<f32>(0.0));
            let d_out = length(outside);
            if (d_out < radius) {
                var n = vec3<f32>(0.0, 1.0, 0.0);
                if (d_out > 1e-4) {
                    n = sign(rel) * safe_axis(outside);
                } else {
                    if (q.x > q.y && q.x > q.z) {
                        n = vec3<f32>(sign(rel.x), 0.0, 0.0);
                    } else if (q.z > q.y) {
                        n = vec3<f32>(0.0, 0.0, sign(rel.z));
                    } else {
                        n = vec3<f32>(0.0, sign(rel.y), 0.0);
                    }
                }
                let clamped = clamp(rel, -half_e, half_e) + oa.xyz;
                apply_bounce(&vel, &pos, &age, life, clamped, n, vec3<f32>(0.0), radius, kind, min(restitution, ob.w), false);
            }
        }
    }

    // 4. Camera lens impact check (exterior only).
    try_record_lens_splash(pos, kind, p.color_temp.rgb, radius);

    // 5. Spark blackbody cooling curve: 3000K -> 1800K -> 900K.
    if (kind == KIND_SPARK) {
        let t_norm = clamp(age / max(life, 0.05), 0.0, 1.0);
        let cool_rate = mix(3400.0, 1900.0, t_norm);
        p.color_temp.w = max(p.color_temp.w - cool_rate * dt, 750.0);
    }

    p.pos_age = vec4<f32>(pos, age);
    p.vel_life = vec4<f32>(vel, life);
    p.meta_rot.y = rot;
    sim_particles[idx] = p;

    // Atomic compaction into single partitioned alive_lists buffer.
    if (age < life) {
        if (is_translucent_kind(kind)) {
            let out_idx = atomicAdd(&indirect_args[1u].instance_count, 1u);
            if (out_idx < max_p) {
                alive_lists[max_p + out_idx] = idx;
            }
        } else {
            let out_idx = atomicAdd(&indirect_args[0u].instance_count, 1u);
            if (out_idx < max_p) {
                alive_lists[out_idx] = idx;
            }
            // Mirror LOD: every 4th opaque grain or larger clods/shards.
            if ((idx & 3u) == 0u || radius >= 0.018) {
                let m_idx = atomicAdd(&indirect_args[2u].instance_count, 1u);
                if (m_idx < max_p) {
                    alive_lists[max_p * 2u + m_idx] = idx;
                }
            }
        }
    }
}
