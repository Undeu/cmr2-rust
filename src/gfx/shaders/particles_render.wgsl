// #include "common_pass_uniforms.wgsl"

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

struct GpuParticle {
    pos_age: vec4<f32>,
    vel_life: vec4<f32>,
    color_temp: vec4<f32>,
    meta_rot: vec4<f32>,
};

struct ParticleRenderUniforms {
    // x = list_offset, y = max_particles, z = pass_mode (0=opaque, 1=translucent, 2=mirror_lod), w = viewport_h_px
    params: vec4<u32>,
};

@group(0) @binding(0)
var<uniform> u_pass: PassUniforms;
@group(0) @binding(1)
var t_shadow: texture_depth_2d_array;
@group(0) @binding(2)
var s_shadow: sampler_comparison;
@group(0) @binding(3)
var t_sky_lut: texture_2d<f32>;
@group(0) @binding(4)
var s_sky_lut: sampler;

@group(1) @binding(0)
var<storage, read> particles: array<GpuParticle>;
@group(1) @binding(1)
var<storage, read> alive_lists: array<u32>;
@group(1) @binding(2)
var<uniform> u_render: ParticleRenderUniforms;

// #include "common_effects_preamble.wgsl"
// #include "common_shadows.wgsl"
// #include "common_effects_lights.wgsl"

fn hash_u32(v: u32) -> f32 {
    var x = v;
    x = ((x >> 16u) ^ x) * 0x45d9f3bu;
    x = ((x >> 16u) ^ x) * 0x45d9f3bu;
    x = (x >> 16u) ^ x;
    return f32(x & 0xFFFFu) * (1.0 / 65535.0);
}

fn rotate_axis_angle(p: vec3<f32>, axis: vec3<f32>, angle: f32) -> vec3<f32> {
    let c = cos(angle);
    let s = sin(angle);
    return p * c + cross(axis, p) * s + axis * (dot(axis, p) * (1.0 - c));
}

fn blackbody_radiance(kelvin: f32) -> vec3<f32> {
    let k = clamp(kelvin, 750.0, 3800.0);
    // Smooth perceptual fit mapping 3000K->white-yellow, 1800K->orange, 900K->deep ember red.
    let t = clamp((k - 850.0) / 2350.0, 0.0, 1.0);
    let col = mix(
        vec3<f32>(1.0, 0.14, 0.015),
        mix(
            vec3<f32>(1.0, 0.48, 0.08),
            vec3<f32>(1.0, 0.88, 0.62),
            smoothstep(0.32, 1.0, t),
        ),
        smoothstep(0.0, 0.48, t),
    );
    // Stefan-Boltzmann inspired HDR scaling (crisp golden-white sparks with tasteful bloom).
    let intensity = mix(0.65, 16.5, pow(t, 2.2));
    return col * intensity;
}

fn octa_corner(vid: u32) -> vec3<f32> {
    // 8 CCW triangular faces of an octahedron (24 unshared vertices for crisp faceted normals).
    let face = vid / 3u;
    let c = vid % 3u;
    let p_px = vec3<f32>(1.0, 0.0, 0.0);
    let p_nx = vec3<f32>(-1.0, 0.0, 0.0);
    let p_py = vec3<f32>(0.0, 1.0, 0.0);
    let p_ny = vec3<f32>(0.0, -1.0, 0.0);
    let p_pz = vec3<f32>(0.0, 0.0, 1.0);
    let p_nz = vec3<f32>(0.0, 0.0, -1.0);
    switch (face) {
        case 0u: { return select(select(p_px, p_py, c == 1u), p_pz, c == 2u); }
        case 1u: { return select(select(p_pz, p_py, c == 1u), p_nx, c == 2u); }
        case 2u: { return select(select(p_nx, p_py, c == 1u), p_nz, c == 2u); }
        case 3u: { return select(select(p_nz, p_py, c == 1u), p_px, c == 2u); }
        case 4u: { return select(select(p_pz, p_ny, c == 1u), p_px, c == 2u); }
        case 5u: { return select(select(p_nx, p_ny, c == 1u), p_pz, c == 2u); }
        case 6u: { return select(select(p_nz, p_ny, c == 1u), p_nx, c == 2u); }
        default: { return select(select(p_px, p_ny, c == 1u), p_nz, c == 2u); }
    }
}

fn deform_grain(v: vec3<f32>, kind: u32, seed: u32) -> vec3<f32> {
    let sx = 0.72 + 0.56 * hash_u32(seed ^ 0x1A2Bu);
    let sy = 0.68 + 0.62 * hash_u32(seed ^ 0x3C4Du);
    let sz = 0.72 + 0.56 * hash_u32(seed ^ 0x5E6Fu);
    var shape = vec3<f32>(v.x * sx, v.y * sy, v.z * sz);
    if (kind == KIND_MUD_CLUMP) {
        // Chunky, bumpy heavy mud clod.
        let bump = 0.85 + 0.45 * hash_u32(seed + u32(v.x > 0.0) * 17u + u32(v.y > 0.0) * 31u + u32(v.z > 0.0) * 53u);
        shape *= bump * vec3<f32>(1.10, 0.90, 1.05);
    } else if (kind == KIND_GLASS_SHARD || kind == KIND_PAINT_CHIP || kind == KIND_GRASS_LEAF) {
        // Flat shard / flake / leaf blade silhouette.
        shape *= vec3<f32>(1.25, 0.24, 0.85);
    } else if (kind == KIND_SNOW_CHUNK) {
        shape *= vec3<f32>(1.12, 0.85, 1.08);
    }
    return shape;
}

struct OpaqueOut {
    @builtin(position) clip_position: vec4<f32>,
    @location(0) world_pos: vec3<f32>,
    @location(1) world_normal: vec3<f32>,
    @location(2) albedo_gloss: vec4<f32>,
    @location(3) aux: vec4<f32>,
};

@vertex
fn vs_opaque(
    @builtin(vertex_index) vid: u32,
    @builtin(instance_index) inst: u32,
) -> OpaqueOut {
    let p_idx = alive_lists[u_render.params.x + inst];
    let p = particles[p_idx];
    let packed = bitcast<u32>(p.meta_rot.z);
    let kind = packed & 0xFu;
    let seed = (packed >> 20u) & 0xFFFu;
    let age = p.pos_age.w;
    let life = max(p.vel_life.w, 0.05);
    let life_frac = clamp(1.0 - age / life, 0.0, 1.0);
    let shrink = smoothstep(0.0, 0.14, life_frac);

    let center = p.pos_age.xyz;
    let base_r = max(p.meta_rot.x, 0.002) * shrink;
    let dist = max(length(center - u_pass.camera_pos.xyz), 0.25);
    let near_fade = smoothstep(0.65, 1.55, dist);
    let vp_h = max(f32(u_render.params.w), 360.0);
    // Anti-shimmer minimum screen size (~0.85 px radius) so airborne gravel stays crisp, never dotty.
    let min_world_r = dist * (0.85 / vp_h);
    let draw_r = max(base_r, min_world_r) * near_fade;
    let subpx_fade = clamp(base_r / max(min_world_r, 1e-5), 0.35, 1.0);

    let rot_axis = safe_normalize(vec3<f32>(
        hash_u32(seed ^ 0x111u) * 2.0 - 1.0,
        hash_u32(seed ^ 0x222u) * 2.0 - 1.0 + 0.15,
        hash_u32(seed ^ 0x333u) * 2.0 - 1.0,
    ));
    let angle = p.meta_rot.y;

    let face_base = (vid / 3u) * 3u;
    let c0 = rotate_axis_angle(deform_grain(octa_corner(face_base), kind, seed), rot_axis, angle);
    let c1 = rotate_axis_angle(deform_grain(octa_corner(face_base + 1u), kind, seed), rot_axis, angle);
    let c2 = rotate_axis_angle(deform_grain(octa_corner(face_base + 2u), kind, seed), rot_axis, angle);
    let n_world = safe_normalize(cross(c1 - c0, c2 - c0));
    let local_v = rotate_axis_angle(deform_grain(octa_corner(vid), kind, seed), rot_axis, angle);
    let w_pos = center + local_v * draw_r;

    var clip = u_pass.view_proj * vec4<f32>(w_pos, 1.0);
    if (near_fade <= 0.01) {
        clip = vec4<f32>(0.0, 0.0, -2.0, 1.0);
    }
    var out: OpaqueOut;
    out.clip_position = clip;
    out.world_pos = w_pos;
    out.world_normal = n_world;
    out.albedo_gloss = vec4<f32>(p.color_temp.rgb, p.color_temp.w);
    out.aux = vec4<f32>(f32(kind), subpx_fade, clip.w, life_frac);
    return out;
}

struct MrtOut {
    @location(0) color: vec4<f32>,
    @location(1) velocity: vec2<f32>,
};

fn eval_opaque_color(v_in: OpaqueOut) -> vec4<f32> {
    let kind = u32(round(v_in.aux.x));
    let subpx_fade = v_in.aux.y;
    let dist = v_in.aux.z;
    let N = safe_normalize(v_in.world_normal);
    let L = u_pass.sun_dir.xyz;
    let V = safe_normalize(u_pass.camera_pos.xyz - v_in.world_pos);
    let albedo = v_in.albedo_gloss.rgb;
    let gloss = clamp(v_in.albedo_gloss.w, 0.0, 1.0);

    let shadow = select(
        1.0,
        sample_shadow_fast(v_in.world_pos, N, 0.04),
        dist < 160.0,
    );
    let ndotl = clamp((dot(N, L) + 0.42) / 1.42, 0.0, 1.0);
    let ambient = mix(u_pass.ground_ambient.rgb, u_pass.sky_ambient.rgb, 0.62 + 0.38 * N.y);
    let car_lights = eval_fx_car_lights(
        v_in.world_pos, N, V, 0.25, false, 0.15, 0.035, 7.5, 8.5, 0.55, 0.85, 0.65, 1.10,
    );

    var spec = vec3<f32>(0.0);
    if (gloss > 0.05 || kind == KIND_GLASS_SHARD || kind == KIND_MUD_CLUMP) {
        let H = safe_normalize(L + V);
        let ndh = max(dot(N, H), 0.0);
        let is_glass = kind == KIND_GLASS_SHARD;
        let power = select(mix(16.0, 58.0, gloss), 96.0, is_glass);
        let str = select(gloss * 0.42, 1.45, is_glass) * subpx_fade;
        let refl_dir = reflect(-V, N);
        let sky_env = sample_sky_lut(safe_normalize(vec3<f32>(refl_dir.x, max(refl_dir.y, 0.02), refl_dir.z)));
        let ndv = max(dot(N, V), 0.0);
        let fresnel = 0.04 + 0.96 * pow(1.0 - ndv, 5.0);
        spec = u_pass.sun_color.rgb * (u_pass.sun_dir.w * pow(ndh, power) * str * shadow)
            + sky_env * (fresnel * str * 0.65);
    }

    let contrast_mix = mix(ambient, ambient + u_pass.sun_color.rgb * (u_pass.sun_dir.w * ndotl * shadow) + car_lights, 0.45 + 0.55 * subpx_fade);
    let lit = albedo * contrast_mix + spec;
    let color = apply_aerial_perspective(lit, v_in.world_pos, u_pass.camera_pos.xyz, dist);
    return vec4<f32>(max(color, vec3<f32>(0.0)), 1.0);
}

@fragment
fn fs_opaque(v_in: OpaqueOut) -> @location(0) vec4<f32> {
    return eval_opaque_color(v_in);
}

@fragment
fn fs_opaque_mrt(v_in: OpaqueOut) -> MrtOut {
    var out: MrtOut;
    out.color = eval_opaque_color(v_in);
    out.velocity = vec2<f32>(0.0);
    return out;
}

struct TranslucentOut {
    @builtin(position) clip_position: vec4<f32>,
    @location(0) local_uv: vec2<f32>,
    @location(1) world_pos: vec3<f32>,
    @location(2) color_alpha: vec4<f32>,
    @location(3) aux: vec4<f32>,
    @location(4) energy_temp: vec2<f32>,
};

@vertex
fn vs_translucent(
    @builtin(vertex_index) vid: u32,
    @builtin(instance_index) inst: u32,
) -> TranslucentOut {
    let p_idx = alive_lists[u_render.params.x + inst];
    let p = particles[p_idx];
    let packed = bitcast<u32>(p.meta_rot.z);
    let kind = packed & 0xFu;
    let age = p.pos_age.w;
    let life = max(p.vel_life.w, 0.05);
    let life_frac = clamp(1.0 - age / life, 0.0, 1.0);
    let center = p.pos_age.xyz;
    let vel = p.vel_life.xyz;
    let spd = length(vel);
    let base_r = max(p.meta_rot.x, 0.002);

    var corner = vec2<f32>(-1.0, -1.0);
    switch (vid % 6u) {
        case 0u: { corner = vec2<f32>(-1.0, -1.0); }
        case 1u: { corner = vec2<f32>(1.0, -1.0); }
        case 2u: { corner = vec2<f32>(1.0, 1.0); }
        case 3u: { corner = vec2<f32>(-1.0, -1.0); }
        case 4u: { corner = vec2<f32>(1.0, 1.0); }
        default: { corner = vec2<f32>(-1.0, 1.0); }
    }

    let to_cam = u_pass.camera_pos.xyz - center;
    let dist = max(length(to_cam), 0.25);
    let cam_dir = to_cam / dist;
    let vp_h = max(f32(u_render.params.w), 360.0);
    let min_r = dist * (select(0.90, 0.95, kind == KIND_SPARK) / vp_h);
    let r_w = max(base_r, min_r);
    let near_fade = select(smoothstep(0.60, 1.50, dist), 1.0, kind == KIND_SPARK);

    // Velocity-stretched billboard oriented along motion vector with energy conservation.
    var axis_u = safe_normalize(cross(vec3<f32>(0.0, 1.0, 0.0), cam_dir));
    if (dot(axis_u, axis_u) < 0.01) {
        axis_u = vec3<f32>(1.0, 0.0, 0.0);
    }
    var axis_v = safe_normalize(cross(cam_dir, axis_u));

    var stretch = 1.0;
    if (spd > 1.5 && kind != KIND_SNOW_POWDER) {
        let v_perp = vel - cam_dir * dot(vel, cam_dir);
        let vp_len = length(v_perp);
        if (vp_len > 0.5) {
            axis_v = v_perp / vp_len;
            axis_u = safe_normalize(cross(axis_v, cam_dir));
            let stretch_s = select(0.014, 0.020, kind == KIND_SPARK);
            stretch = clamp(1.0 + vp_len * stretch_s / max(r_w, 0.012), 1.0, select(3.2, 6.0, kind == KIND_SPARK));
        }
    } else if (kind == KIND_SNOW_POWDER) {
        let s_ang = sin(p.meta_rot.y);
        let c_ang = cos(p.meta_rot.y);
        let ru = axis_u * c_ang + axis_v * s_ang;
        let rv = axis_v * c_ang - axis_u * s_ang;
        axis_u = ru;
        axis_v = rv;
    }

    let r_h = r_w * stretch;
    let energy_keep = 1.0 / sqrt(stretch);
    let w_pos = center + axis_u * (corner.x * r_w) + axis_v * (corner.y * r_h);

    let clip = u_pass.view_proj * vec4<f32>(w_pos, 1.0);
    var out: TranslucentOut;
    out.clip_position = clip;
    out.local_uv = corner;
    out.world_pos = w_pos;
    var c_alpha = p.color_temp;
    if (kind != KIND_SPARK) {
        c_alpha.a = clamp(p.color_temp.w * life_frac * energy_keep * near_fade, 0.0, 0.72);
    } else {
        c_alpha.a = life_frac * energy_keep;
    }
    out.color_alpha = c_alpha;
    out.aux = vec4<f32>(f32(kind), clip.w, life_frac, energy_keep);
    out.energy_temp = vec2<f32>(energy_keep, p.color_temp.w);
    return out;
}

fn eval_translucent_color(v_in: TranslucentOut) -> vec4<f32> {
    let kind = u32(round(v_in.aux.x));
    let dist = v_in.aux.y;
    let r2 = dot(v_in.local_uv, v_in.local_uv);
    if (r2 >= 1.0) {
        discard;
    }
    let soft = pow(max(1.0 - r2, 0.0), select(1.85, 2.2, kind == KIND_SPARK));

    // HDR blackbody spark driven by GPU-simulated temperature (3000K -> 1800K -> 900K).
    if (kind == KIND_SPARK) {
        let temp_k = v_in.energy_temp.y;
        let rad = blackbody_radiance(temp_k) * soft * v_in.energy_temp.x;
        if (max(rad.r, max(rad.g, rad.b)) < 0.004) {
            discard;
        }
        return vec4<f32>(rad, 0.0);
    }

    let alpha = clamp(v_in.color_alpha.a * soft, 0.0, 0.72);
    if (alpha < 0.005) {
        discard;
    }
    let albedo = v_in.color_alpha.rgb;
    let V = safe_normalize(u_pass.camera_pos.xyz - v_in.world_pos);
    let L = u_pass.sun_dir.xyz;
    let N = safe_normalize(vec3<f32>(0.0, 0.72, 0.0) + V * 0.28);

    let scatter_g = select(select(0.45, 0.22, kind == KIND_MUD_WATER_DROP), 0.62, kind == KIND_WATER_DROP);
    let shadow = select(
        1.0,
        sample_shadow_fast(v_in.world_pos, N, 0.06),
        dist < 140.0,
    );
    let mie_sun = min(hg_phase(dot(-V, L), scatter_g) * 2.2, 2.2);
    let sun_lit = u_pass.sun_color.rgb * (u_pass.sun_dir.w * (0.55 + 0.45 * mie_sun) * shadow);
    let ambient = mix(u_pass.ground_ambient.rgb, u_pass.sky_ambient.rgb, 0.62);
    // Forward Mie scattering inside vehicle headlight beams at night!
    let car_lights = eval_fx_car_lights(
        v_in.world_pos, N, V, scatter_g, true, 0.0, 0.025, 8.5, 10.0, 0.85, 0.60, 0.65, 1.10,
    );

    let lit = albedo * (ambient + sun_lit + car_lights);
    let color = apply_aerial_perspective(lit, v_in.world_pos, u_pass.camera_pos.xyz, dist);
    return vec4<f32>(color * alpha, alpha);
}

@fragment
fn fs_translucent(v_in: TranslucentOut) -> @location(0) vec4<f32> {
    return eval_translucent_color(v_in);
}

@fragment
fn fs_translucent_mrt(v_in: TranslucentOut) -> MrtOut {
    var out: MrtOut;
    out.color = eval_translucent_color(v_in);
    out.velocity = vec2<f32>(0.0);
    return out;
}
