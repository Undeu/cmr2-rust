struct TaaUniforms {
    // x = 1.0 / width, y = 1.0 / height, z = reset (1.0 = ignore history), w = max_feedback (0.92)
    params0: vec4<f32>,
    // x = jitter_uv.x, y = jitter_uv.y, z = vel_scale, w = frame_index
    params1: vec4<f32>,
};

@group(0) @binding(0)
var t_current: texture_2d<f32>;
@group(0) @binding(1)
var t_history: texture_2d<f32>;
@group(0) @binding(2)
var t_velocity: texture_2d<f32>;
@group(0) @binding(3)
var t_depth: texture_depth_2d;
@group(0) @binding(4)
var s_lin: sampler;
@group(0) @binding(5)
var<uniform> u: TaaUniforms;
@group(0) @binding(6)
var t_out: texture_storage_2d<rgba16float, write>;

// 10x10 shared tile covering 8x8 workgroup + 1-pixel border (1.6 KB total).
// Cuts VRAM texture reads and Karis/YCoCg conversions by ~5.8x vs per-pixel 3x3 loads.
var<workgroup> tile_ycocg: array<vec3<f32>, 100>;
var<workgroup> tile_depth: array<f32, 100>;

fn sanitize(c: vec3<f32>) -> vec3<f32> {
    return select(vec3<f32>(0.0), min(c, vec3<f32>(1000.0)), c >= vec3<f32>(0.0));
}

fn luma_rgb(c: vec3<f32>) -> f32 {
    return dot(c, vec3<f32>(0.2126, 0.7152, 0.0722));
}

fn karis_fwd(c: vec3<f32>) -> vec3<f32> {
    let s = sanitize(c);
    return s / (1.0 + luma_rgb(s));
}

fn karis_inv(c: vec3<f32>) -> vec3<f32> {
    let safe = max(c, vec3<f32>(0.0));
    let l = min(luma_rgb(safe), 0.999);
    return sanitize(safe / max(1.0 - l, 1e-4));
}

fn rgb_to_ycocg(c: vec3<f32>) -> vec3<f32> {
    return vec3<f32>(
        0.25 * c.r + 0.5 * c.g + 0.25 * c.b,
        0.5 * c.r - 0.5 * c.b,
        -0.25 * c.r + 0.5 * c.g - 0.25 * c.b,
    );
}

fn ycocg_to_rgb(c: vec3<f32>) -> vec3<f32> {
    let y = c.x;
    let co = c.y;
    let cg = c.z;
    return vec3<f32>(
        y + co - cg,
        y + cg,
        y - co - cg,
    );
}

fn clip_aabb(aabb_min: vec3<f32>, aabb_max: vec3<f32>, history: vec3<f32>) -> vec3<f32> {
    let p_clip = 0.5 * (aabb_max + aabb_min);
    let e_clip = 0.5 * (aabb_max - aabb_min) + vec3<f32>(1e-5);
    let v_clip = history - p_clip;
    let v_unit = v_clip / e_clip;
    let a_unit = abs(v_unit);
    let ma_unit = max(a_unit.x, max(a_unit.y, a_unit.z));
    if (ma_unit > 1.0) {
        return p_clip + v_clip / ma_unit;
    }
    return history;
}

// 5-tap Catmull-Rom bicubic filter (Filmic SMAA / Unreal Engine style) for crisp history reprojection.
fn sample_history_catmull_rom(uv: vec2<f32>, tex_size: vec2<f32>) -> vec3<f32> {
    let sample_pos = uv * tex_size;
    let tex_pos1 = floor(sample_pos - vec2<f32>(0.5)) + vec2<f32>(0.5);
    let f = sample_pos - tex_pos1;
    let f2 = f * f;

    let w0 = f * (-0.5 + f * (1.0 - 0.5 * f));
    let w1 = 1.0 + f2 * (-2.5 + 1.5 * f);
    let w2 = f * (0.5 + f * (2.0 - 1.5 * f));
    let w3 = f2 * (-0.5 + 0.5 * f);

    let w12 = w1 + w2;
    let offset12 = w2 / max(w12, vec2<f32>(1e-5));

    let inv_size = u.params0.xy;
    let tex_pos0 = (tex_pos1 - vec2<f32>(1.0)) * inv_size;
    let tex_pos3 = (tex_pos1 + vec2<f32>(2.0)) * inv_size;
    let tex_pos12 = (tex_pos1 + offset12) * inv_size;

    let p_c = clamp(vec2<f32>(tex_pos12.x, tex_pos12.y), vec2<f32>(0.0), vec2<f32>(1.0));
    let p_t = clamp(vec2<f32>(tex_pos12.x, tex_pos0.y), vec2<f32>(0.0), vec2<f32>(1.0));
    let p_l = clamp(vec2<f32>(tex_pos0.x, tex_pos12.y), vec2<f32>(0.0), vec2<f32>(1.0));
    let p_r = clamp(vec2<f32>(tex_pos3.x, tex_pos12.y), vec2<f32>(0.0), vec2<f32>(1.0));
    let p_b = clamp(vec2<f32>(tex_pos12.x, tex_pos3.y), vec2<f32>(0.0), vec2<f32>(1.0));

    let wt = w12.x * w0.y;
    let wl = w0.x * w12.y;
    let wc = w12.x * w12.y;
    let wr = w3.x * w12.y;
    let wb = w12.x * w3.y;

    let c_t = sanitize(textureSampleLevel(t_history, s_lin, p_t, 0.0).rgb);
    let c_l = sanitize(textureSampleLevel(t_history, s_lin, p_l, 0.0).rgb);
    let c_c = sanitize(textureSampleLevel(t_history, s_lin, p_c, 0.0).rgb);
    let c_r = sanitize(textureSampleLevel(t_history, s_lin, p_r, 0.0).rgb);
    let c_b = sanitize(textureSampleLevel(t_history, s_lin, p_b, 0.0).rgb);

    let w_sum = max(wt + wl + wc + wr + wb, 1e-4);
    return sanitize((c_t * wt + c_l * wl + c_c * wc + c_r * wr + c_b * wb) / w_sum);
}

@compute @workgroup_size(8, 8, 1)
fn cs_main(
    @builtin(workgroup_id) gid: vec3<u32>,
    @builtin(local_invocation_id) lid: vec3<u32>,
    @builtin(global_invocation_id) gtid: vec3<u32>,
) {
    let dims = vec2<i32>(textureDimensions(t_current));
    let max_coord = max(dims - vec2<i32>(1, 1), vec2<i32>(0, 0));
    let group_origin = vec2<i32>(gid.xy) * 8 - vec2<i32>(1, 1);
    let lid_flat = lid.y * 8u + lid.x;

    // Cooperative 10x10 tile load (64 threads load 100 pixels -> at most 2 loads/thread).
    let tx0 = i32(lid_flat % 10u);
    let ty0 = i32(lid_flat / 10u);
    let p0 = clamp(group_origin + vec2<i32>(tx0, ty0), vec2<i32>(0, 0), max_coord);
    tile_ycocg[lid_flat] = rgb_to_ycocg(karis_fwd(textureLoad(t_current, p0, 0).rgb));
    tile_depth[lid_flat] = textureLoad(t_depth, p0, 0);

    if (lid_flat < 36u) {
        let i1 = lid_flat + 64u;
        let tx1 = i32(i1 % 10u);
        let ty1 = i32(i1 / 10u);
        let p1 = clamp(group_origin + vec2<i32>(tx1, ty1), vec2<i32>(0, 0), max_coord);
        tile_ycocg[i1] = rgb_to_ycocg(karis_fwd(textureLoad(t_current, p1, 0).rgb));
        tile_depth[i1] = textureLoad(t_depth, p1, 0);
    }

    workgroupBarrier();

    let coord = vec2<i32>(gtid.xy);
    if (coord.x >= dims.x || coord.y >= dims.y) {
        return;
    }

    let lx = i32(lid.x) + 1;
    let ly = i32(lid.y) + 1;
    let c_idx = ly * 10 + lx;

    if (u.params0.z > 0.5) {
        let raw_hdr = sanitize(textureLoad(t_current, coord, 0).rgb);
        textureStore(t_out, coord, vec4<f32>(raw_hdr, 1.0));
        return;
    }

    // 1. 5-tap X-pattern closest-depth dilation strictly from shared memory (0 VRAM reads).
    var best_depth = tile_depth[c_idx];
    var best_offset = vec2<i32>(0, 0);

    let d_tl = tile_depth[(ly - 1) * 10 + (lx - 1)];
    if (d_tl < best_depth) {
        best_depth = d_tl;
        best_offset = vec2<i32>(-1, -1);
    }
    let d_tr = tile_depth[(ly - 1) * 10 + (lx + 1)];
    if (d_tr < best_depth) {
        best_depth = d_tr;
        best_offset = vec2<i32>(1, -1);
    }
    let d_bl = tile_depth[(ly + 1) * 10 + (lx - 1)];
    if (d_bl < best_depth) {
        best_depth = d_bl;
        best_offset = vec2<i32>(-1, 1);
    }
    let d_br = tile_depth[(ly + 1) * 10 + (lx + 1)];
    if (d_br < best_depth) {
        best_offset = vec2<i32>(1, 1);
    }

    let vel_coord = clamp(coord + best_offset, vec2<i32>(0, 0), max_coord);
    var vel = textureLoad(t_velocity, vel_coord, 0).rg * u.params1.z;
    if (!(vel.x >= -2.0 && vel.x <= 2.0 && vel.y >= -2.0 && vel.y <= 2.0)) {
        vel = vec2<f32>(0.0);
    }

    let uv = (vec2<f32>(coord) + vec2<f32>(0.5)) * u.params0.xy;
    let prev_uv = uv - vel;
    if (prev_uv.x < 0.0 || prev_uv.x > 1.0 || prev_uv.y < 0.0 || prev_uv.y > 1.0) {
        let raw_hdr = sanitize(textureLoad(t_current, coord, 0).rgb);
        textureStore(t_out, coord, vec4<f32>(raw_hdr, 1.0));
        return;
    }

    let tex_size = vec2<f32>(dims);
    let hist_hdr = sample_history_catmull_rom(prev_uv, tex_size);

    // 2. 3x3 neighborhood variance clipping strictly from shared memory (0 VRAM reads).
    let curr_ycocg = tile_ycocg[c_idx];
    let n_tl = tile_ycocg[(ly - 1) * 10 + (lx - 1)];
    let n_tc = tile_ycocg[(ly - 1) * 10 + lx];
    let n_tr = tile_ycocg[(ly - 1) * 10 + (lx + 1)];
    let n_ml = tile_ycocg[ly * 10 + (lx - 1)];
    let n_mr = tile_ycocg[ly * 10 + (lx + 1)];
    let n_bl = tile_ycocg[(ly + 1) * 10 + (lx - 1)];
    let n_bc = tile_ycocg[(ly + 1) * 10 + lx];
    let n_br = tile_ycocg[(ly + 1) * 10 + (lx + 1)];

    let m1 = curr_ycocg + n_tc + n_ml + n_mr + n_bc + n_tl + n_tr + n_bl + n_br;
    let m2 = curr_ycocg * curr_ycocg
        + n_tc * n_tc + n_ml * n_ml + n_mr * n_mr + n_bc * n_bc
        + n_tl * n_tl + n_tr * n_tr + n_bl * n_bl + n_br * n_br;

    let min_cross = min(curr_ycocg, min(min(n_tc, n_bc), min(n_ml, n_mr)));
    let max_cross = max(curr_ycocg, max(max(n_tc, n_bc), max(n_ml, n_mr)));
    let min_box = min(min_cross, min(min(n_tl, n_tr), min(n_bl, n_br)));
    let max_box = max(max_cross, max(max(n_tl, n_tr), max(n_bl, n_br)));

    let inv9 = 1.0 / 9.0;
    let mean = m1 * inv9;
    let variance = max(m2 * inv9 - mean * mean, vec3<f32>(0.0));
    let sigma = sqrt(variance);

    let vel_px = length(vel * tex_size);
    let gamma = mix(1.25, 0.90, clamp(vel_px / 16.0, 0.0, 1.0));
    let blend_min = 0.5 * (min_cross + min_box);
    let blend_max = 0.5 * (max_cross + max_box);
    let aabb_min = max(blend_min, mean - gamma * sigma);
    let aabb_max = min(blend_max, mean + gamma * sigma);

    let hist_ycocg = rgb_to_ycocg(karis_fwd(hist_hdr));
    let hist_clipped = clip_aabb(aabb_min, aabb_max, hist_ycocg);
    let clip_dist = length(hist_ycocg - hist_clipped);

    // 3. Adaptive temporal blend: calm when stationary, responsive on motion/disocclusion.
    let base_alpha = 1.0 - clamp(u.params0.w, 0.0, 0.97);
    let vel_boost = clamp(vel_px / 28.0, 0.0, 1.0) * 0.12;
    let reject_boost = clamp(clip_dist * 1.5, 0.0, 0.25);
    let alpha = clamp(base_alpha + vel_boost + reject_boost, 0.05, 0.50);

    let resolved_ycocg = mix(hist_clipped, curr_ycocg, alpha);
    let resolved_hdr = karis_inv(ycocg_to_rgb(resolved_ycocg));
    textureStore(t_out, coord, vec4<f32>(resolved_hdr, 1.0));
}
