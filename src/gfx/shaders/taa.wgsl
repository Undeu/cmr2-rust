struct TaaUniforms {
    // x = 1.0 / width, y = 1.0 / height, z = reset (1.0 = ignore history), w = max_feedback (0.92)
    params0: vec4<f32>,
    // x = jitter_uv.x, y = jitter_uv.y, z = dither_rg11b10 (1.0 or 0.0), w = frame_index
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

struct VertexOut {
    @builtin(position) clip_position: vec4<f32>,
    @location(0) uv: vec2<f32>,
};

@vertex
fn vs_main(@builtin(vertex_index) index: u32) -> VertexOut {
    var positions = array<vec2<f32>, 3>(
        vec2<f32>(-1.0, -1.0),
        vec2<f32>(3.0, -1.0),
        vec2<f32>(-1.0, 3.0),
    );
    let pos = positions[index];
    var out: VertexOut;
    out.clip_position = vec4<f32>(pos, 0.0, 1.0);
    out.uv = vec2<f32>(pos.x * 0.5 + 0.5, 0.5 - pos.y * 0.5);
    return out;
}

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

    let c_t = textureSampleLevel(t_history, s_lin, p_t, 0.0).rgb;
    let c_l = textureSampleLevel(t_history, s_lin, p_l, 0.0).rgb;
    let c_c = textureSampleLevel(t_history, s_lin, p_c, 0.0).rgb;
    let c_r = textureSampleLevel(t_history, s_lin, p_r, 0.0).rgb;
    let c_b = textureSampleLevel(t_history, s_lin, p_b, 0.0).rgb;

    let w_sum = max(wt + wl + wc + wr + wb, 1e-4);
    return sanitize((c_t * wt + c_l * wl + c_c * wc + c_r * wr + c_b * wb) / w_sum);
}

// Animated Interleaved Gradient Noise in [-0.5, 0.5] to prevent Rg11b10Ufloat temporal drift.
fn ign_signed(p: vec2<f32>, frame_idx: f32) -> f32 {
    let shift = p + vec2<f32>(frame_idx * 5.588238);
    return fract(52.9829189 * fract(dot(shift, vec2<f32>(0.06711056, 0.00583715)))) - 0.5;
}

@fragment
fn fs_main(in: VertexOut) -> @location(0) vec4<f32> {
    let dims = vec2<i32>(textureDimensions(t_current));
    let max_coord = max(dims - vec2<i32>(1, 1), vec2<i32>(0, 0));
    let coord = clamp(vec2<i32>(in.clip_position.xy), vec2<i32>(0, 0), max_coord);

    if (u.params0.z > 0.5) {
        let raw_hdr = sanitize(textureLoad(t_current, coord, 0).rgb);
        return vec4<f32>(raw_hdr, 1.0);
    }

    // 1. 5-tap X-pattern closest-depth dilation (4-byte Depth32Float, L1 cached).
    var best_depth = textureLoad(t_depth, coord, 0);
    var best_offset = vec2<i32>(0, 0);

    let p_tl = clamp(coord + vec2<i32>(-1, -1), vec2<i32>(0, 0), max_coord);
    let d_tl = textureLoad(t_depth, p_tl, 0);
    if (d_tl < best_depth) {
        best_depth = d_tl;
        best_offset = vec2<i32>(-1, -1);
    }
    let p_tr = clamp(coord + vec2<i32>(1, -1), vec2<i32>(0, 0), max_coord);
    let d_tr = textureLoad(t_depth, p_tr, 0);
    if (d_tr < best_depth) {
        best_depth = d_tr;
        best_offset = vec2<i32>(1, -1);
    }
    let p_bl = clamp(coord + vec2<i32>(-1, 1), vec2<i32>(0, 0), max_coord);
    let d_bl = textureLoad(t_depth, p_bl, 0);
    if (d_bl < best_depth) {
        best_depth = d_bl;
        best_offset = vec2<i32>(-1, 1);
    }
    let p_br = clamp(coord + vec2<i32>(1, 1), vec2<i32>(0, 0), max_coord);
    let d_br = textureLoad(t_depth, p_br, 0);
    if (d_br < best_depth) {
        best_depth = d_br;
        best_offset = vec2<i32>(1, 1);
    }

    let vel_coord = clamp(coord + best_offset, vec2<i32>(0, 0), max_coord);
    var vel = textureLoad(t_velocity, vel_coord, 0).rg;
    if (!(vel.x >= -2.0 && vel.x <= 2.0 && vel.y >= -2.0 && vel.y <= 2.0)) {
        vel = vec2<f32>(0.0);
    }

    let prev_uv = in.uv - vel;
    if (prev_uv.x < 0.0 || prev_uv.x > 1.0 || prev_uv.y < 0.0 || prev_uv.y > 1.0) {
        let raw_hdr = sanitize(textureLoad(t_current, coord, 0).rgb);
        return vec4<f32>(raw_hdr, 1.0);
    }

    // 2. Smart history fetch: coherent 1-tap bilinear on analytical sky, 5-tap Catmull-Rom elsewhere.
    let tex_size = vec2<f32>(dims);
    let hist_hdr = select(
        sample_history_catmull_rom(prev_uv, tex_size),
        sanitize(textureSampleLevel(t_history, s_lin, prev_uv, 0.0).rgb),
        best_depth >= 0.99999,
    );

    // 3. 5-tap Cross (+) Karis + YCoCg variance clipping (4-byte Rg11b10Ufloat, L1 cached).
    let curr_ycocg = rgb_to_ycocg(karis_fwd(textureLoad(t_current, coord, 0).rgb));
    let n_tc = rgb_to_ycocg(karis_fwd(textureLoad(t_current, clamp(coord + vec2<i32>(0, -1), vec2<i32>(0, 0), max_coord), 0).rgb));
    let n_bc = rgb_to_ycocg(karis_fwd(textureLoad(t_current, clamp(coord + vec2<i32>(0, 1), vec2<i32>(0, 0), max_coord), 0).rgb));
    let n_ml = rgb_to_ycocg(karis_fwd(textureLoad(t_current, clamp(coord + vec2<i32>(-1, 0), vec2<i32>(0, 0), max_coord), 0).rgb));
    let n_mr = rgb_to_ycocg(karis_fwd(textureLoad(t_current, clamp(coord + vec2<i32>(1, 0), vec2<i32>(0, 0), max_coord), 0).rgb));

    let m1 = curr_ycocg + n_tc + n_bc + n_ml + n_mr;
    let m2 = curr_ycocg * curr_ycocg
        + n_tc * n_tc + n_bc * n_bc + n_ml * n_ml + n_mr * n_mr;

    let min_c = min(curr_ycocg, min(min(n_tc, n_bc), min(n_ml, n_mr)));
    let max_c = max(curr_ycocg, max(max(n_tc, n_bc), max(n_ml, n_mr)));

    let mean = m1 * 0.2;
    let variance = max(m2 * 0.2 - mean * mean, vec3<f32>(0.0));
    let sigma = sqrt(variance);

    let vel_px = length(vel * tex_size);
    let gamma = mix(1.35, 0.95, clamp(vel_px / 16.0, 0.0, 1.0));
    let aabb_min = max(min_c, mean - gamma * sigma);
    let aabb_max = min(max_c, mean + gamma * sigma);

    let hist_ycocg = rgb_to_ycocg(karis_fwd(hist_hdr));
    let hist_clipped = clip_aabb(aabb_min, aabb_max, hist_ycocg);
    let clip_dist = length(hist_ycocg - hist_clipped);

    // 4. Adaptive temporal blend: calm when stationary, responsive on motion/disocclusion.
    let base_alpha = 1.0 - clamp(u.params0.w, 0.0, 0.97);
    let vel_boost = clamp(vel_px / 28.0, 0.0, 1.0) * 0.12;
    let reject_boost = clamp(clip_dist * 1.5, 0.0, 0.25);
    let alpha = clamp(base_alpha + vel_boost + reject_boost, 0.05, 0.50);

    let resolved_ycocg = mix(hist_clipped, curr_ycocg, alpha);
    var resolved_hdr = karis_inv(ycocg_to_rgb(resolved_ycocg));

    // Unbiased sub-ULP stochastic dither for Rg11b10Ufloat (6/6/5 mantissa bits).
    if (u.params1.z > 0.5) {
        let n = ign_signed(in.clip_position.xy, u.params1.w);
        resolved_hdr = max(
            resolved_hdr * (vec3<f32>(1.0) + vec3<f32>(1.0 / 64.0, 1.0 / 64.0, 1.0 / 32.0) * n),
            vec3<f32>(0.0),
        );
    }

    return vec4<f32>(resolved_hdr, 1.0);
}
