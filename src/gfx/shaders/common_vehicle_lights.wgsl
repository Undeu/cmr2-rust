// Shared photometric vehicle lighting (ECE asymmetric low beam + rally high beam + brake/reverse + bounce VPL).
// Requires `u_pass: PassUniforms`, `t_shadow: texture_depth_2d_array`, `s_shadow: sampler_comparison` in scope.

fn eval_headlight_ies(tx: f32, ty: f32, high_beam: f32) -> vec2<f32> {
    // ECE RHD/European asymmetric cutoff: flat on the left, rises gently on the right (+X = car right).
    let ty_cut = -0.025 + 0.14 * clamp(tx, 0.0, 0.55) + high_beam * 0.24;
    let cutoff = smoothstep(ty_cut + 0.075, ty_cut - 0.025, ty);
    let below_mask = smoothstep(-0.95, -0.58, ty);
    let wide_mask = smoothstep(1.32, 0.55, abs(tx));

    // Wide near-field flood lobe for road edges and ditches.
    let dx_wide = tx * 1.45;
    let dy_wide = (ty + 0.20) * 2.20;
    let wide = exp(-(dx_wide * dx_wide + dy_wide * dy_wide)) * 0.72;

    // Concentrated halogen hotspot just below the cutoff.
    let dx_hot = (tx - 0.03) * 4.0;
    let dy_hot = (ty + 0.03) * 6.5;
    let hot = exp(-(dx_hot * dx_hot + dy_hot * dy_hot)) * 2.15;

    // Rally high-beam / auxiliary pod long-range punch.
    let dx_hi = tx * 2.8;
    let dy_hi = (ty - 0.01) * 4.2;
    let hi_lobe = exp(-(dx_hi * dx_hi + dy_hi * dy_hi)) * 2.60 * high_beam;

    let pattern = (wide + hot + hi_lobe) * cutoff * below_mask * wide_mask;
    // Subtle chromatic dispersion band right along the optical lens cutoff.
    let fringe = exp(-pow((ty - ty_cut) * 24.0, 2.0)) * smoothstep(0.95, 0.2, abs(tx)) * (1.0 - high_beam * 0.7);
    return vec2<f32>(pattern, fringe);
}

fn sample_headlight_shadow_map(
    world_pos: vec3<f32>,
    N: vec3<f32>,
    screen_xy: vec2<f32>,
) -> f32 {
    if (u_pass.car_light_right.w < 0.5) {
        return 1.0;
    }
    let head_dir = normalize(u_pass.car_headlight_l_dir.xyz + u_pass.car_headlight_r_dir.xyz);
    let ndotl = max(dot(N, -head_dir), 0.0);
    let normal_bias = N * (0.06 + 0.14 * (1.0 - ndotl));
    let clip = u_pass.headlight_shadow_vp * vec4<f32>(world_pos + normal_bias, 1.0);
    if (clip.w <= 0.1) {
        return 1.0;
    }
    let ndc = clip.xyz / clip.w;
    let uv = vec2<f32>(ndc.x * 0.5 + 0.5, 0.5 - ndc.y * 0.5);
    let depth = ndc.z;
    if (uv.x <= 0.004 || uv.x >= 0.996 || uv.y <= 0.004 || uv.y >= 0.996 || depth <= 0.0 || depth >= 1.0) {
        return 1.0;
    }
    let edge_dist = min(min(uv.x, 1.0 - uv.x), min(uv.y, 1.0 - uv.y));
    let fade = smoothstep(0.004, 0.08, edge_dist);
    let depth_bias = 0.00035 + 0.00075 * (1.0 - ndotl);
    let cmp_z = clamp(depth - depth_bias, 0.0, 1.0);
    let inv_res = u_pass.shadow_params.y;
    let ign = fract(52.9829189 * fract(dot(screen_xy, vec2<f32>(0.06711056, 0.00583715))));
    let angle = ign * 6.2831853;
    let ca = cos(angle);
    let sa = sin(angle);
    let r = 1.45 * inv_res;
    let p0 = vec2<f32>(-0.613, 0.627);
    let p1 = vec2<f32>(0.751, 0.431);
    let p2 = vec2<f32>(-0.491, -0.713);
    let p3 = vec2<f32>(0.531, -0.587);
    let o0 = vec2<f32>(p0.x * ca - p0.y * sa, p0.x * sa + p0.y * ca) * r;
    let o1 = vec2<f32>(p1.x * ca - p1.y * sa, p1.x * sa + p1.y * ca) * r;
    let o2 = vec2<f32>(p2.x * ca - p2.y * sa, p2.x * sa + p2.y * ca) * r;
    let o3 = vec2<f32>(p3.x * ca - p3.y * sa, p3.x * sa + p3.y * ca) * r;
    var sum = 0.0;
    sum += textureSampleCompareLevel(t_shadow, s_shadow, uv + o0, 2, cmp_z);
    sum += textureSampleCompareLevel(t_shadow, s_shadow, uv + o1, 2, cmp_z);
    sum += textureSampleCompareLevel(t_shadow, s_shadow, uv + o2, 2, cmp_z);
    sum += textureSampleCompareLevel(t_shadow, s_shadow, uv + o3, 2, cmp_z);
    return mix(1.0, sum * 0.25, fade);
}

fn eval_vehicle_bounce(
    world_pos: vec3<f32>,
    N: vec3<f32>,
    albedo: vec3<f32>,
    is_billboard: f32,
) -> vec3<f32> {
    let bounce_str = u_pass.car_bounce_color.w;
    if (bounce_str <= 0.001) {
        return vec3<f32>(0.0);
    }
    let radius = max(u_pass.car_bounce_pos.w, 1.0);
    let to_b = u_pass.car_bounce_pos.xyz - world_pos;
    let dist_sq = dot(to_b, to_b);
    if (dist_sq >= radius * radius) {
        return vec3<f32>(0.0);
    }
    let dist = sqrt(max(dist_sq, 1e-4));
    let L = to_b / dist;
    let r_norm = clamp(dist / radius, 0.0, 1.0);
    let win = 1.0 - r_norm * r_norm;
    let atten = (win * win) / (1.0 + 0.075 * dist_sq);
    // Soft upward hemisphere wrap so tree undersides, banks and bumper lower edges catch the bounce.
    let raw_wrap = clamp(dot(N, L) * 0.55 + 0.45, 0.0, 1.0);
    let wrap = select(raw_wrap, max(raw_wrap, 0.42), is_billboard > 0.5);
    return albedo * u_pass.car_bounce_color.rgb * (bounce_str * atten * wrap);
}

fn eval_point_flash(
    world_pos: vec3<f32>,
    N: vec3<f32>,
    V: vec3<f32>,
    albedo: vec3<f32>,
    spec_gain: f32,
    is_billboard: f32,
    light_pos: vec3<f32>,
    radius: f32,
    color: vec3<f32>,
    intensity: f32,
) -> vec3<f32> {
    if (intensity <= 0.001) {
        return vec3<f32>(0.0);
    }
    let to_l = light_pos - world_pos;
    let dist_sq = dot(to_l, to_l);
    let max_r = max(radius, 1.0);
    if (dist_sq >= max_r * max_r) {
        return vec3<f32>(0.0);
    }
    let dist = sqrt(max(dist_sq, 1e-4));
    let L = to_l / dist;
    let r_norm = clamp(dist / max_r, 0.0, 1.0);
    let win = 1.0 - r_norm * r_norm;
    let atten = (win * win) / (0.35 + 1.15 * dist_sq);
    let raw_ndotl = max(dot(N, L), 0.0);
    let wrap = select(
        clamp(dot(N, L) * 0.72 + 0.28, 0.0, 1.0),
        max(raw_ndotl, 0.45),
        is_billboard > 0.5,
    );
    let irradiance = color * (intensity * atten);
    var out = albedo * irradiance * wrap;
    if (spec_gain > 0.001 && is_billboard < 0.5 && raw_ndotl > 0.001) {
        let H = normalize(L + V);
        let spec = pow(max(dot(N, H), 0.0), 36.0) * spec_gain * 0.55;
        out += irradiance * spec;
    }
    return out / (vec3<f32>(1.0) + out * 0.16);
}

fn eval_headlight_retro_spill(tx: f32, ty: f32, high_beam: f32) -> f32 {
    let ty_cut = -0.025 + 0.14 * clamp(tx, 0.0, 0.55) + high_beam * 0.24;
    let below_mask = smoothstep(-0.95, -0.58, ty);
    let wide_mask = smoothstep(1.28, 0.35, abs(tx));
    let spill_above = smoothstep(ty_cut + 0.55, ty_cut - 0.02, ty) * wide_mask * below_mask;
    return spill_above * (0.18 + 0.26 * high_beam);
}

fn retro_hash21(p: vec2<f32>) -> f32 {
    let q = fract(p * vec2<f32>(123.34, 456.21));
    let r = q + dot(q, q + 45.32);
    return fract(r.x * r.y);
}

fn retro_value_noise(p: vec2<f32>) -> f32 {
    let i = floor(p);
    let f = fract(p);
    let u = f * f * (3.0 - 2.0 * f);
    let a = retro_hash21(i);
    let b = retro_hash21(i + vec2<f32>(1.0, 0.0));
    let c = retro_hash21(i + vec2<f32>(0.0, 1.0));
    let d = retro_hash21(i + vec2<f32>(1.0, 1.0));
    return mix(mix(a, b, u.x), mix(c, d, u.x), u.y);
}

fn retro_hex_grid(p: vec2<f32>) -> vec3<f32> {
    let r = vec2<f32>(1.0, 1.7320508);
    let h = r * 0.5;
    let a = p - r * floor(p / r) - h;
    let pb = p - h;
    let b = pb - r * floor(pb / r) - h;
    let gv = select(b, a, dot(a, a) < dot(b, b));
    let id = p - gv;
    let agv = abs(gv);
    let edge_dist = 0.5 - max(dot(agv, vec2<f32>(0.5, 0.8660254)), agv.x);
    return vec3<f32>(id.x, id.y, clamp(edge_dist, 0.0, 0.5));
}

fn retro_sheeting_mask(albedo: vec3<f32>) -> f32 {
    let paint_luma = dot(albedo, vec3<f32>(0.2126, 0.7152, 0.0722));
    let max_c = max(albedo.r, max(albedo.g, albedo.b));
    let min_c = min(albedo.r, min(albedo.g, albedo.b));
    let chroma = max_c - min_c;
    let sheeting_signal = max(paint_luma, max_c * 0.75 + chroma * 0.38);
    return smoothstep(0.055, 0.22, sheeting_signal);
}

fn eval_retro_sheeting_pattern(
    world_pos: vec3<f32>,
    N: vec3<f32>,
    V: vec3<f32>,
    L: vec3<f32>,
    retro: f32,
    dist: f32,
) -> vec2<f32> {
    let is_prismatic = smoothstep(0.50, 0.80, retro);
    let up_ref = select(vec3<f32>(0.0, 1.0, 0.0), vec3<f32>(0.0, 0.0, 1.0), abs(N.y) > 0.9);
    let T = normalize(cross(up_ref, N));
    let B = normalize(cross(N, T));
    let p2 = vec2<f32>(dot(world_pos, T), dot(world_pos, B));

    // Macro encapsulated honeycomb grid (18 cells/m) so cells read clearly at rally distance.
    let macro_hex = retro_hex_grid(p2 * 18.0);
    let cell_id = macro_hex.xy;
    let edge_dist = macro_hex.z;

    let macro_fade = smoothstep(38.0, 9.0, dist) * is_prismatic;
    let seal = smoothstep(0.04, 0.145, edge_dist);
    // Deep non-retroreflective seal lines (8%) so they survive HDR tonemapping & bloom.
    let seal_retro = mix(1.0, 0.08 + 0.92 * seal, macro_fade);
    let day_seal = mix(1.0, 0.72 + 0.28 * seal, smoothstep(26.0, 5.0, dist) * is_prismatic);

    // Tri-directional cube-corner micro-prism facet orientation per cell + strong twinkle.
    let facet_a = retro_hash21(cell_id + vec2<f32>(17.3, 9.1)) - 0.5;
    let facet_b = retro_hash21(cell_id + vec2<f32>(3.7, 31.4)) - 0.5;
    let sector_id = floor(retro_hash21(cell_id + vec2<f32>(41.2, 13.7)) * 3.0);
    let ang = sector_id * 2.0943951;
    let sector_dir = vec2<f32>(cos(ang), sin(ang)) * 0.22;
    let facet_tilt = vec2<f32>(facet_a, facet_b) * 0.42 + sector_dir;
    let half_vl = normalize(V + L);
    let vl_tb = vec2<f32>(dot(half_vl, T), dot(half_vl, B));
    let cell_resp = clamp(1.02 + dot(vl_tb, facet_tilt) * 2.4 + (facet_a - facet_b) * 0.75, 0.38, 1.85);
    let sparkle_fade = smoothstep(60.0, 7.0, dist) * is_prismatic;
    let sparkle = mix(1.0, cell_resp, sparkle_fade);
    let day_glint = mix(
        1.0,
        clamp(0.94 + dot(vl_tb, facet_tilt) * 0.42 + facet_a * 0.14, 0.84, 1.18),
        smoothstep(26.0, 5.0, dist) * is_prismatic,
    );

    // Fine internal micro-prism crystal grid at close range.
    let fine_hex = retro_hex_grid(p2 * 54.0);
    let fine_a = retro_hash21(fine_hex.xy + vec2<f32>(7.1, 23.9)) - 0.5;
    let fine_mod = clamp(1.0 + fine_a * 0.62, 0.72, 1.35);
    let fine_fade = smoothstep(13.0, 2.5, dist) * is_prismatic;
    let fine_sparkle = mix(1.0, fine_mod, fine_fade);

    return vec2<f32>(seal_retro * sparkle * fine_sparkle, day_seal * day_glint);
}

fn eval_retroreflector_brdf(
    world_pos: vec3<f32>,
    N: vec3<f32>,
    V: vec3<f32>,
    L: vec3<f32>,
    albedo: vec3<f32>,
    retro: f32,
    dist: f32,
    is_front: bool,
) -> vec3<f32> {
    if (!is_front || retro <= 0.001) {
        return vec3<f32>(0.0);
    }
    let ndotl = max(dot(N, L), 0.0);
    if (ndotl <= 0.02) {
        return vec3<f32>(0.0);
    }
    let cos_obs = clamp(dot(V, L), 0.0, 1.0);
    // alpha^2 in deg^2 ~= 2 * (1 - cos(alpha)) * (180/pi)^2
    let alpha_deg_sq = 2.0 * max(1.0 - cos_obs, 0.0) * 3282.806;
    let is_prismatic = smoothstep(0.50, 0.80, retro);

    // Dual-class observation angle lobes: open mid/wide shoulders so signs stay alive & textured at 6-15 m.
    let prism_lobe = exp(-alpha_deg_sq / 1.0) * 5.2
        + exp(-alpha_deg_sq / 12.0) * 2.2
        + exp(-alpha_deg_sq / 68.0) * 0.55;
    let bead_lobe = exp(-alpha_deg_sq / 3.24) * 3.6
        + exp(-alpha_deg_sq / 25.0) * 0.65;
    let obs_lobe = mix(bead_lobe, prism_lobe, is_prismatic);

    // Entrance angle efficiency (flat plateau then sharp TIR drop-off past ~55-65 deg).
    let entrance_prism = smoothstep(0.24, 0.68, ndotl) * (0.76 + 0.24 * ndotl);
    let entrance_bead = smoothstep(0.12, 0.55, ndotl) * (0.55 + 0.45 * ndotl);
    let entrance = mix(entrance_bead, entrance_prism, is_prismatic);

    let pattern = eval_retro_sheeting_pattern(world_pos, N, V, L, retro, dist);

    // Very subtle prismatic RGB dispersion right at the tight retro cone edge.
    let disp_env = exp(-pow(alpha_deg_sq - 0.9, 2.0) * 0.6) * is_prismatic * smoothstep(3.0, 0.0, alpha_deg_sq);
    let chroma_shift = vec3<f32>(1.0) + vec3<f32>(0.045, 0.0, -0.045) * disp_env;

    // Chroma-aware sheeting mask: matte black chevrons stay dark; yellow/white/red reflect.
    let sheeting_mask = retro_sheeting_mask(albedo);
    let paint_luma = dot(albedo, vec3<f32>(0.2126, 0.7152, 0.0722));
    let max_c = max(albedo.r, max(albedo.g, albedo.b));

    // Subtle low-frequency weathering / grime patina.
    let up_ref = select(vec3<f32>(0.0, 1.0, 0.0), vec3<f32>(0.0, 0.0, 1.0), abs(N.y) > 0.9);
    let T = normalize(cross(up_ref, N));
    let B = normalize(cross(N, T));
    let p2 = vec2<f32>(dot(world_pos, T), dot(world_pos, B));
    let wear = 0.88 + 0.16 * retro_value_noise(p2 * 0.8);

    // Preserve chromatic saturation under bright HDR return.
    let pure_tint = albedo / max(max_c, 0.08);
    let retro_color = mix(albedo, pure_tint * max(paint_luma, max_c * 0.65), 0.28);

    return retro_color * (retro * obs_lobe * entrance * pattern.x * sheeting_mask * wear * chroma_shift);
}

fn eval_single_headlight(
    world_pos: vec3<f32>,
    N: vec3<f32>,
    V: vec3<f32>,
    albedo: vec3<f32>,
    spec_gain: f32,
    shininess: f32,
    is_billboard: f32,
    retro: f32,
    is_front: bool,
    lamp_pos: vec3<f32>,
    lamp_dir: vec3<f32>,
    intensity: f32,
    range: f32,
    high_beam: f32,
    shadow_vis: f32,
) -> vec3<f32> {
    if (intensity <= 0.001 || shadow_vis <= 0.001) {
        return vec3<f32>(0.0);
    }
    let to_p = world_pos - lamp_pos;
    let dist_sq = dot(to_p, to_p);
    let max_r = max(range, 1.0);
    let retro_range = max_r * 2.4;
    let has_retro = retro > 0.001 && is_billboard < 0.5 && is_front;
    let eff_max_r = select(max_r, retro_range, has_retro);
    if (dist_sq <= 0.01 || dist_sq >= eff_max_r * eff_max_r) {
        return vec3<f32>(0.0);
    }
    let local_z = dot(to_p, lamp_dir);
    if (local_z <= 0.12) {
        return vec3<f32>(0.0);
    }
    let inv_z = 1.0 / local_z;
    let tx = dot(to_p, u_pass.car_light_right.xyz) * inv_z;
    let ty = dot(to_p, u_pass.car_light_up.xyz) * inv_z;
    if (abs(tx) > 1.35 || ty > 0.65 || ty < -0.95) {
        return vec3<f32>(0.0);
    }

    let ies = eval_headlight_ies(tx, ty, high_beam);
    let retro_spill = eval_headlight_retro_spill(tx, ty, high_beam);
    let retro_ies = select(0.0, max(ies.x, retro_spill), has_retro);
    if (ies.x <= 0.0005 && retro_ies <= 0.0005) {
        return vec3<f32>(0.0);
    }

    let dist = sqrt(dist_sq);
    // Warm 3400K halogen low beam blending toward crisper 4300K rally pod high beam.
    var lamp_color = mix(vec3<f32>(1.0, 0.88, 0.68), vec3<f32>(1.0, 0.95, 0.85), high_beam * 0.65);
    lamp_color += vec3<f32>(-0.08, 0.02, 0.14) * ies.y * 0.35;

    let L = -to_p / dist;
    let raw_ndotl = max(dot(N, L), 0.0);
    let self_guard = smoothstep(0.18, 0.65, local_z);

    var out = vec3<f32>(0.0);
    if (ies.x > 0.0005 && dist_sq < max_r * max_r) {
        let r_norm = clamp(dist / max_r, 0.0, 1.0);
        let win = 1.0 - r_norm * r_norm;
        let atten = (win * win) / (1.85 + 0.018 * dist_sq);
        let diff = select(raw_ndotl, 0.38 + 0.62 * raw_ndotl, is_billboard > 0.5);
        let irradiance = lamp_color * (intensity * ies.x * atten * self_guard * shadow_vis);
        out = albedo * irradiance * diff;

        if (spec_gain > 0.001 && is_billboard < 0.5 && raw_ndotl > 0.001) {
            let H = normalize(L + V);
            let ndoth = max(dot(N, H), 0.0);
            let spec = pow(ndoth, shininess) * spec_gain * smoothstep(0.0, 0.12, raw_ndotl);
            out += irradiance * spec;
        }
        // Gentle per-headlight HDR shoulder keeps diffuse surfaces natural without blowing out.
        out = out / (vec3<f32>(1.0) + out * 0.14);
    }

    if (retro_ies > 0.0005 && raw_ndotl > 0.02) {
        let r_norm_r = clamp(dist / retro_range, 0.0, 1.0);
        let win_r = 1.0 - r_norm_r * r_norm_r;
        let retro_atten = (win_r * win_r) / (1.5 + 0.0065 * dist_sq);
        let retro_irr = lamp_color * (intensity * retro_ies * retro_atten * self_guard * shadow_vis);
        let retro_add = eval_retroreflector_brdf(world_pos, N, V, L, albedo, retro, dist, is_front) * retro_irr;
        // Separate high-ceiling HDR shoulder so dark honeycomb seals (8%) and sparkling
        // prism cells stay sharply defined inside the glow instead of blooming flat.
        out += retro_add / (vec3<f32>(1.0) + retro_add * 0.11);
    }
    return out;
}

fn eval_single_rear_lamp(
    world_pos: vec3<f32>,
    N: vec3<f32>,
    V: vec3<f32>,
    albedo: vec3<f32>,
    spec_gain: f32,
    is_billboard: f32,
    lamp_pos: vec3<f32>,
    rear_dir: vec3<f32>,
    color: vec3<f32>,
    intensity: f32,
    range: f32,
    falloff_k: f32,
    cone_min: f32,
    cone_max: f32,
) -> vec3<f32> {
    if (intensity <= 0.001) {
        return vec3<f32>(0.0);
    }
    let to_p = world_pos - lamp_pos;
    let dist_sq = dot(to_p, to_p);
    let max_r = max(range, 1.0);
    if (dist_sq <= 0.005 || dist_sq >= max_r * max_r) {
        return vec3<f32>(0.0);
    }
    let dist = sqrt(dist_sq);
    let dir = to_p / dist;
    let cone = smoothstep(cone_min, cone_max, dot(dir, rear_dir));
    if (cone <= 0.001) {
        return vec3<f32>(0.0);
    }
    let r_norm = clamp(dist / max_r, 0.0, 1.0);
    let win = 1.0 - r_norm * r_norm;
    let atten = (win * win) / (1.0 + falloff_k * dist_sq);
    let L = -dir;
    let raw_ndotl = max(dot(N, L), 0.0);
    let diff = select(raw_ndotl, 0.45 + 0.55 * raw_ndotl, is_billboard > 0.5);
    let irradiance = color * (intensity * cone * atten);
    var out = albedo * irradiance * diff;
    if (spec_gain > 0.001 && is_billboard < 0.5 && raw_ndotl > 0.001) {
        let H = normalize(L + V);
        let spec = pow(max(dot(N, H), 0.0), 32.0) * spec_gain * 0.45;
        out += irradiance * spec;
    }
    return out;
}

fn eval_vehicle_lights_rear_and_bounce(
    world_pos: vec3<f32>,
    N: vec3<f32>,
    V: vec3<f32>,
    albedo: vec3<f32>,
    spec_gain: f32,
    is_billboard: f32,
) -> vec3<f32> {
    let rear_dir = normalize(-(u_pass.car_headlight_l_dir.xyz + u_pass.car_headlight_r_dir.xyz));
    let tail_l = u_pass.car_taillight_l_pos.w;
    let tail_r = u_pass.car_taillight_r_pos.w;
    let tail_color = vec3<f32>(1.0, 0.06, 0.025);
    let tail_range = 7.5 + clamp(max(tail_l, tail_r), 0.0, 2.5) * 2.5;
    var out = vec3<f32>(0.0);
    out += eval_single_rear_lamp(
        world_pos,
        N,
        V,
        albedo,
        spec_gain,
        is_billboard,
        u_pass.car_taillight_l_pos.xyz,
        rear_dir,
        tail_color,
        tail_l,
        tail_range,
        0.42,
        -0.12,
        0.48,
    );
    out += eval_single_rear_lamp(
        world_pos,
        N,
        V,
        albedo,
        spec_gain,
        is_billboard,
        u_pass.car_taillight_r_pos.xyz,
        rear_dir,
        tail_color,
        tail_r,
        tail_range,
        0.42,
        -0.12,
        0.48,
    );
    out += eval_single_rear_lamp(
        world_pos,
        N,
        V,
        albedo,
        spec_gain,
        is_billboard,
        u_pass.car_reverse_pos.xyz,
        rear_dir,
        vec3<f32>(0.95, 0.97, 1.0),
        u_pass.car_reverse_pos.w,
        14.0,
        0.22,
        0.05,
        0.58,
    );
    out += eval_vehicle_bounce(world_pos, N, albedo, is_billboard);
    out += eval_point_flash(
        world_pos,
        N,
        V,
        albedo,
        spec_gain,
        is_billboard,
        u_pass.car_flame_light_pos.xyz,
        u_pass.car_flame_light_pos.w,
        u_pass.car_flame_light_color.rgb,
        u_pass.car_flame_light_color.w,
    );
    out += eval_point_flash(
        world_pos,
        N,
        V,
        albedo,
        spec_gain,
        is_billboard,
        u_pass.car_spark_light_pos.xyz,
        u_pass.car_spark_light_pos.w,
        u_pass.car_spark_light_color.rgb,
        u_pass.car_spark_light_color.w,
    );
    return out;
}

fn eval_vehicle_lights(
    world_pos: vec3<f32>,
    N: vec3<f32>,
    V: vec3<f32>,
    albedo: vec3<f32>,
    terrain_wetness: f32,
    spec_strength: f32,
    is_billboard: f32,
    retro: f32,
    is_front: bool,
    screen_xy: vec2<f32>,
) -> vec3<f32> {
    let head_l = u_pass.car_headlight_l_pos.w;
    let head_r = u_pass.car_headlight_r_pos.w;
    let tail_l = u_pass.car_taillight_l_pos.w;
    let tail_r = u_pass.car_taillight_r_pos.w;
    let rev_i = u_pass.car_reverse_pos.w;
    let bounce_i = u_pass.car_bounce_color.w;
    let flame_i = u_pass.car_flame_light_color.w;
    let spark_i = u_pass.car_spark_light_color.w;
    if (head_l + head_r + tail_l + tail_r + rev_i + bounce_i + flame_i + spark_i <= 0.001) {
        return vec3<f32>(0.0);
    }

    let range = u_pass.car_headlight_l_dir.w;
    let high_beam = u_pass.car_headlight_r_dir.w;
    let spec_gain = max(spec_strength, terrain_wetness * 0.55);
    let shininess = select(36.0, 84.0, spec_strength > 0.4 || terrain_wetness > 0.35);

    var out = vec3<f32>(0.0);
    if (head_l + head_r > 0.001) {
        let sm_vis = sample_headlight_shadow_map(world_pos, N, screen_xy);
        out += eval_single_headlight(
            world_pos,
            N,
            V,
            albedo,
            spec_gain,
            shininess,
            is_billboard,
            retro,
            is_front,
            u_pass.car_headlight_l_pos.xyz,
            u_pass.car_headlight_l_dir.xyz,
            head_l,
            range,
            high_beam,
            sm_vis,
        );
        out += eval_single_headlight(
            world_pos,
            N,
            V,
            albedo,
            spec_gain,
            shininess,
            is_billboard,
            retro,
            is_front,
            u_pass.car_headlight_r_pos.xyz,
            u_pass.car_headlight_r_dir.xyz,
            head_r,
            range,
            high_beam,
            sm_vis,
        );
    }
    out += eval_vehicle_lights_rear_and_bounce(world_pos, N, V, albedo, spec_gain, is_billboard);
    return out;
}
