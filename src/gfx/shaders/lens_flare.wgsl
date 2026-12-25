struct LensUniforms {
    // x = sun_uv.x, y = sun_uv.y, z = sun_in_front (0 or 1), w = sun_radius_uv
    sun_screen: vec4<f32>,
    // rgb = normalized warm/white solar tint, w = effective_sun_vis (0..1)
    sun_color_vis: vec4<f32>,
    // x = aspect, y = veiling_strength, z = starburst_strength, w = ghost_strength
    params0: vec4<f32>,
    // x = dirt_strength, y = is_cockpit (0 or 1), z = expected_sun_luma, w = cloud_attenuation
    params1: vec4<f32>,
    // x = depth_w, y = depth_h, z = time_sec, w = god_rays_strength
    params2: vec4<f32>,
    inv_vp: mat4x4<f32>,
    headlight_shadow_vp: mat4x4<f32>,
    // xyz = camera world pos, w = volumetric scatter density
    cam_pos_scatter: vec4<f32>,
    // xyz = left headlight world pos, w = intensity
    head_l_pos: vec4<f32>,
    // xyz = left headlight unit dir, w = range (m)
    head_l_dir: vec4<f32>,
    // xyz = right headlight world pos, w = intensity
    head_r_pos: vec4<f32>,
    // xyz = right headlight unit dir, w = high beam factor (0..1)
    head_r_dir: vec4<f32>,
    // xyz = unit car right vector, w = headlight shadow map active (layer 2)
    light_right: vec4<f32>,
    // xyz = unit car up vector, w = volumetric strength (0..1)
    light_up: vec4<f32>,
    // x,y = left headlight screen UV, z = facing*atten*intensity, w = projected ndc_z
    head_l_screen: vec4<f32>,
    // x,y = right headlight screen UV, z = facing*atten*intensity, w = projected ndc_z
    head_r_screen: vec4<f32>,
};

@group(0) @binding(0)
var t_depth: texture_2d<f32>;
@group(0) @binding(1)
var t_hdr: texture_2d<f32>;
@group(0) @binding(2)
var t_bloom: texture_2d<f32>;
@group(0) @binding(3)
var t_dirt: texture_2d<f32>;
@group(0) @binding(4)
var s_lin: sampler;
@group(0) @binding(5)
var<uniform> u: LensUniforms;
@group(0) @binding(6)
var t_shadow: texture_depth_2d_array;
@group(0) @binding(7)
var s_shadow: sampler_comparison;

struct VertexOut {
    @builtin(position) clip_position: vec4<f32>,
    @location(0) uv: vec2<f32>,
    @location(1) @interpolate(flat) sun_occ: f32,
    @location(2) @interpolate(flat) head_l_vis: f32,
    @location(3) @interpolate(flat) head_r_vis: f32,
};

fn compute_headlight_occlusion(head_screen: vec4<f32>, depth_dims: vec2<i32>) -> f32 {
    if (head_screen.z <= 0.005) {
        return 0.0;
    }
    let h_uv = head_screen.xy;
    let off_edge = max(max(-h_uv.x, h_uv.x - 1.0), max(-h_uv.y, h_uv.y - 1.0));
    if (off_edge >= 0.25) {
        return 0.0;
    }
    let h_z = head_screen.w;
    if (h_z <= 0.0 || h_z >= 1.0) {
        return 0.0;
    }
    // 5-tap depth occlusion test around projected lamp origin (evaluated in vertex shader)
    var vis = 0.0;
    let offs = array<vec2<f32>, 5>(
        vec2<f32>(0.0, 0.0),
        vec2<f32>(0.004, 0.0),
        vec2<f32>(-0.004, 0.0),
        vec2<f32>(0.0, 0.006),
        vec2<f32>(0.0, -0.006),
    );
    for (var i = 0; i < 5; i = i + 1) {
        let suv = clamp(h_uv + offs[i], vec2<f32>(0.001, 0.001), vec2<f32>(0.999, 0.999));
        let px = clamp(vec2<i32>(suv * vec2<f32>(depth_dims)), vec2<i32>(0, 0), depth_dims - vec2<i32>(1, 1));
        let d_scene = textureLoad(t_depth, px, 0).r;
        vis += select(0.0, 1.0, d_scene + 0.004 >= h_z);
    }
    return vis * 0.2;
}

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

    let depth_dims = vec2<i32>(max(i32(u.params2.x), 1), max(i32(u.params2.y), 1));
    let sun_uv = u.sun_screen.xy;
    let sun_in_front = u.sun_screen.z;
    let sun_radius_uv = u.sun_screen.w;
    let sun_vis = u.sun_color_vis.w;
    let off_edge = max(
        max(-sun_uv.x, sun_uv.x - 1.0),
        max(-sun_uv.y, sun_uv.y - 1.0),
    );
    var occ = 0.0;
    if (sun_in_front > 0.5 && sun_vis > 0.005 && off_edge < 0.35) {
        let aspect = max(u.params0.x, 0.5);
        let is_cockpit = u.params1.y;
        let expected_luma = u.params1.z;
        occ = compute_sun_occlusion(
            sun_uv,
            sun_radius_uv,
            aspect,
            is_cockpit,
            expected_luma,
            depth_dims,
        );
    }
    out.sun_occ = occ;
    out.head_l_vis = compute_headlight_occlusion(u.head_l_screen, depth_dims);
    out.head_r_vis = compute_headlight_occlusion(u.head_r_screen, depth_dims);
    return out;
}

fn sanitize(c: vec3<f32>) -> vec3<f32> {
    return select(vec3<f32>(0.0), min(c, vec3<f32>(64.0)), c >= vec3<f32>(0.0));
}

fn luma(c: vec3<f32>) -> f32 {
    return dot(c, vec3<f32>(0.2126, 0.7152, 0.0722));
}

fn ign(p: vec2<f32>) -> f32 {
    return fract(52.9829189 * fract(dot(p, vec2<f32>(0.06711056, 0.00583715))));
}

fn sample_sun_occlusion_point(
    center_uv: vec2<f32>,
    offset_norm: vec2<f32>,
    radius_uv: f32,
    aspect: f32,
    is_cockpit: f32,
    expected_luma: f32,
    depth_dims: vec2<i32>,
) -> f32 {
    let uv = clamp(
        center_uv + vec2<f32>(offset_norm.x / aspect, offset_norm.y) * radius_uv,
        vec2<f32>(0.001, 0.001),
        vec2<f32>(0.999, 0.999),
    );
    let px = clamp(
        vec2<i32>(uv * vec2<f32>(depth_dims)),
        vec2<i32>(0, 0),
        depth_dims - vec2<i32>(1, 1),
    );
    let d = textureLoad(t_depth, px, 0).r;
    let hdr_rgb = sanitize(textureSampleLevel(t_hdr, s_lin, uv, 0.0).rgb);
    let hdr_l = luma(hdr_rgb);
    let sky_clear = d >= 0.99985;
    let lo = max(expected_luma * 0.14, 0.85);
    let hi = max(expected_luma * 0.32, 1.85);
    let hdr_confirm = smoothstep(lo, hi, hdr_l);
    if (is_cockpit >= 0.5) {
        // In cockpit view, Alpha::Glass windshield has depth_write = true, so clear glass
        // writes depth < 1.0 while transmitting the blazing HDR solar disc. Opaque roof,
        // sunstrip, A-pillars, trees, and terrain have low HDR luma and occlude cleanly.
        return select(hdr_confirm, 1.0, sky_clear);
    }
    return select(0.0, mix(0.25, 1.0, hdr_confirm), sky_clear);
}

fn compute_sun_occlusion(
    sun_uv: vec2<f32>,
    radius_uv: f32,
    aspect: f32,
    is_cockpit: f32,
    expected_luma: f32,
    depth_dims: vec2<i32>,
) -> f32 {
    let center = clamp(sun_uv, vec2<f32>(0.002, 0.002), vec2<f32>(0.998, 0.998));
    let r = max(radius_uv * 1.15, 0.006);
    var acc = 0.0;
    // 13-point Vogel disk (golden angle = 2.39996323 rad)
    acc += sample_sun_occlusion_point(center, vec2<f32>(0.0, 0.0), r, aspect, is_cockpit, expected_luma, depth_dims);
    for (var i = 1; i < 13; i = i + 1) {
        let fi = f32(i);
        let rad = sqrt(fi / 12.5);
        let ang = fi * 2.39996323;
        let off = vec2<f32>(cos(ang), sin(ang)) * rad;
        acc += sample_sun_occlusion_point(center, off, r, aspect, is_cockpit, expected_luma, depth_dims);
    }
    return acc * (1.0 / 13.0);
}

fn hex_sdf(p_in: vec2<f32>, radius: f32) -> f32 {
    let p = abs(p_in);
    let d = max(p.x * 0.8660254 + p.y * 0.5, p.y);
    return d - radius;
}

fn ghost_hex(
    uv: vec2<f32>,
    sun_uv: vec2<f32>,
    axis: vec2<f32>,
    t: f32,
    radius: f32,
    disp: f32,
    aspect: f32,
    tint: vec3<f32>,
    intensity: f32,
) -> vec3<f32> {
    let c_r = sun_uv + axis * (t * (1.0 - disp));
    let c_g = sun_uv + axis * t;
    let c_b = sun_uv + axis * (t * (1.0 + disp));

    let dr = hex_sdf((uv - c_r) * vec2<f32>(aspect, 1.0), radius);
    let dg = hex_sdf((uv - c_g) * vec2<f32>(aspect, 1.0), radius);
    let db = hex_sdf((uv - c_b) * vec2<f32>(aspect, 1.0), radius);

    let feather = max(radius * 0.42, 0.008);
    let vr = 1.0 - smoothstep(-feather * 0.35, feather, dr);
    let vg = 1.0 - smoothstep(-feather * 0.35, feather, dg);
    let vb = 1.0 - smoothstep(-feather * 0.35, feather, db);

    // Subtle bright rim typical of coated multi-element optics
    let rim_r = exp(-abs(dr) / max(radius * 0.18, 0.004)) * 0.38;
    let rim_g = exp(-abs(dg) / max(radius * 0.18, 0.004)) * 0.38;
    let rim_b = exp(-abs(db) / max(radius * 0.18, 0.004)) * 0.38;

    return vec3<f32>(vr + rim_r, vg + rim_g, vb + rim_b) * tint * intensity;
}

fn ghost_orb(
    uv: vec2<f32>,
    sun_uv: vec2<f32>,
    axis: vec2<f32>,
    t: f32,
    radius: f32,
    disp: f32,
    aspect: f32,
    tint: vec3<f32>,
    intensity: f32,
) -> vec3<f32> {
    let c_r = sun_uv + axis * (t * (1.0 - disp));
    let c_g = sun_uv + axis * t;
    let c_b = sun_uv + axis * (t * (1.0 + disp));

    let lr = length((uv - c_r) * vec2<f32>(aspect, 1.0)) / radius;
    let lg = length((uv - c_g) * vec2<f32>(aspect, 1.0)) / radius;
    let lb = length((uv - c_b) * vec2<f32>(aspect, 1.0)) / radius;

    let vr = pow(max(1.0 - lr, 0.0), 2.2);
    let vg = pow(max(1.0 - lg, 0.0), 2.2);
    let vb = pow(max(1.0 - lb, 0.0), 2.2);
    return vec3<f32>(vr, vg, vb) * tint * intensity;
}

fn ghost_ring(
    uv: vec2<f32>,
    sun_uv: vec2<f32>,
    axis: vec2<f32>,
    t: f32,
    radius: f32,
    thickness: f32,
    disp: f32,
    aspect: f32,
    tint: vec3<f32>,
    intensity: f32,
) -> vec3<f32> {
    let c_r = sun_uv + axis * (t * (1.0 - disp));
    let c_g = sun_uv + axis * t;
    let c_b = sun_uv + axis * (t * (1.0 + disp));

    let lr = length((uv - c_r) * vec2<f32>(aspect, 1.0));
    let lg = length((uv - c_g) * vec2<f32>(aspect, 1.0));
    let lb = length((uv - c_b) * vec2<f32>(aspect, 1.0));

    let vr = exp(-pow((lr - radius) / thickness, 2.0));
    let vg = exp(-pow((lg - radius) / thickness, 2.0));
    let vb = exp(-pow((lb - radius) / thickness, 2.0));
    return vec3<f32>(vr, vg, vb) * tint * intensity;
}

fn hg_phase(cos_theta: f32, g: f32) -> f32 {
    let ct = clamp(cos_theta, -1.0, 1.0);
    let g2 = g * g;
    let d = max(1.0 + g2 - 2.0 * g * ct, 1e-3);
    return (1.0 - g2) / (12.5663706 * d * sqrt(d));
}

fn eval_volumetric_ies(tx: f32, ty: f32, high_beam: f32) -> f32 {
    let ty_cut = -0.02 + 0.12 * clamp(tx, 0.0, 0.55) + high_beam * 0.24;
    let cutoff = smoothstep(ty_cut + 0.14, ty_cut - 0.06, ty);
    let below_mask = smoothstep(-0.92, -0.45, ty);
    let wide_mask = smoothstep(1.25, 0.45, abs(tx));
    let dx_low = tx * 1.65;
    let dy_low = (ty + 0.14) * 2.55;
    let low_lobe = exp(-(dx_low * dx_low + dy_low * dy_low)) * 0.85;
    let dx_hi = tx * 3.0;
    let dy_hi = (ty - 0.01) * 4.4;
    let hi_lobe = exp(-(dx_hi * dx_hi + dy_hi * dy_hi)) * 1.35 * high_beam;
    return (low_lobe + hi_lobe) * cutoff * below_mask * wide_mask;
}

fn eval_volumetric_lamp(
    p: vec3<f32>,
    rd: vec3<f32>,
    lamp_pos: vec3<f32>,
    lamp_dir: vec3<f32>,
    intensity: f32,
    range: f32,
    high_beam: f32,
) -> f32 {
    if (intensity <= 0.01) {
        return 0.0;
    }
    let to_p = p - lamp_pos;
    let dist_sq = dot(to_p, to_p);
    let max_r = max(range * 0.65, 1.0);
    if (dist_sq <= 0.04 || dist_sq >= max_r * max_r) {
        return 0.0;
    }
    let local_z = dot(to_p, lamp_dir);
    if (local_z <= 0.22) {
        return 0.0;
    }
    let inv_z = 1.0 / local_z;
    let tx = dot(to_p, u.light_right.xyz) * inv_z;
    let ty = dot(to_p, u.light_up.xyz) * inv_z;
    if (abs(tx) > 1.25 || ty > 0.55 || ty < -0.92) {
        return 0.0;
    }
    let ies = eval_volumetric_ies(tx, ty, high_beam);
    if (ies <= 0.001) {
        return 0.0;
    }
    let atten = 1.0 / (1.0 + 0.045 * dist_sq);
    let near_fade = smoothstep(0.22, 1.35, local_z);
    let cos_s = dot(lamp_dir, -rd);
    let phase = mix(hg_phase(cos_s, 0.68), hg_phase(cos_s, -0.22), 0.30);
    return intensity * ies * atten * near_fade * phase;
}

fn eval_headlight_flare(
    uv: vec2<f32>,
    head_screen: vec4<f32>,
    vis: f32,
    aspect: f32,
    veiling_strength: f32,
    starburst_strength: f32,
    high_beam: f32,
) -> vec3<f32> {
    let strength = head_screen.z;
    if (strength <= 0.005 || vis <= 0.01) {
        return vec3<f32>(0.0);
    }
    let h_uv = head_screen.xy;
    let off_edge = max(max(-h_uv.x, h_uv.x - 1.0), max(-h_uv.y, h_uv.y - 1.0));
    if (off_edge >= 0.25) {
        return vec3<f32>(0.0);
    }
    let edge_fade = 1.0 - smoothstep(0.0, 0.25, off_edge);
    let power = strength * vis * edge_fade;
    let delta = (uv - h_uv) * vec2<f32>(aspect, 1.0);
    let dist = length(delta);
    let tint = mix(vec3<f32>(1.0, 0.88, 0.66), vec3<f32>(1.0, 0.95, 0.86), high_beam * 0.6);

    var acc = 0.0;
    if (veiling_strength > 0.001) {
        let wide = exp(-dist * 4.5) * 0.16;
        let tight = exp(-dist * 24.0) * 0.42;
        acc += (wide + tight) * max(veiling_strength, 0.35);
    }
    if (starburst_strength > 0.001) {
        let theta = atan2(delta.y, delta.x);
        let blades6 = pow(abs(cos(theta * 3.0 + 0.18)), 22.0);
        let radial = exp(-dist * 8.5) / (1.0 + dist * 20.0);
        acc += blades6 * radial * max(starburst_strength, 0.35) * 1.45;
    }
    return tint * (acc * power);
}

@fragment
fn fs_main(in: VertexOut) -> @location(0) vec4<f32> {
    let uv = in.uv;
    let aspect = max(u.params0.x, 0.5);
    let veiling_strength = u.params0.y;
    let starburst_strength = u.params0.z;
    let ghost_strength = u.params0.w;
    let dirt_strength = u.params1.x;
    let is_cockpit = u.params1.y;
    let expected_luma = u.params1.z;
    let cloud_atten = u.params1.w;

    let sun_uv = u.sun_screen.xy;
    let sun_in_front = u.sun_screen.z;
    let sun_radius_uv = u.sun_screen.w;
    let sun_tint = u.sun_color_vis.rgb;
    let sun_vis = u.sun_color_vis.w;
    let god_rays_strength = u.params2.w;

    var flare = vec3<f32>(0.0);
    var glare_energy = vec3<f32>(0.0);

    let off_edge = max(
        max(-sun_uv.x, sun_uv.x - 1.0),
        max(-sun_uv.y, sun_uv.y - 1.0),
    );
    let depth_dims = vec2<i32>(max(i32(u.params2.x), 1), max(i32(u.params2.y), 1));

    if (sun_in_front > 0.5 && sun_vis > 0.005 && off_edge < 0.35) {
        let occ = in.sun_occ;
        let sun_power = occ * sun_vis * cloud_atten;

        if (sun_power > 0.001) {
            let onscreen_fade = 1.0 - smoothstep(0.0, 0.14, off_edge);
            let veiling_fade = 1.0 - smoothstep(0.0, 0.34, off_edge);
            let delta = (uv - sun_uv) * vec2<f32>(aspect, 1.0);
            let dist = length(delta);

            // 1. Veiling glare (natural forward scatter in lens / windshield / eye)
            if (veiling_strength > 0.001) {
                let wide = exp(-dist * 2.5) * 0.11;
                let mid = exp(-dist * 7.5) * 0.20;
                let tight = exp(-dist * 22.0) * 0.24;
                let veil = sun_tint * ((wide + mid + tight) * sun_power * veiling_strength * veiling_fade);
                flare += veil;
                glare_energy += veil * 1.4;
            }

            // 2. Iris diffraction starburst
            if (starburst_strength > 0.001 && onscreen_fade > 0.001) {
                let theta = atan2(delta.y, delta.x);
                let blades6 = pow(abs(cos(theta * 3.0 + 0.28)), 28.0);
                let blades12 = pow(abs(cos(theta * 6.0 - 0.15)), 48.0) * 0.35;
                let radial = exp(-dist * 6.5) / (1.0 + dist * 16.0);
                // Soften spikes slightly in cockpit (human ciliary corona vs camera iris)
                let spike_mix = mix(blades6 + blades12, (blades6 * 0.65 + 0.12), is_cockpit);
                let burst = sun_tint * (spike_mix * radial * sun_power * starburst_strength * onscreen_fade * 1.35);
                flare += burst;
                glare_energy += burst * 0.5;
            }

            // 3. Multi-element optical ghosts (Exterior & ReplayTv only; zero in Cockpit/Studio)
            if (ghost_strength > 0.001 && onscreen_fade > 0.001) {
                let axis = (vec2<f32>(0.5, 0.5) - sun_uv) * 2.0;
                let center_dist = length((sun_uv - vec2<f32>(0.5, 0.5)) * vec2<f32>(aspect, 1.0));
                // Gently modulate ghosts when sun is dead-center vs mid-frame
                let axis_weight = smoothstep(0.03, 0.22, center_dist);
                let g_scale = sun_power * ghost_strength * onscreen_fade * (0.35 + 0.65 * axis_weight);

                var ghosts = vec3<f32>(0.0);
                // Primary subtle warm/cyan coated reflections across the optical axis
                ghosts += ghost_orb(uv, sun_uv, axis, 0.34, 0.065, 0.032, aspect, vec3<f32>(1.00, 0.86, 0.66), 0.10);
                ghosts += ghost_hex(uv, sun_uv, axis, 0.62, 0.042, 0.028, aspect, vec3<f32>(0.76, 0.94, 1.00), 0.075);
                ghosts += ghost_orb(uv, sun_uv, axis, 0.92, 0.026, 0.020, aspect, vec3<f32>(1.00, 0.90, 0.72), 0.11);
                ghosts += ghost_ring(uv, sun_uv, axis, 1.24, 0.095, 0.013, 0.038, aspect, vec3<f32>(0.72, 0.90, 1.00), 0.065);
                ghosts += ghost_hex(uv, sun_uv, axis, 1.52, 0.068, 0.042, aspect, vec3<f32>(0.98, 0.78, 0.88), 0.055);
                ghosts += ghost_orb(uv, sun_uv, axis, 1.88, 0.110, 0.045, aspect, vec3<f32>(0.70, 0.95, 0.84), 0.045);
                // Subtle counter-ghost near the sun
                ghosts += ghost_hex(uv, sun_uv, axis, -0.26, 0.034, 0.024, aspect, vec3<f32>(1.00, 0.84, 0.64), 0.065);

                flare += ghosts * sun_tint * g_scale;
            }
        }
    }

    // 3b. Screen-Space Crepuscular Rays (God Rays) streaming past trees, ridges, and pillars
    if (god_rays_strength > 0.001 && sun_in_front > 0.5 && sun_vis > 0.005 && off_edge < 0.42) {
        let delta_sun = sun_uv - uv;
        let dist_aspect = length(delta_sun * vec2<f32>(aspect, 1.0));
        let radial_env = exp(-dist_aspect * 1.95);
        if (radial_env > 0.015) {
            let max_len = 0.52;
            let ray_len = length(delta_sun);
            let step_vec = delta_sun * (min(ray_len, max_len) / max(ray_len, 1e-4)) * (1.0 / 24.0);
            let jitter = ign(in.clip_position.xy);
            var pos = uv + step_vec * jitter;
            var decay = 1.0;
            var shaft_sum = 0.0;
            let sky_luma_thresh = max(expected_luma * 0.075, 0.52);
            for (var s = 0; s < 24; s = s + 1) {
                let suv = clamp(pos, vec2<f32>(0.001, 0.001), vec2<f32>(0.999, 0.999));
                let px = clamp(
                    vec2<i32>(suv * vec2<f32>(depth_dims)),
                    vec2<i32>(0, 0),
                    depth_dims - vec2<i32>(1, 1),
                );
                let d = textureLoad(t_depth, px, 0).r;
                var open_sky = select(0.0, 1.0, d >= 0.99985);
                if (is_cockpit >= 0.5 && open_sky < 0.5) {
                    let h = sanitize(textureSampleLevel(t_hdr, s_lin, suv, 0.0).rgb);
                    open_sky = smoothstep(sky_luma_thresh * 0.65, sky_luma_thresh * 1.4, luma(h));
                }
                shaft_sum += open_sky * decay;
                decay *= 0.925;
                pos += step_vec;
            }
            let veiling_fade = 1.0 - smoothstep(0.0, 0.42, off_edge);
            let shafts = sun_tint * ((shaft_sum / 24.0) * radial_env * god_rays_strength * sun_vis * cloud_atten * veiling_fade * 0.32);
            flare += shafts;
            glare_energy += shafts * 0.6;
        }
    }

    // 3c. Volumetric Headlight Beams (half-res raymarch with layer-2 shadow map occlusion)
    let head_sum = u.head_l_pos.w + u.head_r_pos.w;
    let scatter_d = u.cam_pos_scatter.w;
    let vol_strength = u.light_up.w;
    if (head_sum > 0.01 && scatter_d > 0.003 && vol_strength > 0.01) {
        let ro = u.cam_pos_scatter.xyz;
        let ndc_xy = vec2<f32>(uv.x * 2.0 - 1.0, 1.0 - uv.y * 2.0);
        let far_h = u.inv_vp * vec4<f32>(ndc_xy, 1.0, 1.0);
        let world_far = far_h.xyz / max(far_h.w, 1e-4);
        let rd = normalize(world_far - ro);

        let depth_px = clamp(
            vec2<i32>(uv * vec2<f32>(depth_dims)),
            vec2<i32>(0, 0),
            depth_dims - vec2<i32>(1, 1),
        );
        let scene_depth = textureLoad(t_depth, depth_px, 0).r;
        var t_scene = 45.0;
        if (scene_depth < 0.9999) {
            let p_h = u.inv_vp * vec4<f32>(ndc_xy, scene_depth, 1.0);
            let world_p = p_h.xyz / max(p_h.w, 1e-4);
            t_scene = length(world_p - ro);
        }
        // In cockpit view, Alpha::Glass windshield writes depth < 1.0 (~0.8m away).
        if (is_cockpit >= 0.5 && t_scene < 2.2) {
            t_scene = 38.0;
        }

        let mid_pos = (u.head_l_pos.xyz + u.head_r_pos.xyz) * 0.5;
        let mid_dir = normalize(u.head_l_dir.xyz + u.head_r_dir.xyz);
        let beam_range = max(u.head_l_dir.w, 20.0);
        let high_beam = u.head_r_dir.w;
        let sphere_c = mid_pos + mid_dir * (beam_range * 0.42);
        let sphere_r = beam_range * 0.52;
        let oc = ro - sphere_c;
        let b_half = dot(oc, rd);
        let c_term = dot(oc, oc) - sphere_r * sphere_r;
        let disc = b_half * b_half - c_term;
        if (disc > 0.0) {
            let sd = sqrt(disc);
            let t_min_s = -b_half - sd;
            let t_max_s = -b_half + sd;
            let t_start = max(t_min_s, select(0.55, 1.60, is_cockpit >= 0.5));
            let t_end = min(t_max_s, min(t_scene, 38.0));
            if (t_end > t_start + 0.05) {
                let jitter = ign(in.clip_position.xy);
                let has_shadow = u.light_right.w > 0.5;
                let vol_tint = mix(vec3<f32>(1.0, 0.89, 0.70), vec3<f32>(1.0, 0.95, 0.86), high_beam * 0.55);
                var prev_t = t_start;
                var accum = 0.0;
                for (var i = 0; i < 20; i = i + 1) {
                    let s = (f32(i) + jitter) * (1.0 / 20.0);
                    let t = mix(t_start, t_end, s * s);
                    let dt_seg = max(t - prev_t, 0.0);
                    prev_t = t;
                    let p = ro + rd * t;
                    var sample_e = eval_volumetric_lamp(
                        p,
                        rd,
                        u.head_l_pos.xyz,
                        u.head_l_dir.xyz,
                        u.head_l_pos.w,
                        beam_range,
                        high_beam,
                    );
                    sample_e += eval_volumetric_lamp(
                        p,
                        rd,
                        u.head_r_pos.xyz,
                        u.head_r_dir.xyz,
                        u.head_r_pos.w,
                        beam_range,
                        high_beam,
                    );
                    if (sample_e > 0.0005 && has_shadow) {
                        let sh_clip = u.headlight_shadow_vp * vec4<f32>(p, 1.0);
                        if (sh_clip.w > 0.1) {
                            let sh_ndc = sh_clip.xyz / sh_clip.w;
                            let sh_uv = vec2<f32>(sh_ndc.x * 0.5 + 0.5, 0.5 - sh_ndc.y * 0.5);
                            if (sh_uv.x > 0.004 && sh_uv.x < 0.996 && sh_uv.y > 0.004 && sh_uv.y < 0.996 && sh_ndc.z > 0.0 && sh_ndc.z < 1.0) {
                                let sh_vis = textureSampleCompareLevel(
                                    t_shadow,
                                    s_shadow,
                                    sh_uv,
                                    2,
                                    clamp(sh_ndc.z - 0.0005, 0.0, 1.0),
                                );
                                sample_e *= sh_vis;
                            }
                        }
                    }
                    accum += sample_e * dt_seg;
                }
                let vol_scale = select(0.095, 0.042, is_cockpit >= 0.5);
                let vol_rad = min(accum * scatter_d * vol_strength * vol_scale, 1.6);
                flare += vol_tint * vol_rad;
            }
        }
    }

    // 3d. Night headlight starburst, veiling glare & lens dirt illumination
    let hl_flare_l = eval_headlight_flare(
        uv,
        u.head_l_screen,
        in.head_l_vis,
        aspect,
        veiling_strength,
        starburst_strength,
        u.head_r_dir.w,
    );
    let hl_flare_r = eval_headlight_flare(
        uv,
        u.head_r_screen,
        in.head_r_vis,
        aspect,
        veiling_strength,
        starburst_strength,
        u.head_r_dir.w,
    );
    let hl_flare = hl_flare_l + hl_flare_r;
    flare += hl_flare;
    glare_energy += hl_flare * 1.15;

    // 4. Lens / Windshield Dirt illuminated EXCLUSIVELY by bloom + sun veiling glare
    if (dirt_strength > 0.001) {
        let bloom_rgb = sanitize(textureSampleLevel(t_bloom, s_lin, uv, 0.0).rgb);
        // Aspect-centered UV so dust circles stay circular on 16:9 / 21:9
        let dirt_uv = (uv - vec2<f32>(0.5, 0.5)) * vec2<f32>(1.0, 1.0 / aspect) + vec2<f32>(0.5, 0.5);
        let dirt_tex = textureSampleLevel(t_dirt, s_lin, clamp(dirt_uv, vec2<f32>(0.0), vec2<f32>(1.0)), 0.0).rgb;
        // R = fine bokeh dust, G = organic smudge, B = faint cockpit wiper arcs
        let ext_mask = dirt_tex.r * 0.72 + dirt_tex.g * 0.42;
        let cockpit_mask = dirt_tex.r * 0.34 + dirt_tex.g * 0.46 + dirt_tex.b * 0.58;
        let dirt_mask = mix(ext_mask, cockpit_mask, is_cockpit);

        // Energy driver: wide bloom + solar veiling glare, gently clamped so it stays refined
        let driver = min(bloom_rgb * 0.22 + glare_energy * 0.95, vec3<f32>(4.0));
        flare += driver * (dirt_mask * dirt_strength);
    }

    return vec4<f32>(max(flare, vec3<f32>(0.0)), 1.0);
}
