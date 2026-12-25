// Requires common_sky.wgsl + u_pass, t_shadow, s_shadow in scope.

fn sample_shadow_cascade(
    world_pos: vec3<f32>,
    world_normal: vec3<f32>,
    ndotl: f32,
    light_vp: mat4x4<f32>,
    texel_size: f32,
    layer: i32,
    is_mirror: bool,
    screen_xy: vec2<f32>,
    edge_min: f32,
    normal_bias_scale: f32,
    pcf_radius_texels: f32,
    depth_bias: f32,
) -> vec2<f32> {
    let normal_bias = world_normal * (texel_size * normal_bias_scale * (0.85 + 1.65 * (1.0 - ndotl)));
    let clip = light_vp * vec4<f32>(world_pos + normal_bias, 1.0);
    let ndc = clip.xyz / max(clip.w, 1e-5);
    let uv = vec2<f32>(ndc.x * 0.5 + 0.5, 0.5 - ndc.y * 0.5);
    let depth = ndc.z;
    let edge_max = 1.0 - edge_min;
    if (uv.x <= edge_min || uv.x >= edge_max || uv.y <= edge_min || uv.y >= edge_max || depth <= 0.0 || depth >= 1.0) {
        return vec2<f32>(1.0, 0.0);
    }
    let edge_dist = min(min(uv.x, 1.0 - uv.x), min(uv.y, 1.0 - uv.y));
    let fade = smoothstep(edge_min, 0.08, edge_dist);
    let cmp_z = clamp(depth - depth_bias, 0.0, 1.0);
    if (is_mirror) {
        let s = textureSampleCompareLevel(t_shadow, s_shadow, uv, layer, cmp_z);
        return vec2<f32>(s, fade);
    }
    let inv_res = u_pass.shadow_params.y;
    let ign = fract(52.9829189 * fract(dot(screen_xy, vec2<f32>(0.06711056, 0.00583715))));
    let angle = ign * 6.2831853;
    let ca = cos(angle);
    let sa = sin(angle);
    let r = pcf_radius_texels * inv_res;
    let p0 = vec2<f32>(-0.613, 0.627);
    let p1 = vec2<f32>(0.751, 0.431);
    let p2 = vec2<f32>(-0.491, -0.713);
    let p3 = vec2<f32>(0.531, -0.587);
    let o0 = vec2<f32>(p0.x * ca - p0.y * sa, p0.x * sa + p0.y * ca) * r;
    let o1 = vec2<f32>(p1.x * ca - p1.y * sa, p1.x * sa + p1.y * ca) * r;
    let o2 = vec2<f32>(p2.x * ca - p2.y * sa, p2.x * sa + p2.y * ca) * r;
    let o3 = vec2<f32>(p3.x * ca - p3.y * sa, p3.x * sa + p3.y * ca) * r;
    var sum = 0.0;
    sum += textureSampleCompareLevel(t_shadow, s_shadow, uv + o0, layer, cmp_z);
    sum += textureSampleCompareLevel(t_shadow, s_shadow, uv + o1, layer, cmp_z);
    sum += textureSampleCompareLevel(t_shadow, s_shadow, uv + o2, layer, cmp_z);
    sum += textureSampleCompareLevel(t_shadow, s_shadow, uv + o3, layer, cmp_z);
    return vec2<f32>(sum * 0.25, fade);
}

fn sample_shadow_csm(
    world_pos: vec3<f32>,
    world_normal: vec3<f32>,
    ndotl: f32,
    is_mirror: bool,
    screen_xy: vec2<f32>,
) -> f32 {
    let c0 = sample_shadow_cascade(
        world_pos,
        world_normal,
        ndotl,
        u_pass.light_vp_0,
        u_pass.fog_params.z,
        0,
        is_mirror,
        screen_xy,
        0.002,
        1.0,
        1.35,
        0.00035,
    );
    if (c0.y >= 0.999) {
        return mix(1.0, c0.x, u_pass.sun_color.w);
    }
    let c1 = sample_shadow_cascade(
        world_pos,
        world_normal,
        ndotl,
        u_pass.light_vp_1,
        u_pass.fog_params.w,
        1,
        is_mirror,
        screen_xy,
        0.002,
        1.0,
        1.35,
        0.00035,
    );
    let s1 = mix(1.0, c1.x, c1.y);
    return mix(1.0, mix(s1, c0.x, c0.y), u_pass.sun_color.w);
}

fn sample_shadow_fast(world_pos: vec3<f32>, world_normal: vec3<f32>, normal_bias: f32) -> f32 {
    if (u_pass.sun_color.w <= 0.001) {
        return 1.0;
    }
    let bias_pos = world_pos + world_normal * normal_bias;
    let clip0 = u_pass.light_vp_0 * vec4<f32>(bias_pos, 1.0);
    let ndc0 = clip0.xyz / max(clip0.w, 1e-5);
    let uv0 = vec2<f32>(ndc0.x * 0.5 + 0.5, 0.5 - ndc0.y * 0.5);
    if (uv0.x > 0.004 && uv0.x < 0.996 && uv0.y > 0.004 && uv0.y < 0.996 && ndc0.z > 0.0 && ndc0.z < 1.0) {
        let s = textureSampleCompareLevel(t_shadow, s_shadow, uv0, 0, clamp(ndc0.z - 0.0005, 0.0, 1.0));
        return mix(1.0, s, u_pass.sun_color.w);
    }
    let clip1 = u_pass.light_vp_1 * vec4<f32>(bias_pos, 1.0);
    let ndc1 = clip1.xyz / max(clip1.w, 1e-5);
    let uv1 = vec2<f32>(ndc1.x * 0.5 + 0.5, 0.5 - ndc1.y * 0.5);
    if (uv1.x > 0.004 && uv1.x < 0.996 && uv1.y > 0.004 && uv1.y < 0.996 && ndc1.z > 0.0 && ndc1.z < 1.0) {
        let s = textureSampleCompareLevel(t_shadow, s_shadow, uv1, 1, clamp(ndc1.z - 0.0005, 0.0, 1.0));
        return mix(1.0, s, u_pass.sun_color.w);
    }
    return 1.0;
}

fn sample_volumetric_shafts(
    cam_pos: vec3<f32>,
    view_dir: vec3<f32>,
    dist: f32,
    screen_xy: vec2<f32>,
) -> f32 {
    let march_end = min(dist, 115.0);
    let march_start = 4.0;
    if (march_end <= march_start) {
        return 0.0;
    }
    let ign = fract(52.9829189 * fract(dot(screen_xy, vec2<f32>(0.06711056, 0.00583715))));
    let step_len = (march_end - march_start) * 0.25;
    var lit_acc = 0.0;
    for (var i = 0; i < 4; i++) {
        let t = march_start + (f32(i) + ign) * step_len;
        let p = cam_pos + view_dir * t;
        let clip = u_pass.light_vp_1 * vec4<f32>(p, 1.0);
        let ndc = clip.xyz / max(clip.w, 1e-5);
        let uv = vec2<f32>(ndc.x * 0.5 + 0.5, 0.5 - ndc.y * 0.5);
        let depth = ndc.z;
        if (uv.x > 0.004 && uv.x < 0.996 && uv.y > 0.004 && uv.y < 0.996 && depth > 0.0 && depth < 1.0) {
            lit_acc += textureSampleCompareLevel(t_shadow, s_shadow, uv, 1, clamp(depth - 0.0004, 0.0, 1.0));
        } else {
            lit_acc += 1.0;
        }
    }
    return lit_acc * 0.25;
}

fn apply_aerial_perspective_scene(
    lit: vec3<f32>,
    world_pos: vec3<f32>,
    cam_pos: vec3<f32>,
    dist: f32,
    fog_start: f32,
    fog_end: f32,
    is_mirror: bool,
    screen_xy: vec2<f32>,
) -> vec3<f32> {
    let base = apply_aerial_perspective_base(lit, world_pos, cam_pos, dist, fog_start, fog_end);
    let vol_str = u_pass.atmo_extra.y;
    if (u_pass.fog_color.w < 0.5 || is_mirror || vol_str <= 0.005 || u_pass.sun_color.w <= 0.01) {
        return base;
    }
    let delta = world_pos - cam_pos;
    let true_dist = max(length(delta), 1e-3);
    let V = delta / true_dist;
    let cos_sun = clamp(dot(V, u_pass.sun_dir.xyz), -1.0, 1.0);
    if (true_dist <= 8.0 || cos_sun <= 0.15) {
        return base;
    }
    let mie_p = min(hg_phase(cos_sun, u_pass.atmo_mie.z), 12.0);
    let shaft_vis = sample_volumetric_shafts(cam_pos, V, true_dist, screen_xy);
    let near_tau = (u_pass.atmo_mie.x + u_pass.atmo_extra.z) * min(true_dist, 115.0) * 1.4;
    let shaft_amt = (1.0 - exp(-near_tau)) * vol_str * mie_p * shaft_vis * smoothstep(0.15, 0.55, cos_sun);
    return base + u_pass.sun_color.rgb * (u_pass.sun_dir.w * shaft_amt);
}
