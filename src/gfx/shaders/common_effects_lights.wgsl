// Shared dynamic vehicle lighting for translucent/decal shaders (effects, smoke, skidmarks).
// Requires common_sky.wgsl (hg_phase, safe_normalize) and u_pass in scope.

fn eval_fx_headlight(
    world_pos: vec3<f32>,
    normal: vec3<f32>,
    view_dir: vec3<f32>,
    scatter_g: f32,
    use_mie: bool,
    ndl_floor: f32,
    dist_k: f32,
    lamp_pos: vec3<f32>,
    lamp_dir: vec3<f32>,
    intensity: f32,
    range: f32,
    high_beam: f32,
) -> vec3<f32> {
    if (intensity <= 0.001) {
        return vec3<f32>(0.0);
    }
    let to_p = world_pos - lamp_pos;
    let dist_sq = dot(to_p, to_p);
    let max_r = max(range, 1.0);
    if (dist_sq <= 0.01 || dist_sq >= max_r * max_r) {
        return vec3<f32>(0.0);
    }
    let dist = sqrt(dist_sq);
    let L = to_p / dist;
    let cone_min = mix(0.76, 0.68, high_beam);
    let cone = smoothstep(cone_min, 0.94, dot(L, lamp_dir));
    if (cone <= 0.001) {
        return vec3<f32>(0.0);
    }
    let atten = clamp(1.0 - dist / max_r, 0.0, 1.0);
    let falloff = (atten * atten) / (1.0 + dist_k * dist_sq);
    var response = max(dot(normal, -L), ndl_floor);
    if (use_mie) {
        let phase = mix(0.35, min(hg_phase(dot(view_dir, L), scatter_g) * 6.0, 2.5), 0.55);
        let wrap = 0.5 + 0.5 * dot(normal, -L);
        response = phase * wrap;
    }
    let tint = mix(vec3<f32>(1.0, 0.90, 0.72), vec3<f32>(1.0, 0.95, 0.85), high_beam * 0.6);
    return tint * (intensity * cone * falloff * response * 0.55);
}

fn eval_fx_rear_lamp(
    world_pos: vec3<f32>,
    lamp_pos: vec3<f32>,
    rear_dir: vec3<f32>,
    color: vec3<f32>,
    intensity: f32,
    range: f32,
    gain: f32,
    dist_k: f32,
) -> vec3<f32> {
    if (intensity <= 0.001) {
        return vec3<f32>(0.0);
    }
    let to_p = world_pos - lamp_pos;
    let dist_sq = dot(to_p, to_p);
    let max_r = max(range, 1.0);
    if (dist_sq <= 0.0025 || dist_sq >= max_r * max_r) {
        return vec3<f32>(0.0);
    }
    let dist = sqrt(dist_sq);
    let dir = to_p / dist;
    let rear_cone = smoothstep(-0.08, 0.48, dot(dir, rear_dir));
    let atten = clamp(1.0 - dist / max_r, 0.0, 1.0);
    let falloff = (atten * atten) / (1.0 + dist_k * dist_sq);
    return color * (intensity * gain * rear_cone * falloff);
}

fn eval_fx_point_light(
    world_pos: vec3<f32>,
    light_pos: vec3<f32>,
    radius: f32,
    color: vec3<f32>,
    intensity: f32,
    gain: f32,
    dist_k: f32,
) -> vec3<f32> {
    if (intensity <= 0.001) {
        return vec3<f32>(0.0);
    }
    let to_p = world_pos - light_pos;
    let dist_sq = dot(to_p, to_p);
    let max_r = max(radius, 1.0);
    if (dist_sq >= max_r * max_r) {
        return vec3<f32>(0.0);
    }
    let r_norm = clamp(sqrt(dist_sq) / max_r, 0.0, 1.0);
    let win = 1.0 - r_norm * r_norm;
    let atten = (win * win) / (0.45 + dist_k * dist_sq);
    return color * (intensity * gain * atten);
}

fn eval_fx_car_lights(
    world_pos: vec3<f32>,
    normal: vec3<f32>,
    view_dir: vec3<f32>,
    scatter_g: f32,
    use_mie: bool,
    ndl_floor: f32,
    head_dist_k: f32,
    rear_range: f32,
    rev_range: f32,
    rear_gain: f32,
    rear_dist_k: f32,
    point_gain: f32,
    point_dist_k: f32,
) -> vec3<f32> {
    let range = u_pass.car_headlight_l_dir.w;
    let high_beam = u_pass.car_headlight_r_dir.w;
    var contrib = vec3<f32>(0.0);
    contrib += eval_fx_headlight(
        world_pos, normal, view_dir, scatter_g, use_mie, ndl_floor, head_dist_k,
        u_pass.car_headlight_l_pos.xyz, u_pass.car_headlight_l_dir.xyz, u_pass.car_headlight_l_pos.w,
        range, high_beam,
    );
    contrib += eval_fx_headlight(
        world_pos, normal, view_dir, scatter_g, use_mie, ndl_floor, head_dist_k,
        u_pass.car_headlight_r_pos.xyz, u_pass.car_headlight_r_dir.xyz, u_pass.car_headlight_r_pos.w,
        range, high_beam,
    );
    let rear_dir = safe_normalize(-(u_pass.car_headlight_l_dir.xyz + u_pass.car_headlight_r_dir.xyz));
    let tail_color = vec3<f32>(1.0, 0.08, 0.04);
    contrib += eval_fx_rear_lamp(
        world_pos, u_pass.car_taillight_l_pos.xyz, rear_dir, tail_color,
        u_pass.car_taillight_l_pos.w, rear_range, rear_gain, rear_dist_k,
    );
    contrib += eval_fx_rear_lamp(
        world_pos, u_pass.car_taillight_r_pos.xyz, rear_dir, tail_color,
        u_pass.car_taillight_r_pos.w, rear_range, rear_gain, rear_dist_k,
    );
    contrib += eval_fx_rear_lamp(
        world_pos, u_pass.car_reverse_pos.xyz, rear_dir, vec3<f32>(0.95, 0.97, 1.0),
        u_pass.car_reverse_pos.w, rev_range, rear_gain, rear_dist_k,
    );
    contrib += eval_fx_point_light(
        world_pos, u_pass.car_flame_light_pos.xyz, u_pass.car_flame_light_pos.w,
        u_pass.car_flame_light_color.rgb, u_pass.car_flame_light_color.w, point_gain, point_dist_k,
    );
    contrib += eval_fx_point_light(
        world_pos, u_pass.car_spark_light_pos.xyz, u_pass.car_spark_light_pos.w,
        u_pass.car_spark_light_color.rgb, u_pass.car_spark_light_color.w, point_gain, point_dist_k,
    );
    return contrib;
}
