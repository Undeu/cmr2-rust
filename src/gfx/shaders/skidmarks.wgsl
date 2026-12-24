// #include "common_pass_uniforms.wgsl"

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

struct VertexIn {
    @location(0) position: vec3<f32>,
    @location(1) uv: vec2<f32>,
    @location(2) color: vec4<f32>,
    @location(3) aux: vec4<f32>,
    @location(4) normal: vec3<f32>,
};

struct VertexOut {
    @builtin(position) clip_position: vec4<f32>,
    @location(0) uv: vec2<f32>,
    @location(1) tint: vec4<f32>,
    @location(2) aux: vec4<f32>,
    @location(3) world_pos: vec3<f32>,
    @location(4) world_normal: vec3<f32>,
    @location(5) distance_to_camera: f32,
};

// #include "common_effects_preamble.wgsl"

fn hash21(p: vec2<f32>) -> f32 {
    var p3 = fract(vec3<f32>(p.x, p.y, p.x) * 0.1031);
    p3 += dot(p3, p3.yzx + 33.33);
    return fract((p3.x + p3.y) * p3.z);
}

fn value_noise(p: vec2<f32>) -> f32 {
    let i = floor(p);
    let f = fract(p);
    let u = f * f * (3.0 - 2.0 * f);
    let a = hash21(i);
    let b = hash21(i + vec2<f32>(1.0, 0.0));
    let c = hash21(i + vec2<f32>(0.0, 1.0));
    let d = hash21(i + vec2<f32>(1.0, 1.0));
    return mix(mix(a, b, u.x), mix(c, d, u.x), u.y);
}

fn fbm2(p: vec2<f32>) -> f32 {
    var sum = 0.0;
    sum += 0.62 * value_noise(p);
    sum += 0.38 * value_noise(p * 2.07 + vec2<f32>(13.7, 7.3));
    return sum;
}

fn sample_shadow_fast(world_pos: vec3<f32>, world_normal: vec3<f32>) -> f32 {
    if (u_pass.sun_color.w <= 0.001) {
        return 1.0;
    }
    let bias_pos = world_pos + world_normal * 0.06;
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

fn eval_mark_headlight(
    world_pos: vec3<f32>,
    normal: vec3<f32>,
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
    let falloff = (atten * atten) / (1.0 + 0.035 * dist_sq);
    let ndl = max(dot(normal, -L), 0.25);
    let tint = mix(vec3<f32>(1.0, 0.90, 0.72), vec3<f32>(1.0, 0.95, 0.85), high_beam * 0.6);
    return tint * (intensity * cone * falloff * ndl * 0.55);
}

fn eval_mark_rear_lamp(
    world_pos: vec3<f32>,
    lamp_pos: vec3<f32>,
    rear_dir: vec3<f32>,
    color: vec3<f32>,
    intensity: f32,
    range: f32,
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
    let falloff = (atten * atten) / (1.0 + 0.9 * dist_sq);
    return color * (intensity * 0.45 * rear_cone * falloff);
}

fn eval_mark_point_light(
    world_pos: vec3<f32>,
    light_pos: vec3<f32>,
    radius: f32,
    color: vec3<f32>,
    intensity: f32,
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
    let atten = (win * win) / (0.45 + 1.15 * dist_sq);
    return color * (intensity * 0.55 * atten);
}

fn eval_dynamic_car_lights(world_pos: vec3<f32>, normal: vec3<f32>) -> vec3<f32> {
    let range = u_pass.car_headlight_l_dir.w;
    let high_beam = u_pass.car_headlight_r_dir.w;
    var contrib = vec3<f32>(0.0);
    contrib += eval_mark_headlight(
        world_pos,
        normal,
        u_pass.car_headlight_l_pos.xyz,
        u_pass.car_headlight_l_dir.xyz,
        u_pass.car_headlight_l_pos.w,
        range,
        high_beam,
    );
    contrib += eval_mark_headlight(
        world_pos,
        normal,
        u_pass.car_headlight_r_pos.xyz,
        u_pass.car_headlight_r_dir.xyz,
        u_pass.car_headlight_r_pos.w,
        range,
        high_beam,
    );
    let rear_dir = normalize(-(u_pass.car_headlight_l_dir.xyz + u_pass.car_headlight_r_dir.xyz));
    let tail_color = vec3<f32>(1.0, 0.08, 0.04);
    contrib += eval_mark_rear_lamp(
        world_pos,
        u_pass.car_taillight_l_pos.xyz,
        rear_dir,
        tail_color,
        u_pass.car_taillight_l_pos.w,
        6.5,
    );
    contrib += eval_mark_rear_lamp(
        world_pos,
        u_pass.car_taillight_r_pos.xyz,
        rear_dir,
        tail_color,
        u_pass.car_taillight_r_pos.w,
        6.5,
    );
    contrib += eval_mark_rear_lamp(
        world_pos,
        u_pass.car_reverse_pos.xyz,
        rear_dir,
        vec3<f32>(0.95, 0.97, 1.0),
        u_pass.car_reverse_pos.w,
        8.0,
    );
    contrib += eval_mark_point_light(
        world_pos,
        u_pass.car_flame_light_pos.xyz,
        u_pass.car_flame_light_pos.w,
        u_pass.car_flame_light_color.rgb,
        u_pass.car_flame_light_color.w,
    );
    contrib += eval_mark_point_light(
        world_pos,
        u_pass.car_spark_light_pos.xyz,
        u_pass.car_spark_light_pos.w,
        u_pass.car_spark_light_color.rgb,
        u_pass.car_spark_light_color.w,
    );
    return contrib;
}

@vertex
fn vs_main(in: VertexIn) -> VertexOut {
    let clip = u_pass.view_proj * vec4<f32>(in.position, 1.0);
    var out: VertexOut;
    out.clip_position = clip;
    out.uv = in.uv;
    out.tint = in.color;
    out.aux = in.aux;
    out.world_pos = in.position;
    out.world_normal = in.normal;
    out.distance_to_camera = clip.w;
    return out;
}

@fragment
fn fs_main(in: VertexOut) -> @location(0) vec4<f32> {
    let base_alpha = in.tint.a;
    if (base_alpha <= 0.004) {
        discard;
    }

    let x = in.uv.x * 2.0 - 1.0;
    let ax = abs(x);
    let v = in.uv.y;
    let wp = in.world_pos.xz;

    let style = i32(round(in.aux.x));
    let smear = clamp(in.aux.y, 0.0, 1.0);
    let gloss_in = clamp(in.aux.z, 0.0, 1.0);
    let lat_bias = clamp(in.aux.w, -1.0, 1.0);

    var N = vec3<f32>(0.0, 1.0, 0.0);
    if (dot(in.world_normal, in.world_normal) > 1e-4) {
        N = normalize(in.world_normal);
    }

    let dx_dp = dpdx(in.world_pos);
    let dy_dp = dpdy(in.world_pos);
    let du_x = dpdx(in.uv.x);
    let du_y = dpdy(in.uv.x);
    var across = dx_dp * du_x + dy_dp * du_y;
    let across_len = length(across);
    if (across_len > 1e-5) {
        across = across / across_len;
    } else {
        across = vec3<f32>(1.0, 0.0, 0.0);
    }
    across = normalize(across - N * dot(across, N) + vec3<f32>(1e-5, 0.0, 0.0));

    let n_low = fbm2(wp * 6.5);
    let n_med = value_noise(wp * 18.0 + vec2<f32>(5.2, 1.3));
    let n_fine = value_noise(wp * 38.0 + vec2<f32>(-9.1, 4.7));
    let edge_noise = (n_low - 0.5) * 0.38 + (n_med - 0.5) * 0.20;

    var mask = 0.0;
    var shade_mod = 1.0;
    var rut_tilt = 0.0;
    var spec_strength = gloss_in * 0.12;
    var spec_power = 24.0;

    if (style == 0) {
        // Asphalt: feathered rubber ribs + tarmac micro-grain breakup.
        let tarmac_grain = value_noise(wp * 28.0);
        let border = smoothstep(1.0, 0.72, ax + (tarmac_grain - 0.5) * 0.09);
        let shoulder = 1.0 + 0.32 * clamp(x * lat_bias, 0.0, 1.0) * smoothstep(0.25, 0.78, ax);
        let grooves = 0.5 + 0.5 * cos(x * 13.5);
        let ribs = mix(0.32, 1.0, smoothstep(0.18, 0.78, grooves));
        let sipe = mix(0.88, 1.0, smoothstep(0.2, 0.8, 0.5 + 0.5 * sin(v * 24.0 + x * 4.0)));
        let tread = mix(ribs * sipe, 0.90, smear * 0.85);
        let grain_mask = mix(0.80, 1.06, tarmac_grain);
        let long_var = mix(0.84, 1.0, fbm2(vec2<f32>(x * 2.5, v * 0.9)));
        mask = border * tread * grain_mask * long_var * clamp(shoulder, 0.8, 1.25);
        shade_mod = mix(1.08, 0.84, smoothstep(0.4, 1.0, smear) * 0.65);
        spec_strength = gloss_in * 0.32;
        spec_power = 44.0;
    } else if (style == 1) {
        // Gravel: ultra-soft, noise-dissolved edges, melted into underlying stones.
        let edge_mask = smoothstep(0.96, 0.20, ax + edge_noise);
        let pebbles = mix(0.42, 1.0, n_med * 0.55 + n_fine * 0.45);
        let rake = mix(0.72, 1.0, value_noise(vec2<f32>(x * 5.5, v * 0.7 + n_low * 0.6)));
        let center_trough = 1.0 - 0.16 * smoothstep(0.0, 0.4, ax);
        mask = edge_mask * pebbles * rake * center_trough;
        shade_mod = mix(0.88, 1.12, n_med);
        rut_tilt = -x * 0.14 * edge_mask;
        spec_strength = gloss_in * 0.08;
        spec_power = 16.0;
    } else if (style == 2) {
        // Soil: soft organic edges, slightly denser trough than gravel.
        let edge_mask = smoothstep(0.96, 0.24, ax + edge_noise * 0.85);
        let clods = mix(0.50, 1.0, n_med * 0.6 + n_fine * 0.4);
        let lug = mix(0.80, 1.0, 0.5 + 0.5 * cos(v * 15.0 - ax * 3.5));
        let tread = mix(lug, 0.94, smear * 0.75);
        mask = edge_mask * clods * tread;
        shade_mod = mix(0.84, 1.10, n_low);
        rut_tilt = -x * 0.20 * edge_mask;
        spec_strength = gloss_in * 0.14;
        spec_power = 20.0;
    } else if (style == 3) {
        // Mud: soft squished edges, rally chevron lugs smearing into glossy ruts.
        let edge_mask = smoothstep(0.98, 0.28, ax + edge_noise * 0.70);
        let chev = 0.5 + 0.5 * cos(v * 18.0 - ax * 4.5);
        let lug = mix(0.45, 1.0, smoothstep(0.25, 0.80, chev));
        let tread = mix(lug, 0.95, smear * 0.78);
        let center_wet = 1.0 - smoothstep(0.0, 0.75, ax);
        mask = edge_mask * tread * mix(0.75, 1.0, n_med);
        shade_mod = mix(1.06, 0.72, center_wet * 0.7);
        rut_tilt = -x * 0.28 * edge_mask;
        spec_strength = max(gloss_in, 0.45) * mix(0.25, 0.75, center_wet);
        spec_power = 52.0;
    } else if (style == 4) {
        // Snow: powdery feathered edges, winter tread & 3D recessed trough normal.
        let edge_mask = smoothstep(0.96, 0.26, ax + edge_noise * 0.75);
        let chev = 0.5 + 0.5 * cos(v * 20.0 - ax * 5.2);
        let winter_tread = mix(0.58, 1.0, smoothstep(0.2, 0.8, chev));
        let tread = mix(winter_tread, 0.92, smear * 0.72);
        let powder = mix(0.68, 1.0, n_fine);
        mask = edge_mask * tread * powder;
        shade_mod = mix(1.04, 0.82, (1.0 - ax * ax) * 0.75);
        rut_tilt = -x * 0.34 * edge_mask;
        spec_strength = gloss_in * 0.24;
        spec_power = 34.0;
    } else if (style == 5) {
        // Grass: irregular streaky/fibrous edges, grass-blade longitudinal breakup.
        let edge_mask = smoothstep(0.95, 0.22, ax + edge_noise);
        let blades = mix(0.42, 1.0, value_noise(vec2<f32>(x * 9.0 + n_low * 1.2, v * 1.6)));
        let breakup = mix(0.62, 1.0, n_med);
        mask = edge_mask * blades * breakup;
        shade_mod = mix(0.82, 1.12, n_fine);
        rut_tilt = -x * 0.14 * edge_mask;
        spec_strength = gloss_in * 0.08;
        spec_power = 18.0;
    } else {
        // Ice: fine parallel stud/scratch score lines + soft frosty core.
        let edge_mask = smoothstep(0.94, 0.32, ax + edge_noise * 0.45);
        let scratch = pow(0.5 + 0.5 * cos(x * 36.0 + n_low * 2.0), 4.0);
        let frosty = mix(0.18, 0.52, n_fine) * smoothstep(0.85, 0.1, ax);
        mask = edge_mask * max(scratch * 0.95, frosty);
        shade_mod = mix(0.95, 1.16, scratch);
        spec_strength = max(gloss_in, 0.55) * 0.65;
        spec_power = 72.0;
    }

    let alpha = clamp(base_alpha * mask, 0.0, 0.95);
    if (alpha < 0.005) {
        discard;
    }

    let N_eff = normalize(N + across * rut_tilt);
    let albedo = srgb_to_linear(in.tint.rgb) * shade_mod;
    let L = u_pass.sun_dir.xyz;
    let V = normalize(u_pass.camera_pos.xyz - in.world_pos);

    let shadow = select(
        1.0,
        sample_shadow_fast(in.world_pos, N),
        in.distance_to_camera < 185.0,
    );
    let ndotl_wrap = clamp((dot(N_eff, L) + 0.25) / 1.25, 0.0, 1.0);
    let ambient = mix(u_pass.ground_ambient.rgb, u_pass.sky_ambient.rgb, 0.5 + 0.5 * N_eff.y);
    let car_lights = eval_dynamic_car_lights(in.world_pos, N_eff);
    var spec = vec3<f32>(0.0);
    if (spec_strength > 0.002) {
        let H = normalize(L + V);
        let ndh = max(dot(N_eff, H), 0.0);
        let sun_spec = pow(ndh, spec_power) * spec_strength * shadow;
        let refl_dir = reflect(-V, N_eff);
        let env_sky = sample_sky_lut(normalize(vec3<f32>(refl_dir.x, max(refl_dir.y, 0.02), refl_dir.z)));
        let ndv = max(dot(N_eff, V), 0.0);
        let fresnel = 0.04 + 0.96 * pow(1.0 - ndv, 5.0);
        spec = u_pass.sun_color.rgb * (u_pass.sun_dir.w * sun_spec)
            + env_sky * (fresnel * spec_strength * 0.55);
    }
    let lit = albedo * (ambient + u_pass.sun_color.rgb * (u_pass.sun_dir.w * ndotl_wrap * shadow) + car_lights) + spec;

    let color = apply_aerial_perspective(
        lit,
        in.world_pos,
        u_pass.camera_pos.xyz,
        in.distance_to_camera,
    );
    return vec4<f32>(color * alpha, alpha);
}
