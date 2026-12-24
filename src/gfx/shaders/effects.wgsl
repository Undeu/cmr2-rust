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

@group(1) @binding(0)
var t_tex: texture_2d<f32>;
@group(1) @binding(1)
var s_tex: sampler;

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
    @location(2) glow: f32,
    @location(3) ground_tint: f32,
    @location(4) world_pos: vec3<f32>,
    @location(5) world_normal: vec3<f32>,
    @location(6) distance_to_camera: f32,
    @location(7) spark_core: f32,
};

// #include "common_effects_preamble.wgsl"

fn sample_shadow_fast(world_pos: vec3<f32>, world_normal: vec3<f32>) -> f32 {
    if (u_pass.sun_color.w <= 0.001) {
        return 1.0;
    }
    let bias_pos = world_pos + world_normal * 0.08;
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

// Dynamic car lights (independent L/R headlights + rear taillights/brake + reverse glow).
fn eval_effects_headlight(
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
    let ndl = max(dot(normal, -L), 0.35);
    let tint = mix(vec3<f32>(1.0, 0.90, 0.72), vec3<f32>(1.0, 0.95, 0.85), high_beam * 0.6);
    return tint * (intensity * cone * falloff * ndl * 0.55);
}

fn eval_effects_rear_lamp(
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

fn eval_effects_point_light(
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

fn eval_dynamic_car_lights(world_pos: vec3<f32>, normal: vec3<f32>, view_dir: vec3<f32>) -> vec3<f32> {
    let _v = view_dir;
    let range = u_pass.car_headlight_l_dir.w;
    let high_beam = u_pass.car_headlight_r_dir.w;
    var contrib = vec3<f32>(0.0);
    contrib += eval_effects_headlight(
        world_pos,
        normal,
        u_pass.car_headlight_l_pos.xyz,
        u_pass.car_headlight_l_dir.xyz,
        u_pass.car_headlight_l_pos.w,
        range,
        high_beam,
    );
    contrib += eval_effects_headlight(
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
    contrib += eval_effects_rear_lamp(
        world_pos,
        u_pass.car_taillight_l_pos.xyz,
        rear_dir,
        tail_color,
        u_pass.car_taillight_l_pos.w,
        6.5,
    );
    contrib += eval_effects_rear_lamp(
        world_pos,
        u_pass.car_taillight_r_pos.xyz,
        rear_dir,
        tail_color,
        u_pass.car_taillight_r_pos.w,
        6.5,
    );
    contrib += eval_effects_rear_lamp(
        world_pos,
        u_pass.car_reverse_pos.xyz,
        rear_dir,
        vec3<f32>(0.95, 0.97, 1.0),
        u_pass.car_reverse_pos.w,
        8.0,
    );
    contrib += eval_effects_point_light(
        world_pos,
        u_pass.car_flame_light_pos.xyz,
        u_pass.car_flame_light_pos.w,
        u_pass.car_flame_light_color.rgb,
        u_pass.car_flame_light_color.w,
    );
    contrib += eval_effects_point_light(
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
    out.glow = in.aux.x;
    out.ground_tint = in.aux.y;
    out.spark_core = in.aux.z;
    out.world_pos = in.position;
    out.world_normal = in.normal;
    out.distance_to_camera = clip.w;
    return out;
}

@fragment
fn fs_main(in: VertexOut) -> @location(0) vec4<f32> {
    var stamp = textureSample(t_tex, s_tex, in.uv);
    if (in.ground_tint > 0.5) {
        let luma = dot(stamp.rgb, vec3<f32>(0.2126, 0.7152, 0.0722));
        let norm_luma = clamp(luma / 0.62, 0.0, 1.35);
        stamp = vec4<f32>(vec3<f32>(norm_luma), stamp.a);
    }
    let tint_lin = srgb_to_linear(in.tint.rgb);
    let alpha = in.tint.a * stamp.a;
    if (in.glow > 0.5) {
        var sample_rgb = stamp.rgb;
        var sample_a = alpha;
        if (in.spark_core > 0.5) {
            sample_rgb = stamp.rgb * stamp.rgb * stamp.rgb;
            sample_a = in.tint.a * stamp.a * stamp.a;
        }
        let light = sample_rgb * tint_lin * (sample_a * in.glow);
        if (max(light.r, max(light.g, light.b)) < 0.004) {
            discard;
        }
        return vec4<f32>(light, 0.0);
    }
    if (alpha < 0.006) {
        discard;
    }

    let albedo = stamp.rgb * tint_lin;
    let L = u_pass.sun_dir.xyz;
    var N = vec3<f32>(0.0, 1.0, 0.0);
    if (dot(in.world_normal, in.world_normal) > 1e-4) {
        N = normalize(in.world_normal);
    } else {
        N = normalize(vec3<f32>(0.0, 0.85, 0.0) + L * 0.25);
    }

    let shadow = select(
        1.0,
        sample_shadow_fast(in.world_pos, N),
        in.distance_to_camera < 185.0,
    );
    let ndotl_wrap = clamp((dot(N, L) + 0.35) / 1.35, 0.0, 1.0);
    let ambient = mix(u_pass.ground_ambient.rgb, u_pass.sky_ambient.rgb, 0.5 + 0.5 * N.y);
    let V = normalize(u_pass.camera_pos.xyz - in.world_pos);
    let car_lights = eval_dynamic_car_lights(in.world_pos, N, V);
    let lit = albedo * (ambient + u_pass.sun_color.rgb * (u_pass.sun_dir.w * ndotl_wrap * shadow) + car_lights);

    let color = apply_aerial_perspective(
        lit,
        in.world_pos,
        u_pass.camera_pos.xyz,
        in.distance_to_camera,
    );
    return vec4<f32>(color * alpha, alpha);
}
