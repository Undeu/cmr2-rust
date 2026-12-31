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
// #include "common_shadows.wgsl"
// #include "common_effects_lights.wgsl"

fn eval_dynamic_car_lights(world_pos: vec3<f32>, normal: vec3<f32>, view_dir: vec3<f32>) -> vec3<f32> {
    return eval_fx_car_lights(
        world_pos,
        normal,
        view_dir,
        0.0,
        false,
        0.35,
        0.035,
        6.5,
        8.0,
        0.45,
        0.9,
        0.55,
        1.15,
    );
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

struct MrtOut {
    @location(0) color: vec4<f32>,
    @location(1) velocity: vec2<f32>,
};

fn eval_effect_color(in: VertexOut) -> vec4<f32> {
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
        N = safe_normalize(in.world_normal);
    } else {
        N = safe_normalize(vec3<f32>(0.0, 0.85, 0.0) + L * 0.25);
    }

    let shadow = select(
        1.0,
        sample_shadow_fast(in.world_pos, N, 0.08),
        in.distance_to_camera < 185.0,
    );
    let ndotl_wrap = clamp((dot(N, L) + 0.35) / 1.35, 0.0, 1.0);
    let ambient = mix(u_pass.ground_ambient.rgb, u_pass.sky_ambient.rgb, 0.5 + 0.5 * N.y);
    let V = safe_normalize(u_pass.camera_pos.xyz - in.world_pos);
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

@fragment
fn fs_main(in: VertexOut) -> @location(0) vec4<f32> {
    return eval_effect_color(in);
}

@fragment
fn fs_main_mrt(in: VertexOut) -> MrtOut {
    var out: MrtOut;
    out.color = eval_effect_color(in);
    out.velocity = vec2<f32>(0.0);
    return out;
}
