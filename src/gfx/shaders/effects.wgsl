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

// Dynamic car lights (headlights cone + rear taillights / brake lights glow).
fn eval_dynamic_car_lights(world_pos: vec3<f32>, normal: vec3<f32>, view_dir: vec3<f32>) -> vec3<f32> {
    let _v = view_dir;
    var contrib = vec3<f32>(0.0);
    let head_i = u_pass.car_headlight_pos.w;
    if (head_i > 0.001) {
        let to_p = world_pos - u_pass.car_headlight_pos.xyz;
        let dist = length(to_p);
        let range = max(u_pass.car_headlight_dir.w, 1.0);
        if (dist > 0.1 && dist < range) {
            let L = to_p / dist;
            let cone = smoothstep(0.76, 0.94, dot(L, u_pass.car_headlight_dir.xyz));
            let atten = clamp(1.0 - dist / range, 0.0, 1.0);
            let falloff = (atten * atten) / (1.0 + 0.04 * dist * dist);
            let ndl = max(dot(normal, -L), 0.35);
            contrib += vec3<f32>(1.0, 0.92, 0.78) * (head_i * cone * falloff * ndl);
        }
    }
    let tail_i = u_pass.car_taillight_pos.w;
    if (tail_i > 0.001) {
        let to_p = world_pos - u_pass.car_taillight_pos.xyz;
        let dist = length(to_p);
        if (dist < 14.0) {
            let atten = clamp(1.0 - dist / 14.0, 0.0, 1.0);
            let falloff = (atten * atten) / (1.0 + 0.25 * dist * dist);
            contrib += vec3<f32>(1.0, 0.08, 0.04) * (tail_i * falloff);
        }
    }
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
        let light = stamp.rgb * tint_lin * alpha;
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

    var lit = albedo;
    if (u_pass.sky_ambient.w > 0.5) {
        let ndotl = max(dot(N, L), 0.0);
        let intensity = 0.69 + 0.31 * ndotl;
        lit = albedo * pow(intensity, 2.2);
    } else {
        let shadow = select(
            1.0,
            sample_shadow_fast(in.world_pos, N),
            in.distance_to_camera < 185.0,
        );
        let ndotl_wrap = clamp((dot(N, L) + 0.35) / 1.35, 0.0, 1.0);
        let ambient = mix(u_pass.ground_ambient.rgb, u_pass.sky_ambient.rgb, 0.5 + 0.5 * N.y);
        let V = normalize(u_pass.camera_pos.xyz - in.world_pos);
        let car_lights = eval_dynamic_car_lights(in.world_pos, N, V);
        lit = albedo * (ambient + u_pass.sun_color.rgb * (u_pass.sun_dir.w * ndotl_wrap * shadow) + car_lights);
    }

    let color = apply_aerial_perspective(
        lit,
        in.world_pos,
        u_pass.camera_pos.xyz,
        in.distance_to_camera,
    );
    return vec4<f32>(color * alpha, alpha);
}
