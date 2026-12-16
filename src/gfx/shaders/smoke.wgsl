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
    // aux.x = dissolve (0..1), aux.y = ground_y, aux.z = scatter_g, aux.w = radius
    @location(3) aux: vec4<f32>,
    // normal = unit world-space rotated billboard right vector
    @location(4) normal: vec3<f32>,
};

struct VertexOut {
    @builtin(position) clip_position: vec4<f32>,
    @location(0) uv: vec2<f32>,
    @location(1) tint: vec4<f32>,
    @location(2) aux: vec4<f32>,
    @location(3) world_pos: vec3<f32>,
    @location(4) billboard_right: vec3<f32>,
    @location(5) distance_to_camera: f32,
};

// #include "common_effects_preamble.wgsl"

fn sample_cascade_smoke(
    world_pos: vec3<f32>,
    light_vp: mat4x4<f32>,
    layer: i32,
    is_mirror: bool,
    screen_xy: vec2<f32>,
) -> vec2<f32> {
    let clip = light_vp * vec4<f32>(world_pos, 1.0);
    let ndc = clip.xyz / max(clip.w, 1e-5);
    let uv = vec2<f32>(ndc.x * 0.5 + 0.5, 0.5 - ndc.y * 0.5);
    let depth = ndc.z;
    if (uv.x <= 0.004 || uv.x >= 0.996 || uv.y <= 0.004 || uv.y >= 0.996 || depth <= 0.0 || depth >= 1.0) {
        return vec2<f32>(1.0, 0.0);
    }
    let edge_dist = min(min(uv.x, 1.0 - uv.x), min(uv.y, 1.0 - uv.y));
    let fade = smoothstep(0.004, 0.08, edge_dist);
    let cmp_z = clamp(depth - 0.0005, 0.0, 1.0);
    if (is_mirror) {
        let s = textureSampleCompareLevel(t_shadow, s_shadow, uv, layer, cmp_z);
        return vec2<f32>(s, fade);
    }
    let inv_res = u_pass.shadow_params.y;
    let ign = fract(52.9829189 * fract(dot(screen_xy, vec2<f32>(0.06711056, 0.00583715))));
    let angle = ign * 6.2831853;
    let ca = cos(angle);
    let sa = sin(angle);
    let r = 1.65 * inv_res;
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

fn sample_smoke_shadow(
    world_pos: vec3<f32>,
    radius: f32,
    dist: f32,
    screen_xy: vec2<f32>,
) -> f32 {
    if (u_pass.sun_color.w <= 0.001 || dist >= 185.0) {
        return 1.0;
    }
    let is_mirror = u_pass.camera_pos.w > 0.5;
    let sample_pos = world_pos + vec3<f32>(0.0, radius * 0.22, 0.0);
    let c0 = sample_cascade_smoke(sample_pos, u_pass.light_vp_0, 0, is_mirror, screen_xy);
    var shadow = 1.0;
    if (c0.y >= 0.999) {
        shadow = c0.x;
    } else {
        let c1 = sample_cascade_smoke(sample_pos, u_pass.light_vp_1, 1, is_mirror, screen_xy);
        let s1 = mix(1.0, c1.x, c1.y);
        shadow = mix(s1, c0.x, c0.y);
    }
    return mix(1.0, shadow, u_pass.sun_color.w);
}

// Dynamic car lights (headlights cone + rear taillights / brake lights Mie scatter in smoke).
fn eval_dynamic_car_lights(
    world_pos: vec3<f32>,
    normal: vec3<f32>,
    view_dir: vec3<f32>,
    scatter_g: f32,
) -> vec3<f32> {
    var contrib = vec3<f32>(0.0);
    let head_i = u_pass.car_headlight_pos.w;
    if (head_i > 0.001) {
        let to_p = world_pos - u_pass.car_headlight_pos.xyz;
        let dist = length(to_p);
        let range = max(u_pass.car_headlight_dir.w, 1.0);
        if (dist > 0.1 && dist < range) {
            let L = to_p / dist;
            let cone = smoothstep(0.74, 0.93, dot(L, u_pass.car_headlight_dir.xyz));
            let atten = clamp(1.0 - dist / range, 0.0, 1.0);
            let falloff = (atten * atten) / (1.0 + 0.035 * dist * dist);
            let phase = mix(0.35, min(hg_phase(dot(view_dir, L), scatter_g) * 6.0, 2.5), 0.55);
            let wrap = 0.5 + 0.5 * dot(normal, -L);
            contrib += vec3<f32>(1.0, 0.92, 0.78) * (head_i * cone * falloff * phase * wrap);
        }
    }
    let tail_i = u_pass.car_taillight_pos.w;
    if (tail_i > 0.001) {
        let to_p = world_pos - u_pass.car_taillight_pos.xyz;
        let dist = length(to_p);
        if (dist < 16.0) {
            let atten = clamp(1.0 - dist / 16.0, 0.0, 1.0);
            let falloff = (atten * atten) / (1.0 + 0.22 * dist * dist);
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
    out.aux = in.aux;
    out.world_pos = in.position;
    out.billboard_right = in.normal;
    out.distance_to_camera = clip.w;
    return out;
}

@fragment
fn fs_main(in: VertexOut) -> @location(0) vec4<f32> {
    let s = textureSample(t_tex, s_tex, in.uv);
    let nx = s.r * 2.0 - 1.0;
    let ny = s.g * 2.0 - 1.0;
    let erosion = s.b;
    let density = s.a;

    let dissolve = in.aux.x;
    let ground_y = in.aux.y;
    let scatter_g = in.aux.z;
    let radius = max(in.aux.w, 0.05);

    // Wide wispy FBM edge dissolution so aging puffs melt away invisibly.
    let cut = dissolve * 0.85;
    let wisp = smoothstep(cut - 0.28, cut + 0.28, erosion);

    // Analytical soft ground-plane & near-camera feathering (zero MSAA bandwidth cost).
    let height_above_ground = in.world_pos.y - ground_y;
    let soft_span = clamp(radius * 0.30, 0.10, 0.35);
    let ground_soft = smoothstep(-0.08, soft_span, height_above_ground);

    let cam_delta = u_pass.camera_pos.xyz - in.world_pos;
    let cam_dist = max(length(cam_delta), 1e-3);
    let V = cam_delta / cam_dist;
    let cam_soft = smoothstep(0.32, max(1.30, radius * 1.15), cam_dist);

    let alpha = clamp(density * wisp * in.tint.a * ground_soft * cam_soft, 0.0, 0.96);
    if (alpha < 0.004) {
        discard;
    }

    // Cloud-scale macro normal + height gradient (replaces per-sprite 3D sphere shading)
    // so overlapping translucent veils fuse seamlessly into a single volumetric plume.
    let B_right = normalize(in.billboard_right);
    let B_up = normalize(cross(V, B_right));
    let cloud_h = clamp(max(height_above_ground, 0.0) / max(radius * 1.8, 0.9), 0.0, 1.0);
    let detail_offset = (B_right * nx + B_up * ny) * 0.18;
    let N_macro = normalize(vec3<f32>(0.0, 0.78 + 0.22 * cloud_h, 0.0) + V * 0.20 + detail_offset);

    let albedo = srgb_to_linear(in.tint.rgb);
    let L = u_pass.sun_dir.xyz;
    var lit = albedo;

    if (u_pass.sky_ambient.w > 0.5) {
        let ndotl = max(dot(N_macro, L), 0.0);
        let intensity = 0.69 + 0.31 * ndotl;
        lit = albedo * pow(intensity, 2.2);
    } else {
        let shadow = sample_smoke_shadow(
            in.world_pos,
            radius,
            in.distance_to_camera,
            in.clip_position.xy,
        );
        let sun_wrap = clamp((dot(N_macro, L) + 0.75) / 1.75, 0.0, 1.0);
        let height_shade = mix(0.76, 1.0, smoothstep(0.0, 1.0, cloud_h));
        let wisp_relief = mix(0.93, 1.04, clamp(0.5 + 0.5 * dot(detail_offset, L) * 3.0, 0.0, 1.0));

        // Measured Henyey-Greenstein forward scattering without blowing out individual sprites.
        let cos_theta = clamp(dot(-V, L), -1.0, 1.0);
        let phase = min(hg_phase(cos_theta, scatter_g), 1.6);
        let forward_scatter = phase * (0.25 + 0.35 * (1.0 - density * 0.55));
        let direct_factor = (0.58 + 0.42 * sun_wrap) * height_shade * wisp_relief + forward_scatter * 0.45;

        let hemi_t = clamp(0.35 + 0.55 * cloud_h + 0.08 * ny, 0.0, 1.0);
        let hemi = mix(u_pass.ground_ambient.rgb, u_pass.sky_ambient.rgb, hemi_t);
        let ao = mix(0.84, 1.0, height_shade) * mix(0.90, 1.0, ground_soft);
        let car_lights = eval_dynamic_car_lights(in.world_pos, N_macro, V, scatter_g);

        lit = albedo * (hemi * ao + u_pass.sun_color.rgb * (u_pass.sun_dir.w * direct_factor * shadow) + car_lights);
    }

    let color = apply_aerial_perspective(
        lit,
        in.world_pos,
        u_pass.camera_pos.xyz,
        in.distance_to_camera,
    );
    return vec4<f32>(color * alpha, alpha);
}
