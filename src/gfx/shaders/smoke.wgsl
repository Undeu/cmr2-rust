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
// #include "common_shadows.wgsl"
// #include "common_effects_lights.wgsl"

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
    let c0 = sample_shadow_cascade(
        sample_pos,
        vec3<f32>(0.0),
        1.0,
        u_pass.light_vp_0,
        0.0,
        0,
        is_mirror,
        screen_xy,
        0.004,
        0.0,
        1.65,
        0.0005,
    );
    var shadow = 1.0;
    if (c0.y >= 0.999) {
        shadow = c0.x;
    } else {
        let c1 = sample_shadow_cascade(
            sample_pos,
            vec3<f32>(0.0),
            1.0,
            u_pass.light_vp_1,
            0.0,
            1,
            is_mirror,
            screen_xy,
            0.004,
            0.0,
            1.65,
            0.0005,
        );
        let s1 = mix(1.0, c1.x, c1.y);
        shadow = mix(s1, c0.x, c0.y);
    }
    return mix(1.0, shadow, u_pass.sun_color.w);
}

fn eval_dynamic_car_lights(
    world_pos: vec3<f32>,
    normal: vec3<f32>,
    view_dir: vec3<f32>,
    scatter_g: f32,
) -> vec3<f32> {
    return eval_fx_car_lights(
        world_pos,
        normal,
        view_dir,
        scatter_g,
        true,
        0.0,
        0.03,
        8.5,
        10.0,
        1.0,
        0.55,
        0.65,
        1.10,
    );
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

struct MrtOut {
    @location(0) color: vec4<f32>,
    @location(1) velocity: vec2<f32>,
};

fn eval_smoke_color(in: VertexOut) -> vec4<f32> {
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
    let B_right = safe_normalize(in.billboard_right);
    let B_up = safe_normalize(cross(V, B_right));
    let cloud_h = clamp(max(height_above_ground, 0.0) / max(radius * 1.8, 0.9), 0.0, 1.0);
    let detail_offset = (B_right * nx + B_up * ny) * 0.18;
    let N_macro = safe_normalize(vec3<f32>(0.0, 0.78 + 0.22 * cloud_h, 0.0) + V * 0.20 + detail_offset);

    let albedo = srgb_to_linear(in.tint.rgb);
    let L = u_pass.sun_dir.xyz;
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

    let lit = albedo * (hemi * ao + u_pass.sun_color.rgb * (u_pass.sun_dir.w * direct_factor * shadow) + car_lights);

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
    return eval_smoke_color(in);
}

@fragment
fn fs_main_mrt(in: VertexOut) -> MrtOut {
    var out: MrtOut;
    out.color = eval_smoke_color(in);
    out.velocity = vec2<f32>(0.0);
    return out;
}
