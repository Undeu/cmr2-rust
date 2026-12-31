// #include "common_pass_uniforms.wgsl"

// #include "common_draw_uniforms.wgsl"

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

// #include "common_sky.wgsl"
// #include "common_shadows.wgsl"
// #include "common_vehicle_lights.wgsl"

@group(1) @binding(0)
var<uniform> u_draw: DrawUniforms;

@group(2) @binding(0)
var t_tex: texture_2d<f32>;
@group(2) @binding(1)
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
    @location(2) world_pos: vec3<f32>,
    @location(3) world_normal: vec3<f32>,
    @location(4) distance_to_camera: f32,
    @location(5) is_billboard: f32,
    @location(6) retroreflectivity: f32,
    @location(7) curr_clip: vec4<f32>,
    @location(8) prev_clip: vec4<f32>,
};

struct MrtOut {
    @location(0) color: vec4<f32>,
    @location(1) velocity: vec2<f32>,
};

fn compute_velocity(curr_clip: vec4<f32>, prev_clip: vec4<f32>) -> vec2<f32> {
    if (curr_clip.w <= 1e-4 || prev_clip.w <= 1e-4) {
        return vec2<f32>(0.0);
    }
    let curr_ndc = curr_clip.xy / curr_clip.w;
    let prev_ndc = prev_clip.xy / prev_clip.w;
    let curr_uv = vec2<f32>(curr_ndc.x * 0.5 + 0.5, 0.5 - curr_ndc.y * 0.5);
    let prev_uv = vec2<f32>(prev_ndc.x * 0.5 + 0.5, 0.5 - prev_ndc.y * 0.5);
    return curr_uv - prev_uv;
}

@vertex
fn vs_main(in: VertexIn) -> VertexOut {
    let local_offset = u_pass.billboard_right.xyz * in.aux.x
        + vec3<f32>(0.0, in.aux.y, 0.0)
        + u_pass.billboard_forward.xyz * in.aux.z;
    let world_pos = (u_draw.model * vec4<f32>(in.position, 1.0)).xyz + local_offset;
    let prev_world_pos = (u_draw.prev_model * vec4<f32>(in.position, 1.0)).xyz + local_offset;
    let normal_mat = mat3x3<f32>(
        u_draw.normal_mat_0.xyz,
        u_draw.normal_mat_1.xyz,
        u_draw.normal_mat_2.xyz,
    );
    var clip = u_pass.view_proj * vec4<f32>(world_pos, 1.0);
    if (u_draw.params.w > 0.5) {
        // Horizon bowl lives in true world space (1.5..15 km) for real parallax & aerial perspective,
        // while keeping clip.z inside [0, w) so finite camera/mirror z_far never clips it.
        clip.z = clip.w * 0.9999 - 0.12;
    }
    var out: VertexOut;
    out.clip_position = clip;
    out.uv = in.uv;
    out.tint = in.color;
    out.world_pos = world_pos;
    out.world_normal = normal_mat * in.normal;
    out.distance_to_camera = clip.w;
    out.is_billboard = select(0.0, 1.0, dot(in.aux.xyz, in.aux.xyz) > 1e-6);
    out.retroreflectivity = in.aux.w;
    out.curr_clip = u_pass.unjittered_view_proj * vec4<f32>(world_pos, 1.0);
    out.prev_clip = u_pass.prev_view_proj * vec4<f32>(prev_world_pos, 1.0);
    return out;
}

fn eval_scene_color(in: VertexOut, is_front: bool) -> vec4<f32> {
    let texel = textureSample(t_tex, s_tex, in.uv);
    let tint_lin = srgb_to_linear(in.tint.rgb);
    let alpha_flags = u_draw.flags.x;
    let terrain_wetness = u_draw.params.y;
    let spec_strength = u_draw.params.z;
    let fog_start = u_pass.fog_params.x;
    let fog_end = u_pass.fog_params.y;

    if ((alpha_flags & ALPHA_FLAG_BROKEN_GLASS) != 0u) {
        if (texel.a < 0.85) {
            discard;
        }
    } else if ((alpha_flags & ALPHA_FLAG_ADDITIVE) != 0u) {
        let strength = max(texel.r, max(texel.g, texel.b)) * texel.a * in.tint.a;
        if (strength < 0.004) {
            discard;
        }
        let boost = select(1.0, u_draw.params.x, u_draw.params.x > 0.0);
        return vec4<f32>(texel.rgb * tint_lin * boost, texel.a * in.tint.a);
    } else if ((alpha_flags & ALPHA_FLAG_CUTOUT) != 0u && texel.a < 0.5) {
        discard;
    } else if ((alpha_flags & ALPHA_FLAG_GLASS_BLEND) != 0u && texel.a * in.tint.a < 0.004) {
        discard;
    }

    let is_glass = (alpha_flags & ALPHA_FLAG_GLASS_BLEND) != 0u;
    var albedo = texel.rgb * tint_lin;
    var lit = albedo;
    var glass_fresnel = 0.0;

    if (dot(in.world_normal, in.world_normal) > 1e-6) {
        var N = safe_normalize(in.world_normal);
        if (in.is_billboard < 0.5 && !is_front) {
            N = -N;
        }
        if (terrain_wetness > 0.001) {
            albedo *= mix(1.0, 0.68, terrain_wetness);
        }
        let L = u_pass.sun_dir.xyz;
        let ndotl = max(dot(N, L), 0.0);

        var shadow = 1.0;
        if (u_pass.sun_color.w > 0.001 && in.distance_to_camera < 185.0) {
            let is_mirror = u_pass.camera_pos.w > 0.5;
            shadow = sample_shadow_csm(in.world_pos, N, ndotl, is_mirror, in.clip_position.xy);
        }
        let ambient = mix(u_pass.ground_ambient.rgb, u_pass.sky_ambient.rgb, 0.5 + 0.5 * N.y);
        let sun_rad = u_pass.sun_color.rgb * (u_pass.sun_dir.w * shadow);
        lit = albedo * (ambient + sun_rad * ndotl);

        let V = safe_normalize(u_pass.camera_pos.xyz - in.world_pos);
        let eff_spec = max(spec_strength, terrain_wetness * 0.45);
        if (eff_spec > 0.001 && ndotl > 0.0) {
            let H = safe_normalize(L + V);
            let shininess = select(48.0, 96.0, eff_spec > 0.35 || terrain_wetness > 0.35);
            lit += sun_rad * (pow(max(dot(N, H), 0.0), shininess) * eff_spec * 0.65);
        }

        if (u_draw.params.w <= 0.5) {
            lit += eval_vehicle_lights(
                in.world_pos,
                N,
                V,
                albedo,
                terrain_wetness,
                spec_strength,
                in.is_billboard,
                in.retroreflectivity,
                is_front,
                in.clip_position.xy,
            );
        }
        if (in.retroreflectivity > 0.001 && in.is_billboard < 0.5 && is_front && u_draw.params.w <= 0.5) {
            let sheet_mask = retro_sheeting_mask(albedo);
            let sheet_pat = eval_retro_sheeting_pattern(
                in.world_pos,
                N,
                V,
                L,
                in.retroreflectivity,
                in.distance_to_camera,
            );
            lit *= mix(1.0, sheet_pat.y, sheet_mask);
            if (u_pass.sun_dir.w > 0.001 && ndotl > 0.02) {
                let sun_retro_raw = eval_retroreflector_brdf(
                    in.world_pos,
                    N,
                    V,
                    L,
                    albedo,
                    in.retroreflectivity,
                    in.distance_to_camera,
                    is_front,
                ) * u_pass.sun_color.rgb * (u_pass.sun_dir.w * shadow * 0.35);
                lit += sun_retro_raw / (vec3<f32>(1.0) + sun_retro_raw * 0.08);
            }
        }
        if (is_glass) {
            let R = reflect(-V, N);
            let sky_sample_dir = safe_normalize(vec3<f32>(R.x, max(R.y, 0.015), R.z));
            let sky_up = select(
                u_pass.sky_ambient.rgb,
                sample_sky_lut(sky_sample_dir),
                u_pass.fog_color.w > 0.5,
            );
            let sky_refl = mix(u_pass.ground_ambient.rgb, sky_up, smoothstep(-0.18, 0.16, R.y));
            let ndotv = clamp(dot(N, V), 0.0, 1.0);
            let refl_weight = clamp(0.05 + 0.85 * pow(1.0 - ndotv, 5.0), 0.05, 0.88);
            lit = mix(lit, sky_refl, refl_weight * 0.78);
            glass_fresnel = refl_weight * 0.60;
        }
    }

    let is_horizon = u_draw.params.w > 0.5;
    if (is_horizon && u_pass.fog_color.w > 0.5) {
        let delta = in.world_pos - u_pass.camera_pos.xyz;
        let true_dist = max(length(delta), 1e-3);
        let V = delta / true_dist;
        let L = u_pass.sun_dir.xyz;
        let bowl_n = safe_normalize(vec3<f32>(-V.x, 0.45, -V.z));
        let sun_ndotl = max(dot(bowl_n, L), 0.0);
        let horizon_ambient = mix(u_pass.ground_ambient.rgb, u_pass.sky_ambient.rgb, 0.65);
        let horizon_lit = albedo * (horizon_ambient + u_pass.sun_color.rgb * (u_pass.sun_dir.w * (0.18 + 0.82 * sun_ndotl)));
        let atmo_pos = vec3<f32>(
            in.world_pos.x,
            max(in.world_pos.y, u_pass.atmo_rayleigh.w),
            in.world_pos.z,
        );
        let color = apply_aerial_perspective_scene(
            horizon_lit,
            atmo_pos,
            u_pass.camera_pos.xyz,
            true_dist,
            0.0,
            0.0,
            true,
            in.clip_position.xy,
        );
        let top_feather = smoothstep(0.0, 0.008, in.uv.y);
        let bottom_feather = smoothstep(1.0, 0.92, in.uv.y);
        return vec4<f32>(color, clamp(texel.a * in.tint.a, 0.0, 1.0) * top_feather * bottom_feather);
    }

    let color = apply_aerial_perspective_scene(
        lit,
        in.world_pos,
        u_pass.camera_pos.xyz,
        in.distance_to_camera,
        fog_start,
        fog_end,
        u_pass.camera_pos.w > 0.5,
        in.clip_position.xy,
    );
    var out_alpha = 1.0;
    if (is_glass) {
        out_alpha = clamp(texel.a * in.tint.a + glass_fresnel, 0.0, 1.0);
    }
    return vec4<f32>(color, out_alpha);
}

@fragment
fn fs_main(in: VertexOut, @builtin(front_facing) is_front: bool) -> @location(0) vec4<f32> {
    return eval_scene_color(in, is_front);
}

@fragment
fn fs_main_mrt(in: VertexOut, @builtin(front_facing) is_front: bool) -> MrtOut {
    var out: MrtOut;
    out.color = eval_scene_color(in, is_front);
    out.velocity = compute_velocity(in.curr_clip, in.prev_clip);
    return out;
}
