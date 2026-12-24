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
};

fn srgb_to_linear_channel(c: f32) -> f32 {
    let x = clamp(c, 0.0, 1.0);
    if (x <= 0.04045) {
        return x / 12.92;
    }
    return pow((x + 0.055) / 1.055, 2.4);
}

fn srgb_to_linear(c: vec3<f32>) -> vec3<f32> {
    return vec3<f32>(
        srgb_to_linear_channel(c.r),
        srgb_to_linear_channel(c.g),
        srgb_to_linear_channel(c.b),
    );
}

fn sample_cascade(
    world_pos: vec3<f32>,
    world_normal: vec3<f32>,
    ndotl: f32,
    light_vp: mat4x4<f32>,
    texel_size: f32,
    layer: i32,
    is_mirror: bool,
    screen_xy: vec2<f32>,
) -> vec2<f32> {
    let normal_bias = world_normal * (texel_size * (0.85 + 1.65 * (1.0 - ndotl)));
    let clip = light_vp * vec4<f32>(world_pos + normal_bias, 1.0);
    let ndc = clip.xyz / max(clip.w, 1e-5);
    let uv = vec2<f32>(ndc.x * 0.5 + 0.5, 0.5 - ndc.y * 0.5);
    let depth = ndc.z;
    if (uv.x <= 0.002 || uv.x >= 0.998 || uv.y <= 0.002 || uv.y >= 0.998 || depth <= 0.0 || depth >= 1.0) {
        return vec2<f32>(1.0, 0.0);
    }
    let edge_dist = min(min(uv.x, 1.0 - uv.x), min(uv.y, 1.0 - uv.y));
    let fade = smoothstep(0.002, 0.08, edge_dist);
    let cmp_z = clamp(depth - 0.00035, 0.0, 1.0);
    if (is_mirror) {
        let s = textureSampleCompareLevel(t_shadow, s_shadow, uv, layer, cmp_z);
        return vec2<f32>(s, fade);
    }
    let inv_res = u_pass.shadow_params.y;
    let ign = fract(52.9829189 * fract(dot(screen_xy, vec2<f32>(0.06711056, 0.00583715))));
    let angle = ign * 6.2831853;
    let ca = cos(angle);
    let sa = sin(angle);
    let r = 1.35 * inv_res;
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

fn sample_sky_lut(dir: vec3<f32>) -> vec3<f32> {
    let az = atan2(dir.x, dir.z);
    let u = fract(az / 6.28318530718);
    let elev = asin(clamp(dir.y, -1.0, 1.0));
    let s_elev = select(-1.0, 1.0, elev >= 0.0);
    let v_raw = 0.5 - 0.5 * s_elev * sqrt(abs(elev) / 1.57079632679);
    let v = clamp(v_raw, 0.5 / 96.0, 1.0 - 0.5 / 96.0);
    return textureSampleLevel(t_sky_lut, s_sky_lut, vec2<f32>(u, v), 0.0).rgb;
}

fn hg_phase(cos_theta: f32, g: f32) -> f32 {
    let ct = clamp(cos_theta, -1.0, 1.0);
    let g2 = g * g;
    let d = max(1.0 + g2 - 2.0 * g * ct, 1e-4);
    return (1.0 - g2) / (12.5663706 * d * sqrt(d));
}

fn height_fog_path(dist: f32, y0: f32, dy: f32, falloff: f32) -> f32 {
    let x = falloff * dy;
    let factor = select(
        (1.0 - exp(-x)) / x,
        1.0 - 0.5 * x + (x * x) * 0.16666667,
        abs(x) < 1e-3,
    );
    return dist * exp(-clamp(falloff * y0, 0.0, 12.0)) * max(factor, 0.0);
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

fn apply_aerial_perspective(
    lit: vec3<f32>,
    world_pos: vec3<f32>,
    cam_pos: vec3<f32>,
    dist: f32,
    fog_start: f32,
    fog_end: f32,
    is_mirror: bool,
    screen_xy: vec2<f32>,
) -> vec3<f32> {
    if (u_pass.fog_color.w < 0.5) {
        var fog = 0.0;
        if (fog_end > fog_start) {
            fog = smoothstep(fog_start, fog_end, dist);
        }
        return mix(lit, u_pass.fog_color.rgb, fog);
    }

    let delta = world_pos - cam_pos;
    let true_dist = max(length(delta), 1e-3);
    let V = delta / true_dist;
    let sky_dir = normalize(vec3<f32>(V.x, max(V.y, 0.012), V.z));
    let inscatter_sky = sample_sky_lut(sky_dir);

    let tau_r = u_pass.atmo_rayleigh.rgb * true_dist;
    let y0 = max(cam_pos.y - u_pass.atmo_rayleigh.w, 0.0);
    let dy = world_pos.y - cam_pos.y;
    let h_path_low = height_fog_path(true_dist, y0, dy, u_pass.atmo_mie.y);
    let h_path_high = height_fog_path(true_dist, y0, dy, u_pass.atmo_extra.w);
    let tau_m = u_pass.atmo_mie.x * h_path_low + u_pass.atmo_extra.z * h_path_high;

    var extra_tau = 0.0;
    if (fog_end > fog_start) {
        let fade_start = max(fog_end * 0.68, fog_start);
        let f = smoothstep(fade_start, fog_end, true_dist);
        extra_tau = 4.5 * f * f;
    }

    let T = exp(-(tau_r + vec3<f32>(tau_m + extra_tau)));

    let cos_sun = clamp(dot(V, u_pass.sun_dir.xyz), -1.0, 1.0);
    let mie_p = min(hg_phase(cos_sun, u_pass.atmo_mie.z), 12.0);
    let t_avg = (T.r + T.g + T.b) * 0.33333334;
    let mie_weight = (1.0 - exp(-tau_m)) * t_avg * u_pass.atmo_mie.w * u_pass.sky_zenith.w;
    var inscatter = inscatter_sky * (vec3<f32>(1.0) - T)
        + u_pass.sun_color.rgb * (u_pass.sun_dir.w * mie_p * mie_weight);

    let vol_str = u_pass.atmo_extra.y;
    if (!is_mirror && vol_str > 0.005 && u_pass.sun_color.w > 0.01 && true_dist > 8.0 && cos_sun > 0.15) {
        let shaft_vis = sample_volumetric_shafts(cam_pos, V, true_dist, screen_xy);
        let near_tau = (u_pass.atmo_mie.x + u_pass.atmo_extra.z) * min(true_dist, 115.0) * 1.4;
        let shaft_amt = (1.0 - exp(-near_tau)) * vol_str * mie_p * shaft_vis * smoothstep(0.15, 0.55, cos_sun);
        inscatter += u_pass.sun_color.rgb * (u_pass.sun_dir.w * shaft_amt);
    }

    return lit * T + inscatter;
}

@vertex
fn vs_main(in: VertexIn) -> VertexOut {
    let local_offset = u_pass.billboard_right.xyz * in.aux.x
        + vec3<f32>(0.0, in.aux.y, 0.0)
        + u_pass.billboard_forward.xyz * in.aux.z;
    let world_pos = (u_draw.model * vec4<f32>(in.position, 1.0)).xyz + local_offset;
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
    return out;
}

@fragment
fn fs_main(in: VertexOut, @builtin(front_facing) is_front: bool) -> @location(0) vec4<f32> {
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
        var N = normalize(in.world_normal);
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
            let c0 = sample_cascade(
                in.world_pos,
                N,
                ndotl,
                u_pass.light_vp_0,
                u_pass.fog_params.z,
                0,
                is_mirror,
                in.clip_position.xy,
            );
            if (c0.y >= 0.999) {
                shadow = c0.x;
            } else {
                let c1 = sample_cascade(
                    in.world_pos,
                    N,
                    ndotl,
                    u_pass.light_vp_1,
                    u_pass.fog_params.w,
                    1,
                    is_mirror,
                    in.clip_position.xy,
                );
                let s1 = mix(1.0, c1.x, c1.y);
                shadow = mix(s1, c0.x, c0.y);
            }
            shadow = mix(1.0, shadow, u_pass.sun_color.w);
        }
        let ambient = mix(u_pass.ground_ambient.rgb, u_pass.sky_ambient.rgb, 0.5 + 0.5 * N.y);
        let sun_rad = u_pass.sun_color.rgb * (u_pass.sun_dir.w * shadow);
        lit = albedo * (ambient + sun_rad * ndotl);

        let V = normalize(u_pass.camera_pos.xyz - in.world_pos);
        let eff_spec = max(spec_strength, terrain_wetness * 0.45);
        if (eff_spec > 0.001 && ndotl > 0.0) {
            let H = normalize(L + V);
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
            let sky_sample_dir = normalize(vec3<f32>(R.x, max(R.y, 0.015), R.z));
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
        let bowl_n = normalize(vec3<f32>(-V.x, 0.45, -V.z));
        let sun_ndotl = max(dot(bowl_n, L), 0.0);
        let horizon_ambient = mix(u_pass.ground_ambient.rgb, u_pass.sky_ambient.rgb, 0.65);
        let horizon_lit = albedo * (horizon_ambient + u_pass.sun_color.rgb * (u_pass.sun_dir.w * (0.18 + 0.82 * sun_ndotl)));
        let atmo_pos = vec3<f32>(
            in.world_pos.x,
            max(in.world_pos.y, u_pass.atmo_rayleigh.w),
            in.world_pos.z,
        );
        let color = apply_aerial_perspective(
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

    let color = apply_aerial_perspective(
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
