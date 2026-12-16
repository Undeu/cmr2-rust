enable wgpu_ray_query;
enable wgpu_binding_array;

// #include "common_pass_uniforms.wgsl"

// #include "common_draw_uniforms.wgsl"

struct RtVertex {
    pos_u: vec4<f32>,
    norm_v: vec4<f32>,
    color: vec4<f32>,
};

struct RtMeshMeta {
    first_vertex: u32,
    first_index: u32,
    tex_index: u32,
    flags: u32,
};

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
var<uniform> u_draw: DrawUniforms;

@group(2) @binding(0)
var t_tex: texture_2d<f32>;
@group(2) @binding(1)
var s_tex: sampler;

@group(3) @binding(0)
var rt_tlas: acceleration_structure;
@group(3) @binding(1)
var<storage, read> rt_vertices: array<RtVertex>;
@group(3) @binding(2)
var<storage, read> rt_indices: array<u32>;
@group(3) @binding(3)
var<storage, read> rt_meshes: array<RtMeshMeta>;
@group(3) @binding(4)
var rt_sampler_repeat: sampler;
@group(3) @binding(5)
var rt_sampler_clamp: sampler;
@group(3) @binding(6)
var rt_textures: binding_array<texture_2d<f32>, 256>;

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

fn sample_rt_tex(tex_idx: u32, uv: vec2<f32>, repeat: bool, lod: f32) -> vec4<f32> {
    let idx = min(tex_idx, 255u);
    if (repeat) {
        return textureSampleLevel(rt_textures[idx], rt_sampler_repeat, uv, lod);
    }
    return textureSampleLevel(rt_textures[idx], rt_sampler_clamp, uv, lod);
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

fn apply_aerial_perspective_rt(
    lit: vec3<f32>,
    world_pos: vec3<f32>,
    cam_pos: vec3<f32>,
    dist: f32,
    fog_start: f32,
    fog_end: f32,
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
    let inscatter = inscatter_sky * (vec3<f32>(1.0) - T)
        + u_pass.sun_color.rgb * (u_pass.sun_dir.w * mie_p * mie_weight);
    return lit * T + inscatter;
}

fn eval_rt_sky(R: vec3<f32>, L: vec3<f32>) -> vec3<f32> {
    if (u_pass.fog_color.w > 0.5) {
        var sky = sample_sky_lut(R);
        let sun_vis = u_pass.sky_zenith.w;
        if (sun_vis > 0.01 && R.y > -0.02) {
            let cos_sun = dot(R, L);
            let disc = smoothstep(0.99975, 0.99993, cos_sun);
            let corona = pow(max(cos_sun, 0.0), 256.0) * 0.30;
            sky += u_pass.atmo_sun_disc.rgb * (disc + corona);
        }
        return max(sky, vec3<f32>(0.0));
    }
    let horizon = u_pass.sky_horizon.rgb;
    var sky: vec3<f32>;
    if (R.y >= 0.0) {
        let zenith = u_pass.sky_zenith.rgb;
        sky = mix(horizon, zenith, pow(clamp(R.y, 0.0, 1.0), 0.55));
    } else {
        let ground = u_pass.ground_ambient.rgb * 0.85;
        sky = mix(horizon, ground, clamp(-R.y * 3.0, 0.0, 1.0));
    }
    let sun_vis = u_pass.sky_zenith.w;
    if (u_pass.sun_dir.w > 0.01 && sun_vis > 0.01) {
        let rdotl = max(dot(R, L), 0.0);
        let sun_disc = pow(rdotl, 256.0) * 3.2 + pow(rdotl, 24.0) * 0.25;
        sky += u_pass.sun_color.rgb * (u_pass.sun_dir.w * sun_vis * sun_disc);
    }
    return sky;
}

fn trace_reflection(
    world_pos: vec3<f32>,
    N: vec3<f32>,
    V: vec3<f32>,
    L: vec3<f32>,
    screen_xy: vec2<f32>,
) -> vec3<f32> {
    let R = reflect(-V, N);
    let ray_origin = world_pos + N * 0.03;

    var rq: ray_query;
    rayQueryInitialize(
        &rq,
        rt_tlas,
        RayDesc(RAY_FLAG_NONE, 0xffu, 0.05, 180.0, ray_origin, R),
    );

    while (rayQueryProceed(&rq)) {
        let cand = rayQueryGetCandidateIntersection(&rq);
        if (cand.kind == RAY_QUERY_INTERSECTION_TRIANGLE) {
            let meta_idx = cand.instance_custom_data + cand.geometry_index;
            let m = rt_meshes[meta_idx];
            if ((m.flags & 2u) != 0u) {
                let base_i = m.first_index + cand.primitive_index * 3u;
                let v0 = rt_vertices[m.first_vertex + rt_indices[base_i + 0u]];
                let v1 = rt_vertices[m.first_vertex + rt_indices[base_i + 1u]];
                let v2 = rt_vertices[m.first_vertex + rt_indices[base_i + 2u]];
                let b1 = cand.barycentrics.x;
                let b2 = cand.barycentrics.y;
                let b0 = 1.0 - b1 - b2;
                let uv = vec2<f32>(v0.pos_u.w, v0.norm_v.w) * b0
                    + vec2<f32>(v1.pos_u.w, v1.norm_v.w) * b1
                    + vec2<f32>(v2.pos_u.w, v2.norm_v.w) * b2;
                let lod = clamp(cand.t * 0.04, 0.0, 4.0);
                let a = sample_rt_tex(m.tex_index, uv, (m.flags & 1u) != 0u, lod).a;
                if (a >= 0.5) {
                    rayQueryConfirmIntersection(&rq);
                }
            } else {
                rayQueryConfirmIntersection(&rq);
            }
        }
    }

    let hit = rayQueryGetCommittedIntersection(&rq);
    if (hit.kind != RAY_QUERY_INTERSECTION_TRIANGLE) {
        return eval_rt_sky(R, L);
    }

    let meta_idx = hit.instance_custom_data + hit.geometry_index;
    let m = rt_meshes[meta_idx];
    let base_i = m.first_index + hit.primitive_index * 3u;
    let v0 = rt_vertices[m.first_vertex + rt_indices[base_i + 0u]];
    let v1 = rt_vertices[m.first_vertex + rt_indices[base_i + 1u]];
    let v2 = rt_vertices[m.first_vertex + rt_indices[base_i + 2u]];
    let b1 = hit.barycentrics.x;
    let b2 = hit.barycentrics.y;
    let b0 = 1.0 - b1 - b2;

    let uv = vec2<f32>(v0.pos_u.w, v0.norm_v.w) * b0
        + vec2<f32>(v1.pos_u.w, v1.norm_v.w) * b1
        + vec2<f32>(v2.pos_u.w, v2.norm_v.w) * b2;
    let raw_n = v0.norm_v.xyz * b0 + v1.norm_v.xyz * b1 + v2.norm_v.xyz * b2;
    let hit_tint = v0.color.rgb * b0 + v1.color.rgb * b1 + v2.color.rgb * b2;

    let lod = clamp(log2(max(hit.t * 0.18, 1.0)), 0.0, 5.0);
    let texel = sample_rt_tex(m.tex_index, uv, (m.flags & 1u) != 0u, lod);
    var wetness = 0.0;
    if ((m.flags & 4u) != 0u) {
        wetness = u_pass.ground_ambient.w;
    }
    let hit_albedo = texel.rgb * hit_tint * (1.0 - wetness * 0.38);

    var hit_lit = hit_albedo;
    if (dot(raw_n, raw_n) > 1e-6) {
        var hn = normalize(raw_n);
        if (dot(hn, -R) < 0.0) {
            hn = -hn;
        }
        let h_ndotl = max(dot(hn, L), 0.0);
        var h_shadow = 1.0;
        if (u_pass.sun_color.w > 0.001 && hit.t < 75.0) {
            let hit_pos = ray_origin + R * hit.t;
            let c0 = sample_cascade(
                hit_pos,
                hn,
                h_ndotl,
                u_pass.light_vp_0,
                u_pass.fog_params.z,
                0,
                true,
                screen_xy,
            );
            if (c0.y >= 0.999) {
                h_shadow = c0.x;
            } else {
                let c1 = sample_cascade(
                    hit_pos,
                    hn,
                    h_ndotl,
                    u_pass.light_vp_1,
                    u_pass.fog_params.w,
                    1,
                    true,
                    screen_xy,
                );
                let s1 = mix(1.0, c1.x, c1.y);
                h_shadow = mix(s1, c0.x, c0.y);
            }
            h_shadow = mix(1.0, h_shadow, u_pass.sun_color.w);
        }
        let h_ambient = mix(u_pass.ground_ambient.rgb, u_pass.sky_ambient.rgb, 0.5 + 0.5 * hn.y);
        hit_lit = hit_albedo * (h_ambient + u_pass.sun_color.rgb * (u_pass.sun_dir.w * h_ndotl * h_shadow));
    }

    let fog_start = u_pass.fog_params.x;
    let fog_end = u_pass.fog_params.y;
    let hit_pos = ray_origin + R * hit.t;
    return apply_aerial_perspective_rt(hit_lit, hit_pos, ray_origin, hit.t, fog_start, fog_end);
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
    let clip = u_pass.view_proj * vec4<f32>(world_pos, 1.0);
    var out: VertexOut;
    out.clip_position = clip;
    out.uv = in.uv;
    out.tint = in.color;
    out.world_pos = world_pos;
    out.world_normal = normal_mat * in.normal;
    out.distance_to_camera = clip.w;
    out.is_billboard = select(0.0, 1.0, dot(in.aux.xyz, in.aux.xyz) > 1e-6);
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
        return vec4<f32>(texel.rgb * tint_lin, texel.a * in.tint.a);
    } else if ((alpha_flags & ALPHA_FLAG_CUTOUT) != 0u && texel.a < 0.5) {
        discard;
    } else if ((alpha_flags & ALPHA_FLAG_GLASS_BLEND) != 0u && texel.a * in.tint.a < 0.004) {
        discard;
    }

    let albedo = texel.rgb * tint_lin * (1.0 - terrain_wetness * 0.38);
    var lit = albedo;
    var glass_fresnel = 0.0;

    if (dot(in.world_normal, in.world_normal) > 1e-6) {
        var N = normalize(in.world_normal);
        if (in.is_billboard < 0.5 && !is_front) {
            N = -N;
        }
        let L = u_pass.sun_dir.xyz;
        let ndotl = max(dot(N, L), 0.0);

        if (u_pass.sky_ambient.w > 0.5) {
            let intensity = 0.69 + 0.31 * ndotl;
            lit = albedo * pow(intensity, 2.2);
        } else {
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
            lit = albedo * (ambient + u_pass.sun_color.rgb * (u_pass.sun_dir.w * ndotl * shadow));
            if (spec_strength >= 0.15) {
                let V = normalize(u_pass.camera_pos.xyz - in.world_pos);
                let H = normalize(L + V);
                let ndoth = max(dot(N, H), 0.0);
                let ndotv = clamp(dot(N, V), 0.0, 1.0);
                let refl_color = trace_reflection(in.world_pos, N, V, L, in.clip_position.xy);
                if (spec_strength > 0.4) {
                    // Laminated automotive glass
                    let refl_weight = clamp(0.07 + 0.85 * pow(1.0 - ndotv, 4.5), 0.07, 0.88);
                    lit = mix(lit, refl_color, refl_weight * 0.85) + refl_color * (refl_weight * 0.25);
                    glass_fresnel = refl_weight * 0.65;
                } else {
                    // Automotive clearcoat paint (Schlick Fresnel F0=0.04)
                    let fresnel = 0.04 + 0.96 * pow(1.0 - ndotv, 5.0);
                    let refl_weight = clamp(fresnel * 0.88, 0.04, 0.72);
                    let spec = pow(ndoth, 96.0) * 0.12 * shadow * u_pass.sun_dir.w * smoothstep(0.0, 0.15, ndotl);
                    lit = lit * (1.0 - refl_weight * 0.50) + refl_color * refl_weight + u_pass.sun_color.rgb * spec;
                }
            }
        }
    }

    let color = apply_aerial_perspective_rt(
        lit,
        in.world_pos,
        u_pass.camera_pos.xyz,
        in.distance_to_camera,
        fog_start,
        fog_end,
    );
    var out_alpha = 1.0;
    if ((alpha_flags & ALPHA_FLAG_GLASS_BLEND) != 0u) {
        out_alpha = clamp(texel.a * in.tint.a + glass_fresnel, 0.0, 1.0);
    }
    return vec4<f32>(color, out_alpha);
}
