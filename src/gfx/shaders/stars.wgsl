// #include "common_pass_uniforms.wgsl"

// #include "common_draw_uniforms.wgsl"

struct SkyCelestialUniforms {
    sun_dir_sin_rad: vec4<f32>,
    moon_dir_sin_rad: vec4<f32>,
    moon_right: vec4<f32>,
    moon_up: vec4<f32>,
    moon_radiance: vec4<f32>,
    celestial_params: vec4<f32>,
    j2000_row0: vec4<f32>,
    j2000_row1: vec4<f32>,
    j2000_row2: vec4<f32>,
    gal_row0: vec4<f32>,
    gal_row1: vec4<f32>,
    gal_row2: vec4<f32>,
    viewport_and_flags: vec4<f32>,
};

@group(0) @binding(0)
var<uniform> u_pass: PassUniforms;
@group(0) @binding(3)
var t_sky_lut: texture_2d<f32>;
@group(0) @binding(4)
var s_sky_lut: sampler;

@group(1) @binding(0)
var<uniform> u_draw: DrawUniforms;

@group(2) @binding(0)
var<uniform> u_celestial: SkyCelestialUniforms;

struct VertexIn {
    // J2000 unit equatorial direction
    @location(0) position: vec3<f32>,
    // Quad corner in [-1, 1] x [-1, 1]
    @location(1) uv: vec2<f32>,
    // Star/planet RGB tint (sRGB u8 normalized)
    @location(2) color: vec4<f32>,
    // x = apparent magnitude, y = radius_px, z = twinkle seed, w = is_planet (0 or 1)
    @location(3) aux: vec4<f32>,
    @location(4) normal: vec3<f32>,
};

struct VertexOut {
    @builtin(position) clip_position: vec4<f32>,
    @location(0) quad_uv: vec2<f32>,
    @location(1) star_color: vec3<f32>,
    @location(2) world_dir: vec3<f32>,
    @location(3) star_meta: vec4<f32>,
};

fn sample_sky_lut(dir: vec3<f32>) -> vec3<f32> {
    let az = atan2(dir.x, dir.z);
    let u = fract(az / 6.28318530718);
    let elev = asin(clamp(dir.y, -1.0, 1.0));
    let s_elev = select(-1.0, 1.0, elev >= 0.0);
    let v_raw = 0.5 - 0.5 * s_elev * sqrt(abs(elev) / 1.57079632679);
    let v = clamp(v_raw, 0.5 / 96.0, 1.0 - 0.5 / 96.0);
    return textureSampleLevel(t_sky_lut, s_sky_lut, vec2<f32>(u, v), 0.0).rgb;
}

fn hash21(p: vec2<i32>) -> f32 {
    // Exact integer PCG-2D hash: bit-identical across adjacent cells sharing a lattice
    // vertex, immune to FXC algebraic folding / FMA ULP drift.
    var v = bitcast<vec2<u32>>(p) * vec2<u32>(1664525u, 1664525u) + vec2<u32>(1013904223u, 1013904223u);
    v.x += v.y * 1664525u;
    v.y += v.x * 1664525u;
    v = v ^ (v >> vec2<u32>(16u, 16u));
    v.x += v.y * 1664525u;
    v.y += v.x * 1664525u;
    v = v ^ (v >> vec2<u32>(16u, 16u));
    return f32(v.x >> 8u) * (1.0 / 16777216.0);
}

fn value_noise(p: vec2<f32>) -> f32 {
    let fl = floor(p);
    let f = clamp(p - fl, vec2<f32>(0.0), vec2<f32>(1.0));
    let u = f * f * f * (f * (f * 6.0 - 15.0) + 10.0);
    let i = vec2<i32>(fl);
    let a = hash21(i + vec2<i32>(0, 0));
    let b = hash21(i + vec2<i32>(1, 0));
    let c = hash21(i + vec2<i32>(0, 1));
    let d = hash21(i + vec2<i32>(1, 1));
    return mix(mix(a, b, u.x), mix(c, d, u.x), u.y);
}

fn cloud_fbm(p_in: vec2<f32>) -> f32 {
    var p = p_in;
    var acc = 0.0;
    var amp = 0.52;
    for (var i = 0; i < 4; i++) {
        acc += amp * value_noise(p);
        p = vec2<f32>(p.x * 1.62 - p.y * 1.18, p.x * 1.18 + p.y * 1.62) + vec2<f32>(17.3, 9.1);
        amp *= 0.48;
    }
    return acc;
}

fn cloud_alpha_at(V: vec3<f32>) -> f32 {
    let cloud_cov = u_pass.atmo_sun_disc.w;
    if (cloud_cov <= 0.01 || V.y <= 0.015) {
        return 0.0;
    }
    let r_e = 6360.0;
    let h_c = 2.8;
    let t_cloud = -r_e * V.y + sqrt(r_e * r_e * V.y * V.y + 2.0 * r_e * h_c + h_c * h_c);
    let drift = vec2<f32>(0.014, 0.006) * u_pass.atmo_extra.x;
    let uv_c = V.xz * (t_cloud * 0.13) + drift;
    let n_base = cloud_fbm(uv_c);
    let n_detail = cloud_fbm(uv_c * 2.35 + vec2<f32>(4.2, -2.7));
    let shape = n_base * 0.72 + n_detail * 0.28;
    let thresh = mix(0.72, 0.28, clamp(cloud_cov, 0.0, 1.0));
    let density = smoothstep(thresh, thresh + 0.26, shape);
    let horizon_fade = smoothstep(0.015, 0.16, V.y);
    let overcast = u_pass.sky_horizon.w;
    return density * horizon_fade * mix(0.68, 0.94, overcast);
}

@vertex
fn vs_main(in: VertexIn) -> VertexOut {
    let world_dir = normalize(vec3<f32>(
        dot(u_celestial.j2000_row0.xyz, in.position),
        dot(u_celestial.j2000_row1.xyz, in.position),
        dot(u_celestial.j2000_row2.xyz, in.position),
    ));

    var out: VertexOut;
    out.quad_uv = in.uv;
    out.star_color = in.color.rgb;
    out.world_dir = world_dir;
    out.star_meta = in.aux;

    // Cull stars below horizon
    if (world_dir.y < -0.015) {
        out.clip_position = vec4<f32>(2.0, 2.0, 2.0, 1.0);
        return out;
    }

    let world_pos = u_pass.camera_pos.xyz + world_dir * 46.0;
    var clip = u_pass.view_proj * vec4<f32>(world_pos, 1.0);

    // Expand in exact physical framebuffer pixels so stars stay pinpoint at any resolution
    let pass_vp = u_pass.shadow_params.zw;
    let vp_px = select(u_celestial.viewport_and_flags.xy, pass_vp, pass_vp.x > 0.5 && pass_vp.y > 0.5);
    let radius_px = in.aux.y;
    let ndc_offset = in.uv * (radius_px * 2.0 / max(vp_px, vec2<f32>(1.0)));
    clip.x += ndc_offset.x * clip.w;
    clip.y += ndc_offset.y * clip.w;
    out.clip_position = clip;
    return out;
}

@fragment
fn fs_main(in: VertexOut) -> @location(0) vec4<f32> {
    let r2 = dot(in.quad_uv, in.quad_uv);
    if (r2 > 1.0) {
        discard;
    }
    let V = normalize(in.world_dir);
    if (V.y <= 0.0) {
        discard;
    }

    // Lunar occultation: stars & planets behind the Moon's opaque disc are blocked
    let M = u_celestial.moon_dir_sin_rad.xyz;
    let moon_sin_rad = u_celestial.moon_dir_sin_rad.w;
    let dot_vm = dot(V, M);
    if (dot_vm > 0.0 && moon_sin_rad > 1e-4) {
        let sin_a = length(V - M * dot_vm);
        if (sin_a < moon_sin_rad * 1.02) {
            discard;
        }
    }

    let mag = in.star_meta.x;
    let seed = in.star_meta.z;
    let is_planet = in.star_meta.w;

    // Physical Pogson flux from apparent magnitude (compressed gently for display dynamic range)
    // Mag -4 (Venus) -> ~6.5, Mag -1.46 (Sirius) -> ~2.6, Mag 0 -> ~1.3, Mag 3 -> ~0.22, Mag 6 -> ~0.035
    let flux = 1.30 * pow(10.0, -0.26 * mag);

    // Atmospheric extinction by airmass + zenith optical depth
    let s = max(V.y, 0.008);
    let am = 1.0 / (s + 0.025 * exp(-11.0 * s));
    let k_ext = u_celestial.celestial_params.y;
    let ext = exp(-k_ext * am * 0.72) * smoothstep(0.0, 0.045, V.y);

    // Realistic scintillation for stars (stronger near horizon); ZERO scintillation for planets!
    let t = u_celestial.celestial_params.w;
    let tw_amp = select(min(0.10 + 0.07 * am, 0.42), 0.0, is_planet > 0.5);
    let tw = 1.0 + tw_amp * sin(t * (3.7 + seed * 5.3) + seed * 62.83) * cos(t * (2.3 + seed * 3.1));

    // Cloud & overcast occlusion
    let c_alpha = cloud_alpha_at(V);
    let vis_scale = u_celestial.celestial_params.z * (1.0 - c_alpha * 0.96);
    if (vis_scale <= 0.002) {
        discard;
    }

    // Background sky luminance contrast fade: faint stars vanish naturally in twilight/moonlight/daylight,
    // while Venus, Jupiter, and Sirius pierce civil twilight.
    let sky_bg = sample_sky_lut(V);
    let sky_luma = dot(sky_bg, vec3<f32>(0.2126, 0.7152, 0.0722));
    let contrast = smoothstep(sky_luma * 2.2, sky_luma * 7.5 + 0.004, flux * ext);
    if (contrast <= 0.002) {
        discard;
    }

    let psf = exp(-r2 * 4.2);
    let radiance = in.star_color * (flux * ext * tw * vis_scale * contrast * psf);
    return vec4<f32>(max(radiance, vec3<f32>(0.0)), 1.0);
}
