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
@group(2) @binding(1)
var t_moon: texture_2d<f32>;
@group(2) @binding(2)
var t_milky_way: texture_2d<f32>;
@group(2) @binding(3)
var s_celestial: sampler;

struct VertexIn {
    @location(0) position: vec3<f32>,
    @location(1) uv: vec2<f32>,
    @location(2) color: vec4<f32>,
    @location(3) aux: vec4<f32>,
    @location(4) normal: vec3<f32>,
};

struct VertexOut {
    @builtin(position) clip_position: vec4<f32>,
    @location(0) view_dir: vec3<f32>,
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

fn hg_phase(cos_theta: f32, g: f32) -> f32 {
    let ct = clamp(cos_theta, -1.0, 1.0);
    let g2 = g * g;
    let d = max(1.0 + g2 - 2.0 * g * ct, 1e-4);
    return (1.0 - g2) / (12.5663706 * d * sqrt(d));
}

fn airmass(sin_elev: f32) -> f32 {
    let s = max(sin_elev, 0.005);
    // Rozenberg / Kasten-Young approximation
    return 1.0 / (s + 0.025 * exp(-11.0 * s));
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

@vertex
fn vs_main(in: VertexIn) -> VertexOut {
    let world_pos = (u_draw.model * vec4<f32>(in.position, 1.0)).xyz;
    var out: VertexOut;
    out.clip_position = u_pass.view_proj * vec4<f32>(world_pos, 1.0);
    out.view_dir = in.position;
    return out;
}

@fragment
fn fs_main(in: VertexOut) -> @location(0) vec4<f32> {
    let V = normalize(in.view_dir);
    // Uniform control flow pixel angular width for crisp anti-aliased Sun & Moon discs
    let px_rad = max(max(length(dpdx(V)), length(dpdy(V))), 0.00022);

    let S = u_celestial.sun_dir_sin_rad.xyz;
    let sun_sin_rad = u_celestial.sun_dir_sin_rad.w;
    let M = u_celestial.moon_dir_sin_rad.xyz;
    let moon_sin_rad = u_celestial.moon_dir_sin_rad.w;
    let moon_illum = u_celestial.moon_right.w;

    var sky = sample_sky_lut(V);
    let sky_luma = dot(sky, vec3<f32>(0.2126, 0.7152, 0.0722));
    let k_ext = u_celestial.celestial_params.y;

    // 1. Evaluate Moon disc mask & surface (visible BOTH day and night!)
    var moon_disc = 0.0;
    var moon_contrib = vec3<f32>(0.0);
    let dot_vm = dot(V, M);
    if (dot_vm > 0.0 && V.y > -0.025 && moon_sin_rad > 1e-4) {
        let proj = V - M * dot_vm;
        let sin_a = length(proj);
        let aa = max(px_rad * 0.9, 0.00022);
        if (sin_a < moon_sin_rad + aa) {
            moon_disc = 1.0 - smoothstep(moon_sin_rad - aa, moon_sin_rad + aa, sin_a);
            let mx = dot(proj, u_celestial.moon_right.xyz) / moon_sin_rad;
            let my = dot(proj, u_celestial.moon_up.xyz) / moon_sin_rad;
            let r2 = mx * mx + my * my;
            let mz = sqrt(max(1.0 - r2, 0.0));
            // World-space unit normal on the Moon sphere facing the observer
            let n_moon = normalize(
                u_celestial.moon_right.xyz * mx
                    + u_celestial.moon_up.xyz * my
                    - M * mz
            );
            // Verified NASA LRO equirectangular convention: u=0.5 near side, +mx=Mare Crisium, +my=North
            let lon_m = atan2(mx, mz);
            let lat_m = asin(clamp(my, -1.0, 1.0));
            let uv_m = vec2<f32>(0.5 + lon_m / 6.28318530718, clamp(0.5 - lat_m / 3.14159265359, 0.002, 0.998));
            let albedo = textureSampleLevel(t_moon, s_celestial, uv_m, 0.0).rgb;

            // Lommel-Seeliger regolith reflectance (flat full moon, realistic lunar terminator)
            let cos_i = max(dot(n_moon, S), 0.0);
            let cos_v = max(mz, 0.06);
            let term_soft = smoothstep(0.0, 0.035, cos_i);
            let ls = (cos_i / (cos_i + cos_v)) * 2.0 * term_soft;

            let sunlit = albedo * u_celestial.moon_radiance.rgb * ls;
            let earthshine = albedo * vec3<f32>(0.68, 0.80, 1.04) * u_celestial.moon_radiance.w * (1.0 - term_soft * 0.85);

            // Atmospheric extinction & horizon reddening (Rayleigh wavelength dependence)
            let am = airmass(V.y);
            let t_moon_rgb = exp(-vec3<f32>(0.55, 0.82, 1.32) * (k_ext * am * 0.55));
            let horizon_clip = smoothstep(-0.015, 0.012, V.y);
            moon_contrib = (sunlit + earthshine) * t_moon_rgb * (moon_disc * horizon_clip);
        }
    }

    // 2. Milky Way (always physically present in Galactic coords; soft cool scotopic celestial veil)
    let mw_clarity = u_celestial.celestial_params.x;
    if (mw_clarity > 0.005 && V.y > 0.0 && moon_disc < 0.999) {
        let g = vec3<f32>(
            dot(u_celestial.gal_row0.xyz, V),
            dot(u_celestial.gal_row1.xyz, V),
            dot(u_celestial.gal_row2.xyz, V),
        );
        let l_gal = atan2(g.y, g.x);
        let b_gal = asin(clamp(g.z, -1.0, 1.0));
        // Verified NASA SVS Deep Star Maps 2020 Galactic convention: LMC (l=-79.5°, b=-32.9°) at u≈0.72, v≈0.68
        let uv_g = vec2<f32>(fract(0.5 - l_gal / 6.28318530718), clamp(0.5 - b_gal / 3.14159265359, 0.002, 0.998));

        // 5-tap diffuse sample in Galactic UV so photographic dust clumps melt into a soft celestial haze.
        let du = 0.0065;
        let dv = 0.0085;
        let mw_c = textureSampleLevel(t_milky_way, s_celestial, uv_g, 0.0).rgb;
        let mw_1 = textureSampleLevel(t_milky_way, s_celestial, vec2<f32>(fract(uv_g.x + du), clamp(uv_g.y + dv, 0.002, 0.998)), 0.0).rgb;
        let mw_2 = textureSampleLevel(t_milky_way, s_celestial, vec2<f32>(fract(uv_g.x - du), clamp(uv_g.y + dv, 0.002, 0.998)), 0.0).rgb;
        let mw_3 = textureSampleLevel(t_milky_way, s_celestial, vec2<f32>(fract(uv_g.x + du), clamp(uv_g.y - dv, 0.002, 0.998)), 0.0).rgb;
        let mw_4 = textureSampleLevel(t_milky_way, s_celestial, vec2<f32>(fract(uv_g.x - du), clamp(uv_g.y - dv, 0.002, 0.998)), 0.0).rgb;
        let mw_soft = mw_c * 0.28 + (mw_1 + mw_2 + mw_3 + mw_4) * 0.18;

        // Naked-eye scotopic silvery-blue starlight (zero brown/orange photographic dust tint).
        let mw_luma = dot(mw_soft, vec3<f32>(0.2126, 0.7152, 0.0722));
        let mw_band = pow(max(mw_luma, 0.0), 0.82);
        let mw_color = vec3<f32>(0.74, 0.84, 1.04) * mw_band;

        let am = airmass(V.y);
        let ext = exp(-k_ext * am * 1.05) * smoothstep(0.03, 0.24, V.y);
        // Natural contrast washout against daylight / twilight / bright moonlight sky
        let bg_mask = 1.0 / (1.0 + sky_luma * 220.0);
        let mw_rad = mw_color * (0.048 * mw_clarity * ext * bg_mask * (1.0 - moon_disc));
        sky += mw_rad;
    }

    // Add Moon surface behind foreground atmosphere (unlit limb blends naturally into daytime sky)
    sky += moon_contrib;

    // 3. Exact apparent angular size Sun disc + corona
    let sun_vis = u_pass.sky_zenith.w;
    let dot_vs = dot(V, S);
    if (sun_vis > 0.005 && dot_vs > 0.0 && V.y > -0.02 && sun_sin_rad > 1e-4) {
        let proj_s = V - S * dot_vs;
        let sin_s = length(proj_s);
        let aa_s = max(px_rad * 0.9, 0.00022);
        let disc = 1.0 - smoothstep(sun_sin_rad - aa_s, sun_sin_rad + aa_s, sin_s);
        // Subtle limb darkening across exact solar disc
        let mu_s = sqrt(max(1.0 - min((sin_s / sun_sin_rad) * (sin_s / sun_sin_rad), 1.0), 0.0));
        let limb = 0.65 + 0.35 * pow(mu_s, 0.45);
        // Tight realistic atmospheric aureole so the exact 0.53° solar disc stays true-to-size
        let corona = exp(-sin_s / max(sun_sin_rad * 1.8, 1e-4)) * 0.055;
        sky += u_pass.atmo_sun_disc.rgb * (disc * limb + corona);
    }

    // 4. Procedural clouds (lit by Sun by day/twilight AND subtle silver lining by Moon at night)
    let cloud_cov = u_pass.atmo_sun_disc.w;
    if (cloud_cov > 0.01 && V.y > 0.015) {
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
        let cloud_alpha = density * horizon_fade * mix(0.68, 0.94, overcast);

        if (cloud_alpha > 0.002) {
            let cos_sun = dot(V, S);
            let silver_s = hg_phase(cos_sun, 0.65) * 2.4;
            let beer = exp(-density * 1.45);
            let powder = 1.0 - exp(-density * 2.8);
            let direct_sun = u_pass.sun_color.rgb * (u_pass.sun_dir.w * sun_vis * (0.45 + silver_s * beer * powder * 1.6));

            // Lunar cloud silver lining when Moon is up
            let moon_vis_c = smoothstep(-0.02, 0.08, M.y) * moon_illum * (1.0 - overcast * 0.65);
            let cos_moon = dot(V, M);
            let silver_m = hg_phase(cos_moon, 0.72) * 2.6;
            let direct_moon = vec3<f32>(0.72, 0.84, 1.05) * (0.045 * moon_vis_c * (0.35 + silver_m * beer * 1.8));

            let ambient = mix(u_pass.sky_ambient.rgb * 0.85, u_pass.sky_horizon.rgb * 0.95, 0.45);
            let cloud_lit = (ambient + direct_sun + direct_moon) * mix(1.0, 0.78, density * 0.45);
            sky = mix(sky, cloud_lit, cloud_alpha);
        }
    }

    return vec4<f32>(max(sky, vec3<f32>(0.0)), 1.0);
}
