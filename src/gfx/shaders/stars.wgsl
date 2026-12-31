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

// #include "common_sky.wgsl"
// #include "common_clouds.wgsl"

fn cloud_alpha_at(V: vec3<f32>) -> f32 {
    return cloud_sample_at(V).y;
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

struct MrtOut {
    @location(0) color: vec4<f32>,
    @location(1) velocity: vec2<f32>,
};

fn eval_star_color(in: VertexOut) -> vec4<f32> {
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

@fragment
fn fs_main(in: VertexOut) -> @location(0) vec4<f32> {
    return eval_star_color(in);
}

@fragment
fn fs_main_mrt(in: VertexOut) -> MrtOut {
    var out: MrtOut;
    out.color = eval_star_color(in);
    out.velocity = vec2<f32>(0.0);
    return out;
}
