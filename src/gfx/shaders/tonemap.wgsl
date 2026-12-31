struct TonemapUniforms {
    // x = scene_paper_white_scale (paper_white_nits / 80.0),
    // y = peak_ratio (max(peak_nits / paper_white_nits, 1.0)),
    // z = hdr_enabled (0.0 = SDR, 1.0 = HDR scRGB),
    // w = reserved
    params: vec4<f32>,
    // x = bloom_strength,
    // y = flare_strength,
    // z = vignette_k (cos^4 optical falloff strength),
    // w = dither_enabled (1.0 in SDR when post active, 0.0 otherwise)
    post_params: vec4<f32>,
    // x = auto_exposure_apply (0..1), y = rcas_strength, z/w = reserved
    post_params2: vec4<f32>,
};

@group(0) @binding(0)
var t_hdr: texture_2d<f32>;
@group(0) @binding(1)
var<uniform> u: TonemapUniforms;
@group(0) @binding(2)
var t_bloom: texture_2d<f32>;
@group(0) @binding(3)
var t_flare: texture_2d<f32>;
@group(0) @binding(4)
var s_lin: sampler;
@group(0) @binding(5)
var t_exposure: texture_2d<f32>;

struct VertexOut {
    @builtin(position) clip_position: vec4<f32>,
};

@vertex
fn vs_main(@builtin(vertex_index) index: u32) -> VertexOut {
    var positions = array<vec2<f32>, 3>(
        vec2<f32>(-1.0, -1.0),
        vec2<f32>(3.0, -1.0),
        vec2<f32>(-1.0, 3.0),
    );
    var out: VertexOut;
    out.clip_position = vec4<f32>(positions[index], 0.0, 1.0);
    return out;
}

fn sanitize_hdr(c: vec3<f32>) -> vec3<f32> {
    return select(vec3<f32>(0.0), min(c, vec3<f32>(1000.0)), c >= vec3<f32>(0.0));
}

fn pbr_neutral_tonemap(color_in: vec3<f32>, peak_cap: f32) -> vec3<f32> {
    let cap = max(peak_cap, 1.0);
    let start_compression = max(cap * 0.8, 0.8);
    let desaturation = 0.15;
    var color = max(color_in, vec3<f32>(0.0));

    // Subtle human scotopic (Purkinje) desaturation in deep night shadows only (< 0.045 linear).
    // Preserves exact linear chroma above 0.045 and prevents saturated banners/sponsors from
    // appearing fluorescent against dark neutral surfaces at night.
    let luma = dot(color, vec3<f32>(0.2126, 0.7152, 0.0722));
    if (luma < 0.045) {
        let rod_luma = dot(color, vec3<f32>(0.08, 0.62, 0.30));
        let scotopic_w = (1.0 - smoothstep(0.002, 0.045, luma)) * 0.42;
        let rod_color = vec3<f32>(0.78, 0.88, 1.04) * rod_luma;
        color = mix(color, rod_color, scotopic_w);
    }

    let peak = max(color.r, max(color.g, color.b));
    if (peak < start_compression) {
        return color;
    }
    let d = cap - start_compression;
    let new_peak = cap - d * d / (peak + d - start_compression);
    color *= new_peak / peak;
    let g = 1.0 - 1.0 / (desaturation * (peak - new_peak) + 1.0);
    return mix(color, vec3<f32>(new_peak), g);
}

fn linear_to_srgb_channel(c: f32) -> f32 {
    let x = clamp(c, 0.0, 1.0);
    if (x <= 0.0031308) {
        return x * 12.92;
    }
    return 1.055 * pow(x, 1.0 / 2.4) - 0.055;
}

fn linear_to_srgb(c: vec3<f32>) -> vec3<f32> {
    return vec3<f32>(
        linear_to_srgb_channel(c.r),
        linear_to_srgb_channel(c.g),
        linear_to_srgb_channel(c.b),
    );
}

fn finish_tonemap(color_in: vec3<f32>) -> vec3<f32> {
    let safe = sanitize_hdr(color_in);
    if (u.params.z >= 0.5) {
        let mapped = pbr_neutral_tonemap(safe, max(u.params.y, 1.0));
        return mapped * u.params.x;
    }
    return linear_to_srgb(pbr_neutral_tonemap(safe, 1.0));
}

// Interleaved Gradient Noise (Jimenez 2014) -> triangular PDF in [-1, 1] for 8-bit anti-banding.
fn ign(p: vec2<f32>) -> f32 {
    return fract(52.9829189 * fract(dot(p, vec2<f32>(0.06711056, 0.00583715))));
}

fn triangular_dither(p: vec2<f32>) -> f32 {
    let n1 = ign(p);
    let n2 = ign(p + vec2<f32>(17.0, 31.0));
    return (n1 - n2) * (1.0 / 255.0);
}

fn luma_rgb(c: vec3<f32>) -> f32 {
    return dot(c, vec3<f32>(0.2126, 0.7152, 0.0722));
}

fn karis_fwd(c: vec3<f32>) -> vec3<f32> {
    let s = sanitize_hdr(c);
    return s / (1.0 + luma_rgb(s));
}

fn karis_inv(c: vec3<f32>) -> vec3<f32> {
    let s = max(c, vec3<f32>(0.0));
    let l = min(luma_rgb(s), 0.999);
    return sanitize_hdr(s / max(1.0 - l, 1e-4));
}

// Non-feedback FidelityFX-style RCAS operating in Karis-compressed HDR space so highlights never ring.
fn apply_rcas(coord: vec2<i32>, dims: vec2<i32>, center_hdr: vec3<f32>, strength: f32) -> vec3<f32> {
    let max_coord = max(dims - vec2<i32>(1, 1), vec2<i32>(0, 0));
    let c = karis_fwd(center_hdr);
    let n = karis_fwd(textureLoad(t_hdr, clamp(coord + vec2<i32>(0, -1), vec2<i32>(0, 0), max_coord), 0).rgb);
    let s = karis_fwd(textureLoad(t_hdr, clamp(coord + vec2<i32>(0, 1), vec2<i32>(0, 0), max_coord), 0).rgb);
    let w = karis_fwd(textureLoad(t_hdr, clamp(coord + vec2<i32>(-1, 0), vec2<i32>(0, 0), max_coord), 0).rgb);
    let e = karis_fwd(textureLoad(t_hdr, clamp(coord + vec2<i32>(1, 0), vec2<i32>(0, 0), max_coord), 0).rgb);

    let l_c = luma_rgb(c);
    let l_n = luma_rgb(n);
    let l_s = luma_rgb(s);
    let l_w = luma_rgb(w);
    let l_e = luma_rgb(e);

    let min_l = min(l_c, min(min(l_n, l_s), min(l_w, l_e)));
    let max_l = max(l_c, max(max(l_n, l_s), max(l_w, l_e)));
    let hit_min = min_l / max(4.0 * max_l, 1e-4);
    let hit_max = (1.0 - max_l) / max(4.0 * min_l - 4.0, -1e-4);
    let lobe_rgb = max(-hit_min, hit_max);
    let lobe = clamp(lobe_rgb * clamp(strength, 0.0, 1.0), -0.18, 0.0);

    let sharpened = max((c + lobe * (n + s + w + e)) / max(1.0 + 4.0 * lobe, 1e-4), vec3<f32>(0.0));
    return karis_inv(sharpened);
}

@fragment
fn fs_opaque(in: VertexOut) -> @location(0) vec4<f32> {
    let coord = vec2<i32>(in.clip_position.xy);
    let idims = vec2<i32>(textureDimensions(t_hdr));
    let dims = vec2<f32>(idims);
    var hdr = sanitize_hdr(textureLoad(t_hdr, coord, 0).rgb);
    if (u.post_params2.y > 0.001) {
        hdr = apply_rcas(coord, idims, hdr, u.post_params2.y);
    }

    let uv = in.clip_position.xy / max(dims, vec2<f32>(1.0));

    if (u.post_params2.x > 0.001) {
        let ev_raw = textureLoad(t_exposure, vec2<i32>(0, 0), 0).r;
        let ev_gain = select(1.0, clamp(ev_raw, 0.0625, 16.0), ev_raw >= 0.05 && ev_raw <= 20.0);
        hdr *= mix(1.0, ev_gain, smoothstep(0.0, 0.15, u.post_params2.x));
    }

    if (u.post_params.x > 0.0) {
        let bloom = sanitize_hdr(textureSampleLevel(t_bloom, s_lin, uv, 0.0).rgb);
        hdr += bloom * u.post_params.x;
    }
    if (u.post_params.y > 0.0) {
        let flare = sanitize_hdr(textureSampleLevel(t_flare, s_lin, uv, 0.0).rgb);
        hdr += flare * u.post_params.y;
    }
    if (u.post_params.z > 0.0) {
        let aspect = dims.x / max(dims.y, 1.0);
        let d = (uv - vec2<f32>(0.5, 0.5)) * vec2<f32>(mix(1.0, aspect, 0.35), 1.0);
        let cos_a = inverseSqrt(1.0 + dot(d, d) * u.post_params.z);
        let cos2 = cos_a * cos_a;
        hdr *= cos2 * cos2;
    }

    var mapped = finish_tonemap(hdr);
    if (u.params.z < 0.5 && u.post_params.w > 0.5) {
        let d = triangular_dither(in.clip_position.xy);
        mapped = clamp(mapped + vec3<f32>(d), vec3<f32>(0.0), vec3<f32>(1.0));
    }
    return vec4<f32>(mapped, 1.0);
}

@fragment
fn fs_overlay(in: VertexOut) -> @location(0) vec4<f32> {
    let coord = vec2<i32>(in.clip_position.xy);
    let c = textureLoad(t_hdr, coord, 0);
    if (c.a < 1e-4) {
        discard;
    }
    let unpremul = c.rgb / max(c.a, 1e-4);
    let mapped = finish_tonemap(unpremul);
    return vec4<f32>(mapped, clamp(c.a, 0.0, 1.0));
}
