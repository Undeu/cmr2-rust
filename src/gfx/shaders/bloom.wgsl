struct BloomUniforms {
    // x = 1.0 / src_w, y = 1.0 / src_h, z = threshold, w = soft_knee
    texel_and_thresh: vec4<f32>,
    // x = filter_radius_x, y = filter_radius_y, z = mip_weight, w = reserved
    filter_params: vec4<f32>,
};

@group(0) @binding(0)
var t_src: texture_2d<f32>;
@group(0) @binding(1)
var s_lin: sampler;
@group(0) @binding(2)
var<uniform> u: BloomUniforms;

struct VertexOut {
    @builtin(position) clip_position: vec4<f32>,
    @location(0) uv: vec2<f32>,
};

@vertex
fn vs_main(@builtin(vertex_index) index: u32) -> VertexOut {
    var positions = array<vec2<f32>, 3>(
        vec2<f32>(-1.0, -1.0),
        vec2<f32>(3.0, -1.0),
        vec2<f32>(-1.0, 3.0),
    );
    let pos = positions[index];
    var out: VertexOut;
    out.clip_position = vec4<f32>(pos, 0.0, 1.0);
    out.uv = vec2<f32>(pos.x * 0.5 + 0.5, 0.5 - pos.y * 0.5);
    return out;
}

fn sanitize(c: vec3<f32>) -> vec3<f32> {
    return select(vec3<f32>(0.0), min(c, vec3<f32>(64.0)), c >= vec3<f32>(0.0));
}

fn luma(c: vec3<f32>) -> f32 {
    return dot(c, vec3<f32>(0.2126, 0.7152, 0.0722));
}

fn soft_threshold(c: vec3<f32>, threshold: f32, knee: f32) -> vec3<f32> {
    let br = max(c.r, max(c.g, c.b));
    let k = max(knee, 1e-4);
    let soft = clamp(br - threshold + k, 0.0, 2.0 * k);
    let soft_term = (soft * soft) / (4.0 * k);
    let contrib = max(soft_term, br - threshold) / max(br, 1e-4);
    return c * max(contrib, 0.0);
}

fn karis_weight(c: vec3<f32>) -> f32 {
    return 1.0 / (1.0 + luma(c));
}

fn sample_src(uv: vec2<f32>) -> vec3<f32> {
    return sanitize(textureSampleLevel(t_src, s_lin, uv, 0.0).rgb);
}

fn sample_thresh(uv: vec2<f32>, threshold: f32, knee: f32) -> vec3<f32> {
    return soft_threshold(sample_src(uv), threshold, knee);
}

// First downsample: Jimenez 13-tap + soft-knee extraction + Karis average anti-firefly.
@fragment
fn fs_downsample_first(in: VertexOut) -> @location(0) vec4<f32> {
    let tx = u.texel_and_thresh.x;
    let ty = u.texel_and_thresh.y;
    let th = u.texel_and_thresh.z;
    let kn = u.texel_and_thresh.w;
    let uv = in.uv;

    let a = sample_thresh(uv + vec2<f32>(-2.0 * tx,  2.0 * ty), th, kn);
    let b = sample_thresh(uv + vec2<f32>( 0.0,       2.0 * ty), th, kn);
    let c = sample_thresh(uv + vec2<f32>( 2.0 * tx,  2.0 * ty), th, kn);

    let d = sample_thresh(uv + vec2<f32>(-2.0 * tx,  0.0     ), th, kn);
    let e = sample_thresh(uv,                                   th, kn);
    let f = sample_thresh(uv + vec2<f32>( 2.0 * tx,  0.0     ), th, kn);

    let g = sample_thresh(uv + vec2<f32>(-2.0 * tx, -2.0 * ty), th, kn);
    let h = sample_thresh(uv + vec2<f32>( 0.0,      -2.0 * ty), th, kn);
    let i = sample_thresh(uv + vec2<f32>( 2.0 * tx, -2.0 * ty), th, kn);

    let j = sample_thresh(uv + vec2<f32>(-tx,  ty), th, kn);
    let k = sample_thresh(uv + vec2<f32>( tx,  ty), th, kn);
    let l = sample_thresh(uv + vec2<f32>(-tx, -ty), th, kn);
    let m = sample_thresh(uv + vec2<f32>( tx, -ty), th, kn);

    let g0 = (j + k + l + m) * 0.25;
    let g1 = (a + b + d + e) * 0.25;
    let g2 = (b + c + e + f) * 0.25;
    let g3 = (d + e + g + h) * 0.25;
    let g4 = (e + f + h + i) * 0.25;

    let w0 = 0.5 * karis_weight(g0);
    let w1 = 0.125 * karis_weight(g1);
    let w2 = 0.125 * karis_weight(g2);
    let w3 = 0.125 * karis_weight(g3);
    let w4 = 0.125 * karis_weight(g4);

    let w_sum = max(w0 + w1 + w2 + w3 + w4, 1e-5);
    let res = (g0 * w0 + g1 * w1 + g2 * w2 + g3 * w3 + g4 * w4) / w_sum;
    return vec4<f32>(max(res, vec3<f32>(0.0)), 1.0);
}

// Subsequent downsamples: standard Jimenez 13-tap filter.
@fragment
fn fs_downsample(in: VertexOut) -> @location(0) vec4<f32> {
    let tx = u.texel_and_thresh.x;
    let ty = u.texel_and_thresh.y;
    let uv = in.uv;

    let a = sample_src(uv + vec2<f32>(-2.0 * tx,  2.0 * ty));
    let b = sample_src(uv + vec2<f32>( 0.0,       2.0 * ty));
    let c = sample_src(uv + vec2<f32>( 2.0 * tx,  2.0 * ty));

    let d = sample_src(uv + vec2<f32>(-2.0 * tx,  0.0     ));
    let e = sample_src(uv);
    let f = sample_src(uv + vec2<f32>( 2.0 * tx,  0.0     ));

    let g = sample_src(uv + vec2<f32>(-2.0 * tx, -2.0 * ty));
    let h = sample_src(uv + vec2<f32>( 0.0,      -2.0 * ty));
    let i = sample_src(uv + vec2<f32>( 2.0 * tx, -2.0 * ty));

    let j = sample_src(uv + vec2<f32>(-tx,  ty));
    let k = sample_src(uv + vec2<f32>( tx,  ty));
    let l = sample_src(uv + vec2<f32>(-tx, -ty));
    let m = sample_src(uv + vec2<f32>( tx, -ty));

    var res = e * 0.125;
    res += (a + c + g + i) * 0.03125;
    res += (b + d + f + h) * 0.0625;
    res += (j + k + l + m) * 0.125;
    return vec4<f32>(max(res, vec3<f32>(0.0)), 1.0);
}

// Upsample: 9-tap 3x3 tent filter blended additively onto previous mip.
@fragment
fn fs_upsample(in: VertexOut) -> @location(0) vec4<f32> {
    let rx = u.filter_params.x;
    let ry = u.filter_params.y;
    let w = u.filter_params.z;
    let uv = in.uv;

    let a = sample_src(uv + vec2<f32>(-rx,  ry));
    let b = sample_src(uv + vec2<f32>(0.0,  ry));
    let c = sample_src(uv + vec2<f32>( rx,  ry));

    let d = sample_src(uv + vec2<f32>(-rx, 0.0));
    let e = sample_src(uv);
    let f = sample_src(uv + vec2<f32>( rx, 0.0));

    let g = sample_src(uv + vec2<f32>(-rx, -ry));
    let h = sample_src(uv + vec2<f32>(0.0, -ry));
    let i = sample_src(uv + vec2<f32>( rx, -ry));

    let tent = (e * 4.0 + (b + d + f + h) * 2.0 + (a + c + g + i)) * (1.0 / 16.0);
    return vec4<f32>(max(tent * w, vec3<f32>(0.0)), 1.0);
}
