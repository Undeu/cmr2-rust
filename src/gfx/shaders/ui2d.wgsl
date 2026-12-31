struct UiUniforms {
    // xy = logical screen width, height; z = ui_hdr_scale (0.0 in SDR, ui_paper_white_nits / 80.0 in HDR)
    screen_size: vec4<f32>,
};

@group(0) @binding(0)
var<uniform> u: UiUniforms;

@group(1) @binding(0)
var t_tex: texture_2d<f32>;
@group(1) @binding(1)
var s_tex: sampler;

struct VertexIn {
    @location(0) position: vec3<f32>,
    @location(1) uv: vec2<f32>,
    @location(2) color: vec4<f32>,
    @location(3) aux: vec4<f32>,
};

struct VertexOut {
    @builtin(position) clip_position: vec4<f32>,
    @location(0) uv: vec2<f32>,
    @location(1) tint: vec4<f32>,
    @location(2) aux: vec4<f32>,
};

@vertex
fn vs_main(in: VertexIn) -> VertexOut {
    let ndc_x = (in.position.x / max(u.screen_size.x, 1.0)) * 2.0 - 1.0;
    let ndc_y = 1.0 - (in.position.y / max(u.screen_size.y, 1.0)) * 2.0;
    var out: VertexOut;
    out.clip_position = vec4<f32>(ndc_x, ndc_y, 0.0, 1.0);
    out.uv = in.uv;
    out.tint = in.color;
    out.aux = in.aux;
    return out;
}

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

@fragment
fn fs_main(in: VertexOut) -> @location(0) vec4<f32> {
    let texel = textureSample(t_tex, s_tex, in.uv);
    let px_scale = max(
        length(vec2<f32>(dpdx(in.uv.x), dpdy(in.uv.x))),
        length(vec2<f32>(dpdx(in.uv.y), dpdy(in.uv.y))),
    );
    var rgba = texel * in.tint;
    if (in.aux.z > 0.0) {
        // SDF rounded-box mode: uv holds local logical pixel offset from box center.
        // aux.xy = half_size, aux.z = corner_radius, aux.w = mode:
        //   0.0         -> filled rounded rectangle
        //   (0, 100)    -> rounded border stroke of thickness aux.w
        //   < 0.0       -> soft drop shadow / glow with blur = -aux.w
        //   >= 100.0    -> smoked carbon-fiber panel (weave strength = aux.w - 100.0)
        let half_size = in.aux.xy;
        let radius = min(in.aux.z, min(half_size.x, half_size.y));
        let p = in.uv;
        let q = abs(p) - (half_size - vec2<f32>(radius, radius));
        let dist = length(max(q, vec2<f32>(0.0, 0.0))) + min(max(q.x, q.y), 0.0) - radius;
        let aa = clamp(px_scale * 0.65, 0.35, 1.15);
        var col = in.tint;
        if (in.aux.w < 0.0) {
            let blur = max(-in.aux.w, 1.0);
            let alpha = 1.0 - smoothstep(-blur * 0.25, blur, dist);
            col.a = col.a * alpha * alpha;
        } else if (in.aux.w >= 100.0) {
            let weave_strength = clamp(in.aux.w - 100.0, 0.0, 1.0);
            let mask = 1.0 - smoothstep(-aa, aa, dist);
            let px = in.clip_position.xy;
            let cell = floor(px * 0.5);
            let diag = (i32(cell.x) + i32(cell.y)) & 3;
            let checker = select(0.0, 1.0, (diag == 0) || (diag == 1));
            let stripe = sin((px.x - px.y) * 0.785398) * 0.5 + 0.5;
            let twill = mix(0.90, 1.10, checker * 0.65 + stripe * 0.35);
            let weave = mix(1.0, twill, weave_strength);
            let top_edge = 1.0 - smoothstep(0.0, 2.5, p.y + half_size.y);
            let rim = top_edge * 0.075 * mask;
            col = vec4<f32>(
                clamp(col.rgb * weave + vec3<f32>(rim, rim, rim), vec3<f32>(0.0), vec3<f32>(1.0)),
                col.a * mask,
            );
        } else if (in.aux.w > 0.0) {
            let thick = in.aux.w;
            let outer = 1.0 - smoothstep(-aa, aa, dist);
            let inner = 1.0 - smoothstep(-aa, aa, dist + thick);
            col.a = col.a * clamp(outer - inner, 0.0, 1.0);
        } else {
            let mask = 1.0 - smoothstep(-aa, aa, dist);
            col.a = col.a * mask;
        }
        rgba = col;
    }
    if (u.screen_size.z > 0.0) {
        let lin = srgb_to_linear(clamp(rgba.rgb, vec3<f32>(0.0), vec3<f32>(1.0)));
        return vec4<f32>(lin * u.screen_size.z, clamp(rgba.a, 0.0, 1.0));
    }
    return rgba;
}
