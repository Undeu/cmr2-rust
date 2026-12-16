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
};

@vertex
fn vs_main(in: VertexIn) -> VertexOut {
    let ndc_x = (in.position.x / max(u.screen_size.x, 1.0)) * 2.0 - 1.0;
    let ndc_y = 1.0 - (in.position.y / max(u.screen_size.y, 1.0)) * 2.0;
    var out: VertexOut;
    out.clip_position = vec4<f32>(ndc_x, ndc_y, 0.0, 1.0);
    out.uv = in.uv;
    out.tint = in.color;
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
    let rgba = texel * in.tint;
    if (u.screen_size.z > 0.0) {
        let lin = srgb_to_linear(clamp(rgba.rgb, vec3<f32>(0.0), vec3<f32>(1.0)));
        return vec4<f32>(lin * u.screen_size.z, clamp(rgba.a, 0.0, 1.0));
    }
    return rgba;
}
