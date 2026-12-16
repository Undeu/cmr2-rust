struct ShadowPassUniforms {
    light_vp: mat4x4<f32>,
    billboard_right: vec4<f32>,
    billboard_forward: vec4<f32>,
    params: vec4<f32>,
};

// #include "common_draw_uniforms.wgsl"

@group(0) @binding(0)
var<uniform> u_pass: ShadowPassUniforms;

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
    @location(1) alpha: f32,
};

@vertex
fn vs_main(in: VertexIn) -> VertexOut {
    let local_offset = u_pass.billboard_right.xyz * in.aux.x
        + vec3<f32>(0.0, in.aux.y, 0.0)
        + u_pass.billboard_forward.xyz * in.aux.z;
    let world_pos = (u_draw.model * vec4<f32>(in.position, 1.0)).xyz + local_offset;
    var out: VertexOut;
    out.clip_position = u_pass.light_vp * vec4<f32>(world_pos, 1.0);
    out.uv = in.uv;
    out.alpha = in.color.a;
    return out;
}

@fragment
fn fs_alpha_test(in: VertexOut) {
    let texel = textureSample(t_tex, s_tex, in.uv);
    let alpha_flags = u_draw.flags.x;
    if ((alpha_flags & ALPHA_FLAG_BROKEN_GLASS) != 0u) {
        if (texel.a < 0.85) {
            discard;
        }
    } else if ((alpha_flags & (ALPHA_FLAG_GLASS_BLEND | ALPHA_FLAG_ADDITIVE)) != 0u) {
        if (texel.a * in.alpha < 0.85) {
            discard;
        }
    } else if ((alpha_flags & ALPHA_FLAG_CUTOUT) != 0u) {
        if (texel.a < 0.5) {
            discard;
        }
    }
}
