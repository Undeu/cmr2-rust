// #include "common_pass_uniforms.wgsl"
// #include "common_draw_uniforms.wgsl"

@group(0) @binding(0)
var<uniform> u_pass: PassUniforms;

@group(1) @binding(0)
var t_tex: texture_2d<f32>;
@group(1) @binding(1)
var s_tex: sampler;

@group(2) @binding(0)
var t_mask: texture_2d<f32>;
@group(2) @binding(1)
var s_mask: sampler;

@group(3) @binding(0)
var<uniform> u_draw: DrawUniforms;

struct VertexIn {
    @location(0) position: vec3<f32>,
    @location(1) uv: vec2<f32>,
    @location(2) color: vec4<f32>,
    @location(3) aux: vec4<f32>,
};

struct VertexOut {
    @builtin(position) clip_position: vec4<f32>,
    @location(0) uv: vec2<f32>,
    @location(1) mask_uv: vec2<f32>,
    @location(2) color: vec4<f32>,
    @location(3) curr_clip: vec4<f32>,
    @location(4) prev_clip: vec4<f32>,
};

struct MrtOut {
    @location(0) color: vec4<f32>,
    @location(1) velocity: vec2<f32>,
};

fn compute_velocity(curr_clip: vec4<f32>, prev_clip: vec4<f32>) -> vec2<f32> {
    if (curr_clip.w <= 1e-4 || prev_clip.w <= 1e-4) {
        return vec2<f32>(0.0);
    }
    let curr_ndc = curr_clip.xy / curr_clip.w;
    let prev_ndc = prev_clip.xy / prev_clip.w;
    let curr_uv = vec2<f32>(curr_ndc.x * 0.5 + 0.5, 0.5 - curr_ndc.y * 0.5);
    let prev_uv = vec2<f32>(prev_ndc.x * 0.5 + 0.5, 0.5 - prev_ndc.y * 0.5);
    return curr_uv - prev_uv;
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

@vertex
fn vs_main(in: VertexIn) -> VertexOut {
    let curr_world = (u_draw.model * vec4<f32>(in.position, 1.0)).xyz;
    let prev_world = (u_draw.prev_model * vec4<f32>(in.position, 1.0)).xyz;
    var out: VertexOut;
    out.clip_position = u_pass.view_proj * vec4<f32>(curr_world, 1.0);
    out.uv = in.uv;
    out.mask_uv = in.aux.xy;
    out.color = in.color;
    out.curr_clip = u_pass.unjittered_view_proj * vec4<f32>(curr_world, 1.0);
    out.prev_clip = u_pass.prev_view_proj * vec4<f32>(prev_world, 1.0);
    return out;
}

fn eval_mirror_color(in: VertexOut) -> vec4<f32> {
    // Sample both textures before any non-uniform discard (WGSL uniform control flow).
    let mask = textureSample(t_mask, s_mask, in.mask_uv).a;
    let refl = textureSample(t_tex, s_tex, in.uv);
    if (mask < 0.08) {
        discard;
    }
    return vec4<f32>(refl.rgb * srgb_to_linear(in.color.rgb), mask);
}

@fragment
fn fs_main(in: VertexOut) -> @location(0) vec4<f32> {
    return eval_mirror_color(in);
}

@fragment
fn fs_main_mrt(in: VertexOut) -> MrtOut {
    var out: MrtOut;
    out.color = eval_mirror_color(in);
    out.velocity = compute_velocity(in.curr_clip, in.prev_clip);
    return out;
}
