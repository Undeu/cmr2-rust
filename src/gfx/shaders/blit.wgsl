@group(0) @binding(0)
var t_src: texture_2d<f32>;
@group(0) @binding(1)
var s_src: sampler;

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
    var uvs = array<vec2<f32>, 3>(
        vec2<f32>(0.0, 1.0),
        vec2<f32>(2.0, 1.0),
        vec2<f32>(0.0, -1.0),
    );
    var out: VertexOut;
    out.clip_position = vec4<f32>(positions[index], 0.0, 1.0);
    out.uv = uvs[index];
    return out;
}

@fragment
fn fs_main(in: VertexOut) -> @location(0) vec4<f32> {
    return textureSample(t_src, s_src, in.uv);
}

@fragment
fn fs_main_hdr(in: VertexOut) -> @location(0) vec4<f32> {
    let c = textureSample(t_src, s_src, in.uv);
    let safe = select(vec3<f32>(0.0), min(c.rgb, vec3<f32>(1000.0)), c.rgb >= vec3<f32>(0.0));
    return vec4<f32>(safe, 1.0);
}
