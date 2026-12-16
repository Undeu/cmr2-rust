struct DepthResolveUniforms {
    // x = sample_count
    params: vec4<u32>,
};

@group(0) @binding(0)
var t_depth_msaa: texture_depth_multisampled_2d;
@group(0) @binding(1)
var<uniform> u: DepthResolveUniforms;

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

@fragment
fn fs_main(in: VertexOut) -> @location(0) vec4<f32> {
    let coord = vec2<i32>(in.clip_position.xy);
    let count = clamp(u.params.x, 1u, 8u);
    var min_d = 1.0;
    for (var s = 0u; s < count; s = s + 1u) {
        let d = textureLoad(t_depth_msaa, coord, i32(s));
        min_d = min(min_d, d);
    }
    return vec4<f32>(min_d, 0.0, 0.0, 1.0);
}
