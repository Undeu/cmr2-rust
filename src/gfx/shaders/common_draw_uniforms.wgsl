const ALPHA_FLAG_CUTOUT: u32 = 1u;
const ALPHA_FLAG_GLASS_BLEND: u32 = 2u;
const ALPHA_FLAG_ADDITIVE: u32 = 4u;
const ALPHA_FLAG_BROKEN_GLASS: u32 = 8u;

struct DrawUniforms {
    model: mat4x4<f32>,
    prev_model: mat4x4<f32>,
    normal_mat_0: vec4<f32>,
    normal_mat_1: vec4<f32>,
    normal_mat_2: vec4<f32>,
    // x = emissive_boost, y = terrain_wetness, z = spec_strength, w = draw_flags
    params: vec4<f32>,
    // x = alpha_flags (ALPHA_FLAG_*), y/z/w = reserved
    flags: vec4<u32>,
};
