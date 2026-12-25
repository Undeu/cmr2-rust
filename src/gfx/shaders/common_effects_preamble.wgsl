// #include "common_sky.wgsl"

fn apply_aerial_perspective(
    lit: vec3<f32>,
    world_pos: vec3<f32>,
    cam_pos: vec3<f32>,
    dist: f32,
) -> vec3<f32> {
    return apply_aerial_perspective_base(
        lit,
        world_pos,
        cam_pos,
        dist,
        u_pass.fog_params.x,
        u_pass.fog_params.y,
    );
}
