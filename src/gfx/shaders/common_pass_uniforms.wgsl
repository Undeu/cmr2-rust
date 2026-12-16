struct PassUniforms {
    view_proj: mat4x4<f32>,
    light_vp_0: mat4x4<f32>,
    light_vp_1: mat4x4<f32>,
    // xyz = eye, w = is_mirror (1.0 in RT, 0.0 in main)
    camera_pos: vec4<f32>,
    // xyz = unit sun dir (toward sun), w = sun_intensity
    sun_dir: vec4<f32>,
    // rgb = linear sun tint, w = shadow_strength
    sun_color: vec4<f32>,
    // rgb = linear sky ambient, w = lighting_classic (>0.5)
    sky_ambient: vec4<f32>,
    // rgb = linear ground ambient, w = terrain_wetness
    ground_ambient: vec4<f32>,
    // rgb = linear fog color, w = atmosphere_enabled
    fog_color: vec4<f32>,
    // x = fog_start, y = fog_end, z = csm_texel_0, w = csm_texel_1
    fog_params: vec4<f32>,
    billboard_right: vec4<f32>,
    billboard_forward: vec4<f32>,
    sky_zenith: vec4<f32>,
    sky_horizon: vec4<f32>,
    atmo_rayleigh: vec4<f32>,
    atmo_mie: vec4<f32>,
    atmo_sun_disc: vec4<f32>,
    atmo_extra: vec4<f32>,
    // x = shadow_map_size, y = 1.0 / shadow_map_size, z = pass_viewport_w, w = pass_viewport_h
    shadow_params: vec4<f32>,
    // xyz = world headlight origin, w = headlight intensity
    car_headlight_pos: vec4<f32>,
    // xyz = unit headlight forward dir, w = range (m)
    car_headlight_dir: vec4<f32>,
    // xyz = world taillight/brake origin, w = taillight+brake intensity
    car_taillight_pos: vec4<f32>,
};
