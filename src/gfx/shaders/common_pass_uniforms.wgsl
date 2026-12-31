struct PassUniforms {
    view_proj: mat4x4<f32>,
    prev_view_proj: mat4x4<f32>,
    light_vp_0: mat4x4<f32>,
    light_vp_1: mat4x4<f32>,
    // xyz = eye, w = is_mirror (1.0 in RT, 0.0 in main)
    camera_pos: vec4<f32>,
    // xyz = unit sun dir (toward sun), w = sun_intensity
    sun_dir: vec4<f32>,
    // rgb = linear sun tint, w = shadow_strength
    sun_color: vec4<f32>,
    // rgb = linear sky ambient, w = unused padding
    sky_ambient: vec4<f32>,
    // rgb = linear ground ambient, w = terrain_wetness
    ground_ambient: vec4<f32>,
    // rgb = linear fog color, w = atmosphere_enabled
    fog_color: vec4<f32>,
    // x = fog_start, y = fog_end, z = csm_texel_0, w = csm_texel_1
    fog_params: vec4<f32>,
    // xyz = camera-facing billboard right, w = jitter_uv.x
    billboard_right: vec4<f32>,
    // xyz = camera-facing billboard forward, w = jitter_uv.y
    billboard_forward: vec4<f32>,
    sky_zenith: vec4<f32>,
    sky_horizon: vec4<f32>,
    atmo_rayleigh: vec4<f32>,
    atmo_mie: vec4<f32>,
    atmo_sun_disc: vec4<f32>,
    atmo_extra: vec4<f32>,
    // x = shadow_map_size, y = 1.0 / shadow_map_size, z = pass_viewport_w, w = pass_viewport_h
    shadow_params: vec4<f32>,
    // xyz = world left headlight origin, w = left headlight intensity
    car_headlight_l_pos: vec4<f32>,
    // xyz = unit left headlight forward dir, w = range (m)
    car_headlight_l_dir: vec4<f32>,
    // xyz = world right headlight origin, w = right headlight intensity
    car_headlight_r_pos: vec4<f32>,
    // xyz = unit right headlight forward dir, w = high beam factor (0..1)
    car_headlight_r_dir: vec4<f32>,
    // xyz = unit car right vector (-local X), w = headlight shadow map active (layer 2)
    car_light_right: vec4<f32>,
    // xyz = unit car up vector (local Y), w = reserved scatter factor
    car_light_up: vec4<f32>,
    // xyz = world left taillight/brake origin, w = left taillight+brake intensity
    car_taillight_l_pos: vec4<f32>,
    // xyz = world right taillight/brake origin, w = right taillight+brake intensity
    car_taillight_r_pos: vec4<f32>,
    // xyz = world reverse light origin, w = reverse light intensity
    car_reverse_pos: vec4<f32>,
    // Projective view-projection matrix for headlight shadow map fallback (layer 2)
    headlight_shadow_vp: mat4x4<f32>,
    // xyz = world ground-bounce VPL position, w = bounce radius (m)
    car_bounce_pos: vec4<f32>,
    // rgb = linear bounce radiance, w = bounce strength (0..1)
    car_bounce_color: vec4<f32>,
    // xyz = exhaust flame dynamic light pos, w = radius (m)
    car_flame_light_pos: vec4<f32>,
    // rgb = linear flame radiance, w = intensity
    car_flame_light_color: vec4<f32>,
    // xyz = metallic sparks dynamic light pos, w = radius (m)
    car_spark_light_pos: vec4<f32>,
    // rgb = linear sparks radiance, w = intensity
    car_spark_light_color: vec4<f32>,
};
