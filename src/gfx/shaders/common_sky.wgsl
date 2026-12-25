fn safe_normalize(v: vec3<f32>) -> vec3<f32> {
    let len_sq = dot(v, v);
    let len = sqrt(max(len_sq, 1e-12));
    return select(vec3<f32>(0.0, 1.0, 0.0), v / len, len_sq > 1e-12);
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

fn sample_sky_lut(dir: vec3<f32>) -> vec3<f32> {
    let az = atan2(dir.x, dir.z);
    let u = fract(az / 6.28318530718);
    let elev = asin(clamp(dir.y, -1.0, 1.0));
    let s_elev = select(-1.0, 1.0, elev >= 0.0);
    let v_raw = 0.5 - 0.5 * s_elev * sqrt(abs(elev) / 1.57079632679);
    let v = clamp(v_raw, 0.5 / 96.0, 1.0 - 0.5 / 96.0);
    return textureSampleLevel(t_sky_lut, s_sky_lut, vec2<f32>(u, v), 0.0).rgb;
}

fn hg_phase(cos_theta: f32, g: f32) -> f32 {
    let ct = clamp(cos_theta, -1.0, 1.0);
    let g2 = g * g;
    let d = max(1.0 + g2 - 2.0 * g * ct, 1e-4);
    return (1.0 - g2) / (12.5663706 * d * sqrt(d));
}

fn height_fog_path(dist: f32, y0: f32, dy: f32, falloff: f32) -> f32 {
    let x = falloff * dy;
    let factor = select(
        (1.0 - exp(-x)) / x,
        1.0 - 0.5 * x + (x * x) * 0.16666667,
        abs(x) < 1e-3,
    );
    return dist * exp(-clamp(falloff * y0, 0.0, 12.0)) * max(factor, 0.0);
}

fn apply_aerial_perspective_base(
    lit: vec3<f32>,
    world_pos: vec3<f32>,
    cam_pos: vec3<f32>,
    dist: f32,
    fog_start: f32,
    fog_end: f32,
) -> vec3<f32> {
    if (u_pass.fog_color.w < 0.5) {
        var fog = 0.0;
        if (fog_end > fog_start) {
            fog = smoothstep(fog_start, fog_end, dist);
        }
        return mix(lit, u_pass.fog_color.rgb, fog);
    }
    let delta = world_pos - cam_pos;
    let true_dist = max(length(delta), 1e-3);
    let V = delta / true_dist;
    let sky_dir = safe_normalize(vec3<f32>(V.x, max(V.y, 0.012), V.z));
    let inscatter_sky = sample_sky_lut(sky_dir);

    let tau_r = u_pass.atmo_rayleigh.rgb * true_dist;
    let y0 = max(cam_pos.y - u_pass.atmo_rayleigh.w, 0.0);
    let dy = world_pos.y - cam_pos.y;
    let h_path_low = height_fog_path(true_dist, y0, dy, u_pass.atmo_mie.y);
    let h_path_high = height_fog_path(true_dist, y0, dy, u_pass.atmo_extra.w);
    let tau_m = u_pass.atmo_mie.x * h_path_low + u_pass.atmo_extra.z * h_path_high;

    var extra_tau = 0.0;
    if (fog_end > fog_start) {
        let fade_start = max(fog_end * 0.68, fog_start);
        let f = smoothstep(fade_start, fog_end, true_dist);
        extra_tau = 4.5 * f * f;
    }

    let T = exp(-(tau_r + vec3<f32>(tau_m + extra_tau)));
    let cos_sun = clamp(dot(V, u_pass.sun_dir.xyz), -1.0, 1.0);
    let mie_p = min(hg_phase(cos_sun, u_pass.atmo_mie.z), 12.0);
    let t_avg = (T.r + T.g + T.b) * 0.33333334;
    let mie_weight = (1.0 - exp(-tau_m)) * t_avg * u_pass.atmo_mie.w * u_pass.sky_zenith.w;
    let inscatter = inscatter_sky * (vec3<f32>(1.0) - T)
        + u_pass.sun_color.rgb * (u_pass.sun_dir.w * mie_p * mie_weight);
    return lit * T + inscatter;
}
