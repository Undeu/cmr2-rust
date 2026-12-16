struct SkyLutUniforms {
    // xyz = sun_dir_true, w = solar_scale (0.0 if inactive)
    sun_dir_scale: vec4<f32>,
    // xyz = moon_dir_true, w = lunar_scale (0.0 if inactive)
    moon_dir_scale: vec4<f32>,
    // xyz = rayleigh_s, w = r_cam
    rayleigh_r_cam: vec4<f32>,
    // xyz = mie_s, w = mie_g
    mie_s_g: vec4<f32>,
    // xyz = mie_e, w = overcast
    mie_e_overcast: vec4<f32>,
    // xyz = ozone_a, w = day_factor
    ozone_day_factor: vec4<f32>,
    airglow_horizon: vec4<f32>,
    airglow_zenith: vec4<f32>,
    overcast_horizon: vec4<f32>,
    overcast_zenith: vec4<f32>,
    ground_nadir: vec4<f32>,
    lunar_tint: vec4<f32>,
};

@group(0) @binding(0)
var t_trans_lut: texture_2d<f32>;
@group(0) @binding(1)
var t_ms_lut: texture_2d<f32>;
@group(0) @binding(2)
var s_lut: sampler;
@group(0) @binding(3)
var<uniform> u: SkyLutUniforms;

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
    let pos = positions[index];
    var out: VertexOut;
    out.clip_position = vec4<f32>(pos, 0.0, 1.0);
    out.uv = vec2<f32>(pos.x * 0.5 + 0.5, 0.5 - pos.y * 0.5);
    return out;
}

const PI: f32 = 3.14159265359;
const FRAC_PI_2: f32 = 1.57079632679;
const TAU: f32 = 6.28318530718;
const R_EARTH: f32 = 6360.0;
const R_ATMO: f32 = 6460.0;
const H_RAYLEIGH_KM: f32 = 8.0;
const H_MIE_KM: f32 = 1.2;

fn ray_sphere_exit(r: f32, mu: f32, sphere_r: f32) -> f32 {
    let disc = max(r * r * (mu * mu - 1.0) + sphere_r * sphere_r, 0.0);
    return max(-r * mu + sqrt(disc), 0.0);
}

fn ray_hits_ground(r: f32, mu: f32) -> bool {
    if (mu >= 0.0) {
        return false;
    }
    let disc = r * r * (mu * mu - 1.0) + R_EARTH * R_EARTH;
    if (disc < 0.0) {
        return false;
    }
    return (-r * mu - sqrt(disc)) >= 0.0;
}

fn rayleigh_phase(cos_theta: f32) -> f32 {
    return (3.0 / (16.0 * PI)) * (1.0 + cos_theta * cos_theta);
}

fn mie_phase_hg(cos_theta: f32, g: f32) -> f32 {
    let g2 = g * g;
    let denom = max(1.0 + g2 - 2.0 * g * cos_theta, 1e-4);
    return (1.0 - g2) / (4.0 * PI * denom * sqrt(denom));
}

fn sample_transmittance(r_in: f32, mu_in: f32) -> vec3<f32> {
    let r = clamp(r_in, R_EARTH, R_ATMO);
    let mu = clamp(mu_in, -1.0, 1.0);
    let h_horizon = sqrt(R_ATMO * R_ATMO - R_EARTH * R_EARTH);
    let rho = sqrt(max(r * r - R_EARTH * R_EARTH, 0.0));
    let d = ray_sphere_exit(r, mu, R_ATMO);
    let d_min = R_ATMO - r;
    let d_max = rho + h_horizon;
    let uu = clamp((d - d_min) / max(d_max - d_min, 1e-5), 0.0, 1.0);
    let vv = clamp(rho / h_horizon, 0.0, 1.0);
    return textureSampleLevel(t_trans_lut, s_lut, vec2<f32>(uu, vv), 0.0).rgb;
}

fn sample_multiscatter(r: f32, sun_mu: f32) -> vec3<f32> {
    let alt_km = clamp(r - R_EARTH, 0.0, R_ATMO - R_EARTH);
    let uu = clamp((sun_mu + 0.35) / 1.35, 0.0, 1.0);
    let vv = clamp(sqrt(alt_km / (R_ATMO - R_EARTH)), 0.0, 1.0);
    return textureSampleLevel(t_ms_lut, s_lut, vec2<f32>(uu, vv), 0.0).rgb;
}

fn integrate_scattering_for_body(r_cam: f32, eval_dir: vec3<f32>, body_dir: vec3<f32>) -> vec3<f32> {
    let t_max = min(ray_sphere_exit(r_cam, eval_dir.y, R_ATMO), 180.0);
    let cos_theta = clamp(dot(eval_dir, body_dir), -1.0, 1.0);
    let ph_r = rayleigh_phase(cos_theta);
    let ph_m = mie_phase_hg(cos_theta, u.mie_s_g.w);

    var throughput = vec3<f32>(1.0);
    var lum = vec3<f32>(0.0);
    var prev_t = 0.0;

    for (var s = 1; s <= 20; s = s + 1) {
        let frac = f32(s) * 0.05;
        let cur_t = t_max * frac * frac;
        let ds = cur_t - prev_t;
        let mid_t = 0.5 * (prev_t + cur_t);
        prev_t = cur_t;

        let pos = vec3<f32>(0.0, r_cam, 0.0) + eval_dir * mid_t;
        let r_s = max(length(pos), R_EARTH);
        let h = max(r_s - R_EARTH, 0.0);
        let rho_r = exp(-h / H_RAYLEIGH_KM);
        let rho_m = exp(-h / H_MIE_KM);
        let rho_o = max(1.0 - abs(h - 25.0) / 15.0, 0.0);

        let sigma_r = u.rayleigh_r_cam.xyz * rho_r;
        let sigma_m = u.mie_s_g.xyz * rho_m;
        let sigma_t = sigma_r + u.mie_e_overcast.xyz * rho_m + u.ozone_day_factor.xyz * rho_o;

        let up = pos / r_s;
        let mu_body = dot(up, body_dir);
        let body_shadow = select(1.0, 0.0, ray_hits_ground(r_s, mu_body));
        let t_body = sample_transmittance(r_s, mu_body) * body_shadow;
        let psi_ms = sample_multiscatter(r_s, mu_body);

        let scatter = (sigma_r * ph_r + sigma_m * ph_m) * t_body + (sigma_r + sigma_m) * psi_ms;
        let step_t = exp(-sigma_t * ds);
        let inv_t = vec3<f32>(1.0) / max(sigma_t, vec3<f32>(1e-6));
        let sint = (vec3<f32>(1.0) - step_t) * inv_t;

        lum += throughput * scatter * sint;
        throughput *= step_t;
    }

    return max(lum, vec3<f32>(0.0));
}

@fragment
fn fs_main(in: VertexOut) -> @location(0) vec4<f32> {
    let az = in.uv.x * TAU;
    let d = 0.5 - in.uv.y;
    let sign_d = select(-1.0, 1.0, d >= 0.0);
    let elev = sign_d * (2.0 * d) * (2.0 * d) * FRAC_PI_2;
    let sin_e = sin(elev);

    let eval_elev = max(sin_e, 0.002);
    let eval_cos = sqrt(max(1.0 - eval_elev * eval_elev, 0.0));
    let eval_dir = vec3<f32>(eval_cos * sin(az), eval_elev, eval_cos * cos(az));

    let r_cam = u.rayleigh_r_cam.w;
    let sun_dir = u.sun_dir_scale.xyz;
    let solar_scale = u.sun_dir_scale.w;
    let moon_dir = u.moon_dir_scale.xyz;
    let lunar_scale = u.moon_dir_scale.w;
    let overcast = u.mie_e_overcast.w;
    let day_factor = u.ozone_day_factor.w;

    var clear_sky = mix(u.airglow_horizon.xyz, u.airglow_zenith.xyz, pow(eval_elev, 0.55));
    if (solar_scale > 0.0) {
        clear_sky += integrate_scattering_for_body(r_cam, eval_dir, sun_dir) * solar_scale;
    }
    if (lunar_scale > 0.0) {
        clear_sky += integrate_scattering_for_body(r_cam, eval_dir, moon_dir) * u.lunar_tint.xyz * lunar_scale;
    }
    clear_sky = max(clear_sky, vec3<f32>(0.0));

    let cos_sun = clamp(dot(eval_dir, sun_dir), -1.0, 1.0);
    let ov_grad = mix(u.overcast_horizon.xyz, u.overcast_zenith.xyz, pow(eval_elev, 0.55));
    let ov_sun_hint = (1.0 - overcast) * 0.25 * pow(max(cos_sun, 0.0), 3.0) * day_factor;
    let ov_sky = ov_grad * (1.0 + ov_sun_hint);
    var color = mix(clear_sky, ov_sky, overcast);

    if (elev < 0.0) {
        let t = clamp((-elev) / 0.35, 0.0, 1.0);
        color = mix(color, u.ground_nadir.xyz, t);
    }

    return vec4<f32>(max(color, vec3<f32>(0.0)), 1.0);
}
