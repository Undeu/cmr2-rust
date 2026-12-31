// #include "common_pass_uniforms.wgsl"

@group(0) @binding(0)
var<uniform> u_pass: PassUniforms;
@group(0) @binding(1)
var t_shadow: texture_depth_2d_array;
@group(0) @binding(2)
var s_shadow: sampler_comparison;
@group(0) @binding(3)
var t_sky_lut: texture_2d<f32>;
@group(0) @binding(4)
var s_sky_lut: sampler;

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
    @location(1) tint: vec4<f32>,
    @location(2) aux: vec4<f32>,
    @location(3) world_pos: vec3<f32>,
    @location(4) world_normal: vec3<f32>,
    @location(5) distance_to_camera: f32,
};

// #include "common_effects_preamble.wgsl"
// #include "common_shadows.wgsl"
// #include "common_effects_lights.wgsl"

fn hash21(p: vec2<f32>) -> f32 {
    var p3 = fract(vec3<f32>(p.x, p.y, p.x) * 0.1031);
    p3 += dot(p3, p3.yzx + 33.33);
    return fract((p3.x + p3.y) * p3.z);
}

fn value_noise(p: vec2<f32>) -> f32 {
    let i = floor(p);
    let f = fract(p);
    let u = f * f * (3.0 - 2.0 * f);
    let a = hash21(i);
    let b = hash21(i + vec2<f32>(1.0, 0.0));
    let c = hash21(i + vec2<f32>(0.0, 1.0));
    let d = hash21(i + vec2<f32>(1.0, 1.0));
    return mix(mix(a, b, u.x), mix(c, d, u.x), u.y);
}

fn fbm2(p: vec2<f32>) -> f32 {
    var sum = 0.0;
    sum += 0.62 * value_noise(p);
    sum += 0.38 * value_noise(p * 2.07 + vec2<f32>(13.7, 7.3));
    return sum;
}

fn eval_dynamic_car_lights(world_pos: vec3<f32>, normal: vec3<f32>) -> vec3<f32> {
    return eval_fx_car_lights(
        world_pos,
        normal,
        vec3<f32>(0.0, 1.0, 0.0),
        0.0,
        false,
        0.25,
        0.035,
        6.5,
        8.0,
        0.45,
        0.9,
        0.55,
        1.15,
    );
}

@vertex
fn vs_main(in: VertexIn) -> VertexOut {
    let clip = u_pass.view_proj * vec4<f32>(in.position, 1.0);
    var out: VertexOut;
    out.clip_position = clip;
    out.uv = in.uv;
    out.tint = in.color;
    out.aux = in.aux;
    out.world_pos = in.position;
    out.world_normal = in.normal;
    out.distance_to_camera = clip.w;
    return out;
}

struct MrtOut {
    @location(0) color: vec4<f32>,
    @location(1) velocity: vec2<f32>,
};

fn eval_skidmark_color(in: VertexOut) -> vec4<f32> {
    let base_alpha = in.tint.a;
    if (base_alpha <= 0.004) {
        discard;
    }

    let x = in.uv.x * 2.0 - 1.0;
    let ax = abs(x);
    let v = in.uv.y;
    let wp = in.world_pos.xz;

    let style = i32(round(in.aux.x));
    let smear = clamp(in.aux.y, 0.0, 1.0);
    let gloss_in = clamp(in.aux.z, 0.0, 1.0);
    let lat_bias = clamp(in.aux.w, -1.0, 1.0);

    var N = vec3<f32>(0.0, 1.0, 0.0);
    if (dot(in.world_normal, in.world_normal) > 1e-4) {
        N = normalize(in.world_normal);
    }

    let dx_dp = dpdx(in.world_pos);
    let dy_dp = dpdy(in.world_pos);
    let du_x = dpdx(in.uv.x);
    let du_y = dpdy(in.uv.x);
    var across = dx_dp * du_x + dy_dp * du_y;
    let across_len = length(across);
    if (across_len > 1e-5) {
        across = across / across_len;
    } else {
        across = vec3<f32>(1.0, 0.0, 0.0);
    }
    across = normalize(across - N * dot(across, N) + vec3<f32>(1e-5, 0.0, 0.0));

    let n_low = fbm2(wp * 6.5);
    let n_med = value_noise(wp * 18.0 + vec2<f32>(5.2, 1.3));
    let n_fine = value_noise(wp * 38.0 + vec2<f32>(-9.1, 4.7));
    let edge_noise = (n_low - 0.5) * 0.38 + (n_med - 0.5) * 0.20;

    var mask = 0.0;
    var shade_mod = 1.0;
    var rut_tilt = 0.0;
    var spec_strength = gloss_in * 0.12;
    var spec_power = 24.0;

    if (style == 0) {
        // Asphalt: feathered rubber ribs + tarmac micro-grain breakup.
        let tarmac_grain = value_noise(wp * 28.0);
        let border = smoothstep(1.0, 0.72, ax + (tarmac_grain - 0.5) * 0.09);
        let shoulder = 1.0 + 0.32 * clamp(x * lat_bias, 0.0, 1.0) * smoothstep(0.25, 0.78, ax);
        let grooves = 0.5 + 0.5 * cos(x * 13.5);
        let ribs = mix(0.32, 1.0, smoothstep(0.18, 0.78, grooves));
        let sipe = mix(0.88, 1.0, smoothstep(0.2, 0.8, 0.5 + 0.5 * sin(v * 24.0 + x * 4.0)));
        let tread = mix(ribs * sipe, 0.90, smear * 0.85);
        let grain_mask = mix(0.80, 1.06, tarmac_grain);
        let long_var = mix(0.84, 1.0, fbm2(vec2<f32>(x * 2.5, v * 0.9)));
        mask = border * tread * grain_mask * long_var * clamp(shoulder, 0.8, 1.25);
        shade_mod = mix(1.08, 0.84, smoothstep(0.4, 1.0, smear) * 0.65);
        spec_strength = gloss_in * 0.32;
        spec_power = 44.0;
    } else if (style == 1) {
        // Gravel: ultra-soft, noise-dissolved edges, melted into underlying stones.
        let edge_mask = smoothstep(0.96, 0.20, ax + edge_noise);
        let pebbles = mix(0.42, 1.0, n_med * 0.55 + n_fine * 0.45);
        let rake = mix(0.72, 1.0, value_noise(vec2<f32>(x * 5.5, v * 0.7 + n_low * 0.6)));
        let center_trough = 1.0 - 0.16 * smoothstep(0.0, 0.4, ax);
        mask = edge_mask * pebbles * rake * center_trough;
        shade_mod = mix(0.88, 1.12, n_med);
        rut_tilt = -x * 0.14 * edge_mask;
        spec_strength = gloss_in * 0.08;
        spec_power = 16.0;
    } else if (style == 2) {
        // Soil: soft organic edges, slightly denser trough than gravel.
        let edge_mask = smoothstep(0.96, 0.24, ax + edge_noise * 0.85);
        let clods = mix(0.50, 1.0, n_med * 0.6 + n_fine * 0.4);
        let lug = mix(0.80, 1.0, 0.5 + 0.5 * cos(v * 15.0 - ax * 3.5));
        let tread = mix(lug, 0.94, smear * 0.75);
        mask = edge_mask * clods * tread;
        shade_mod = mix(0.84, 1.10, n_low);
        rut_tilt = -x * 0.20 * edge_mask;
        spec_strength = gloss_in * 0.14;
        spec_power = 20.0;
    } else if (style == 3) {
        // Mud: soft squished edges, rally chevron lugs smearing into glossy ruts with raised shoulders.
        let edge_mask = smoothstep(0.98, 0.24, ax + edge_noise * 0.68);
        let shoulder = 1.0 + 0.22 * smoothstep(0.55, 0.85, ax) * (1.0 - smoothstep(0.88, 0.99, ax));
        let chev = 0.5 + 0.5 * cos(v * 18.0 - ax * 4.5);
        let lug = mix(0.45, 1.0, smoothstep(0.25, 0.80, chev));
        let tread = mix(lug, 0.95, smear * 0.78);
        let center_wet = 1.0 - smoothstep(0.0, 0.75, ax);
        mask = clamp(edge_mask * tread * mix(0.75, 1.0, n_med) * shoulder, 0.0, 1.0);
        shade_mod = mix(1.08, 0.70, center_wet * 0.72);
        rut_tilt = -x * 0.36 * edge_mask;
        spec_strength = max(gloss_in, 0.45) * mix(0.25, 0.78, center_wet);
        spec_power = 54.0;
    } else if (style == 4) {
        // Snow: powdery feathered edges, winter tread & deeper 3D recessed trough normal with soft berms.
        let edge_mask = smoothstep(0.96, 0.24, ax + edge_noise * 0.72);
        let berm = 1.0 + 0.16 * smoothstep(0.60, 0.86, ax) * (1.0 - smoothstep(0.90, 0.99, ax));
        let chev = 0.5 + 0.5 * cos(v * 20.0 - ax * 5.2);
        let winter_tread = mix(0.58, 1.0, smoothstep(0.2, 0.8, chev));
        let tread = mix(winter_tread, 0.92, smear * 0.72);
        let powder = mix(0.68, 1.0, n_fine);
        mask = clamp(edge_mask * tread * powder * berm, 0.0, 1.0);
        shade_mod = mix(1.06, 0.80, (1.0 - ax * ax) * 0.76);
        rut_tilt = -x * 0.42 * edge_mask;
        spec_strength = gloss_in * 0.26;
        spec_power = 36.0;
    } else if (style == 5) {
        // Grass: irregular streaky/fibrous edges, grass-blade longitudinal breakup.
        let edge_mask = smoothstep(0.95, 0.22, ax + edge_noise);
        let blades = mix(0.42, 1.0, value_noise(vec2<f32>(x * 9.0 + n_low * 1.2, v * 1.6)));
        let breakup = mix(0.62, 1.0, n_med);
        mask = edge_mask * blades * breakup;
        shade_mod = mix(0.82, 1.12, n_fine);
        rut_tilt = -x * 0.14 * edge_mask;
        spec_strength = gloss_in * 0.08;
        spec_power = 18.0;
    } else {
        // Ice: fine parallel stud/scratch score lines + soft frosty core.
        let edge_mask = smoothstep(0.94, 0.32, ax + edge_noise * 0.45);
        let scratch = pow(0.5 + 0.5 * cos(x * 36.0 + n_low * 2.0), 4.0);
        let frosty = mix(0.18, 0.52, n_fine) * smoothstep(0.85, 0.1, ax);
        mask = edge_mask * max(scratch * 0.95, frosty);
        shade_mod = mix(0.95, 1.16, scratch);
        spec_strength = max(gloss_in, 0.55) * 0.65;
        spec_power = 72.0;
    }

    let alpha = clamp(base_alpha * mask, 0.0, 0.95);
    if (alpha < 0.005) {
        discard;
    }

    let N_eff = normalize(N + across * rut_tilt);
    let albedo = srgb_to_linear(in.tint.rgb) * shade_mod;
    let L = u_pass.sun_dir.xyz;
    let V = normalize(u_pass.camera_pos.xyz - in.world_pos);

    let shadow = select(
        1.0,
        sample_shadow_fast(in.world_pos, N, 0.06),
        in.distance_to_camera < 185.0,
    );
    let ndotl_wrap = clamp((dot(N_eff, L) + 0.25) / 1.25, 0.0, 1.0);
    let ambient = mix(u_pass.ground_ambient.rgb, u_pass.sky_ambient.rgb, 0.5 + 0.5 * N_eff.y);
    let car_lights = eval_dynamic_car_lights(in.world_pos, N_eff);
    var spec = vec3<f32>(0.0);
    if (spec_strength > 0.002) {
        let H = normalize(L + V);
        let ndh = max(dot(N_eff, H), 0.0);
        let sun_spec = pow(ndh, spec_power) * spec_strength * shadow;
        let refl_dir = reflect(-V, N_eff);
        let env_sky = sample_sky_lut(normalize(vec3<f32>(refl_dir.x, max(refl_dir.y, 0.02), refl_dir.z)));
        let ndv = max(dot(N_eff, V), 0.0);
        let fresnel = 0.04 + 0.96 * pow(1.0 - ndv, 5.0);
        spec = u_pass.sun_color.rgb * (u_pass.sun_dir.w * sun_spec)
            + env_sky * (fresnel * spec_strength * 0.55);
    }
    let lit = albedo * (ambient + u_pass.sun_color.rgb * (u_pass.sun_dir.w * ndotl_wrap * shadow) + car_lights) + spec;

    let color = apply_aerial_perspective(
        lit,
        in.world_pos,
        u_pass.camera_pos.xyz,
        in.distance_to_camera,
    );
    return vec4<f32>(color * alpha, alpha);
}

@fragment
fn fs_main(in: VertexOut) -> @location(0) vec4<f32> {
    return eval_skidmark_color(in);
}

@fragment
fn fs_main_mrt(in: VertexOut) -> MrtOut {
    var out: MrtOut;
    out.color = eval_skidmark_color(in);
    out.velocity = vec2<f32>(0.0);
    return out;
}
