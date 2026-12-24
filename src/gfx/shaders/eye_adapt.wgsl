struct EyeAdaptUniforms {
    // x = dt_sec, y = adapt_strength (0..1), z = ev_range (stops), w = is_cockpit (0 or 1)
    params0: vec4<f32>,
    // x = reset_flag (0 or 1), y = key_luma, z = speed_up, w = speed_down
    params1: vec4<f32>,
    // x = night_factor (0..1), y/z/w = reserved
    params2: vec4<f32>,
};

@group(0) @binding(0)
var t_hdr: texture_2d<f32>;
@group(0) @binding(1)
var t_prev: texture_2d<f32>;
@group(0) @binding(2)
var s_lin: sampler;
@group(0) @binding(3)
var<uniform> u: EyeAdaptUniforms;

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

fn sanitize(c: vec3<f32>) -> vec3<f32> {
    return select(vec3<f32>(0.0), min(c, vec3<f32>(64.0)), c >= vec3<f32>(0.0));
}

@fragment
fn fs_main(in: VertexOut) -> @location(0) vec4<f32> {
    let dt = clamp(u.params0.x, 0.001, 0.25);
    let adapt_strength = clamp(u.params0.y, 0.0, 4.0);
    let ev_range = clamp(u.params0.z, 0.0, 4.0);
    let is_cockpit = u.params0.w;

    let reset_flag = u.params1.x;
    let key_luma = max(u.params1.y, 0.05);
    let speed_up = max(u.params1.z, 0.2);
    let speed_down = max(u.params1.w, 0.2);

    // Center weighting: road/horizon in Exterior, upper windshield window in Cockpit so dark
    // dashboard never overexposes the road ahead.
    let center = select(vec2<f32>(0.50, 0.50), vec2<f32>(0.50, 0.42), is_cockpit >= 0.5);
    let sigma = select(vec2<f32>(0.34, 0.30), vec2<f32>(0.28, 0.19), is_cockpit >= 0.5);

    var log_sum = 0.0;
    var w_sum = 0.0;
    for (var iy = 0; iy < 7; iy = iy + 1) {
        let v = (f32(iy) + 0.5) / 7.0;
        for (var ix = 0; ix < 9; ix = ix + 1) {
            let u_coord = (f32(ix) + 0.5) / 9.0;
            let d = (vec2<f32>(u_coord, v) - center) / sigma;
            let w = exp(-0.5 * dot(d, d));
            let c = sanitize(textureSampleLevel(t_hdr, s_lin, vec2<f32>(u_coord, v), 0.0).rgb);
            let l = dot(c, vec3<f32>(0.2126, 0.7152, 0.0722));
            let clamped_l = clamp(l, 0.004, 12.0);
            log_sum += log(clamped_l) * w;
            w_sum += w;
        }
    }
    let avg_luma = exp(log_sum / max(w_sum, 1e-4));

    // Preserve authentic 24h night darkness: smoothly disable upward lift in deep night
    // and lower target key so headlights hitting road/banks don't pump the night sky.
    let night_factor = clamp(u.params2.x, 0.0, 1.0);
    let eff_key = mix(key_luma, 0.11, night_factor);
    let night_fade = smoothstep(0.015, 0.065, avg_luma);
    let ratio = eff_key / max(avg_luma, 0.008);
    let raw_target = pow(ratio, adapt_strength * 0.55 * night_fade);
    let min_mult = exp2(-ev_range);
    let max_mult = exp2(ev_range);
    let eff_max_mult = mix(max_mult, min(max_mult, 1.12), night_factor);
    let target_ev = clamp(raw_target, min_mult, eff_max_mult);

    let prev_raw = textureLoad(t_prev, vec2<i32>(0, 0), 0).r;
    let prev_valid = (prev_raw >= 0.05 && prev_raw <= 20.0);
    let prev = select(1.0, prev_raw, prev_valid);

    var adapted = target_ev;
    if (reset_flag < 0.5 && prev_valid) {
        // Getting brighter (target_ev < prev -> eye squints) adapts faster than getting darker.
        let speed = select(speed_down, speed_up, target_ev < prev);
        let alpha = 1.0 - exp(-dt * speed);
        adapted = prev + (target_ev - prev) * alpha;
    }

    return vec4<f32>(clamp(adapted, 0.0625, 16.0), 0.0, 0.0, 1.0);
}
