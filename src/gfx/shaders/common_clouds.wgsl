fn cloud_hash21(p: vec2<i32>) -> f32 {
    // Exact integer PCG-2D hash: bit-identical across adjacent cells sharing a lattice
    // vertex, immune to FXC algebraic folding / FMA ULP drift.
    var v = bitcast<vec2<u32>>(p) * vec2<u32>(1664525u, 1664525u) + vec2<u32>(1013904223u, 1013904223u);
    v.x += v.y * 1664525u;
    v.y += v.x * 1664525u;
    v = v ^ (v >> vec2<u32>(16u, 16u));
    v.x += v.y * 1664525u;
    v.y += v.x * 1664525u;
    v = v ^ (v >> vec2<u32>(16u, 16u));
    return f32(v.x >> 8u) * (1.0 / 16777216.0);
}

fn cloud_value_noise(p: vec2<f32>) -> f32 {
    let fl = floor(p);
    let f = clamp(p - fl, vec2<f32>(0.0), vec2<f32>(1.0));
    let u = f * f * f * (f * (f * 6.0 - 15.0) + 10.0);
    let i = vec2<i32>(fl);
    let a = cloud_hash21(i + vec2<i32>(0, 0));
    let b = cloud_hash21(i + vec2<i32>(1, 0));
    let c = cloud_hash21(i + vec2<i32>(0, 1));
    let d = cloud_hash21(i + vec2<i32>(1, 1));
    return mix(mix(a, b, u.x), mix(c, d, u.x), u.y);
}

fn cloud_fbm(p_in: vec2<f32>) -> f32 {
    var p = p_in;
    var acc = 0.0;
    var amp = 0.52;
    for (var i = 0; i < 4; i++) {
        acc += amp * cloud_value_noise(p);
        p = vec2<f32>(p.x * 1.62 - p.y * 1.18, p.x * 1.18 + p.y * 1.62) + vec2<f32>(17.3, 9.1);
        amp *= 0.48;
    }
    return acc;
}

// Returns vec2(cloud_density, cloud_alpha) along world direction V.
fn cloud_sample_at(V: vec3<f32>) -> vec2<f32> {
    let cloud_cov = u_pass.atmo_sun_disc.w;
    if (cloud_cov <= 0.01 || V.y <= 0.015) {
        return vec2<f32>(0.0, 0.0);
    }
    let r_e = 6360.0;
    let h_c = 2.8;
    let t_cloud = -r_e * V.y + sqrt(r_e * r_e * V.y * V.y + 2.0 * r_e * h_c + h_c * h_c);
    let drift = vec2<f32>(0.014, 0.006) * u_pass.atmo_extra.x;
    let uv_c = V.xz * (t_cloud * 0.13) + drift;
    let n_base = cloud_fbm(uv_c);
    let n_detail = cloud_fbm(uv_c * 2.35 + vec2<f32>(4.2, -2.7));
    let shape = n_base * 0.72 + n_detail * 0.28;
    let thresh = mix(0.72, 0.28, clamp(cloud_cov, 0.0, 1.0));
    let density = smoothstep(thresh, thresh + 0.26, shape);
    let horizon_fade = smoothstep(0.015, 0.16, V.y);
    let overcast = u_pass.sky_horizon.w;
    let alpha = density * horizon_fade * mix(0.68, 0.94, overcast);
    return vec2<f32>(density, alpha);
}
