struct ScenePostUniforms {
    curr_to_prev: mat4x4<f32>,
    // x = z_near, y = z_far, z = aspect, w = time_sec
    cam_params: vec4<f32>,
    // x = dof_strength, y = focus_dist_m, z = dof_aperture, w = car_mask_near_m
    dof_params: vec4<f32>,
    // x = motion_blur_strength, y = has_prev_vp (0 or 1), z = droplets_strength, w = rain_intensity
    motion_drop: vec4<f32>,
    // x = exhaust_uv.x, y = exhaust_uv.y, z = exhaust_ndc_depth, w = heat_haze_strength
    exhaust_params: vec4<f32>,
};

struct LensSplash {
    uv_age: vec4<f32>,
    color_radius: vec4<f32>,
};

struct LensSplashBuffer {
    cursor: u32,
    pad0: u32,
    pad1: u32,
    pad2: u32,
    splashes: array<LensSplash, 16>,
};

@group(0) @binding(0)
var t_hdr: texture_2d<f32>;
@group(0) @binding(1)
var t_depth: texture_2d<f32>;
@group(0) @binding(2)
var s_lin: sampler;
@group(0) @binding(3)
var<uniform> u: ScenePostUniforms;
@group(0) @binding(4)
var<storage, read> u_splashes: LensSplashBuffer;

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

fn sanitize(c: vec3<f32>) -> vec3<f32> {
    return select(vec3<f32>(0.0), min(c, vec3<f32>(1000.0)), c >= vec3<f32>(0.0));
}

fn linear_depth(d: f32, zn: f32, zf: f32) -> f32 {
    return (zn * zf) / max(zf - d * (zf - zn), 1e-4);
}

fn load_depth(uv: vec2<f32>, dims: vec2<i32>) -> f32 {
    let px = clamp(
        vec2<i32>(clamp(uv, vec2<f32>(0.0), vec2<f32>(0.9999)) * vec2<f32>(dims)),
        vec2<i32>(0, 0),
        dims - vec2<i32>(1, 1),
    );
    return textureLoad(t_depth, px, 0).r;
}

fn hash21(p_in: vec2<f32>) -> f32 {
    var p = fract(p_in * vec2<f32>(123.34, 456.21));
    p += vec2<f32>(dot(p, p + vec2<f32>(45.32, 45.32)));
    return fract(p.x * p.y);
}

// Procedural sliding raindrop layer: returns xy = dome normal offset, z = specular highlight mask.
fn raindrop_layer(uv_aspect: vec2<f32>, grid: vec2<f32>, time: f32, density: f32, sliding: bool) -> vec3<f32> {
    var p = uv_aspect * grid;
    let col_id = floor(p.x);
    let col_rnd = hash21(vec2<f32>(col_id, 13.7));
    if (sliding) {
        // Staggered downward slide speed per column
        p.y -= time * (0.38 + col_rnd * 0.42) + col_rnd * 17.0;
    }
    let cell = floor(p);
    let local = fract(p) - vec2<f32>(0.5, 0.5);
    let n = hash21(cell);
    if (n > density) {
        return vec3<f32>(0.0);
    }

    let n2 = hash21(cell + vec2<f32>(31.4, 17.2));
    var drop_x = (n2 - 0.5) * 0.52;
    var drop_y = (hash21(cell + vec2<f32>(7.1, 53.9)) - 0.5) * 0.48;
    if (sliding) {
        // Subtle organic horizontal wiggle as the drop runs down the lens
        let t_cell = time * (0.8 + n2 * 0.6) + n * 6.28318;
        drop_x += sin(t_cell + sin(t_cell * 2.1) * 0.5) * 0.14;
        drop_y = sin(t_cell * 0.5) * 0.22;
    }

    let delta = local - vec2<f32>(drop_x, drop_y);
    let r = select(0.18 + n2 * 0.14, 0.22 + n2 * 0.16, sliding);
    let dist = length(delta / vec2<f32>(1.0, select(1.0, 1.25, sliding)));
    let mask = smoothstep(r, r * 0.35, dist);

    // Subtle trail above sliding droplet
    var trail_mask = 0.0;
    var trail_n = vec2<f32>(0.0);
    if (sliding && local.y < drop_y) {
        let dy = drop_y - local.y;
        let dx = abs(local.x - drop_x);
        let trail_r = r * 0.38 * (1.0 - clamp(dy * 1.4, 0.0, 1.0));
        let bead = sin(local.y * 28.0 + n * 10.0) * 0.5 + 0.5;
        trail_mask = smoothstep(trail_r, trail_r * 0.25, dx) * (1.0 - smoothstep(0.0, 0.55, dy)) * (0.45 + 0.55 * bead);
        trail_n = vec2<f32>((local.x - drop_x) / max(trail_r, 0.01), 0.0) * trail_mask * 0.35;
    }

    let dome_n = (delta / max(r, 0.01)) * mask + trail_n;
    // Crisp specular rim on upper-left edge of droplet dome
    let spec = pow(max(dot(normalize(vec3<f32>(delta, max(r - dist, 0.01))), normalize(vec3<f32>(-0.45, -0.55, 0.70))), 0.0), 10.0) * mask;
    return vec3<f32>(dome_n, spec + trail_mask * 0.08);
}

fn compute_coc(z_lin: f32, focus_dist: f32, aperture: f32, dof_strength: f32) -> f32 {
    let range = max(focus_dist * (1.8 / max(aperture, 0.05)), 0.5);
    let rel = abs(z_lin - focus_dist) / range;
    return smoothstep(0.18, 1.0, rel) * clamp(dof_strength, 0.0, 6.0);
}

@fragment
fn fs_main(in: VertexOut) -> @location(0) vec4<f32> {
    let uv = in.uv;
    let dims = vec2<i32>(textureDimensions(t_depth));
    let z_near = max(u.cam_params.x, 0.01);
    let z_far = max(u.cam_params.y, z_near + 1.0);
    let aspect = max(u.cam_params.z, 0.5);
    let time = u.cam_params.w;

    let dof_strength = u.dof_params.x;
    let focus_dist = max(u.dof_params.y, 0.5);
    let dof_aperture = max(u.dof_params.z, 0.05);
    let car_mask_near = u.dof_params.w;

    let motion_blur = u.motion_drop.x;
    let flags_val = u.motion_drop.y;
    let allow_splashes = flags_val >= 1.5;
    let has_prev_vp = select(flags_val, flags_val - 2.0, allow_splashes);
    let droplets_strength = u.motion_drop.z;
    let rain_intensity = u.motion_drop.w;

    let ex_uv = u.exhaust_params.xy;
    let ex_depth = u.exhaust_params.z;
    let heat_haze = u.exhaust_params.w;

    let need_full_depth = dof_strength > 0.001 || (motion_blur > 0.001 && has_prev_vp > 0.5);
    var center_d = 1.0;
    var center_z = z_far;
    if (need_full_depth) {
        center_d = load_depth(uv, dims);
        center_z = linear_depth(center_d, z_near, z_far);
    }

    var sample_uv = uv;
    var drop_spec = 0.0;

    // 1. Localized Exhaust Heat Haze (screen-space thermal shimmer rising behind tailpipe)
    if (heat_haze > 0.001 && ex_depth > 0.0 && ex_depth < 0.999) {
        let ex_z = linear_depth(ex_depth, z_near, z_far);
        let scale = clamp(4.2 / max(ex_z, 1.4), 0.35, 2.2);
        // Plume sits right at the tailpipe and rises slightly upward (-Y in UV)
        let plume_center = ex_uv + vec2<f32>(0.0, -0.042 * scale);
        let rel = (uv - plume_center) * vec2<f32>(aspect, 1.0) / (vec2<f32>(0.055, 0.085) * scale);
        let r2 = dot(rel, rel);
        if (r2 < 1.0) {
            let ex_center_d = select(load_depth(uv, dims), center_d, need_full_depth);
            if (ex_center_d >= ex_depth - 0.015) {
                let env = pow(1.0 - r2, 1.7);
                let w1 = sin(uv.y * 140.0 + time * 19.0 + uv.x * 45.0);
                let w2 = cos(uv.x * 185.0 - time * 15.0 + uv.y * 70.0);
                let warp = vec2<f32>(w1 * 0.7 + w2 * 0.3, w2 * 0.6 - w1 * 0.4) * (0.0028 * env * heat_haze * min(scale, 1.35));
                sample_uv = clamp(sample_uv + warp, vec2<f32>(0.001), vec2<f32>(0.999));
            }
        }
    }

    // 2. Procedural Lens Water Droplets (rain + puddle splashes; 0 in Cockpit/Studio by default)
    if (droplets_strength > 0.001 && rain_intensity > 0.01) {
        let uv_a = vec2<f32>(uv.x * aspect, uv.y);
        let d_slide = raindrop_layer(uv_a, vec2<f32>(6.5, 5.2), time, clamp(rain_intensity * 0.62, 0.0, 0.75), true);
        let d_micro = raindrop_layer(uv_a + vec2<f32>(1.37, 2.19), vec2<f32>(15.0, 12.0), time * 0.25, clamp(rain_intensity * 0.52, 0.0, 0.68), false);
        let drop_n = d_slide.xy * 1.0 + d_micro.xy * 0.48;
        let refract_s = 0.022 * droplets_strength * smoothstep(0.01, 0.25, rain_intensity);
        sample_uv = clamp(sample_uv - vec2<f32>(drop_n.x / aspect, drop_n.y) * refract_s, vec2<f32>(0.001), vec2<f32>(0.999));
        drop_spec = (d_slide.z * 0.28 + d_micro.z * 0.14) * droplets_strength * rain_intensity;
    }

    // 2b. Physical Camera Impact Splashes from GPU particle sim (exterior cameras only).
    var mud_tint = vec3<f32>(0.0);
    var mud_alpha = 0.0;
    if (allow_splashes) {
        for (var i = 0u; i < 16u; i = i + 1u) {
            let sp = u_splashes.splashes[i];
            let max_life = sp.uv_age.w;
            if (max_life <= 0.0 || sp.uv_age.z >= max_life) {
                continue;
            }
            let age_norm = clamp(sp.uv_age.z / max_life, 0.0, 1.0);
            let fade = 1.0 - smoothstep(0.35, 1.0, age_norm);
            let sp_rad = max(sp.color_radius.w, 0.01);
            let rel = (uv - sp.uv_age.xy) * vec2<f32>(aspect, 1.0);
            let dist = length(rel);
            if (dist > sp_rad * 1.55) {
                continue;
            }
            let sp_col = sp.color_radius.rgb;
            let luma = dot(sp_col, vec3<f32>(0.2126, 0.7152, 0.0722));
            if (luma > 0.42) {
                // Water splash droplet: dome refraction + specular sheen.
                let mask = smoothstep(sp_rad, sp_rad * 0.35, dist) * fade;
                if (mask > 0.005) {
                    let dome = (rel / sp_rad) * mask;
                    sample_uv = clamp(sample_uv - vec2<f32>(dome.x / aspect, dome.y) * 0.028, vec2<f32>(0.001), vec2<f32>(0.999));
                    let rim = pow(max(dot(normalize(vec3<f32>(rel, max(sp_rad - dist, 0.005))), normalize(vec3<f32>(-0.45, -0.55, 0.70))), 0.0), 10.0) * mask;
                    drop_spec += rim * 0.42;
                }
            } else {
                // Mud splatter: irregular dark semi-opaque blob that dries & fades out.
                let ang = atan2(rel.y, rel.x);
                let wobble = 0.80 + 0.25 * sin(ang * 5.0 + f32(i) * 2.1) + 0.14 * cos(ang * 9.0 - f32(i) * 1.3);
                let blob_r = sp_rad * wobble;
                let mask = smoothstep(blob_r, blob_r * 0.32, dist) * fade * 0.72;
                if (mask > mud_alpha) {
                    mud_alpha = mask;
                    mud_tint = sp_col;
                }
            }
        }
    }

    var col = sanitize(textureSampleLevel(t_hdr, s_lin, sample_uv, 0.0).rgb);

    // 3. Circular Bokeh Depth of Field (active in ReplayTv / Studio by default)
    if (dof_strength > 0.001) {
        let center_coc = compute_coc(center_z, focus_dist, dof_aperture, dof_strength);
        if (center_coc > 0.015) {
            let max_r = 0.0155 * center_coc;
            var acc = col;
            var w_acc = 1.0;
            for (var i = 1; i <= 16; i = i + 1) {
                let fi = f32(i);
                let rad = sqrt(fi / 16.0) * max_r;
                let ang = fi * 2.39996323;
                let off = vec2<f32>(cos(ang) / aspect, sin(ang)) * rad;
                let suv = clamp(sample_uv + off, vec2<f32>(0.001), vec2<f32>(0.999));
                let sd = load_depth(suv, dims);
                let sz = linear_depth(sd, z_near, z_far);
                let scoc = compute_coc(sz, focus_dist, dof_aperture, dof_strength);
                // Foreground anti-bleed: prevent crisp in-focus car edges from leaking into blurry background
                var w = 1.0;
                if (sz < center_z - 0.35 && scoc < center_coc * 0.5) {
                    w = 0.12;
                }
                let sc = sanitize(textureSampleLevel(t_hdr, s_lin, suv, 0.0).rgb);
                acc += sc * w;
                w_acc += w;
            }
            col = acc / max(w_acc, 1e-4);
        }
    }

    // 4. Depth-Reprojected Camera Motion Blur
    if (motion_blur > 0.001 && has_prev_vp > 0.5) {
        let clip_curr = vec4<f32>(uv.x * 2.0 - 1.0, 1.0 - uv.y * 2.0, center_d, 1.0);
        let clip_prev = u.curr_to_prev * clip_curr;
        if (clip_prev.w > 1e-4) {
            let prev_ndc = clip_prev.xy / clip_prev.w;
            let prev_uv = vec2<f32>(prev_ndc.x * 0.5 + 0.5, 0.5 - prev_ndc.y * 0.5);
            var vel = (uv - prev_uv) * (motion_blur * 0.45);
            // Protect car chassis & cockpit interior in Chase/Cockpit driving cameras
            if (car_mask_near > 0.1) {
                vel *= smoothstep(car_mask_near, car_mask_near + 6.0, center_z);
            }
            let vlen = length(vel);
            let max_vlen = min(0.026 * max(motion_blur, 1.0), 0.12);
            if (vlen > max_vlen) {
                vel *= max_vlen / vlen;
            }
            if (vlen > 0.0008) {
                var mb_acc = col;
                var mb_w = 1.0;
                for (var s = 1; s <= 6; s = s + 1) {
                    let t = (f32(s) - 3.5) * (2.0 / 6.0);
                    let muv = clamp(sample_uv + vel * t, vec2<f32>(0.001), vec2<f32>(0.999));
                    let md = load_depth(muv, dims);
                    let mz = linear_depth(md, z_near, z_far);
                    let car_protect = select(
                        1.0,
                        smoothstep(car_mask_near * 0.85, car_mask_near + 2.0, mz),
                        car_mask_near > 0.1 && center_z > car_mask_near,
                    );
                    let depth_tol = max(min(center_z, mz) * 0.25, 0.75);
                    let dz = abs(mz - center_z);
                    let depth_w = 1.0 - smoothstep(depth_tol, depth_tol * 2.5, dz);
                    let w = max(depth_w * car_protect, 0.0);
                    mb_acc += sanitize(textureSampleLevel(t_hdr, s_lin, muv, 0.0).rgb) * w;
                    mb_w += w;
                }
                col = mb_acc / max(mb_w, 1e-4);
            }
        }
    }

    // Add subtle sky-tinted specular sheen on lens water droplets
    if (drop_spec > 0.001) {
        col += vec3<f32>(0.88, 0.93, 1.0) * drop_spec;
    }
    // Composite mud impact splatters on exterior camera lens
    if (mud_alpha > 0.005) {
        col = mix(col, mud_tint, mud_alpha);
    }

    return vec4<f32>(max(col, vec3<f32>(0.0)), 1.0);
}
