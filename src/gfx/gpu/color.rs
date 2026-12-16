use std::sync::OnceLock;

use super::super::types::Color;

pub(crate) fn srgb_to_linear_f32(c: f32) -> f32 {
    super::super::color_space::srgb_to_linear_f32(c)
}

pub(crate) fn srgb_color_to_linear(color: Color) -> wgpu::Color {
    wgpu::Color {
        r: f64::from(srgb_to_linear_f32(color.r)),
        g: f64::from(srgb_to_linear_f32(color.g)),
        b: f64::from(srgb_to_linear_f32(color.b)),
        a: f64::from(color.a),
    }
}

fn srgb_u8_lut() -> &'static [f32; 256] {
    static LUT: OnceLock<[f32; 256]> = OnceLock::new();
    LUT.get_or_init(|| std::array::from_fn(|i| srgb_to_linear_f32(i as f32 / 255.0)))
}

pub(crate) fn linear_to_srgb_u8(x: f32) -> u8 {
    super::super::color_space::linear_to_srgb_u8(x)
}

pub(crate) fn f16_to_f32(bits: u16) -> f32 {
    let sign = u32::from((bits >> 15) & 1) << 31;
    let exp = u32::from((bits >> 10) & 0x1f);
    let mant = u32::from(bits & 0x03ff);
    match exp {
        0 => {
            if mant == 0 {
                f32::from_bits(sign)
            } else {
                let mut m = mant;
                let mut e: u32 = 127 - 14;
                while (m & 0x0400) == 0 {
                    m <<= 1;
                    e -= 1;
                }
                m &= 0x03ff;
                f32::from_bits(sign | (e << 23) | (m << 13))
            }
        }
        31 => {
            if mant == 0 {
                f32::from_bits(sign | (0xff << 23))
            } else {
                f32::NAN
            }
        }
        _ => f32::from_bits(sign | ((exp + (127 - 15)) << 23) | (mant << 13)),
    }
}

pub(crate) fn sanitize_readback_f32(v: f32) -> f32 {
    if !v.is_finite() {
        if v.is_nan() || v.is_sign_negative() {
            0.0
        } else {
            1000.0
        }
    } else {
        v.max(0.0)
    }
}

pub(crate) fn hdr_scrgb_pixel_to_sdr_rgba8(
    rgba_f16: [u16; 4],
    scene_paper_white_scale: f32,
) -> [u8; 4] {
    let inv_scale = 1.0 / scene_paper_white_scale.max(1e-4);
    let c = [
        sanitize_readback_f32(f16_to_f32(rgba_f16[0])) * inv_scale,
        sanitize_readback_f32(f16_to_f32(rgba_f16[1])) * inv_scale,
        sanitize_readback_f32(f16_to_f32(rgba_f16[2])) * inv_scale,
    ];
    let peak = c[0].max(c[1]).max(c[2]);
    let out = if peak > 1.0 {
        let inv = 1.0 / peak;
        let scaled = [c[0] * inv, c[1] * inv, c[2] * inv];
        let g = 1.0 - 1.0 / (0.15 * (peak - 1.0) + 1.0);
        [
            scaled[0] + (1.0 - scaled[0]) * g,
            scaled[1] + (1.0 - scaled[1]) * g,
            scaled[2] + (1.0 - scaled[2]) * g,
        ]
    } else {
        c
    };
    let a = sanitize_readback_f32(f16_to_f32(rgba_f16[3])).clamp(0.0, 1.0);
    [
        linear_to_srgb_u8(out[0]),
        linear_to_srgb_u8(out[1]),
        linear_to_srgb_u8(out[2]),
        (a * 255.0).round().clamp(0.0, 255.0) as u8,
    ]
}

pub(crate) fn compute_normal_matrix(model: glam::Mat4) -> [[f32; 4]; 3] {
    if model == glam::Mat4::IDENTITY {
        return [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
        ];
    }
    let m3 = glam::Mat3::from_mat4(model);
    let det = m3.determinant();
    let nm = if det.is_finite() && det.abs() > 1e-10 {
        m3.inverse().transpose()
    } else {
        glam::Mat3::IDENTITY
    };
    [
        [nm.x_axis.x, nm.x_axis.y, nm.x_axis.z, 0.0],
        [nm.y_axis.x, nm.y_axis.y, nm.y_axis.z, 0.0],
        [nm.z_axis.x, nm.z_axis.y, nm.z_axis.z, 0.0],
    ]
}

pub(super) fn generate_mip_chain_rgba8(
    width: u32,
    height: u32,
    level0: &[u8],
    srgb: bool,
) -> Vec<(u32, u32, Vec<u8>)> {
    let lut = srgb.then(srgb_u8_lut);
    let mut levels = vec![(width, height, level0.to_vec())];
    let mut cur_w = width;
    let mut cur_h = height;
    while cur_w > 1 || cur_h > 1 {
        let next_w = (cur_w / 2).max(1);
        let next_h = (cur_h / 2).max(1);
        let prev = &levels.last().expect("mipmap chain starts with level 0").2;
        let mut next = vec![0u8; (next_w * next_h * 4) as usize];
        for y in 0..next_h {
            let sy0 = (y * 2).min(cur_h - 1);
            let sy1 = (y * 2 + 1).min(cur_h - 1);
            for x in 0..next_w {
                let sx0 = (x * 2).min(cur_w - 1);
                let sx1 = (x * 2 + 1).min(cur_w - 1);
                let coords = [(sx0, sy0), (sx1, sy0), (sx0, sy1), (sx1, sy1)];
                let o = ((y * next_w + x) * 4) as usize;
                if let Some(lut) = lut {
                    let mut sum_rgb = [0.0_f32; 3];
                    let mut sum_a = 0u32;
                    for (sx, sy) in coords {
                        let i = ((sy * cur_w + sx) * 4) as usize;
                        for c in 0..3 {
                            sum_rgb[c] += lut[usize::from(prev[i + c])];
                        }
                        sum_a += u32::from(prev[i + 3]);
                    }
                    for c in 0..3 {
                        next[o + c] = linear_to_srgb_u8(sum_rgb[c] * 0.25);
                    }
                    next[o + 3] = ((sum_a + 2) / 4) as u8;
                } else {
                    let mut sum = [0u32; 4];
                    for (sx, sy) in coords {
                        let i = ((sy * cur_w + sx) * 4) as usize;
                        for c in 0..4 {
                            sum[c] += u32::from(prev[i + c]);
                        }
                    }
                    for c in 0..4 {
                        next[o + c] = ((sum[c] + 2) / 4) as u8;
                    }
                }
            }
        }
        levels.push((next_w, next_h, next));
        cur_w = next_w;
        cur_h = next_h;
    }
    levels
}

pub(super) fn generate_lens_dirt_rgba8(size: u32) -> Vec<u8> {
    let mut rng_state: u64 = 0x9E37_79B9_7F4A_7C15;
    let mut next_f32 = || -> f32 {
        rng_state = rng_state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = rng_state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^= z >> 31;
        ((z >> 40) as f32) / ((1u32 << 24) as f32)
    };

    let n = size as usize;
    let mut r_buf = vec![0.0_f32; n * n];
    let mut g_buf = vec![0.0_f32; n * n];
    let mut b_buf = vec![0.0_f32; n * n];

    // R channel: soft circular bokeh dust spots + micro specks
    let inv_s = 1.0 / (size as f32);
    for idx in 0..310 {
        let cx = next_f32();
        let cy = next_f32();
        let (rad, amp, rim) = if idx < 95 {
            // Soft bokeh dust orbs (4..25 px at 512)
            (0.008 + next_f32().powf(1.8) * 0.042, 0.14 + next_f32() * 0.24, 0.45)
        } else {
            // Fine dust specks (1.5..3.5 px)
            (0.003 + next_f32() * 0.004, 0.22 + next_f32() * 0.35, 0.15)
        };
        let min_x = (((cx - rad * 1.4) * size as f32).floor() as i32).max(0) as usize;
        let max_x = (((cx + rad * 1.4) * size as f32).ceil() as i32).min((n - 1) as i32) as usize;
        let min_y = (((cy - rad * 1.4) * size as f32).floor() as i32).max(0) as usize;
        let max_y = (((cy + rad * 1.4) * size as f32).ceil() as i32).min((n - 1) as i32) as usize;
        for y in min_y..=max_y {
            let py = (y as f32 + 0.5) * inv_s;
            let dy = py - cy;
            for x in min_x..=max_x {
                let px = (x as f32 + 0.5) * inv_s;
                let dx = px - cx;
                let d = (dx * dx + dy * dy).sqrt() / rad;
                if d < 1.35 {
                    let core = (1.0 - (d / 1.15).clamp(0.0, 1.0)).powf(1.6);
                    let ring = (-(d - 0.85).powi(2) / 0.045).exp() * rim;
                    let v = (core * 0.72 + ring) * amp;
                    r_buf[y * n + x] = (r_buf[y * n + x] + v).min(1.0);
                }
            }
        }
    }

    // G channel: smooth 3-octave value noise organic smudge/haze
    let make_grid = |gs: usize, next_f: &mut dyn FnMut() -> f32| -> Vec<f32> {
        (0..(gs * gs)).map(|_| next_f()).collect()
    };
    let sample_grid = |grid: &[f32], gs: usize, u: f32, v: f32| -> f32 {
        let fx = u * (gs as f32);
        let fy = v * (gs as f32);
        let x0 = (fx.floor() as usize) % gs;
        let y0 = (fy.floor() as usize) % gs;
        let x1 = (x0 + 1) % gs;
        let y1 = (y0 + 1) % gs;
        let tx = fx - fx.floor();
        let ty = fy - fy.floor();
        let sx = tx * tx * (3.0 - 2.0 * tx);
        let sy = ty * ty * (3.0 - 2.0 * ty);
        let a = grid[y0 * gs + x0];
        let b = grid[y0 * gs + x1];
        let c = grid[y1 * gs + x0];
        let d = grid[y1 * gs + x1];
        let ab = a + (b - a) * sx;
        let cd = c + (d - c) * sx;
        ab + (cd - ab) * sy
    };
    let g1 = make_grid(6, &mut next_f32);
    let g2 = make_grid(12, &mut next_f32);
    let g3 = make_grid(24, &mut next_f32);
    for y in 0..n {
        let v = (y as f32 + 0.5) * inv_s;
        for x in 0..n {
            let u = (x as f32 + 0.5) * inv_s;
            let n_val = sample_grid(&g1, 6, u, v) * 0.52
                + sample_grid(&g2, 12, u, v) * 0.31
                + sample_grid(&g3, 24, u, v) * 0.17;
            // Gentle contrast curve so smudges stay organic and non-uniform
            let smudge = ((n_val - 0.34) / 0.56).clamp(0.0, 1.0).powf(1.55);
            g_buf[y * n + x] = smudge;

            // B channel: faint concentric windshield wiper-sweep micro-streaks
            let dx = u - 0.50;
            let dy = v - 1.18;
            let rad = (dx * dx + dy * dy).sqrt();
            let ang = dy.atan2(dx);
            let arc_env = ((rad - 0.25) / 0.15).clamp(0.0, 1.0)
                * (1.0 - ((rad - 0.92) / 0.18).clamp(0.0, 1.0));
            let s1 = (rad * 140.0).sin() * 0.5 + 0.5;
            let s2 = (rad * 265.0 + 1.3).sin() * 0.5 + 0.5;
            let ang_mod = (ang * 7.0 + rad * 9.0).sin() * 0.35 + 0.65;
            b_buf[y * n + x] = (s1.powf(3.0) * 0.6 + s2.powf(4.0) * 0.4) * arc_env * ang_mod * 0.72;
        }
    }

    let mut out = vec![0u8; n * n * 4];
    for i in 0..(n * n) {
        out[i * 4] = (r_buf[i].clamp(0.0, 1.0) * 255.0).round() as u8;
        out[i * 4 + 1] = (g_buf[i].clamp(0.0, 1.0) * 255.0).round() as u8;
        out[i * 4 + 2] = (b_buf[i].clamp(0.0, 1.0) * 255.0).round() as u8;
        out[i * 4 + 3] = 255;
    }
    out
}


#[cfg(test)]
mod tests {
    use super::super::super::types::Vec3;
    use super::*;

    #[test]
    fn srgb_linear_roundtrip_and_linear_mipmap_averaging() {
        let lut = srgb_u8_lut();
        for v in 0u8..=255 {
            let lin = lut[usize::from(v)];
            assert!((0.0..=1.0).contains(&lin));
            let back = linear_to_srgb_u8(lin);
            assert_eq!(back, v, "sRGB roundtrip mismatch at {v}");
        }
        // 2x2 checkerboard of black (0) and white (255) -> linear average = 0.5 -> sRGB ~188 (not 128!).
        let level0 = [
            0, 0, 0, 255, 255, 255, 255, 255,
            255, 255, 255, 255, 0, 0, 0, 255,
        ];
        let mips_srgb = generate_mip_chain_rgba8(2, 2, &level0, true);
        assert_eq!(mips_srgb.len(), 2);
        let px = &mips_srgb[1].2;
        assert!(
            (186..=190).contains(&px[0]),
            "expected linear-averaged sRGB ~188, got {}",
            px[0]
        );
        assert_eq!(px[3], 255);
        let mips_lin = generate_mip_chain_rgba8(2, 2, &level0, false);
        assert_eq!(mips_lin[1].2[0], 128);
    }

    #[test]
    fn compute_normal_matrix_handles_non_uniform_and_degenerate_struts() {
        let rot = glam::Quat::from_axis_angle(Vec3::Y, 0.7);
        let model = glam::Mat4::from_scale_rotation_translation(
            Vec3::new(1.0, 1.0, 0.35),
            rot,
            Vec3::new(1.0, 2.0, 3.0),
        );
        let nm = compute_normal_matrix(model);
        let m3 = glam::Mat3::from_cols(
            Vec3::new(nm[0][0], nm[0][1], nm[0][2]),
            Vec3::new(nm[1][0], nm[1][1], nm[1][2]),
            Vec3::new(nm[2][0], nm[2][1], nm[2][2]),
        );
        // Check orthogonality between transformed tangent and normal.
        let local_t = Vec3::new(1.0, 0.0, 1.0).normalize();
        let local_n = Vec3::new(-1.0, 0.0, 1.0).normalize();
        let world_t = model.transform_vector3(local_t);
        let world_n = m3 * local_n;
        assert!(world_n.is_finite());
        assert!(
            world_t.dot(world_n).abs() < 1e-4,
            "tangent dot normal = {}",
            world_t.dot(world_n)
        );

        // Degenerate zero-length strut must fall back cleanly to finite IDENTITY (no NaN).
        let degen = glam::Mat4::from_scale_rotation_translation(
            Vec3::new(1.0, 1.0, 0.0),
            rot,
            Vec3::ZERO,
        );
        let nm_degen = compute_normal_matrix(degen);
        for col in nm_degen {
            assert!(col.iter().all(|v| v.is_finite()));
        }
        assert_eq!(nm_degen[0][0], 1.0);
        assert_eq!(nm_degen[1][1], 1.0);
        assert_eq!(nm_degen[2][2], 1.0);
    }

    fn f32_to_f16_bits(val: f32) -> u16 {
        let bits = val.to_bits();
        let sign = ((bits >> 16) & 0x8000) as u16;
        let exp = ((bits >> 23) & 0xff) as i32;
        let mant = bits & 0x007f_ffff;
        if exp == 255 {
            if mant == 0 {
                return sign | 0x7c00;
            }
            return sign | 0x7e00;
        }
        let new_exp = exp - 127 + 15;
        if new_exp >= 31 {
            return sign | 0x7c00;
        }
        if new_exp <= 0 {
            if new_exp < -10 {
                return sign;
            }
            let m = (mant | 0x0080_0000) >> (14 - new_exp);
            return sign | (m as u16);
        }
        sign | ((new_exp as u16) << 10) | ((mant >> 13) as u16)
    }

    fn cpu_pbr_neutral_tonemap_hdr(color_in: [f32; 3], peak_cap: f32) -> [f32; 3] {
        let mut color = color_in.map(|c| {
            if c >= 0.0 {
                c.min(1000.0)
            } else {
                0.0
            }
        });
        let cap = peak_cap.max(1.0);
        let start_compression = (cap * 0.8).max(0.8);
        let desaturation = 0.15;

        // Subtle human scotopic (Purkinje) desaturation in deep night shadows only (< 0.045 linear).
        let luma = 0.2126 * color[0] + 0.7152 * color[1] + 0.0722 * color[2];
        if luma < 0.045 {
            let rod_luma = 0.08 * color[0] + 0.62 * color[1] + 0.30 * color[2];
            let t = ((luma - 0.002) / (0.045 - 0.002)).clamp(0.0, 1.0);
            let s = t * t * (3.0 - 2.0 * t);
            let scotopic_w = (1.0 - s) * 0.42;
            let rod = [0.78 * rod_luma, 0.88 * rod_luma, 1.04 * rod_luma];
            for ch in 0..3 {
                color[ch] = color[ch] + (rod[ch] - color[ch]) * scotopic_w;
            }
        }

        let peak = color[0].max(color[1]).max(color[2]);
        if peak < start_compression {
            return color;
        }
        let d = cap - start_compression;
        let new_peak = cap - d * d / (peak + d - start_compression);
        let ratio = new_peak / peak;
        color[0] *= ratio;
        color[1] *= ratio;
        color[2] *= ratio;
        let g = 1.0 - 1.0 / (desaturation * (peak - new_peak) + 1.0);
        [
            color[0] + (new_peak - color[0]) * g,
            color[1] + (new_peak - color[1]) * g,
            color[2] + (new_peak - color[2]) * g,
        ]
    }

    #[test]
    fn f16_decoder_handles_normals_subnormals_nan_inf_and_negatives() {
        assert_eq!(f16_to_f32(0x0000), 0.0);
        assert_eq!(f16_to_f32(0x8000).to_bits(), (-0.0_f32).to_bits());
        assert_eq!(f16_to_f32(0x3c00), 1.0);
        assert_eq!(f16_to_f32(0xbc00), -1.0);
        assert_eq!(f16_to_f32(0x3800), 0.5);
        assert_eq!(f16_to_f32(0x4100), 2.5);
        assert_eq!(f16_to_f32(0x7bff), 65504.0);
        // Smallest positive subnormal = 2^-24
        let sub_min = f16_to_f32(0x0001);
        assert!((sub_min - 2.0_f32.powi(-24)).abs() < 1e-12);
        // Largest subnormal = 1023 * 2^-24
        let sub_max = f16_to_f32(0x03ff);
        assert!((sub_max - 1023.0 * 2.0_f32.powi(-24)).abs() < 1e-10);
        assert!(f16_to_f32(0x7e00).is_nan());
        assert_eq!(f16_to_f32(0x7c00), f32::INFINITY);
        assert_eq!(f16_to_f32(0xfc00), f32::NEG_INFINITY);

        // Sanitizer maps NaN and negatives to 0.0, +Inf to finite cap.
        assert_eq!(sanitize_readback_f32(f32::NAN), 0.0);
        assert_eq!(sanitize_readback_f32(-2.5), 0.0);
        assert_eq!(sanitize_readback_f32(f32::NEG_INFINITY), 0.0);
        assert_eq!(sanitize_readback_f32(f32::INFINITY), 1000.0);
    }

    #[test]
    fn hdr_tonemap_curve_is_c1_continuous_and_sdr_identical_at_peak_1() {
        // Black is preserved exactly (true OLED black).
        assert_eq!(cpu_pbr_neutral_tonemap_hdr([0.0, 0.0, 0.0], 2.0), [0.0, 0.0, 0.0]);
        // Negatives, NaN and +Inf are sanitized cleanly.
        let san = cpu_pbr_neutral_tonemap_hdr([-1.0, f32::NAN, f32::INFINITY], 2.0);
        assert!(san.iter().all(|v| v.is_finite() && *v >= 0.0 && *v <= 2.0 + 1e-4));

        // C1 continuity across start_compression for peak_cap in {1.0, 2.0, 5.0}.
        let eps = 1e-4_f32;
        for peak_cap in [1.0_f32, 2.0, 5.0] {
            let start = (peak_cap * 0.8).max(0.8);
            let c0 = start;
            let f_minus = cpu_pbr_neutral_tonemap_hdr([c0 - eps; 3], peak_cap)[0];
            let f_zero = cpu_pbr_neutral_tonemap_hdr([c0; 3], peak_cap)[0];
            let f_plus = cpu_pbr_neutral_tonemap_hdr([c0 + eps; 3], peak_cap)[0];
            assert!((f_zero - start).abs() < 1e-5, "C0 break at cap={peak_cap}");
            let d_left = (f_zero - f_minus) / eps;
            let d_right = (f_plus - f_zero) / eps;
            assert!(
                (d_left - d_right).abs() < 1e-2,
                "C1 break at cap={peak_cap}: d_left={d_left}, d_right={d_right}"
            );
            // Asymptotic bound <= peak_cap.
            let high = cpu_pbr_neutral_tonemap_hdr([500.0, 200.0, 50.0], peak_cap);
            assert!(high.iter().all(|&v| v.is_finite() && v <= peak_cap + 1e-5));
        }

        // Exact SDR identity when peak_cap == 1.0 above scotopic threshold.
        for v in [0.08_f32, 0.25, 0.75, 0.85, 1.5, 4.0] {
            let hdr_at_1 = cpu_pbr_neutral_tonemap_hdr([v, v * 0.6, v * 0.2], 1.0);
            let mut color = [v, v * 0.6, v * 0.2];
            let peak = color[0].max(color[1]).max(color[2]);
            let expected = if peak < 0.8 {
                color
            } else {
                let d = 0.20_f32;
                let new_peak = 1.0 - d * d / (peak + d - 0.8);
                for c in &mut color {
                    *c *= new_peak / peak;
                }
                let g = 1.0 - 1.0 / (0.15 * (peak - new_peak) + 1.0);
                [
                    color[0] + (new_peak - color[0]) * g,
                    color[1] + (new_peak - color[1]) * g,
                    color[2] + (new_peak - color[2]) * g,
                ]
            };
            for ch in 0..3 {
                assert!(
                    (hdr_at_1[ch] - expected[ch]).abs() < 1e-6,
                    "SDR parity mismatch at v={v}, ch={ch}"
                );
            }
        }
    }

    #[test]
    fn night_tonemap_never_makes_saturated_colors_brighter_than_white() {
        let night_amb = [0.009_f32, 0.011, 0.018];
        let mul = |a: [f32; 3], b: [f32; 3]| [a[0] * b[0], a[1] * b[1], a[2] * b[2]];
        let luma = |c: [f32; 3]| 0.2126 * c[0] + 0.7152 * c[1] + 0.0722 * c[2];

        let white_snow = cpu_pbr_neutral_tonemap_hdr(mul([0.85, 0.85, 0.85], night_amb), 1.0);
        let yellow_banner = cpu_pbr_neutral_tonemap_hdr(mul([0.95, 0.85, 0.005], night_amb), 1.0);
        let red_banner = cpu_pbr_neutral_tonemap_hdr(mul([0.90, 0.02, 0.01], night_amb), 1.0);

        let white_luma = luma(white_snow);
        let yellow_luma = luma(yellow_banner);
        let red_luma = luma(red_banner);
        assert!(
            white_luma > yellow_luma && white_luma > red_luma,
            "white snow ({white_luma:.5}) must stay brighter than yellow ({yellow_luma:.5}) and red ({red_luma:.5}) at night"
        );
        let white_peak = white_snow[0].max(white_snow[1]).max(white_snow[2]);
        let yellow_peak = yellow_banner[0].max(yellow_banner[1]).max(yellow_banner[2]);
        let red_peak = red_banner[0].max(red_banner[1]).max(red_banner[2]);
        assert!(
            yellow_peak <= white_peak && red_peak <= white_peak,
            "saturated banners must never outshine white snow at night: white={white_peak:.5}, yellow={yellow_peak:.5}, red={red_peak:.5}"
        );
    }

    #[test]
    fn hdr_readback_shoulder_preserves_black_and_paper_white() {
        let scale = 2.5_f32; // 200 nits / 80 nits
        let px = |r: f32, g: f32, b: f32, a: f32| {
            [
                f32_to_f16_bits(r),
                f32_to_f16_bits(g),
                f32_to_f16_bits(b),
                f32_to_f16_bits(a),
            ]
        };
        // True black -> 0 (no black crush).
        assert_eq!(
            hdr_scrgb_pixel_to_sdr_rgba8(px(0.0, 0.0, 0.0, 1.0), scale),
            [0, 0, 0, 255]
        );
        // Paper white HUD (1.0 * scale) -> 255 (no greying).
        assert_eq!(
            hdr_scrgb_pixel_to_sdr_rgba8(px(scale, scale, scale, 1.0), scale),
            [255, 255, 255, 255]
        );
        // Midtone linear 0.214 * scale -> sRGB ~128 preserved accurately.
        let mid = hdr_scrgb_pixel_to_sdr_rgba8(px(0.214 * scale, 0.214 * scale, 0.214 * scale, 1.0), scale);
        assert!((126..=130).contains(&mid[0]), "midtone sRGB = {}", mid[0]);
        // Bright HDR orange flame [2.0, 0.8, 0.1] * scale -> compressed smoothly, preserves R > G > B.
        let flame = hdr_scrgb_pixel_to_sdr_rgba8(px(2.0 * scale, 0.8 * scale, 0.1 * scale, 1.0), scale);
        assert_eq!(flame[0], 255);
        assert!(flame[1] > flame[2] && flame[1] < 255, "flame = {flame:?}");
        // NaN / negative / +Inf safety.
        let bad = hdr_scrgb_pixel_to_sdr_rgba8([0x7e00, 0xbc00, 0x7c00, 0x3c00], scale);
        assert_eq!(bad[3], 255);
        assert!(bad[2] == 255 && bad[0] <= bad[2] && bad[1] <= bad[2]);
    }
}
