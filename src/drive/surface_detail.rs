use std::{collections::HashMap, sync::OnceLock};

use glam::*;

use super::{Tires, terrain::SurfaceKind, tire::SurfaceModulation};

const DETAIL_MAX_DIM: usize = 128;
const MICRO_DELTA_RANGE: f32 = 0.25;
const MICRO_ROUGH_RANGE: f32 = 0.25;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(super) enum SurfaceDetailTag {
    #[default]
    Neutral,
    CompactedTrack,
    LooseGravel,
    Pebbles,
    GreenEdge,
    RoadPaint,
    RubberLine,
    WetRubberLine,
    DustyTarmac,
    RoughAggregate,
    GlazedTrack,
    DeepSnow,
    GrainySnow,
}

impl SurfaceDetailTag {
    pub const fn label(self) -> &'static str {
        match self {
            Self::Neutral => "Neutre",
            Self::CompactedTrack => "Tassé",
            Self::LooseGravel => "Meuble",
            Self::Pebbles => "Gravillons",
            Self::GreenEdge => "Bord herbe",
            Self::RoadPaint => "Peinture",
            Self::RubberLine => "Trace gomme",
            Self::WetRubberLine => "Trace humide",
            Self::DustyTarmac => "Poussière",
            Self::RoughAggregate => "Grain rugueux",
            Self::GlazedTrack => "Glacé",
            Self::DeepSnow => "Neige fraîche",
            Self::GrainySnow => "Neige grain",
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub(super) struct SurfaceDetail {
    pub macro_grip_scale: f32,
    pub micro_grip_scale: f32,
    pub grip_scale: f32,
    pub rolling_resistance_scale: f32,
    pub plowing_scale: f32,
    pub stud_scale: f32,
    pub lateral_micro_bias: f32,
    pub tag: SurfaceDetailTag,
    pub matched: bool,
}

impl SurfaceDetail {
    pub const NEUTRAL: Self = Self {
        macro_grip_scale: 1.0,
        micro_grip_scale: 1.0,
        grip_scale: 1.0,
        rolling_resistance_scale: 1.0,
        plowing_scale: 1.0,
        stud_scale: 1.0,
        lateral_micro_bias: 0.0,
        tag: SurfaceDetailTag::Neutral,
        matched: false,
    };

    pub fn modulation(self) -> SurfaceModulation {
        if !texture_grip_enabled() || !self.matched {
            return SurfaceModulation::NEUTRAL;
        }
        SurfaceModulation {
            grip_scale: self.grip_scale,
            rolling_resistance_scale: self.rolling_resistance_scale,
            plowing_scale: self.plowing_scale,
            stud_scale: self.stud_scale,
        }
    }
}

impl Default for SurfaceDetail {
    fn default() -> Self {
        Self::NEUTRAL
    }
}

fn texture_grip_enabled() -> bool {
    static ENABLED: OnceLock<bool> = OnceLock::new();
    *ENABLED.get_or_init(|| match std::env::var("CMR2_TEXTURE_GRIP") {
        Ok(val) => !matches!(val.trim(), "0" | "false" | "FALSE" | "off" | "OFF"),
        Err(_) => true,
    })
}

#[derive(Clone, Copy, Default)]
struct DetailTexel {
    macro_luma: u8,
    macro_green: u8,
    paint: u8,
    micro_delta: i8,
    micro_rough: u8,
}

#[derive(Clone, Copy, Default)]
pub(super) struct MacroSample {
    pub luma: f32,
    pub green: f32,
    pub paint: f32,
}

#[derive(Clone, Copy, Default)]
pub(super) struct MicroSample {
    pub delta: f32,
    pub rough: f32,
}

#[derive(Clone)]
pub(super) struct TextureDetailMap {
    width: usize,
    height: usize,
    full: Vec<DetailTexel>,
    mip_w: usize,
    mip_h: usize,
    mip: Vec<DetailTexel>,
}

impl TextureDetailMap {
    pub fn from_rgba(width: usize, height: usize, pixels: &[u8]) -> Option<Self> {
        if width == 0 || height == 0 || pixels.len() < width * height * 4 {
            return None;
        }

        // Compute fallback opaque average in sRGB space.
        let mut fallback_sum = [0.0_f64; 3];
        let mut fallback_weight = 0.0_f64;
        for px in pixels.chunks_exact(4).take(width * height) {
            let a = f64::from(px[3]);
            if a <= 0.0 {
                continue;
            }
            fallback_weight += a;
            for i in 0..3 {
                fallback_sum[i] += f64::from(px[i]) * a / 255.0;
            }
        }
        if fallback_weight <= 0.0 {
            return None;
        }
        let fallback = [
            (fallback_sum[0] / fallback_weight) as f32,
            (fallback_sum[1] / fallback_weight) as f32,
            (fallback_sum[2] / fallback_weight) as f32,
        ];

        // Cap at 128x128 (native resolution of CMR2 road textures).
        let gw = width.min(DETAIL_MAX_DIM).max(1);
        let gh = height.min(DETAIL_MAX_DIM).max(1);
        let count = gw * gh;

        let mut luma = vec![0.0_f32; count];
        let mut sat = vec![0.0_f32; count];
        let mut green = vec![0.0_f32; count];

        for gy in 0..gh {
            let y0 = gy * height / gh;
            let y1 = ((gy + 1) * height / gh).max(y0 + 1).min(height);
            for gx in 0..gw {
                let x0 = gx * width / gw;
                let x1 = ((gx + 1) * width / gw).max(x0 + 1).min(width);
                let mut sum = [0.0_f64; 3];
                let mut weight = 0.0_f64;
                for y in y0..y1 {
                    let row = y * width;
                    for x in x0..x1 {
                        let base = (row + x) * 4;
                        let a = f64::from(pixels[base + 3]);
                        if a <= 0.0 {
                            continue;
                        }
                        weight += a;
                        for i in 0..3 {
                            sum[i] += f64::from(pixels[base + i]) * a / 255.0;
                        }
                    }
                }
                let rgb = if weight > 0.0 {
                    [
                        (sum[0] / weight) as f32,
                        (sum[1] / weight) as f32,
                        (sum[2] / weight) as f32,
                    ]
                } else {
                    fallback
                };
                let idx = gy * gw + gx;
                let r = rgb[0];
                let g = rgb[1];
                let b = rgb[2];
                let max_c = r.max(g).max(b);
                let min_c = r.min(g).min(b);
                luma[idx] = 0.299 * r + 0.587 * g + 0.114 * b;
                sat[idx] = (max_c - min_c) / max_c.max(1e-4);
                green[idx] = ((g - r.max(b)) / (max_c + 0.12)).clamp(0.0, 1.0);
            }
        }

        // Local 3x3 means for paint detection and roughness.
        let mut micro_rough = vec![0.0_f32; count];
        let mut micro_delta = vec![0.0_f32; count];

        for y in 0..gh {
            for x in 0..gw {
                let mut sum_l3 = 0.0_f32;
                for dy in -1_isize..=1 {
                    let yy = (y as isize + dy).rem_euclid(gh as isize) as usize;
                    let row = yy * gw;
                    for dx in -1_isize..=1 {
                        let xx = (x as isize + dx).rem_euclid(gw as isize) as usize;
                        sum_l3 += luma[row + xx];
                    }
                }
                let idx = y * gw + x;
                let mean_l3 = sum_l3 / 9.0;

                let mut var3 = 0.0_f32;
                for dy in -1_isize..=1 {
                    let yy = (y as isize + dy).rem_euclid(gh as isize) as usize;
                    let row = yy * gw;
                    for dx in -1_isize..=1 {
                        let xx = (x as isize + dx).rem_euclid(gw as isize) as usize;
                        let d = luma[row + xx] - mean_l3;
                        var3 += d * d;
                    }
                }
                micro_rough[idx] = (var3 / 9.0).sqrt();

                let mut sum_l5 = 0.0_f32;
                for dy in -2_isize..=2 {
                    let yy = (y as isize + dy).rem_euclid(gh as isize) as usize;
                    let row = yy * gw;
                    for dx in -2_isize..=2 {
                        let xx = (x as isize + dx).rem_euclid(gw as isize) as usize;
                        sum_l5 += luma[row + xx];
                    }
                }
                micro_delta[idx] = luma[idx] - sum_l5 / 25.0;
            }
        }

        // Macro 2-pass separable wrapping box blur (~55-70 cm on 128x128).
        let radius = (gw.max(gh) / 14).clamp(2, 9);
        let macro_luma = separable_wrap_blur_2pass(&luma, gw, gh, radius);
        let macro_green = separable_wrap_blur_2pass(&green, gw, gh, radius);

        // Road-paint detector: bright, low-saturation pixels standing clearly above the local
        // macro tarmac background (works cleanly on thin 2-3 px dashed stripes without being
        // washed out by neighborhood averaging or edge roughness).
        let paint_raw: Vec<f32> = (0..count)
            .map(|i| {
                let contrast = luma[i] - macro_luma[i];
                smoothstep(0.55, 0.72, luma[i])
                    * (1.0 - smoothstep(0.09, 0.22, sat[i]))
                    * smoothstep(0.09, 0.18, contrast)
            })
            .collect();
        // Slight 3x3 smoothing/dilation preserves crisp painted stripes across bilinear taps.
        let mut paint = vec![0.0_f32; count];
        for y in 0..gh {
            for x in 0..gw {
                let mut best = 0.0_f32;
                for dy in -1_isize..=1 {
                    let yy = (y as isize + dy).rem_euclid(gh as isize) as usize;
                    let row = yy * gw;
                    for dx in -1_isize..=1 {
                        let xx = (x as isize + dx).rem_euclid(gw as isize) as usize;
                        let w = if dx == 0 && dy == 0 { 1.0 } else { 0.85 };
                        best = best.max(paint_raw[row + xx] * w);
                    }
                }
                paint[y * gw + x] = best;
            }
        }

        let full: Vec<DetailTexel> = (0..count)
            .map(|i| DetailTexel {
                macro_luma: quantize_u8(macro_luma[i]),
                macro_green: quantize_u8(macro_green[i]),
                paint: quantize_u8(paint[i]),
                micro_delta: quantize_i8(micro_delta[i] / MICRO_DELTA_RANGE),
                micro_rough: quantize_u8(micro_rough[i] / MICRO_ROUGH_RANGE),
            })
            .collect();

        // 2x2 box-downsampled half-res mip for smooth high-speed anti-aliasing.
        let mip_w = (gw / 2).max(1);
        let mip_h = (gh / 2).max(1);
        let mut mip = Vec::with_capacity(mip_w * mip_h);
        for my in 0..mip_h {
            let y0 = my * gh / mip_h;
            let y1 = ((my + 1) * gh / mip_h).max(y0 + 1).min(gh);
            for mx in 0..mip_w {
                let x0 = mx * gw / mip_w;
                let x1 = ((mx + 1) * gw / mip_w).max(x0 + 1).min(gw);
                let mut sum_ml = 0.0_f32;
                let mut sum_mg = 0.0_f32;
                let mut sum_p = 0.0_f32;
                let mut sum_md = 0.0_f32;
                let mut sum_mr = 0.0_f32;
                let mut n = 0.0_f32;
                for y in y0..y1 {
                    let row = y * gw;
                    for x in x0..x1 {
                        let t = full[row + x];
                        sum_ml += f32::from(t.macro_luma);
                        sum_mg += f32::from(t.macro_green);
                        sum_p += f32::from(t.paint);
                        sum_md += f32::from(t.micro_delta);
                        sum_mr += f32::from(t.micro_rough);
                        n += 1.0;
                    }
                }
                mip.push(DetailTexel {
                    macro_luma: (sum_ml / n).round().clamp(0.0, 255.0) as u8,
                    macro_green: (sum_mg / n).round().clamp(0.0, 255.0) as u8,
                    paint: (sum_p / n).round().clamp(0.0, 255.0) as u8,
                    micro_delta: (sum_md / n).round().clamp(-127.0, 127.0) as i8,
                    micro_rough: (sum_mr / n).round().clamp(0.0, 255.0) as u8,
                });
            }
        }

        Some(Self {
            width: gw,
            height: gh,
            full,
            mip_w,
            mip_h,
            mip,
        })
    }

    pub fn dims(&self) -> Vec2 {
        vec2(self.width as f32, self.height as f32)
    }

    pub fn sample_macro(&self, uv: Vec2) -> MacroSample {
        let (c00, c10, c01, c11, tx, ty) = sample_bilinear_quad(&self.full, self.width, self.height, uv);
        let bilerp_u8 = |f: fn(DetailTexel) -> u8| -> f32 {
            let top = f32::from(f(c00)) + (f32::from(f(c10)) - f32::from(f(c00))) * tx;
            let bot = f32::from(f(c01)) + (f32::from(f(c11)) - f32::from(f(c01))) * tx;
            (top + (bot - top) * ty) / 255.0
        };
        MacroSample {
            luma: bilerp_u8(|t| t.macro_luma),
            green: bilerp_u8(|t| t.macro_green),
            paint: bilerp_u8(|t| t.paint),
        }
    }

    pub fn sample_micro(&self, uv: Vec2, mip_blend: f32) -> MicroSample {
        let full = sample_micro_buf(&self.full, self.width, self.height, uv);
        let b = mip_blend.clamp(0.0, 1.0);
        if b <= 1e-4 {
            return full;
        }
        let mip = sample_micro_buf(&self.mip, self.mip_w, self.mip_h, uv);
        MicroSample {
            delta: full.delta + (mip.delta - full.delta) * b,
            rough: full.rough + (mip.rough - full.rough) * b,
        }
    }
}

fn sample_bilinear_quad(
    buf: &[DetailTexel],
    w: usize,
    h: usize,
    uv: Vec2,
) -> (DetailTexel, DetailTexel, DetailTexel, DetailTexel, f32, f32) {
    if w == 1 && h == 1 {
        let t = buf[0];
        return (t, t, t, t, 0.0, 0.0);
    }
    let u = uv.x.rem_euclid(1.0);
    let v = uv.y.rem_euclid(1.0);
    let fx = u * w as f32 - 0.5;
    let fy = v * h as f32 - 0.5;
    let x0 = fx.floor() as isize;
    let y0 = fy.floor() as isize;
    let tx = fx - x0 as f32;
    let ty = fy - y0 as f32;
    let ix0 = x0.rem_euclid(w as isize) as usize;
    let ix1 = (x0 + 1).rem_euclid(w as isize) as usize;
    let iy0 = y0.rem_euclid(h as isize) as usize;
    let iy1 = (y0 + 1).rem_euclid(h as isize) as usize;
    (
        buf[iy0 * w + ix0],
        buf[iy0 * w + ix1],
        buf[iy1 * w + ix0],
        buf[iy1 * w + ix1],
        tx,
        ty,
    )
}

fn sample_micro_buf(buf: &[DetailTexel], w: usize, h: usize, uv: Vec2) -> MicroSample {
    let (c00, c10, c01, c11, tx, ty) = sample_bilinear_quad(buf, w, h, uv);
    let d00 = f32::from(c00.micro_delta) / 127.0 * MICRO_DELTA_RANGE;
    let d10 = f32::from(c10.micro_delta) / 127.0 * MICRO_DELTA_RANGE;
    let d01 = f32::from(c01.micro_delta) / 127.0 * MICRO_DELTA_RANGE;
    let d11 = f32::from(c11.micro_delta) / 127.0 * MICRO_DELTA_RANGE;
    let d_top = d00 + (d10 - d00) * tx;
    let d_bot = d01 + (d11 - d01) * tx;

    let r00 = f32::from(c00.micro_rough) / 255.0 * MICRO_ROUGH_RANGE;
    let r10 = f32::from(c10.micro_rough) / 255.0 * MICRO_ROUGH_RANGE;
    let r01 = f32::from(c01.micro_rough) / 255.0 * MICRO_ROUGH_RANGE;
    let r11 = f32::from(c11.micro_rough) / 255.0 * MICRO_ROUGH_RANGE;
    let r_top = r00 + (r10 - r00) * tx;
    let r_bot = r01 + (r11 - r01) * tx;

    MicroSample {
        delta: d_top + (d_bot - d_top) * ty,
        rough: r_top + (r_bot - r_top) * ty,
    }
}

fn smoothstep(edge0: f32, edge1: f32, x: f32) -> f32 {
    let t = ((x - edge0) / (edge1 - edge0).max(1e-5)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

fn quantize_u8(v: f32) -> u8 {
    (v.clamp(0.0, 1.0) * 255.0).round() as u8
}

fn quantize_i8(v: f32) -> i8 {
    (v.clamp(-1.0, 1.0) * 127.0).round() as i8
}

fn separable_wrap_blur_2pass(src: &[f32], w: usize, h: usize, radius: usize) -> Vec<f32> {
    let mut a = src.to_vec();
    let mut b = vec![0.0_f32; w * h];
    let mut tmp = vec![0.0_f32; w * h];
    for _ in 0..2 {
        blur_h_wrap(&a, &mut tmp, w, h, radius);
        blur_v_wrap(&tmp, &mut b, w, h, radius);
        std::mem::swap(&mut a, &mut b);
    }
    a
}

fn blur_h_wrap(src: &[f32], dst: &mut [f32], w: usize, h: usize, radius: usize) {
    let denom = (2 * radius + 1) as f32;
    let r = radius as isize;
    for y in 0..h {
        let row = y * w;
        for x in 0..w {
            let mut sum = 0.0_f32;
            for dx in -r..=r {
                let xx = (x as isize + dx).rem_euclid(w as isize) as usize;
                sum += src[row + xx];
            }
            dst[row + x] = sum / denom;
        }
    }
}

fn blur_v_wrap(src: &[f32], dst: &mut [f32], w: usize, h: usize, radius: usize) {
    let denom = (2 * radius + 1) as f32;
    let r = radius as isize;
    for y in 0..h {
        let row = y * w;
        for x in 0..w {
            let mut sum = 0.0_f32;
            for dy in -r..=r {
                let yy = (y as isize + dy).rem_euclid(h as isize) as usize;
                sum += src[yy * w + x];
            }
            dst[row + x] = sum / denom;
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub(super) struct SurfaceRefStats {
    pub luma_mean: f32,
    pub luma_std: f32,
    pub rough_mean: f32,
    pub rough_std: f32,
}

impl SurfaceRefStats {
    pub fn fallback(kind: SurfaceKind) -> Self {
        match kind {
            SurfaceKind::Asphalt | SurfaceKind::Road => Self {
                luma_mean: 0.28,
                luma_std: 0.055,
                rough_mean: 0.032,
                rough_std: 0.015,
            },
            SurfaceKind::PackedSnow
            | SurfaceKind::GrainySnow
            | SurfaceKind::Ice
            | SurfaceKind::SnowBank
            | SurfaceKind::SnowField
            | SurfaceKind::SnowScrub => Self {
                luma_mean: 0.62,
                luma_std: 0.075,
                rough_mean: 0.030,
                rough_std: 0.014,
            },
            SurfaceKind::Gravel => Self {
                luma_mean: 0.34,
                luma_std: 0.055,
                rough_mean: 0.042,
                rough_std: 0.015,
            },
            _ => Self {
                luma_mean: 0.32,
                luma_std: 0.06,
                rough_mean: 0.038,
                rough_std: 0.015,
            },
        }
    }
}

#[derive(Clone, Default)]
pub(super) struct SurfaceCalibration {
    stats: HashMap<SurfaceKind, SurfaceRefStats>,
}

#[derive(Default)]
struct RefAccum {
    weight: f64,
    sum_l: f64,
    sum_l2: f64,
    sum_r: f64,
    sum_r2: f64,
}

#[derive(Default)]
pub(super) struct CalibrationBuilder {
    accums: HashMap<SurfaceKind, RefAccum>,
}

impl CalibrationBuilder {
    pub fn add(&mut self, kind: SurfaceKind, macro_luma: f32, micro_rough: f32, area_weight: f32) {
        if area_weight <= 0.0 || !macro_luma.is_finite() || !micro_rough.is_finite() {
            return;
        }
        let w = f64::from(area_weight);
        let l = f64::from(macro_luma);
        let r = f64::from(micro_rough);
        let a = self.accums.entry(kind).or_default();
        a.weight += w;
        a.sum_l += w * l;
        a.sum_l2 += w * l * l;
        a.sum_r += w * r;
        a.sum_r2 += w * r * r;
    }

    pub fn build(self) -> SurfaceCalibration {
        let mut stats = HashMap::new();
        for (kind, a) in self.accums {
            if a.weight <= 1e-4 {
                continue;
            }
            let mean_l = (a.sum_l / a.weight) as f32;
            let var_l = (a.sum_l2 / a.weight - f64::from(mean_l) * f64::from(mean_l)).max(0.0);
            let mean_r = (a.sum_r / a.weight) as f32;
            let var_r = (a.sum_r2 / a.weight - f64::from(mean_r) * f64::from(mean_r)).max(0.0);
            stats.insert(
                kind,
                SurfaceRefStats {
                    luma_mean: mean_l,
                    luma_std: (var_l.sqrt() as f32).max(0.035),
                    rough_mean: mean_r,
                    rough_std: (var_r.sqrt() as f32).max(0.012),
                },
            );
        }
        SurfaceCalibration { stats }
    }
}

impl SurfaceCalibration {
    pub fn for_kind(&self, kind: SurfaceKind) -> SurfaceRefStats {
        self.stats
            .get(&kind)
            .copied()
            .unwrap_or_else(|| SurfaceRefStats::fallback(kind))
    }

    #[cfg(test)]
    pub fn from_single(kind: SurfaceKind, stats: SurfaceRefStats) -> Self {
        let mut map = HashMap::new();
        map.insert(kind, stats);
        Self { stats: map }
    }
}

pub(super) fn evaluate_surface_detail(
    macro_s: MacroSample,
    micro_s: MicroSample,
    lateral_micro_bias: f32,
    kind: SurfaceKind,
    wetness: f32,
    tires: Tires,
    calibration: &SurfaceCalibration,
) -> SurfaceDetail {
    let spec = super::tire_model::tire_spec(tires);
    let ref_stats = calibration.for_kind(kind);
    let w = wetness.clamp(0.0, 1.0);
    let z_macro = ((macro_s.luma - ref_stats.luma_mean) / ref_stats.luma_std).clamp(-2.5, 2.5);
    // Guard against pre-baked dark shadows under trees/bridges becoming super-glue.
    let z_macro_dark_guarded = z_macro.max(-1.5);
    let z_rough = ((micro_s.rough - ref_stats.rough_mean) / ref_stats.rough_std).clamp(-2.0, 2.0);

    let mut macro_grip = 1.0_f32;
    let micro_grip: f32;
    let mut rolling_scale = 1.0_f32;
    let mut plowing_scale = 1.0_f32;
    let mut stud_scale = 1.0_f32;
    let mut tag = SurfaceDetailTag::Neutral;

    match kind {
        SurfaceKind::Gravel | SurfaceKind::Soil | SurfaceKind::SoilGrassEdge | SurfaceKind::Mud => {
            // Slicks lose more grip on loose gravel and pebbles; deep lugs bite through better.
            let loose_sens = (1.35 - 0.35 * spec.knob_bite).clamp(0.88, 1.25);
            if z_macro < 0.0 {
                let d = (-z_macro_dark_guarded / 1.5).clamp(0.0, 1.0);
                macro_grip += 0.075 * d;
                rolling_scale -= 0.06 * d;
                plowing_scale -= 0.06 * d;
                if d > 0.35 {
                    tag = SurfaceDetailTag::CompactedTrack;
                }
            } else {
                let b = (z_macro / 2.0).clamp(0.0, 1.0);
                macro_grip -= 0.095 * loose_sens * b;
                rolling_scale += 0.14 * b;
                plowing_scale += 0.12 * b;
                if b > 0.32 {
                    tag = SurfaceDetailTag::LooseGravel;
                }
            }
            if macro_s.green > 0.12 {
                let g = ((macro_s.green - 0.12) / 0.35).clamp(0.0, 1.0);
                macro_grip -= 0.08 * g;
                rolling_scale += 0.12 * g;
                if g > 0.30 {
                    tag = SurfaceDetailTag::GreenEdge;
                }
            }
            let pebble = (micro_s.delta / 0.055).clamp(-1.6, 1.6);
            micro_grip = (1.0
                - 0.028 * loose_sens * pebble
                - 0.012 * z_rough.clamp(-1.5, 1.5))
            .clamp(0.955, 1.045);
            rolling_scale += 0.04 * pebble.max(0.0) + 0.03 * z_rough.max(0.0);
            if tag == SurfaceDetailTag::Neutral && (pebble > 0.55 || z_rough > 0.9) {
                tag = SurfaceDetailTag::Pebbles;
            }
        }
        SurfaceKind::Asphalt | SurfaceKind::Road => {
            let drainage_penalty = 1.0 - spec.water_evacuation;
            if z_macro < 0.0 {
                let d = (-z_macro_dark_guarded / 1.5).clamp(0.0, 1.0);
                // Darker rubbered line helps on dry asphalt, flips much more slippery when wet
                // for tires lacking water evacuation (slicks).
                let wet_rubber_drop = 0.055 * (1.0 + 0.55 * drainage_penalty);
                let delta_grip = 0.045 * (1.0 - w) - wet_rubber_drop * w;
                macro_grip += delta_grip * d;
                if d > 0.35 {
                    tag = if w > 0.35 {
                        SurfaceDetailTag::WetRubberLine
                    } else {
                        SurfaceDetailTag::RubberLine
                    };
                }
            } else {
                let b = (z_macro / 2.0).clamp(0.0, 1.0);
                let dust_sens = 1.0 + 0.30 * (1.0 - spec.knob_bite).max(0.0);
                macro_grip -= 0.055 * dust_sens * b;
                if b > 0.35 {
                    tag = SurfaceDetailTag::DustyTarmac;
                }
            }
            if macro_s.green > 0.14 {
                let g = ((macro_s.green - 0.14) / 0.35).clamp(0.0, 1.0);
                macro_grip -= 0.09 * g;
                rolling_scale += 0.08 * g;
                if g > 0.25 {
                    tag = SurfaceDetailTag::GreenEdge;
                }
            }
            if macro_s.paint > 0.18 {
                let p = macro_s.paint.clamp(0.0, 1.0);
                let wet_paint_drop = 0.14 * (1.0 + 0.50 * drainage_penalty);
                macro_grip -= p * (0.10 + wet_paint_drop * w);
                if p > 0.35 {
                    tag = SurfaceDetailTag::RoadPaint;
                }
            }
            let rough_pos = z_rough.max(0.0).min(1.5) / 1.5;
            let rough_neg = (-z_rough).max(0.0).min(1.5) / 1.5;
            let micro_rough_delta =
                rough_pos * (0.025 + 0.010 * w) - rough_neg * (0.025 + 0.015 * w);
            let micro_ripple = -0.012 * (micro_s.delta / 0.05).clamp(-1.5, 1.5);
            micro_grip = (1.0 + micro_rough_delta + micro_ripple).clamp(0.96, 1.04);
            if tag == SurfaceDetailTag::Neutral && z_rough > 0.85 {
                tag = SurfaceDetailTag::RoughAggregate;
            }
        }
        SurfaceKind::PackedSnow
        | SurfaceKind::GrainySnow
        | SurfaceKind::Ice
        | SurfaceKind::SnowBank
        | SurfaceKind::SnowField
        | SurfaceKind::SnowScrub => {
            if z_macro < 0.0 {
                let d = (-z_macro_dark_guarded / 1.5).clamp(0.0, 1.0);
                let glazed_drop = if spec.stud_effectiveness > 0.0 {
                    0.09
                } else {
                    0.12 + 0.06 * (1.0 - spec.cold_rubber_factor)
                };
                macro_grip -= glazed_drop * d;
                stud_scale += 0.10 * d;
                rolling_scale -= 0.10 * d;
                if d > 0.35 {
                    tag = SurfaceDetailTag::GlazedTrack;
                }
            } else {
                let b = (z_macro / 2.0).clamp(0.0, 1.0);
                macro_grip += 0.035 * b;
                rolling_scale += 0.16 * b;
                plowing_scale += 0.12 * b;
                stud_scale -= 0.08 * b;
                if b > 0.35 {
                    tag = SurfaceDetailTag::DeepSnow;
                }
            }
            let rough_pos = z_rough.max(0.0).min(1.5) / 1.5;
            let rough_neg = (-z_rough).max(0.0).min(1.5) / 1.5;
            micro_grip = (1.0
                + 0.025 * rough_pos
                - 0.035 * rough_neg
                - 0.020 * (micro_s.delta / 0.06).clamp(-1.0, 1.0))
            .clamp(0.95, 1.05);
            rolling_scale += 0.05 * rough_pos;
            stud_scale += 0.04 * rough_neg;
            if tag == SurfaceDetailTag::Neutral && z_rough > 0.8 {
                tag = SurfaceDetailTag::GrainySnow;
            }
        }
        SurfaceKind::Grass
        | SurfaceKind::Rock
        | SurfaceKind::ShallowWater
        | SurfaceKind::DeepWater
        | SurfaceKind::Default => {
            let m = (z_macro.max(-1.5) / 2.0).clamp(-0.75, 1.0);
            macro_grip = 1.0 - 0.05 * m;
            rolling_scale = 1.0 + 0.04 * m.max(0.0);
            plowing_scale = 1.0 + 0.04 * m.max(0.0);
            let u = (micro_s.delta / 0.06).clamp(-1.5, 1.5);
            micro_grip = (1.0 - 0.02 * u).clamp(0.97, 1.03);
        }
    }

    let macro_grip_scale = macro_grip.clamp(0.76, 1.12);
    let micro_grip_scale = micro_grip.clamp(0.94, 1.06);
    let grip_scale = (macro_grip_scale * micro_grip_scale).clamp(0.74, 1.16);
    let rolling_resistance_scale = rolling_scale.clamp(0.85, 1.25);
    let plowing_scale = plowing_scale.clamp(0.85, 1.20);
    let stud_scale = stud_scale.clamp(0.88, 1.14);

    SurfaceDetail {
        macro_grip_scale,
        micro_grip_scale,
        grip_scale,
        rolling_resistance_scale,
        plowing_scale,
        stud_scale,
        lateral_micro_bias: lateral_micro_bias.clamp(-0.25, 0.25),
        tag,
        matched: true,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drive::ground_color::GroundColors;
    use crate::drive::stage_model::{GroundMaterial, StageVertex};

    fn make_rgba_image(w: usize, h: usize, f: impl Fn(usize, usize) -> [u8; 4]) -> Vec<u8> {
        let mut out = Vec::with_capacity(w * h * 4);
        for y in 0..h {
            for x in 0..w {
                out.extend_from_slice(&f(x, y));
            }
        }
        out
    }

    fn png_bytes(w: u32, h: u32, rgba: &[u8]) -> Vec<u8> {
        let mut buf = Vec::new();
        let img = image::RgbaImage::from_raw(w, h, rgba.to_vec()).unwrap();
        img.write_to(&mut std::io::Cursor::new(&mut buf), image::ImageFormat::Png)
            .unwrap();
        buf
    }

    fn flat_quad_material(png: Vec<u8>) -> GroundMaterial {
        let verts = [
            vec3(-10.0, 0.0, -10.0),
            vec3(10.0, 0.0, -10.0),
            vec3(-10.0, 0.0, 10.0),
            vec3(10.0, 0.0, -10.0),
            vec3(10.0, 0.0, 10.0),
            vec3(-10.0, 0.0, 10.0),
        ];
        let uvs = [
            vec2(0.0, 0.0),
            vec2(1.0, 0.0),
            vec2(0.0, 1.0),
            vec2(1.0, 0.0),
            vec2(1.0, 1.0),
            vec2(0.0, 1.0),
        ];
        GroundMaterial {
            name: "test".into(),
            repeat: true,
            texture: png,
            vertices: (0..6)
                .map(|i| StageVertex {
                    position: verts[i],
                    normal: Vec3::Y,
                    uv: uvs[i],
                })
                .collect(),
        }
    }

    #[test]
    fn gravel_macro_bands_and_micro_pebbles_modulate_grip_and_drag() {
        // Left half dark compacted brown gravel, right half bright loose gravel with pebble speckles.
        let rgba = make_rgba_image(128, 128, |x, y| {
            let base = if x < 64 { [82u8, 66, 48] } else { [148u8, 124, 96] };
            let pebble = if (x == 96 && y == 64) || (x == 97 && y == 64) || (x == 96 && y == 65) {
                48i16
            } else if (x + y) % 7 == 0 && (x * 3 + y * 5) % 11 == 0 {
                -22i16
            } else {
                0
            };
            [
                (base[0] as i16 + pebble).clamp(0, 255) as u8,
                (base[1] as i16 + pebble).clamp(0, 255) as u8,
                (base[2] as i16 + pebble).clamp(0, 255) as u8,
                255,
            ]
        });
        let tex = TextureDetailMap::from_rgba(128, 128, &rgba).unwrap();
        let mut cal = CalibrationBuilder::default();
        for x in 0..128 {
            let ms = tex.sample_macro(vec2((x as f32 + 0.5) / 128.0, 0.5));
            let us = tex.sample_micro(vec2((x as f32 + 0.5) / 128.0, 0.5), 0.0);
            cal.add(SurfaceKind::Gravel, ms.luma, us.rough, 1.0);
        }
        let cal = cal.build();
        let ref_stats = cal.for_kind(SurfaceKind::Gravel);
        assert!(ref_stats.luma_mean > 0.30 && ref_stats.luma_mean < 0.55);

        let dark = evaluate_surface_detail(
            tex.sample_macro(vec2(0.25, 0.5)),
            tex.sample_micro(vec2(0.25, 0.5), 0.0),
            0.0,
            SurfaceKind::Gravel,
            0.0,
            Tires::DryGravel,
            &cal,
        );
        let bright = evaluate_surface_detail(
            tex.sample_macro(vec2(0.75, 0.25)),
            tex.sample_micro(vec2(0.75, 0.25), 0.0),
            0.0,
            SurfaceKind::Gravel,
            0.0,
            Tires::DryGravel,
            &cal,
        );
        assert!(dark.macro_grip_scale > 1.01, "dark={}", dark.macro_grip_scale);
        assert!(bright.macro_grip_scale < 0.99, "bright={}", bright.macro_grip_scale);
        assert!(dark.macro_grip_scale > bright.macro_grip_scale + 0.06);
        assert!(bright.rolling_resistance_scale > dark.rolling_resistance_scale + 0.05);
        assert!(bright.plowing_scale > dark.plowing_scale + 0.05);
        assert_eq!(dark.tag, SurfaceDetailTag::CompactedTrack);
        assert_eq!(bright.tag, SurfaceDetailTag::LooseGravel);

        let pebble = evaluate_surface_detail(
            tex.sample_macro(vec2(96.5 / 128.0, 64.5 / 128.0)),
            tex.sample_micro(vec2(96.5 / 128.0, 64.5 / 128.0), 0.0),
            0.0,
            SurfaceKind::Gravel,
            0.0,
            Tires::DryGravel,
            &cal,
        );
        let pocket = evaluate_surface_detail(
            tex.sample_macro(vec2(88.5 / 128.0, 64.5 / 128.0)),
            tex.sample_micro(vec2(88.5 / 128.0, 64.5 / 128.0), 0.0),
            0.0,
            SurfaceKind::Gravel,
            0.0,
            Tires::DryGravel,
            &cal,
        );
        assert!(
            pebble.micro_grip_scale < pocket.micro_grip_scale,
            "pebble={} pocket={}",
            pebble.micro_grip_scale,
            pocket.micro_grip_scale
        );
    }

    #[test]
    fn tarmac_paint_and_rubber_line_respond_to_wetness() {
        let cal = SurfaceCalibration::from_single(
            SurfaceKind::Asphalt,
            SurfaceRefStats {
                luma_mean: 0.30,
                luma_std: 0.06,
                rough_mean: 0.03,
                rough_std: 0.015,
            },
        );
        let paint_dry = evaluate_surface_detail(
            MacroSample { luma: 0.85, green: 0.0, paint: 0.9 },
            MicroSample { delta: 0.0, rough: 0.01 },
            0.0,
            SurfaceKind::Asphalt,
            0.0,
            Tires::DryTarmac,
            &cal,
        );
        let paint_wet = evaluate_surface_detail(
            MacroSample { luma: 0.85, green: 0.0, paint: 0.9 },
            MicroSample { delta: 0.0, rough: 0.01 },
            0.0,
            SurfaceKind::Asphalt,
            1.0,
            Tires::WetTarmac,
            &cal,
        );
        assert_eq!(paint_dry.tag, SurfaceDetailTag::RoadPaint);
        assert!(paint_wet.macro_grip_scale < paint_dry.macro_grip_scale - 0.08);

        let rubber_dry = evaluate_surface_detail(
            MacroSample { luma: 0.21, green: 0.0, paint: 0.0 },
            MicroSample { delta: 0.0, rough: 0.03 },
            0.0,
            SurfaceKind::Asphalt,
            0.0,
            Tires::DryTarmac,
            &cal,
        );
        let rubber_wet = evaluate_surface_detail(
            MacroSample { luma: 0.21, green: 0.0, paint: 0.0 },
            MicroSample { delta: 0.0, rough: 0.03 },
            0.0,
            SurfaceKind::Asphalt,
            1.0,
            Tires::WetTarmac,
            &cal,
        );
        assert!(rubber_dry.macro_grip_scale > 1.01);
        assert!(rubber_wet.macro_grip_scale < 0.99);
        assert_eq!(rubber_dry.tag, SurfaceDetailTag::RubberLine);
        assert_eq!(rubber_wet.tag, SurfaceDetailTag::WetRubberLine);
    }

    #[test]
    fn snow_glazed_rut_reduces_rubber_grip_but_boosts_studs() {
        let cal = SurfaceCalibration::from_single(
            SurfaceKind::PackedSnow,
            SurfaceRefStats {
                luma_mean: 0.68,
                luma_std: 0.07,
                rough_mean: 0.03,
                rough_std: 0.012,
            },
        );
        let glazed = evaluate_surface_detail(
            MacroSample { luma: 0.54, green: 0.0, paint: 0.0 },
            MicroSample { delta: 0.0, rough: 0.015 },
            0.0,
            SurfaceKind::PackedSnow,
            0.0,
            Tires::Snow,
            &cal,
        );
        assert!(glazed.macro_grip_scale < 0.96);
        assert!(glazed.stud_scale > 1.05);
        assert_eq!(glazed.tag, SurfaceDetailTag::GlazedTrack);
    }

    #[test]
    fn green_edge_drops_grip_and_tags_verge() {
        let cal = SurfaceCalibration::default();
        let edge = evaluate_surface_detail(
            MacroSample { luma: 0.34, green: 0.42, paint: 0.0 },
            MicroSample { delta: 0.0, rough: 0.04 },
            0.0,
            SurfaceKind::Gravel,
            0.0,
            Tires::DryGravel,
            &cal,
        );
        assert!(edge.macro_grip_scale < 0.95);
        assert_eq!(edge.tag, SurfaceDetailTag::GreenEdge);
    }

    #[test]
    fn tire_type_couples_with_wet_tarmac_loose_gravel_and_glazed_snow() {
        // Wet paint & wet rubber line penalize DryTarmac more than WetTarmac.
        let asph_cal = SurfaceCalibration::from_single(
            SurfaceKind::Asphalt,
            SurfaceRefStats {
                luma_mean: 0.30,
                luma_std: 0.06,
                rough_mean: 0.03,
                rough_std: 0.015,
            },
        );
        let paint_slick = evaluate_surface_detail(
            MacroSample { luma: 0.30, green: 0.0, paint: 0.65 },
            MicroSample { delta: 0.0, rough: 0.01 },
            0.0,
            SurfaceKind::Asphalt,
            1.0,
            Tires::DryTarmac,
            &asph_cal,
        );
        let paint_wet = evaluate_surface_detail(
            MacroSample { luma: 0.30, green: 0.0, paint: 0.65 },
            MicroSample { delta: 0.0, rough: 0.01 },
            0.0,
            SurfaceKind::Asphalt,
            1.0,
            Tires::WetTarmac,
            &asph_cal,
        );
        assert!(
            paint_slick.macro_grip_scale < paint_wet.macro_grip_scale - 0.03,
            "slick={} wet={}",
            paint_slick.macro_grip_scale,
            paint_wet.macro_grip_scale
        );

        let rubber_slick = evaluate_surface_detail(
            MacroSample { luma: 0.21, green: 0.0, paint: 0.0 },
            MicroSample { delta: 0.0, rough: 0.03 },
            0.0,
            SurfaceKind::Asphalt,
            1.0,
            Tires::DryTarmac,
            &asph_cal,
        );
        let rubber_wet = evaluate_surface_detail(
            MacroSample { luma: 0.21, green: 0.0, paint: 0.0 },
            MicroSample { delta: 0.0, rough: 0.03 },
            0.0,
            SurfaceKind::Asphalt,
            1.0,
            Tires::WetTarmac,
            &asph_cal,
        );
        assert!(rubber_slick.macro_grip_scale < rubber_wet.macro_grip_scale - 0.015);

        // Loose gravel & pebbles penalize DryTarmac more than DryGravel and WetMud.
        let grav_cal = SurfaceCalibration::from_single(
            SurfaceKind::Gravel,
            SurfaceRefStats {
                luma_mean: 0.34,
                luma_std: 0.055,
                rough_mean: 0.04,
                rough_std: 0.015,
            },
        );
        let eval_grav = |tires| {
            evaluate_surface_detail(
                MacroSample { luma: 0.44, green: 0.0, paint: 0.0 },
                MicroSample { delta: 0.04, rough: 0.045 },
                0.0,
                SurfaceKind::Gravel,
                0.0,
                tires,
                &grav_cal,
            )
        };
        let gs = eval_grav(Tires::DryTarmac);
        let gg = eval_grav(Tires::DryGravel);
        let gm = eval_grav(Tires::WetMud);
        assert!(gs.macro_grip_scale < gg.macro_grip_scale && gg.macro_grip_scale < gm.macro_grip_scale);
        assert!(gs.micro_grip_scale < gg.micro_grip_scale && gg.micro_grip_scale < gm.micro_grip_scale);

        // Glazed snow track penalizes unstudded tires more than studded Snow.
        let snow_cal = SurfaceCalibration::from_single(
            SurfaceKind::PackedSnow,
            SurfaceRefStats {
                luma_mean: 0.68,
                luma_std: 0.07,
                rough_mean: 0.03,
                rough_std: 0.012,
            },
        );
        let glazed_eval = |tires| {
            evaluate_surface_detail(
                MacroSample { luma: 0.54, green: 0.0, paint: 0.0 },
                MicroSample { delta: 0.0, rough: 0.015 },
                0.0,
                SurfaceKind::PackedSnow,
                0.0,
                tires,
                &snow_cal,
            )
            .macro_grip_scale
        };
        let g_snow = glazed_eval(Tires::Snow);
        let g_gravel = glazed_eval(Tires::DryGravel);
        let g_slick = glazed_eval(Tires::DryTarmac);
        assert!(g_snow > g_gravel && g_gravel > g_slick);
    }

    #[test]
    fn high_speed_sweep_and_unmatched_ground_colors_stay_bounded() {
        assert_eq!(
            GroundColors::default()
                .sample_surface_detail(
                    Vec3::ZERO,
                    Vec3::Z * 0.08,
                    Vec3::X * 0.08,
                    Vec3::Z * 40.0,
                    SurfaceKind::Gravel,
                    0.0,
                    Tires::DryGravel,
                )
                .grip_scale,
            1.0
        );
        let rgba = make_rgba_image(128, 128, |x, y| {
            let v = if (x + y) % 2 == 0 { 60u8 } else { 200u8 };
            [v, v.saturating_sub(15), v.saturating_sub(30), 255]
        });
        let tex = TextureDetailMap::from_rgba(128, 128, &rgba).unwrap();
        let low = tex.sample_micro(vec2(0.25, 0.25), 0.0);
        let high = tex.sample_micro(vec2(0.25, 0.25), 1.0);
        assert!(low.rough >= high.rough);

        let mat = flat_quad_material(png_bytes(128, 128, &rgba));
        let mut colors = GroundColors::new(&[mat]).unwrap();
        colors.calibrate_surface_references(|_| Some(SurfaceKind::Gravel));
        for speed in [2.0_f32, 20.0, 55.0] {
            let d = colors.sample_surface_detail(
                vec3(1.0, 0.0, 1.0),
                Vec3::Z * 0.08,
                Vec3::X * 0.08,
                Vec3::Z * speed,
                SurfaceKind::Gravel,
                0.0,
                Tires::DryGravel,
            );
            assert!(d.matched);
            assert!(d.grip_scale.is_finite() && (0.74..=1.16).contains(&d.grip_scale));
            assert!(d.rolling_resistance_scale.is_finite());
            assert!(d.plowing_scale.is_finite());
            assert!(d.stud_scale.is_finite());
        }
    }

    #[test]
    fn installed_stages_have_calibrated_organic_grip_spread() {
        let game = std::env::var_os("CMR2_GAME").map_or_else(
            || {
                let path = std::path::PathBuf::from(
                    r"C:\Program Files (x86)\Codemasters\Colin McRae Rally 2",
                );
                if path.exists() {
                    path
                } else {
                    std::path::PathBuf::from(r"C:\Program Files (x86)\MagiPacks\Colin McRae Rally 2")
                }
            },
            std::path::PathBuf::from,
        );
        if !game.join("Game/Tracks/Finland/fin01hi.bfl").is_file() {
            return;
        }
        for stage in [
            crate::drive::Stage::FINLAND,
            crate::drive::Stage::FRANCE,
            crate::drive::Stage::SWEDEN,
        ] {
            let mut data = crate::drive::DriveData::load_installed(&game, false, stage).unwrap();
            data.terrain.init_ground_colors(&data.stage.ground).unwrap();
            let mut macro_vals = Vec::new();
            let mut micro_vals = Vec::new();
            for mat in &data.stage.ground {
                for tri in mat.vertices.chunks_exact(3).step_by(25) {
                    let center = tri.iter().map(|v| v.position).sum::<Vec3>() / 3.0;
                    if let Some(g) = data.terrain.ground(center.xz(), center.y) {
                        let d = data.terrain.sample_surface_detail(
                            center.with_y(g.height),
                            Vec3::Z * 0.08,
                            Vec3::X * 0.08,
                            Vec3::Z * 12.0,
                            SurfaceKind::from_id(g.surface),
                            0.0,
                            stage.default_206_setup().tires,
                        );
                        if d.matched {
                            assert!(d.grip_scale.is_finite());
                            macro_vals.push(d.macro_grip_scale);
                            micro_vals.push(d.micro_grip_scale);
                        }
                    }
                }
            }
            assert!(macro_vals.len() > 100, "{} matched={}", stage.name(), macro_vals.len());
            let macro_mean = macro_vals.iter().sum::<f32>() / macro_vals.len() as f32;
            let macro_min = macro_vals.iter().copied().fold(f32::INFINITY, f32::min);
            let macro_max = macro_vals.iter().copied().fold(f32::NEG_INFINITY, f32::max);
            let micro_min = micro_vals.iter().copied().fold(f32::INFINITY, f32::min);
            let micro_max = micro_vals.iter().copied().fold(f32::NEG_INFINITY, f32::max);
            assert!(
                (0.92..=1.08).contains(&macro_mean),
                "{} macro_mean={macro_mean:.3}",
                stage.name()
            );
            assert!(
                macro_max - macro_min > 0.03,
                "{} macro spread too small: [{macro_min:.3}, {macro_max:.3}]",
                stage.name()
            );
            assert!(
                micro_max - micro_min > 0.005,
                "{} micro spread too small: [{micro_min:.3}, {micro_max:.3}]",
                stage.name()
            );
        }
    }
}
