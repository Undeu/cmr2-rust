#[allow(unused_imports)]
use super::*;
pub(super) fn atmosphere_classic_env() -> bool {
    if cfg!(feature = "demo") {
        return false;
    }
    static CLASSIC: OnceLock<bool> = OnceLock::new();
    *CLASSIC.get_or_init(|| std::env::var("CMR2_ATMOSPHERE_CLASSIC").as_deref() == Ok("1"))
}

pub(super) fn horizon_meshes_enabled_env() -> bool {
    if cfg!(feature = "demo") {
        return true;
    }
    static ENABLED: OnceLock<bool> = OnceLock::new();
    *ENABLED.get_or_init(|| std::env::var("CMR2_HORIZON_MESHES").as_deref() != Ok("0"))
}

pub(super) fn clouds_enabled_env() -> bool {
    if cfg!(feature = "demo") {
        return true;
    }
    static ENABLED: OnceLock<bool> = OnceLock::new();
    *ENABLED.get_or_init(|| std::env::var("CMR2_CLOUDS").as_deref() != Ok("0"))
}

pub(super) fn volumetric_enabled_env() -> bool {
    if cfg!(feature = "demo") {
        return true;
    }
    static ENABLED: OnceLock<bool> = OnceLock::new();
    *ENABLED.get_or_init(|| std::env::var("CMR2_VOLUMETRIC").as_deref() != Ok("0"))
}

pub(super) struct SkyPaletteSample {
    pub(super) zenith_lin: Vec3,
    pub(super) horizon_lin: Vec3,
    pub(super) fog_lin: Vec3,
    pub(super) sun_color_lin: Vec3,
    pub(super) sun_vis: f32,
    pub(super) horizon_mesh_tint: Color,
    pub(super) clear_color: Color,
}

use crate::gfx::color_space::srgb_u8_to_linear;

pub(super) use crate::gfx::color_space::{
    linear_to_srgb_color, linear_to_srgb_rgb_u8 as linear_to_srgb_u8,
};

pub(super) fn resolve_sky_palette(palettes: &HorizonPalettes, weather: Weather) -> SkyPaletteSample {
    match weather {
        Weather::Clear => {
            let p = palettes.clear;
            let zenith_lin = srgb_u8_to_linear(p.zenith);
            let horizon_lin = srgb_u8_to_linear(p.horizon);
            let haze_lin = srgb_u8_to_linear(p.haze);
            let sun_tint_lin = srgb_u8_to_linear(p.sun_tint);
            let fog_lin = haze_lin.lerp(horizon_lin, 0.55);
            let sun_color_lin = vec3(1.0, 0.96, 0.88).lerp(sun_tint_lin, 0.5);
            SkyPaletteSample {
                zenith_lin,
                horizon_lin,
                fog_lin,
                sun_color_lin,
                sun_vis: f32::from(p.sun[3]) / 255.0,
                horizon_mesh_tint: WHITE,
                clear_color: Color::from_rgba(p.horizon[0], p.horizon[1], p.horizon[2], 255),
            }
        }
        Weather::Cloudy | Weather::Mist => {
            let c = palettes.cloudy;
            let zenith_lin = srgb_u8_to_linear(c.zenith);
            let horizon_lin = srgb_u8_to_linear(c.horizon);
            let fog_tint_lin = srgb_u8_to_linear(c.fog_tint);
            let fog_lin = horizon_lin.lerp(fog_tint_lin, 0.45);
            SkyPaletteSample {
                zenith_lin,
                horizon_lin,
                fog_lin,
                sun_color_lin: vec3(0.94, 0.95, 0.97),
                sun_vis: 0.0,
                horizon_mesh_tint: Color::new(0.80, 0.82, 0.84, 1.0),
                clear_color: linear_to_srgb_color(horizon_lin),
            }
        }
        Weather::Rain(intensity) => {
            let t = ((intensity - 0.32) / 0.68).clamp(0.0, 1.0);
            let c = palettes.cloudy;
            let s = palettes.storm;
            let zenith_lin = srgb_u8_to_linear(c.zenith).lerp(srgb_u8_to_linear(s.zenith), t);
            let horizon_lin = srgb_u8_to_linear(c.horizon).lerp(srgb_u8_to_linear(s.horizon), t);
            let fog_tint_lin =
                srgb_u8_to_linear(c.fog_tint).lerp(srgb_u8_to_linear(s.fog_tint), t);
            let fog_lin = horizon_lin.lerp(fog_tint_lin, 0.4);
            let g = 0.78 + (0.50 - 0.78) * t;
            SkyPaletteSample {
                zenith_lin,
                horizon_lin,
                fog_lin,
                sun_color_lin: vec3(0.92, 0.94, 0.96),
                sun_vis: 0.0,
                horizon_mesh_tint: Color::new(g * 0.96, g * 0.98, g, 1.0),
                clear_color: linear_to_srgb_color(horizon_lin),
            }
        }
        Weather::Snow(intensity) => {
            let t = intensity.clamp(0.0, 1.0);
            let c = palettes.cloudy;
            let b = palettes.blizzard;
            let zenith_lin = srgb_u8_to_linear(c.zenith).lerp(srgb_u8_to_linear(b.zenith), t);
            let horizon_lin = srgb_u8_to_linear(c.horizon).lerp(srgb_u8_to_linear(b.horizon), t);
            let g = 0.85 + (0.76 - 0.85) * t;
            SkyPaletteSample {
                zenith_lin,
                horizon_lin,
                fog_lin: horizon_lin,
                sun_color_lin: vec3(0.94, 0.96, 0.99),
                sun_vis: 0.0,
                horizon_mesh_tint: Color::new(g * 0.97, g * 0.99, g, 1.0),
                clear_color: linear_to_srgb_color(horizon_lin),
            }
        }
    }
}

pub(super) struct SkyRender {
    pub(super) palettes: HorizonPalettes,
    pub(super) dome_mesh: Mesh,
    pub(super) dome_cache: Option<([u8; 3], [u8; 3], [u8; 3])>,
    pub(super) star_mesh: StaticMesh,
    pub(super) planet_mesh: Mesh,
    pub(super) horizon_meshes: Vec<Mesh>,
    pub(super) horizon_profile: HorizonProfile,
    pub(super) horizon_tint_cache: Option<[u8; 4]>,
    pub(super) sun_mesh: Option<Mesh>,
    pub(super) sky_material: Material,
    pub(super) atmo_sky_material: Material,
    pub(super) stars_material: Material,
    pub(super) sun_material: Material,
}

pub(super) fn build_star_static_mesh() -> StaticMesh {
    let catalog = load_star_catalog();
    let count = catalog.len().min(15_000);
    let mut vertices = Vec::with_capacity(count * 4);
    let mut indices: Vec<u32> = Vec::with_capacity(count * 6);
    let corners = [
        vec2(-1.0, -1.0),
        vec2(1.0, -1.0),
        vec2(1.0, 1.0),
        vec2(-1.0, 1.0),
    ];
    for (i, star) in catalog.into_iter().take(count).enumerate() {
        let base = (i * 4) as u32;
        let rgb = linear_to_srgb_u8(star.color);
        let col = [rgb[0], rgb[1], rgb[2], 255];
        let radius_px = (2.65 - 0.22 * star.magnitude).clamp(1.30, 3.10);
        let aux = Vec4::new(star.magnitude, radius_px, star.seed, 0.0);
        for uv in corners {
            vertices.push(Vertex {
                position: star.dir_j2000,
                uv,
                color: col,
                aux,
                normal: Vec3::ZERO,
            });
        }
        indices.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    }
    StaticMesh::new(&vertices, &indices, None)
}

pub(super) fn build_planet_mesh(planets: &[PlanetState; 5]) -> Mesh {
    let mut vertices = Vec::with_capacity(20);
    let mut indices = Vec::with_capacity(30);
    let corners = [
        vec2(-1.0, -1.0),
        vec2(1.0, -1.0),
        vec2(1.0, 1.0),
        vec2(-1.0, 1.0),
    ];
    for (i, p) in planets.iter().enumerate() {
        let base = (i * 4) as u16;
        let rgb = linear_to_srgb_u8(p.color);
        let col = [rgb[0], rgb[1], rgb[2], 255];
        let radius_px = (3.0 - 0.22 * p.magnitude).clamp(1.65, 3.60);
        let aux = Vec4::new(p.magnitude, radius_px, 0.0, 1.0);
        for uv in corners {
            vertices.push(Vertex {
                position: p.dir_j2000,
                uv,
                color: col,
                aux,
                normal: Vec3::ZERO,
            });
        }
        indices.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    }
    Mesh {
        vertices,
        indices,
        texture: None,
    }
}

pub(super) fn build_sky_dome_mesh(radius: f32) -> Mesh {
    const SEGMENTS: usize = 48;
    const ELEVATIONS_DEG: [f32; 21] = [
        -60.0, -30.0, -12.0, -4.0, 0.0, 2.5, 5.5, 9.0, 13.5, 19.0, 25.0, 32.0, 40.0, 48.0, 56.0,
        64.0, 72.0, 79.0, 84.0, 88.0, 90.0,
    ];
    let rings = ELEVATIONS_DEG.len();
    let cols = SEGMENTS + 1;
    let mut vertices = Vec::with_capacity(rings * cols);
    for &deg in &ELEVATIONS_DEG {
        let elev = deg.to_radians();
        let y = elev.sin() * radius;
        let r = elev.cos() * radius;
        for s in 0..cols {
            let az = (s as f32 / SEGMENTS as f32) * std::f32::consts::TAU;
            let pos = vec3(az.cos() * r, y, az.sin() * r);
            vertices.push(Vertex::lit(pos, Vec2::ZERO, WHITE, Vec3::ZERO));
        }
    }
    let mut indices = Vec::with_capacity((rings - 1) * SEGMENTS * 6);
    for ring in 0..(rings - 1) {
        for s in 0..SEGMENTS {
            let a = (ring * cols + s) as u16;
            let b = (ring * cols + s + 1) as u16;
            let c = ((ring + 1) * cols + s + 1) as u16;
            let d = ((ring + 1) * cols + s) as u16;
            indices.extend_from_slice(&[a, b, c, a, c, d]);
        }
    }
    Mesh {
        vertices,
        indices,
        texture: None,
    }
}

pub(super) fn build_sun_mesh(sun_dir: Vec3, texture: Texture2D) -> Mesh {
    let dir = sun_dir.normalize();
    let up_ref = if dir.y.abs() > 0.98 { Vec3::Z } else { Vec3::Y };
    let right = up_ref.cross(dir).normalize();
    let up = dir.cross(right).normalize();
    let center = dir * 44.0;
    let mut vertices = Vec::with_capacity(8);
    for half in [7.0_f32, 2.8_f32] {
        let corners = [
            (center - right * half + up * half, vec2(0.0, 0.0)),
            (center + right * half + up * half, vec2(1.0, 0.0)),
            (center + right * half - up * half, vec2(1.0, 1.0)),
            (center - right * half - up * half, vec2(0.0, 1.0)),
        ];
        for (pos, uv) in corners {
            vertices.push(Vertex::lit(pos, uv, WHITE, Vec3::ZERO));
        }
    }
    Mesh {
        vertices,
        indices: vec![0, 1, 2, 0, 2, 3, 4, 5, 6, 4, 6, 7],
        texture: Some(texture),
    }
}

#[derive(Clone, Copy, Debug)]
pub(super) struct StageTerrainBounds {
    pub(super) center_xz: Vec2,
    pub(super) radius: f32,
    pub(super) min_y: f32,
    #[cfg(test)]
    pub(super) max_y: f32,
    pub(super) mean_y: f32,
}

pub(super) fn stage_terrain_bounds(ground: &[GroundMaterial]) -> StageTerrainBounds {
    let mut min = Vec3::splat(f32::INFINITY);
    let mut max = Vec3::splat(f32::NEG_INFINITY);
    let mut sum_y = 0.0_f64;
    let mut count = 0_usize;
    for material in ground {
        for vertex in &material.vertices {
            min = min.min(vertex.position);
            max = max.max(vertex.position);
            sum_y += f64::from(vertex.position.y);
            count += 1;
        }
    }
    if count == 0 || !min.y.is_finite() {
        return StageTerrainBounds {
            center_xz: Vec2::ZERO,
            radius: 800.0,
            min_y: 0.0,
            #[cfg(test)]
            max_y: 0.0,
            mean_y: 0.0,
        };
    }
    let center_xz = vec2((min.x + max.x) * 0.5, (min.z + max.z) * 0.5);
    let mut max_r_sq = 0.0_f32;
    for material in ground {
        for vertex in &material.vertices {
            max_r_sq = max_r_sq.max((vertex.position.xz() - center_xz).length_squared());
        }
    }
    StageTerrainBounds {
        center_xz,
        radius: max_r_sq.sqrt().max(400.0),
        min_y: min.y,
        #[cfg(test)]
        max_y: max.y,
        mean_y: (sum_y / count as f64) as f32,
    }
}

/// Original `temp.gro` vertical cylinder places the mathematical horizon (`y = 0`)
/// at `v = 7.8 / 32.8 ≈ 0.2378`: the above-horizon mountain skyline lives in `v ∈ [0, 0.238]`,
/// while `v ∈ [0.238, 1.0]` depicts the valley slopes below eye level.
pub(super) const HORIZON_TEX_V_ZERO: f32 = 7.8 / 32.8;
pub(super) const HORIZON_SECTORS: usize = 8;
pub(super) const HORIZON_SECTOR_COLS: usize = 24;
pub(super) const HORIZON_TOTAL_COLS: usize = HORIZON_SECTORS * HORIZON_SECTOR_COLS;
pub(super) const HORIZON_RINGS_BELOW: usize = 8;
pub(super) const HORIZON_RINGS_ABOVE: usize = 16;
pub(super) const HORIZON_RINGS: usize = HORIZON_RINGS_BELOW + HORIZON_RINGS_ABOVE;

pub(super) fn horizon_bowl_params(stage: Option<Stage>) -> (f32, f32) {
    match ChampionshipCalendar::wrc_2000()
        .stage_for(stage)
        .rally
        .code
        .as_str()
    {
        "aus" => (3.5, 11_500.0),
        "ken" => (7.5, 9_500.0),
        "fin" | "swe" | "uk" => (10.0, 9_200.0),
        "fra" | "gre" | "ita" => (11.0, 9_500.0),
        _ => (10.0, 9_200.0),
    }
}

#[cfg(test)]
pub(super) fn horizon_bowl_top_elev_deg(stage: Option<Stage>) -> f32 {
    horizon_bowl_params(stage).0
}

pub(super) fn horizon_bowl_profile_ry(
    bounds: StageTerrainBounds,
    top_elev_deg: f32,
    r_span_m: f32,
    v: f32,
) -> (f32, f32) {
    let r_in = (bounds.radius + 650.0).max(1200.0);
    let r_hor = r_in + 900.0;
    let r_out_target = r_in + r_span_m;
    let y_in = bounds.min_y - 240.0;
    let s_bot = (y_in - bounds.mean_y) / r_in;
    let s_top = top_elev_deg.to_radians().tan();

    // Exponential radial law r(p) = r_hor * exp(alpha * p) above the horizon keeps r'(p)/r(p) = alpha
    // constant, ensuring strict elevation monotonicity from every point inside the stage bounds.
    let alpha_target = (r_out_target / r_hor).max(1.05).ln();
    let dy_lo = (bounds.mean_y - bounds.min_y).max(0.0);
    let alpha_lim0 = if dy_lo > 1e-3 {
        (s_top * (r_hor - bounds.radius).max(1.0) / dy_lo) * 0.85
    } else {
        10.0
    };
    let alpha_lim1 = (s_top * (r_out_target - bounds.radius).max(1.0)
        / (bounds.radius * s_top + dy_lo).max(1e-3))
        * 0.85;
    let alpha = alpha_target.min(alpha_lim0).min(alpha_lim1).max(0.25);

    let v = v.clamp(0.0, 1.0);
    let (r, s) = if v <= HORIZON_TEX_V_ZERO {
        let p = 1.0 - v / HORIZON_TEX_V_ZERO;
        // Exact projective match to the original vertical cylinder above 0°.
        (r_hor * (alpha * p).exp(), s_top * p)
    } else {
        let w = (v - HORIZON_TEX_V_ZERO) / (1.0 - HORIZON_TEX_V_ZERO);
        let s = s_bot * (0.45 * w + 0.55 * (1.0 - (1.0 - w).powf(1.8)));
        let r = r_hor - (r_hor - r_in) * w.powf(1.35);
        (r, s)
    };
    let y = bounds.mean_y + r * s;
    (r, y)
}

pub(super) fn extract_horizon_crest_v(materials: &[HorizonMaterial], total_cols: usize) -> Vec<f32> {
    let mat_count = materials.len();
    if mat_count == 0 || total_cols == 0 {
        return vec![0.0; total_cols];
    }
    let decoded: Vec<Option<image::RgbaImage>> = materials
        .iter()
        .map(|mat| {
            let dds = Dds::read(Cursor::new(&mat.texture)).ok()?;
            image_from_dds(&dds, 0).ok()
        })
        .collect();
    if decoded.iter().all(Option::is_none) {
        return vec![0.0; total_cols];
    }

    let max_crest = HORIZON_TEX_V_ZERO - 0.02;
    let sector_cols = (total_cols / HORIZON_SECTORS).max(1);
    let mut raw = vec![0.0_f32; total_cols];
    for (g, out_v) in raw.iter_mut().enumerate() {
        let sector = (g / sector_cols).min(HORIZON_SECTORS - 1);
        let s = g % sector_cols;
        let s_frac = s as f32 / sector_cols as f32;
        let u = 1.0 - s_frac;
        let mat_idx = if mat_count == 2 {
            if sector % 2 == 0 { 1 } else { 0 }
        } else {
            sector % mat_count
        };
        let Some(img) = decoded[mat_idx].as_ref() else {
            continue;
        };
        let (w, h) = (img.width(), img.height());
        if w == 0 || h == 0 {
            continue;
        }
        let pixels = img.as_raw();
        let tx = ((u.rem_euclid(1.0) * w as f32) as u32).min(w - 1);
        let mut first_y = h;
        for ty in 0..h {
            let alpha = pixels[((ty * w + tx) * 4 + 3) as usize];
            if alpha >= 32 {
                first_y = ty;
                break;
            }
        }
        *out_v = (first_y as f32 / h as f32).clamp(0.0, max_crest);
    }

    // Conservative 3-column local minimum envelope so smoothing never clips a sharp mountain peak.
    let mut buf = vec![0.0_f32; total_cols];
    for g in 0..total_cols {
        let prev = raw[(g + total_cols - 1) % total_cols];
        let next = raw[(g + 1) % total_cols];
        buf[g] = prev.min(raw[g]).min(next);
    }

    // Two passes of circular 7-tap binomial smoothing for a rounded, facet-free 3D mountain ridge.
    const KERNEL: [f32; 7] = [
        1.0 / 64.0,
        6.0 / 64.0,
        15.0 / 64.0,
        20.0 / 64.0,
        15.0 / 64.0,
        6.0 / 64.0,
        1.0 / 64.0,
    ];
    let mut scratch = vec![0.0_f32; total_cols];
    for _ in 0..2 {
        for g in 0..total_cols {
            let mut sum = 0.0_f32;
            for (k, &weight) in KERNEL.iter().enumerate() {
                let idx = (g + total_cols + k - 3) % total_cols;
                sum += buf[idx] * weight;
            }
            scratch[g] = sum;
        }
        buf.copy_from_slice(&scratch);
    }

    // Leave a tiny ~2.5-texel transparent cushion above the smoothed alpha crest.
    for v in &mut buf {
        *v = (*v - 0.010).clamp(0.0, max_crest);
    }
    buf
}

pub(super) fn build_horizon_bowl_geometry(
    mat_count: usize,
    crest_v: &[f32],
    bounds: StageTerrainBounds,
    top_elev_deg: f32,
    r_span_m: f32,
) -> Vec<(Vec<Vertex>, Vec<u16>)> {
    if mat_count == 0 {
        return Vec::new();
    }
    let cols = HORIZON_SECTOR_COLS + 1;
    let max_crest = HORIZON_TEX_V_ZERO - 0.02;
    let mut out = vec![(Vec::new(), Vec::new()); mat_count];
    for k in 0..HORIZON_SECTORS {
        let mat_idx = if mat_count == 2 {
            if k % 2 == 0 { 1 } else { 0 }
        } else {
            k % mat_count
        };
        let az0 = -std::f32::consts::PI + (k as f32) * std::f32::consts::FRAC_PI_4;
        let az1 = az0 + std::f32::consts::FRAC_PI_4;
        let (vertices, indices) = &mut out[mat_idx];
        let base = vertices.len() as u16;
        for ring in 0..=HORIZON_RINGS {
            for s in 0..=HORIZON_SECTOR_COLS {
                let s_frac = s as f32 / HORIZON_SECTOR_COLS as f32;
                let az = az0 + (az1 - az0) * s_frac;
                let u = 1.0 - s_frac;
                let global_col = (k * HORIZON_SECTOR_COLS + s) % HORIZON_TOTAL_COLS;
                let v_top = crest_v
                    .get(global_col)
                    .copied()
                    .unwrap_or(0.0)
                    .clamp(0.0, max_crest);
                let v = if ring <= HORIZON_RINGS_BELOW {
                    let frac = ring as f32 / HORIZON_RINGS_BELOW as f32;
                    1.0 - frac * (1.0 - HORIZON_TEX_V_ZERO)
                } else {
                    let frac = (ring - HORIZON_RINGS_BELOW) as f32 / HORIZON_RINGS_ABOVE as f32;
                    HORIZON_TEX_V_ZERO - frac * (HORIZON_TEX_V_ZERO - v_top)
                };
                let (r, y) = horizon_bowl_profile_ry(bounds, top_elev_deg, r_span_m, v);
                let pos = vec3(
                    bounds.center_xz.x + az.sin() * r,
                    y,
                    bounds.center_xz.y + az.cos() * r,
                );
                vertices.push(Vertex::lit(pos, vec2(u, v), WHITE, Vec3::ZERO));
            }
        }
        for ring in 0..HORIZON_RINGS {
            for s in 0..HORIZON_SECTOR_COLS {
                let i0 = base + (ring * cols + s) as u16;
                let i1 = i0 + 1;
                let i3 = base + ((ring + 1) * cols + s) as u16;
                let i2 = i3 + 1;
                indices.extend_from_slice(&[i0, i3, i2, i0, i2, i1]);
            }
        }
    }
    out
}

pub(super) fn build_horizon_profile(
    materials: &[HorizonMaterial],
    bowl_geoms: &[(Vec<Vertex>, Vec<u16>)],
    ref_eye: Vec3,
) -> HorizonProfile {
    let mut raw_bins = [0.0_f32; HORIZON_BINS];
    for (mat, (verts, indices)) in materials.iter().zip(bowl_geoms.iter()) {
        let Ok(dds) = Dds::read(Cursor::new(&mat.texture)) else {
            continue;
        };
        let Ok(img) = image_from_dds(&dds, 0) else {
            continue;
        };
        let (w, h) = (img.width(), img.height());
        if w == 0 || h == 0 {
            continue;
        }
        let pixels = img.as_raw();
        for tri in indices.chunks_exact(3) {
            let v0 = &verts[tri[0] as usize];
            let v1 = &verts[tri[1] as usize];
            let v2 = &verts[tri[2] as usize];
            const STEPS: usize = 2;
            for iu in 0..=STEPS {
                for iv in 0..=(STEPS - iu) {
                    let fu = iu as f32 / STEPS as f32;
                    let fv = iv as f32 / STEPS as f32;
                    let fw = 1.0 - fu - fv;
                    let uv = v0.uv * fw + v1.uv * fu + v2.uv * fv;
                    // Match top_feather in scene3d.wgsl while keeping real mountain peaks (v >= 0.004).
                    if uv.y < 0.004 {
                        continue;
                    }
                    let u = uv.x.rem_euclid(1.0);
                    let v = uv.y.clamp(0.0, 1.0);
                    let tx = ((u * w as f32) as u32).min(w - 1);
                    let ty = ((v * h as f32) as u32).min(h - 1);
                    let alpha = pixels[((ty * w + tx) * 4 + 3) as usize];
                    if alpha >= 32 {
                        let pos = v0.position * fw + v1.position * fu + v2.position * fv;
                        let rel = pos - ref_eye;
                        let horiz = rel.x.hypot(rel.z);
                        if horiz > 1e-4 {
                            let elev_deg = rel.y.atan2(horiz).to_degrees();
                            let az = rel.x.atan2(rel.z).rem_euclid(std::f32::consts::TAU);
                            let bin =
                                ((az / std::f32::consts::TAU) * HORIZON_BINS as f32) as usize
                                    % HORIZON_BINS;
                            raw_bins[bin] = raw_bins[bin].max(elev_deg);
                        }
                    }
                }
            }
        }
    }
    HorizonProfile::from_bins(raw_bins)
}

impl SkyRender {
    pub(super) fn new(
        sky: Option<StageSky>,
        bounds: StageTerrainBounds,
        stage: Option<Stage>,
    ) -> Result<Self> {
        let (palettes, horizon_meshes, horizon_profile, sun_mesh) = if let Some(sky) = sky {
            let (top_elev_deg, r_span_m) = horizon_bowl_params(stage);
            let crest_v = extract_horizon_crest_v(&sky.horizon_meshes, HORIZON_TOTAL_COLS);
            let bowl_geoms = build_horizon_bowl_geometry(
                sky.horizon_meshes.len(),
                &crest_v,
                bounds,
                top_elev_deg,
                r_span_m,
            );
            let ref_eye = vec3(bounds.center_xz.x, bounds.mean_y, bounds.center_xz.y);
            let horizon_profile = build_horizon_profile(&sky.horizon_meshes, &bowl_geoms, ref_eye);
            let mut meshes = Vec::with_capacity(sky.horizon_meshes.len());
            for (mat, (vertices, indices)) in sky.horizon_meshes.into_iter().zip(bowl_geoms) {
                let texture = stage_texture(&mat.texture, false)?;
                meshes.push(Mesh {
                    vertices,
                    indices,
                    texture: Some(texture),
                });
            }
            let sun_mesh = match sky.sun_texture {
                Some(bytes) => Some(build_sun_mesh(sun_dir(), stage_texture(&bytes, false)?)),
                None => None,
            };
            (sky.palettes, meshes, horizon_profile, sun_mesh)
        } else {
            (HorizonPalettes::default(), Vec::new(), HorizonProfile::flat(), None)
        };
        let sky_material = Material::scene_transparent(false);
        sky_material.set_fog_range(Vec2::ZERO);
        sky_material.set_spec_strength(0.0_f32);
        let atmo_sky_material = Material::sky();
        let stars_material = Material::stars();
        let sun_material = Material::scene_additive();
        sun_material.set_fog_range(Vec2::ZERO);
        sun_material.set_spec_strength(0.0_f32);
        Ok(Self {
            palettes,
            dome_mesh: build_sky_dome_mesh(48.0),
            dome_cache: None,
            star_mesh: build_star_static_mesh(),
            planet_mesh: Mesh {
                vertices: Vec::new(),
                indices: Vec::new(),
                texture: None,
            },
            horizon_meshes,
            horizon_profile,
            horizon_tint_cache: None,
            sun_mesh,
            sky_material,
            atmo_sky_material,
            stars_material,
            sun_material,
        })
    }

    pub(super) fn draw_physical(&mut self, eye: Vec3, draw_horizon_meshes: bool, sun_elev: f32) {
        let model = Mat4::from_translation(eye);
        gl_use_material(&self.atmo_sky_material);
        draw_mesh_with_model(&self.dome_mesh, model);

        if sun_elev < 0.14 {
            gl_use_material(&self.stars_material);
            draw_static_mesh_with_model(&self.star_mesh, Mat4::IDENTITY);
            if !self.planet_mesh.indices.is_empty() {
                draw_mesh_with_model(&self.planet_mesh, Mat4::IDENTITY);
            }
        }

        if draw_horizon_meshes && !self.horizon_meshes.is_empty() {
            let white = [255u8, 255, 255, 255];
            if self.horizon_tint_cache != Some(white) {
                for mesh in &mut self.horizon_meshes {
                    for v in &mut mesh.vertices {
                        v.color = white;
                    }
                }
                self.horizon_tint_cache = Some(white);
            }
            self.sky_material.set_fog_range(Vec2::ZERO);
            self.sky_material.set_spec_strength(0.0_f32);
            self.sky_material.set_draw_flags(1.0_f32);
            self.sky_material
                .set_alpha_mode(Alpha::Glass as i32 as f32);
            gl_use_material(&self.sky_material);
            for mesh in &self.horizon_meshes {
                draw_mesh_with_model(mesh, Mat4::IDENTITY);
            }
            self.sky_material.set_draw_flags(0.0_f32);
        }
    }

    pub(super) fn draw_classic(&mut self, eye: Vec3, sample: &SkyPaletteSample, ground_ambient: Vec3) {
        let key = (
            linear_to_srgb_u8(sample.zenith_lin),
            linear_to_srgb_u8(sample.horizon_lin),
            linear_to_srgb_u8(ground_ambient),
        );
        if self.dome_cache != Some(key) {
            let ground = ground_ambient * 0.85;
            for v in &mut self.dome_mesh.vertices {
                let dir = v.position.normalize_or_zero();
                let col_lin = if dir.y >= 0.0 {
                    sample
                        .horizon_lin
                        .lerp(sample.zenith_lin, dir.y.clamp(0.0, 1.0).powf(0.55))
                } else {
                    sample
                        .horizon_lin
                        .lerp(ground, (-dir.y * 3.0).clamp(0.0, 1.0))
                };
                let rgb = linear_to_srgb_u8(col_lin);
                v.color = [rgb[0], rgb[1], rgb[2], 255];
            }
            self.dome_cache = Some(key);
        }

        let model = Mat4::from_translation(eye);
        self.sky_material.set_fog_range(Vec2::ZERO);
        self.sky_material.set_spec_strength(0.0_f32);
        self.sky_material
            .set_alpha_mode(Alpha::Opaque as i32 as f32);
        gl_use_material(&self.sky_material);
        draw_mesh_with_model(&self.dome_mesh, model);

        if sample.sun_vis > 0.01
            && let Some(sun) = &mut self.sun_mesh
        {
            let rgb = linear_to_srgb_u8(sample.sun_color_lin);
            let glow_a = (0.28 * sample.sun_vis * 255.0).round() as u8;
            let disc_a = (sample.sun_vis * 255.0).round() as u8;
            for v in &mut sun.vertices[0..4] {
                v.color = [rgb[0], rgb[1], rgb[2], glow_a];
            }
            for v in &mut sun.vertices[4..8] {
                v.color = [rgb[0], rgb[1], rgb[2], disc_a];
            }
            self.sun_material.set_fog_range(Vec2::ZERO);
            self.sun_material.set_spec_strength(0.0_f32);
            self.sun_material
                .set_alpha_mode(Alpha::Emissive as i32 as f32);
            gl_use_material(&self.sun_material);
            draw_mesh_with_model(sun, model);
        }

        if !self.horizon_meshes.is_empty() {
            let c = sample.horizon_mesh_tint;
            let tint = [
                (c.r.clamp(0.0, 1.0) * 255.0).round() as u8,
                (c.g.clamp(0.0, 1.0) * 255.0).round() as u8,
                (c.b.clamp(0.0, 1.0) * 255.0).round() as u8,
                (c.a.clamp(0.0, 1.0) * 255.0).round() as u8,
            ];
            if self.horizon_tint_cache != Some(tint) {
                for mesh in &mut self.horizon_meshes {
                    for v in &mut mesh.vertices {
                        v.color = tint;
                    }
                }
                self.horizon_tint_cache = Some(tint);
            }
            self.sky_material.set_draw_flags(1.0_f32);
            self.sky_material
                .set_alpha_mode(Alpha::Glass as i32 as f32);
            gl_use_material(&self.sky_material);
            for mesh in &self.horizon_meshes {
                draw_mesh_with_model(mesh, Mat4::IDENTITY);
            }
            self.sky_material.set_draw_flags(0.0_f32);
        }
    }
}

