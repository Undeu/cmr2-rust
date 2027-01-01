use crate::gfx::*;
use glam::Vec3Swizzles;

use super::{
    physics::Car,
    surface_detail::SurfaceDetailTag,
    terrain::{SurfaceKind, Terrain},
};

const SPARK_LEN: usize = 48;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(super) enum GripOverlayMode {
    #[default]
    Off,
    Total,
    Macro,
    Micro,
}

impl GripOverlayMode {
    pub const fn cycle(self) -> Self {
        match self {
            Self::Off => Self::Total,
            Self::Total => Self::Macro,
            Self::Macro => Self::Micro,
            Self::Micro => Self::Off,
        }
    }

    pub const fn label(self) -> &'static str {
        match self {
            Self::Off => "OFF",
            Self::Total => "TOTAL",
            Self::Macro => "MACRO",
            Self::Micro => "MICRO",
        }
    }

    const fn full_scale(self) -> f32 {
        match self {
            Self::Micro => 0.035,
            Self::Off | Self::Total | Self::Macro => 0.065,
        }
    }
}

pub(super) struct GripOverlayState {
    pub mode: GripOverlayMode,
    micro_history: [[f32; SPARK_LEN]; 4],
    history_head: usize,
}

impl Default for GripOverlayState {
    fn default() -> Self {
        Self {
            mode: GripOverlayMode::Off,
            micro_history: [[1.0; SPARK_LEN]; 4],
            history_head: 0,
        }
    }
}

impl GripOverlayState {
    pub fn cycle(&mut self) {
        self.mode = self.mode.cycle();
    }

    pub fn is_active(&self) -> bool {
        self.mode != GripOverlayMode::Off
    }

    pub fn push_sample(&mut self, car: &Car) {
        let head = self.history_head;
        for i in 0..4 {
            let d = car.suspension_contacts[i].surface_detail;
            self.micro_history[i][head] = if d.matched { d.micro_grip_scale } else { 1.0 };
        }
        self.history_head = (head + 1) % SPARK_LEN;
    }

    pub fn draw(&mut self, camera: &Camera3D, car: &Car, terrain: &Terrain) {
        if self.mode == GripOverlayMode::Off {
            return;
        }
        self.push_sample(car);
        draw_road_heatmap(camera, car, terrain, self.mode);
        draw_hud_panel(car, self);
    }
}

fn lerp_color(a: Color, b: Color, t: f32) -> Color {
    let f = t.clamp(0.0, 1.0);
    Color::new(
        a.r + (b.r - a.r) * f,
        a.g + (b.g - a.g) * f,
        a.b + (b.b - a.b) * f,
        a.a + (b.a - a.a) * f,
    )
}

fn diverging_ramp(delta: f32, full_scale: f32, max_alpha: f32) -> Color {
    let t = (delta / full_scale.max(1e-4)).clamp(-1.0, 1.0);
    let red = Color::new(0.95, 0.24, 0.18, 1.0);
    let amber = Color::new(0.96, 0.68, 0.14, 1.0);
    let neutral = Color::new(0.62, 0.68, 0.76, 1.0);
    let emerald = Color::new(0.18, 0.84, 0.56, 1.0);
    let cyan = Color::new(0.14, 0.86, 0.96, 1.0);

    let rgb = if t < -0.3 {
        lerp_color(red, amber, (t + 1.0) / 0.7)
    } else if t < 0.0 {
        lerp_color(amber, neutral, (t + 0.3) / 0.3)
    } else if t < 0.3 {
        lerp_color(neutral, emerald, t / 0.3)
    } else {
        lerp_color(emerald, cyan, (t - 0.3) / 0.7)
    };
    let mag = t.abs().powf(0.8);
    let alpha = 0.10 + (max_alpha - 0.10) * mag;
    Color::new(rgb.r, rgb.g, rgb.b, alpha)
}

fn solid_ramp_color(delta: f32, full_scale: f32) -> Color {
    let c = diverging_ramp(delta, full_scale, 1.0);
    Color::new(c.r, c.g, c.b, 1.0)
}

fn surface_short_label(kind: SurfaceKind) -> &'static str {
    match kind {
        SurfaceKind::Asphalt => "Asphalte",
        SurfaceKind::Road => "Route",
        SurfaceKind::Gravel => "Gravier",
        SurfaceKind::Soil => "Terre",
        SurfaceKind::SoilGrassEdge => "Bord terre",
        SurfaceKind::Grass => "Herbe",
        SurfaceKind::Rock => "Roche",
        SurfaceKind::PackedSnow => "Neige tassée",
        SurfaceKind::GrainySnow => "Neige grain",
        SurfaceKind::Ice => "Glace",
        SurfaceKind::SnowBank => "Mur neige",
        SurfaceKind::SnowField => "Neige",
        SurfaceKind::SnowScrub => "Neige/brouss.",
        SurfaceKind::Mud => "Boue",
        SurfaceKind::ShallowWater => "Gué peu prof.",
        SurfaceKind::DeepWater => "Eau profonde",
        SurfaceKind::Default => "—",
    }
}

fn tag_accent(tag: SurfaceDetailTag) -> Color {
    match tag {
        SurfaceDetailTag::Neutral => color_u8!(145, 160, 178, 255),
        SurfaceDetailTag::CompactedTrack | SurfaceDetailTag::RubberLine => {
            color_u8!(36, 220, 245, 255)
        }
        SurfaceDetailTag::LooseGravel | SurfaceDetailTag::DustyTarmac => {
            color_u8!(245, 174, 36, 255)
        }
        SurfaceDetailTag::Pebbles | SurfaceDetailTag::GrainySnow => {
            color_u8!(238, 126, 52, 255)
        }
        SurfaceDetailTag::GreenEdge => color_u8!(98, 204, 112, 255),
        SurfaceDetailTag::RoadPaint
        | SurfaceDetailTag::WetRubberLine
        | SurfaceDetailTag::GlazedTrack => color_u8!(242, 68, 56, 255),
        SurfaceDetailTag::RoughAggregate => color_u8!(64, 218, 152, 255),
        SurfaceDetailTag::DeepSnow => color_u8!(155, 210, 255, 255),
    }
}

fn clip_and_project_poly(matrix: &Mat4, world_pts: &[Vec3], sw: f32, sh: f32) -> Vec<Vec2> {
    let mut clipped: Vec<Vec4> = world_pts.iter().map(|p| *matrix * p.extend(1.0)).collect();
    if clipped.len() < 3 {
        return Vec::new();
    }
    // Clip against near plane (z >= 0 in WGPU NDC [0, w]).
    let mut out = Vec::with_capacity(clipped.len() + 2);
    let mut prev = *clipped.last().unwrap();
    let mut prev_in = prev.z >= 0.0 && prev.w > 1e-4;
    for curr in clipped.drain(..) {
        let curr_in = curr.z >= 0.0 && curr.w > 1e-4;
        if curr_in != prev_in {
            let denom = prev.z - curr.z;
            if denom.abs() > 1e-6 {
                let t = (prev.z / denom).clamp(0.0, 1.0);
                out.push(prev.lerp(curr, t));
            }
        }
        if curr_in {
            out.push(curr);
        }
        prev = curr;
        prev_in = curr_in;
    }
    if out.len() < 3 {
        return Vec::new();
    }
    out.into_iter()
        .filter(|c| c.w > 1e-4)
        .map(|c| vec2((1.0 + c.x / c.w) * sw * 0.5, (1.0 - c.y / c.w) * sh * 0.5))
        .collect()
}

fn draw_road_heatmap(camera: &Camera3D, car: &Car, terrain: &Terrain, mode: GripOverlayMode) {
    let matrix = camera.matrix();
    let sw = screen_width();
    let sh = screen_height();

    let fwd2 = car.forward();
    let left2 = vec2(fwd2.y, -fwd2.x);
    let origin = car.position.xz();
    let ref_y = car.position.y - 0.35;

    let (cols, rows, lat_min, lat_max, lon_min, lon_max, max_alpha) = match mode {
        GripOverlayMode::Micro => (25usize, 36usize, -3.0_f32, 3.0_f32, -1.5_f32, 8.5_f32, 0.52),
        GripOverlayMode::Off | GripOverlayMode::Total | GripOverlayMode::Macro => {
            (19usize, 26usize, -5.2_f32, 5.2_f32, -2.5_f32, 16.5_f32, 0.48)
        }
    };
    let lat_step = (lat_max - lat_min) / cols as f32;
    let lon_step = (lon_max - lon_min) / rows as f32;

    let nx = cols + 1;
    let nz = rows + 1;
    let mut verts: Vec<Option<(Vec3, SurfaceKind)>> = Vec::with_capacity(nx * nz);
    for r in 0..nz {
        let lon = lon_min + r as f32 * lon_step;
        for c in 0..nx {
            let lat = lat_min + c as f32 * lat_step;
            let xz = origin + fwd2 * lon + left2 * lat;
            let v = terrain.ground(xz, ref_y).and_then(|g| {
                ((g.height - ref_y).abs() <= 4.5).then_some((
                    vec3(xz.x, g.height + 0.045, xz.y),
                    SurfaceKind::from_id(g.surface),
                ))
            });
            verts.push(v);
        }
    }

    let along = vec3(fwd2.x, 0.0, fwd2.y) * (lon_step * 0.40);
    let across = vec3(left2.x, 0.0, left2.y) * (lat_step * 0.40);
    let full_scale = mode.full_scale();

    for r in 0..rows {
        let cell_lon = lon_min + (r as f32 + 0.5) * lon_step;
        for c in 0..cols {
            let cell_lat = lat_min + (c as f32 + 0.5) * lat_step;
            // Leave the car silhouette crisp and untinted while wheel patches remain highlighted.
            if cell_lat.abs() < 0.88 && (-2.05..=2.05).contains(&cell_lon) {
                continue;
            }
            let i00 = r * nx + c;
            let i10 = i00 + 1;
            let i01 = i00 + nx;
            let i11 = i01 + 1;
            let (Some((p00, k00)), Some((p10, _)), Some((p01, _)), Some((p11, _))) =
                (verts[i00], verts[i10], verts[i01], verts[i11])
            else {
                continue;
            };
            let min_y = p00.y.min(p10.y).min(p01.y).min(p11.y);
            let max_y = p00.y.max(p10.y).max(p01.y).max(p11.y);
            if max_y - min_y > 0.45 {
                continue;
            }
            let center = (p00 + p10 + p01 + p11) * 0.25;
            let detail = terrain.sample_surface_detail(
                center.with_y(center.y - 0.045),
                along,
                across,
                Vec3::ZERO,
                k00,
                car.surface_wetness,
                car.tires,
            );
            if !detail.matched {
                continue;
            }
            let delta = match mode {
                GripOverlayMode::Total => detail.grip_scale - 1.0,
                GripOverlayMode::Macro => detail.macro_grip_scale - 1.0,
                GripOverlayMode::Micro => detail.micro_grip_scale - 1.0,
                GripOverlayMode::Off => 0.0,
            };
            let color = diverging_ramp(delta, full_scale, max_alpha);
            let poly = clip_and_project_poly(&matrix, &[p00, p10, p11, p01], sw, sh);
            if poly.len() >= 3 {
                draw_filled_polygon(&poly, color);
            }
        }
    }

    // Draw the 4 live wheel contact patches on top.
    for contact in &car.suspension_contacts {
        if contact.tire_load <= 0.0 {
            continue;
        }
        let fwd = contact.patch_forward.normalize_or_zero();
        let nrm = contact
            .ground
            .map_or(Vec3::Y, |g| g.normal)
            .normalize_or_zero();
        let left = nrm.cross(fwd).normalize_or_zero();
        if fwd.length_squared() < 0.5 || left.length_squared() < 0.5 {
            continue;
        }
        let half_l = (0.5 * contact.footprint.length_m).max(0.09);
        let half_w = (0.5 * contact.footprint.width_m).max(0.09);
        let c = contact.patch_position + nrm * 0.055;
        let corners = [
            c + fwd * half_l + left * half_w,
            c + fwd * half_l - left * half_w,
            c - fwd * half_l - left * half_w,
            c - fwd * half_l + left * half_w,
        ];
        let mut poly = clip_and_project_poly(&matrix, &corners, sw, sh);
        if poly.len() >= 3 {
            let d = contact.surface_detail;
            let delta = match mode {
                GripOverlayMode::Total => d.grip_scale - 1.0,
                GripOverlayMode::Macro => d.macro_grip_scale - 1.0,
                GripOverlayMode::Micro => d.micro_grip_scale - 1.0,
                GripOverlayMode::Off => 0.0,
            };
            let fill = diverging_ramp(delta, full_scale, 0.72);
            let edge = solid_ramp_color(delta, full_scale);
            draw_filled_polygon(&poly, fill);
            poly.push(poly[0]);
            draw_aa_polyline(&poly, 4.0, color_u8!(0, 0, 0, 210));
            draw_aa_polyline(&poly, 2.0, edge);
        }
    }
}

fn draw_text_right(text: &str, right_x: f32, y: f32, size: f32, color: Color) {
    let w = measure_text(text, None, size.round().max(1.0) as u16, 1.0).width;
    draw_text(text, right_x - w, y, size, color);
}

fn draw_hud_panel(car: &Car, state: &GripOverlayState) {
    let s = (screen_width() / 1280.0)
        .min(screen_height() / 720.0)
        .clamp(0.75, 1.2);
    let pad = 12.0 * s;
    let card_h = 68.0 * s;
    let card_gap = 6.0 * s;
    let panel_w = 326.0 * s;
    let header_h = 62.0 * s;
    let panel_h = header_h + 4.0 * card_h + 3.0 * card_gap + pad;
    let x = screen_width() - panel_w - 14.0 * s;
    let y = 14.0 * s;

    let bg_top = Color::new(0.039, 0.055, 0.086, 0.90);
    let bg_bot = Color::new(0.025, 0.036, 0.058, 0.93);
    let border = Color::new(0.22, 0.31, 0.44, 0.80);
    let text_hi = Color::new(0.96, 0.98, 1.0, 1.0);
    let text_mid = Color::new(0.76, 0.83, 0.92, 1.0);
    let text_dim = Color::new(0.55, 0.63, 0.74, 1.0);
    let accent = Color::new(0.14, 0.86, 0.96, 1.0);

    draw_rounded_rect_gradient(x, y, panel_w, panel_h, 8.0 * s, bg_top, bg_top, bg_bot, bg_bot);
    draw_rounded_rect_lines(x, y, panel_w, panel_h, 8.0 * s, 1.1, border);
    draw_rounded_rect(x + pad, y + 10.0 * s, 3.5 * s, 15.0 * s, 1.8 * s, accent);
    draw_text("ADHÉRENCE TEXTURE · F2", x + pad + 9.0 * s, y + 23.0 * s, 14.5 * s, text_hi);

    // Mode pill badge
    let badge_w = 60.0 * s;
    let badge_h = 19.0 * s;
    let bx = x + panel_w - pad - badge_w;
    let by = y + 8.5 * s;
    draw_rounded_rect(bx, by, badge_w, badge_h, 4.0 * s, Color::new(0.14, 0.86, 0.96, 0.22));
    draw_rounded_rect_lines(bx, by, badge_w, badge_h, 4.0 * s, 1.0, accent);
    let bl = state.mode.label();
    let bw = measure_text(bl, None, (11.5 * s).round().max(1.0) as u16, 1.0).width;
    draw_text(bl, bx + (badge_w - bw) * 0.5, by + 13.5 * s, 11.5 * s, text_hi);

    // Diverging color legend bar
    let lx = x + pad;
    let ly = y + 34.0 * s;
    let lw = panel_w - pad * 2.0;
    let lh = 7.0 * s;
    let segs = 24usize;
    let full_scale = state.mode.full_scale();
    for i in 0..segs {
        let f = -1.0 + 2.0 * (i as f32 + 0.5) / segs as f32;
        let col = solid_ramp_color(f * full_scale, full_scale);
        draw_rectangle(lx + (i as f32 / segs as f32) * lw, ly, lw / segs as f32 + 0.5, lh, col);
    }
    let scale_pct = full_scale * 100.0;
    draw_text(
        &format!("-{scale_pct:.1}% Meuble/Glissant"),
        lx,
        ly + 19.0 * s,
        10.5 * s,
        text_dim,
    );
    draw_text_right(
        &format!("+{scale_pct:.1}% Tassé/Grip"),
        lx + lw,
        ly + 19.0 * s,
        10.5 * s,
        text_dim,
    );

    let corners = ["AVG", "AVD", "ARG", "ARD"];
    for (i, label) in corners.into_iter().enumerate() {
        let cy = y + header_h + i as f32 * (card_h + card_gap);
        let cx = x + pad;
        let cw = panel_w - pad * 2.0;
        let contact = car.suspension_contacts[i];
        let d = contact.surface_detail;
        let kind = contact
            .ground
            .map_or(SurfaceKind::Default, |g| SurfaceKind::from_id(g.surface));

        draw_rounded_rect(cx, cy, cw, card_h, 6.0 * s, Color::new(0.068, 0.095, 0.140, 0.88));
        draw_rounded_rect_lines(cx, cy, cw, card_h, 6.0 * s, 1.0, Color::new(0.20, 0.28, 0.40, 0.72));

        // Top row: corner label + surface name + tag + total multiplier
        draw_text(label, cx + 8.0 * s, cy + 16.5 * s, 13.5 * s, text_hi);
        draw_text(surface_short_label(kind), cx + 44.0 * s, cy + 16.0 * s, 11.5 * s, text_dim);

        let tag_col = tag_accent(d.tag);
        let tag_text = d.tag.label();
        let tw = measure_text(tag_text, None, (10.5 * s).round().max(1.0) as u16, 1.0).width;
        let tx = cx + cw - 72.0 * s - tw - 10.0 * s;
        draw_rounded_rect(tx, cy + 4.5 * s, tw + 10.0 * s, 15.0 * s, 3.5 * s, Color::new(tag_col.r, tag_col.g, tag_col.b, 0.18));
        draw_rounded_rect_lines(tx, cy + 4.5 * s, tw + 10.0 * s, 15.0 * s, 3.5 * s, 0.9, Color::new(tag_col.r, tag_col.g, tag_col.b, 0.65));
        draw_text(tag_text, tx + 5.0 * s, cy + 15.5 * s, 10.5 * s, tag_col);

        let eff_col = solid_ramp_color(d.grip_scale - 1.0, 0.10);
        draw_text_right(
            &format!("×{:.3}", d.grip_scale),
            cx + cw - 8.0 * s,
            cy + 16.5 * s,
            13.5 * s,
            eff_col,
        );

        // Middle row: Macro % + centered diverging bar
        let macro_pct = (d.macro_grip_scale - 1.0) * 100.0;
        let macro_col = solid_ramp_color(d.macro_grip_scale - 1.0, 0.10);
        draw_text(
            &format!("Macro {:+.1}%", macro_pct),
            cx + 8.0 * s,
            cy + 34.0 * s,
            11.5 * s,
            text_mid,
        );
        let bar_x = cx + 102.0 * s;
        let bar_w = cw - 110.0 * s;
        let bar_y = cy + 26.5 * s;
        let bar_h = 8.0 * s;
        draw_rounded_rect(bar_x, bar_y, bar_w, bar_h, 2.5 * s, Color::new(0.025, 0.035, 0.055, 0.95));
        let mid_x = bar_x + bar_w * 0.5;
        let norm_m = ((d.macro_grip_scale - 1.0) / 0.10).clamp(-1.0, 1.0);
        if norm_m >= 0.0 {
            draw_rectangle(mid_x, bar_y + 1.0, norm_m * bar_w * 0.5, bar_h - 2.0, macro_col);
        } else {
            let w = -norm_m * bar_w * 0.5;
            draw_rectangle(mid_x - w, bar_y + 1.0, w, bar_h - 2.0, macro_col);
        }
        draw_line(mid_x, bar_y - 1.0, mid_x, bar_y + bar_h + 1.0, 1.0, text_dim);

        // Bottom row: Micro % + live sparkline + secondary drag/studs line
        let micro_pct = (d.micro_grip_scale - 1.0) * 100.0;
        draw_text(
            &format!("Micro {:+.1}%", micro_pct),
            cx + 8.0 * s,
            cy + 50.0 * s,
            11.5 * s,
            text_mid,
        );
        let sx = cx + 102.0 * s;
        let sy = cy + 39.0 * s;
        let sw_p = cw - 110.0 * s;
        let sh_p = 14.0 * s;
        draw_rounded_rect(sx, sy, sw_p, sh_p, 2.5 * s, Color::new(0.025, 0.035, 0.055, 0.95));
        draw_line(sx, sy + sh_p * 0.5, sx + sw_p, sy + sh_p * 0.5, 1.0, Color::new(0.45, 0.55, 0.68, 0.30));
        let mut pts = [Vec2::ZERO; SPARK_LEN];
        for (k, pt) in pts.iter_mut().enumerate() {
            let idx = (state.history_head + k) % SPARK_LEN;
            let val = state.micro_history[i][idx] - 1.0;
            let ny = (0.5 - val / 0.09).clamp(0.08, 0.92);
            *pt = vec2(sx + (k as f32 / (SPARK_LEN - 1) as f32) * sw_p, sy + ny * sh_p);
        }
        let micro_col = solid_ramp_color(d.micro_grip_scale - 1.0, 0.045);
        draw_aa_polyline(&pts, 1.4, micro_col);

        // Secondary stats line
        let sec = if (d.stud_scale - 1.0).abs() > 0.004 {
            format!(
                "Roul. ×{:.2} · Plow ×{:.2} · Clous ×{:.2}",
                d.rolling_resistance_scale, d.plowing_scale, d.stud_scale
            )
        } else {
            format!(
                "Roul. ×{:.2} · Plow ×{:.2}",
                d.rolling_resistance_scale, d.plowing_scale
            )
        };
        draw_text(&sec, cx + 8.0 * s, cy + 63.0 * s, 10.0 * s, text_dim);
    }
}
