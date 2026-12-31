use std::collections::VecDeque;

use crate::gfx::*;

use super::{
    damage::{DamageState, PartId},
    physics::Car,
    suspension::Axles,
};

const ARM: Color = color_u8!(83, 230, 149, 255);
const STRUT: Color = color_u8!(255, 184, 72, 255);
const CONE: Color = color_u8!(187, 146, 255, 255);
const LINK: Color = color_u8!(82, 204, 255, 255);
const ANTI_ROLL: Color = color_u8!(236, 141, 133, 255);
const RACK: Color = color_u8!(243, 123, 234, 255);
const CENTER_OF_MASS: Color = color_u8!(255, 239, 88, 255);
const FRONT_CENTER_OF_MASS: Color = color_u8!(114, 158, 255, 255);
const REAR_CENTER_OF_MASS: Color = color_u8!(255, 89, 101, 255);
const INK: Color = color_u8!(241, 245, 248, 255);
const MUTED: Color = color_u8!(180, 194, 207, 255);

pub(super) fn draw_geometry(camera: &Camera3D, car: &Car, axles: Axles) {
    let pose = car.pose();
    let matrix = camera.matrix();
    let clip_space = |point: Vec3| matrix * (pose.position + pose.rotation * point).extend(1.0);
    let project = |clip: Vec4| {
        vec2(
            (1.0 + clip.x / clip.w) * screen_width() * 0.5,
            (1.0 - clip.y / clip.w) * screen_height() * 0.5,
        )
    };
    let mut bars: Vec<(Vec2, Vec2, Color)> = Vec::with_capacity(48);
    let mut bar = |start, end, color| {
        let mut a = clip_space(start);
        let mut b = clip_space(end);
        // Clip against the near plane before dividing by w (WGPU Z in [0, w]).
        let da = a.z;
        let db = b.z;
        if da < 0.0 && db < 0.0 {
            return;
        }
        if da < 0.0 {
            a = a.lerp(b, da / (da - db));
        } else if db < 0.0 {
            b = a.lerp(b, da / (da - db));
        }
        bars.push((project(a), project(b), color));
    };
    let joints: [_; 4] =
        std::array::from_fn(|i| axles.wheels[i].linkage(car.wheels[i].travel, car.steering));

    // Draw after the scene so the links stay visible through the bodywork.
    bar(joints[0].link_inner, joints[1].link_inner, RACK);
    for axle in axles.anti_roll(car.wheels.map(|wheel| wheel.travel)) {
        if axle.stiffness == 0.0 {
            continue;
        }
        let [left, right] = axle.joints;
        bar(left.axis, right.axis, ANTI_ROLL);
        for joint in axle.joints {
            bar(
                joint.bearing - Vec3::Y * 0.025,
                joint.bearing + Vec3::Y * 0.025,
                ANTI_ROLL,
            );
            bar(joint.axis, joint.tip, ANTI_ROLL);
            bar(joint.tip, joint.attachment, ANTI_ROLL);
        }
    }
    for joint in joints {
        let [a, b] = joint.arm_pivots;
        let ball = joint.ball;
        if joint.trailing_arm {
            bar(a, b, MUTED);
            bar(a.lerp(b, 0.5), ball, ARM);
        } else {
            bar(a, ball, ARM);
            let reaction_rod = joint.inverted_arm || joint.upper_pivots.is_some();
            bar(b, ball, if reaction_rod { LINK } else { ARM });
            if joint.inverted_arm {
                bar(a, joint.link_outer, ARM);
                bar(ball, joint.link_outer, MUTED);
            } else {
                bar(a, b, MUTED);
                bar(joint.link_inner, joint.link_outer, LINK);
            }
        }
        if let Some([a, b]) = joint.upper_pivots {
            bar(a, b, MUTED);
            bar(a, joint.upper, ARM);
            bar(b, joint.upper, ARM);
            bar(joint.upper, ball, MUTED);
        }
        let [top, base] = joint.damper_ends;
        bar(top, base, STRUT);
        if let Some([chassis, attachment]) = joint.cone_ends {
            bar(chassis, attachment, CONE);
        }
    }

    // Two-pass capsule draw so black outlines merge cleanly at every joint.
    for &(a, b, _) in &bars {
        draw_line(a.x, a.y, b.x, b.y, 6.0, BLACK);
    }
    for &(a, b, color) in &bars {
        draw_line(a.x, a.y, b.x, b.y, 3.0, color);
    }

    for (center, color) in [
        (axles.center_of_mass, CENTER_OF_MASS),
        (axles.sprung_centers[0], FRONT_CENTER_OF_MASS),
        (axles.sprung_centers[1], REAR_CENTER_OF_MASS),
    ] {
        let clip = clip_space(center);
        if clip.w > 0.0 && clip.z >= 0.0 && clip.z <= clip.w {
            let point = project(clip);
            draw_circle(point.x, point.y, 7.0, BLACK);
            draw_circle(point.x, point.y, 5.0, color);
        }
    }
}

pub(super) fn draw_panel(car: &Car, axles: Axles) {
    let scale = (screen_width() / 1120.0)
        .min(screen_height() / 620.0)
        .min(1.0);
    let x = 14.0 * scale;
    let y = (screen_height() - 452.0 * scale) * 0.5;
    let label = |text: &str, dx: f32, dy: f32, size: f32, color| {
        draw_text(text, x + dx * scale, y + dy * scale, size * scale, color);
    };
    draw_rectangle(
        x,
        y,
        500.0 * scale,
        452.0 * scale,
        color_u8!(16, 22, 30, 238),
    );
    label("Suspension · F8", 12.0, 25.0, 24.0, INK);
    label("CG caisse", 183.0, 25.0, 17.0, CENTER_OF_MASS);
    label("CG caisse AV", 282.0, 25.0, 17.0, FRONT_CENTER_OF_MASS);
    label("CG caisse AR", 385.0, 25.0, 17.0, REAR_CENTER_OF_MASS);
    let alignment =
        std::array::from_fn::<_, 4, _>(|i| axles.wheels[i].alignment(car.wheels[i], car.steering));
    let has_cones = alignment
        .iter()
        .any(|wheel| wheel.cone_motion_ratio.is_some());
    let bars = axles.anti_roll(car.wheels.map(|wheel| wheel.travel));
    for (name, dx, color) in [
        ("Bras", 12.0, ARM),
        ("Amortisseurs", 94.0, STRUT),
        ("Biellettes", 207.0, LINK),
        ("Crémaillère", 296.0, RACK),
    ] {
        label(name, dx, 48.0, 17.0, color);
    }
    if has_cones {
        label("Cônes", 403.0, 48.0, 17.0, CONE);
    } else {
        label("Antiroulis", 403.0, 48.0, 17.0, ANTI_ROLL);
    }
    for (row, name) in [
        "Appui (N)",
        "Appui / stat. (%)",
        "Saturation (%)",
        "Dérive (°)",
        "Course amorto (mm)",
        "Vit. amorto (m/s)",
        "Effort amorto (N)",
        "Effort butées (N)",
        "Carrossage (°)",
        "Pince (°)",
        "Chasse / pivot (°)",
        "Déport / traînée (mm)",
        if has_cones {
            "Rapport amorto / cône"
        } else {
            "Rapport de mouvement"
        },
        "Variation pince (°/mm)",
    ]
    .into_iter()
    .enumerate()
    {
        label(name, 12.0, 93.0 + row as f32 * 20.0, 17.0, MUTED);
    }
    for (i, name) in ["AVG", "AVD", "ARG", "ARD"].into_iter().enumerate() {
        let x = 201.0 + i as f32 * 73.0;
        let strut = axles.wheels[i];
        let contact = car.suspension_contacts[i];
        let a = alignment[i];
        let saturation = 100.0 * contact.tire.normalized_slip;
        label(name, x, 72.0, 17.0, INK);
        for (row, (value, color)) in [
            (format!("{:.0}", contact.tire_load), INK),
            (
                format!("{:.0}", 100.0 * contact.tire_load / strut.static_load),
                INK,
            ),
            (
                if contact.tire_load <= 0.0 {
                    "-".into()
                } else if saturation > 999.0 {
                    ">999".into()
                } else {
                    format!("{saturation:.0}")
                },
                if saturation >= 100.0 { STRUT } else { INK },
            ),
            (format!("{:+.1}", contact.tire.slip_angle.to_degrees()), INK),
            (
                format!("{:+.0}", contact.damper_compression * 1000.0),
                STRUT,
            ),
            (format!("{:+.2}", contact.damper_speed), STRUT),
            (format!("{:+.0}", contact.damper_shaft_force), INK),
            (format!("{:+.0}", contact.stop_force), INK),
            (format!("{:+.2}", a.camber_deg), INK),
            (format!("{:+.2}", a.toe_in_deg), INK),
            (format!("{:.1}/{:.1}", a.caster_deg, a.kpi_deg), INK),
            (format!("{:.0}/{:.0}", a.scrub_mm, a.trail_mm), INK),
            (
                a.cone_motion_ratio.map_or_else(
                    || format!("{:.3}", a.motion_ratio),
                    |cone| format!("{:.2}/{cone:.2}", a.motion_ratio),
                ),
                if a.cone_motion_ratio.is_some() {
                    CONE
                } else {
                    INK
                },
            ),
            (format!("{:+.3}", a.bump_steer_deg_per_mm), INK),
        ]
        .into_iter()
        .enumerate()
        {
            label(&value, x, 93.0 + row as f32 * 20.0, 17.0, color);
        }
    }
    for (i, (name, bar)) in ["AV", "AR"].into_iter().zip(bars).enumerate() {
        if bar.stiffness == 0.0 {
            continue;
        }
        label(
            &format!(
                "Barre {name}  {:+.2}°   {:+.0} N·m   {:.1} N·m/°",
                bar.twist.to_degrees(),
                bar.torque,
                bar.stiffness.to_radians()
            ),
            12.0,
            380.0 + 18.0 * i as f32,
            17.0,
            ANTI_ROLL,
        );
    }
    label(
        &format!("Crémaillère {:+.1} mm", car.rack_mm),
        288.0,
        398.0,
        17.0,
        RACK,
    );
    let number = |value: Option<f32>| value.map_or("-".into(), |v| format!("{v:.0}"));
    label(
        &format!(
            "Centre de roulis AV/AR {} / {} mm   Ackermann {} %",
            number(car.roll_center_mm[0]),
            number(car.roll_center_mm[1]),
            number(car.ackermann_percent)
        ),
        12.0,
        422.0,
        16.0,
        MUTED,
    );
}

fn damage_part_label(part: PartId) -> &'static str {
    match part {
        PartId::Tyres => "Pneus",
        PartId::Gear => "Vitesses",
        PartId::Turbo => "Turbo",
        PartId::Susp => "Suspension",
        PartId::Differ => "Différentiel",
        PartId::Brakes => "Freins",
        PartId::Body => "Carrosserie",
        PartId::Steer => "Direction",
        PartId::Elec => "Électricité",
        PartId::Exhaust => "Échappement",
        PartId::Drive => "Arbre transm.",
        PartId::Axles => "Essieux",
    }
}

fn damage_bar_color(level: f32) -> Color {
    let t = level.clamp(0.0, 1.0);
    let lerp = |a: Color, b: Color, f: f32| {
        Color::new(
            a.r + (b.r - a.r) * f,
            a.g + (b.g - a.g) * f,
            a.b + (b.b - a.b) * f,
            1.0,
        )
    };
    let green = color_u8!(83, 218, 134, 255);
    let yellow = color_u8!(245, 214, 72, 255);
    let orange = color_u8!(245, 136, 56, 255);
    let red = color_u8!(228, 66, 134, 255);
    if t < 0.33 {
        lerp(green, yellow, t / 0.33)
    } else if t < 0.66 {
        lerp(yellow, orange, (t - 0.33) / 0.33)
    } else {
        lerp(orange, red, (t - 0.66) / 0.34)
    }
}

pub(super) fn draw_damage_overlay(damage: &DamageState) {
    let scale = (screen_width() / 1120.0)
        .min(screen_height() / 620.0)
        .min(1.0);
    let panel_w = 276.0;
    let row_h = 19.0;
    let visible_parts: Vec<PartId> = PartId::ALL
        .into_iter()
        .filter(|&part| part != PartId::Tyres)
        .collect();
    let panel_h = 34.0 + visible_parts.len() as f32 * row_h + 8.0;
    let x = screen_width() - (panel_w + 14.0) * scale;
    let y = 14.0 * scale;

    draw_rectangle(
        x,
        y,
        panel_w * scale,
        panel_h * scale,
        color_u8!(16, 22, 30, 210),
    );
    draw_rectangle_lines(
        x,
        y,
        panel_w * scale,
        panel_h * scale,
        1.0,
        color_u8!(82, 98, 114, 180),
    );

    draw_text("Dégâts · F5", x + 10.0 * scale, y + 21.0 * scale, 19.0 * scale, INK);
    let total_min: u32 = visible_parts
        .iter()
        .map(|&part| damage.repair_minutes(part))
        .sum();
    let total_text = format!("{total_min} min");
    let total_color = if total_min > 0 { STRUT } else { MUTED };
    draw_text(
        &total_text,
        x + (panel_w - 58.0) * scale,
        y + 20.0 * scale,
        16.0 * scale,
        total_color,
    );

    let bar_x = x + 114.0 * scale;
    let bar_w = 108.0 * scale;
    let bar_h = 10.0 * scale;
    let snapped_any = damage.halfshaft_damage.iter().any(|&h| h >= 0.78);
    for (row, part) in visible_parts.into_iter().enumerate() {
        let level = damage.level(part).clamp(0.0, 1.0);
        let pct = damage.percent(part);
        let baseline_y = y + (44.0 + row as f32 * row_h) * scale;
        let text_color = if level >= 0.005 { INK } else { MUTED };
        let label_text = if part == PartId::Axles && snapped_any {
            "Essieux (cardan)"
        } else {
            damage_part_label(part)
        };

        draw_text(
            label_text,
            x + 10.0 * scale,
            baseline_y,
            15.0 * scale,
            text_color,
        );

        let bar_y = baseline_y - 10.0 * scale;
        draw_rectangle(bar_x, bar_y, bar_w, bar_h, color_u8!(38, 48, 58, 235));
        if level > 0.001 {
            draw_rectangle(
                bar_x,
                bar_y,
                (bar_w * level).max(2.0 * scale),
                bar_h,
                damage_bar_color(level),
            );
        }

        draw_text(
            &format!("{pct:3}%"),
            bar_x + bar_w + 6.0 * scale,
            baseline_y,
            15.0 * scale,
            text_color,
        );
    }
}

const FRAMETIME_CAPACITY: usize = 120;

#[derive(Clone, Copy, Debug)]
pub(super) struct FrametimeSample {
    pub cpu_ms: f32,
    pub gpu_ms: Option<f32>,
}

#[derive(Default)]
pub(super) struct FrametimeHistory {
    samples: VecDeque<FrametimeSample>,
}

impl FrametimeHistory {
    pub fn push(&mut self, cpu_ms: f32, gpu_ms: Option<f32>) {
        if self.samples.len() >= FRAMETIME_CAPACITY {
            self.samples.pop_front();
        }
        self.samples.push_back(FrametimeSample {
            cpu_ms: cpu_ms.max(0.0),
            gpu_ms: gpu_ms.map(|v| v.max(0.0)),
        });
    }

    pub fn cpu_stats(&self) -> (f32, f32, f32) {
        summarize(self.samples.iter().map(|s| s.cpu_ms))
    }

    pub fn gpu_stats(&self) -> Option<(f32, f32, f32)> {
        let vals: Vec<f32> = self.samples.iter().filter_map(|s| s.gpu_ms).collect();
        (!vals.is_empty()).then(|| summarize(vals.into_iter()))
    }
}

fn summarize(iter: impl Iterator<Item = f32>) -> (f32, f32, f32) {
    let mut vals: Vec<f32> = iter.filter(|v| v.is_finite()).collect();
    if vals.is_empty() {
        return (0.0, 0.0, 0.0);
    }
    let last = *vals.last().unwrap_or(&0.0);
    let avg = vals.iter().sum::<f32>() / vals.len() as f32;
    vals.sort_by(f32::total_cmp);
    let p95_idx = ((vals.len() - 1) * 95) / 100;
    (last, avg, vals[p95_idx])
}

pub(super) fn draw_frametime_graph(history: &FrametimeHistory) {
    let scale = (screen_width() / 1120.0)
        .min(screen_height() / 620.0)
        .min(1.0);
    let panel_w = 296.0 * scale;
    let panel_h = 104.0 * scale;
    let x = 14.0 * scale;
    let y = screen_height() - panel_h - 34.0 * scale;

    draw_rectangle(x, y, panel_w, panel_h, color_u8!(16, 22, 30, 225));
    draw_rectangle_lines(x, y, panel_w, panel_h, 1.0, color_u8!(82, 98, 114, 180));

    let (cpu_last, _cpu_avg, cpu_p95) = history.cpu_stats();
    let gpu_label = match history.gpu_stats() {
        Some((gpu_last, _, _)) => format!("GPU {gpu_last:.1} ms"),
        None => "GPU n/a".to_owned(),
    };
    draw_text(
        "Frametime · CPU / GPU",
        x + 10.0 * scale,
        y + 18.0 * scale,
        15.0 * scale,
        INK,
    );
    draw_text(
        &format!("CPU {cpu_last:.1} ms (p95 {cpu_p95:.1}) · {gpu_label}"),
        x + 10.0 * scale,
        y + 34.0 * scale,
        13.0 * scale,
        MUTED,
    );

    let gx = x + 10.0 * scale;
    let gy = y + 42.0 * scale;
    let gw = panel_w - 20.0 * scale;
    let gh = panel_h - 50.0 * scale;
    draw_rectangle(gx, gy, gw, gh, color_u8!(10, 14, 20, 235));

    let max_ms = 25.0_f32;
    for (ref_ms, color) in [
        (8.33_f32, color_u8!(83, 218, 134, 90)),
        (16.67_f32, color_u8!(245, 184, 72, 110)),
    ] {
        let ry = gy + gh * (1.0 - (ref_ms / max_ms).clamp(0.0, 1.0));
        draw_line(gx, ry, gx + gw, ry, 1.0, color);
    }

    let bar_w = gw / FRAMETIME_CAPACITY as f32;
    let offset = FRAMETIME_CAPACITY.saturating_sub(history.samples.len());
    let mut prev_gpu: Option<(f32, f32)> = None;
    for (i, sample) in history.samples.iter().enumerate() {
        let sx = gx + (offset + i) as f32 * bar_w;
        let cpu_h = ((sample.cpu_ms / max_ms).clamp(0.0, 1.0)) * gh;
        let cpu_color = if sample.cpu_ms < 8.33 {
            ARM
        } else if sample.cpu_ms < 16.67 {
            STRUT
        } else {
            REAR_CENTER_OF_MASS
        };
        draw_rectangle(sx, gy + gh - cpu_h, (bar_w - 0.4).max(1.0), cpu_h, cpu_color);

        if let Some(gpu_ms) = sample.gpu_ms {
            let py = gy + gh * (1.0 - (gpu_ms / max_ms).clamp(0.0, 1.0));
            let px = sx + bar_w * 0.5;
            if let Some((lx, ly)) = prev_gpu {
                draw_line(lx, ly, px, py, 1.5, LINK);
            }
            prev_gpu = Some((px, py));
        } else {
            prev_gpu = None;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn damage_overlay_covers_all_parts_and_valid_colors() {
        for part in PartId::ALL {
            assert!(!damage_part_label(part).is_empty());
        }
        for level in [0.0, 0.25, 0.5, 0.75, 1.0] {
            let c = damage_bar_color(level);
            assert!((0.0..=1.0).contains(&c.r));
            assert!((0.0..=1.0).contains(&c.g));
            assert!((0.0..=1.0).contains(&c.b));
            assert_eq!(c.a, 1.0);
        }
    }

    #[test]
    fn frametime_history_ring_buffer_and_stats() {
        let mut hist = FrametimeHistory::default();
        assert_eq!(hist.cpu_stats(), (0.0, 0.0, 0.0));
        assert!(hist.gpu_stats().is_none());

        for i in 1..=150 {
            hist.push(i as f32 * 0.1, Some(i as f32 * 0.05));
        }
        assert_eq!(hist.samples.len(), FRAMETIME_CAPACITY);
        let (last, avg, p95) = hist.cpu_stats();
        assert!((last - 15.0).abs() < 1e-4);
        assert!(avg > 3.0 && avg < 15.0);
        assert!(p95 >= avg && p95 <= last);

        let (glast, gavg, gp95) = hist.gpu_stats().expect("gpu stats");
        assert!((glast - 7.5).abs() < 1e-4);
        assert!(gp95 >= gavg);
    }
}
