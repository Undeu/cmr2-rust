use macroquad::prelude::*;

use super::{physics::Car, suspension::Axles};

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
    let bar = |start, end, color| {
        let mut a = clip_space(start);
        let mut b = clip_space(end);
        // Clip against the near plane before dividing by w, including in onboard views.
        let da = a.z + a.w;
        let db = b.z + b.w;
        if da < 0.0 && db < 0.0 {
            return;
        }
        if da < 0.0 {
            a = a.lerp(b, da / (da - db));
        } else if db < 0.0 {
            b = a.lerp(b, da / (da - db));
        }
        let (a, b) = (project(a), project(b));
        draw_line(a.x, a.y, b.x, b.y, 6.0, BLACK);
        draw_line(a.x, a.y, b.x, b.y, 3.0, color);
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

    for (center, color) in [
        (axles.center_of_mass, CENTER_OF_MASS),
        (axles.sprung_centers[0], FRONT_CENTER_OF_MASS),
        (axles.sprung_centers[1], REAR_CENTER_OF_MASS),
    ] {
        let clip = clip_space(center);
        if clip.w > 0.0 && clip.z.abs() <= clip.w {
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
