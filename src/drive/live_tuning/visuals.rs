use crate::gfx::{
    Color, MouseButton, Vec2, draw_aa_polyline, draw_circle, draw_circle_outline, draw_curve_area,
    draw_filled_polygon, draw_line, draw_quad_gradient, draw_rectangle, draw_ring_arc,
    draw_rounded_rect, draw_rounded_rect_gradient, draw_rounded_rect_lines, draw_text,
    is_mouse_button_down, is_mouse_button_pressed, measure_text, mouse_position, pop_2d_scissor,
    push_2d_scissor, vec2,
};

use super::{
    LiveTuningSnapshot, LiveTuningState, TORQUE_CURVE_POINTS, TuningTab,
};
use crate::drive::{
    engine::torque_at,
    footprint::Footprint,
    physics::Car,
    powertrain::DriveLayout,
    suspension::Axles,
};

// Shared Pitwall WRC / MoTeC palette
pub(super) const COL_PLOT_BG: Color = Color::new(0.039, 0.055, 0.086, 0.94);
pub(super) const COL_PLOT_BG_BOT: Color = Color::new(0.027, 0.039, 0.063, 0.96);
pub(super) const COL_PLOT_BORDER: Color = Color::new(0.20, 0.28, 0.39, 0.72);
pub(super) const COL_GRID: Color = Color::new(0.45, 0.58, 0.75, 0.12);
pub(super) const COL_AXIS: Color = Color::new(0.55, 0.68, 0.85, 0.34);
pub(super) const COL_TEXT_HI: Color = Color::new(0.94, 0.96, 1.0, 1.0);
pub(super) const COL_TEXT_MID: Color = Color::new(0.70, 0.78, 0.88, 1.0);
pub(super) const COL_TEXT_DIM: Color = Color::new(0.47, 0.55, 0.66, 1.0);
pub(super) const COL_STOCK_GHOST: Color = Color::new(0.68, 0.74, 0.84, 0.42);

pub(super) fn tab_accent(tab: TuningTab) -> Color {
    match tab {
        TuningTab::Suspensions => Color::new(0.14, 0.83, 0.93, 1.0),       // Electric Cyan
        TuningTab::GeometryTires => Color::new(0.20, 0.83, 0.60, 1.0),     // Emerald
        TuningTab::TransmissionDiffs => Color::new(0.96, 0.62, 0.07, 1.0), // WRC Amber
        TuningTab::EngineTurbo => Color::new(0.96, 0.27, 0.38, 1.0),       // Racing Red
        TuningTab::BrakesSteering => Color::new(0.54, 0.56, 0.98, 1.0),    // Electric Indigo
        TuningTab::ChassisAero => Color::new(0.24, 0.75, 0.98, 1.0),       // Ice Blue
    }
}

pub(super) fn with_alpha(c: Color, a: f32) -> Color {
    Color::new(c.r, c.g, c.b, a)
}

fn draw_text_right(text: &str, right_x: f32, y: f32, size: f32, color: Color) {
    let w = measure_text(text, None, size as u16, 1.0).width;
    draw_text(text, right_x - w, y, size, color);
}

fn draw_text_centered(text: &str, cx: f32, y: f32, size: f32, color: Color) {
    let w = measure_text(text, None, size as u16, 1.0).width;
    draw_text(text, cx - w * 0.5, y, size, color);
}

fn draw_plot_frame(x: f32, y: f32, w: f32, h: f32, title: &str, badge: Option<&str>, accent: Color) {
    draw_rounded_rect_gradient(
        x,
        y,
        w,
        h,
        7.0,
        COL_PLOT_BG,
        COL_PLOT_BG,
        COL_PLOT_BG_BOT,
        COL_PLOT_BG_BOT,
    );
    draw_rounded_rect_lines(x, y, w, h, 7.0, 1.0, COL_PLOT_BORDER);
    // Top subtle accent indicator pill
    draw_rounded_rect(x + 8.0, y + 6.0, 3.0, 11.0, 1.5, accent);
    draw_text(title, x + 15.0, y + 15.5, 11.5, COL_TEXT_HI);
    if let Some(b) = badge {
        draw_text_right(b, x + w - 8.0, y + 15.5, 10.5, accent);
    }
}

/// Crisp geometric vector icon for each of the 6 tabs.
pub(super) fn draw_tab_icon(tab: TuningTab, cx: f32, cy: f32, r: f32, color: Color) {
    match tab {
        TuningTab::Suspensions => {
            // Coilover spring zig-zag
            let pts = [
                vec2(cx, cy - r),
                vec2(cx - r * 0.55, cy - r * 0.55),
                vec2(cx + r * 0.55, cy - r * 0.18),
                vec2(cx - r * 0.55, cy + r * 0.18),
                vec2(cx + r * 0.55, cy + r * 0.55),
                vec2(cx, cy + r),
            ];
            draw_aa_polyline(&pts, 1.6, color);
            draw_line(cx - r * 0.65, cy - r, cx + r * 0.65, cy - r, 1.6, color);
            draw_line(cx - r * 0.65, cy + r, cx + r * 0.65, cy + r, 1.6, color);
        }
        TuningTab::GeometryTires => {
            // Tilted wheel + camber reference vertical
            draw_line(cx, cy - r * 0.95, cx, cy + r * 0.95, 1.1, with_alpha(color, 0.45));
            let tilt = 0.28_f32;
            let (dx, dy) = (tilt.sin() * r * 0.85, tilt.cos() * r * 0.85);
            draw_line(cx - dx, cy - dy, cx + dx, cy + dy, 3.8, color);
            draw_line(cx - r * 0.85, cy + r * 0.95, cx + r * 0.85, cy + r * 0.95, 1.4, color);
        }
        TuningTab::TransmissionDiffs => {
            // 3-diff H-drivetrain icon
            draw_line(cx - r * 0.72, cy - r * 0.65, cx + r * 0.72, cy - r * 0.65, 1.5, color);
            draw_line(cx - r * 0.72, cy + r * 0.65, cx + r * 0.72, cy + r * 0.65, 1.5, color);
            draw_line(cx, cy - r * 0.65, cx, cy + r * 0.65, 1.6, color);
            draw_circle(cx, cy, r * 0.30, color);
            draw_circle(cx, cy - r * 0.65, r * 0.20, color);
            draw_circle(cx, cy + r * 0.65, r * 0.20, color);
        }
        TuningTab::EngineTurbo => {
            // Turbo snail / dyno curve
            draw_circle_outline(cx - r * 0.08, cy + r * 0.08, r * 0.62, 1.6, color);
            draw_circle(cx - r * 0.08, cy + r * 0.08, r * 0.24, color);
            draw_line(cx - r * 0.08, cy - r * 0.54, cx + r * 0.88, cy - r * 0.54, 1.8, color);
        }
        TuningTab::BrakesSteering => {
            // Brake disc + caliper arc
            draw_circle_outline(cx, cy, r * 0.72, 1.5, with_alpha(color, 0.75));
            draw_circle(cx, cy, r * 0.25, color);
            draw_ring_arc(cx, cy, r * 0.55, r * 0.96, -0.75, 0.75, color);
        }
        TuningTab::ChassisAero => {
            // Aero wing profile + downforce arrow
            let wing = [
                vec2(cx - r * 0.88, cy - r * 0.12),
                vec2(cx + r * 0.15, cy - r * 0.28),
                vec2(cx + r * 0.90, cy - r * 0.62),
                vec2(cx + r * 0.82, cy - r * 0.16),
                vec2(cx - r * 0.78, cy + r * 0.10),
            ];
            draw_aa_polyline(&wing, 1.6, color);
            draw_line(cx, cy + r * 0.15, cx, cy + r * 0.88, 1.5, color);
            draw_line(cx - r * 0.32, cy + r * 0.56, cx, cy + r * 0.90, 1.5, color);
            draw_line(cx + r * 0.32, cy + r * 0.56, cx, cy + r * 0.90, 1.5, color);
        }
    }
}

/// Renders the active tab's bespoke live engineering visualization panel.
/// Returns `true` if interactive graph manipulation (e.g., dragging dyno curve points) modified `state.working`.
#[allow(clippy::too_many_arguments)]
pub(super) fn draw_tab_visualizer(
    state: &mut LiveTuningState,
    car: &Car,
    axles: &Axles,
    x: f32,
    y: f32,
    w: f32,
    h: f32,
    compact: bool,
) -> bool {
    let view_snap = if state.comparing_stock {
        state.stock
    } else {
        state.working
    };
    let stock_snap = state.stock;
    match state.tab {
        TuningTab::Suspensions => {
            draw_suspension_visuals(&view_snap, &stock_snap, car, axles, x, y, w, h, compact);
            false
        }
        TuningTab::GeometryTires => {
            draw_geometry_visuals(&view_snap, &stock_snap, car, axles, x, y, w, h, compact);
            false
        }
        TuningTab::TransmissionDiffs => {
            draw_transmission_visuals(&view_snap, &stock_snap, car, axles, x, y, w, h, compact);
            false
        }
        TuningTab::EngineTurbo => {
            draw_engine_visuals(state, car, x, y, w, h, compact)
        }
        TuningTab::BrakesSteering => {
            draw_brakes_steering_visuals(&view_snap, &stock_snap, car, x, y, w, h, compact);
            false
        }
        TuningTab::ChassisAero => {
            draw_chassis_aero_visuals(&view_snap, &stock_snap, car, axles, x, y, w, h, compact);
            false
        }
    }
}

// ---------------------------------------------------------------------------
// 1. SUSPENSIONS: Damper Force/Velocity Dyno + 4 Live Travel/Stop Bargraphs
// ---------------------------------------------------------------------------
#[allow(clippy::too_many_arguments)]
fn draw_suspension_visuals(
    snap: &LiveTuningSnapshot,
    stock: &LiveTuningSnapshot,
    car: &Car,
    axles: &Axles,
    x: f32,
    y: f32,
    w: f32,
    h: f32,
    compact: bool,
) {
    let accent = tab_accent(TuningTab::Suspensions);
    let rear_col = Color::new(0.96, 0.62, 0.14, 1.0);
    let gap = 8.0;
    let left_w = if compact { w * 0.56 } else { w * 0.58 } - gap * 0.5;
    let right_x = x + left_w + gap;
    let right_w = w - left_w - gap;

    // Left: Damper Force vs Velocity
    draw_plot_frame(
        x,
        y,
        left_w,
        h,
        "AMORTISSEUR F(v)",
        Some("AV Cyan · AR Ambre"),
        accent,
    );
    let px = x + 40.0;
    let py = y + 25.0;
    let pw = (left_w - 50.0).max(40.0);
    let ph = (h - 44.0).max(36.0);
    let v_max = 1.4_f32;
    let f_max = (snap.damper_force_at(0, v_max).abs())
        .max(snap.damper_force_at(0, -v_max).abs())
        .max(snap.damper_force_at(1, v_max).abs())
        .max(snap.damper_force_at(1, -v_max).abs())
        .max(stock.damper_force_at(0, -v_max).abs())
        .max(1500.0)
        * 1.15;

    let to_pt = |v: f32, f: f32| -> Vec2 {
        let nx = ((v + v_max) / (2.0 * v_max)).clamp(0.0, 1.0);
        let ny = 0.5 - (f / (2.0 * f_max)).clamp(-0.5, 0.5);
        vec2(px + nx * pw, py + ny * ph)
    };

    // Grid
    for i in 0..=4 {
        let t = i as f32 / 4.0;
        let gx = px + pw * t;
        let gy = py + ph * t;
        let col = if i == 2 { COL_AXIS } else { COL_GRID };
        draw_line(gx, py, gx, py + ph, 1.0, col);
        draw_line(px, gy, px + pw, gy, 1.0, col);
    }
    draw_text_right(&format!("+{:.1}kN", f_max * 0.001), px - 3.0, py + 8.0, 9.5, COL_TEXT_DIM);
    draw_text_right("0", px - 3.0, py + ph * 0.5 + 3.0, 9.5, COL_TEXT_DIM);
    draw_text_right(&format!("-{:.1}kN", f_max * 0.001), px - 3.0, py + ph + 1.0, 9.5, COL_TEXT_DIM);
    draw_text("Dét. -1.4", px, py + ph + 12.0, 9.5, COL_TEXT_DIM);
    draw_text_centered("0 m/s", px + pw * 0.5, py + ph + 12.0, 9.5, COL_TEXT_DIM);
    draw_text_right("Comp. +1.4", px + pw, py + ph + 12.0, 9.5, COL_TEXT_DIM);

    // Stock ghost curves (Front)
    let samples = 48;
    let mut stock_pts = Vec::with_capacity(samples + 1);
    for i in 0..=samples {
        let v = -v_max + 2.0 * v_max * (i as f32 / samples as f32);
        stock_pts.push(to_pt(v, stock.damper_force_at(0, v)));
    }
    draw_aa_polyline(&stock_pts, 1.2, COL_STOCK_GHOST);

    // Active Rear then Front curves
    for (axle, col) in [(1usize, rear_col), (0usize, accent)] {
        let mut pts = Vec::with_capacity(samples + 1);
        for i in 0..=samples {
            let v = -v_max + 2.0 * v_max * (i as f32 / samples as f32);
            pts.push(to_pt(v, snap.damper_force_at(axle, v)));
        }
        draw_aa_polyline(&pts, 2.0, col);
        // Knee markers
        let kc = snap.axles[axle].compression_knee_mps;
        let kr = -snap.axles[axle].rebound_knee_mps;
        let pc = to_pt(kc, snap.damper_force_at(axle, kc));
        let pr = to_pt(kr, snap.damper_force_at(axle, kr));
        draw_circle(pc.x, pc.y, 2.6, with_alpha(col, 0.85));
        draw_circle(pr.x, pr.y, 2.6, with_alpha(col, 0.85));
    }

    // Live operating dots from car suspension_contacts
    for i in 0..4 {
        let c = car.suspension_contacts[i];
        let pt = to_pt(c.damper_speed, c.damper_shaft_force);
        let col = if i < 2 { accent } else { rear_col };
        draw_circle(pt.x, pt.y, 4.5, with_alpha(col, 0.30));
        draw_circle(pt.x, pt.y, 2.5, COL_TEXT_HI);
    }

    // Right: 4 Live Wheel Travel & Bump-Stop Saturation Bargraphs
    draw_plot_frame(
        right_x,
        y,
        right_w,
        h,
        "DÉBATTEMENT LIVE",
        Some(&format!("H {:+.0}mm", snap.ride_height_mm)),
        accent,
    );
    let inner_x = right_x + 10.0;
    let inner_y = y + 24.0;
    let inner_w = (right_w - 20.0).max(40.0);
    let inner_h = (h - 42.0).max(36.0);
    let col_w = inner_w / 4.0;
    let bar_w = (col_w * 0.44).clamp(10.0, 26.0);
    let labels = ["AVG", "AVD", "ARG", "ARD"];

    for i in 0..4 {
        let axle = i / 2;
        let cx = inner_x + col_w * (i as f32 + 0.5);
        let bx = cx - bar_w * 0.5;
        let a = snap.axles[axle];
        let total = (a.bump_mm + a.droop_mm).max(10.0);
        let travel_mm = car.wheels[i].travel * 1000.0;
        let static_mm = axles.wheels[i].static_travel * 1000.0;

        // Track background
        draw_rounded_rect(bx, inner_y, bar_w, inner_h, 3.0, Color::new(0.08, 0.11, 0.16, 0.95));

        // Hydraulic stop zone (top) & rubber bump stop zone (very top)
        let hyd_h = (a.hydraulic_window_mm / total * inner_h).clamp(2.0, inner_h * 0.45);
        let rub_h = (a.bump_rubber_window_mm / total * inner_h).clamp(2.0, inner_h * 0.35);
        let top_h = (a.top_out_window_mm / total * inner_h).clamp(2.0, inner_h * 0.35);
        draw_rectangle(bx + 1.0, inner_y + 1.0, bar_w - 2.0, hyd_h, Color::new(0.95, 0.62, 0.10, 0.22));
        draw_rectangle(bx + 1.0, inner_y + 1.0, bar_w - 2.0, rub_h, Color::new(0.96, 0.26, 0.32, 0.34));
        draw_rectangle(
            bx + 1.0,
            inner_y + inner_h - top_h - 1.0,
            bar_w - 2.0,
            top_h,
            Color::new(0.30, 0.55, 0.96, 0.24),
        );

        // Travel position (bump = top, droop = bottom)
        let frac = ((travel_mm + a.droop_mm) / total).clamp(0.0, 1.0);
        let static_frac = ((static_mm + a.droop_mm) / total).clamp(0.0, 1.0);
        let static_y = inner_y + inner_h * (1.0 - static_frac);
        let cur_y = inner_y + inner_h * (1.0 - frac);

        let contact = car.suspension_contacts[i];
        let stop_hit = contact.bump_stop_force > 50.0 || contact.hard_limit_force > 50.0;
        let fill_col = if stop_hit {
            Color::new(0.98, 0.28, 0.32, 0.92)
        } else if i < 2 {
            accent
        } else {
            rear_col
        };

        let y_top = cur_y.min(static_y);
        let y_bot = cur_y.max(static_y);
        draw_rounded_rect(
            bx + 2.0,
            y_top,
            bar_w - 4.0,
            (y_bot - y_top).max(3.0),
            2.0,
            with_alpha(fill_col, 0.85),
        );
        // Static line
        draw_line(bx - 2.0, static_y, bx + bar_w + 2.0, static_y, 1.2, COL_TEXT_MID);
        // Current travel cursor
        draw_line(bx - 1.0, cur_y, bx + bar_w + 1.0, cur_y, 2.0, COL_TEXT_HI);
        draw_rounded_rect_lines(
            bx,
            inner_y,
            bar_w,
            inner_h,
            3.0,
            1.0,
            if stop_hit {
                Color::new(1.0, 0.32, 0.36, 0.95)
            } else {
                COL_PLOT_BORDER
            },
        );

        draw_text_centered(labels[i], cx, inner_y + inner_h + 12.0, 10.0, COL_TEXT_HI);
        // Numeric mm tag at top of bar if room
        let mm_txt = format!("{:+.0}", travel_mm);
        draw_text_centered(&mm_txt, cx, inner_y + 11.0, 9.0, COL_TEXT_MID);
    }
}

// ---------------------------------------------------------------------------
// 2. GEOMETRY & TIRES: Front/Rear Camber & Toe Schematic + Contact Patch
// ---------------------------------------------------------------------------
#[allow(clippy::too_many_arguments)]
fn draw_geometry_visuals(
    snap: &LiveTuningSnapshot,
    _stock: &LiveTuningSnapshot,
    car: &Car,
    axles: &Axles,
    x: f32,
    y: f32,
    w: f32,
    h: f32,
    compact: bool,
) {
    let accent = tab_accent(TuningTab::GeometryTires);
    let rear_col = Color::new(0.24, 0.78, 0.96, 1.0);
    let gap = 8.0;
    let left_w = if compact { w * 0.56 } else { w * 0.58 } - gap * 0.5;
    let right_x = x + left_w + gap;
    let right_w = w - left_w - gap;

    // Left: Camber (front view) + Toe (top view) split vertically
    draw_plot_frame(
        x,
        y,
        left_w,
        h,
        "GÉOMÉTRIE AV / AR",
        Some("Carrossage · Pince"),
        accent,
    );
    let half_w = (left_w - 20.0) * 0.5;
    let top_h = (h - 32.0) * 0.50;
    let bot_y = y + 24.0 + top_h + 4.0;
    let bot_h = (h - 32.0) - top_h - 4.0;

    for axle in 0..2 {
        let ax = x + 10.0 + axle as f32 * (half_w + 4.0);
        let col = if axle == 0 { accent } else { rear_col };
        let a = snap.axles[axle];
        let cx = ax + half_w * 0.5;

        // Top sub-box: Front-view Camber (exaggerated 4x for clarity)
        let gnd_y = y + 24.0 + top_h - 8.0;
        draw_line(ax + 6.0, gnd_y, ax + half_w - 6.0, gnd_y, 1.2, COL_AXIS);
        let wheel_h = (top_h - 24.0).clamp(18.0, 34.0);
        let wheel_w = (wheel_h * 0.36).clamp(6.0, 12.0);
        let span = (half_w * 0.30).clamp(22.0, 44.0);
        // Axle bar
        draw_line(cx - span, gnd_y - wheel_h * 0.5, cx + span, gnd_y - wheel_h * 0.5, 2.0, with_alpha(col, 0.45));
        for side in [-1.0_f32, 1.0_f32] {
            let wx = cx + side * span;
            let wy = gnd_y - wheel_h * 0.5;
            // Negative camber tilts top inward toward center
            let visual_rad = (-a.camber_deg * 4.0).clamp(-26.0, 26.0).to_radians() * side;
            draw_rotated_box(wx, wy, wheel_w, wheel_h, visual_rad, col, Color::new(0.08, 0.12, 0.16, 0.95));
        }
        draw_text_centered(
            &format!("{} {:+.2}°", if axle == 0 { "AV" } else { "AR" }, a.camber_deg),
            cx,
            y + 35.0,
            10.0,
            col,
        );

        // Bottom sub-box: Top-down Toe (exaggerated 8x)
        let tcy = bot_y + bot_h * 0.52;
        let t_len = (bot_h - 18.0).clamp(16.0, 32.0);
        let t_wid = (t_len * 0.36).clamp(6.0, 11.0);
        draw_line(cx, bot_y + 4.0, cx, bot_y + bot_h - 4.0, 1.0, COL_GRID);
        draw_line(cx - span, tcy, cx + span, tcy, 1.6, with_alpha(col, 0.40));
        for side in [-1.0_f32, 1.0_f32] {
            let wx = cx + side * span;
            // Positive toe-in points front (top) inward toward center
            let visual_rad = (-a.toe_in_deg * 8.0).clamp(-28.0, 28.0).to_radians() * side;
            draw_rotated_box(wx, tcy, t_wid, t_len, visual_rad, col, Color::new(0.08, 0.12, 0.16, 0.95));
        }
        draw_text_centered(
            &format!("Pince {:+.2}°", a.toe_in_deg),
            cx,
            bot_y + bot_h - 1.0,
            9.5,
            COL_TEXT_MID,
        );
    }

    // Right: Live Contact Patch Visualizer
    let radius = axles.chassis.wheel_radius_m[0];
    let profile = snap.footprint_profile();
    let live_load = car.suspension_contacts[0].tire_load.max(axles.wheels[0].static_load);
    let live_comp = if car.suspension_contacts[0].tire_compression > 0.001 {
        car.suspension_contacts[0].tire_compression
    } else {
        0.011
    };
    let camber_rad = snap.axles[0].camber_deg.to_radians();
    let patch_res = Footprint::distributed(profile, radius, live_comp, camber_rad, live_load);
    let badge = patch_res
        .as_ref()
        .map(|(fp, _)| format!("{:.2} bar", fp.pressure_pa * 1e-5))
        .unwrap_or_else(|| "En vol".to_owned());
    draw_plot_frame(
        right_x,
        y,
        right_w,
        h,
        "EMPREINTE PNEU AV",
        Some(&badge),
        accent,
    );

    let cx = right_x + right_w * 0.5;
    let cy = y + 24.0 + (h - 44.0) * 0.5;
    let avail_w = (right_w - 30.0).max(40.0);
    let avail_h = (h - 52.0).max(36.0);

    // Reference tread width outline
    let scale = (avail_w / 0.42).min(avail_h / 0.28);
    let tread_px = (profile.tread_width_m * scale).clamp(24.0, avail_w * 0.85);
    let tread_h_px = (0.24 * scale).clamp(32.0, avail_h * 0.92);
    draw_rounded_rect(
        cx - tread_px * 0.5,
        cy - tread_h_px * 0.5,
        tread_px,
        tread_h_px,
        6.0,
        Color::new(0.07, 0.09, 0.13, 0.92),
    );
    draw_rounded_rect_lines(
        cx - tread_px * 0.5,
        cy - tread_h_px * 0.5,
        tread_px,
        tread_h_px,
        6.0,
        1.0,
        COL_PLOT_BORDER,
    );

    // Draw actual distributed contact patch polygon
    if let Some((fp, shape)) = patch_res {
        let hw = fp.width_m * 0.5 * scale;
        let hl = fp.length_m * 0.5 * scale;
        let lat_off = fp.lateral_offset_m * scale;
        let pts: Vec<Vec2> = shape
            .edge
            .iter()
            .map(|p| vec2(cx + lat_off + p.y * hw, cy - p.x * hl))
            .collect();
        draw_filled_polygon(&pts, with_alpha(accent, 0.32));
        // Inner high-pressure core
        let core: Vec<Vec2> = shape
            .edge
            .iter()
            .map(|p| vec2(cx + fp.pressure_center_m * scale + p.y * hw * 0.55, cy - p.x * hl * 0.55))
            .collect();
        draw_filled_polygon(&core, with_alpha(Color::new(0.98, 0.72, 0.16, 1.0), 0.42));
        let mut outline = pts;
        if let Some(&first) = outline.first() {
            outline.push(first);
        }
        draw_aa_polyline(&outline, 1.8, accent);

        // Tread grooves illustrating rubber_fraction (fewer grooves = slicker)
        let groove_count = ((1.0 - profile.rubber_fraction) * 8.0).round() as i32;
        for g in 0..groove_count.clamp(0, 6) {
            let t = (g as f32 + 1.0) / (groove_count as f32 + 1.0);
            let gx = cx - tread_px * 0.45 + tread_px * 0.90 * t;
            draw_line(
                gx,
                cy - tread_h_px * 0.46,
                gx,
                cy + tread_h_px * 0.46,
                1.4,
                Color::new(0.03, 0.04, 0.06, 0.72),
            );
        }

        // Pressure center crosshair + INT / EXT shoulder indicators
        let pcx = cx + fp.pressure_center_m * scale;
        draw_circle(pcx, cy, 3.0, COL_TEXT_HI);
        draw_text("INT", right_x + 8.0, cy + 3.0, 8.5, COL_TEXT_DIM);
        draw_text_right("EXT", right_x + right_w - 8.0, cy + 3.0, 8.5, COL_TEXT_DIM);

        draw_text_centered(
            &format!(
                "{:.0}x{:.0}mm · {:.0}cm² · {:.0}% gomme",
                fp.width_m * 1000.0,
                fp.length_m * 1000.0,
                fp.area_m2 * 10000.0,
                snap.rubber_fraction_pct
            ),
            cx,
            y + h - 7.0,
            9.5,
            COL_TEXT_MID,
        );
    }
}

fn draw_rotated_box(
    cx: f32,
    cy: f32,
    w: f32,
    h: f32,
    angle: f32,
    border: Color,
    fill: Color,
) {
    let (s, c) = angle.sin_cos();
    let hw = w * 0.5;
    let hh = h * 0.5;
    let rot = |lx: f32, ly: f32| vec2(cx + lx * c - ly * s, cy + lx * s + ly * c);
    let pts = [rot(-hw, -hh), rot(hw, -hh), rot(hw, hh), rot(-hw, hh)];
    draw_filled_polygon(&pts, fill);
    let outline = [pts[0], pts[1], pts[2], pts[3], pts[0]];
    draw_aa_polyline(&outline, 1.6, border);
}

// ---------------------------------------------------------------------------
// 3. TRANSMISSION & DIFFS: Gear Cascade (RPM vs km/h) + Animated 3-Diff Schematic
// ---------------------------------------------------------------------------
#[allow(clippy::too_many_arguments)]
fn draw_transmission_visuals(
    snap: &LiveTuningSnapshot,
    stock: &LiveTuningSnapshot,
    car: &Car,
    axles: &Axles,
    x: f32,
    y: f32,
    w: f32,
    h: f32,
    compact: bool,
) {
    let accent = tab_accent(TuningTab::TransmissionDiffs);
    let gap = 8.0;
    let left_w = if compact { w * 0.60 } else { w * 0.62 } - gap * 0.5;
    let right_x = x + left_w + gap;
    let right_w = w - left_w - gap;

    let vmax = snap.theoretical_vmax_kmh(axles);
    draw_plot_frame(
        x,
        y,
        left_w,
        h,
        "CASCADE RAPPORTS",
        Some(&format!("Vmax {:.0} km/h", vmax)),
        accent,
    );

    let px = x + 32.0;
    let py = y + 24.0;
    let pw = (left_w - 42.0).max(40.0);
    let ph = (h - 42.0).max(36.0);
    let max_kmh = vmax.max(stock.theoretical_vmax_kmh(axles)).max(160.0) * 1.06;
    let max_rpm = snap.redline_rpm.max(stock.redline_rpm).max(6500.0) * 1.05;

    let to_pt = |kmh: f32, rpm: f32| -> Vec2 {
        vec2(
            px + (kmh / max_kmh).clamp(0.0, 1.0) * pw,
            py + (1.0 - (rpm / max_rpm).clamp(0.0, 1.0)) * ph,
        )
    };

    // Grid
    for i in 0..=4 {
        let t = i as f32 / 4.0;
        draw_line(px, py + ph * t, px + pw, py + ph * t, 1.0, COL_GRID);
        draw_line(px + pw * t, py, px + pw * t, py + ph, 1.0, COL_GRID);
    }
    // Redline horizontal dashed-like bar
    let rl_y = to_pt(0.0, snap.redline_rpm).y;
    draw_line(px, rl_y, px + pw, rl_y, 1.2, Color::new(0.96, 0.28, 0.34, 0.65));
    draw_text_right(
        &format!("{:.0}k", snap.redline_rpm * 0.001),
        px - 3.0,
        rl_y + 3.0,
        9.0,
        Color::new(0.96, 0.35, 0.40, 0.9),
    );
    draw_text_right("0", px - 3.0, py + ph + 1.0, 9.0, COL_TEXT_DIM);
    draw_text("0", px, py + ph + 12.0, 9.0, COL_TEXT_DIM);
    draw_text_centered(
        &format!("{:.0}", max_kmh * 0.5),
        px + pw * 0.5,
        py + ph + 12.0,
        9.0,
        COL_TEXT_DIM,
    );
    draw_text_right(&format!("{:.0} km/h", max_kmh), px + pw, py + ph + 12.0, 9.0, COL_TEXT_DIM);

    let gear_count = (snap.gear_count as usize).clamp(1, 6);
    let cur_gear = car.powertrain.selected_gear.max(0) as usize;

    // Stock top-gear ghost ray
    let stock_top_v = stock.gear_speed_kmh(gear_count, stock.redline_rpm, axles);
    draw_aa_polyline(
        &[to_pt(0.0, 0.0), to_pt(stock_top_v, stock.redline_rpm)],
        1.1,
        COL_STOCK_GHOST,
    );

    // Sawtooth gear cascade
    let mut cascade_pts = Vec::with_capacity(gear_count * 2 + 1);
    let mut prev_top_kmh = 0.0_f32;
    for g in 1..=gear_count {
        let top_kmh = snap.gear_speed_kmh(g, snap.redline_rpm, axles);
        let start_rpm = if g == 1 {
            snap.idle_rpm
        } else {
            let ratio_drop = snap.gears[g - 1] / snap.gears[g - 2].max(0.01);
            (snap.redline_rpm * ratio_drop).clamp(snap.idle_rpm, snap.redline_rpm)
        };
        let p_start = to_pt(prev_top_kmh, start_rpm);
        let p_end = to_pt(top_kmh, snap.redline_rpm);
        if g == 1 {
            cascade_pts.push(to_pt(0.0, snap.idle_rpm));
        } else {
            cascade_pts.push(p_start);
        }
        cascade_pts.push(p_end);

        // Full faint gear ray from 0
        let ray_col = if cur_gear == g {
            with_alpha(accent, 0.55)
        } else {
            with_alpha(accent, 0.18)
        };
        draw_line(px, py + ph, p_end.x, p_end.y, 1.0, ray_col);
        // Gear number tag at peak
        draw_text_centered(
            &format!("{g}"),
            p_end.x,
            (p_end.y - 4.0).max(py + 9.0),
            9.5,
            if cur_gear == g { COL_TEXT_HI } else { accent },
        );
        prev_top_kmh = top_kmh;
    }
    draw_aa_polyline(&cascade_pts, 2.0, accent);

    // Live operating crosshair (speed vs RPM)
    let live_kmh = car.horizontal_speed() * 3.6;
    let live_rpm = car.powertrain.engine.rpm();
    let live_pt = to_pt(live_kmh, live_rpm);
    draw_circle(live_pt.x, live_pt.y, 5.0, with_alpha(accent, 0.35));
    draw_circle(live_pt.x, live_pt.y, 2.6, COL_TEXT_HI);

    // Right: Animated 3-Differential Drivetrain Schematic
    let layout_str = match snap.drive_layout {
        DriveLayout::Awd => "AWD",
        DriveLayout::Rwd => "RWD",
        DriveLayout::Fwd => "FWD",
    };
    draw_plot_frame(right_x, y, right_w, h, "3 DIFFÉRENTIELS", Some(layout_str), accent);

    let cx = right_x + right_w * 0.5;
    let top_y = y + 40.0;
    let bot_y = y + h - 24.0;
    let mid_y = (top_y + bot_y) * 0.5;
    let track_half = (right_w * 0.32).clamp(24.0, 52.0);
    let front_driven = matches!(snap.drive_layout, DriveLayout::Awd | DriveLayout::Fwd);
    let rear_driven = matches!(snap.drive_layout, DriveLayout::Awd | DriveLayout::Rwd);
    let dim_shaft = Color::new(0.24, 0.29, 0.38, 0.65);

    let front_col = if front_driven { accent } else { dim_shaft };
    let rear_col = if rear_driven {
        Color::new(0.96, 0.42, 0.16, 1.0)
    } else {
        dim_shaft
    };

    // Shafts
    draw_line(cx - track_half, top_y, cx + track_half, top_y, 3.0, front_col);
    draw_line(cx - track_half, bot_y, cx + track_half, bot_y, 3.0, rear_col);
    draw_line(cx, top_y, cx, mid_y, 3.2, if front_driven { accent } else { dim_shaft });
    draw_line(
        cx,
        mid_y,
        cx,
        bot_y,
        3.2,
        if rear_driven && car.powertrain.rear_connected {
            rear_col
        } else {
            dim_shaft
        },
    );

    // 4 Wheel blocks
    for (wx, wy, driven, col) in [
        (cx - track_half, top_y, front_driven, front_col),
        (cx + track_half, top_y, front_driven, front_col),
        (cx - track_half, bot_y, rear_driven, rear_col),
        (cx + track_half, bot_y, rear_driven, rear_col),
    ] {
        draw_rounded_rect(
            wx - 5.0,
            wy - 10.0,
            10.0,
            20.0,
            3.0,
            if driven {
                with_alpha(col, 0.35)
            } else {
                Color::new(0.10, 0.13, 0.18, 0.9)
            },
        );
        draw_rounded_rect_lines(wx - 5.0, wy - 10.0, 10.0, 20.0, 3.0, 1.3, col);
    }

    // Front Diff node
    let f_lock = (car.powertrain.diff_torque[1].abs() / 160.0).clamp(0.0, 1.0);
    draw_circle(cx, top_y, 8.5, Color::new(0.07, 0.10, 0.15, 1.0));
    draw_ring_arc(
        cx,
        top_y,
        5.5,
        8.8,
        -std::f32::consts::FRAC_PI_2,
        -std::f32::consts::FRAC_PI_2 + std::f32::consts::TAU * (0.15 + 0.85 * f_lock),
        front_col,
    );
    draw_text_centered(&format!("AV {:.0}Nm", snap.axle_diff[0][0]), cx, top_y - 12.0, 8.5, front_col);

    // Centre Diff node with hydraulic pressure ring
    let c_press = if snap.drive_layout == DriveLayout::Awd {
        car.powertrain.centre_pressure.clamp(0.0, 1.0).max(snap.centre_base_pressure)
    } else {
        0.0
    };
    draw_circle(cx, mid_y, 16.5, Color::new(0.055, 0.08, 0.125, 1.0));
    draw_circle_outline(cx, mid_y, 15.8, 1.2, COL_PLOT_BORDER);
    if c_press > 0.01 {
        draw_ring_arc(
            cx,
            mid_y,
            12.8,
            16.2,
            -std::f32::consts::FRAC_PI_2,
            -std::f32::consts::FRAC_PI_2 + std::f32::consts::TAU * c_press,
            accent,
        );
    }
    let split_txt = match snap.drive_layout {
        DriveLayout::Awd => format!("{:.0}/{:.0}", snap.front_power_share_pct, 100.0 - snap.front_power_share_pct),
        DriveLayout::Fwd => "100/0".to_owned(),
        DriveLayout::Rwd => "0/100".to_owned(),
    };
    draw_text_centered(&split_txt, cx, mid_y + 3.0, 8.5, COL_TEXT_HI);

    // Rear Diff node
    let r_lock = (car.powertrain.diff_torque[2].abs() / 160.0).clamp(0.0, 1.0);
    draw_circle(cx, bot_y, 8.5, Color::new(0.07, 0.10, 0.15, 1.0));
    draw_ring_arc(
        cx,
        bot_y,
        5.5,
        8.8,
        -std::f32::consts::FRAC_PI_2,
        -std::f32::consts::FRAC_PI_2 + std::f32::consts::TAU * (0.15 + 0.85 * r_lock),
        rear_col,
    );
    draw_text_centered(&format!("AR {:.0}Nm", snap.axle_diff[1][0]), cx, bot_y + 18.0, 8.5, rear_col);
}

// ---------------------------------------------------------------------------
// 4. ENGINE & TURBO: Interactive Dyno (N·m + ch) + Live Boost Arc Gauge
// ---------------------------------------------------------------------------
fn draw_engine_visuals(
    state: &mut LiveTuningState,
    car: &Car,
    x: f32,
    y: f32,
    w: f32,
    h: f32,
    compact: bool,
) -> bool {
    let accent = tab_accent(TuningTab::EngineTurbo);
    let hp_col = Color::new(0.20, 0.84, 0.96, 1.0);
    let gap = 8.0;
    let gauge_w = if compact { 82.0 } else { 104.0 };
    let dyno_w = (w - gauge_w - gap).max(120.0);
    let gauge_x = x + dyno_w + gap;

    let snap = if state.comparing_stock {
        state.stock
    } else {
        state.working
    };
    let (peak_hp, peak_hp_rpm, peak_tq, peak_tq_rpm) = snap.peak_power_and_torque();
    let badge = format!("{:.0}ch@{:.1}k · {:.0}Nm@{:.1}k", peak_hp, peak_hp_rpm * 0.001, peak_tq, peak_tq_rpm * 0.001);
    draw_plot_frame(x, y, dyno_w, h, "BANC MOTEUR", Some(&badge), accent);

    let px = x + 32.0;
    let py = y + 24.0;
    let pw = (dyno_w - 64.0).max(50.0);
    let ph = (h - 42.0).max(36.0);
    let max_rpm = snap.redline_rpm.max(state.stock.redline_rpm).max(7000.0) * 1.04;
    let (stock_hp, _, stock_tq, _) = state.stock.peak_power_and_torque();
    let max_tq = peak_tq.max(stock_tq).max(350.0) * 1.16;
    let max_hp = peak_hp.max(stock_hp).max(220.0) * 1.16;

    let to_tq = |rpm: f32, tq: f32| -> Vec2 {
        vec2(
            px + (rpm / max_rpm).clamp(0.0, 1.0) * pw,
            py + (1.0 - (tq / max_tq).clamp(0.0, 1.0)) * ph,
        )
    };
    let to_hp = |rpm: f32, hp: f32| -> Vec2 {
        vec2(
            px + (rpm / max_rpm).clamp(0.0, 1.0) * pw,
            py + (1.0 - (hp / max_hp).clamp(0.0, 1.0)) * ph,
        )
    };

    // Grid
    for i in 0..=4 {
        let t = i as f32 / 4.0;
        draw_line(px, py + ph * t, px + pw, py + ph * t, 1.0, COL_GRID);
        draw_line(px + pw * t, py, px + pw * t, py + ph, 1.0, COL_GRID);
    }
    draw_text_right(&format!("{:.0}", max_tq), px - 3.0, py + 8.0, 9.0, accent);
    draw_text_right("Nm", px - 3.0, py + ph + 1.0, 9.0, accent);
    draw_text(&format!("{:.0}", max_hp), px + pw + 3.0, py + 8.0, 9.0, hp_col);
    draw_text("ch", px + pw + 3.0, py + ph + 1.0, 9.0, hp_col);
    draw_text("0", px, py + ph + 12.0, 9.0, COL_TEXT_DIM);
    draw_text_centered(
        &format!("{:.0}", max_rpm * 0.5),
        px + pw * 0.5,
        py + ph + 12.0,
        9.0,
        COL_TEXT_DIM,
    );
    draw_text_right(&format!("{:.0} tr/m", max_rpm), px + pw, py + ph + 12.0, 9.0, COL_TEXT_DIM);

    // Sample Stock ghost curves
    let samples = 64;
    let stock_curve = state.stock.effective_torque_curve();
    let active_curve = snap.effective_torque_curve();
    let mut stock_tq_pts = Vec::with_capacity(samples + 1);
    let mut tq_pts = Vec::with_capacity(samples + 1);
    let mut hp_pts = Vec::with_capacity(samples + 1);
    for i in 0..=samples {
        let rpm = (i as f32 / samples as f32) * snap.redline_rpm;
        let stq = torque_at(&stock_curve, rpm).max(0.0);
        let tq = torque_at(&active_curve, rpm).max(0.0);
        let hp = tq * rpm / 7023.504;
        stock_tq_pts.push(to_tq(rpm, stq));
        tq_pts.push(to_tq(rpm, tq));
        hp_pts.push(to_hp(rpm, hp));
    }

    push_2d_scissor(px - 2.0, py - 2.0, pw + 4.0, ph + 4.0);
    draw_curve_area(&tq_pts, py + ph, with_alpha(accent, 0.22), with_alpha(accent, 0.02));
    draw_curve_area(&hp_pts, py + ph, with_alpha(hp_col, 0.18), with_alpha(hp_col, 0.01));
    draw_aa_polyline(&stock_tq_pts, 1.1, COL_STOCK_GHOST);
    draw_aa_polyline(&hp_pts, 2.0, hp_col);
    draw_aa_polyline(&tq_pts, 2.2, accent);

    // Interactive draggable torque curve nodes (points 1..10) when not in A/B stock compare!
    let (mx, my) = mouse_position();
    let mouse_down = is_mouse_button_down(MouseButton::Left);
    let clicked = is_mouse_button_pressed(MouseButton::Left);
    let mut changed = false;
    if !mouse_down {
        state.ui.dragging_dyno_node = None;
    }
    let view_scale = (snap.torque_multiplier_pct * 0.01).max(0.1);
    let edit_scale = (state.working.torque_multiplier_pct * 0.01).max(0.1);
    for idx in 1..TORQUE_CURVE_POINTS {
        let rpm = snap.base_torque_nm[idx][0];
        let eff_tq = snap.base_torque_nm[idx][1] * view_scale;
        let pt = to_tq(rpm, eff_tq);
        let hovered = !state.comparing_stock && (vec2(mx, my).distance(pt) <= 8.0);
        if hovered && clicked {
            state.ui.dragging_dyno_node = Some(idx);
        }
        let is_drag = state.ui.dragging_dyno_node == Some(idx);
        if is_drag && mouse_down && !state.comparing_stock {
            let norm_y = (1.0 - (my - py) / ph.max(1.0)).clamp(0.0, 1.0);
            let new_eff_tq = norm_y * max_tq;
            let new_base = (new_eff_tq / edit_scale).clamp(0.0, 1200.0);
            if (new_base - state.working.base_torque_nm[idx][1]).abs() > 0.5 {
                state.working.base_torque_nm[idx][1] = new_base.round();
                changed = true;
            }
        }
        let r = if is_drag { 4.8 } else if hovered { 4.2 } else { 2.8 };
        if hovered || is_drag {
            draw_circle(pt.x, pt.y, r + 3.0, with_alpha(accent, 0.30));
            state.ui.hovered_tooltip = Some("Glisser les points rouges directement sur la courbe pour sculpter le couple à chaque régime.");
        }
        draw_circle(pt.x, pt.y, r, if is_drag || hovered { COL_TEXT_HI } else { accent });
    }

    // Live RPM cursor
    let live_rpm = car.powertrain.engine.rpm();
    let rx = to_tq(live_rpm, 0.0).x;
    draw_line(rx, py, rx, py + ph, 1.2, Color::new(1.0, 1.0, 1.0, 0.55));
    let live_tq = torque_at(&active_curve, live_rpm).max(0.0);
    let lp = to_tq(live_rpm, live_tq);
    draw_circle(lp.x, lp.y, 3.2, COL_TEXT_HI);
    pop_2d_scissor();

    // Right: Live Boost Arc Gauge
    draw_plot_frame(
        gauge_x,
        y,
        gauge_w,
        h,
        "TURBO",
        Some(if snap.turbo { "ON" } else { "ATMO" }),
        accent,
    );
    let gcx = gauge_x + gauge_w * 0.5;
    let gcy = y + 24.0 + (h - 36.0) * 0.52;
    let gr = ((gauge_w * 0.38).min((h - 46.0) * 0.48)).clamp(18.0, 36.0);
    let start = 135.0_f32.to_radians();
    let sweep = 270.0_f32.to_radians();
    draw_ring_arc(gcx, gcy, gr - 6.0, gr, start, start + sweep, Color::new(0.14, 0.18, 0.25, 0.95));
    let boost = if snap.turbo {
        car.powertrain.engine.boost.clamp(0.0, 1.0)
    } else {
        0.0
    };
    if boost > 0.01 {
        let boost_col = if boost > 0.85 {
            accent
        } else {
            Color::new(0.96, 0.65, 0.14, 1.0)
        };
        draw_ring_arc(gcx, gcy, gr - 6.0, gr, start, start + sweep * boost, boost_col);
    }
    let bar_val = if snap.turbo { boost * 2.0 } else { 0.0 };
    draw_text_centered(&format!("{bar_val:.2}"), gcx, gcy + 3.0, 13.0, COL_TEXT_HI);
    draw_text_centered("BAR", gcx, gcy + 14.0, 9.0, COL_TEXT_DIM);
    draw_text_centered(
        &format!("Spool {:.0}ms", snap.turbo_spool_s * 1000.0),
        gcx,
        y + h - 7.0,
        9.0,
        COL_TEXT_MID,
    );

    changed
}

// ---------------------------------------------------------------------------
// 5. BRAKES & STEERING: Brake Balance Car + Steering Step Response Curve
// ---------------------------------------------------------------------------
#[allow(clippy::too_many_arguments)]
fn draw_brakes_steering_visuals(
    snap: &LiveTuningSnapshot,
    stock: &LiveTuningSnapshot,
    car: &Car,
    x: f32,
    y: f32,
    w: f32,
    h: f32,
    compact: bool,
) {
    let accent = tab_accent(TuningTab::BrakesSteering);
    let hot_red = Color::new(0.98, 0.34, 0.24, 1.0);
    let gap = 8.0;
    let left_w = if compact { w * 0.46 } else { w * 0.48 } - gap * 0.5;
    let right_x = x + left_w + gap;
    let right_w = w - left_w - gap;

    // Left: Brake Balance Diagram
    let f_pct = snap.front_brake_share_pct;
    let r_pct = 100.0 - f_pct;
    draw_plot_frame(
        x,
        y,
        left_w,
        h,
        "BALANCE FREINS",
        Some(&format!("{f_pct:.0}/{r_pct:.0}%")),
        accent,
    );

    let cx = x + left_w * 0.5;
    let top_y = y + 36.0;
    let bot_y = y + h - 46.0;
    let track_half = (left_w * 0.28).clamp(22.0, 44.0);
    let pedal = car.powertrain.service_brake_pedal();

    // Car body outline (top-down)
    draw_rounded_rect(
        cx - track_half * 0.80,
        top_y - 8.0,
        track_half * 1.60,
        (bot_y - top_y) + 16.0,
        10.0,
        Color::new(0.08, 0.11, 0.17, 0.90),
    );
    draw_rounded_rect_lines(
        cx - track_half * 0.80,
        top_y - 8.0,
        track_half * 1.60,
        (bot_y - top_y) + 16.0,
        10.0,
        1.2,
        COL_PLOT_BORDER,
    );
    draw_text_centered("AV", cx, top_y + 4.0, 9.0, COL_TEXT_DIM);
    draw_text_centered("AR", cx, bot_y + 2.0, 9.0, COL_TEXT_DIM);

    // 4 Glowing Brake Discs sized & lit by Front/Rear share
    let f_ratio = (f_pct / 100.0).clamp(0.2, 0.9);
    let r_ratio = 1.0 - f_ratio;
    let f_r = 5.5 + f_ratio * 6.5;
    let r_r = 5.5 + r_ratio * 6.5;
    let f_col = Color::new(
        0.55 + 0.45 * f_ratio.max(pedal),
        0.35 - 0.15 * f_ratio,
        0.24,
        0.95,
    );
    let r_col = Color::new(
        0.45 + 0.50 * r_ratio.max(pedal),
        0.38 - 0.12 * r_ratio,
        0.30,
        0.95,
    );
    for (wx, wy, rad, col) in [
        (cx - track_half, top_y, f_r, f_col),
        (cx + track_half, top_y, f_r, f_col),
        (cx - track_half, bot_y, r_r, r_col),
        (cx + track_half, bot_y, r_r, r_col),
    ] {
        draw_circle(wx, wy, rad + 3.0, with_alpha(col, 0.25));
        draw_circle(wx, wy, rad, with_alpha(col, 0.78));
        draw_circle_outline(wx, wy, rad, 1.4, COL_TEXT_HI);
    }

    // Balance bar at bottom
    let bx = x + 12.0;
    let bw = left_w - 24.0;
    let by = y + h - 18.0;
    draw_rounded_rect(bx, by, bw, 8.0, 4.0, Color::new(0.10, 0.14, 0.20, 0.95));
    draw_rounded_rect(bx, by, bw * f_ratio, 8.0, 4.0, hot_red);
    draw_line(bx + bw * 0.5, by - 2.0, bx + bw * 0.5, by + 10.0, 1.0, COL_TEXT_MID);
    draw_text_centered(
        &format!("AV {:.0}Nm · AR {:.0}Nm · FAM {:.0}", snap.brake_torque_nm * f_ratio, snap.brake_torque_nm * r_ratio, snap.handbrake_torque_nm),
        cx,
        by - 4.0,
        8.5,
        COL_TEXT_MID,
    );

    // Right: Steering Step-Response Curve (0..260ms)
    let t90_ms = snap.steering_response_s * std::f32::consts::LN_10 * 1000.0;
    draw_plot_frame(
        right_x,
        y,
        right_w,
        h,
        "RÉPONSE DIRECTION",
        Some(&format!("T90 {:.0}ms", t90_ms)),
        accent,
    );
    let px = right_x + 28.0;
    let py = y + 24.0;
    let pw = (right_w - 38.0).max(40.0);
    let ph = (h - 42.0).max(36.0);
    let t_max_s = 0.26_f32;

    for i in 0..=4 {
        let t = i as f32 / 4.0;
        draw_line(px, py + ph * t, px + pw, py + ph * t, 1.0, COL_GRID);
        draw_line(px + pw * t, py, px + pw * t, py + ph, 1.0, COL_GRID);
    }
    draw_text_right("100%", px - 3.0, py + 8.0, 9.0, COL_TEXT_DIM);
    draw_text_right("0%", px - 3.0, py + ph + 1.0, 9.0, COL_TEXT_DIM);
    draw_text("0ms", px, py + ph + 12.0, 9.0, COL_TEXT_DIM);
    draw_text_centered("130ms", px + pw * 0.5, py + ph + 12.0, 9.0, COL_TEXT_DIM);
    draw_text_right("260ms", px + pw, py + ph + 12.0, 9.0, COL_TEXT_DIM);

    let build_step = |tau: f32| -> Vec<Vec2> {
        let steps = 40;
        (0..=steps)
            .map(|i| {
                let ts = t_max_s * (i as f32 / steps as f32);
                let resp = 1.0 - (-ts / tau.max(0.004)).exp();
                vec2(px + (ts / t_max_s) * pw, py + (1.0 - resp) * ph)
            })
            .collect()
    };
    let stock_pts = build_step(stock.steering_response_s);
    let active_pts = build_step(snap.steering_response_s);
    draw_curve_area(&active_pts, py + ph, with_alpha(accent, 0.22), with_alpha(accent, 0.02));
    draw_aa_polyline(&stock_pts, 1.2, COL_STOCK_GHOST);
    draw_aa_polyline(&active_pts, 2.2, accent);

    // 90% marker
    let t90_x = px + ((snap.steering_response_s * std::f32::consts::LN_10) / t_max_s).clamp(0.0, 1.0) * pw;
    let y90 = py + 0.10 * ph;
    draw_line(t90_x, y90, t90_x, py + ph, 1.0, with_alpha(accent, 0.55));
    draw_circle(t90_x, y90, 3.0, COL_TEXT_HI);
}

// ---------------------------------------------------------------------------
// 6. CHASSIS & AERO: WRC Side Silhouette + Live CG + Aero Arrows + kg/ch
// ---------------------------------------------------------------------------
#[allow(clippy::too_many_arguments)]
fn draw_chassis_aero_visuals(
    snap: &LiveTuningSnapshot,
    _stock: &LiveTuningSnapshot,
    car: &Car,
    axles: &Axles,
    x: f32,
    y: f32,
    w: f32,
    h: f32,
    compact: bool,
) {
    let accent = tab_accent(TuningTab::ChassisAero);
    let kg_hp = snap.power_to_weight_kg_per_hp();
    let total_aero = snap.aero_n_at_150_kmh[0] + snap.aero_n_at_150_kmh[1];
    draw_plot_frame(
        x,
        y,
        w,
        h,
        "CHÂSSIS · CG · AÉRO (150 km/h)",
        Some(&format!("{kg_hp:.2} kg/ch · Appui {total_aero:.0}N · CdA {:.2}m²", snap.drag_area_m2)),
        accent,
    );

    let gnd_y = y + h - 22.0;
    let margin_x = if compact { 36.0 } else { 54.0 };
    let rear_x = x + margin_x;
    let front_x = x + w - margin_x;
    let wb_px = (front_x - rear_x).max(80.0);
    let wb_m = (axles.axle_z[0] - axles.axle_z[1]).abs().max(1.8);
    let px_per_m = wb_px / wb_m;

    // Ground plane
    draw_line(x + 14.0, gnd_y, x + w - 14.0, gnd_y, 1.4, COL_AXIS);

    let wheel_r = (0.32 * px_per_m).clamp(11.0, 21.0);
    let body_lift = (snap.ride_height_mm * 0.001 * px_per_m).clamp(-8.0, 8.0);
    let sill_y = gnd_y - wheel_r * 0.65 - body_lift;
    let roof_y = (sill_y - (h - 68.0).clamp(28.0, 46.0)).max(y + 42.0);
    let hood_y = sill_y - (sill_y - roof_y) * 0.52;

    // Sleek WRC Hatchback Silhouette (facing RIGHT: rear on left, front on right)
    let body_pts = [
        vec2(rear_x - wheel_r * 1.15, sill_y),
        vec2(rear_x - wheel_r * 1.25, hood_y - 4.0),
        vec2(rear_x - wheel_r * 0.82, roof_y + 2.0),
        vec2(rear_x + wb_px * 0.44, roof_y),
        vec2(front_x - wb_px * 0.24, hood_y),
        vec2(front_x + wheel_r * 1.25, hood_y + 7.0),
        vec2(front_x + wheel_r * 1.32, sill_y),
    ];
    draw_filled_polygon(&body_pts, Color::new(0.10, 0.16, 0.24, 0.88));
    // Side cabin glass window cutaway for instant WRC hatchback identity
    let glass_pts = [
        vec2(rear_x - wheel_r * 0.65, hood_y - 2.0),
        vec2(rear_x - wheel_r * 0.45, roof_y + 5.0),
        vec2(rear_x + wb_px * 0.40, roof_y + 4.0),
        vec2(front_x - wb_px * 0.27, hood_y - 2.0),
    ];
    draw_filled_polygon(&glass_pts, Color::new(0.22, 0.58, 0.78, 0.24));
    let glass_line = [glass_pts[0], glass_pts[1], glass_pts[2], glass_pts[3], glass_pts[0]];
    draw_aa_polyline(&glass_line, 1.1, with_alpha(accent, 0.45));
    let mut outline = body_pts.to_vec();
    outline.push(body_pts[0]);
    draw_aa_polyline(&outline, 1.8, with_alpha(accent, 0.88));

    // Rear WRC spoiler
    let wing_pts = [
        vec2(rear_x - wheel_r * 1.35, roof_y - 3.0),
        vec2(rear_x - wheel_r * 0.72, roof_y + 2.0),
    ];
    draw_aa_polyline(&wing_pts, 2.8, accent);

    // Wheels
    for wx in [rear_x, front_x] {
        draw_circle(wx, gnd_y - wheel_r, wheel_r, Color::new(0.05, 0.07, 0.10, 1.0));
        draw_circle_outline(wx, gnd_y - wheel_r, wheel_r, 2.2, COL_TEXT_MID);
        draw_circle_outline(wx, gnd_y - wheel_r, wheel_r * 0.52, 1.2, with_alpha(accent, 0.65));
    }

    // Live Center of Gravity crosshair
    let f_share = (snap.front_weight_share_pct * 0.01).clamp(0.2, 0.8);
    let cg_x = rear_x + wb_px * f_share;
    let avg_cg_h = snap.cg_height_m[0] * f_share + snap.cg_height_m[1] * (1.0 - f_share);
    let cg_y = (gnd_y - avg_cg_h * px_per_m - body_lift).clamp(roof_y + 6.0, gnd_y - 8.0);
    let cg_col = Color::new(0.99, 0.88, 0.28, 1.0);
    draw_line(cg_x - 10.0, cg_y, cg_x + 10.0, cg_y, 1.3, cg_col);
    draw_line(cg_x, cg_y - 10.0, cg_x, cg_y + 10.0, 1.3, cg_col);
    draw_circle_outline(cg_x, cg_y, 6.5, 1.6, cg_col);
    draw_circle(cg_x, cg_y, 2.5, cg_col);
    draw_text(
        &format!("CG {:.0}% AV · {:.2}m", snap.front_weight_share_pct, avg_cg_h),
        (cg_x - 42.0).clamp(x + 10.0, x + w - 115.0),
        (cg_y - 11.0).max(y + 30.0),
        9.5,
        cg_col,
    );

    // Front & Rear Aero Downforce Arrows (labels positioned cleanly clear of header)
    let draw_down_arrow = |ax: f32, top: f32, force_n: f32, label: &str, label_right: bool| {
        let len = (10.0 + (force_n / 1200.0).clamp(0.0, 1.0) * 22.0)
            .min((top - (y + 26.0)).max(8.0))
            .max(8.0);
        let y0 = top - len;
        let col = Color::new(0.24, 0.86, 0.98, 0.95);
        draw_line(ax, y0, ax, top, 2.2, col);
        draw_filled_polygon(
            &[vec2(ax, top + 3.0), vec2(ax - 4.5, top - 4.0), vec2(ax + 4.5, top - 4.0)],
            col,
        );
        if label_right {
            draw_text(label, ax + 6.0, y0 + 8.0, 9.0, col);
        } else {
            draw_text_centered(label, ax, (y0 - 3.0).max(y + 30.0), 9.0, col);
        }
    };
    draw_down_arrow(
        front_x + wheel_r * 0.35,
        hood_y - 2.0,
        snap.aero_n_at_150_kmh[0],
        &format!("{:.0}N", snap.aero_n_at_150_kmh[0]),
        false,
    );
    draw_down_arrow(
        rear_x - wheel_r * 0.95,
        roof_y - 4.0,
        snap.aero_n_at_150_kmh[1],
        &format!("{:.0}N", snap.aero_n_at_150_kmh[1]),
        true,
    );

    // Horizontal drag arrow on nose
    let drag_len = (12.0 + snap.drag_area_m2 * 14.0).clamp(14.0, 32.0);
    let drag_y = (hood_y + sill_y) * 0.5;
    let dx1 = (front_x + wheel_r * 1.4).min(x + w - 12.0);
    let dx0 = (dx1 + drag_len).min(x + w - 6.0);
    if dx0 > dx1 + 6.0 {
        let dcol = Color::new(0.96, 0.44, 0.34, 0.90);
        draw_line(dx0, drag_y, dx1, drag_y, 2.0, dcol);
        draw_filled_polygon(
            &[vec2(dx1 - 2.0, drag_y), vec2(dx1 + 4.0, drag_y - 3.5), vec2(dx1 + 4.0, drag_y + 3.5)],
            dcol,
        );
    }

    // Footer live aero load & sprung mass info
    let sprung = snap.mass_kg - 2.0 * (snap.unsprung_kg[0] + snap.unsprung_kg[1]);
    draw_text(
        &format!("Masse susp. {:.0} kg · Non-susp. {:.0}/{:.0} kg", sprung, snap.unsprung_kg[0], snap.unsprung_kg[1]),
        x + 12.0,
        y + h - 6.0,
        9.5,
        COL_TEXT_MID,
    );
    draw_text_right(
        &format!("Appui live: {:.0}/{:.0} N", car.aero_loads[0], car.aero_loads[1]),
        x + w - 12.0,
        y + h - 6.0,
        9.5,
        accent,
    );
    let _ = draw_quad_gradient;
}
