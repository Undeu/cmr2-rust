use crate::gfx::{
    Color, KeyCode, MouseButton, draw_carbon_panel, draw_circle, draw_line, draw_rounded_rect,
    draw_rounded_rect_gradient, draw_rounded_rect_lines, draw_rounded_shadow, draw_text,
    get_char_pressed, get_time, is_key_down, is_key_pressed, is_mouse_button_down,
    is_mouse_button_pressed, measure_text, mouse_position, mouse_wheel, pop_2d_scissor,
    push_2d_scissor, screen_height, screen_width,
};

use super::{
    DockMode, LiveTuningSnapshot, LiveTuningState, TORQUE_CURVE_POINTS, TuningTab,
    visuals::{
        COL_AXIS, COL_PLOT_BG, COL_PLOT_BORDER, COL_TEXT_DIM, COL_TEXT_HI, COL_TEXT_MID,
        draw_tab_icon, draw_tab_visualizer, tab_accent, with_alpha,
    },
};
use crate::drive::{
    Tires,
    physics::Car,
    powertrain::DriveLayout,
    suspension::Axles,
    terrain::Terrain,
};

const COL_PANEL_TOP: Color = Color::new(0.055, 0.072, 0.105, 0.92);
const COL_PANEL_BOT: Color = Color::new(0.032, 0.043, 0.068, 0.95);
const COL_CARD: Color = Color::new(0.075, 0.102, 0.148, 0.86);
const COL_CARD_HOVER: Color = Color::new(0.11, 0.15, 0.22, 0.94);
const COL_AMBER: Color = Color::new(0.98, 0.72, 0.18, 1.0);
const COL_GREEN: Color = Color::new(0.22, 0.86, 0.52, 1.0);
const COL_RED: Color = Color::new(0.96, 0.30, 0.34, 1.0);

#[derive(Clone, Copy)]
enum DeltaStyle {
    Percent,
    Signed { unit: &'static str, decimals: usize },
}

struct SliderSpec {
    id: &'static str,
    label: &'static str,
    unit: &'static str,
    decimals: usize,
    min: f32,
    max: f32,
    step: f32,
    delta: DeltaStyle,
    tooltip: &'static str,
    get: fn(&LiveTuningSnapshot) -> f32,
    set: fn(&mut LiveTuningSnapshot, f32),
}

fn hit(mx: f32, my: f32, x: f32, y: f32, w: f32, h: f32) -> bool {
    mx >= x && mx <= x + w && my >= y && my <= y + h
}

fn draw_text_right(text: &str, right_x: f32, y: f32, size: f32, color: Color) {
    let w = measure_text(text, None, size as u16, 1.0).width;
    draw_text(text, right_x - w, y, size, color);
}

fn draw_text_centered(text: &str, cx: f32, y: f32, size: f32, color: Color) {
    let w = measure_text(text, None, size as u16, 1.0).width;
    draw_text(text, cx - w * 0.5, y, size, color);
}

fn format_num(v: f32, decimals: usize) -> String {
    match decimals {
        0 => format!("{v:.0}"),
        1 => format!("{v:.1}"),
        2 => format!("{v:.2}"),
        _ => format!("{v:.3}"),
    }
}

fn format_delta(val: f32, stock: f32, style: DeltaStyle) -> Option<String> {
    let diff = val - stock;
    if diff.abs() < 1e-3 {
        return None;
    }
    match style {
        DeltaStyle::Percent => {
            if stock.abs() > 1e-4 {
                let pct = (diff / stock.abs()) * 100.0;
                if pct.abs() < 0.3 {
                    None
                } else {
                    Some(format!("{pct:+.0}%"))
                }
            } else {
                Some(format!("{diff:+.1}"))
            }
        }
        DeltaStyle::Signed { unit, decimals } => {
            let threshold = match decimals {
                0 => 0.4,
                1 => 0.04,
                2 => 0.004,
                _ => 0.0005,
            };
            if diff.abs() < threshold {
                None
            } else {
                let s = match decimals {
                    0 => format!("{diff:+.0}"),
                    1 => format!("{diff:+.1}"),
                    2 => format!("{diff:+.2}"),
                    _ => format!("{diff:+.3}"),
                };
                if unit.is_empty() {
                    Some(s)
                } else {
                    Some(format!("{s}{unit}"))
                }
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_pill_button(
    x: f32,
    y: f32,
    w: f32,
    h: f32,
    label: &str,
    active: bool,
    accent: Color,
    mx: f32,
    my: f32,
    clicked: bool,
) -> bool {
    let hovered = hit(mx, my, x, y, w, h);
    let bg_top = if active {
        Color::new(accent.r * 0.32, accent.g * 0.32, accent.b * 0.32, 0.95)
    } else if hovered {
        COL_CARD_HOVER
    } else {
        COL_CARD
    };
    let bg_bot = if active {
        Color::new(accent.r * 0.18, accent.g * 0.18, accent.b * 0.18, 0.95)
    } else {
        Color::new(bg_top.r * 0.80, bg_top.g * 0.80, bg_top.b * 0.80, bg_top.a)
    };
    let border = if active {
        accent
    } else if hovered {
        Color::new(0.45, 0.56, 0.72, 0.90)
    } else {
        COL_PLOT_BORDER
    };
    draw_rounded_rect_gradient(x, y, w, h, 5.0, bg_top, bg_top, bg_bot, bg_bot);
    draw_rounded_rect_lines(x, y, w, h, 5.0, if active { 1.3 } else { 1.0 }, border);
    let txt_col = if active { COL_TEXT_HI } else { COL_TEXT_MID };
    draw_text_centered(label, x + w * 0.5, y + h * 0.5 + 4.0, 10.5, txt_col);
    hovered && clicked
}

#[allow(clippy::too_many_arguments)]
fn draw_kpi_chip(x: f32, y: f32, w: f32, h: f32, label: &str, value: &str, accent: Color) {
    draw_rounded_rect(x, y, w, h, 4.5, Color::new(0.06, 0.085, 0.13, 0.92));
    draw_rounded_rect_lines(x, y, w, h, 4.5, 1.0, with_alpha(accent, 0.38));
    draw_text(label, x + 5.0, y + 10.0, 8.5, COL_TEXT_DIM);
    draw_text_right(value, x + w - 5.0, y + h - 4.0, 10.5, COL_TEXT_HI);
}

fn draw_section_header(x: f32, y: f32, w: f32, title: &str, accent: Color) {
    draw_rounded_rect(x, y + 3.0, 3.0, 11.0, 1.5, accent);
    draw_text(title, x + 8.0, y + 12.5, 10.5, accent);
    let tw = measure_text(title, None, 11, 1.0).width;
    let lx = (x + 14.0 + tw).min(x + w - 4.0);
    if lx < x + w - 8.0 {
        draw_line(lx, y + 9.0, x + w - 2.0, y + 9.0, 1.0, with_alpha(accent, 0.25));
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_slider_row(
    state: &mut LiveTuningState,
    spec: &SliderSpec,
    x: f32,
    y: f32,
    w: f32,
    row_h: f32,
    accent: Color,
    mx: f32,
    my: f32,
    mouse_down: bool,
    clicked: bool,
    right_clicked: bool,
    wheel_y: f32,
    fine: bool,
    now: f64,
    in_viewport: bool,
    compact: bool,
) -> (bool, bool) {
    let view_snap = if state.comparing_stock {
        state.stock
    } else {
        state.working
    };
    let val = (spec.get)(&view_snap);
    let stock_val = (spec.get)(&state.stock);
    let delta_txt = format_delta(val, stock_val, spec.delta);
    let modified = delta_txt.is_some();

    let row_hovered = in_viewport && hit(mx, my, x, y, w, row_h);
    if row_hovered {
        state.ui.hovered_tooltip = Some(spec.tooltip);
    }

    let label_w = if compact { w * 0.37 } else { (w * 0.32).clamp(134.0, 186.0) };
    let val_area_w = if compact { 104.0 } else { 126.0 };
    let delta_pill_w = if compact { 40.0 } else { 46.0 };
    let bar_x = x + label_w + 4.0;
    let bar_w = (w - label_w - val_area_w - 10.0).max(54.0);
    let bar_y = y + (row_h - 10.0) * 0.5;
    let bar_h = 10.0_f32;
    let val_x = bar_x + bar_w + 6.0;

    let track_hovered = in_viewport && hit(mx, my, bar_x - 4.0, y, bar_w + 8.0, row_h);
    let val_hovered = in_viewport && hit(mx, my, val_x - 2.0, y, val_area_w + 2.0, row_h);

    let mut changed = false;
    let mut wheel_consumed = false;

    // Subtle row highlight on hover/drag/edit
    let is_dragging = state.ui.dragging_slider == Some(spec.id);
    let is_editing = state.ui.editing_id == Some(spec.id);
    if row_hovered || is_dragging || is_editing {
        draw_rounded_rect(
            x,
            y + 1.0,
            w,
            row_h - 2.0,
            4.5,
            Color::new(0.11, 0.15, 0.22, if is_dragging || is_editing { 0.72 } else { 0.42 }),
        );
    }

    // Right-click anywhere on row resets to Stock
    if row_hovered && right_clicked && !state.comparing_stock {
        (spec.set)(&mut state.working, stock_val);
        state.ui.dragging_slider = None;
        if is_editing {
            state.ui.editing_id = None;
        }
        changed = true;
    }

    // Double-click detection on slider or value box for exact keyboard entry
    if (track_hovered || val_hovered) && clicked && !state.comparing_stock {
        let is_double = state.ui.last_click_id == Some(spec.id)
            && (now - state.ui.last_click_time) <= 0.34;
        state.ui.last_click_id = Some(spec.id);
        state.ui.last_click_time = now;
        if is_double {
            state.ui.editing_id = Some(spec.id);
            state.ui.editing_buf = format_num((spec.get)(&state.working), spec.decimals);
            state.ui.dragging_slider = None;
            state.ui.editing_preset_name = false;
        } else if track_hovered {
            state.ui.dragging_slider = Some(spec.id);
            state.ui.editing_id = None;
        }
    }

    // Active drag
    if state.ui.dragging_slider == Some(spec.id) && mouse_down && !state.comparing_stock {
        let t = ((mx - bar_x) / bar_w.max(1.0)).clamp(0.0, 1.0);
        let mut nv = spec.min + t * (spec.max - spec.min);
        let step = if fine { spec.step * 0.2 } else { spec.step };
        if step > 0.0 {
            nv = (nv / step).round() * step;
        }
        nv = nv.clamp(spec.min, spec.max);
        if (nv - (spec.get)(&state.working)).abs() > 1e-5 {
            (spec.set)(&mut state.working, nv);
            changed = true;
        }
    }

    // Mouse wheel over slider track or value box
    if (track_hovered || val_hovered) && wheel_y.abs() > 0.01 && !state.comparing_stock {
        let step = if fine { spec.step * 0.25 } else { spec.step };
        let nv = ((spec.get)(&state.working) + wheel_y.signum() * step).clamp(spec.min, spec.max);
        if (nv - (spec.get)(&state.working)).abs() > 1e-5 {
            (spec.set)(&mut state.working, nv);
            changed = true;
        }
        wheel_consumed = true;
    }

    // Keyboard numeric editing for this slider
    if state.ui.editing_id == Some(spec.id) {
        while let Some(ch) = get_char_pressed() {
            if ch.is_ascii_digit() || ch == '.' || ch == ',' || (ch == '-' && state.ui.editing_buf.is_empty()) {
                let normalized = if ch == ',' { '.' } else { ch };
                if state.ui.editing_buf.len() < 12 {
                    state.ui.editing_buf.push(normalized);
                }
            }
        }
        if is_key_pressed(KeyCode::Backspace) {
            state.ui.editing_buf.pop();
        }
        if is_key_pressed(KeyCode::Enter) || is_key_pressed(KeyCode::KpEnter) {
            if let Ok(parsed) = state.ui.editing_buf.trim().parse::<f32>()
                && parsed.is_finite()
            {
                (spec.set)(&mut state.working, parsed.clamp(spec.min, spec.max));
                changed = true;
            }
            state.ui.editing_id = None;
        } else if is_key_pressed(KeyCode::Escape) {
            state.ui.editing_id = None;
        }
    }

    let cur_val = (spec.get)(if state.comparing_stock {
        &state.stock
    } else {
        &state.working
    });
    let norm = ((cur_val - spec.min) / (spec.max - spec.min).max(1e-5)).clamp(0.0, 1.0);
    let stock_norm = ((stock_val - spec.min) / (spec.max - spec.min).max(1e-5)).clamp(0.0, 1.0);

    // Modified dot + Label
    let text_y = y + row_h * 0.5 + 4.0;
    if modified {
        draw_circle(x + 5.5, y + row_h * 0.5, 2.5, COL_AMBER);
    }
    let lbl_col = if is_dragging || is_editing {
        COL_TEXT_HI
    } else if modified {
        Color::new(0.96, 0.94, 0.86, 1.0)
    } else {
        COL_TEXT_MID
    };
    draw_text(spec.label, x + 12.0, text_y, 10.5, lbl_col);

    // Recessed rounded track
    draw_rounded_rect(bar_x, bar_y, bar_w, bar_h, 5.0, Color::new(0.04, 0.06, 0.095, 0.96));
    draw_rounded_rect_lines(bar_x, bar_y, bar_w, bar_h, 5.0, 1.0, COL_PLOT_BORDER);

    // Luminous gradient fill
    let fill_w = (bar_w * norm).max(0.0);
    if fill_w > 2.0 {
        let left_c = with_alpha(accent, 0.42);
        let right_c = if is_dragging {
            Color::new(
                (accent.r * 1.15).min(1.0),
                (accent.g * 1.15).min(1.0),
                (accent.b * 1.15).min(1.0),
                0.96,
            )
        } else {
            with_alpha(accent, 0.88)
        };
        draw_rounded_rect_gradient(
            bar_x + 1.0,
            bar_y + 1.0,
            (fill_w - 2.0).max(2.0),
            bar_h - 2.0,
            4.0,
            left_c,
            right_c,
            right_c,
            left_c,
        );
    }

    // Stock reference tick mark
    let sx = bar_x + bar_w * stock_norm;
    draw_line(sx, bar_y - 2.0, sx, bar_y + bar_h + 2.0, 1.3, Color::new(0.85, 0.90, 0.98, 0.58));

    // Pill thumb
    let tx = (bar_x + bar_w * norm).clamp(bar_x + 4.0, bar_x + bar_w - 4.0);
    if is_dragging || track_hovered {
        draw_circle(tx, bar_y + bar_h * 0.5, 7.5, with_alpha(accent, 0.28));
    }
    draw_rounded_rect(tx - 3.5, bar_y - 2.5, 7.0, bar_h + 5.0, 3.5, COL_TEXT_HI);
    draw_rounded_rect_lines(tx - 3.5, bar_y - 2.5, 7.0, bar_h + 5.0, 3.5, 1.0, accent);

    // Value box or inline numeric editor
    if state.ui.editing_id == Some(spec.id) {
        draw_rounded_rect(val_x, y + 3.0, val_area_w - 2.0, row_h - 6.0, 4.0, Color::new(0.08, 0.13, 0.22, 0.98));
        draw_rounded_rect_lines(val_x, y + 3.0, val_area_w - 2.0, row_h - 6.0, 4.0, 1.3, accent);
        let blink = ((now * 2.5) as i64) % 2 == 0;
        let disp = if blink {
            format!("{}|", state.ui.editing_buf)
        } else {
            state.ui.editing_buf.clone()
        };
        draw_text(&disp, val_x + 5.0, text_y, 10.5, COL_TEXT_HI);
    } else {
        let v_str = if spec.unit.is_empty() {
            format_num(cur_val, spec.decimals)
        } else {
            format!("{} {}", format_num(cur_val, spec.decimals), spec.unit)
        };
        let num_right = val_x + val_area_w - delta_pill_w - 4.0;
        draw_text_right(&v_str, num_right, text_y, 10.0, COL_TEXT_HI);
        let delta_now = format_delta(cur_val, stock_val, spec.delta);
        if let Some(dtxt) = delta_now {
            let dcol = if cur_val > stock_val {
                COL_GREEN
            } else {
                COL_AMBER
            };
            let px = val_x + val_area_w - delta_pill_w;
            draw_rounded_rect(px, y + 4.0, delta_pill_w - 1.0, row_h - 8.0, 3.5, with_alpha(dcol, 0.16));
            draw_rounded_rect_lines(px, y + 4.0, delta_pill_w - 1.0, row_h - 8.0, 3.5, 0.9, with_alpha(dcol, 0.52));
            draw_text_centered(&dtxt, px + (delta_pill_w - 1.0) * 0.5, text_y - 0.5, 9.0, dcol);
        }
    }

    (changed, wheel_consumed)
}

// ---------------------------------------------------------------------------
// PARAMETER CATALOGS FOR ALL 6 TABS
// ---------------------------------------------------------------------------

const SUSP_STD: &[SliderSpec] = &[
    SliderSpec {
        id: "ride_height",
        label: "Hauteur caisse",
        unit: "mm",
        decimals: 0,
        min: -45.0,
        max: 45.0,
        step: 1.0,
        delta: DeltaStyle::Signed { unit: "mm", decimals: 0 },
        tooltip: "Abaisser abaisse le CG et stabilise l'asphalte ; relever protège le châssis sur terre cassante et sauts.",
        get: |s| s.ride_height_mm,
        set: |s, v| s.ride_height_mm = v,
    },
    SliderSpec {
        id: "spring_f",
        label: "Ressorts AV",
        unit: "N/mm",
        decimals: 1,
        min: 12.0,
        max: 140.0,
        step: 1.0,
        delta: DeltaStyle::Percent,
        tooltip: "Plus raide = train avant précis et moins de plongée au freinage, mais rebondit plus sur bosses.",
        get: |s| s.axles[0].spring_n_per_mm,
        set: |s, v| s.axles[0].spring_n_per_mm = v,
    },
    SliderSpec {
        id: "spring_r",
        label: "Ressorts AR",
        unit: "N/mm",
        decimals: 1,
        min: 12.0,
        max: 140.0,
        step: 1.0,
        delta: DeltaStyle::Percent,
        tooltip: "Plus raide = arrière plus joueur et moins de cabrage à l'accélération ; plus souple = meilleure motricité.",
        get: |s| s.axles[1].spring_n_per_mm,
        set: |s, v| s.axles[1].spring_n_per_mm = v,
    },
    SliderSpec {
        id: "comp_f",
        label: "Amort. Comp. AV",
        unit: "N·s/m",
        decimals: 0,
        min: 500.0,
        max: 14000.0,
        step: 100.0,
        delta: DeltaStyle::Percent,
        tooltip: "Freine l'enfoncement de la roue avant. Trop dur = perte d'adhérence sur gravier ; trop mou = talonnage.",
        get: |s| s.axles[0].compression_n_s_per_m,
        set: |s, v| s.axles[0].compression_n_s_per_m = v,
    },
    SliderSpec {
        id: "reb_f",
        label: "Amort. Dét. AV",
        unit: "N·s/m",
        decimals: 0,
        min: 800.0,
        max: 18000.0,
        step: 100.0,
        delta: DeltaStyle::Percent,
        tooltip: "Contrôle le retour de la roue avant. Plus ferme = nez calé à l'accélération, mais risque de 'packing' sur bosses rapprochées.",
        get: |s| s.axles[0].rebound_n_s_per_m,
        set: |s, v| s.axles[0].rebound_n_s_per_m = v,
    },
    SliderSpec {
        id: "comp_r",
        label: "Amort. Comp. AR",
        unit: "N·s/m",
        decimals: 0,
        min: 500.0,
        max: 14000.0,
        step: 100.0,
        delta: DeltaStyle::Percent,
        tooltip: "Freine l'écrasement du train arrière à la remise des gaz et à la réception des bosses.",
        get: |s| s.axles[1].compression_n_s_per_m,
        set: |s, v| s.axles[1].compression_n_s_per_m = v,
    },
    SliderSpec {
        id: "reb_r",
        label: "Amort. Dét. AR",
        unit: "N·s/m",
        decimals: 0,
        min: 800.0,
        max: 18000.0,
        step: 100.0,
        delta: DeltaStyle::Percent,
        tooltip: "Retient le délestage de l'arrière au freinage. Plus ferme stabilise les entrées de virage rapides.",
        get: |s| s.axles[1].rebound_n_s_per_m,
        set: |s, v| s.axles[1].rebound_n_s_per_m = v,
    },
    SliderSpec {
        id: "arb_f",
        label: "Antiroulis AV",
        unit: "Nm/°",
        decimals: 1,
        min: 0.0,
        max: 120.0,
        step: 1.0,
        delta: DeltaStyle::Percent,
        tooltip: "Rigidifier la barre AV limite le roulis et rend la voiture plus sous-vireuse en appui soutenu.",
        get: |s| s.axles[0].arb_nm_per_deg,
        set: |s, v| s.axles[0].arb_nm_per_deg = v,
    },
    SliderSpec {
        id: "arb_r",
        label: "Antiroulis AR",
        unit: "Nm/°",
        decimals: 1,
        min: 0.0,
        max: 120.0,
        step: 1.0,
        delta: DeltaStyle::Percent,
        tooltip: "Rigidifier la barre AR aide la voiture à pivoter (survirage), au prix d'un peu moins de motricité en bosse.",
        get: |s| s.axles[1].arb_nm_per_deg,
        set: |s, v| s.axles[1].arb_nm_per_deg = v,
    },
];

const SUSP_EXPERT: &[SliderSpec] = &[
    SliderSpec {
        id: "bump_f",
        label: "Course Comp. AV",
        unit: "mm",
        decimals: 0,
        min: 45.0,
        max: 200.0,
        step: 2.0,
        delta: DeltaStyle::Signed { unit: "mm", decimals: 0 },
        tooltip: "Débattement maximal avant talonnage sur le train avant.",
        get: |s| s.axles[0].bump_mm,
        set: |s, v| s.axles[0].bump_mm = v,
    },
    SliderSpec {
        id: "droop_f",
        label: "Course Dét. AV",
        unit: "mm",
        decimals: 0,
        min: 45.0,
        max: 200.0,
        step: 2.0,
        delta: DeltaStyle::Signed { unit: "mm", decimals: 0 },
        tooltip: "Débattement maximal en extension de la roue avant (contact au sol sur crêtes).",
        get: |s| s.axles[0].droop_mm,
        set: |s, v| s.axles[0].droop_mm = v,
    },
    SliderSpec {
        id: "bump_r",
        label: "Course Comp. AR",
        unit: "mm",
        decimals: 0,
        min: 45.0,
        max: 200.0,
        step: 2.0,
        delta: DeltaStyle::Signed { unit: "mm", decimals: 0 },
        tooltip: "Débattement maximal en compression sur le train arrière.",
        get: |s| s.axles[1].bump_mm,
        set: |s, v| s.axles[1].bump_mm = v,
    },
    SliderSpec {
        id: "droop_r",
        label: "Course Dét. AR",
        unit: "mm",
        decimals: 0,
        min: 45.0,
        max: 200.0,
        step: 2.0,
        delta: DeltaStyle::Signed { unit: "mm", decimals: 0 },
        tooltip: "Débattement maximal en extension sur le train arrière.",
        get: |s| s.axles[1].droop_mm,
        set: |s, v| s.axles[1].droop_mm = v,
    },
    SliderSpec {
        id: "cknee_f",
        label: "Genou HV Comp AV",
        unit: "m/s",
        decimals: 2,
        min: 0.08,
        max: 1.80,
        step: 0.02,
        delta: DeltaStyle::Percent,
        tooltip: "Vitesse de tige où le clapet haute vitesse s'ouvre en compression AV (absorbe les chocs secs).",
        get: |s| s.axles[0].compression_knee_mps,
        set: |s, v| s.axles[0].compression_knee_mps = v,
    },
    SliderSpec {
        id: "rknee_f",
        label: "Genou HV Dét. AV",
        unit: "m/s",
        decimals: 2,
        min: 0.08,
        max: 1.80,
        step: 0.02,
        delta: DeltaStyle::Percent,
        tooltip: "Vitesse de transition haute vitesse en détente avant.",
        get: |s| s.axles[0].rebound_knee_mps,
        set: |s, v| s.axles[0].rebound_knee_mps = v,
    },
    SliderSpec {
        id: "cknee_r",
        label: "Genou HV Comp AR",
        unit: "m/s",
        decimals: 2,
        min: 0.08,
        max: 1.80,
        step: 0.02,
        delta: DeltaStyle::Percent,
        tooltip: "Vitesse de transition haute vitesse en compression arrière.",
        get: |s| s.axles[1].compression_knee_mps,
        set: |s, v| s.axles[1].compression_knee_mps = v,
    },
    SliderSpec {
        id: "rknee_r",
        label: "Genou HV Dét. AR",
        unit: "m/s",
        decimals: 2,
        min: 0.08,
        max: 1.80,
        step: 0.02,
        delta: DeltaStyle::Percent,
        tooltip: "Vitesse de transition haute vitesse en détente arrière.",
        get: |s| s.axles[1].rebound_knee_mps,
        set: |s, v| s.axles[1].rebound_knee_mps = v,
    },
    SliderSpec {
        id: "hyd_win_f",
        label: "Butée Hyd. Fen. AV",
        unit: "mm",
        decimals: 0,
        min: 4.0,
        max: 70.0,
        step: 1.0,
        delta: DeltaStyle::Signed { unit: "mm", decimals: 0 },
        tooltip: "Zone de fin de course avant où la butée hydraulique freine les gros sauts.",
        get: |s| s.axles[0].hydraulic_window_mm,
        set: |s, v| s.axles[0].hydraulic_window_mm = v,
    },
    SliderSpec {
        id: "hyd_rate_f",
        label: "Butée Hyd. Raid. AV",
        unit: "N·s/m",
        decimals: 0,
        min: 1000.0,
        max: 80000.0,
        step: 500.0,
        delta: DeltaStyle::Percent,
        tooltip: "Force d'amortissement de la butée hydraulique avant à l'atterrissage.",
        get: |s| s.axles[0].hydraulic_n_s_per_m,
        set: |s, v| s.axles[0].hydraulic_n_s_per_m = v,
    },
    SliderSpec {
        id: "hyd_win_r",
        label: "Butée Hyd. Fen. AR",
        unit: "mm",
        decimals: 0,
        min: 4.0,
        max: 70.0,
        step: 1.0,
        delta: DeltaStyle::Signed { unit: "mm", decimals: 0 },
        tooltip: "Zone de fin de course arrière où la butée hydraulique entre en action.",
        get: |s| s.axles[1].hydraulic_window_mm,
        set: |s, v| s.axles[1].hydraulic_window_mm = v,
    },
    SliderSpec {
        id: "hyd_rate_r",
        label: "Butée Hyd. Raid. AR",
        unit: "N·s/m",
        decimals: 0,
        min: 1000.0,
        max: 80000.0,
        step: 500.0,
        delta: DeltaStyle::Percent,
        tooltip: "Force d'amortissement de la butée hydraulique arrière.",
        get: |s| s.axles[1].hydraulic_n_s_per_m,
        set: |s, v| s.axles[1].hydraulic_n_s_per_m = v,
    },
    SliderSpec {
        id: "rub_win_f",
        label: "Caoutchouc Fen. AV",
        unit: "mm",
        decimals: 0,
        min: 4.0,
        max: 50.0,
        step: 1.0,
        delta: DeltaStyle::Signed { unit: "mm", decimals: 0 },
        tooltip: "Hauteur de la butée élastomère progressive en fin de compression avant.",
        get: |s| s.axles[0].bump_rubber_window_mm,
        set: |s, v| s.axles[0].bump_rubber_window_mm = v,
    },
    SliderSpec {
        id: "rub_rate_f",
        label: "Caoutchouc Raid. AV",
        unit: "N/mm²",
        decimals: 1,
        min: 0.5,
        max: 40.0,
        step: 0.5,
        delta: DeltaStyle::Percent,
        tooltip: "Progressivité quadratique de la butée caoutchouc avant.",
        get: |s| s.axles[0].bump_rubber_n_per_mm2,
        set: |s, v| s.axles[0].bump_rubber_n_per_mm2 = v,
    },
    SliderSpec {
        id: "rub_win_r",
        label: "Caoutchouc Fen. AR",
        unit: "mm",
        decimals: 0,
        min: 4.0,
        max: 50.0,
        step: 1.0,
        delta: DeltaStyle::Signed { unit: "mm", decimals: 0 },
        tooltip: "Hauteur de la butée élastomère arrière.",
        get: |s| s.axles[1].bump_rubber_window_mm,
        set: |s, v| s.axles[1].bump_rubber_window_mm = v,
    },
    SliderSpec {
        id: "rub_rate_r",
        label: "Caoutchouc Raid. AR",
        unit: "N/mm²",
        decimals: 1,
        min: 0.5,
        max: 40.0,
        step: 0.5,
        delta: DeltaStyle::Percent,
        tooltip: "Progressivité quadratique de la butée caoutchouc arrière.",
        get: |s| s.axles[1].bump_rubber_n_per_mm2,
        set: |s, v| s.axles[1].bump_rubber_n_per_mm2 = v,
    },
    SliderSpec {
        id: "top_win_f",
        label: "Top-out Fen. AV",
        unit: "mm",
        decimals: 0,
        min: 3.0,
        max: 45.0,
        step: 1.0,
        delta: DeltaStyle::Signed { unit: "mm", decimals: 0 },
        tooltip: "Ressort de fin de détente avant évitant les claquements en délestage brutal.",
        get: |s| s.axles[0].top_out_window_mm,
        set: |s, v| s.axles[0].top_out_window_mm = v,
    },
    SliderSpec {
        id: "top_rate_f",
        label: "Top-out Raid. AV",
        unit: "N/mm²",
        decimals: 1,
        min: 0.5,
        max: 35.0,
        step: 0.5,
        delta: DeltaStyle::Percent,
        tooltip: "Raideur de butée de détente avant.",
        get: |s| s.axles[0].top_out_n_per_mm2,
        set: |s, v| s.axles[0].top_out_n_per_mm2 = v,
    },
    SliderSpec {
        id: "top_win_r",
        label: "Top-out Fen. AR",
        unit: "mm",
        decimals: 0,
        min: 3.0,
        max: 45.0,
        step: 1.0,
        delta: DeltaStyle::Signed { unit: "mm", decimals: 0 },
        tooltip: "Ressort de fin de détente arrière.",
        get: |s| s.axles[1].top_out_window_mm,
        set: |s, v| s.axles[1].top_out_window_mm = v,
    },
    SliderSpec {
        id: "top_rate_r",
        label: "Top-out Raid. AR",
        unit: "N/mm²",
        decimals: 1,
        min: 0.5,
        max: 35.0,
        step: 0.5,
        delta: DeltaStyle::Percent,
        tooltip: "Raideur de butée de détente arrière.",
        get: |s| s.axles[1].top_out_n_per_mm2,
        set: |s, v| s.axles[1].top_out_n_per_mm2 = v,
    },
];

const GEO_STD: &[SliderSpec] = &[
    SliderSpec {
        id: "camber_f",
        label: "Carrossage AV",
        unit: "°",
        decimals: 2,
        min: -6.0,
        max: 2.0,
        step: 0.05,
        delta: DeltaStyle::Signed { unit: "°", decimals: 2 },
        tooltip: "Carrossage négatif = grip latéral accru en virage, léger recul de la motricité en ligne droite (visible en 3D).",
        get: |s| s.axles[0].camber_deg,
        set: |s, v| s.axles[0].camber_deg = v,
    },
    SliderSpec {
        id: "camber_r",
        label: "Carrossage AR",
        unit: "°",
        decimals: 2,
        min: -6.0,
        max: 2.0,
        step: 0.05,
        delta: DeltaStyle::Signed { unit: "°", decimals: 2 },
        tooltip: "Stabilise l'arrière dans les courbes rapides ; moins négatif améliore la traction en sortie d'épingle.",
        get: |s| s.axles[1].camber_deg,
        set: |s, v| s.axles[1].camber_deg = v,
    },
    SliderSpec {
        id: "toe_f",
        label: "Pincement AV",
        unit: "°",
        decimals: 2,
        min: -2.0,
        max: 2.0,
        step: 0.05,
        delta: DeltaStyle::Signed { unit: "°", decimals: 2 },
        tooltip: "Négatif (ouverture) = inscription vive en virage ; positif (pincement) = stabilité en ligne droite (visible en 3D).",
        get: |s| s.axles[0].toe_in_deg,
        set: |s, v| s.axles[0].toe_in_deg = v,
    },
    SliderSpec {
        id: "toe_r",
        label: "Pincement AR",
        unit: "°",
        decimals: 2,
        min: -2.0,
        max: 2.0,
        step: 0.05,
        delta: DeltaStyle::Signed { unit: "°", decimals: 2 },
        tooltip: "Positif (pince) verrouille l'arrière au freinage et à l'accélération ; négatif rend le train arrière très incisif.",
        get: |s| s.axles[1].toe_in_deg,
        set: |s, v| s.axles[1].toe_in_deg = v,
    },
];

const GEO_EXPERT: &[SliderSpec] = &[
    SliderSpec {
        id: "tread_w",
        label: "Largeur bande",
        unit: "mm",
        decimals: 0,
        min: 110.0,
        max: 340.0,
        step: 5.0,
        delta: DeltaStyle::Signed { unit: "mm", decimals: 0 },
        tooltip: "Largeur de bande de roulement. Plus large = empreinte étalée ; plus étroit = pénètre mieux neige et boue.",
        get: |s| s.tread_width_mm,
        set: |s, v| s.tread_width_mm = v,
    },
    SliderSpec {
        id: "crown_drop",
        label: "Bombé pneu",
        unit: "mm",
        decimals: 1,
        min: 2.0,
        max: 18.0,
        step: 0.2,
        delta: DeltaStyle::Signed { unit: "mm", decimals: 1 },
        tooltip: "Courbure transversale de la carcasse. Plus plat = sensibilité au carrossage accrue ; plus bombé = transition douce.",
        get: |s| s.crown_drop_mm,
        set: |s, v| s.crown_drop_mm = v,
    },
    SliderSpec {
        id: "rubber_frac",
        label: "Taux de gomme",
        unit: "%",
        decimals: 0,
        min: 25.0,
        max: 100.0,
        step: 1.0,
        delta: DeltaStyle::Signed { unit: "%", decimals: 0 },
        tooltip: "Proportion gomme/sculptures (land ratio). 90-100% = slick asphalte ; 50-65% = crampons terre/boue.",
        get: |s| s.rubber_fraction_pct,
        set: |s, v| s.rubber_fraction_pct = v,
    },
    SliderSpec {
        id: "tire_ref_load",
        label: "Charge réf. pneu",
        unit: "N",
        decimals: 0,
        min: 1500.0,
        max: 6500.0,
        step: 50.0,
        delta: DeltaStyle::Percent,
        tooltip: "Charge verticale nominale de la carcasse (raideur verticale et sensibilité charge SCTM).",
        get: |s| s.tire_reference_load_n,
        set: |s, v| s.tire_reference_load_n = v,
    },
];

const TRANS_STD: &[SliderSpec] = &[
    SliderSpec {
        id: "final_drive",
        label: "Couple final",
        unit: "",
        decimals: 2,
        min: 2.20,
        max: 8.20,
        step: 0.05,
        delta: DeltaStyle::Percent,
        tooltip: "Plus élevé = boîte plus courte, accélérations explosives mais Vmax réduite.",
        get: |s| s.final_drive,
        set: |s, v| s.final_drive = v,
    },
    SliderSpec {
        id: "power_split",
        label: "Répart. AV (AWD)",
        unit: "%",
        decimals: 0,
        min: 15.0,
        max: 85.0,
        step: 1.0,
        delta: DeltaStyle::Signed { unit: "%", decimals: 0 },
        tooltip: "Part du couple envoyée aux roues avant en AWD. Plus vers l'AR = sorties de virage survireuses.",
        get: |s| s.front_power_share_pct,
        set: |s, v| s.front_power_share_pct = v,
    },
    SliderSpec {
        id: "centre_lock",
        label: "Diff Central Max",
        unit: "Nm",
        decimals: 0,
        min: 0.0,
        max: 500.0,
        step: 5.0,
        delta: DeltaStyle::Percent,
        tooltip: "Couple de blocage maximal du différentiel central actif. Plus fermé = motricité totale, moins d'agilité serrée.",
        get: |s| s.centre_max_lock_nm,
        set: |s, v| s.centre_max_lock_nm = v,
    },
    SliderSpec {
        id: "diff_f_pre",
        label: "Diff AV Précharge",
        unit: "Nm",
        decimals: 0,
        min: 0.0,
        max: 160.0,
        step: 2.0,
        delta: DeltaStyle::Signed { unit: "Nm", decimals: 0 },
        tooltip: "Verrouillage permanent du diff avant. Plus fort = traction en sortie mais direction plus lourde et sous-vireuse.",
        get: |s| s.axle_diff[0][0],
        set: |s, v| s.axle_diff[0][0] = v,
    },
    SliderSpec {
        id: "diff_r_pre",
        label: "Diff AR Précharge",
        unit: "Nm",
        decimals: 0,
        min: 0.0,
        max: 180.0,
        step: 2.0,
        delta: DeltaStyle::Signed { unit: "Nm", decimals: 0 },
        tooltip: "Verrouillage permanent du diff arrière. Plus fort = glisse franche et motricité sur gravier.",
        get: |s| s.axle_diff[1][0],
        set: |s, v| s.axle_diff[1][0] = v,
    },
    SliderSpec {
        id: "gear_1",
        label: "Rapport 1ère",
        unit: "",
        decimals: 2,
        min: 1.50,
        max: 4.80,
        step: 0.02,
        delta: DeltaStyle::Percent,
        tooltip: "Démultiplication de la 1ère vitesse (épingles serrées et départs arrêtés).",
        get: |s| s.gears[0],
        set: |s, v| s.gears[0] = v,
    },
    SliderSpec {
        id: "gear_2",
        label: "Rapport 2ème",
        unit: "",
        decimals: 2,
        min: 1.10,
        max: 3.60,
        step: 0.02,
        delta: DeltaStyle::Percent,
        tooltip: "Démultiplication de la 2ème vitesse.",
        get: |s| s.gears[1],
        set: |s, v| s.gears[1] = v,
    },
    SliderSpec {
        id: "gear_3",
        label: "Rapport 3ème",
        unit: "",
        decimals: 2,
        min: 0.90,
        max: 2.90,
        step: 0.02,
        delta: DeltaStyle::Percent,
        tooltip: "Démultiplication de la 3ème vitesse.",
        get: |s| s.gears[2],
        set: |s, v| s.gears[2] = v,
    },
    SliderSpec {
        id: "gear_4",
        label: "Rapport 4ème",
        unit: "",
        decimals: 2,
        min: 0.75,
        max: 2.40,
        step: 0.02,
        delta: DeltaStyle::Percent,
        tooltip: "Démultiplication de la 4ème vitesse.",
        get: |s| s.gears[3],
        set: |s, v| s.gears[3] = v,
    },
    SliderSpec {
        id: "gear_5",
        label: "Rapport 5ème",
        unit: "",
        decimals: 2,
        min: 0.65,
        max: 2.00,
        step: 0.02,
        delta: DeltaStyle::Percent,
        tooltip: "Démultiplication de la 5ème vitesse.",
        get: |s| s.gears[4],
        set: |s, v| s.gears[4] = v,
    },
    SliderSpec {
        id: "gear_6",
        label: "Rapport 6ème",
        unit: "",
        decimals: 2,
        min: 0.55,
        max: 1.75,
        step: 0.02,
        delta: DeltaStyle::Percent,
        tooltip: "Démultiplication de la 6ème vitesse (détermine la Vmax théorique).",
        get: |s| s.gears[5],
        set: |s, v| s.gears[5] = v,
    },
];

const TRANS_EXPERT: &[SliderSpec] = &[
    SliderSpec {
        id: "primary_ratio",
        label: "Rapport primaire",
        unit: "",
        decimals: 3,
        min: 0.50,
        max: 1.80,
        step: 0.01,
        delta: DeltaStyle::Percent,
        tooltip: "Réduction primaire avant la boîte de vitesses.",
        get: |s| s.primary_ratio,
        set: |s, v| s.primary_ratio = v,
    },
    SliderSpec {
        id: "diff_f_pow",
        label: "Diff AV Rampe Pow",
        unit: "",
        decimals: 2,
        min: 0.0,
        max: 0.90,
        step: 0.02,
        delta: DeltaStyle::Percent,
        tooltip: "Blocage du diff AV sous accélération. Plus haut = traction maximale en sortie, tire le volant vers la corde.",
        get: |s| s.axle_diff[0][1],
        set: |s, v| s.axle_diff[0][1] = v,
    },
    SliderSpec {
        id: "diff_f_coast",
        label: "Diff AV Rampe Coast",
        unit: "",
        decimals: 3,
        min: 0.0,
        max: 0.60,
        step: 0.01,
        delta: DeltaStyle::Percent,
        tooltip: "Blocage du diff AV au lever de pied / freinage. Plus bas = entrée de virage plus libre.",
        get: |s| s.axle_diff[0][2],
        set: |s, v| s.axle_diff[0][2] = v,
    },
    SliderSpec {
        id: "diff_r_pow",
        label: "Diff AR Rampe Pow",
        unit: "",
        decimals: 2,
        min: 0.0,
        max: 0.90,
        step: 0.02,
        delta: DeltaStyle::Percent,
        tooltip: "Blocage du diff AR sous accélération. Plus haut = dérive homogène et motricité sur terre.",
        get: |s| s.axle_diff[1][1],
        set: |s, v| s.axle_diff[1][1] = v,
    },
    SliderSpec {
        id: "diff_r_coast",
        label: "Diff AR Rampe Coast",
        unit: "",
        decimals: 3,
        min: 0.0,
        max: 0.60,
        step: 0.01,
        delta: DeltaStyle::Percent,
        tooltip: "Blocage du diff AR au freinage. Plus haut = stabilité au freinage en ligne.",
        get: |s| s.axle_diff[1][2],
        set: |s, v| s.axle_diff[1][2] = v,
    },
    SliderSpec {
        id: "centre_base",
        label: "Central Press. Base",
        unit: "",
        decimals: 2,
        min: 0.0,
        max: 0.80,
        step: 0.02,
        delta: DeltaStyle::Signed { unit: "", decimals: 2 },
        tooltip: "Pression hydraulique minimale du différentiel central actif au repos.",
        get: |s| s.centre_base_pressure,
        set: |s, v| s.centre_base_pressure = v,
    },
    SliderSpec {
        id: "centre_thr",
        label: "Central Gain Gaz",
        unit: "",
        decimals: 2,
        min: 0.0,
        max: 1.20,
        step: 0.02,
        delta: DeltaStyle::Percent,
        tooltip: "Augmentation du blocage central proportionnelle à la pédale d'accélérateur.",
        get: |s| s.centre_throttle_gain,
        set: |s, v| s.centre_throttle_gain = v,
    },
    SliderSpec {
        id: "centre_brk",
        label: "Central Relâch. Fr.",
        unit: "",
        decimals: 2,
        min: 0.0,
        max: 1.00,
        step: 0.02,
        delta: DeltaStyle::Signed { unit: "", decimals: 2 },
        tooltip: "Ouverture du diff central au freinage pour laisser pivoter la voiture sans bloquer les essieux.",
        get: |s| s.centre_brake_release,
        set: |s, v| s.centre_brake_release = v,
    },
    SliderSpec {
        id: "clutch_cap",
        label: "Embrayage Capacité",
        unit: "Nm",
        decimals: 0,
        min: 250.0,
        max: 1800.0,
        step: 10.0,
        delta: DeltaStyle::Percent,
        tooltip: "Couple transmissible avant patinage et échauffement de l'embrayage.",
        get: |s| s.clutch_capacity_nm,
        set: |s, v| s.clutch_capacity_nm = v,
    },
    SliderSpec {
        id: "shift_time",
        label: "Temps passage",
        unit: "s",
        decimals: 3,
        min: 0.030,
        max: 0.350,
        step: 0.005,
        delta: DeltaStyle::Signed { unit: "s", decimals: 3 },
        tooltip: "Durée totale de coupure lors d'un changement de rapport.",
        get: |s| s.shift_time_s,
        set: |s, v| s.shift_time_s = v,
    },
    SliderSpec {
        id: "reengage_time",
        label: "Réengagement",
        unit: "s",
        decimals: 3,
        min: 0.010,
        max: 0.180,
        step: 0.005,
        delta: DeltaStyle::Signed { unit: "s", decimals: 3 },
        tooltip: "Temps de reprise de couple à la fin du changement de rapport.",
        get: |s| s.reengage_time_s,
        set: |s, v| s.reengage_time_s = v,
    },
];

const ENGINE_STD: &[SliderSpec] = &[
    SliderSpec {
        id: "tq_mult",
        label: "Couple global",
        unit: "%",
        decimals: 0,
        min: 50.0,
        max: 200.0,
        step: 1.0,
        delta: DeltaStyle::Signed { unit: "%", decimals: 0 },
        tooltip: "Multiplicateur global appliqué sur toute la courbe de couple moteur (impacte immédiatement la puissance).",
        get: |s| s.torque_multiplier_pct,
        set: |s, v| s.torque_multiplier_pct = v,
    },
    SliderSpec {
        id: "idle_rpm",
        label: "Régime ralenti",
        unit: "tr/m",
        decimals: 0,
        min: 700.0,
        max: 2400.0,
        step: 25.0,
        delta: DeltaStyle::Signed { unit: "", decimals: 0 },
        tooltip: "Régime minimal maintenu par le régulateur de ralenti.",
        get: |s| s.idle_rpm,
        set: |s, v| s.idle_rpm = v,
    },
    SliderSpec {
        id: "redline_rpm",
        label: "Rupteur",
        unit: "tr/m",
        decimals: 0,
        min: 4800.0,
        max: 10500.0,
        step: 50.0,
        delta: DeltaStyle::Signed { unit: "", decimals: 0 },
        tooltip: "Régime de coupure d'allumage. Repousser le rupteur allonge chaque rapport et la Vmax.",
        get: |s| s.redline_rpm,
        set: |s, v| s.redline_rpm = v,
    },
    SliderSpec {
        id: "turbo_spool",
        label: "Turbo Spool",
        unit: "s",
        decimals: 2,
        min: 0.03,
        max: 0.80,
        step: 0.01,
        delta: DeltaStyle::Signed { unit: "s", decimals: 2 },
        tooltip: "Constante de temps de mise en pression du turbo. Plus bas = réponse instantanée (type anti-lag).",
        get: |s| s.turbo_spool_s,
        set: |s, v| s.turbo_spool_s = v,
    },
    SliderSpec {
        id: "turbo_decay",
        label: "Turbo Décharge",
        unit: "s",
        decimals: 2,
        min: 0.05,
        max: 1.00,
        step: 0.01,
        delta: DeltaStyle::Signed { unit: "s", decimals: 2 },
        tooltip: "Temps de chute de pression au lever de pied. Plus long garde le boost chargé entre deux virages.",
        get: |s| s.turbo_decay_s,
        set: |s, v| s.turbo_decay_s = v,
    },
];

const ENGINE_EXPERT: &[SliderSpec] = &[
    SliderSpec {
        id: "flywheel",
        label: "Inertie volant",
        unit: "kg·m²",
        decimals: 2,
        min: 0.08,
        max: 0.70,
        step: 0.01,
        delta: DeltaStyle::Percent,
        tooltip: "Inertie équipage mobile. Plus légère = montées en régime fulgurantes mais calage/patinage plus nerveux.",
        get: |s| s.flywheel_inertia_kg_m2,
        set: |s, v| s.flywheel_inertia_kg_m2 = v,
    },
];

const BRAKES_STD: &[SliderSpec] = &[
    SliderSpec {
        id: "brake_torque",
        label: "Puiss. freinage",
        unit: "Nm",
        decimals: 0,
        min: 800.0,
        max: 6000.0,
        step: 25.0,
        delta: DeltaStyle::Percent,
        tooltip: "Couple maximal des freins de service. Plus élevé = freinage mordant mais risque de blocage sur gravier/neige.",
        get: |s| s.brake_torque_nm,
        set: |s, v| s.brake_torque_nm = v,
    },
    SliderSpec {
        id: "brake_bias",
        label: "Répart. AV/AR",
        unit: "% AV",
        decimals: 0,
        min: 35.0,
        max: 85.0,
        step: 1.0,
        delta: DeltaStyle::Signed { unit: "%", decimals: 0 },
        tooltip: "Vers l'AV = freinage stable en ligne ; vers l'AR = aide la voiture à pivoter sur les freins.",
        get: |s| s.front_brake_share_pct,
        set: |s, v| s.front_brake_share_pct = v,
    },
    SliderSpec {
        id: "handbrake",
        label: "Frein à main",
        unit: "Nm",
        decimals: 0,
        min: 200.0,
        max: 3500.0,
        step: 25.0,
        delta: DeltaStyle::Percent,
        tooltip: "Couple appliqué aux roues arrière pour déclencher la rotation en épingle.",
        get: |s| s.handbrake_torque_nm,
        set: |s, v| s.handbrake_torque_nm = v,
    },
    SliderSpec {
        id: "steer_resp",
        label: "Réactivité dir.",
        unit: "s",
        decimals: 3,
        min: 0.012,
        max: 0.180,
        step: 0.002,
        delta: DeltaStyle::Percent,
        tooltip: "Constante de temps de la direction. Plus bas = mise en cap ultra-directe ; plus haut = progressif sur bosses.",
        get: |s| s.steering_response_s,
        set: |s, v| s.steering_response_s = v,
    },
    SliderSpec {
        id: "steer_comp",
        label: "Souplesse crém.",
        unit: "×",
        decimals: 2,
        min: 0.20,
        max: 2.20,
        step: 0.05,
        delta: DeltaStyle::Percent,
        tooltip: "Déflexion de la crémaillère sous le couple de rappel de la route (sensibilité aux ornières et auto-alignement).",
        get: |s| s.steering_compliance_scale,
        set: |s, v| s.steering_compliance_scale = v,
    },
];

const CHASSIS_STD: &[SliderSpec] = &[
    SliderSpec {
        id: "mass_kg",
        label: "Masse totale",
        unit: "kg",
        decimals: 0,
        min: 650.0,
        max: 2100.0,
        step: 5.0,
        delta: DeltaStyle::Signed { unit: "kg", decimals: 0 },
        tooltip: "Alléger améliore accélération, freinage et changements de direction (garde-fou masse suspendue actif).",
        get: |s| s.mass_kg,
        set: |s, v| s.mass_kg = v,
    },
    SliderSpec {
        id: "weight_dist",
        label: "Répart. masse AV",
        unit: "%",
        decimals: 1,
        min: 35.0,
        max: 72.0,
        step: 0.5,
        delta: DeltaStyle::Signed { unit: "%", decimals: 1 },
        tooltip: "Déplace le centre de gravité avant/arrière. Plus centré (~50%) = équilibre neutre et pivot rapide.",
        get: |s| s.front_weight_share_pct,
        set: |s, v| s.front_weight_share_pct = v,
    },
    SliderSpec {
        id: "cg_h_f",
        label: "Hauteur CG AV",
        unit: "m",
        decimals: 2,
        min: 0.28,
        max: 0.90,
        step: 0.01,
        delta: DeltaStyle::Signed { unit: "m", decimals: 2 },
        tooltip: "Hauteur du centre de gravité avant : plus bas réduit le transfert de masse et le roulis.",
        get: |s| s.cg_height_m[0],
        set: |s, v| s.cg_height_m[0] = v,
    },
    SliderSpec {
        id: "cg_h_r",
        label: "Hauteur CG AR",
        unit: "m",
        decimals: 2,
        min: 0.28,
        max: 0.90,
        step: 0.01,
        delta: DeltaStyle::Signed { unit: "m", decimals: 2 },
        tooltip: "Hauteur du centre de gravité arrière.",
        get: |s| s.cg_height_m[1],
        set: |s, v| s.cg_height_m[1] = v,
    },
    SliderSpec {
        id: "aero_f",
        label: "Appui AV (150)",
        unit: "N",
        decimals: 0,
        min: 0.0,
        max: 1400.0,
        step: 10.0,
        delta: DeltaStyle::Signed { unit: "N", decimals: 0 },
        tooltip: "Appui aérodynamique avant à 150 km/h. Plante le nez dans les grandes courbes rapides.",
        get: |s| s.aero_n_at_150_kmh[0],
        set: |s, v| s.aero_n_at_150_kmh[0] = v,
    },
    SliderSpec {
        id: "aero_r",
        label: "Appui AR (150)",
        unit: "N",
        decimals: 0,
        min: 0.0,
        max: 1800.0,
        step: 10.0,
        delta: DeltaStyle::Signed { unit: "N", decimals: 0 },
        tooltip: "Appui aileron arrière à 150 km/h. Stabilise l'arrière à haute vitesse et sur les crêtes rapides.",
        get: |s| s.aero_n_at_150_kmh[1],
        set: |s, v| s.aero_n_at_150_kmh[1] = v,
    },
    SliderSpec {
        id: "drag_cda",
        label: "Traînée CdA",
        unit: "m²",
        decimals: 2,
        min: 0.25,
        max: 1.65,
        step: 0.02,
        delta: DeltaStyle::Percent,
        tooltip: "Surface de traînée aérodynamique. Réduire augmente la vitesse de pointe et les reprises au-delà de 130 km/h.",
        get: |s| s.drag_area_m2,
        set: |s, v| s.drag_area_m2 = v,
    },
];

const CHASSIS_EXPERT: &[SliderSpec] = &[
    SliderSpec {
        id: "unsprung_f",
        label: "Masse non-susp AV",
        unit: "kg",
        decimals: 1,
        min: 18.0,
        max: 80.0,
        step: 1.0,
        delta: DeltaStyle::Signed { unit: "kg", decimals: 1 },
        tooltip: "Masse par roue avant (jante, pneu, moyeu, frein). Plus léger = meilleur contact sur tôle ondulée.",
        get: |s| s.unsprung_kg[0],
        set: |s, v| s.unsprung_kg[0] = v,
    },
    SliderSpec {
        id: "unsprung_r",
        label: "Masse non-susp AR",
        unit: "kg",
        decimals: 1,
        min: 18.0,
        max: 80.0,
        step: 1.0,
        delta: DeltaStyle::Signed { unit: "kg", decimals: 1 },
        tooltip: "Masse par roue arrière.",
        get: |s| s.unsprung_kg[1],
        set: |s, v| s.unsprung_kg[1] = v,
    },
    SliderSpec {
        id: "inertia_x",
        label: "Inertie Tangage X",
        unit: "kg·m²",
        decimals: 0,
        min: 400.0,
        max: 3500.0,
        step: 20.0,
        delta: DeltaStyle::Percent,
        tooltip: "Résistance aux mouvements de tangage (plongée/cabrage et sauts).",
        get: |s| s.inertia_kg_m2[0],
        set: |s, v| s.inertia_kg_m2[0] = v,
    },
    SliderSpec {
        id: "inertia_y",
        label: "Inertie Lacet Y",
        unit: "kg·m²",
        decimals: 0,
        min: 450.0,
        max: 4000.0,
        step: 20.0,
        delta: DeltaStyle::Percent,
        tooltip: "Inertie polaire de lacet. Plus basse = voiture ultra-agile en pif-paf ; plus haute = dérive calme.",
        get: |s| s.inertia_kg_m2[1],
        set: |s, v| s.inertia_kg_m2[1] = v,
    },
    SliderSpec {
        id: "inertia_z",
        label: "Inertie Roulis Z",
        unit: "kg·m²",
        decimals: 0,
        min: 180.0,
        max: 1600.0,
        step: 10.0,
        delta: DeltaStyle::Percent,
        tooltip: "Résistance au basculement latéral (prise de roulis en virage).",
        get: |s| s.inertia_kg_m2[2],
        set: |s, v| s.inertia_kg_m2[2] = v,
    },
];

fn tire_short_name(t: Tires) -> &'static str {
    match t {
        Tires::DryTarmac => "Asph. Sec",
        Tires::WetTarmac => "Asph. Pluie",
        Tires::DryGravel => "Terre Sèche",
        Tires::WetGravel => "Terre Hum.",
        Tires::DryMud => "Boue Sèche",
        Tires::WetMud => "Boue Hum.",
        Tires::Snow => "Neige Clout.",
    }
}

#[allow(clippy::too_many_arguments)]
pub(super) fn tick_and_draw(
    state: &mut LiveTuningState,
    spawn: &mut Car,
    car: &mut Car,
    previous_car: &mut Car,
    axles: &mut Axles,
    terrain: &Terrain,
    is_paused: bool,
) -> bool {
    if !state.is_open() {
        return false;
    }

    let sw = screen_width();
    let sh = screen_height();
    let portrait = sw < sh * 0.92;
    let compact = portrait || state.dock == DockMode::Compact || sw < 920.0;

    let margin = 12.0_f32;
    let panel_w = if portrait {
        (sw - 2.0 * margin).clamp(320.0, 620.0)
    } else if state.dock == DockMode::Compact {
        (sw * 0.36).clamp(396.0, 455.0)
    } else {
        (sw * 0.45).clamp(525.0, 608.0).min(sw - 2.0 * margin)
    };
    let panel_h = (sh - 2.0 * margin).clamp(420.0, 900.0);
    let panel_x = if portrait {
        (sw - panel_w) * 0.5
    } else if state.dock == DockMode::Right {
        sw - panel_w - margin
    } else {
        margin
    };
    let panel_y = margin;
    state.ui.panel_rect = [panel_x, panel_y, panel_w, panel_h];

    let (mx, my) = mouse_position();
    let mouse_down = is_mouse_button_down(MouseButton::Left);
    let clicked = is_mouse_button_pressed(MouseButton::Left);
    let right_clicked = is_mouse_button_pressed(MouseButton::Right);
    let (_, wheel_y) = mouse_wheel();
    let fine = is_key_down(KeyCode::LeftShift) || is_key_down(KeyCode::RightShift);
    let now = get_time();

    if !mouse_down {
        state.ui.dragging_slider = None;
        state.ui.dragging_dyno_node = None;
    }

    state.ui.hovered_tooltip = None;
    let accent = tab_accent(state.tab);
    let mut dirty = false;
    let mut force_apply_now = false;

    // -----------------------------------------------------------------------
    // 1. SMOKED CARBON PITWALL CHASSIS + SHADOW + TOP ACCENT GLOW
    // -----------------------------------------------------------------------
    draw_rounded_shadow(
        panel_x,
        panel_y + 3.0,
        panel_w,
        panel_h,
        11.0,
        16.0,
        Color::new(0.0, 0.0, 0.0, 0.62),
    );
    draw_carbon_panel(
        panel_x,
        panel_y,
        panel_w,
        panel_h,
        10.0,
        COL_PANEL_TOP,
        COL_PANEL_BOT,
        0.55,
    );
    draw_rounded_rect_lines(
        panel_x,
        panel_y,
        panel_w,
        panel_h,
        10.0,
        1.25,
        with_alpha(accent, 0.55),
    );
    // Crisp glowing top edge strip colored by active tab
    draw_rounded_rect(
        panel_x + 14.0,
        panel_y + 1.0,
        panel_w - 28.0,
        2.5,
        1.2,
        accent,
    );

    let ix = panel_x + 10.0;
    let iw = panel_w - 20.0;
    let mut y = panel_y + 9.0;

    // -----------------------------------------------------------------------
    // 2. TELEMETRY HEADER BAR (Car + Compact KPI Chips + Close)
    // -----------------------------------------------------------------------
    let view_snap = if state.comparing_stock {
        state.stock
    } else {
        state.working
    };
    let (peak_hp, _, _, _) = view_snap.peak_power_and_torque();
    let kg_hp = view_snap.power_to_weight_kg_per_hp();
    let vmax = view_snap.theoretical_vmax_kmh(axles);
    let layout_lbl = match view_snap.drive_layout {
        DriveLayout::Awd => "AWD",
        DriveLayout::Rwd => "RWD",
        DriveLayout::Fwd => "FWD",
    };

    let close_w = 42.0;
    draw_rounded_rect(ix, y + 2.0, 4.0, 20.0, 2.0, accent);
    draw_text("PITWALL WRC", ix + 9.0, y + 12.0, 12.5, COL_TEXT_HI);
    let subtitle = if state.comparing_stock {
        format!("{} · REF STOCK (A/B)", state.car_name)
    } else if let Some(preset) = &state.active_preset {
        format!("{} · [{preset}]", state.car_name)
    } else {
        state.car_name.clone()
    };
    draw_text(
        &subtitle,
        ix + 9.0,
        y + 23.0,
        9.5,
        if state.comparing_stock { COL_AMBER } else { COL_TEXT_MID },
    );

    if draw_pill_button(
        ix + iw - close_w,
        y + 1.0,
        close_w,
        22.0,
        "F6 ×",
        false,
        COL_RED,
        mx,
        my,
        clicked,
    ) {
        state.toggle_open();
        return true;
    }

    // Compact KPI strip right-aligned before Close button on wide, or second mini-row on compact
    let kpis = [
        ("PUISS", format!("{peak_hp:.0} ch")),
        ("MASSE", format!("{:.0} kg", view_snap.mass_kg)),
        ("RATIO", format!("{kg_hp:.2}")),
        ("VMAX", format!("{vmax:.0}")),
        ("TRANS", layout_lbl.to_owned()),
    ];
    if !compact {
        let chip_w = 56.0;
        let chip_gap = 4.0;
        let total_w = kpis.len() as f32 * chip_w + (kpis.len() - 1) as f32 * chip_gap;
        let mut kx = ix + iw - close_w - 6.0 - total_w;
        for (lbl, val) in &kpis {
            draw_kpi_chip(kx, y, chip_w, 24.0, lbl, val, accent);
            kx += chip_w + chip_gap;
        }
        y += 29.0;
    } else {
        y += 27.0;
        let chip_gap = 4.0;
        let chip_w = (iw - chip_gap * (kpis.len() - 1) as f32) / kpis.len() as f32;
        for (i, (lbl, val)) in kpis.iter().enumerate() {
            draw_kpi_chip(
                ix + i as f32 * (chip_w + chip_gap),
                y,
                chip_w,
                22.0,
                lbl,
                val,
                accent,
            );
        }
        y += 26.0;
    }

    // -----------------------------------------------------------------------
    // 3. MASTER CONTROL BAR (evenly balanced across panel width)
    // -----------------------------------------------------------------------
    let ctrl_h = 22.0;
    let gap = 4.0;
    let staged_pending = state.has_staged_changes();
    let has_apply = !state.live_mode;
    let single_row = !compact && !has_apply;
    if single_row {
        let weights = [0.95_f32, 0.90, 1.00, 1.08, 1.48, 1.02, 1.08];
        let sum_w: f32 = weights.iter().sum();
        let avail = iw - gap * (weights.len() - 1) as f32;
        let ws: [f32; 7] = std::array::from_fn(|i| avail * weights[i] / sum_w);
        let mut cx = ix;
        if draw_pill_button(
            cx, y, ws[0], ctrl_h,
            if state.paused_by_workshop { "Repr." } else { "Pause" },
            state.paused_by_workshop, COL_AMBER, mx, my, clicked,
        ) {
            state.paused_by_workshop = !state.paused_by_workshop;
        }
        if hit(mx, my, cx, y, ws[0], ctrl_h) {
            state.ui.hovered_tooltip = Some("Fige ou reprend la spéciale tout en gardant l'atelier ouvert.");
        }
        cx += ws[0] + gap;

        if draw_pill_button(cx, y, ws[1], ctrl_h, "LIVE", true, COL_GREEN, mx, my, clicked) {
            state.live_mode = false;
        }
        if hit(mx, my, cx, y, ws[1], ctrl_h) {
            state.ui.hovered_tooltip = Some("LIVE : chaque curseur s'applique au tick 120 Hz. Cliquer pour passer en STAGED.");
        }
        cx += ws[1] + gap;

        let ab_lbl = if state.comparing_stock { "A/B:Ref" } else { "A/B:Mod" };
        if draw_pill_button(cx, y, ws[2], ctrl_h, ab_lbl, state.comparing_stock, COL_AMBER, mx, my, clicked) {
            state.comparing_stock = !state.comparing_stock;
            force_apply_now = true;
        }
        if hit(mx, my, cx, y, ws[2], ctrl_h) {
            state.ui.hovered_tooltip = Some("Bascule instantanément entre ton setup modifié et la référence Stock capturée au chargement.");
        }
        cx += ws[2] + gap;

        if draw_pill_button(
            cx, y, ws[3], ctrl_h,
            if state.expert_mode { "Expert" } else { "Standard" },
            state.expert_mode, accent, mx, my, clicked,
        ) {
            state.expert_mode = !state.expert_mode;
            state.ui.scroll_y[state.tab.index()] = 0.0;
        }
        if hit(mx, my, cx, y, ws[3], ctrl_h) {
            state.ui.hovered_tooltip = Some("Standard : réglages essentiels. Expert : tous les paramètres ingénieur.");
        }
        cx += ws[3] + gap;

        let restart_lbl = if state.keep_on_restart { "[x] Restart" } else { "[ ] Restart" };
        if draw_pill_button(cx, y, ws[4], ctrl_h, restart_lbl, state.keep_on_restart, accent, mx, my, clicked) {
            state.keep_on_restart = !state.keep_on_restart;
            if state.keep_on_restart {
                let active = state.active_physics_snapshot();
                active.apply_to_spawn(spawn, axles);
            } else {
                state.stock.apply_to_spawn(spawn, axles);
            }
        }
        if hit(mx, my, cx, y, ws[4], ctrl_h) {
            state.ui.hovered_tooltip = Some("Garder au redémarrage : synchronise la pose de départ pour conserver le setup après Restart (R).");
        }
        cx += ws[4] + gap;

        if draw_pill_button(cx, y, ws[5], ctrl_h, state.dock.label(), state.dock != DockMode::Left, accent, mx, my, clicked) {
            state.dock = state.dock.next();
        }
        if hit(mx, my, cx, y, ws[5], ctrl_h) {
            state.ui.hovered_tooltip = Some("Bascule l'ancrage Gauche / Droite / Compact pour observer la voiture à côté du panneau.");
        }
        cx += ws[5] + gap;

        if draw_pill_button(cx, y, ws[6], ctrl_h, "Presets", state.ui.preset_drawer_open, accent, mx, my, clicked) {
            state.ui.preset_drawer_open = !state.ui.preset_drawer_open;
            if state.ui.preset_drawer_open {
                state.refresh_presets();
            } else {
                state.ui.editing_preset_name = false;
            }
        }
        if hit(mx, my, cx, y, ws[6], ctrl_h) {
            state.ui.hovered_tooltip = Some("Charger/sauver des presets JSON par voiture, remettre Stock, ou exporter vers le format SDK.");
        }
    } else {
        let r1_cols = if has_apply { 5 } else { 4 };
        let r1_w = (iw - gap * (r1_cols - 1) as f32) / r1_cols as f32;
        let mut cx = ix;
        if draw_pill_button(
            cx, y, r1_w, ctrl_h,
            if state.paused_by_workshop { "Repr." } else { "Pause" },
            state.paused_by_workshop, COL_AMBER, mx, my, clicked,
        ) {
            state.paused_by_workshop = !state.paused_by_workshop;
        }
        cx += r1_w + gap;

        if draw_pill_button(
            cx, y, r1_w, ctrl_h,
            if state.live_mode { "LIVE" } else { "STAGED" },
            state.live_mode,
            if state.live_mode { COL_GREEN } else { COL_AMBER },
            mx, my, clicked,
        ) {
            state.live_mode = !state.live_mode;
            if state.live_mode {
                force_apply_now = true;
            }
        }
        cx += r1_w + gap;

        if has_apply {
            if draw_pill_button(cx, y, r1_w, ctrl_h, "Appliquer", staged_pending, COL_GREEN, mx, my, clicked) {
                state.commit_staged(spawn, car, previous_car, axles, terrain, is_paused);
                state.push_toast("Setup appliqué à chaud !", now, true);
            }
            cx += r1_w + gap;
        }

        let ab_lbl = if state.comparing_stock { "A/B:Ref" } else { "A/B:Mod" };
        if draw_pill_button(cx, y, r1_w, ctrl_h, ab_lbl, state.comparing_stock, COL_AMBER, mx, my, clicked) {
            state.comparing_stock = !state.comparing_stock;
            force_apply_now = true;
        }
        cx += r1_w + gap;

        if draw_pill_button(
            cx, y, r1_w, ctrl_h,
            if state.expert_mode { "Expert" } else { "Standard" },
            state.expert_mode, accent, mx, my, clicked,
        ) {
            state.expert_mode = !state.expert_mode;
            state.ui.scroll_y[state.tab.index()] = 0.0;
        }

        y += ctrl_h + 4.0;
        let r2_cols = if portrait { 2 } else { 3 };
        let r2_w = (iw - gap * (r2_cols - 1) as f32) / r2_cols as f32;
        let mut cx2 = ix;
        let restart_lbl = if state.keep_on_restart { "[x] Garder Restart" } else { "[ ] Garder Restart" };
        if draw_pill_button(cx2, y, r2_w, ctrl_h, restart_lbl, state.keep_on_restart, accent, mx, my, clicked) {
            state.keep_on_restart = !state.keep_on_restart;
            if state.keep_on_restart {
                let active = state.active_physics_snapshot();
                active.apply_to_spawn(spawn, axles);
            } else {
                state.stock.apply_to_spawn(spawn, axles);
            }
        }
        cx2 += r2_w + gap;

        if !portrait {
            if draw_pill_button(cx2, y, r2_w, ctrl_h, state.dock.label(), state.dock != DockMode::Left, accent, mx, my, clicked) {
                state.dock = state.dock.next();
            }
            cx2 += r2_w + gap;
        }
        if draw_pill_button(cx2, y, r2_w, ctrl_h, "Presets / SDK", state.ui.preset_drawer_open, accent, mx, my, clicked) {
            state.ui.preset_drawer_open = !state.ui.preset_drawer_open;
            if state.ui.preset_drawer_open {
                state.refresh_presets();
            } else {
                state.ui.editing_preset_name = false;
            }
        }
    }

    y += ctrl_h + 6.0;

    // -----------------------------------------------------------------------
    // 4. 6 COLOR-CODED TAB PILLS WITH VECTOR ICONS + MODIFIED DOTS
    // -----------------------------------------------------------------------
    let tab_gap = 4.0;
    let tab_w = (iw - tab_gap * 5.0) / 6.0;
    let tab_h = 34.0;
    for (i, &tab) in TuningTab::ALL.iter().enumerate() {
        let tx = ix + i as f32 * (tab_w + tab_gap);
        let t_acc = tab_accent(tab);
        let active = state.tab == tab;
        let hovered = hit(mx, my, tx, y, tab_w, tab_h);
        let tab_mod = state.working.tab_modified(&state.stock, tab);

        let bg_top = if active {
            Color::new(t_acc.r * 0.28, t_acc.g * 0.28, t_acc.b * 0.28, 0.96)
        } else if hovered {
            COL_CARD_HOVER
        } else {
            COL_CARD
        };
        let bg_bot = Color::new(bg_top.r * 0.72, bg_top.g * 0.72, bg_top.b * 0.72, bg_top.a);
        draw_rounded_rect_gradient(tx, y, tab_w, tab_h, 6.0, bg_top, bg_top, bg_bot, bg_bot);
        draw_rounded_rect_lines(
            tx,
            y,
            tab_w,
            tab_h,
            6.0,
            if active { 1.4 } else { 1.0 },
            if active { t_acc } else { COL_PLOT_BORDER },
        );
        if active {
            draw_rounded_rect(tx + 8.0, y + tab_h - 3.0, tab_w - 16.0, 2.5, 1.2, t_acc);
        }
        draw_tab_icon(
            tab,
            tx + tab_w * 0.5,
            y + 11.5,
            6.2,
            if active { t_acc } else { COL_TEXT_MID },
        );
        draw_text_centered(
            tab.short_label(),
            tx + tab_w * 0.5,
            y + 28.5,
            9.0,
            if active { COL_TEXT_HI } else { COL_TEXT_MID },
        );
        if tab_mod {
            draw_circle(tx + tab_w - 6.0, y + 6.0, 2.6, COL_AMBER);
        }
        if hovered {
            state.ui.hovered_tooltip = Some(tab.full_label());
            if clicked {
                state.tab = tab;
                state.ui.dragging_slider = None;
                state.ui.editing_id = None;
            }
        }
    }
    y += tab_h + 7.0;

    // -----------------------------------------------------------------------
    // 5. PRESET DRAWER (if open) OR LIVE VISUALIZER + SCROLLABLE PARAMETERS
    // -----------------------------------------------------------------------
    let footer_h = 26.0;
    let body_bottom = panel_y + panel_h - footer_h - 6.0;

    if state.ui.preset_drawer_open {
        let drawer_h = (body_bottom - y).max(160.0);
        let drawer_changed = draw_preset_drawer(
            state,
            ix,
            y,
            iw,
            drawer_h,
            accent,
            mx,
            my,
            clicked,
            now,
        );
        if drawer_changed {
            dirty = true;
            force_apply_now = true;
        }
    } else {
        // Live Visualizer Panel
        let vis_h = (if compact { 134.0_f32 } else { 154.0_f32 }).min((body_bottom - y) * 0.40);
        if draw_tab_visualizer(state, car, axles, ix, y, iw, vis_h, compact) {
            dirty = true;
        }
        y += vis_h + 7.0;

        // Scrollable Parameters Area
        let list_y = y;
        let list_h = (body_bottom - list_y).max(80.0);
        draw_rounded_rect(ix, list_y, iw, list_h, 7.0, Color::new(0.035, 0.048, 0.075, 0.72));
        draw_rounded_rect_lines(ix, list_y, iw, list_h, 7.0, 1.0, COL_PLOT_BORDER);

        let tab_idx = state.tab.index();
        let scroll = state.ui.scroll_y[tab_idx];
        let content_x = ix + 6.0;
        let scrollbar_w = 6.0;
        let content_w = iw - 12.0 - scrollbar_w - 4.0;
        let in_list = hit(mx, my, ix, list_y, iw, list_h);

        push_2d_scissor(ix + 1.0, list_y + 1.0, iw - 2.0, list_h - 2.0);
        let mut cy = list_y + 6.0 - scroll;
        let row_h = 24.0_f32;
        let mut wheel_used_by_slider = false;

        // Tab-specific special controls (toggles / segmented selectors)
        match state.tab {
            TuningTab::GeometryTires => {
                draw_section_header(content_x, cy, content_w, "COMPOSÉ PNEUMATIQUE (7 GOMMES)", accent);
                cy += 18.0;
                // 7 tire compound pills across 2 clean rows (4 + 3)
                let cols_r1 = 4;
                let pill_gap = 4.0;
                let pw1 = (content_w - pill_gap * (cols_r1 - 1) as f32) / cols_r1 as f32;
                let ph = 21.0;
                let active_tires = if state.comparing_stock {
                    state.stock.tires
                } else {
                    state.working.tires
                };
                for (idx, &tire) in Tires::ALL.iter().enumerate() {
                    let row = idx / 4;
                    let col = idx % 4;
                    let cols_in_row = if row == 0 { 4 } else { 3 };
                    let pw = if row == 0 {
                        pw1
                    } else {
                        (content_w - pill_gap * (cols_in_row - 1) as f32) / cols_in_row as f32
                    };
                    let bx = content_x + col as f32 * (pw + pill_gap);
                    let by = cy + row as f32 * (ph + 4.0);
                    let sel = active_tires == tire;
                    let is_stock = state.stock.tires == tire;
                    if draw_pill_button(
                        bx,
                        by,
                        pw,
                        ph,
                        tire_short_name(tire),
                        sel,
                        accent,
                        mx,
                        my,
                        clicked && in_list,
                    ) && !state.comparing_stock
                    {
                        state.working.tires = tire;
                        let fp = crate::drive::footprint::Profile::for_tires(tire);
                        state.working.tread_width_mm = fp.tread_width_m * 1000.0;
                        state.working.rubber_fraction_pct = fp.rubber_fraction * 100.0;
                        dirty = true;
                    }
                    if is_stock && !sel {
                        draw_circle(bx + pw - 5.0, by + 5.0, 2.0, COL_TEXT_DIM);
                    }
                    if in_list && hit(mx, my, bx, by, pw, ph) {
                        state.ui.hovered_tooltip = Some("Change la gomme à chaud (adhérence surface, empreinte de contact et profil sculpture).");
                    }
                }
                cy += ph * 2.0 + 10.0;
            }
            TuningTab::TransmissionDiffs => {
                draw_section_header(content_x, cy, content_w, "ARCHITECTURE TRANSMISSION", accent);
                cy += 18.0;
                let layouts = [
                    (DriveLayout::Awd, "AWD · 4×4 Intégrale"),
                    (DriveLayout::Rwd, "RWD · Propulsion"),
                    (DriveLayout::Fwd, "FWD · Traction"),
                ];
                let pw = (content_w - 8.0) / 3.0;
                let cur_layout = if state.comparing_stock {
                    state.stock.drive_layout
                } else {
                    state.working.drive_layout
                };
                for (i, (lay, lbl)) in layouts.iter().enumerate() {
                    let bx = content_x + i as f32 * (pw + 4.0);
                    let short = if compact {
                        match lay {
                            DriveLayout::Awd => "AWD 4×4",
                            DriveLayout::Rwd => "RWD Prop.",
                            DriveLayout::Fwd => "FWD Tract.",
                        }
                    } else {
                        lbl
                    };
                    if draw_pill_button(
                        bx,
                        cy,
                        pw,
                        22.0,
                        short,
                        cur_layout == *lay,
                        accent,
                        mx,
                        my,
                        clicked && in_list,
                    ) && !state.comparing_stock
                    {
                        state.working.drive_layout = *lay;
                        dirty = true;
                    }
                    if in_list && hit(mx, my, bx, cy, pw, 22.0) {
                        state.ui.hovered_tooltip = Some("Convertit la transmission en AWD, RWD ou FWD à chaud (arbres et différentiels mis à jour).");
                    }
                }
                cy += 28.0;
            }
            TuningTab::EngineTurbo => {
                draw_section_header(content_x, cy, content_w, "SURALIMENTATION TURBO", accent);
                cy += 18.0;
                let cur_turbo = if state.comparing_stock {
                    state.stock.turbo
                } else {
                    state.working.turbo
                };
                let pw = (content_w - 4.0) * 0.5;
                if draw_pill_button(
                    content_x,
                    cy,
                    pw,
                    21.0,
                    "TURBO ACTIVÉ (WRC)",
                    cur_turbo,
                    accent,
                    mx,
                    my,
                    clicked && in_list,
                ) && !state.comparing_stock
                {
                    state.working.turbo = true;
                    dirty = true;
                }
                if draw_pill_button(
                    content_x + pw + 4.0,
                    cy,
                    pw,
                    21.0,
                    "ATMOSPHÉRIQUE (OFF)",
                    !cur_turbo,
                    Color::new(0.32, 0.72, 0.96, 1.0),
                    mx,
                    my,
                    clicked && in_list,
                ) && !state.comparing_stock
                {
                    state.working.turbo = false;
                    dirty = true;
                }
                if in_list && hit(mx, my, content_x, cy, content_w, 21.0) {
                    state.ui.hovered_tooltip = Some("Active ou coupe la suralimentation turbo (supprime le temps de réponse et la courbe de boost).");
                }
                cy += 27.0;
            }
            _ => {}
        }

        // Standard Sliders for current tab
        let (std_title, std_list, exp_title, exp_list): (&str, &[SliderSpec], &str, &[SliderSpec]) =
            match state.tab {
                TuningTab::Suspensions => (
                    "RESSORTS · AMORTISSEURS · ANTIROULIS",
                    SUSP_STD,
                    "COURSES · GENOUX HV · BUTÉES HYD. / CAOUTCHOUC / TOP-OUT",
                    SUSP_EXPERT,
                ),
                TuningTab::GeometryTires => (
                    "CARROSSAGE & PINCEMENT (LIVE 3D)",
                    GEO_STD,
                    "EMPREINTE AU SOL & CARCASSE",
                    GEO_EXPERT,
                ),
                TuningTab::TransmissionDiffs => (
                    "BOÎTE 6 RAPPORTS · COUPLE FINAL · DIFFS",
                    TRANS_STD,
                    "RAMPES POWER/COAST · DIFF CENTRAL ACTIF · EMBRAYAGE",
                    TRANS_EXPERT,
                ),
                TuningTab::EngineTurbo => (
                    "PUISSANCE · RÉGIMES · TURBO",
                    ENGINE_STD,
                    "INERTIE & COURBE DE COUPLE 10 POINTS",
                    ENGINE_EXPERT,
                ),
                TuningTab::BrakesSteering => (
                    "FREINAGE & DIRECTION",
                    BRAKES_STD,
                    "ANALYSE INGÉNIEUR",
                    &[],
                ),
                TuningTab::ChassisAero => (
                    "MASSES · CENTRE DE GRAVITÉ · AÉRO",
                    CHASSIS_STD,
                    "MASSES NON SUSPENDUES & INERTIES 3 AXES",
                    CHASSIS_EXPERT,
                ),
            };

        draw_section_header(content_x, cy, content_w, std_title, accent);
        cy += 17.0;

        for spec in std_list {
            let (c, w_used) = draw_slider_row(
                state,
                spec,
                content_x,
                cy,
                content_w,
                row_h,
                accent,
                mx,
                my,
                mouse_down,
                clicked,
                right_clicked,
                wheel_y,
                fine,
                now,
                in_list,
                compact,
            );
            dirty |= c;
            wheel_used_by_slider |= w_used;
            cy += row_h;
        }

        // Expert Section
        if state.expert_mode {
            cy += 6.0;
            draw_section_header(content_x, cy, content_w, exp_title, COL_AMBER);
            cy += 17.0;

            // Extra boolean toggle for Transmission Expert: Centre Diff Handbrake Disconnect
            if state.tab == TuningTab::TransmissionDiffs {
                let hb_disc = if state.comparing_stock {
                    state.stock.centre_handbrake_disconnect
                } else {
                    state.working.centre_handbrake_disconnect
                };
                let lbl = if hb_disc {
                    "[x] Déconnexion essieu AR au frein à main (WRC)"
                } else {
                    "[ ] Déconnexion essieu AR au frein à main (désactivé)"
                };
                if draw_pill_button(
                    content_x,
                    cy + 1.0,
                    content_w,
                    21.0,
                    lbl,
                    hb_disc,
                    accent,
                    mx,
                    my,
                    clicked && in_list,
                ) && !state.comparing_stock
                {
                    state.working.centre_handbrake_disconnect = !state.working.centre_handbrake_disconnect;
                    dirty = true;
                }
                if in_list && hit(mx, my, content_x, cy, content_w, 22.0) {
                    state.ui.hovered_tooltip = Some("Débraye l'essieu arrière dès qu'on tire le frein à main pour pivoter proprement en épingle.");
                }
                cy += 26.0;
            }

            for spec in exp_list {
                let (c, w_used) = draw_slider_row(
                    state,
                    spec,
                    content_x,
                    cy,
                    content_w,
                    row_h,
                    accent,
                    mx,
                    my,
                    mouse_down,
                    clicked,
                    right_clicked,
                    wheel_y,
                    fine,
                    now,
                    in_list,
                    compact,
                );
                dirty |= c;
                wheel_used_by_slider |= w_used;
                cy += row_h;
            }

            // Engine Expert: 9 editable torque curve points [1..10]
            if state.tab == TuningTab::EngineTurbo {
                const CURVE_IDS: [&str; 9] = [
                    "tq_pt_1", "tq_pt_2", "tq_pt_3", "tq_pt_4", "tq_pt_5",
                    "tq_pt_6", "tq_pt_7", "tq_pt_8", "tq_pt_9",
                ];
                for k in 1..TORQUE_CURVE_POINTS {
                    let rpm = state.working.base_torque_nm[k][0];
                    let lbl = format!("Pt {k} ({rpm:.0} tr/m)");
                    let (c, w_used) = draw_torque_point_slider(
                        state,
                        CURVE_IDS[k - 1],
                        &lbl,
                        k,
                        content_x,
                        cy,
                        content_w,
                        row_h,
                        accent,
                        mx,
                        my,
                        mouse_down,
                        clicked,
                        right_clicked,
                        wheel_y,
                        fine,
                        now,
                        in_list,
                        compact,
                    );
                    dirty |= c;
                    wheel_used_by_slider |= w_used;
                    cy += row_h;
                }
            }

            // Brakes & Steering Expert readout summary card
            if state.tab == TuningTab::BrakesSteering {
                let snap = if state.comparing_stock {
                    state.stock
                } else {
                    state.working
                };
                let f_nm = snap.brake_torque_nm * (snap.front_brake_share_pct * 0.01);
                let r_nm = snap.brake_torque_nm * (1.0 - snap.front_brake_share_pct * 0.01);
                let t90 = snap.steering_response_s * std::f32::consts::LN_10 * 1000.0;
                draw_rounded_rect(content_x, cy + 2.0, content_w, 54.0, 5.0, COL_PLOT_BG);
                draw_rounded_rect_lines(content_x, cy + 2.0, content_w, 54.0, 5.0, 1.0, COL_PLOT_BORDER);
                draw_text(
                    &format!("Couple frein par roue AV : {:.0} Nm · AR : {:.0} Nm", f_nm * 0.5, r_nm * 0.5),
                    content_x + 8.0,
                    cy + 18.0,
                    10.0,
                    COL_TEXT_HI,
                );
                draw_text(
                    &format!("Temps montée 90% direction : {:.0} ms · Braquage live : {:.1}°", t90, car.steering.to_degrees()),
                    content_x + 8.0,
                    cy + 34.0,
                    10.0,
                    COL_TEXT_MID,
                );
                draw_text(
                    &format!("Couple route crémaillère : {:.1} Nm · Course crémaillère : {:.1} mm", car.last_steering_road_torque, car.rack_mm),
                    content_x + 8.0,
                    cy + 49.0,
                    9.5,
                    COL_TEXT_DIM,
                );
                cy += 60.0;
            }
        }

        let content_total_h = (cy + scroll) - list_y + 8.0;
        let max_scroll = (content_total_h - list_h).max(0.0);
        pop_2d_scissor();

        // Scroll wheel over list when not tweaking a slider
        if in_list && !wheel_used_by_slider && wheel_y.abs() > 0.01 {
            state.ui.scroll_y[tab_idx] = (state.ui.scroll_y[tab_idx] - wheel_y * 34.0).clamp(0.0, max_scroll);
        } else {
            state.ui.scroll_y[tab_idx] = state.ui.scroll_y[tab_idx].clamp(0.0, max_scroll);
        }

        // Sleek scrollbar indicator
        if max_scroll > 1.0 {
            let sb_x = ix + iw - scrollbar_w - 4.0;
            let sb_y = list_y + 6.0;
            let sb_h = list_h - 12.0;
            let thumb_h = (sb_h * (list_h / content_total_h)).clamp(22.0, sb_h);
            let thumb_y = sb_y + (sb_h - thumb_h) * (state.ui.scroll_y[tab_idx] / max_scroll);
            draw_rounded_rect(sb_x, sb_y, scrollbar_w, sb_h, 3.0, Color::new(0.08, 0.11, 0.16, 0.8));
            draw_rounded_rect(sb_x, thumb_y, scrollbar_w, thumb_h, 3.0, with_alpha(accent, 0.72));
        }
    }

    // -----------------------------------------------------------------------
    // 6. BOTTOM ENGINEER TOOLTIP / TOAST FOOTER BAR
    // -----------------------------------------------------------------------
    let foot_y = panel_y + panel_h - footer_h - 4.0;
    draw_rounded_rect(ix, foot_y, iw, footer_h, 5.0, Color::new(0.032, 0.044, 0.068, 0.94));
    draw_rounded_rect_lines(ix, foot_y, iw, footer_h, 5.0, 1.0, COL_PLOT_BORDER);

    let mut toast_drawn = false;
    if let Some((msg, until, ok)) = &state.ui.toast {
        if now <= *until {
            let col = if *ok { COL_GREEN } else { COL_RED };
            draw_circle(ix + 10.0, foot_y + footer_h * 0.5, 3.0, col);
            draw_text(msg, ix + 18.0, foot_y + 16.5, 10.0, col);
            toast_drawn = true;
        } else {
            state.ui.toast = None;
        }
    }
    if !toast_drawn {
        let tip = state.ui.hovered_tooltip.unwrap_or(
            "Glisser (+Maj = fin) · Molette = pas · Clic droit = Stock · Double-clic = saisie clavier",
        );
        draw_circle(ix + 10.0, foot_y + footer_h * 0.5, 2.5, accent);
        push_2d_scissor(ix + 15.0, foot_y + 2.0, iw - 20.0, footer_h - 4.0);
        draw_text(tip, ix + 18.0, foot_y + 16.5, 9.5, COL_TEXT_MID);
        pop_2d_scissor();
    }

    // Apply physics changes immediately in LIVE mode (or on explicit mode/AB toggles)
    if dirty || force_apply_now {
        state.working.sanitize();
        if state.live_mode || force_apply_now {
            state.apply_active_to_sim(spawn, car, previous_car, axles, terrain, is_paused);
        }
    }

    let _ = COL_AXIS;
    hit(mx, my, panel_x, panel_y, panel_w, panel_h)
}

#[allow(clippy::too_many_arguments)]
fn draw_torque_point_slider(
    state: &mut LiveTuningState,
    id: &'static str,
    label: &str,
    idx: usize,
    x: f32,
    y: f32,
    w: f32,
    row_h: f32,
    accent: Color,
    mx: f32,
    my: f32,
    mouse_down: bool,
    clicked: bool,
    right_clicked: bool,
    wheel_y: f32,
    fine: bool,
    now: f64,
    in_viewport: bool,
    compact: bool,
) -> (bool, bool) {
    let min = 0.0_f32;
    let max = 1000.0_f32;
    let step = 5.0_f32;
    let val = if state.comparing_stock {
        state.stock.base_torque_nm[idx][1]
    } else {
        state.working.base_torque_nm[idx][1]
    };
    let stock_val = state.stock.base_torque_nm[idx][1];
    let delta_txt = format_delta(val, stock_val, DeltaStyle::Signed { unit: "Nm", decimals: 0 });
    let modified = delta_txt.is_some();

    let row_hovered = in_viewport && hit(mx, my, x, y, w, row_h);
    if row_hovered {
        state.ui.hovered_tooltip = Some("Point de la courbe de couple de base (avant multiplicateur %). Glissable aussi sur le graphe.");
    }

    let label_w = if compact { w * 0.37 } else { (w * 0.32).clamp(134.0, 186.0) };
    let val_area_w = if compact { 104.0 } else { 126.0 };
    let delta_pill_w = if compact { 40.0 } else { 46.0 };
    let bar_x = x + label_w + 4.0;
    let bar_w = (w - label_w - val_area_w - 10.0).max(54.0);
    let bar_y = y + (row_h - 10.0) * 0.5;
    let bar_h = 10.0_f32;
    let val_x = bar_x + bar_w + 6.0;
    let track_hovered = in_viewport && hit(mx, my, bar_x - 4.0, y, bar_w + 8.0, row_h);
    let val_hovered = in_viewport && hit(mx, my, val_x - 2.0, y, val_area_w + 2.0, row_h);

    let mut changed = false;
    let mut wheel_consumed = false;
    let is_dragging = state.ui.dragging_slider == Some(id);
    let is_editing = state.ui.editing_id == Some(id);

    if row_hovered || is_dragging || is_editing {
        draw_rounded_rect(x, y + 1.0, w, row_h - 2.0, 4.5, Color::new(0.11, 0.15, 0.22, 0.45));
    }
    if row_hovered && right_clicked && !state.comparing_stock {
        state.working.base_torque_nm[idx][1] = stock_val;
        changed = true;
    }
    if (track_hovered || val_hovered) && clicked && !state.comparing_stock {
        let is_double = state.ui.last_click_id == Some(id) && (now - state.ui.last_click_time) <= 0.34;
        state.ui.last_click_id = Some(id);
        state.ui.last_click_time = now;
        if is_double {
            state.ui.editing_id = Some(id);
            state.ui.editing_buf = format!("{:.0}", state.working.base_torque_nm[idx][1]);
            state.ui.dragging_slider = None;
        } else if track_hovered {
            state.ui.dragging_slider = Some(id);
            state.ui.editing_id = None;
        }
    }
    if state.ui.dragging_slider == Some(id) && mouse_down && !state.comparing_stock {
        let t = ((mx - bar_x) / bar_w.max(1.0)).clamp(0.0, 1.0);
        let st = if fine { 1.0 } else { step };
        let nv = ((min + t * (max - min)) / st).round() * st;
        let nv = nv.clamp(min, max);
        if (nv - state.working.base_torque_nm[idx][1]).abs() > 0.1 {
            state.working.base_torque_nm[idx][1] = nv;
            changed = true;
        }
    }
    if (track_hovered || val_hovered) && wheel_y.abs() > 0.01 && !state.comparing_stock {
        let st = if fine { 1.0 } else { step };
        let nv = (state.working.base_torque_nm[idx][1] + wheel_y.signum() * st).clamp(min, max);
        if (nv - state.working.base_torque_nm[idx][1]).abs() > 0.1 {
            state.working.base_torque_nm[idx][1] = nv;
            changed = true;
        }
        wheel_consumed = true;
    }
    if state.ui.editing_id == Some(id) {
        while let Some(ch) = get_char_pressed() {
            if (ch.is_ascii_digit() || ch == '.') && state.ui.editing_buf.len() < 10 {
                state.ui.editing_buf.push(ch);
            }
        }
        if is_key_pressed(KeyCode::Backspace) {
            state.ui.editing_buf.pop();
        }
        if is_key_pressed(KeyCode::Enter) || is_key_pressed(KeyCode::KpEnter) {
            if let Ok(parsed) = state.ui.editing_buf.trim().parse::<f32>()
                && parsed.is_finite()
            {
                state.working.base_torque_nm[idx][1] = parsed.clamp(min, max);
                changed = true;
            }
            state.ui.editing_id = None;
        } else if is_key_pressed(KeyCode::Escape) {
            state.ui.editing_id = None;
        }
    }

    let cur_val = if state.comparing_stock {
        state.stock.base_torque_nm[idx][1]
    } else {
        state.working.base_torque_nm[idx][1]
    };
    let norm = ((cur_val - min) / (max - min)).clamp(0.0, 1.0);
    let stock_norm = ((stock_val - min) / (max - min)).clamp(0.0, 1.0);
    let text_y = y + row_h * 0.5 + 4.0;
    if modified {
        draw_circle(x + 5.5, y + row_h * 0.5, 2.5, COL_AMBER);
    }
    draw_text(label, x + 12.0, text_y, 10.0, if modified { COL_TEXT_HI } else { COL_TEXT_MID });
    draw_rounded_rect(bar_x, bar_y, bar_w, bar_h, 5.0, Color::new(0.04, 0.06, 0.095, 0.96));
    draw_rounded_rect_lines(bar_x, bar_y, bar_w, bar_h, 5.0, 1.0, COL_PLOT_BORDER);
    let fill_w = (bar_w * norm).max(0.0);
    if fill_w > 2.0 {
        draw_rounded_rect(bar_x + 1.0, bar_y + 1.0, (fill_w - 2.0).max(2.0), bar_h - 2.0, 4.0, with_alpha(accent, 0.80));
    }
    let sx = bar_x + bar_w * stock_norm;
    draw_line(sx, bar_y - 2.0, sx, bar_y + bar_h + 2.0, 1.2, Color::new(0.85, 0.90, 0.98, 0.55));
    let tx = (bar_x + bar_w * norm).clamp(bar_x + 4.0, bar_x + bar_w - 4.0);
    draw_rounded_rect(tx - 3.0, bar_y - 2.0, 6.0, bar_h + 4.0, 3.0, COL_TEXT_HI);

    if state.ui.editing_id == Some(id) {
        draw_rounded_rect(val_x, y + 3.0, val_area_w - 2.0, row_h - 6.0, 4.0, Color::new(0.08, 0.13, 0.22, 0.98));
        draw_rounded_rect_lines(val_x, y + 3.0, val_area_w - 2.0, row_h - 6.0, 4.0, 1.3, accent);
        draw_text(&format!("{}|", state.ui.editing_buf), val_x + 5.0, text_y, 10.5, COL_TEXT_HI);
    } else {
        let v_str = format!("{cur_val:.0} Nm");
        let num_right = val_x + val_area_w - delta_pill_w - 4.0;
        draw_text_right(&v_str, num_right, text_y, 10.0, COL_TEXT_HI);
        if let Some(dtxt) = format_delta(cur_val, stock_val, DeltaStyle::Signed { unit: "", decimals: 0 }) {
            let dcol = if cur_val > stock_val { COL_GREEN } else { COL_AMBER };
            let px = val_x + val_area_w - delta_pill_w;
            draw_rounded_rect(px, y + 4.0, delta_pill_w - 1.0, row_h - 8.0, 3.5, with_alpha(dcol, 0.16));
            draw_rounded_rect_lines(px, y + 4.0, delta_pill_w - 1.0, row_h - 8.0, 3.5, 0.9, with_alpha(dcol, 0.52));
            draw_text_centered(&dtxt, px + (delta_pill_w - 1.0) * 0.5, text_y - 0.5, 9.0, dcol);
        }
    }

    (changed, wheel_consumed)
}

#[allow(clippy::too_many_arguments)]
fn draw_preset_drawer(
    state: &mut LiveTuningState,
    x: f32,
    y: f32,
    w: f32,
    h: f32,
    accent: Color,
    mx: f32,
    my: f32,
    clicked: bool,
    now: f64,
) -> bool {
    draw_rounded_rect(x, y, w, h, 7.0, COL_PLOT_BG);
    draw_rounded_rect_lines(x, y, w, h, 7.0, 1.2, with_alpha(accent, 0.6));

    let ix = x + 10.0;
    let iw = w - 20.0;
    let mut cy = y + 10.0;
    let mut changed = false;

    draw_section_header(ix, cy, iw, &format!("PRESETS JSON · {}", state.car_id.to_uppercase()), accent);
    cy += 20.0;

    // Preset name input + Save + Export SDK
    let input_w = (iw - 178.0).max(110.0);
    let input_hovered = hit(mx, my, ix, cy, input_w, 24.0);
    if input_hovered && clicked {
        state.ui.editing_preset_name = true;
        state.ui.editing_id = None;
    } else if clicked && !input_hovered {
        state.ui.editing_preset_name = false;
    }
    if state.ui.editing_preset_name {
        while let Some(ch) = get_char_pressed() {
            if (ch.is_ascii_alphanumeric() || ch == '-' || ch == '_' || ch == ' ')
                && state.ui.preset_name_buf.len() < 28
            {
                state.ui.preset_name_buf.push(ch);
            }
        }
        if is_key_pressed(KeyCode::Backspace) {
            state.ui.preset_name_buf.pop();
        }
        if is_key_pressed(KeyCode::Escape) {
            state.ui.editing_preset_name = false;
        }
    }

    draw_rounded_rect(ix, cy, input_w, 24.0, 5.0, Color::new(0.06, 0.09, 0.14, 0.96));
    draw_rounded_rect_lines(
        ix,
        cy,
        input_w,
        24.0,
        5.0,
        if state.ui.editing_preset_name { 1.4 } else { 1.0 },
        if state.ui.editing_preset_name { accent } else { COL_PLOT_BORDER },
    );
    let blink = state.ui.editing_preset_name && (((now * 2.5) as i64) % 2 == 0);
    let disp = if blink {
        format!("{}|", state.ui.preset_name_buf)
    } else {
        state.ui.preset_name_buf.clone()
    };
    draw_text(&disp, ix + 7.0, cy + 16.0, 10.5, COL_TEXT_HI);

    let save_x = ix + input_w + 6.0;
    if draw_pill_button(save_x, cy, 74.0, 24.0, "Sauver", true, COL_GREEN, mx, my, clicked) {
        let name = if state.ui.preset_name_buf.trim().is_empty() {
            "setup-1".to_owned()
        } else {
            state.ui.preset_name_buf.clone()
        };
        match state.save_preset(&name) {
            Ok(_) => state.push_toast(format!("Preset '{name}' sauvegardé"), now, true),
            Err(e) => state.push_toast(e, now, false),
        }
    }
    let sdk_x = save_x + 80.0;
    let sdk_w = (ix + iw - sdk_x).max(60.0);
    if draw_pill_button(sdk_x, cy, sdk_w, 24.0, "Export SDK", false, COL_AMBER, mx, my, clicked) {
        let name = if state.ui.preset_name_buf.trim().is_empty() {
            "export".to_owned()
        } else {
            state.ui.preset_name_buf.clone()
        };
        match state.export_sdk_snapshot(&name) {
            Ok(dir) => state.push_toast(format!("SDK exporté : {}", dir.file_name().unwrap_or_default().to_string_lossy()), now, true),
            Err(e) => state.push_toast(e, now, false),
        }
    }
    cy += 32.0;

    // Quick actions: Reset all to Stock / Close drawer
    let half_w = (iw - 6.0) * 0.5;
    if draw_pill_button(ix, cy, half_w, 22.0, "Tout réinitialiser (Stock)", false, COL_RED, mx, my, clicked) {
        state.working = state.stock;
        state.comparing_stock = false;
        state.active_preset = None;
        changed = true;
        state.push_toast("Réglages remis aux valeurs Stock", now, true);
    }
    if draw_pill_button(ix + half_w + 6.0, cy, half_w, 22.0, "Retour aux réglages", false, accent, mx, my, clicked) {
        state.ui.preset_drawer_open = false;
        state.ui.editing_preset_name = false;
    }
    cy += 30.0;

    draw_section_header(ix, cy, iw, "PRESETS ENREGISTRÉS", COL_TEXT_MID);
    cy += 18.0;

    let presets_snapshot = state.presets.clone();
    if presets_snapshot.is_empty() {
        draw_text(
            "Aucun preset sauvegardé pour cette voiture.",
            ix + 4.0,
            cy + 14.0,
            10.0,
            COL_TEXT_DIM,
        );
        draw_text(
            "Emplacement : Config/live-setups/<car_id>/",
            ix + 4.0,
            cy + 29.0,
            9.5,
            COL_TEXT_DIM,
        );
    } else {
        let max_y = y + h - 26.0;
        for name in &presets_snapshot {
            if cy + 24.0 > max_y {
                break;
            }
            let is_active = state.active_preset.as_deref() == Some(name.as_str());
            let load_w = iw - 42.0;
            if draw_pill_button(ix, cy, load_w, 22.0, name, is_active, accent, mx, my, clicked) {
                match state.load_preset(name) {
                    Ok(()) => {
                        state.ui.preset_name_buf = name.clone();
                        state.ui.preset_drawer_open = false;
                        changed = true;
                        state.push_toast(format!("Preset '{name}' chargé"), now, true);
                    }
                    Err(e) => state.push_toast(e, now, false),
                }
            }
            if draw_pill_button(ix + load_w + 4.0, cy, 38.0, 22.0, "Sup", false, COL_RED, mx, my, clicked) {
                match state.delete_preset(name) {
                    Ok(()) => state.push_toast(format!("Preset '{name}' supprimé"), now, true),
                    Err(e) => state.push_toast(e, now, false),
                }
            }
            cy += 26.0;
        }
    }

    changed
}
