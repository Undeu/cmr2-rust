use std::cell::RefCell;

use super::{
    Color, KeyCode, LensCameraProfile, LensProfileTuning, LensTuningConfig, MouseButton,
    draw_rectangle, draw_rectangle_lines, draw_text, get_time, is_key_down, is_key_pressed,
    is_mouse_button_down, is_mouse_button_pressed, last_lens_telemetry, lens_tuning_config,
    mouse_position, screen_height, screen_width, set_lens_tuning_config,
};

struct LensUiState {
    open: bool,
    selected_profile: Option<LensCameraProfile>,
    tab: usize,
    dragging_slider: Option<usize>,
    selected_row: usize,
    toast: Option<(String, f64, bool)>,
    #[cfg(not(feature = "demo"))]
    review_force_open: bool,
}

impl Default for LensUiState {
    fn default() -> Self {
        Self {
            open: false,
            selected_profile: None,
            tab: 0,
            dragging_slider: None,
            selected_row: 0,
            toast: None,
            #[cfg(not(feature = "demo"))]
            review_force_open: false,
        }
    }
}

thread_local! {
    static UI: RefCell<LensUiState> = RefCell::new(LensUiState::default());
}

pub fn is_open() -> bool {
    UI.with(|u| {
        let s = u.borrow();
        #[cfg(not(feature = "demo"))]
        if s.review_force_open {
            return true;
        }
        s.open
    })
}

#[cfg(not(feature = "demo"))]
pub fn set_review_force_open(open: bool) {
    UI.with(|u| {
        let mut s = u.borrow_mut();
        s.review_force_open = open;
        if open {
            s.dragging_slider = None;
        }
    });
}

struct SliderDef {
    label: &'static str,
    min: f32,
    max: f32,
    step: f32,
    power: f32,
    get: fn(&LensProfileTuning) -> f32,
    set: fn(&mut LensProfileTuning, f32),
}

const SLIDERS_OPTICS: [SliderDef; 8] = [
    SliderDef {
        label: "Bloom",
        min: 0.0,
        max: 2.0,
        step: 0.005,
        power: 2.2,
        get: |p| p.bloom,
        set: |p, v| p.bloom = v,
    },
    SliderDef {
        label: "Seuil Bloom",
        min: 0.0,
        max: 5.0,
        step: 0.05,
        power: 1.4,
        get: |p| p.bloom_threshold,
        set: |p, v| p.bloom_threshold = v,
    },
    SliderDef {
        label: "Knee Bloom",
        min: 0.0,
        max: 3.0,
        step: 0.05,
        power: 1.4,
        get: |p| p.bloom_knee,
        set: |p, v| p.bloom_knee = v,
    },
    SliderDef {
        label: "Voile soleil",
        min: 0.0,
        max: 6.0,
        step: 0.05,
        power: 1.8,
        get: |p| p.veiling_glare,
        set: |p, v| p.veiling_glare = v,
    },
    SliderDef {
        label: "Starburst",
        min: 0.0,
        max: 6.0,
        step: 0.05,
        power: 1.8,
        get: |p| p.starburst,
        set: |p, v| p.starburst = v,
    },
    SliderDef {
        label: "Ghosts",
        min: 0.0,
        max: 6.0,
        step: 0.05,
        power: 1.8,
        get: |p| p.ghosts,
        set: |p, v| p.ghosts = v,
    },
    SliderDef {
        label: "Salissures",
        min: 0.0,
        max: 6.0,
        step: 0.05,
        power: 1.8,
        get: |p| p.lens_dirt,
        set: |p, v| p.lens_dirt = v,
    },
    SliderDef {
        label: "Vignettage",
        min: 0.0,
        max: 5.0,
        step: 0.02,
        power: 1.8,
        get: |p| p.vignette,
        set: |p, v| p.vignette = v,
    },
];

const SLIDERS_CINEMA: [SliderDef; 8] = [
    SliderDef {
        label: "Auto-expo",
        min: 0.0,
        max: 2.5,
        step: 0.05,
        power: 1.4,
        get: |p| p.auto_exposure,
        set: |p, v| p.auto_exposure = v,
    },
    SliderDef {
        label: "Plage EV",
        min: 0.0,
        max: 4.0,
        step: 0.05,
        power: 1.3,
        get: |p| p.auto_exposure_ev_range,
        set: |p, v| p.auto_exposure_ev_range = v,
    },
    SliderDef {
        label: "Rayons soleil",
        min: 0.0,
        max: 6.0,
        step: 0.05,
        power: 1.8,
        get: |p| p.god_rays,
        set: |p, v| p.god_rays = v,
    },
    SliderDef {
        label: "Gouttes eau",
        min: 0.0,
        max: 6.0,
        step: 0.05,
        power: 1.8,
        get: |p| p.droplets,
        set: |p, v| p.droplets = v,
    },
    SliderDef {
        label: "DoF Bokeh",
        min: 0.0,
        max: 6.0,
        step: 0.05,
        power: 1.8,
        get: |p| p.dof_strength,
        set: |p, v| p.dof_strength = v,
    },
    SliderDef {
        label: "Ouverture DoF",
        min: 0.05,
        max: 8.0,
        step: 0.05,
        power: 1.8,
        get: |p| p.dof_aperture,
        set: |p, v| p.dof_aperture = v,
    },
    SliderDef {
        label: "Flou mouv.",
        min: 0.0,
        max: 6.0,
        step: 0.05,
        power: 1.8,
        get: |p| p.motion_blur,
        set: |p, v| p.motion_blur = v,
    },
    SliderDef {
        label: "Chaleur échap.",
        min: 0.0,
        max: 6.0,
        step: 0.05,
        power: 1.8,
        get: |p| p.heat_haze,
        set: |p, v| p.heat_haze = v,
    },
];

fn hit(mx: f32, my: f32, x: f32, y: f32, w: f32, h: f32) -> bool {
    mx >= x && mx <= x + w && my >= y && my <= y + h
}

fn draw_button(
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
    let bg = if active {
        Color::new(accent.r * 0.32, accent.g * 0.32, accent.b * 0.32, 0.94)
    } else if hovered {
        Color::new(0.20, 0.24, 0.30, 0.92)
    } else {
        Color::new(0.11, 0.13, 0.17, 0.90)
    };
    let border = if active {
        accent
    } else if hovered {
        Color::new(0.55, 0.65, 0.78, 0.9)
    } else {
        Color::new(0.28, 0.33, 0.40, 0.85)
    };
    draw_rectangle(x, y, w, h, bg);
    draw_rectangle_lines(x, y, w, h, 1.0, border);
    let txt_col = if active {
        Color::new(1.0, 0.98, 0.92, 1.0)
    } else {
        Color::new(0.84, 0.88, 0.94, 1.0)
    };
    draw_text(label, x + 6.0, y + h - 5.0, 12.0, txt_col);
    hovered && clicked
}

/// Updates and renders the ReShade-style live post-process tuning overlay (`Home` key).
/// Returns `true` when the panel is open and captures the mouse pointer.
pub fn tick_and_draw() -> bool {
    if is_key_pressed(KeyCode::Home) {
        UI.with(|u| {
            let mut s = u.borrow_mut();
            s.open = !s.open;
            s.dragging_slider = None;
        });
    }
    if !is_open() {
        return false;
    }

    let (mx, my) = mouse_position();
    let mouse_down = is_mouse_button_down(MouseButton::Left);
    let clicked = is_mouse_button_pressed(MouseButton::Left);
    let now = get_time();
    let telemetry = last_lens_telemetry();
    let mut cfg = lens_tuning_config();
    let mut changed = false;

    let panel_x = 14.0_f32;
    let panel_y = 14.0_f32;
    let panel_w = 540.0_f32.min((screen_width() - 28.0).max(360.0));
    let panel_h = 468.0_f32.min((screen_height() - 28.0).max(320.0));
    let cyan = Color::new(0.28, 0.78, 0.96, 1.0);
    let amber = Color::new(0.96, 0.72, 0.24, 1.0);
    let green = Color::new(0.32, 0.86, 0.48, 1.0);
    let red = Color::new(0.92, 0.36, 0.34, 1.0);

    // Panel backdrop
    draw_rectangle(
        panel_x,
        panel_y,
        panel_w,
        panel_h,
        Color::new(0.05, 0.06, 0.09, 0.88),
    );
    draw_rectangle_lines(
        panel_x,
        panel_y,
        panel_w,
        panel_h,
        1.5,
        Color::new(0.30, 0.56, 0.74, 0.92),
    );

    // Header bar
    draw_rectangle(
        panel_x + 1.0,
        panel_y + 1.0,
        panel_w - 2.0,
        28.0,
        Color::new(0.09, 0.14, 0.20, 0.95),
    );
    draw_text(
        "POST-FX TUNING [HOME]",
        panel_x + 10.0,
        panel_y + 20.0,
        14.0,
        Color::new(0.92, 0.96, 1.0, 1.0),
    );
    if draw_button(
        panel_x + panel_w - 64.0,
        panel_y + 5.0,
        54.0,
        20.0,
        if cfg.enabled { "  ON" } else { "  OFF" },
        cfg.enabled,
        if cfg.enabled { green } else { red },
        mx,
        my,
        clicked,
    ) {
        cfg.enabled = !cfg.enabled;
        changed = true;
    }

    let mut y = panel_y + 36.0;
    let inner_x = panel_x + 10.0;
    let inner_w = panel_w - 20.0;

    let (edit_profile, tab) = UI.with(|u| {
        let mut s = u.borrow_mut();
        // Profile selector row
        let profiles: [(Option<LensCameraProfile>, &str); 5] = [
            (None, "Auto"),
            (Some(LensCameraProfile::Exterior), "Ext"),
            (Some(LensCameraProfile::Cockpit), "Cock"),
            (Some(LensCameraProfile::ReplayTv), "Repl"),
            (Some(LensCameraProfile::Studio), "Stud"),
        ];
        let bw = (inner_w - 16.0) / 5.0;
        for (i, (prof, lbl)) in profiles.iter().enumerate() {
            let bx = inner_x + (bw + 4.0) * (i as f32);
            if draw_button(
                bx,
                y,
                bw,
                20.0,
                lbl,
                s.selected_profile == *prof,
                cyan,
                mx,
                my,
                clicked,
            ) {
                s.selected_profile = *prof;
                s.dragging_slider = None;
            }
        }
        y += 26.0;

        // Category tabs
        let tw = (inner_w - 6.0) * 0.5;
        if draw_button(
            inner_x,
            y,
            tw,
            22.0,
            "1. Optique",
            s.tab == 0,
            amber,
            mx,
            my,
            clicked,
        ) {
            s.tab = 0;
            s.dragging_slider = None;
            s.selected_row = 0;
        }
        if draw_button(
            inner_x + tw + 6.0,
            y,
            tw,
            22.0,
            "2. Cinéma & Météo",
            s.tab == 1,
            amber,
            mx,
            my,
            clicked,
        ) {
            s.tab = 1;
            s.dragging_slider = None;
            s.selected_row = 0;
        }
        y += 30.0;

        let resolved_profile = s.selected_profile.unwrap_or(telemetry.active_profile);
        (resolved_profile, s.tab)
    });

    // Editing profile label
    draw_text(
        &format!("Profil édité : {}", edit_profile.short_label()),
        inner_x,
        y + 11.0,
        12.0,
        Color::new(0.68, 0.80, 0.92, 1.0),
    );
    y += 18.0;

    let sliders = if tab == 0 {
        &SLIDERS_OPTICS
    } else {
        &SLIDERS_CINEMA
    };
    let prof_mut = cfg.profile_mut(edit_profile);

    // Optional keyboard navigation when open
    UI.with(|u| {
        let mut s = u.borrow_mut();
        if !mouse_down {
            s.dragging_slider = None;
        }
        if is_key_pressed(KeyCode::Up) {
            s.selected_row = s.selected_row.saturating_sub(1);
        }
        if is_key_pressed(KeyCode::Down) {
            s.selected_row = (s.selected_row + 1).min(sliders.len() - 1);
        }
        let fine = is_key_down(KeyCode::LeftShift) || is_key_down(KeyCode::RightShift);
        let dir = if is_key_pressed(KeyCode::Right) {
            1.0
        } else if is_key_pressed(KeyCode::Left) {
            -1.0
        } else {
            0.0
        };
        if dir != 0.0 {
            let def = &sliders[s.selected_row];
            let step = if fine { def.step * 0.25 } else { def.step };
            let next = ((def.get)(prof_mut) + dir * step).clamp(def.min, def.max);
            (def.set)(prof_mut, next);
            changed = true;
        }

        // Draw & interact with sliders
        let label_w = 128.0_f32;
        let val_w = 52.0_f32;
        let bar_x = inner_x + label_w;
        let bar_w = inner_w - label_w - val_w - 6.0;
        let row_h = 26.0_f32;

        for (i, def) in sliders.iter().enumerate() {
            let ry = y + (i as f32) * row_h;
            let bar_y = ry + 6.0;
            let bar_h = 14.0_f32;
            let val = (def.get)(prof_mut);
            let norm = ((val - def.min) / (def.max - def.min).max(1e-5)).clamp(0.0, 1.0);
            let t = norm.powf(1.0 / def.power);

            if clicked && hit(mx, my, bar_x - 4.0, ry, bar_w + 8.0, row_h) {
                s.dragging_slider = Some(i);
                s.selected_row = i;
            }
            if s.dragging_slider == Some(i) && mouse_down {
                let nt = ((mx - bar_x) / bar_w.max(1.0)).clamp(0.0, 1.0);
                let mut nv = def.min + nt.powf(def.power) * (def.max - def.min);
                if !fine {
                    nv = (nv / def.step).round() * def.step;
                }
                nv = nv.clamp(def.min, def.max);
                if (nv - val).abs() > 1e-5 {
                    (def.set)(prof_mut, nv);
                    changed = true;
                }
            }

            let is_sel = s.selected_row == i || s.dragging_slider == Some(i);
            let lbl_col = if is_sel {
                Color::new(1.0, 0.94, 0.76, 1.0)
            } else {
                Color::new(0.84, 0.88, 0.92, 1.0)
            };
            draw_text(def.label, inner_x, ry + 17.0, 12.0, lbl_col);

            // Track
            draw_rectangle(bar_x, bar_y, bar_w, bar_h, Color::new(0.12, 0.15, 0.20, 0.95));
            draw_rectangle(
                bar_x,
                bar_y,
                bar_w * t,
                bar_h,
                if is_sel { amber } else { cyan },
            );
            draw_rectangle_lines(
                bar_x,
                bar_y,
                bar_w,
                bar_h,
                1.0,
                Color::new(0.32, 0.40, 0.50, 0.9),
            );
            // Thumb
            let tx = (bar_x + bar_w * t - 2.0).clamp(bar_x, bar_x + bar_w - 4.0);
            draw_rectangle(tx, bar_y - 2.0, 4.0, bar_h + 4.0, Color::new(1.0, 1.0, 1.0, 0.95));

            let v_now = (def.get)(prof_mut);
            let v_txt = if def.step <= 0.01 && v_now < 1.0 {
                format!("{v_now:.3}")
            } else {
                format!("{v_now:.2}")
            };
            draw_text(
                &v_txt,
                bar_x + bar_w + 6.0,
                ry + 17.0,
                12.0,
                Color::new(0.90, 0.95, 1.0, 1.0),
            );
        }
    });

    y += (sliders.len() as f32) * 26.0 + 6.0;

    // Tab 0 extra toggle: SDR Dithering
    if tab == 0 {
        let lbl = if prof_mut.dithering {
            "[x] Dithering anti-banding SDR"
        } else {
            "[ ] Dithering anti-banding SDR"
        };
        if draw_button(
            inner_x,
            y,
            inner_w,
            20.0,
            lbl,
            prof_mut.dithering,
            cyan,
            mx,
            my,
            clicked,
        ) {
            prof_mut.dithering = !prof_mut.dithering;
            changed = true;
        }
        y += 26.0;
    } else {
        draw_text(
            "Astuce : Maj + glisser / flèches = réglage fin",
            inner_x,
            y + 13.0,
            11.0,
            Color::new(0.58, 0.66, 0.76, 1.0),
        );
        y += 26.0;
    }

    // Action buttons: Sauver / Charger / Défauts
    let abw = (inner_w - 12.0) / 3.0;
    if draw_button(inner_x, y, abw, 22.0, "  Sauver", false, green, mx, my, clicked) {
        match cfg.save_default() {
            Ok(()) => UI.with(|u| {
                u.borrow_mut().toast = Some((
                    format!("Sauvé : {}", LensTuningConfig::DEFAULT_PATH),
                    now + 3.0,
                    true,
                ));
            }),
            Err(err) => UI.with(|u| {
                u.borrow_mut().toast = Some((format!("Erreur : {err}"), now + 3.5, false));
            }),
        }
    }
    if draw_button(
        inner_x + abw + 6.0,
        y,
        abw,
        22.0,
        " Charger",
        false,
        cyan,
        mx,
        my,
        clicked,
    ) {
        if let Some(loaded) = LensTuningConfig::load_default() {
            cfg = loaded;
            changed = true;
            UI.with(|u| {
                u.borrow_mut().toast =
                    Some(("Préréglage chargé".to_owned(), now + 2.5, true));
            });
        } else {
            UI.with(|u| {
                u.borrow_mut().toast =
                    Some(("Aucun lens-tuning.json".to_owned(), now + 2.5, false));
            });
        }
    }
    if draw_button(
        inner_x + (abw + 6.0) * 2.0,
        y,
        abw,
        22.0,
        " Défauts",
        false,
        amber,
        mx,
        my,
        clicked,
    ) {
        *cfg.profile_mut(edit_profile) = LensProfileTuning::default_for(edit_profile);
        changed = true;
        UI.with(|u| {
            u.borrow_mut().toast = Some((
                format!("Défauts remis ({})", edit_profile.short_label()),
                now + 2.5,
                true,
            ));
        });
    }
    y += 28.0;

    if changed {
        set_lens_tuning_config(cfg);
    }

    // Live telemetry footer
    let footer = format!(
        "Actif:{} · Foc:{:.1}m · Pluie:{:.0}% · Sol:{:.0}%",
        telemetry.active_profile.short_label(),
        telemetry.focus_distance_m,
        telemetry.rain_intensity * 100.0,
        telemetry.sun_visibility * 100.0,
    );
    draw_text(&footer, inner_x, y + 12.0, 11.0, Color::new(0.68, 0.76, 0.85, 1.0));

    // Toast notification
    UI.with(|u| {
        let mut s = u.borrow_mut();
        if let Some((msg, until, ok)) = &s.toast {
            if now <= *until {
                let col = if *ok { green } else { red };
                draw_text(msg, inner_x, y + 28.0, 11.0, col);
            } else {
                s.toast = None;
            }
        }
    });

    hit(mx, my, panel_x, panel_y, panel_w, panel_h)
}
