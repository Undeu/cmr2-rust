use super::controller::*;
use super::optics::*;
use super::*;
use crate::drive::{
    atmosphere::TimeOfDay, damage::ShellDeformation, effects::Weather, obstacles::CarPose,
};


    #[test]
    fn auto_headlights_hysteresis_and_dwell_prevent_flicker() {
        let mut ctrl = AutoHeadlightController::default();
        let step = |ctrl: &mut AutoHeadlightController, elev: f32, sky: Vec3, total_s: f32| -> (f32, f32) {
            let mut last = (0.0, 0.0);
            let steps = (total_s / 0.25).ceil() as usize;
            let dt = total_s / steps.max(1) as f32;
            for _ in 0..steps.max(1) {
                last = ctrl.update(elev, sky, Weather::Clear, 0.0, TimeOfDay::Auto, dt);
            }
            last
        };

        // Start in sunny midday: off immediately.
        let (low, high) = ctrl.update(45.0, vec3(0.36, 0.41, 0.47), Weather::Clear, 0.0, TimeOfDay::Auto, 0.0);
        assert_eq!(low, 0.0);
        assert_eq!(high, 0.0);

        // Brief dip below ON threshold (1.0 s < 3.0 s dwell): stays off.
        let (low, _) = step(&mut ctrl, 6.5, vec3(0.10, 0.10, 0.12), 1.0);
        assert_eq!(low, 0.0);

        // Sustained darkness (3.25 s total): switches ON and ramps smoothly.
        let (low, _) = step(&mut ctrl, 6.5, vec3(0.10, 0.10, 0.12), 2.25);
        assert!(low > 0.0, "expected headlights ramping on, got {low}");

        // Finish ramp and verify hysteresis band (sun 10.5 deg, ambient 0.45): must stay ON.
        let (low_band, _) = step(&mut ctrl, 10.5, vec3(0.14, 0.14, 0.14), 1.5);
        assert_eq!(low_band, 1.0);

        // Clearly bright (sun 20 deg) for 1.0 s: still ON because of dwell.
        let (low_hold, _) = step(&mut ctrl, 20.0, vec3(0.38, 0.42, 0.46), 1.0);
        assert_eq!(low_hold, 1.0);

        // Sustained brightness > 3.0 s: turns OFF.
        let (low_off, _) = step(&mut ctrl, 20.0, vec3(0.38, 0.42, 0.46), 2.5);
        assert!(low_off < 1.0, "expected headlights ramping off, got {low_off}");
    }

    #[test]
    fn auto_headlights_turn_on_in_heavy_rain_or_night() {
        let mut ctrl = AutoHeadlightController::default();
        let (low, high) = ctrl.update(-15.0, vec3(0.02, 0.03, 0.04), Weather::Clear, 0.0, TimeOfDay::Night, 0.0);
        assert_eq!(low, 1.0);
        assert_eq!(high, 1.0);

        // Preset switch snaps cleanly to overcast storm day.
        let (low_rain, high_rain) =
            ctrl.update(9.0, vec3(0.08, 0.09, 0.10), Weather::Rain(0.9), 0.9, TimeOfDay::Auto, 0.0);
        assert_eq!(low_rain, 1.0);
        assert_eq!(high_rain, 0.0);
    }

    #[test]
    fn parse_cin_lights_separates_main_headlights_and_rally_pods() {
        // Minimal CIN buffer: header u16 = 12, count = 4 front lamps (2 outer, 2 inner pods).
        let mut buf = vec![0u8; 12 + 4 + 4 * 40];
        buf[0..2].copy_from_slice(&12u16.to_le_bytes());
        buf[12..16].copy_from_slice(&4u32.to_le_bytes());
        let lamps: [(f32, f32, f32, u8); 4] = [
            (1.70, 0.05, -0.60, 8),
            (1.70, 0.05, 0.60, 8),
            (1.78, 0.06, -0.20, 8),
            (1.78, 0.06, 0.20, 8),
        ];
        for (i, (p0, p1, p2, typ)) in lamps.into_iter().enumerate() {
            let base = 16 + i * 40;
            buf[base..base + 4].copy_from_slice(&((p0 * 65536.0) as i32).to_le_bytes());
            buf[base + 4..base + 8].copy_from_slice(&((p1 * 65536.0) as i32).to_le_bytes());
            buf[base + 8..base + 12].copy_from_slice(&((p2 * 65536.0) as i32).to_le_bytes());
            buf[base + 12..base + 16].copy_from_slice(&(65536i32).to_le_bytes());
            buf[base + 24..base + 28].copy_from_slice(&((0.18 * 65536.0) as i32).to_le_bytes());
            buf[base + 32] = typ;
        }
        let rig = parse_cin_lights(&buf, 0.1, Vec3::ZERO, vec3(0.8, 0.5, 1.9)).unwrap();
        let main_count = rig.emitters.iter().filter(|e| e.kind == LightKind::Headlight).count();
        let pod_count = rig.emitters.iter().filter(|e| e.kind == LightKind::RallyPod).count();
        assert_eq!(main_count, 2);
        assert_eq!(pod_count, 2);
        assert!((rig.left_beam_pos.x - 0.60).abs() < 0.01);
        assert!((rig.right_beam_pos.x + 0.60).abs() < 0.01);
        assert!((rig.left_beam_pos.y - 0.15).abs() < 0.01);
    }

    #[test]
    fn emitter_health_responds_to_local_damage_and_g_jolts() {
        use crate::drive::damage::ShellLayer;
        let (mut shell, _) = ShellDeformation::from_body_positions(
            [
                (vec3(0.65, 0.1, 1.8), ShellLayer::Exterior),
                (vec3(-0.65, 0.1, 1.8), ShellLayer::Exterior),
                (vec3(0.65, 0.1, -1.8), ShellLayer::Exterior),
                (vec3(-0.65, 0.1, -1.8), ShellLayer::Exterior),
            ],
            [
                vec3(0.7, -0.3, 1.2),
                vec3(-0.7, -0.3, 1.2),
                vec3(0.7, -0.3, -1.2),
                vec3(-0.7, -0.3, -1.2),
            ],
            [0.32; 4],
        );
        let pos = vec3(0.65, 0.1, 1.8);
        let mut tracker = LampFlickerState::default();

        // Intact lamp stays steady even under strong jolts.
        let intact = tracker.step(&shell, pos, 0.0, 5.0, 0.016, 1);
        assert_eq!(intact.scale, 1.0);
        assert_eq!(intact.aim_offset, Vec3::ZERO);

        // Mild electrical harness damage (~0.25 fault): completely steady at 0 G.
        tracker.reset();
        for _ in 0..120 {
            let h = tracker.step(&shell, pos, 0.35, 0.0, 0.016, 0x11);
            assert_eq!(h.scale, 1.0, "mild fault must not flicker at 0 G");
            assert_eq!(h.aim_offset, Vec3::ZERO);
        }
        // Strong bump/jolt (> g_threshold) triggers a brief dip.
        let shocked = tracker.step(&shell, pos, 0.35, 3.0, 0.016, 0x11);
        assert!(shocked.scale < 1.0, "expected flicker dip on strong G jolt, got {}", shocked.scale);

        // Severe harness damage (~0.85 fault): spontaneous dropouts occur even at 0 G.
        tracker.reset();
        let mut saw_dropout = false;
        for _ in 0..300 {
            let h = tracker.step(&shell, pos, 0.92, 0.0, 0.016, 0x22);
            if h.scale < 0.5 {
                saw_dropout = true;
                break;
            }
        }
        assert!(saw_dropout, "expected spontaneous dropout at 0 G for severe electrical damage");

        // Severe local shell crush (>= 0.16 m): lamp is permanently dead.
        let _ = shell.apply_impact(pos, vec3(0.0, 0.0, -1.0), 85_000.0, 1230.0);
        tracker.reset();
        let dead = tracker.step(&shell, pos, 0.0, 0.0, 0.016, 0x11);
        assert_eq!(dead.scale, 0.0);
    }

    #[test]
    fn headlight_shadow_vp_projects_forward_point_inside_frustum() {
        let vp = compute_headlight_shadow_vp(
            vec3(0.6, 0.5, 1.8),
            vec3(-0.6, 0.5, 1.8),
            vec3(0.0, -0.05, 1.0),
            Vec3::Y,
            85.0,
        );
        assert!(vp.is_finite());
        let p = vp * vec4(0.0, 0.0, 15.0, 1.0);
        let ndc = p.truncate() / p.w;
        assert!(ndc.x.abs() < 1.0 && ndc.y.abs() < 1.0 && ndc.z > 0.0 && ndc.z < 1.0);
    }

    #[test]
    fn bounce_vpl_shifts_and_dims_when_one_headlight_is_broken() {
        let (pos_off, _, _, str_off) = compute_bounce_vpl(
            vec3(0.6, 0.5, 1.8),
            vec3(-0.6, 0.5, 1.8),
            Vec3::Z,
            0.0,
            0.0,
            0.0,
            None,
            0.0,
        );
        assert_eq!(pos_off, Vec3::ZERO);
        assert_eq!(str_off, 0.0);

        let (pos_both, _, _, str_both) = compute_bounce_vpl(
            vec3(0.6, 0.5, 1.8),
            vec3(-0.6, 0.5, 1.8),
            Vec3::Z,
            2.6,
            2.6,
            0.5,
            None,
            0.0,
        );
        let (pos_right_only, _, _, str_right) = compute_bounce_vpl(
            vec3(0.6, 0.5, 1.8),
            vec3(-0.6, 0.5, 1.8),
            Vec3::Z,
            0.0,
            2.6,
            0.5,
            None,
            0.0,
        );
        assert!(pos_both.x.abs() < 0.01);
        assert!((pos_right_only.x + 0.6).abs() < 0.01);
        assert!(str_right < str_both);
    }

    #[test]
    fn volumetric_scatter_scales_with_rain_snow_and_haze() {
        let clear = compute_volumetric_scatter(Weather::Clear, 0.0, 0.0);
        let mist = compute_volumetric_scatter(Weather::Mist, 0.5, 0.001);
        let rain = compute_volumetric_scatter(Weather::Rain(0.8), 0.5, 0.001);
        let snow = compute_volumetric_scatter(Weather::Snow(0.8), 0.5, 0.001);
        assert!(clear >= 0.005 && clear < 0.020, "expected crisp clear scatter < 0.020, got {clear}");
        assert!(mist > 0.50, "expected mist scatter > 0.50, got {mist}");
        assert!(rain > clear * 5.0);
        assert!(snow > rain);
        assert!(compute_volumetric_scatter(Weather::Snow(1.0), 1.0, 1.0) <= 1.15);
    }

    #[test]
    fn closest_point_on_triangle_returns_accurate_barycentrics() {
        let a = vec3(0.0, 0.0, 0.0);
        let b = vec3(1.0, 0.0, 0.0);
        let c = vec3(0.0, 1.0, 0.0);
        let (p, bary) = closest_point_on_triangle(vec3(0.25, 0.25, 0.5), a, b, c);
        assert!(p.distance(vec3(0.25, 0.25, 0.0)) < 1e-5);
        assert!((bary.x - 0.5).abs() < 1e-5);
        assert!((bary.y - 0.25).abs() < 1e-5);
        assert!((bary.z - 0.25).abs() < 1e-5);

        let (p_v, bary_v) = closest_point_on_triangle(vec3(-1.0, -1.0, 0.0), a, b, c);
        assert!(p_v.distance(a) < 1e-5);
        assert!((bary_v - vec3(1.0, 0.0, 0.0)).length() < 1e-5);
    }

    #[test]
    fn compute_optic_field_is_progressive_and_attenuates_bezel_and_paint() {
        let w = 32usize;
        let h = 32usize;
        let mut bytes = vec![0u8; w * h * 4];
        for y in 0..h {
            for x in 0..w {
                let idx = (y * w + x) * 4;
                let in_optic = (10..=22).contains(&x) && (12..=19).contains(&y);
                let in_bezel = (9..=23).contains(&x) && (11..=20).contains(&y) && !in_optic;
                let rgb = if in_optic {
                    [235, 232, 224] // bright headlight reflector
                } else if in_bezel {
                    [28, 28, 30] // dark rubber bezel/seal
                } else {
                    [210, 40, 35] // bright red car paint outside
                };
                bytes[idx] = rgb[0];
                bytes[idx + 1] = rgb[1];
                bytes[idx + 2] = rgb[2];
                bytes[idx + 3] = 255;
            }
        }
        let img = Image {
            bytes,
            width: w as u16,
            height: h as u16,
        };
        let field = compute_optic_field(
            &img,
            vec2(16.5 / w as f32, 15.5 / h as f32),
            120.0,
            0.18,
            LightKind::Headlight,
            &[],
        )
        .expect("expected valid optic field");
        let center = field.intensity[15 * w + 16];
        let mid = field.intensity[15 * w + 12];
        let bezel = field.intensity[11 * w + 16];
        let paint = field.intensity[2 * w + 2];
        // Progressive falloff from bulb core toward outer reflector, bezel, and paint.
        assert!(center > mid, "expected center ({center}) > mid ({mid})");
        assert!(mid > bezel, "expected mid ({mid}) > bezel ({bezel})");
        assert!(bezel > paint, "expected bezel ({bezel}) > paint ({paint})");
        assert!(mid > 0.15 && mid < 0.95, "expected smooth intermediate value, got {mid}");
        assert!(paint < 0.01, "expected far paint near zero, got {paint}");
    }

    #[test]
    fn compute_optic_field_headlight_transmits_through_shaded_reflector_while_keeping_modulation() {
        let w = 32usize;
        let h = 32usize;
        let mut bytes = vec![0u8; w * h * 4];
        for y in 0..h {
            for x in 0..w {
                let idx = (y * w + x) * 4;
                let in_optic = (10..=22).contains(&x) && (12..=19).contains(&y);
                let in_bezel = (9..=23).contains(&x) && (11..=20).contains(&y) && !in_optic;
                let rgb = if in_optic {
                    // Bright center, darker grey internal reflector shading on the left half
                    if x <= 14 {
                        [56, 56, 58]
                    } else {
                        [235, 232, 224]
                    }
                } else if in_bezel {
                    [20, 20, 22] // dark rubber bezel
                } else {
                    [210, 40, 35] // red bodywork paint
                };
                bytes[idx] = rgb[0];
                bytes[idx + 1] = rgb[1];
                bytes[idx + 2] = rgb[2];
                bytes[idx + 3] = 255;
            }
        }
        let img = Image {
            bytes,
            width: w as u16,
            height: h as u16,
        };
        let field = compute_optic_field(
            &img,
            vec2(17.5 / w as f32, 15.5 / h as f32),
            120.0,
            0.18,
            LightKind::Headlight,
            &[],
        )
        .expect("expected valid optic field");
        let bright = field.intensity[15 * w + 18];
        let shaded = field.intensity[15 * w + 13];
        let bezel = field.intensity[11 * w + 17];
        let paint = field.intensity[2 * w + 2];
        assert!(shaded > 0.35, "expected shaded grey reflector to transmit > 0.35, got {shaded}");
        assert!(bright > shaded, "expected texture modulation: bright ({bright}) > shaded ({shaded})");
        assert!(shaded > bezel, "expected shaded reflector ({shaded}) > bezel ({bezel})");
        assert!(paint < 0.01, "expected far paint near zero, got {paint}");
    }

    #[test]
    fn compute_optic_field_separates_multipart_rear_light_cluster() {
        let w = 48usize;
        let h = 24usize;
        let mut bytes = vec![0u8; w * h * 4];
        for y in 0..h {
            for x in 0..w {
                let idx = (y * w + x) * 4;
                let rgb = if (6..=18).contains(&y) && (4..=18).contains(&x) {
                    [210, 22, 18] // red brake/tail compartment
                } else if (6..=18).contains(&y) && (19..=20).contains(&x) {
                    [20, 20, 22] // dark internal divider
                } else if (6..=18).contains(&y) && (21..=31).contains(&x) {
                    [225, 225, 220] // white reverse compartment
                } else if (6..=18).contains(&y) && (32..=33).contains(&x) {
                    [20, 20, 22] // dark internal divider
                } else if (6..=18).contains(&y) && (34..=43).contains(&x) {
                    [225, 145, 20] // amber turn signal compartment
                } else {
                    [50, 55, 65] // dark grey bumper surround
                };
                bytes[idx] = rgb[0];
                bytes[idx + 1] = rgb[1];
                bytes[idx + 2] = rgb[2];
                bytes[idx + 3] = 255;
            }
        }
        let img = Image {
            bytes,
            width: w as u16,
            height: h as u16,
        };
        let tail = compute_optic_field(
            &img,
            vec2(11.5 / w as f32, 12.5 / h as f32),
            120.0,
            0.16,
            LightKind::Taillight,
            &[],
        )
        .expect("expected valid taillight field");
        let tail_red = tail.intensity[12 * w + 11];
        let tail_div = tail.intensity[12 * w + 19];
        let tail_white = tail.intensity[12 * w + 26];
        let tail_amber = tail.intensity[12 * w + 38];
        assert!(tail_red > 0.4, "expected red brake compartment lit, got {tail_red}");
        assert!(tail_red > tail_div * 4.0, "expected divider suppressed ({tail_div}) vs red ({tail_red})");
        assert!(tail_white < tail_red * 0.25, "expected white reverse suppressed ({tail_white}) vs red ({tail_red})");
        assert!(tail_amber < tail_red * 0.2, "expected amber indicator suppressed ({tail_amber}) vs red ({tail_red})");

        let rev = compute_optic_field(
            &img,
            vec2(26.5 / w as f32, 12.5 / h as f32),
            120.0,
            0.12,
            LightKind::Reverse,
            &[],
        )
        .expect("expected valid reverse field");
        let rev_white = rev.intensity[12 * w + 26];
        let rev_red = rev.intensity[12 * w + 11];
        assert!(rev_white > 0.4, "expected white reverse compartment lit, got {rev_white}");
        assert!(rev_red < rev_white * 0.2, "expected red brake compartment suppressed ({rev_red}) vs white ({rev_white})");
    }

    #[test]
    fn darker_red_taillight_with_dark_red_ribs_lights_evenly() {
        let w = 40usize;
        let h = 24usize;
        let mut bytes = vec![0u8; w * h * 4];
        for y in 0..h {
            for x in 0..w {
                let idx = (y * w + x) * 4;
                let rgb = if (6..=18).contains(&y) && (8..=32).contains(&x) {
                    if y % 3 == 0 {
                        [66, 0, 0] // dark red horizontal rib (206 right taillight)
                    } else {
                        [120, 2, 3] // darker red glass
                    }
                } else {
                    [10, 20, 90] // dark blue rear bumper paint
                };
                bytes[idx] = rgb[0];
                bytes[idx + 1] = rgb[1];
                bytes[idx + 2] = rgb[2];
                bytes[idx + 3] = 255;
            }
        }
        let img = Image {
            bytes,
            width: w as u16,
            height: h as u16,
        };
        let field = compute_optic_field(
            &img,
            vec2(20.5 / w as f32, 12.5 / h as f32),
            120.0,
            0.20,
            LightKind::Taillight,
            &[],
        )
        .expect("expected valid optic field for darker ribbed red taillight");
        let center = field.intensity[13 * w + 20];
        let across_rib = field.intensity[10 * w + 20];
        let outside_blue = field.intensity[2 * w + 20];
        assert!(center > 0.55, "expected bright center despite dark red lens, got {center}");
        assert!(across_rib > 0.25, "expected light to pass across dark red ribs, got {across_rib}");
        assert!(outside_blue < 0.05, "expected blue paint suppressed, got {outside_blue}");

        // Red-tinted Phase 1 reverse lens fallback.
        let rev = compute_optic_field(
            &img,
            vec2(20.5 / w as f32, 12.5 / h as f32),
            120.0,
            0.15,
            LightKind::Reverse,
            &[],
        )
        .expect("expected valid reverse optic field on red-tinted lens");
        assert!(rev.intensity[13 * w + 20] > 0.45);
    }

    #[test]
    fn phase1_206_rear_cluster_partitions_feux_and_recul_across_dark_red_ribs() {
        let w = 64usize;
        let h = 48usize;
        let mut bytes = vec![0u8; w * h * 4];
        for y in 0..h {
            for x in 0..w {
                let idx = (y * w + x) * 4;
                let in_lens = (10..=54).contains(&x) && (10..=36).contains(&y);
                let rgb = if in_lens {
                    if y % 2 == 0 {
                        [35, 0, 0] // strong dark red horizontal rib (206 right taillight)
                    } else {
                        [150, 2, 3] // red lens glass
                    }
                } else {
                    [12, 18, 82] // dark blue bumper surround
                };
                bytes[idx] = rgb[0];
                bytes[idx + 1] = rgb[1];
                bytes[idx + 2] = rgb[2];
                bytes[idx + 3] = 255;
            }
        }
        let img = Image {
            bytes,
            width: w as u16,
            height: h as u16,
        };
        let feux_pt = (32.0_f32, 29.0_f32);
        let recul_pt = (20.0_f32, 17.0_f32);
        let cli_pt = (44.0_f32, 17.0_f32);

        let feux = compute_optic_field(
            &img,
            vec2(feux_pt.0 / w as f32, feux_pt.1 / h as f32),
            120.0,
            0.20,
            LightKind::Taillight,
            &[recul_pt, cli_pt],
        )
        .expect("expected valid FEUX optic field");
        let feux_center = feux.intensity[29 * w + 32];
        let feux_side = feux.intensity[29 * w + 20];
        let feux_recul = feux.intensity[17 * w + 20];
        let feux_cli = feux.intensity[17 * w + 44];
        assert!(feux_center > 0.4, "expected FEUX center lit, got {feux_center}");
        assert!(feux_side > 0.25, "expected FEUX bottom strip evenly lit across ribs, got {feux_side}");
        assert!(feux_recul < 0.05, "expected upper RECUL dark when FEUX is lit, got {feux_recul}");
        assert!(feux_cli < 0.05, "expected upper CLI dark when FEUX is lit, got {feux_cli}");

        let recul = compute_optic_field(
            &img,
            vec2(recul_pt.0 / w as f32, recul_pt.1 / h as f32),
            120.0,
            0.15,
            LightKind::Reverse,
            &[feux_pt, cli_pt],
        )
        .expect("expected valid RECUL optic field");
        let recul_center = recul.intensity[17 * w + 20];
        let recul_feux = recul.intensity[29 * w + 32];
        let recul_cli = recul.intensity[17 * w + 44];
        assert!(recul_center > 0.4, "expected RECUL center lit, got {recul_center}");
        assert!(recul_feux < 0.05, "expected lower FEUX dark when RECUL is lit, got {recul_feux}");
        assert!(recul_cli < 0.05, "expected outer CLI dark when RECUL is lit, got {recul_cli}");
    }

    #[test]
    fn stratos_distant_inner_reverse_does_not_slice_round_taillight() {
        let w = 96usize;
        let h = 48usize;
        let mut bytes = vec![0u8; w * h * 4];
        for y in 0..h {
            for x in 0..w {
                let idx = (y * w + x) * 4;
                let dx = x as f32 - 32.0;
                let dy = y as f32 - 24.0;
                let rgb = if dx * dx + dy * dy <= 10.0 * 10.0 {
                    [200, 18, 16] // round red taillight
                } else {
                    [20, 20, 24]
                };
                bytes[idx] = rgb[0];
                bytes[idx + 1] = rgb[1];
                bytes[idx + 2] = rgb[2];
                bytes[idx + 3] = 255;
            }
        }
        let img = Image {
            bytes,
            width: w as u16,
            height: h as u16,
        };
        // Inner reverse lamp far away horizontally (> lim_x * 1.15) and slightly higher.
        let distant_reverse = (78.0_f32, 18.0_f32);
        let field = compute_optic_field(
            &img,
            vec2(32.5 / w as f32, 24.5 / h as f32),
            120.0,
            0.20,
            LightKind::Taillight,
            &[distant_reverse],
        )
        .expect("expected valid Stratos taillight field");
        let top_half = field.intensity[18 * w + 32];
        let bot_half = field.intensity[28 * w + 32];
        assert!(top_half > 0.25, "expected round taillight top half unclipped, got {top_half}");
        assert!(bot_half > 0.25, "expected round taillight bottom half lit, got {bot_half}");
    }

    #[test]
    fn auto_headlight_controller_reset_turns_lights_off() {
        let mut ctrl = AutoHeadlightController::default();
        let (hl, _hb) = ctrl.update(
            -10.0,
            Vec3::splat(0.01),
            Weather::Clear,
            0.0,
            TimeOfDay::Night,
            1.0,
        );
        assert!(hl > 0.5 && ctrl.is_on(), "expected headlights on at night");
        ctrl.reset();
        assert!(!ctrl.is_on(), "expected headlights off after reset");
    }
