use super::*;
use glam::*;


    fn sample_shell() -> (ShellDeformation, Vec<usize>) {
        // Simple box shell with duplicate seam vertices to verify welding.
        let mut pts = Vec::new();
        for ix in [-1, 0, 1] {
            for iy in [0, 1, 2] {
                for iz in [-2, -1, 0, 1, 2] {
                    let p = vec3(ix as f32 * 0.8, 0.3 + iy as f32 * 0.45, iz as f32 * 0.95);
                    pts.push(p);
                    if iz == 2 && ix == 1 {
                        // Duplicate vertex at same coordinate (panel seam).
                        pts.push(p + vec3(0.0002, -0.0001, 0.0));
                    }
                }
            }
        }
        let wheel_centers = [
            vec3(0.75, 0.32, 1.25),
            vec3(-0.75, 0.32, 1.25),
            vec3(0.75, 0.32, -1.25),
            vec3(-0.75, 0.32, -1.25),
        ];
        ShellDeformation::from_body_positions(
            pts.into_iter().map(|p| (p, ShellLayer::Exterior)),
            wheel_centers,
            [0.31; 4],
        )
    }

    fn ke(speed_mps: f32) -> f32 {
        0.5 * REF_MASS_KG * speed_mps * speed_mps
    }

    #[test]
    fn survival_cell_resists_light_hits_and_deforms_on_heavy_impacts() {
        let mut pts = vec![
            (vec3(0.75, 0.75, 1.9), ShellLayer::Exterior),
            (vec3(-0.75, 0.75, -1.9), ShellLayer::Exterior),
            (vec3(0.55, 0.75, 1.7), ShellLayer::Rollcage),
            (vec3(0.45, 0.70, 1.65), ShellLayer::Interior),
        ];
        let (mut shell, map) =
            ShellDeformation::from_body_positions(pts.drain(..), [Vec3::ZERO; 4], [0.0; 4]);
        let ext_node = map[0];
        let cage_node = map[2];
        let int_node = map[3];

        // Moderate hit (6 m/s = 22.1 kJ) bends exterior sheet metal only; survival cell stays rigid.
        shell.apply_impact(vec3(0.70, 0.75, 1.85), Vec3::NEG_Z, ke(6.0), REF_MASS_KG);
        assert!(shell.offset(ext_node).length() > 0.01);
        assert_eq!(shell.offset(cage_node).length(), 0.0);
        assert_eq!(shell.offset(int_node).length(), 0.0);

        // Heavy crash (18 m/s = 199.3 kJ) bends the rollcage and interior slightly too.
        shell.apply_impact(vec3(0.60, 0.75, 1.75), Vec3::NEG_Z, ke(18.0), REF_MASS_KG);
        assert!(shell.offset(cage_node).length() > 0.01);
        assert!(shell.offset(int_node).length() > 0.005);
        assert!(shell.offset(cage_node).length() <= 0.085 + 1e-5);
    }

    #[test]
    fn welded_shell_deforms_smoothly_and_computes_geometric_body_damage() {
        let (mut shell, map) = sample_shell();
        assert_eq!(shell.body_damage_ratio(), 0.0);
        // The last two vertices at (0.8, 1.2, 1.9) were welded into one node.
        let len = map.len();
        assert_eq!(map[len - 1], map[len - 2]);

        let def = shell.apply_impact(vec3(0.75, 0.75, 1.9), Vec3::NEG_Z, ke(12.0), REF_MASS_KG);
        assert!(def.total_displacement_m > 0.1);
        assert!(def.front > def.rear);
        let first = shell.body_damage_ratio();
        assert!(first > 0.0 && first < 1.0);

        let def2 = shell.apply_impact(vec3(-0.75, 0.75, -1.9), Vec3::Z, ke(14.0), REF_MASS_KG);
        assert!(def2.rear > def2.front);
        assert!(shell.body_damage_ratio() > first);

        shell.reset();
        assert_eq!(shell.body_damage_ratio(), 0.0);
    }

    #[test]
    fn visual_deformation_is_identical_while_mechanical_damage_scales_with_difficulty() {
        let mut results = Vec::new();
        for diff in [Difficulty::Novice, Difficulty::Intermediate, Difficulty::Expert] {
            let (mut shell, _) = sample_shell();
            let mut state = DamageState::new(diff);
            let energy = ke(14.0);
            let def = shell.apply_impact(vec3(0.6, 0.6, 1.9), Vec3::NEG_Z, energy, REF_MASS_KG);
            state.apply_impact(
                vec3(0.6, 0.6, 1.9),
                shell.center(),
                shell.half_extents(),
                energy,
                REF_MASS_KG,
                false,
                false,
                &def,
                shell.body_damage_ratio(),
            );
            results.push((shell.body_damage_ratio(), state));
        }
        // Visual body damage is strictly identical across all difficulties.
        assert_eq!(results[0].0, results[1].0);
        assert_eq!(results[1].0, results[2].0);
        assert_eq!(results[0].1.level(PartId::Body), results[2].1.level(PartId::Body));

        // Mechanical damage strictly increases with difficulty (Novice 0.65 < Intermediate 1.00 < Expert 1.60).
        assert!(
            results[0].1.level(PartId::Turbo) < results[1].1.level(PartId::Turbo),
            "Novice Turbo ({}) should be < Intermediate ({})",
            results[0].1.level(PartId::Turbo),
            results[1].1.level(PartId::Turbo)
        );
        assert!(
            results[1].1.level(PartId::Turbo) < results[2].1.level(PartId::Turbo),
            "Intermediate Turbo ({}) should be < Expert ({})",
            results[1].1.level(PartId::Turbo),
            results[2].1.level(PartId::Turbo)
        );
        assert!(
            results[0].1.level(PartId::Steer) < results[2].1.level(PartId::Steer),
            "Novice Steer ({}) should be < Expert ({})",
            results[0].1.level(PartId::Steer),
            results[2].1.level(PartId::Steer)
        );
    }

    #[test]
    fn damage_spec_overrides_virtual_modules_and_thresholds() {
        let json = r#"{
            "replace_default_modules": false,
            "thresholds": {
                "shell_yield_j": 6000.0,
                "mechanical_energy_scale": 1.5,
                "survival_cell_stiffness": 1.2
            },
            "virtual_modules": [
                {
                    "name": "custom_front_oil_cooler",
                    "part": "turbo",
                    "shape": {
                        "type": "box",
                        "min": [-0.4, 0.1, 1.5],
                        "max": [0.4, 0.5, 1.9]
                    },
                    "falloff_m": 0.25,
                    "weight": 2.0
                }
            ]
        }"#;
        let spec: DamageSpec = serde_json::from_str(json).expect("valid DamageSpec JSON");
        spec.validate().expect("valid DamageSpec");

        let mut pts = Vec::new();
        for ix in [-0.8_f32, 0.0, 0.8] {
            for iy in [0.1_f32, 0.6, 1.1] {
                for iz in [-1.8_f32, 0.0, 1.8] {
                    pts.push((vec3(ix, iy, iz), ShellLayer::Exterior));
                }
            }
        }
        let (mut shell, _) = ShellDeformation::from_body_positions_with_config(
            pts.iter().copied(),
            [Vec3::ZERO; 4],
            [0.0; 4],
            VehicleArchitecture::FrontEngineAwd,
            Some(&spec),
        );
        assert!(
            shell
                .virtual_modules()
                .iter()
                .any(|m| m.name == "custom_front_oil_cooler"),
            "custom module should be appended"
        );
        // Below overridden shell_yield_j (6000 J) -> zero plastic deformation.
        let light = shell.apply_impact(vec3(0.0, 0.4, 1.8), Vec3::NEG_Z, 3_000.0, REF_MASS_KG);
        assert_eq!(light.total_displacement_m, 0.0);

        let mut base_state = DamageState::new(Difficulty::Intermediate);
        let mut scaled_state = DamageState::new(Difficulty::Intermediate);
        scaled_state.set_damage_spec(Some(&spec));
        let def = shell.apply_impact(vec3(0.0, 0.4, 1.8), Vec3::NEG_Z, ke(15.0), REF_MASS_KG);
        base_state.apply_impact(
            vec3(0.0, 0.4, 1.8),
            shell.center(),
            shell.half_extents(),
            ke(15.0),
            REF_MASS_KG,
            false,
            false,
            &def,
            shell.body_damage_ratio(),
        );
        scaled_state.apply_impact(
            vec3(0.0, 0.4, 1.8),
            shell.center(),
            shell.half_extents(),
            ke(15.0),
            REF_MASS_KG,
            false,
            false,
            &def,
            shell.body_damage_ratio(),
        );
        assert!(
            scaled_state.level(PartId::Turbo) > base_state.level(PartId::Turbo),
            "mechanical_energy_scale=1.5 should increase mechanical damage"
        );
    }

    #[test]
    fn damage_effects_are_neutral_when_clean_and_degrade_progressively() {
        let clean = DamageState::new(Difficulty::Intermediate);
        let fx = clean.effects();
        assert_eq!(fx.tire_grip_scale, 1.0);
        assert_eq!(fx.brake_scale, 1.0);
        assert_eq!(fx.power_scale, 1.0);
        assert_eq!(fx.damper_scale, 1.0);
        assert_eq!(fx.steer_pull_rad, 0.0);
        assert_eq!(fx.aero_drag_extra, 0.0);
        assert_eq!(fx.hood_smoke_intensity, 0.0);

        let mut broken = clean;
        broken.levels[PartId::Turbo.index()] = 0.8;
        broken.levels[PartId::Brakes.index()] = 0.6;
        broken.levels[PartId::Tyres.index()] = 0.5;
        broken.levels[PartId::Susp.index()] = 0.7;
        broken.levels[PartId::Steer.index()] = 0.6;
        broken.wheel_pull = 0.8;
        broken.levels[PartId::Elec.index()] = 0.8;
        broken.levels[PartId::Exhaust.index()] = 0.7;
        broken.radiator_damage = 0.85;
        broken.halfshaft_damage[0] = 0.85;
        broken.rim_bend_damage[0] = 0.6;
        let fx2 = broken.effects();
        assert_eq!(fx2.tire_grip_scale, 1.0);
        assert!(fx2.brake_scale < 0.8);
        assert!(fx2.damper_scale < 0.7);
        assert!(fx2.steer_pull_rad > 0.02);
        assert!(fx2.radiator_steam_intensity > 0.5);
        assert!(fx2.exhaust_smoke_intensity > 0.5);
        assert!(fx2.electrical_smoke_intensity > 0.5);
        assert!(fx2.exhaust_damage > 0.6);
        assert!(fx2.wheel_halfshaft_snapped[0] && !fx2.wheel_halfshaft_snapped[1]);
        let mut repaired = broken.clone();
        repaired.repair(PartId::Axles);
        assert!(!repaired.effects().wheel_halfshaft_snapped[0]);
        assert_eq!(repaired.rim_bend_damage, [0.0; 4]);
        // With elec == 0.8, organic ignition misfires intermittently drop power below baseline.
        let mut min_power = fx2.power_scale;
        let mut max_power = fx2.power_scale;
        for _ in 0..240 {
            broken.step_mechanical_wear([0.0; 4], 1.0 / 120.0);
            let p = broken.effects().power_scale;
            min_power = min_power.min(p);
            max_power = max_power.max(p);
        }
        assert!(min_power < max_power * 0.85, "expected misfire drops: min={min_power} max={max_power}");
        assert!(max_power > 0.5);
    }

    #[test]
    fn exterior_never_penetrates_interior_or_rollcage() {
        let positions = vec![
            (vec3(0.78, 0.45, 0.0), ShellLayer::Exterior),
            (vec3(-0.78, 0.45, 0.0), ShellLayer::Exterior),
            (vec3(0.56, 0.45, 0.0), ShellLayer::Rollcage),
            (vec3(0.57, 0.44, 0.0), ShellLayer::Interior),
        ];
        let (mut shell, nodes) = ShellDeformation::from_body_positions(
            positions,
            [Vec3::ZERO; 4],
            [0.0; 4],
        );
        for _ in 0..5 {
            shell.apply_impact(vec3(0.78, 0.45, 0.0), Vec3::NEG_X, ke(20.0), REF_MASS_KG);
            let ext_x = 0.78 + shell.offset(nodes[0]).x;
            let cage_x = 0.56 + shell.offset(nodes[2]).x;
            let int_x = 0.57 + shell.offset(nodes[3]).x;
            assert!(
                ext_x >= int_x + 0.025 && ext_x >= cage_x + 0.025,
                "exterior ({ext_x:.3}) clipped interior ({int_x:.3}) / cage ({cage_x:.3})"
            );
        }
    }

    #[test]
    fn timing_board_and_chevron_sign_do_not_trigger_engine_smoke() {
        // Lightweight timing board (rsn_*): 440 J at 110 km/h, 1120 J at 180 km/h.
        let (mut shell, _) = sample_shell();
        let mut state = DamageState::new(Difficulty::Intermediate);
        for energy in [440.0, 1120.0] {
            let def = shell.apply_impact(vec3(0.0, 0.5, 1.9), Vec3::NEG_Z, energy, REF_MASS_KG);
            state.apply_impact(
                vec3(0.0, 0.5, 1.9),
                shell.center(),
                shell.half_extents(),
                energy,
                REF_MASS_KG,
                false,
                false,
                &def,
                shell.body_damage_ratio(),
            );
        }
        assert_eq!(shell.body_damage_ratio(), 0.0);
        assert_eq!(state.level(PartId::Turbo), 0.0);
        assert_eq!(state.effects().hood_smoke_intensity, 0.0);

        // Steel chevron post (tsn_* / sgn_chv*) at 110 km/h (~3510 J): minor bumper crease, 0 mechanical damage.
        let (mut shell, nodes) = ShellDeformation::from_body_positions(
            [
                (vec3(0.0, 0.5, 1.9), ShellLayer::Exterior),
                (vec3(0.0, 0.5, -1.9), ShellLayer::Exterior),
            ],
            [Vec3::ZERO; 4],
            [0.0; 4],
        );
        let mut state = DamageState::new(Difficulty::Intermediate);
        let def = shell.apply_impact(vec3(0.0, 0.5, 1.9), Vec3::NEG_Z, 3_510.0, REF_MASS_KG);
        state.apply_impact(
            vec3(0.0, 0.5, 1.9),
            shell.center(),
            shell.half_extents(),
            3_510.0,
            REF_MASS_KG,
            false,
            false,
            &def,
            shell.body_damage_ratio(),
        );
        let dent = shell.offset(nodes[0]).length();
        assert!(
            (0.005..0.035).contains(&dent),
            "expected minor bumper crease from 110 km/h chevron post, got {dent:.4} m"
        );
        assert_eq!(state.level(PartId::Turbo), 0.0);
        assert_eq!(state.effects().hood_smoke_intensity, 0.0);

        // Even 5 chevron posts at 150 km/h (5600 J each) never trigger hood smoke.
        let (mut shell, _) = sample_shell();
        let mut state = DamageState::new(Difficulty::Intermediate);
        for _ in 0..5 {
            let def = shell.apply_impact(vec3(0.0, 0.5, 1.9), Vec3::NEG_Z, 5_600.0, REF_MASS_KG);
            state.apply_impact(
                vec3(0.0, 0.5, 1.9),
                shell.center(),
                shell.half_extents(),
                5_600.0,
                REF_MASS_KG,
                false,
                false,
                &def,
                shell.body_damage_ratio(),
            );
        }
        assert!(state.level(PartId::Turbo) < 0.05);
        assert_eq!(state.effects().hood_smoke_intensity, 0.0);
    }

    #[test]
    fn mechanical_damage_scales_quadratically_with_impact_speed() {
        let hit_at_kmh = |kmh: f32| {
            let v = kmh / 3.6;
            let energy = ke(v);
            let (mut shell, _) = sample_shell();
            let mut state = DamageState::new(Difficulty::Intermediate);
            let def = shell.apply_impact(vec3(0.0, 0.5, 1.9), Vec3::NEG_Z, energy, REF_MASS_KG);
            state.apply_impact(
                vec3(0.0, 0.5, 1.9),
                shell.center(),
                shell.half_extents(),
                energy,
                REF_MASS_KG,
                false,
                false,
                &def,
                shell.body_damage_ratio(),
            );
            state
        };

        let s15 = hit_at_kmh(15.0);
        let s30 = hit_at_kmh(30.0);
        let s60 = hit_at_kmh(60.0);
        assert!(s15.level(PartId::Turbo) > 0.0);
        assert!(
            s30.level(PartId::Turbo) > s15.level(PartId::Turbo) * 4.5,
            "30 km/h ({:.3}) should exceed 4.5x 15 km/h ({:.3})",
            s30.level(PartId::Turbo),
            s15.level(PartId::Turbo)
        );
        assert_eq!(s30.effects().hood_smoke_intensity, 0.0);
        assert!(s60.effects().hood_smoke_intensity > 0.0);
    }

    #[test]
    fn cumulative_hits_work_harden_the_shell() {
        let (mut shell, nodes) = ShellDeformation::from_body_positions(
            [
                (vec3(0.0, 0.5, 1.9), ShellLayer::Exterior),
                (vec3(0.0, 0.5, -1.9), ShellLayer::Exterior),
            ],
            [Vec3::ZERO; 4],
            [0.0; 4],
        );
        let e15 = ke(15.0 / 3.6);
        shell.apply_impact(vec3(0.0, 0.5, 1.9), Vec3::NEG_Z, e15, REF_MASS_KG);
        let first = shell.offset(nodes[0]).length();
        shell.apply_impact(vec3(0.0, 0.5, 1.9), Vec3::NEG_Z, e15, REF_MASS_KG);
        let second = shell.offset(nodes[0]).length();
        assert!(second > first);
        assert!(
            second < first * 1.8,
            "cumulative hit should work-harden: first={first:.4}, second={second:.4}"
        );
    }

    #[test]
    fn lighter_car_deforms_more_from_fixed_sign_post_energy() {
        let dent_for_mass = |mass_kg: f32| {
            let (mut shell, nodes) = ShellDeformation::from_body_positions(
                [
                    (vec3(0.0, 0.5, 1.9), ShellLayer::Exterior),
                    (vec3(0.0, 0.5, -1.9), ShellLayer::Exterior),
                ],
                [Vec3::ZERO; 4],
                [0.0; 4],
            );
            shell.apply_impact(vec3(0.0, 0.5, 1.9), Vec3::NEG_Z, 3_600.0, mass_kg);
            shell.offset(nodes[0]).length()
        };
        assert!(dent_for_mass(690.0) > dent_for_mass(1230.0));
    }

    #[test]
    fn dent_falloff_is_tightly_localized_around_impact_point() {
        let positions = vec![
            (vec3(0.0, 0.5, 1.9), ShellLayer::Exterior),
            (vec3(0.15, 0.5, 1.9), ShellLayer::Exterior),
            (vec3(0.30, 0.5, 1.9), ShellLayer::Exterior),
            (vec3(0.0, 0.5, 0.4), ShellLayer::Exterior),
            (vec3(0.0, 0.5, -1.1), ShellLayer::Exterior),
        ];
        let (mut shell, nodes) =
            ShellDeformation::from_body_positions(positions, [Vec3::ZERO; 4], [0.0; 4]);
        let e35 = ke(35.0 / 3.6);
        shell.apply_impact(vec3(0.0, 0.5, 1.9), Vec3::NEG_Z, e35, REF_MASS_KG);
        let d0 = shell.offset(nodes[0]).length();
        let d15 = shell.offset(nodes[1]).length();
        let d30 = shell.offset(nodes[2]).length();
        let d150 = shell.offset(nodes[3]).length();
        let d300 = shell.offset(nodes[4]).length();
        assert!(d0 > 0.10, "center dent too shallow: {d0:.4} m");
        assert!(d15 < d0 * 0.65, "15 cm neighbor moved too much: {d15:.4} vs {d0:.4}");
        assert!(d30 < d0 * 0.35, "30 cm neighbor moved too much: {d30:.4} vs {d0:.4}");
        assert!(
            d150 > 0.0 && d150 < d0 * 0.05,
            "1.5 m structural wave should be subtle: {d150:.5} vs {d0:.4}"
        );
        assert!(
            d300 > 0.0 && d300 < d0 * 0.02,
            "3.0 m opposite corner should only feel micro-wear: {d300:.5} vs {d0:.4}"
        );
    }

    #[test]
    fn front_aero_scale_drops_on_frontal_impact_and_ignores_rear_hits() {
        let (mut shell, _) = sample_shell();
        assert_eq!(shell.front_aero_scale(), 1.0);

        // Rear hit should leave front aero virtually intact.
        shell.apply_impact(vec3(0.0, 0.5, -1.9), Vec3::Z, 120_000.0, REF_MASS_KG);
        assert!(
            shell.front_aero_scale() > 0.95,
            "rear hit affected front aero: {}",
            shell.front_aero_scale()
        );

        // Calibrate/check against a 313 kJ (~84 km/h) frontal tree impact.
        let (mut front_shell, _) = sample_shell();
        front_shell.apply_impact(vec3(0.0, 0.5, 1.9), Vec3::NEG_Z, 313_000.0, REF_MASS_KG);
        let after_one = front_shell.front_aero_scale();
        assert!(
            after_one < 0.70,
            "front_aero_scale after 313 kJ hit: {after_one:.3}"
        );

        // Verify calibration on the actual exported 206 mesh if available locally.
        if let Ok(obj) = std::fs::read_to_string("target/exports/car-sdk/206/model.obj") {
            let mut body_verts = Vec::new();
            let mut is_wheel = false;
            let mut max_z = f32::NEG_INFINITY;
            for line in obj.lines() {
                if let Some(name) = line.strip_prefix("o ") {
                    is_wheel = name.trim().starts_with("roue_");
                } else if !is_wheel && let Some(rest) = line.strip_prefix("v ") {
                    let mut it = rest.split_whitespace().filter_map(|s| s.parse::<f32>().ok());
                    if let (Some(x), Some(y), Some(z)) = (it.next(), it.next(), it.next()) {
                        let p = vec3(x, y + 0.12, z);
                        max_z = max_z.max(p.z);
                        body_verts.push((p, ShellLayer::Exterior));
                    }
                }
            }
            let (mut s206, _) = ShellDeformation::from_body_positions(
                body_verts,
                [
                    vec3(0.76, -0.32, 1.16),
                    vec3(-0.76, -0.32, 1.16),
                    vec3(0.76, -0.32, -1.29),
                    vec3(-0.76, -0.32, -1.29),
                ],
                [0.32; 4],
            );
            s206.apply_impact(vec3(0.0, 0.10, max_z), Vec3::NEG_Z, 313_000.0, REF_MASS_KG);
            let scale = s206.front_aero_scale();
            assert!(
                (0.45..=0.55).contains(&scale),
                "206 real mesh 313 kJ front_aero_scale should be ~0.50, got {scale:.4}"
            );
        }
    }

    #[test]
    fn electrical_misfire_produces_organic_partial_drops_not_binary_on_off() {
        let mut dmg = DamageState::new(Difficulty::Intermediate);
        dmg.levels[PartId::Elec.index()] = 0.75;
        let mut partial_count = 0usize;
        let mut clean_count = 0usize;
        for _ in 0..400 {
            dmg.step_mechanical_wear([0.0; 4], 1.0 / 120.0);
            let p = dmg.effects().power_scale;
            if (p - 1.0).abs() < 1e-4 {
                clean_count += 1;
            } else if p > 0.15 && p < 0.95 {
                partial_count += 1;
            }
        }
        assert!(clean_count > 50, "should not be stuck cut out: {clean_count}");
        assert!(
            partial_count > 10,
            "expected organic partial cylinder drops, got {partial_count}"
        );
    }

    #[test]
    fn per_vertex_part_weights_reflect_anatomical_zones() {
        let wheel_centers = [
            vec3(0.75, 0.32, 1.25),
            vec3(-0.75, 0.32, 1.25),
            vec3(0.75, 0.32, -1.25),
            vec3(-0.75, 0.32, -1.25),
        ];
        let positions = vec![
            (vec3(0.0, 0.45, 1.90), ShellLayer::Exterior),   // 0: front grille
            (vec3(0.0, 0.30, -1.90), ShellLayer::Exterior),  // 1: rear lower valance
            (vec3(0.78, 0.42, 1.25), ShellLayer::Exterior),  // 2: FL wheel arch
            (vec3(0.0, 1.35, 0.0), ShellLayer::Exterior),    // 3: roof crown
        ];
        let (shell, nodes) =
            ShellDeformation::from_body_positions(positions, wheel_centers, [0.31; 4]);

        let grille = shell.node_part_weights(nodes[0]);
        let rear = shell.node_part_weights(nodes[1]);
        let fl_arch = shell.node_part_weights(nodes[2]);

        // Every node's mechanical weights sum to 1.0.
        for &n in &nodes {
            let sum: f32 = shell.node_part_weights(n).iter().sum();
            assert!((sum - 1.0).abs() < 1e-4, "weights should sum to 1.0, got {sum}");
        }
        // Front grille hits engine bay (Turbo/Elec) far more than Exhaust/Differ.
        assert!(grille[PartId::Turbo.index()] > rear[PartId::Turbo.index()] * 5.0);
        assert!(grille[PartId::Turbo.index()] > grille[PartId::Exhaust.index()] * 5.0);
        // Rear valance hits Exhaust/Differ far more than Turbo.
        assert!(rear[PartId::Exhaust.index()] > grille[PartId::Exhaust.index()] * 5.0);
        assert!(rear[PartId::Differ.index()] > rear[PartId::Turbo.index()] * 3.0);
        // FL wheel arch targets FL corner (Susp/Axles/Brakes/Tyres) and FL corner weight > RR.
        let fl_corners = shell.node_corner_weights(nodes[2]);
        assert!(fl_corners[0] > 0.8 && fl_corners[0] > fl_corners[3] * 10.0);
        assert!(
            fl_arch[PartId::Susp.index()] + fl_arch[PartId::Axles.index()]
                > fl_arch[PartId::Exhaust.index()] * 5.0
        );
        // Roof crown has lower mechanical coupling than front grille or wheel arch.
        assert!(shell.node_mech_coupling(nodes[3]) < shell.node_mech_coupling(nodes[0]));
        assert!(shell.node_mech_coupling(nodes[3]) < shell.node_mech_coupling(nodes[2]));
    }

    #[test]
    fn impacts_distribute_damage_via_deformed_node_weights_and_expose_play_effects() {
        let (mut shell, _) = sample_shell();
        let mut front_state = DamageState::new(Difficulty::Expert);
        let energy = ke(14.0);
        let def_front = shell.apply_impact(vec3(0.0, 0.50, 1.90), Vec3::NEG_Z, energy, REF_MASS_KG);
        front_state.apply_impact(
            vec3(0.0, 0.50, 1.90),
            shell.center(),
            shell.half_extents(),
            energy,
            REF_MASS_KG,
            false,
            false,
            &def_front,
            shell.body_damage_ratio(),
        );
        assert!(
            front_state.level(PartId::Turbo) > front_state.level(PartId::Exhaust) * 4.0,
            "front hit should damage Turbo ({:.3}) far more than Exhaust ({:.3})",
            front_state.level(PartId::Turbo),
            front_state.level(PartId::Exhaust)
        );

        let (mut shell_fl, _) = sample_shell();
        let mut fl_state = DamageState::new(Difficulty::Expert);
        let def_fl = shell_fl.apply_impact(vec3(0.80, 0.40, 1.25), Vec3::NEG_X, energy, REF_MASS_KG);
        fl_state.apply_impact(
            vec3(0.80, 0.40, 1.25),
            shell_fl.center(),
            shell_fl.half_extents(),
            energy,
            REF_MASS_KG,
            false,
            false,
            &def_fl,
            shell_fl.body_damage_ratio(),
        );
        let fx = fl_state.effects();
        assert!(fx.wheel_bearing_play_rad[0] > fx.wheel_bearing_play_rad[3] * 3.0);
        assert!(fx.wheel_rim_wobble_rad[0] > 0.0 && fx.wheel_rim_wobble_rad[0] <= 0.18);
        assert!(fx.wheel_camber_bend_rad[0].abs() > 0.05);
        assert!(fx.wheel_hub_bend_m[0].length() > 0.0);
        assert!(fx.wheel_wishbone_play_m[0] > 0.0);
        assert!(fx.wheel_damper_mount_play_m[0] > 0.0);
        assert!(fx.wheel_halfshaft_backlash_rad[0] > 0.0);
        assert!(fx.arb_link_play_rad[0] > 0.0);
    }

    #[test]
    fn volume_sdf_signed_distances_are_exact() {
        let bx = VolumeShape::Box {
            min: vec3(-1.0, 0.0, -2.0),
            max: vec3(1.0, 2.0, 2.0),
        };
        assert!((bx.signed_distance(vec3(0.0, 1.0, 0.0)) + 1.0).abs() < 1e-5);
        assert!(bx.signed_distance(vec3(1.0, 1.0, 0.0)).abs() < 1e-5);
        assert!((bx.signed_distance(vec3(1.5, 1.0, 0.0)) - 0.5).abs() < 1e-5);

        let cap = VolumeShape::Capsule {
            a: vec3(0.0, 0.0, -1.0),
            b: vec3(0.0, 0.0, 1.0),
            radius: 0.2,
        };
        assert!((cap.signed_distance(vec3(0.0, 0.0, 0.0)) + 0.2).abs() < 1e-5);
        assert!((cap.signed_distance(vec3(0.5, 0.0, 0.0)) - 0.3).abs() < 1e-5);

        let cyl = VolumeShape::CylinderX {
            center: vec3(0.0, 0.0, 0.0),
            radius: 0.3,
            half_width: 0.1,
        };
        assert!((cyl.signed_distance(vec3(0.0, 0.0, 0.0)) + 0.1).abs() < 1e-5);
        assert!((cyl.signed_distance(vec3(0.0, 0.5, 0.0)) - 0.2).abs() < 1e-5);
    }

    #[test]
    fn mid_rear_rwd_places_engine_and_gearbox_at_rear_while_front_awd_places_them_at_front() {
        let wheel_centers = [
            vec3(0.75, 0.32, 1.15),
            vec3(-0.75, 0.32, 1.15),
            vec3(0.75, 0.32, -1.15),
            vec3(-0.75, 0.32, -1.15),
        ];
        let pts = vec![
            (vec3(0.0, 0.45, 1.85), ShellLayer::Exterior),  // front nose
            (vec3(0.0, 0.45, -1.85), ShellLayer::Exterior), // rear tail
            (vec3(0.75, 1.10, 0.0), ShellLayer::Exterior),  // roof side
            (vec3(-0.75, 0.20, 0.0), ShellLayer::Exterior), // floor side
        ];
        let (awd, awd_nodes) = ShellDeformation::from_body_positions_with_architecture(
            pts.clone(),
            wheel_centers,
            [0.31; 4],
            VehicleArchitecture::FrontEngineAwd,
        );
        let (stratos, stratos_nodes) = ShellDeformation::from_body_positions_with_architecture(
            pts,
            wheel_centers,
            [0.31; 4],
            VehicleArchitecture::MidRearRwd,
        );
        // 206 (FrontEngineAwd): front nose hits Turbo/Gear far more than rear tail.
        let awd_front = awd.node_part_weights(awd_nodes[0]);
        let awd_rear = awd.node_part_weights(awd_nodes[1]);
        assert!(awd_front[PartId::Turbo.index()] > awd_rear[PartId::Turbo.index()] * 5.0);
        // Stratos (MidRearRwd): rear tail hits Turbo/Gear far more than front nose!
        let st_front = stratos.node_part_weights(stratos_nodes[0]);
        let st_rear = stratos.node_part_weights(stratos_nodes[1]);
        assert!(
            st_rear[PartId::Turbo.index()] > st_front[PartId::Turbo.index()] * 5.0,
            "Stratos rear Turbo ({:.3}) should dwarf front ({:.3})",
            st_rear[PartId::Turbo.index()],
            st_front[PartId::Turbo.index()]
        );
        assert!(st_rear[PartId::Gear.index()] > st_front[PartId::Gear.index()] * 5.0);
    }

    #[test]
    fn deeper_frontal_crush_increases_coupling_into_engine_bay_volumes() {
        let (mut shell, nodes) = sample_shell();
        // Find the front-center nose node.
        let front_node = nodes
            .iter()
            .copied()
            .find(|&n| shell.nodes[n].rest.z > 1.8 && shell.nodes[n].rest.x.abs() < 0.1)
            .expect("front node");
        let coupling_before = shell.node_mech_coupling(front_node);
        shell.apply_impact(vec3(0.0, 0.75, 1.90), Vec3::NEG_Z, ke(16.0), REF_MASS_KG);
        let coupling_after = shell.node_mech_coupling(front_node);
        assert!(
            coupling_after >= coupling_before,
            "crushing nose inward toward engine bay should not decrease coupling: before={coupling_before:.3}, after={coupling_after:.3}"
        );
    }

    #[test]
    fn heavy_rear_impact_on_206_does_not_trigger_hood_smoke_and_barely_touches_turbo() {
        let (mut shell, _) = sample_shell();
        let mut state = DamageState::new(Difficulty::Expert);
        // Heavy rear-only crash (~75 km/h into a tree).
        let energy = ke(75.0 / 3.6);
        let def = shell.apply_impact(vec3(0.0, 0.55, -1.90), Vec3::Z, energy, REF_MASS_KG);
        state.apply_impact(
            vec3(0.0, 0.55, -1.90),
            shell.center(),
            shell.half_extents(),
            energy,
            REF_MASS_KG,
            false,
            false,
            &def,
            shell.body_damage_ratio(),
        );
        assert!(
            state.level(PartId::Exhaust) > 0.30,
            "expected heavy rear exhaust damage, got {:.3}",
            state.level(PartId::Exhaust)
        );
        assert!(
            state.level(PartId::Turbo) < 0.05,
            "rear-only crash should barely touch front Turbo, got {:.3}",
            state.level(PartId::Turbo)
        );
        assert_eq!(
            state.effects().hood_smoke_intensity,
            0.0,
            "rear-only crash on front-engine car must not trigger hood smoke"
        );
    }

    #[test]
    fn broadside_tree_impact_creases_full_vertical_column_from_sill_to_roof() {
        let positions = vec![
            (vec3(0.80, 0.25, 0.0), ShellLayer::Exterior),  // 0: sill
            (vec3(0.80, 0.65, 0.0), ShellLayer::Exterior),  // 1: door mid (impact point)
            (vec3(0.80, 1.15, 0.0), ShellLayer::Exterior),  // 2: roof rail above door
            (vec3(-0.80, 0.65, 0.0), ShellLayer::Exterior), // 3: opposite side
        ];
        let (mut shell, nodes) =
            ShellDeformation::from_body_positions(positions, [Vec3::ZERO; 4], [0.0; 4]);
        // Broadside hit into a vertical tree trunk (~55 km/h).
        shell.apply_impact(vec3(0.80, 0.65, 0.0), Vec3::NEG_X, ke(55.0 / 3.6), REF_MASS_KG);
        let d_sill = shell.offset(nodes[0]).length();
        let d_door = shell.offset(nodes[1]).length();
        let d_roof = shell.offset(nodes[2]).length();
        assert!(d_door > 0.12, "door should crush deeply: {d_door:.4}");
        assert!(
            d_sill > d_door * 0.65 && d_roof > d_door * 0.65,
            "vertical trunk should crease sill ({d_sill:.4}) and roof ({d_roof:.4}) along with door ({d_door:.4})"
        );
    }

    #[test]
    fn survival_cell_limits_visual_deformation_near_rollcage_while_preserving_crumple_zones() {
        let positions = vec![
            (vec3(0.0, 0.50, 1.95), ShellLayer::Exterior),   // 0: front nose crumple zone
            (vec3(0.0, 0.50, -1.95), ShellLayer::Exterior),  // 1: rear overhang
            (vec3(0.75, 0.65, 0.05), ShellLayer::Exterior),  // 2: door skin beside rollcage
            (vec3(0.52, 1.25, 0.00), ShellLayer::Exterior),  // 3: roof rail above rollcage
            (vec3(0.68, 0.15, 0.60), ShellLayer::Rollcage),  // 4: A-pillar lower
            (vec3(-0.68, 0.15, -0.55), ShellLayer::Rollcage),// 5: B-pillar lower opposite
            (vec3(0.48, 1.20, 0.05), ShellLayer::Rollcage),  // 6: cantrail upper
            (vec3(-0.48, 1.20, -0.55), ShellLayer::Rollcage),// 7: main hoop upper
        ];
        let (mut shell, nodes) =
            ShellDeformation::from_body_positions(positions, [Vec3::ZERO; 4], [0.0; 4]);
        let heavy = ke(22.0); // ~79 km/h

        shell.apply_impact(vec3(0.0, 0.50, 1.95), Vec3::NEG_Z, heavy, REF_MASS_KG);
        shell.apply_impact(vec3(0.75, 0.65, 0.05), Vec3::NEG_X, heavy, REF_MASS_KG);
        shell.apply_impact(vec3(0.52, 1.25, 0.00), Vec3::NEG_Y, heavy, REF_MASS_KG);

        let nose_dent = shell.offset(nodes[0]).length();
        let door_dent = shell.offset(nodes[2]).length();
        let roof_dent = shell.offset(nodes[3]).length();
        let cage_dent = shell.offset(nodes[6]).length();

        assert!(nose_dent > 0.20, "front crumple zone should deform deeply: {nose_dent:.4}");
        assert!(door_dent <= 0.09 + 1e-4, "door near rollcage exceeded cap: {door_dent:.4}");
        assert!(roof_dent <= 0.09 + 1e-4, "roof rail near rollcage exceeded cap: {roof_dent:.4}");
        assert!(
            door_dent < nose_dent * 0.50 && roof_dent < nose_dent * 0.50,
            "survival cell should deform far less than crumple zone: door={door_dent:.4}, roof={roof_dent:.4}, nose={nose_dent:.4}"
        );
        assert!(cage_dent <= 0.055 + 1e-4, "rollcage itself exceeded 5.5 cm cap: {cage_dent:.4}");
    }

    #[test]
    fn virtual_survival_cell_protects_cabin_on_cars_without_rollcage_mesh() {
        let (mut shell, nodes) = sample_shell();
        let nose_node = nodes
            .iter()
            .copied()
            .find(|&n| shell.nodes[n].rest.z > 1.8 && shell.nodes[n].rest.x.abs() < 0.1 && shell.nodes[n].rest.y > 0.6 && shell.nodes[n].rest.y < 0.9)
            .expect("nose node");
        let cabin_side_node = nodes
            .iter()
            .copied()
            .find(|&n| shell.nodes[n].rest.z.abs() < 0.1 && shell.nodes[n].rest.x > 0.7 && shell.nodes[n].rest.y > 0.6 && shell.nodes[n].rest.y < 0.9)
            .expect("cabin side node");

        let heavy = ke(22.0);
        shell.apply_impact(shell.nodes[nose_node].rest, Vec3::NEG_Z, heavy, REF_MASS_KG);
        shell.apply_impact(shell.nodes[cabin_side_node].rest, Vec3::NEG_X, heavy, REF_MASS_KG);

        let nose_dent = shell.offset(nose_node).length();
        let cabin_dent = shell.offset(cabin_side_node).length();
        assert!(nose_dent > 0.20, "nose should crush deeply: {nose_dent:.4}");
        assert!(
            cabin_dent < nose_dent * 0.65 && cabin_dent <= 0.16,
            "virtual survival cell should limit cabin deformation: cabin={cabin_dent:.4}, nose={nose_dent:.4}"
        );
    }

    #[test]
    fn seam_relaxation_preserves_rollcage_clearance() {
        let positions = vec![
            (vec3(0.75, 0.50, 0.00), ShellLayer::Exterior),  // 0: guarded exterior node
            (vec3(0.75, 0.50, 0.12), ShellLayer::Exterior),  // 1: seam-coupled neighbor (< 0.18 m)
            (vec3(-0.75, 0.50, 0.00), ShellLayer::Exterior), // 2: opposite side
            (vec3(0.66, 0.50, 0.00), ShellLayer::Rollcage),  // 3: rollcage tube right behind node 0
        ];
        let (mut shell, nodes) =
            ShellDeformation::from_body_positions(positions, [Vec3::ZERO; 4], [0.0; 4]);
        for _ in 0..4 {
            shell.apply_impact(vec3(0.75, 0.50, 0.06), Vec3::NEG_X, ke(22.0), REF_MASS_KG);
        }
        let ext_x = 0.75 + shell.offset(nodes[0]).x;
        let cage_x = 0.66 + shell.offset(nodes[3]).x;
        assert!(
            ext_x >= cage_x + 0.029,
            "seam relaxation pulled exterior ({ext_x:.4}) into rollcage ({cage_x:.4})"
        );
    }

    #[test]
    fn mid_rear_awd_is_selected_when_cg_is_behind_mid_axle() {
        assert_eq!(
            VehicleArchitecture::from_layout_and_cg(
                crate::drive::powertrain::DriveLayout::Awd,
                -0.1,
                0.0,
            ),
            VehicleArchitecture::MidRearAwd
        );
        assert_eq!(
            VehicleArchitecture::from_layout_and_cg(
                crate::drive::powertrain::DriveLayout::Awd,
                0.2,
                0.0,
            ),
            VehicleArchitecture::FrontEngineAwd
        );
        let wheel_centers = [
            vec3(0.76, -0.32, 1.20),
            vec3(-0.76, -0.32, 1.20),
            vec3(0.76, -0.32, -1.20),
            vec3(-0.76, -0.32, -1.20),
        ];
        let pts = vec![
            (vec3(0.0, 0.45, 1.85), ShellLayer::Exterior),
            (vec3(0.0, 0.45, -1.85), ShellLayer::Exterior),
        ];
        let (mid_awd, nodes) = ShellDeformation::from_body_positions_with_architecture(
            pts,
            wheel_centers,
            [0.31; 4],
            VehicleArchitecture::MidRearAwd,
        );
        let front = mid_awd.node_part_weights(nodes[0]);
        let rear = mid_awd.node_part_weights(nodes[1]);
        assert!(
            rear[PartId::Turbo.index()] > front[PartId::Turbo.index()] * 5.0,
            "MidRearAwd rear Turbo ({:.3}) should dwarf front ({:.3})",
            rear[PartId::Turbo.index()],
            front[PartId::Turbo.index()]
        );
    }

    #[test]
    fn tyres_part_tracks_and_repairs_rim_bend_damage_without_axles() {
        let (mut shell, _) = sample_shell();
        let mut state = DamageState::new(Difficulty::Expert);
        let energy = ke(45.0 / 3.6);
        let def = shell.apply_impact(vec3(0.85, -0.25, 1.20), Vec3::NEG_X, energy, REF_MASS_KG);
        state.apply_impact(
            vec3(0.85, -0.25, 1.20),
            shell.center(),
            shell.half_extents(),
            energy,
            REF_MASS_KG,
            false,
            false,
            &def,
            shell.body_damage_ratio(),
        );
        assert!(
            state.rim_bend_damage.iter().any(|&v| v > 0.05),
            "corner impact should bend at least one rim"
        );
        assert!(
            state.repair_minutes(PartId::Tyres) > 0,
            "Tyres repair_minutes should be > 0 when a rim is bent"
        );
        let axles_before = state.level(PartId::Axles);
        state.repair(PartId::Tyres);
        assert_eq!(state.level(PartId::Tyres), 0.0);
        assert_eq!(state.rim_bend_damage, [0.0; 4]);
        assert_eq!(state.repair_minutes(PartId::Tyres), 0);
        assert_eq!(state.level(PartId::Axles), axles_before);
    }
