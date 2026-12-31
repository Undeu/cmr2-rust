use super::*;
    use crate::drive::{
        physics::STEP,
        suspension::Axles,
        terrain::{ASPHALT, Terrain},
    };

    fn sample_panels() -> PanelSystem {
        let mut bounds = [(false, Vec3::ZERO, Vec3::ZERO); PANEL_COUNT];
        bounds[PanelId::Hood.index()] = (true, vec3(-0.70, -0.14, 0.82), vec3(0.70, 0.16, 1.82));
        bounds[PanelId::Tailgate.index()] = (true, vec3(-0.69, -0.16, -1.89), vec3(0.69, 0.59, -1.22));
        bounds[PanelId::RearWing.index()] = (true, vec3(-0.69, 0.20, -1.94), vec3(0.69, 0.63, -1.45));
        bounds[PanelId::DoorL.index()] = (true, vec3(0.76, -0.48, -0.62), vec3(0.83, 0.14, 0.74));
        bounds[PanelId::DoorR.index()] = (true, vec3(-0.83, -0.48, -0.62), vec3(-0.76, 0.14, 0.74));
        bounds[PanelId::MirrorL.index()] = (true, vec3(0.73, 0.07, 0.45), vec3(0.98, 0.21, 0.61));
        bounds[PanelId::MirrorR.index()] = (true, vec3(-0.98, 0.07, 0.45), vec3(-0.73, 0.21, 0.61));
        bounds[PanelId::FrontBumper.index()] = (true, vec3(-0.88, -0.61, 1.38), vec3(0.88, -0.04, 2.01));
        bounds[PanelId::RearBumper.index()] = (true, vec3(-0.88, -0.53, -2.00), vec3(0.88, -0.15, -1.57));
        PanelSystem::from_bounds(bounds)
    }

    fn flat_terrain_and_car() -> (Terrain, Car) {
        let terrain = Terrain::from_geometry(
            vec![
                vec3(-100.0, 0.0, -100.0),
                vec3(0.0, 0.0, 100.0),
                vec3(100.0, 0.0, -100.0),
            ],
            [(ASPHALT, vec![[0, 1, 2]])],
        );
        let axles = Axles::new(
            [
                vec3(0.76, -0.323, 1.16),
                vec3(-0.76, -0.323, 1.16),
                vec3(0.76, -0.323, -1.29),
                vec3(-0.76, -0.323, -1.29),
            ],
            [0.327; 4],
        );
        let car = Car::at_start(
            Vec3::ZERO,
            0.0,
            terrain.ground(Vec2::ZERO, 0.0).unwrap(),
            axles,
        );
        (terrain, car)
    }

    #[test]
    fn manual_open_extends_struts_and_moves_wing_with_tailgate() {
        let (terrain, car) = flat_terrain_and_car();
        let mut panels = sample_panels();
        assert!(panels.strut_placement(StrutRole::HoodLeftBody).is_none());

        panels.toggle_openings();
        for _ in 0..180 {
            panels.step(&car, &terrain, None, STEP);
        }
        let (body_s, body_d, body_len) = panels.strut_placement(StrutRole::HoodLeftBody).unwrap();
        let (rod_s, rod_d, rod_len) = panels.strut_placement(StrutRole::HoodLeftRod).unwrap();
        let dist = body_s.distance(rod_s);
        assert!(body_d.dot(-rod_d) > 0.9999, "strut body and rod must be collinear");
        assert!(body_len + rod_len >= dist + 0.02, "strut must stay connected with overlap");
        assert!(body_len <= dist && rod_len <= dist, "strut must not poke out far end");
        assert!(panels.slots[PanelId::Hood.index()].angle < -0.75);
        assert!(panels.slots[PanelId::Tailgate.index()].angle > 0.90);
        assert!(panels.slots[PanelId::DoorL.index()].angle < -0.80);

        // Rear wing should ride up with the open tailgate.
        let Some(PanelTransform::Local(wmat)) = panels.panel_transform(PanelId::RearWing, car.pose()) else {
            panic!("wing must stay local when intact");
        };
        let lifted = wmat.transform_point3(vec3(0.0, 0.45, -1.70));
        assert!(lifted.y > 0.85, "wing should lift with open tailgate, got y={:.2}", lifted.y);
    }

    #[test]
    fn gas_struts_stay_collinear_connected_and_bounded_across_full_opening_range() {
        let (terrain, car) = flat_terrain_and_car();
        let mut panels = sample_panels();
        panels.toggle_openings();
        for step_idx in 0..180 {
            panels.step(&car, &terrain, None, STEP);
            if step_idx < 5 {
                continue;
            }
            for (body_role, rod_role) in [
                (StrutRole::HoodLeftBody, StrutRole::HoodLeftRod),
                (StrutRole::HoodRightBody, StrutRole::HoodRightRod),
                (StrutRole::TailgateLeftBody, StrutRole::TailgateLeftRod),
                (StrutRole::TailgateRightBody, StrutRole::TailgateRightRod),
            ] {
                let Some((bs, bd, bl)) = panels.strut_placement(body_role) else {
                    continue;
                };
                let (rs, rd, rl) = panels.strut_placement(rod_role).unwrap();
                let dist = bs.distance(rs);
                assert!(bd.dot(-rd) > 0.9999, "non-collinear strut at step {step_idx}");
                assert!(bl + rl >= dist + 0.015, "disconnected strut at step {step_idx}");
                assert!(bl <= dist && rl <= dist, "strut poke-through at step {step_idx}");
            }
        }
    }

    #[test]
    fn mirror_rides_with_open_door_and_can_still_detach_independently() {
        let (terrain, car) = flat_terrain_and_car();
        let mut panels = sample_panels();
        panels.toggle_panel(PanelId::DoorL);
        for _ in 0..180 {
            panels.step(&car, &terrain, None, STEP);
        }
        let Some(PanelTransform::Local(mmat)) = panels.panel_transform(PanelId::MirrorL, car.pose()) else {
            panic!("mirror must stay local when attached to open door");
        };
        let moved = mmat.transform_point3(vec3(0.85, 0.14, 0.52));
        assert!(moved.x > 0.92, "mirror should swing outward with DoorL, got x={:.3}", moved.x);

        // Mirror can still detach independently while door is open
        panels.apply_impact(vec3(0.85, 0.14, 0.52), 20_000.0, car.pose(), Vec3::ZERO, REF_MASS_KG);
        assert_eq!(panels.slots[PanelId::MirrorL.index()].status, PanelStatus::Detached);
        assert_eq!(panels.slots[PanelId::DoorL.index()].status, PanelStatus::Intact);
    }

    #[test]
    fn open_door_collides_with_tree_trunk_slams_shut_or_tears_off() {
        use crate::drive::obstacles::{BillboardBasis, Obstacles};

        let (terrain, mut car) = flat_terrain_and_car();
        let mut panels = sample_panels();
        panels.toggle_panel(PanelId::DoorL);
        for _ in 0..180 {
            panels.step(&car, &terrain, None, STEP);
        }
        assert!(panels.slots[PanelId::DoorL.index()].angle < -0.80);

        // Place a real cylindrical tree trunk directly ahead of the swung-out left door (+X = left)
        let mut obs = Obstacles::default();
        obs.insert_trunk(vec3(1.40, -0.5, 0.35), 3.0, 0.16);

        // Drive forward at 36 km/h (10 m/s) -> tree trunk should slam the open door shut!
        car.velocity = vec3(0.0, 0.0, 10.0);
        let nearby = obs.at(BillboardBasis::new(Vec3::Z));
        let mut hit_events = 0;
        for _ in 0..20 {
            let evs = panels.step(&car, &terrain, Some(nearby), STEP);
            hit_events += evs.len();
        }
        assert!(hit_events > 0, "open door must register collision with tree trunk");
        assert!(
            !panels.slots[PanelId::DoorL.index()].open_requested,
            "forward tree hit should slam open door shut"
        );
        assert!(
            panels.slots[PanelId::DoorL.index()].angle > -0.65,
            "door angle should fold back away from tree trunk, got {:.2}",
            panels.slots[PanelId::DoorL.index()].angle
        );
    }

    #[test]
    fn rear_wing_dangles_on_one_side_flaps_in_wind_then_detaches_and_lands() {
        let (terrain, mut car) = flat_terrain_and_car();
        car.velocity = vec3(0.0, 0.0, 25.0); // 90 km/h
        let mut panels = sample_panels();

        // Hit left rear corner: breaks left wing mount only -> dangles from right mount!
        panels.apply_impact(
            vec3(0.55, 0.40, -1.75),
            25_000.0,
            car.pose(),
            vec3(0.0, 0.0, 25.0),
            REF_MASS_KG,
        );
        assert_eq!(
            panels.slots[PanelId::RearWing.index()].status,
            PanelStatus::LooseSide { surviving_left: false }
        );
        let mut min_a = f32::INFINITY;
        let mut max_a = f32::NEG_INFINITY;
        for _ in 0..120 {
            panels.step(&car, &terrain, None, STEP);
            let a = panels.slots[PanelId::RearWing.index()].angle;
            min_a = min_a.min(a);
            max_a = max_a.max(a);
        }
        assert!(max_a - min_a > 0.08, "dangling wing should flap in the wind: range={:.3}", max_a - min_a);

        // Second hard hit detaches wing completely -> flies and lands on terrain.
        panels.apply_impact(
            vec3(-0.55, 0.40, -1.75),
            35_000.0,
            car.pose(),
            vec3(0.0, 0.0, 25.0),
            REF_MASS_KG,
        );
        assert_eq!(panels.slots[PanelId::RearWing.index()].status, PanelStatus::Detached);
        for _ in 0..600 {
            panels.step(&car, &terrain, None, STEP);
        }
        let fly = panels.slots[PanelId::RearWing.index()].flying.unwrap();
        assert!(fly.body.position.y >= 0.0 && fly.body.position.y < 0.5);

        panels.reset();
        assert_eq!(panels.slots[PanelId::RearWing.index()].status, PanelStatus::Intact);
    }

    #[test]
    fn unlatched_hood_lifts_in_airflow_and_mirror_dangles_then_detaches() {
        let (terrain, mut car) = flat_terrain_and_car();
        car.velocity = vec3(0.0, 0.0, 28.0); // 100 km/h
        let mut panels = sample_panels();

        // Front hit unlatches hood -> airflow lifts it upward.
        panels.apply_impact(vec3(0.0, 0.0, 1.75), 28_000.0, car.pose(), vec3(0.0, 0.0, 28.0), REF_MASS_KG);
        assert_eq!(panels.slots[PanelId::Hood.index()].status, PanelStatus::Unlatched);
        for _ in 0..120 {
            panels.step(&car, &terrain, None, STEP);
        }
        assert!(panels.slots[PanelId::Hood.index()].angle < -0.5, "airflow should lift unlatched hood");

        // Side graze knocks left mirror loose -> dangles; heavier hit detaches it.
        panels.apply_impact(vec3(0.85, 0.14, 0.52), 600.0, car.pose(), vec3(0.0, 0.0, 4.0), REF_MASS_KG);
        assert!(matches!(panels.slots[PanelId::MirrorL.index()].status, PanelStatus::LooseSide { .. }));
        panels.apply_impact(vec3(0.85, 0.14, 0.52), 18_000.0, car.pose(), vec3(0.0, 0.0, 28.0), REF_MASS_KG);
        assert_eq!(panels.slots[PanelId::MirrorL.index()].status, PanelStatus::Detached);
    }

    #[test]
    fn toggle_panel_opens_only_targeted_opening() {
        let (terrain, car) = flat_terrain_and_car();
        let mut panels = sample_panels();
        panels.toggle_panel(PanelId::Hood);
        for _ in 0..180 {
            panels.step(&car, &terrain, None, STEP);
        }
        assert!(panels.slots[PanelId::Hood.index()].angle < -0.75);
        assert_eq!(panels.slots[PanelId::Tailgate.index()].angle, 0.0);
        assert_eq!(panels.slots[PanelId::DoorL.index()].angle, 0.0);
    }

    #[test]
    fn latch_zone_polygon_deformation_pops_opening_unlatched() {
        use crate::drive::damage::{ShellDeformation, ShellLayer};

        let (_, car) = flat_terrain_and_car();
        let mut panels = sample_panels();
        let hood_latch = panels.slots[PanelId::Hood.index()].geom.latch_local;
        let (mut shell, _) = ShellDeformation::from_body_positions(
            [
                (hood_latch, ShellLayer::Exterior),
                (vec3(0.0, 0.0, -1.85), ShellLayer::Exterior),
            ],
            [Vec3::ZERO; 4],
            [0.0; 4],
        );
        // Crumple the hood front latch zone (~15 km/h = 10.7 kJ -> ~5 cm dent >= 3.2 cm).
        shell.apply_impact(hood_latch, Vec3::NEG_Z, 10_700.0, REF_MASS_KG);
        panels.check_latch_deformation(&shell);
        assert_eq!(panels.slots[PanelId::Hood.index()].status, PanelStatus::Unlatched);
        assert_eq!(panels.slots[PanelId::Tailgate.index()].status, PanelStatus::Intact);
        assert_eq!(panels.slots[PanelId::DoorL.index()].status, PanelStatus::Intact);

        // Direct 8 kJ hit on left door handle also pops DoorL unlatched.
        let door_latch = panels.slots[PanelId::DoorL.index()].geom.latch_local;
        panels.apply_impact(door_latch, 8_000.0, car.pose(), Vec3::ZERO, REF_MASS_KG);
        assert_eq!(panels.slots[PanelId::DoorL.index()].status, PanelStatus::Unlatched);
    }

    #[test]
    fn dangling_mirror_and_rear_wing_tear_off_on_heavy_landing_and_scale_rear_aero() {
        let mut panels = sample_panels();
        let (terrain, mut car) = flat_terrain_and_car();

        assert_eq!(panels.rear_aero_scale(), 1.0);

        // Light graze knocks left mirror into LooseSide (dangling).
        panels.apply_impact(vec3(0.85, 0.14, 0.52), 600.0, car.pose(), Vec3::ZERO, REF_MASS_KG);
        assert!(matches!(
            panels.slots[PanelId::MirrorL.index()].status,
            PanelStatus::LooseSide { .. }
        ));

        // Moderate rear-left impact breaks left wing mount -> LooseSide & 50% rear aero.
        panels.apply_impact(vec3(0.55, 1.20, -1.70), 25_000.0, car.pose(), Vec3::ZERO, REF_MASS_KG);
        assert!(matches!(
            panels.slots[PanelId::RearWing.index()].status,
            PanelStatus::LooseSide { surviving_left: false }
        ));
        assert_eq!(panels.rear_aero_scale(), 0.5);

        // First step primes prev_vel3 (0 G) -> both remain attached.
        car.velocity.y = -5.0;
        panels.step(&car, &terrain, None, 1.0 / 120.0);
        assert!(matches!(
            panels.slots[PanelId::MirrorL.index()].status,
            PanelStatus::LooseSide { .. }
        ));
        assert!(matches!(
            panels.slots[PanelId::RearWing.index()].status,
            PanelStatus::LooseSide { .. }
        ));

        // Sustained heavy landing jolt: vertical_speed ramps up across 8 frames (~10 G filtered).
        for k in 1..=8 {
            car.velocity.y = -5.0 + k as f32 * 0.9;
            panels.step(&car, &terrain, None, 1.0 / 120.0);
        }
        assert_eq!(panels.slots[PanelId::MirrorL.index()].status, PanelStatus::Detached);
        assert_eq!(panels.slots[PanelId::RearWing.index()].status, PanelStatus::Detached);
        assert_eq!(panels.rear_aero_scale(), 0.0);
        assert!(panels.local_transforms()[PanelId::MirrorL.index()].is_none());
        assert!(panels.local_transforms()[PanelId::RearWing.index()].is_none());
    }

    #[test]
    fn direct_mirror_scrape_loosens_then_detaches_mirror() {
        let mut panels = sample_panels();
        let (_, car) = flat_terrain_and_car();
        let mirror_center = panels.slots[PanelId::MirrorL.index()].geom.center;

        // Low-energy direct tree scrape (~15 km/h, 380 J normal energy) loosens mirror.
        panels.apply_impact_ex(
            mirror_center,
            380.0,
            car.pose(),
            vec3(0.0, 0.0, 4.2),
            REF_MASS_KG,
            true,
        );
        assert!(matches!(
            panels.slots[PanelId::MirrorL.index()].status,
            PanelStatus::LooseSide { .. }
        ));

        // Direct scrape at ~40 km/h (3.5 kJ) snaps it clean off into Detached.
        panels.apply_impact_ex(
            mirror_center,
            3_500.0,
            car.pose(),
            vec3(0.0, 0.0, 11.0),
            REF_MASS_KG,
            true,
        );
        assert_eq!(
            panels.slots[PanelId::MirrorL.index()].status,
            PanelStatus::Detached
        );
    }

    #[test]
    fn open_hood_tears_off_at_high_speed_and_wind_pushes_open_door_shut() {
        let mut panels = sample_panels();
        let (terrain, mut car) = flat_terrain_and_car();

        // Unlatch hood and swing it open; high speed (~135 km/h) rips it off.
        panels.slots[PanelId::Hood.index()].status = PanelStatus::Unlatched;
        panels.slots[PanelId::Hood.index()].angle = -1.10;
        // Unlatch left door wide open; forward wind pushes it toward closed.
        panels.slots[PanelId::DoorL.index()].status = PanelStatus::Unlatched;
        panels.slots[PanelId::DoorL.index()].angle = -1.20;

        car.velocity = vec3(0.0, 0.0, 38.0);
        for _ in 0..30 {
            panels.step(&car, &terrain, None, 1.0 / 120.0);
        }
        assert_eq!(
            panels.slots[PanelId::Hood.index()].status,
            PanelStatus::Detached
        );
        assert!(
            panels.slots[PanelId::DoorL.index()].angle > -1.15,
            "forward wind should push open door toward closed, got {}",
            panels.slots[PanelId::DoorL.index()].angle
        );
    }

    #[test]
    fn clean_road_bumps_keep_mirrors_intact_while_extreme_crash_g_loosens_them() {
        let mut panels = sample_panels();
        let (terrain, mut car) = flat_terrain_and_car();
        car.velocity.y = -4.2;
        panels.step(&car, &terrain, None, 1.0 / 120.0);
        // Single-frame 14 G Finland crest/bump spike: intact mirrors must stay intact!
        car.velocity.y = -3.05;
        panels.step(&car, &terrain, None, 1.0 / 120.0);
        assert_eq!(panels.slots[PanelId::MirrorL.index()].status, PanelStatus::Intact);
        assert_eq!(panels.slots[PanelId::MirrorR.index()].status, PanelStatus::Intact);

        // Sustained extreme horizontal crash deceleration (> 11 G filtered) loosens intact mirrors
        // progressively (Intact -> LooseSide, never skipping straight to Detached in one tick).
        let mut crash_panels = sample_panels();
        car.velocity = vec3(0.0, 0.0, 35.0);
        crash_panels.step(&car, &terrain, None, 1.0 / 120.0);
        let mut saw_loose = false;
        for k in 1..=16 {
            car.velocity = vec3(0.0, 0.0, (35.0 - k as f32 * 1.15).max(0.0));
            crash_panels.step(&car, &terrain, None, 1.0 / 120.0);
            if matches!(
                crash_panels.slots[PanelId::MirrorL.index()].status,
                PanelStatus::LooseSide { .. }
            ) {
                saw_loose = true;
                break;
            }
        }
        assert!(saw_loose, "sustained extreme crash G should loosen intact mirrors");
        assert!(matches!(
            crash_panels.slots[PanelId::MirrorR.index()].status,
            PanelStatus::LooseSide { .. }
        ));
    }

    #[test]
    fn loose_wing_and_bumper_droop_downward_and_keep_intact_mount_flush() {
        for surviving_left in [true, false] {
            let drop_sgn = if surviving_left { 1.0 } else { -1.0 };
            let pivot = if surviving_left {
                vec3(0.75, 0.40, -1.80)
            } else {
                vec3(-0.75, 0.40, -1.80)
            };
            let free_pt = if surviving_left {
                vec3(-0.75, 0.40, -1.80)
            } else {
                vec3(0.75, 0.40, -1.80)
            };
            let flex = PanelFlex {
                surviving_left,
                material: PanelMaterial::Composite,
                rot: vec3(0.10, -drop_sgn * 0.20, drop_sgn * 0.35),
                pivot,
                x_min: -0.75,
                x_max: 0.75,
            };
            // Intact mount pivot stays 100% flush (zero displacement).
            assert_eq!(flex.apply_to_point(pivot), pivot);
            // Broken free tip ALWAYS droops downward (-Y) AND preserves exact length (zero stretching)!
            let moved = flex.apply_to_point(free_pt);
            assert!(
                moved.y < free_pt.y - 0.25,
                "surviving_left={surviving_left}: expected downward droop, got y={} vs {}",
                moved.y,
                free_pt.y
            );
            assert!(
                ((moved - pivot).length() - (free_pt - pivot).length()).abs() < 1e-4,
                "panel must never stretch like chewing gum: len {} vs {}",
                (moved - pivot).length(),
                (free_pt - pivot).length()
            );
        }
    }

    #[test]
    fn side_hit_damages_only_struck_mount_volume_leaving_opposite_mount_intact() {
        let mut panels = sample_panels();
        let (_, car) = flat_terrain_and_car();
        let left_mount = panels.slots[PanelId::RearBumper.index()].geom.mount_left;
        // Strike directly on the left rear bumper mount (+X).
        panels.apply_impact(left_mount, 40_000.0, car.pose(), Vec3::ZERO, REF_MASS_KG);
        let slot = &panels.slots[PanelId::RearBumper.index()];
        assert!(matches!(
            slot.status,
            PanelStatus::LooseSide { surviving_left: false }
        ));
        assert_eq!(slot.mount_left, 0.0);
        // Opposite (right) mount is > 0.55 m away and must stay 100% intact!
        assert!(
            (slot.mount_right - 1.0).abs() < 1e-5,
            "opposite mount should remain intact (1.0), got {}",
            slot.mount_right
        );
    }

    #[test]
    fn polymer_bumper_recovers_via_shape_memory_while_steel_door_keeps_bend() {
        let mut panels = sample_panels();
        let (terrain, mut car) = flat_terrain_and_car();
        car.velocity = vec3(0.0, 0.0, 28.0); // ~100 km/h
        let left_mount = panels.slots[PanelId::RearBumper.index()].geom.mount_left;
        panels.apply_impact(left_mount, 50_000.0, car.pose(), Vec3::ZERO, REF_MASS_KG);
        let initial_bumper_plastic = panels.slots[PanelId::RearBumper.index()].plastic_rot.length();
        assert!(initial_bumper_plastic > 0.25);

        // Give steel door a permanent bend too.
        panels.slots[PanelId::DoorL.index()].status = PanelStatus::Unlatched;
        panels.slots[PanelId::DoorL.index()].plastic_rot = vec3(-0.08, 0.0, 0.06);
        let initial_door_plastic = panels.slots[PanelId::DoorL.index()].plastic_rot.length();

        // Drive for 5 seconds at 100 km/h: polymer recovers ~80% toward residual crease (no runaway!),
        // while steel door keeps 100% of its permanent bend.
        for _ in 0..600 {
            panels.step(&car, &terrain, None, 1.0 / 120.0);
        }
        let final_bumper_plastic = panels.slots[PanelId::RearBumper.index()].plastic_rot.length();
        let final_door_plastic = panels.slots[PanelId::DoorL.index()].plastic_rot.length();
        assert!(
            final_bumper_plastic < initial_bumper_plastic * 0.45,
            "polymer bumper should recover via shape memory: initial={initial_bumper_plastic:.3}, final={final_bumper_plastic:.3}"
        );
        assert!(
            final_door_plastic >= initial_door_plastic - 1e-4,
            "steel door must keep its permanent bend: initial={initial_door_plastic:.3}, final={final_door_plastic:.3}"
        );
    }

    #[test]
    fn hanging_bumper_collides_with_ground_and_emits_scrape_spark_event() {
        let mut panels = sample_panels();
        let (terrain, mut car) = flat_terrain_and_car();
        car.velocity = vec3(0.0, 0.0, 15.0);
        car.position.y = 0.20; // Low ride so drooping bumper touches ground
        let left_mount = panels.slots[PanelId::RearBumper.index()].geom.mount_left;
        panels.apply_impact(left_mount, 50_000.0, car.pose(), Vec3::ZERO, REF_MASS_KG);
        // Push broken left side downward into the ground.
        panels.slots[PanelId::RearBumper.index()].plastic_rot = vec3(0.0, 0.0, -0.55);
        let events = panels.step(&car, &terrain, None, 1.0 / 120.0);
        assert!(
            events.iter().any(|ev| ev.is_scrape),
            "hanging bumper scraping ground at speed should emit a scrape/spark event"
        );
    }

    #[test]
    fn loose_and_unlatched_panels_are_excluded_from_rigid_car_collider() {
        let mut panels = sample_panels();
        let (_, car) = flat_terrain_and_car();
        // Intact closed panels stay in the rigid CarCollider.
        assert!(panels.collider_transforms()[PanelId::RearBumper.index()].is_some());
        assert!(panels.collider_transforms()[PanelId::DoorL.index()].is_some());

        // LooseSide bumper is excluded so it can never trap the car in a wall or lift it.
        let left_mount = panels.slots[PanelId::RearBumper.index()].geom.mount_left;
        panels.apply_impact(left_mount, 50_000.0, car.pose(), Vec3::ZERO, REF_MASS_KG);
        assert!(panels.collider_transforms()[PanelId::RearBumper.index()].is_none());

        // Unlatched door is also excluded from the rigid CarCollider.
        panels.slots[PanelId::DoorL.index()].status = PanelStatus::Unlatched;
        assert!(panels.collider_transforms()[PanelId::DoorL.index()].is_none());
    }

    #[test]
    fn loose_rear_wing_and_bumper_stay_outside_car_body_and_deform_outward() {
        let (terrain, mut car) = flat_terrain_and_car();
        car.velocity = vec3(0.0, 0.0, 28.0);
        for surviving_left in [true, false] {
            let mut panels = sample_panels();
            let drop_sgn = if surviving_left { 1.0 } else { -1.0 };
            let wing = &mut panels.slots[PanelId::RearWing.index()];
            wing.status = PanelStatus::LooseSide { surviving_left };
            wing.plastic_rot = vec3(0.35, drop_sgn * 0.30, drop_sgn * 0.40);
            wing.elastic_rot = vec3(0.15, drop_sgn * 0.10, drop_sgn * 0.15);
            let mut steady_sparks = 0;
            for step_i in 0..60 {
                let evs = panels.step(&car, &terrain, None, 1.0 / 120.0);
                if step_i >= 10 {
                    steady_sparks += evs.iter().filter(|e| e.is_scrape).count();
                }
            }
            let geom = panels.slots[PanelId::RearWing.index()].geom;
            let pivot = if surviving_left {
                geom.mount_left
            } else {
                geom.mount_right
            };
            let (flex, _) = panels.panel_flex(PanelId::RearWing).unwrap();
            assert!(
                panels.slots[PanelId::RearWing.index()].angle.abs() < 0.45,
                "l'aileron ne doit pas se relever Ã  la verticale : angle={:.2}",
                panels.slots[PanelId::RearWing.index()].angle
            );
            assert_eq!(
                steady_sparks, 0,
                "un aileron qui vibre en l'air ne doit pas Ã©mettre d'Ã©tincelles permanentes"
            );
            for c in panel_box_corners(geom.min, geom.max, |p| flex.apply_to_point(p)) {
                if (c.x - pivot.x).abs() < 0.22 {
                    continue;
                }
                assert!(
                    c.y >= geom.min.y - 0.03,
                    "l'aileron ne doit pas tomber dans le hayon (surviving_left={surviving_left}) : c.y={:.3} < {:.3}",
                    c.y,
                    geom.min.y
                );
                assert!(
                    c.z <= geom.max.z + 0.03,
                    "l'aileron ne doit pas basculer dans la lunette arriÃ¨re : c.z={:.3} > {:.3}",
                    c.z,
                    geom.max.z
                );
            }
        }
    }

    #[test]
    fn detached_panels_collide_with_each_other_and_emit_sparks() {
        let mut panels = sample_panels();
        let (terrain, car) = flat_terrain_and_car();
        panels.detach_panel(PanelId::Hood, car.pose(), Vec3::ZERO, Vec3::ZERO);
        panels.detach_panel(PanelId::FrontBumper, car.pose(), Vec3::ZERO, Vec3::ZERO);
        let fa = panels.slots[PanelId::Hood.index()].flying.as_mut().unwrap();
        fa.body.position = car.position + vec3(5.0, 1.0, 0.0);
        fa.body.velocity = vec3(0.0, 0.0, 6.0);
        fa.body.wake();
        let fb = panels.slots[PanelId::FrontBumper.index()]
            .flying
            .as_mut()
            .unwrap();
        fb.body.position = car.position + vec3(5.0, 1.0, 0.65);
        fb.body.velocity = vec3(0.0, 0.0, -6.0);
        fb.body.wake();

        let events = panels.step(&car, &terrain, None, 1.0 / 120.0);
        assert!(
            events.iter().any(|ev| ev.is_scrape && ev.audio_strength >= 1.5),
            "deux panneaux dÃ©tachÃ©s qui se percutent doivent Ã©mettre des Ã©tincelles"
        );
    }

    #[test]
    fn detached_panel_bounces_off_car_body_and_emits_deformation_event() {
        let mut panels = sample_panels();
        let (terrain, car) = flat_terrain_and_car();
        // Spawn a detached hood right in front of the car nose moving inward (-Z) at 10 m/s.
        panels.detach_panel(PanelId::Hood, car.pose(), Vec3::ZERO, Vec3::ZERO);
        let front_z = panels.body_max.z + 0.35;
        let fly = panels.slots[PanelId::Hood.index()].flying.as_mut().unwrap();
        fly.body.position = car.position + vec3(0.0, 0.20, front_z);
        fly.body.rotation = Quat::IDENTITY;
        fly.body.velocity = vec3(0.0, 0.0, -10.0);
        fly.body.angular_velocity = Vec3::ZERO;
        fly.body.wake();

        let events = panels.step(&car, &terrain, None, 1.0 / 120.0);
        let fly = panels.slots[PanelId::Hood.index()].flying.as_ref().unwrap();
        assert!(
            fly.body.velocity.z > 0.0,
            "le panneau dÃ©tachÃ© doit rebondir vers l'extÃ©rieur (+Z) : {:?}",
            fly.body.velocity
        );
        assert!(
            events.iter().any(|ev| ev.energy_j > 0.0),
            "le contact d'un panneau dÃ©tachÃ© contre la caisse doit Ã©mettre une Ã©nergie de dÃ©formation"
        );
    }

    #[test]
    fn broken_rear_bumper_occludes_exhaust_acoustics_when_blocking_tailpipe() {
        let mut panels = sample_panels();
        let (_, car) = flat_terrain_and_car();
        let exhaust_local = vec3(0.45, -0.35, -1.80);
        let listener_local = vec3(0.0, 1.0, -5.0);
        // Intact bumper has its cutout clear -> zero occlusion.
        assert_eq!(
            panels.exhaust_occlusion(exhaust_local, listener_local, car.pose()),
            0.0
        );
        // Broken rear bumper hanging across the exhaust exit -> strong occlusion.
        let bumper = &mut panels.slots[PanelId::RearBumper.index()];
        bumper.status = PanelStatus::LooseSide {
            surviving_left: false,
        };
        bumper.plastic_rot = vec3(0.0, 0.08, -0.10);
        bumper.elastic_rot = Vec3::ZERO;
        let occ = panels.exhaust_occlusion(exhaust_local, listener_local, car.pose());
        assert!(
            occ > 0.4,
            "un pare-chocs arriÃ¨re cassÃ© devant l'Ã©chappement doit Ã©touffer le son : occ={occ:.2}"
        );
        // Detached bumper far away -> zero occlusion again.
        panels.detach_panel(PanelId::RearBumper, car.pose(), Vec3::ZERO, Vec3::ZERO);
        panels.slots[PanelId::RearBumper.index()]
            .flying
            .as_mut()
            .unwrap()
            .body
            .position = car.position + vec3(10.0, 0.0, 0.0);
        assert_eq!(
            panels.exhaust_occlusion(exhaust_local, listener_local, car.pose()),
            0.0
        );
    }

    #[test]
    fn panel_and_strut_names_accept_standard_english_aliases() {
        assert_eq!(PanelId::from_model_name("Hood_Main"), Some(PanelId::Hood));
        assert_eq!(PanelId::from_model_name("bonnet_01"), Some(PanelId::Hood));
        assert_eq!(PanelId::from_model_name("trunk_lid"), Some(PanelId::Tailgate));
        assert_eq!(PanelId::from_model_name("spoiler_wrc"), Some(PanelId::RearWing));
        assert_eq!(PanelId::from_model_name("front_bumper"), Some(PanelId::FrontBumper));
        assert_eq!(PanelId::from_model_name("bumper_rear"), Some(PanelId::RearBumper));
        assert_eq!(PanelId::from_model_name("door_l"), Some(PanelId::DoorL));
        assert_eq!(PanelId::from_model_name("right_door"), Some(PanelId::DoorR));
        assert_eq!(PanelId::from_model_name("wing_mirror_l"), Some(PanelId::MirrorL));
        assert_eq!(PanelId::from_model_name("mirror_r"), Some(PanelId::MirrorR));

        assert_eq!(
            StrutRole::from_model_name("strut_hood_l_body"),
            Some(StrutRole::HoodLeftBody)
        );
        assert_eq!(
            StrutRole::from_model_name("hood_strut_r_rod"),
            Some(StrutRole::HoodRightRod)
        );
        assert_eq!(
            StrutRole::from_model_name("trunk_strut_l_body"),
            Some(StrutRole::TailgateLeftBody)
        );
        assert_eq!(
            StrutRole::from_model_name("tailgate_strut_r_rod"),
            Some(StrutRole::TailgateRightRod)
        );
    }

    #[test]
    fn panels_spec_maps_nodes_and_overrides_anchors_and_material() {
        let json = r#"{
            "nodes": [
                { "node": "custom_carbon_lid", "panel": "hood" }
            ],
            "overrides": [
                {
                    "panel": "front_bumper",
                    "material": "composite",
                    "mount_left": [0.70, 0.30, 1.85],
                    "mount_right": [-0.70, 0.30, 1.85]
                },
                {
                    "panel": "hood",
                    "open_angle_deg": -65.0
                }
            ]
        }"#;
        let spec: PanelsSpec = serde_json::from_str(json).expect("valid PanelsSpec JSON");
        spec.validate().expect("valid PanelsSpec");
        assert_eq!(spec.resolve_model_name("custom_carbon_lid_01"), Some(PanelId::Hood));

        let mut bounds = [(false, Vec3::ZERO, Vec3::ZERO); PANEL_COUNT];
        bounds[PanelId::Hood.index()] = (true, vec3(-0.7, 0.6, 0.5), vec3(0.7, 0.75, 1.8));
        bounds[PanelId::FrontBumper.index()] =
            (true, vec3(-0.8, 0.15, 1.7), vec3(0.8, 0.55, 1.95));
        let sys = PanelSystem::from_bounds_with_spec(bounds, Some(&spec));
        assert!(
            (sys.slots[PanelId::Hood.index()].geom.open_angle_rad - (-65.0_f32).to_radians())
                .abs()
                < 1e-5
        );
        assert_eq!(
            sys.slots[PanelId::FrontBumper.index()].geom.material_override,
            Some(PanelMaterial::Composite)
        );
        assert_eq!(
            sys.slots[PanelId::FrontBumper.index()].geom.mount_left,
            vec3(0.70, 0.30, 1.85)
        );
    }

    #[test]
    fn latch_local_override_moves_latch_volume() {
        let json = r#"{
            "overrides": [
                {
                    "panel": "hood",
                    "latch_local": [0.12, 0.65, 1.92]
                }
            ]
        }"#;
        let spec: PanelsSpec = serde_json::from_str(json).expect("valid PanelsSpec JSON");
        let mut bounds = [(false, Vec3::ZERO, Vec3::ZERO); PANEL_COUNT];
        bounds[PanelId::Hood.index()] = (true, vec3(-0.7, 0.6, 0.5), vec3(0.7, 0.75, 1.8));
        let sys = PanelSystem::from_bounds_with_spec(bounds, Some(&spec));
        let geom = &sys.slots[PanelId::Hood.index()].geom;
        assert_eq!(geom.latch_local, vec3(0.12, 0.65, 1.92));
        let Some(VolumeShape::Box { min, max }) = geom.latch_vol else {
            panic!("hood should have a latch volume");
        };
        let vol_center = (min + max) * 0.5;
        assert!(
            vol_center.distance(vec3(0.12, 0.65, 1.92)) < 1e-4,
            "latch_vol center {vol_center:?} did not follow latch_local override"
        );
    }

    #[test]
    fn flying_debris_collides_with_lower_indexed_resting_debris() {
        let (_, car) = flat_terrain_and_car();
        let mut sys = sample_panels();
        let a = PanelId::Hood.index();
        let b = PanelId::Tailgate.index();
        assert!(b > a);
        sys.slots[a].status = PanelStatus::Detached;
        let mut fly_a = FlyingPanel::new(
            PanelId::Hood,
            vec3(0.0, 0.5, 0.0),
            Quat::IDENTITY,
            vec3(0.7, 0.08, 0.5),
            Vec3::ZERO,
            Vec3::ZERO,
        );
        fly_a.body.sleeping = true;
        sys.slots[a].flying = Some(fly_a);
        sys.slots[b].status = PanelStatus::Detached;
        let fly_b = FlyingPanel::new(
            PanelId::Tailgate,
            vec3(0.0, 0.5, 0.65),
            Quat::IDENTITY,
            vec3(0.65, 0.25, 0.35),
            vec3(0.0, 0.0, -5.0),
            Vec3::ZERO,
        );
        sys.slots[b].flying = Some(fly_b);
        let mut events = Vec::new();
        sys.resolve_panel_to_panel_collisions(car.pose(), Vec3::ZERO, 1.0 / 120.0, &mut events);
        let fly_a = sys.slots[a].flying.unwrap();
        assert!(
            !fly_a.body.sleeping,
            "lower-indexed resting panel should wake when hit by higher-indexed flying panel"
        );
        assert!(
            fly_a.body.velocity.length() > 0.1,
            "lower-indexed resting panel should receive collision impulse"
        );
    }

    #[test]
    fn sleeping_flat_hood_wakes_on_wheel_rollover_and_aerodynamic_wake() {
        let (terrain, mut car) = flat_terrain_and_car();
        let mut panels = sample_panels();
        panels.detach_panel(PanelId::Hood, car.pose(), Vec3::ZERO, Vec3::ZERO);
        {
            let fly = panels.slots[PanelId::Hood.index()].flying.as_mut().unwrap();
            fly.body.position = vec3(0.70, 0.06, 5.0);
            fly.body.rotation = Quat::IDENTITY;
            fly.body.velocity = Vec3::ZERO;
            fly.body.angular_velocity = Vec3::ZERO;
            fly.body.sleeping = true;
            fly.body.sync_previous();
        }
        // 1. Drive back over the left side of the sleeping flat hood at 45 km/h.
        car.set_rolling_velocity(vec2(0.0, 12.5), panels.axles);
        for _ in 0..80 {
            car.position += car.velocity * STEP;
            panels.step(&car, &terrain, None, STEP);
        }
        let fly = panels.slots[PanelId::Hood.index()].flying.unwrap();
        assert!(
            fly.body.position.distance(vec3(0.70, 0.06, 5.0)) > 0.35,
            "hood should slide/flip when driven over, got {:?}",
            fly.body.position
        );
        assert!(
            fly.body.position.y >= 0.0,
            "hood must never be pushed underground, got y={:.3}",
            fly.body.position.y
        );

        // 2. Sleep it beside the lane and pass close at 105 km/h -> aerodynamic wake wakes & moves it!
        {
            let fly = panels.slots[PanelId::Hood.index()].flying.as_mut().unwrap();
            fly.body.position = vec3(1.65, 0.06, 20.0);
            fly.body.rotation = Quat::IDENTITY;
            fly.body.velocity = Vec3::ZERO;
            fly.body.angular_velocity = Vec3::ZERO;
            fly.body.sleeping = true;
            fly.body.sync_previous();
        }
        car.position = vec3(0.0, 0.0, 14.0);
        car.set_rolling_velocity(vec2(0.0, 29.0), panels.axles);
        let mut woke = false;
        for _ in 0..60 {
            car.position += car.velocity * STEP;
            panels.step(&car, &terrain, None, STEP);
            if !panels.slots[PanelId::Hood.index()].flying.unwrap().body.sleeping {
                woke = true;
            }
        }
        assert!(woke, "passing car at 105 km/h should wake the resting flat hood via aero wake");
    }
