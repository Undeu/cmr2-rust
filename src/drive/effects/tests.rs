use super::*;
    use super::renderer::stamps;

    use crate::{
        archive, decode,
        drive::{
            obstacles::{BillboardBasis, CarCollider, Obstacles},
            physics::Controls,
            suspension::Axles,
        },
    };

    fn strip(left: u16, right: u16) -> (Terrain, Car, Axles) {
        let terrain = Terrain::from_geometry(
            vec![
                vec3(-35.0, 0.0, -50.0),
                vec3(0.0, 0.0, -50.0),
                vec3(35.0, 0.0, -50.0),
                vec3(-35.0, 0.0, 150.0),
                vec3(0.0, 0.0, 150.0),
                vec3(35.0, 0.0, 150.0),
            ],
            [
                (left, vec![[1, 4, 2], [2, 4, 5]]),
                (right, vec![[0, 3, 1], [1, 3, 4]]),
            ],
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
        let ground = terrain.ground(Vec2::ZERO, 0.0).unwrap();
        let car = Car::at_start(Vec3::ZERO, 0.0, ground, axles);
        (terrain, car, axles)
    }

    fn roll(left: u16, right: u16, weather: Weather) -> (Terrain, Car, Effects) {
        let (terrain, mut car, axles) = strip(left, right);
        car.set_rolling_velocity(vec2(0.0, 22.0), axles);
        let mut effects = Effects::new(weather, None, false, None);
        let obstacles = Obstacles::default();
        let collider = CarCollider::single(Vec::new());
        for _ in 0..60 {
            assert!(car.step(
                Controls::default(),
                &terrain,
                obstacles.at(BillboardBasis::new(Vec3::Z)),
                &collider,
                axles,
            ));
            effects.tick(&car, &terrain, car.position - Vec3::Z * 5.0, true, None);
        }
        (terrain, car, effects)
    }

    #[test]
    fn sprays_both_water_depths_using_independent_physical_contacts() {
        let (terrain, mut car, mut effects) = roll(SHALLOW_WATER, DEEP_WATER, Weather::Clear);
        assert_eq!(
            car.tire_contacts.map(|contact| contact.surface),
            [SHALLOW_WATER, DEEP_WATER, SHALLOW_WATER, DEEP_WATER]
        );
        assert!(effects.gpu_pending_count() > 20, "water contacts should emit GPU spray droplets");
        assert!(effects.pending_gpu_emitters.iter().any(|e| e.pos_count[0] > 0.0));
        assert!(effects.pending_gpu_emitters.iter().any(|e| e.pos_count[0] < 0.0));
        assert!(effects.smoke.iter().any(|s| s.kind == SmokeKind::WaterMist));
        assert!(effects.marks.is_empty());
        effects.pending_gpu_emitters.clear();
        effects.particles.clear();
        effects.smoke.clear();
        car.suspension_contacts
            .iter_mut()
            .for_each(|wheel| wheel.tire_load = 0.0);
        for _ in 0..12 {
            effects.tick(&car, &terrain, car.position, true, None);
        }
        assert!(effects.particles.is_empty());
        assert_eq!(effects.gpu_pending_count(), 0);
        assert!(effects.smoke.is_empty());
    }

    #[test]
    fn distinguishes_dry_ground_mud_snow_and_rain() {
        let (_, _, effects) = roll(13, 21, Weather::Clear);
        assert!(
            effects
                .pending_gpu_emitters
                .iter()
                .any(|e| (e.params_b[1].to_bits() & 0xF) == PARTICLE_KIND_GRAVEL)
        );
        assert!(
            effects
                .pending_gpu_emitters
                .iter()
                .any(|e| (e.params_b[1].to_bits() & 0xF) == PARTICLE_KIND_GRASS_LEAF)
        );
        assert!(effects.smoke.iter().any(|s| s.kind == SmokeKind::GravelDust));
        let (_, _, effects) = roll(MUD, SNOW_BANK, Weather::Snow(0.8));
        assert!(effects.smoke.iter().any(|s| s.kind == SmokeKind::MudMist));
        assert!(effects.smoke.iter().any(|s| s.kind == SmokeKind::SnowPlume));
        assert!(
            effects
                .pending_gpu_emitters
                .iter()
                .any(|e| (e.params_b[1].to_bits() & 0xF) == PARTICLE_KIND_MUD_CLUMP)
        );
        assert!(
            effects
                .pending_gpu_emitters
                .iter()
                .any(|e| (e.params_b[1].to_bits() & 0xF) == PARTICLE_KIND_SNOW_POWDER)
        );
        assert!(effects.particles.iter().any(|p| p.motion == Motion::Flake));
        let (_, _, effects) = roll(ASPHALT, 26, Weather::Rain(0.8));
        assert!(effects.smoke.iter().any(|s| s.kind == SmokeKind::WaterMist));
        assert!(
            effects
                .pending_gpu_emitters
                .iter()
                .any(|e| (e.params_b[1].to_bits() & 0xF) == PARTICLE_KIND_WATER_DROP)
        );
        assert!(effects.particles.iter().any(|p| p.motion == Motion::Streak));
        assert!(effects.particles.iter().any(|p| p.motion == Motion::Ground));
        assert_eq!(Weather::from_menu(6, false), Weather::Rain(1.0));
        assert_eq!(Weather::from_menu(8, false), Weather::Snow(0.72));
    }

    #[test]
    fn wheel_particles_and_smoke_keep_the_uv_texture_color_of_their_contact() {
        use crate::drive::{
            ground_color::GroundColors,
            stage_model::{GroundMaterial, StageVertex},
        };
        use image_dds::{ImageFormat, Surface};

        let (mut terrain, mut car, mut effects) = roll(13, 13, Weather::Clear);
        let materials: Vec<_> = [
            (0.0, 35.0, [200, 80, 20, 255]),
            (-35.0, 0.0, [30, 140, 60, 255]),
        ]
        .into_iter()
        .map(|(left, right, pixel)| {
            let mut texture = Cursor::new(Vec::new());
            Surface {
                width: 1,
                height: 1,
                depth: 1,
                layers: 1,
                mipmaps: 1,
                image_format: ImageFormat::Rgba8Unorm,
                data: pixel,
            }
            .to_dds()
            .unwrap()
            .write(&mut texture)
            .unwrap();
            let points = [
                vec3(left, 0.0, -50.0),
                vec3(right, 0.0, -50.0),
                vec3(left, 0.0, 150.0),
                vec3(right, 0.0, 150.0),
            ];
            GroundMaterial {
                name: "test_ground".to_owned(),
                repeat: false,
                texture: texture.into_inner(),
                vertices: [0, 2, 1, 1, 2, 3]
                    .map(|i| StageVertex {
                        position: points[i],
                        normal: Vec3::Y,
                        uv: Vec2::ZERO,
                    })
                    .to_vec(),
            }
        })
        .collect();
        terrain.ground_colors = GroundColors::new(&materials).unwrap();
        effects.reset();
        for contact in &mut car.suspension_contacts {
            contact.patch_velocity = contact.patch_forward * 20.0 + Vec3::X * 10.0;
            contact.tire.tread_speed = 22.0;
        }
        for _ in 0..30 {
            effects.wheel_effects(&car, &terrain);
        }
        assert!(effects.gpu_pending_count() > 20);
        assert!(effects.smoke.iter().any(|s| s.kind == SmokeKind::GravelDust));
        let mut sides = [0; 2];
        for puff in &effects.smoke {
            let expected = if puff.position.x > 0.0 {
                sides[0] += 1;
                [200, 80, 20]
            } else {
                sides[1] += 1;
                [30, 140, 60]
            };
            for (actual, expected) in [puff.color.r, puff.color.g, puff.color.b]
                .into_iter()
                .zip(expected)
            {
                assert!((actual - expected as f32 / 255.0).abs() < 0.002);
            }
        }
        assert!(sides.into_iter().all(|count| count > 0));
    }

    #[test]
    fn smoke_s_curve_fades_in_smoothly_and_dissolves_with_zero_end_slope() {
        let mut puff = SmokePuff {
            position: Vec3::Y * 0.3,
            previous: Vec3::Y * 0.3,
            velocity: Vec3::ZERO,
            r0: 0.22,
            r_max: 2.2,
            life: 4.0,
            age: 0.0,
            tile: 0,
            color: Color::new(0.8, 0.7, 0.6, 0.36),
            kind: SmokeKind::GravelDust,
            angle: 0.0,
            spin: 0.5,
            turbulence: 1.0,
            seed: 1.0,
            ground_y: 0.0,
        };
        assert_eq!(puff.opacity(), 0.0);
        puff.age = 0.07 * puff.life;
        let peak = puff.opacity();
        assert!(peak > 0.22);

        // S-curve mid descent is steeper than the gentle tail near death (opposite of sqrt cliff!).
        puff.age = 0.50 * puff.life;
        let op_50 = puff.opacity();
        puff.age = 0.60 * puff.life;
        let op_60 = puff.opacity();
        puff.age = 0.90 * puff.life;
        let op_90 = puff.opacity();
        puff.age = 0.99 * puff.life;
        let op_99 = puff.opacity();
        assert!(peak > op_50 && op_50 > op_60 && op_60 > op_90 && op_90 > op_99);
        assert!((op_50 - op_60) > (op_90 - op_99) * 2.0);
        assert!(op_99 < 0.002);
        assert!(puff.dissolve() > 0.99);
    }

    #[test]
    fn distinct_smoke_kinds_behave_physically_differently() {
        let (terrain, car, _) = strip(13, 13);
        let mut effects = Effects::new(Weather::Clear, None, false, Some(Stage::FINLAND));
        // Spawn radiator steam (hot buoyant, short life) vs turbo oil smoke (heavy, lingering).
        effects.spawn_smoke(
            Vec3::Y * 0.6,
            Vec3::Y * 1.5,
            SmokeKind::RadiatorSteam,
            Color::new(0.95, 0.97, 0.99, 0.35),
            0.10,
            0.70,
            0.75,
            0.5,
            0.0,
        );
        effects.spawn_smoke(
            Vec3::Y * 0.6,
            Vec3::ZERO,
            SmokeKind::TurboOilSmoke,
            Color::new(0.45, 0.48, 0.55, 0.35),
            0.10,
            1.20,
            3.2,
            0.5,
            0.0,
        );
        for _ in 0..60 {
            effects.tick(&car, &terrain, car.position, false, None);
        }
        // After 0.5s: radiator steam rose well above turbo oil smoke.
        assert!(effects.smoke[0].position.y > effects.smoke[1].position.y + 0.6);
        // After 1.0s total: radiator steam evaporated while turbo oil smoke still lingers!
        for _ in 0..60 {
            effects.tick(&car, &terrain, car.position, false, None);
        }
        assert_eq!(effects.smoke.len(), 1);
        assert_eq!(effects.smoke[0].kind, SmokeKind::TurboOilSmoke);
    }

    #[test]
    fn wake_trail_entrains_and_swirls_smoke_behind_moving_car() {
        let (terrain, mut car, axles) = strip(SNOW_BANK, SNOW_BANK);
        car.set_rolling_velocity(vec2(0.0, 26.0), axles);
        let mut effects = Effects::new(Weather::Clear, None, false, Some(Stage::SWEDEN));
        let obstacles = Obstacles::default();
        let collider = CarCollider::single(Vec::new());
        for _ in 0..40 {
            assert!(car.step(
                Controls::default(),
                &terrain,
                obstacles.at(BillboardBasis::new(Vec3::Z)),
                &collider,
                axles,
            ));
            effects.tick(&car, &terrain, car.position - Vec3::Z * 6.0, true, None);
        }
        assert!(!effects.wake_trail.nodes.is_empty());
        let last_node = *effects.wake_trail.nodes.back().unwrap();
        let (accel_center, boost, _) = effects.wake_trail.sample_force(last_node.position, 0.0);
        assert!(boost > 0.3);
        // Rear recirculation bubble pulls forward (+Z) and upward (+Y) at centerline.
        assert!(accel_center.z > 1.0 && accel_center.y > 0.5);
    }

    #[test]
    fn low_speed_driving_produces_no_floating_balloons_or_wake() {
        for surface_id in [13_u16, SNOW_BANK] {
            let (terrain, mut car, axles) = strip(surface_id, surface_id);
            car.set_rolling_velocity(vec2(0.0, 4.2), axles); // ~15 km/h
            let mut effects = Effects::new(Weather::Clear, None, false, None);
            let obstacles = Obstacles::default();
            let collider = CarCollider::single(Vec::new());
            for _ in 0..120 {
                assert!(car.step(
                    Controls::default(),
                    &terrain,
                    obstacles.at(BillboardBasis::new(Vec3::Z)),
                    &collider,
                    axles,
                ));
                effects.tick(&car, &terrain, car.position - Vec3::Z * 5.0, true, None);
            }
            let (accel, boost, _) = effects
                .wake_trail
                .sample_force(car.position + vec3(0.0, 0.5, -1.8), 0.0);
            assert_eq!(accel, Vec3::ZERO);
            assert_eq!(boost, 0.0);
            assert!(
                effects.smoke.is_empty(),
                "expected zero smoke at ~15 km/h without wheelspin on surface {surface_id}, got {}",
                effects.smoke.len()
            );
        }
    }

    #[test]
    fn high_speed_plumes_stay_low_continuous_and_translucent() {
        let (terrain, mut car, axles) = strip(13, 13);
        car.set_rolling_velocity(vec2(0.0, 28.0), axles); // ~100 km/h
        let mut effects = Effects::new(Weather::Clear, None, false, Some(Stage::FINLAND));
        let obstacles = Obstacles::default();
        let collider = CarCollider::single(Vec::new());
        for _ in 0..240 {
            assert!(car.step(
                Controls::default(),
                &terrain,
                obstacles.at(BillboardBasis::new(Vec3::Z)),
                &collider,
                axles,
            ));
            effects.tick(&car, &terrain, car.position - Vec3::Z * 6.0, true, None);
        }
        assert!(
            effects.smoke.len() > 40,
            "expected continuous high-speed gravel plume, got {} puffs",
            effects.smoke.len()
        );
        for puff in &effects.smoke {
            let h = puff.position.y - puff.ground_y;
            assert!(
                h < 2.4,
                "gravel dust puff rose too high ({h:.2} m above ground)"
            );
            assert!(
                puff.color.a <= 0.32,
                "expected soft translucent per-puff alpha, got {}",
                puff.color.a
            );
        }
    }

    #[test]
    fn finland_scales_both_wheel_gravel_emitters() {
        for (stage, min_scale, max_scale) in [
            (
                Some(Stage::FINLAND),
                FINLAND_GRAVEL_SIZE_SCALE * 0.50,
                FINLAND_GRAVEL_SIZE_SCALE * 1.50,
            ),
            (Some(Stage::SWEDEN), 1.0, 1.0),
            (None, 1.0, 1.0),
        ] {
            let mut effects = Effects::new(Weather::Clear, None, false, stage);
            let mut min_chip = f32::INFINITY;
            let mut max_chip = 0.0_f32;
            let mut min_grain = f32::INFINITY;
            let mut max_grain = 0.0_f32;
            for _ in 0..256 {
                effects.particles.clear();
                effects.throw_chip(Surface::Gravel, 13, Vec3::ZERO, Vec3::Y, Vec3::Z, 8.0);
                effects.project(
                    Surface::Gravel,
                    13,
                    0.0,
                    Vec3::ZERO,
                    Vec3::Y,
                    Vec3::Z * 20.0,
                    Vec3::Z,
                    2.0,
                    WheelProjection::Wake(0),
                );

                let [chip, grains @ ..] = effects.particles.as_slice() else {
                    panic!("Expected a chip and lifted gravel");
                };
                assert_eq!(chip.motion, Motion::Chip);
                assert!((0.019 * min_scale..=0.073 * max_scale).contains(&chip.size));
                assert_eq!(grains.len(), 4);
                assert!(grains.iter().all(|grain| {
                    grain.motion == Motion::Bounce
                        && (0.022 * min_scale..=0.061 * max_scale).contains(&grain.size)
                }));
                min_chip = min_chip.min(chip.size);
                max_chip = max_chip.max(chip.size);
                for grain in grains {
                    min_grain = min_grain.min(grain.size);
                    max_grain = max_grain.max(grain.size);
                }
            }
            if stage == Some(Stage::FINLAND) {
                assert!(min_chip < 0.019 * FINLAND_GRAVEL_SIZE_SCALE);
                assert!(max_chip > 0.073 * FINLAND_GRAVEL_SIZE_SCALE);
                assert!(min_grain < 0.022 * FINLAND_GRAVEL_SIZE_SCALE);
                assert!(max_grain > 0.061 * FINLAND_GRAVEL_SIZE_SCALE);
            }
        }
    }

    #[test]
    fn sidewall_gravel_forms_a_fan_during_a_diagonal_slide() {
        let lateral = 12.0;
        let longitudinal = 10.0;
        let blocked = sidewall_spray_rate(longitudinal, lateral, 0.0, 1.0);
        assert!(blocked > 20.0);
        assert!(sidewall_spray_rate(longitudinal, lateral, 18.0, 1.0) < blocked * 0.25);
        // Threshold lowered to ~12°: atan2(4, 20) ≈ 11.31° stays 0, atan2(6, 20) ≈ 16.70° emits!
        assert_eq!(sidewall_spray_rate(20.0, 4.0, 0.0, 1.0), 0.0);
        assert!(sidewall_spray_rate(20.0, 6.0, 0.0, 1.0) > 0.0);

        for direction in [Vec3::X, -Vec3::X] {
            let mut effects = Effects::new(Weather::Clear, None, false, Some(Stage::FINLAND));
            let outlet = direction * 0.24 + Vec3::Y * 0.12;
            effects.sidewall_fan(outlet, Vec3::Y, direction, 10.0, GRAVEL, WHITE);
            assert_eq!(effects.particles.len(), 4);
            let across = Vec3::Y.cross(direction);
            for (sector, grain) in effects.particles.iter().enumerate() {
                let outward = grain.velocity.dot(direction);
                let sideways = grain.velocity.dot(across);
                let angle = sideways.atan2(outward).to_degrees();
                let sector_start = -42.0 + sector as f32 * 21.0;
                assert!((sector_start..sector_start + 21.0).contains(&angle));
                assert!(grain.position.dot(direction) >= 0.24);
                assert!(outward > 4.0 && grain.velocity.y > 3.5);
            }
        }
    }

    #[test]
    fn a_thrown_chip_keeps_its_horizontal_velocity_until_it_hits_the_ground() {
        let (terrain, mut car, _) = strip(SNOW_BANK, SNOW_BANK);
        let mut effects = Effects::new(Weather::Clear, None, false, None);
        let velocity = vec3(-18.0, 3.0, 0.5);
        effects.spawn(
            Vec3::Y * 0.15,
            velocity,
            FLAKE,
            Motion::Chip,
            WHITE,
            0.04,
            0.0,
            1.85,
        );
        car.velocity = vec3(0.0, 0.0, 40.0);
        let mut bounced = false;
        for _ in 0..120 {
            effects.tick(&car, &terrain, car.position, false, None);
            let p = &effects.particles[0];
            if p.velocity.xz() != velocity.xz() {
                assert!(p.position.x < -10.0 && p.position.z < 0.5);
                assert!((p.position.y - p.size).abs() < 1e-6);
                assert!(p.velocity.y > 0.0 && p.velocity.x > velocity.x);
                bounced = true;
                break;
            }
        }
        assert!(bounced);
        for _ in 0..240 {
            effects.tick(&car, &terrain, car.position, false, None);
        }
        assert!(effects.particles.is_empty());
    }

    #[test]
    fn wheel_grains_rebound_from_the_first_polygon_along_their_step() {
        let (terrain, mut car, _) = strip(SNOW_BANK, SNOW_BANK);
        car.position = Vec3::ZERO;
        let wall = |z| [vec3(-2.0, 0.0, z), vec3(2.0, 0.0, z), vec3(0.0, 3.0, z)];
        let body = CarCollider::single(vec![wall(0.6)]);
        let empty_body = CarCollider::single(Vec::new());
        let mut obstacles = Obstacles::default();
        obstacles.insert(wall(1.1), None);
        let scenery = obstacles.at(BillboardBasis::new(Vec3::Z));

        for (motion, collider, face) in [
            (Motion::Chip, &body, 0.6),
            (Motion::Chip, &empty_body, 1.1),
            (Motion::Bounce, &empty_body, 1.1),
        ] {
            let mut effects = Effects::new(Weather::Clear, None, false, None);
            effects.spawn(
                Vec3::Y,
                Vec3::Z * 180.0,
                FLAKE,
                motion,
                WHITE,
                0.03,
                0.0,
                1.0,
            );
            effects.tick(
                &car,
                &terrain,
                car.position,
                false,
                Some(ParticleScene {
                    previous_car: car.pose(),
                    collider,
                    scenery,
                    props: &[],
                }),
            );
            let grain = &effects.particles[0];
            assert!((grain.position.z - (face - grain.size)).abs() < 1e-5);
            assert!(grain.velocity.z < 0.0);
        }
    }

    #[test]
    fn traces_stop_across_a_gap_and_survive_until_restart() {
        let (terrain, mut car, mut effects) = roll(ASPHALT, ASPHALT, Weather::Clear);
        car.tire_contacts
            .iter_mut()
            .for_each(|wheel| wheel.slip_speed = 9.0);
        effects.wheel_effects(&car, &terrain);
        for contact in &mut car.suspension_contacts {
            contact.patch_position.z += 0.23;
        }
        effects.wheel_effects(&car, &terrain);
        assert_eq!(effects.marks.len(), 4);
        for contact in &mut car.suspension_contacts {
            contact.patch_position.z += 3.5;
        }
        effects.wheel_effects(&car, &terrain);
        assert_eq!(effects.marks.len(), 4);
        effects.reset();
        assert!(effects.marks.is_empty());
    }

    #[test]
    fn breaks_a_window_once_and_initializes_future_finale() {
        let (terrain, car, _) = strip(ASPHALT, ASPHALT);
        let mut effects = Effects::new(Weather::Clear, None, true, None);
        let hit = Impact {
            position: car.position + vec3(0.75, 1.2, 0.3),
            strength: 18.0,
            energy_j: 0.5 * crate::drive::damage::REF_MASS_KG * 18.0 * 18.0,
            pan: -1.0,
            normal: Vec3::ZERO,
        };
        for _ in 0..2 {
            effects.impact(&car, &terrain, hit, 18.0, true);
        }
        let glass_count: u32 = effects
            .pending_gpu_emitters
            .iter()
            .filter(|e| (e.params_b[1].to_bits() & 0xF) == PARTICLE_KIND_GLASS_SHARD)
            .map(|e| e.pos_count[3].to_bits())
            .sum();
        assert_eq!(glass_count, 40);
        assert_eq!(effects.broken_windows(), [true, false, false, false]);
        assert!(!effects.smoke.is_empty());
        for _ in 0..192 {
            effects.tick(&car, &terrain, car.position, false, None);
        }
        let sounds = effects.sounds().collect::<Vec<_>>();
        assert!(
            sounds
                .iter()
                .any(|sound| matches!(sound, FireworkSound::Launch))
        );
        assert!(
            sounds
                .iter()
                .any(|sound| matches!(sound, FireworkSound::Burst))
        );
        assert!(
            sounds
                .iter()
                .any(|sound| matches!(sound, FireworkSound::Falling))
        );
        assert!(
            effects
                .particles
                .iter()
                .any(|p| p.motion == Motion::Light && p.size >= 0.12)
        );
        effects.reset();
        assert_eq!(effects.broken_windows(), [false; 4]);
        assert!(effects.particles.is_empty());
        assert_eq!(effects.gpu_pending_count(), 0);
        assert_eq!(effects.gpu_cursor(), 0);
        assert!(effects.pending_gpu_reset);
        assert!(effects.smoke.is_empty());
        assert!(effects.rockets.is_empty());
    }

    #[test]
    #[ignore = "requires the installed PC archives"]
    fn loads_installed_particle_and_firework_assets() -> Result<()> {
        let game = crate::frontend::default_game().ok_or("Installation PC introuvable")?;
        let data = decode(&game.join("Game/Bigfiles/common.bfl"))?;
        let entries = archive(&data)?;
        let (pixels, uv) = stamps(&entries)?;
        assert_eq!(uv.len(), FILES.len());
        assert!(pixels.iter().any(|byte| *byte == 255));
        let stride = COLUMNS * CELL;
        for i in SPRAY..=DROP {
            let x = (i % COLUMNS) * CELL + PADDING;
            let y = (i / COLUMNS) * CELL + PADDING;
            assert_eq!(pixels[(y * stride + x) * 4 + 3], 0);
            assert!(
                (y..y + 32).any(|row| {
                    (x..x + 32).any(|col| pixels[(row * stride + col) * 4 + 3] >= 100)
                })
            );
        }
        let data = decode(&game.join("Game/Bigfiles/FireWork.bfl"))?;
        let entries = archive(&data)?;
        for (sound, count) in [("launch", 3), ("bang", 3), ("loud_bang", 3), ("falling", 2)] {
            for i in 1..=count {
                let name = format!("{sound}_{i}.wav");
                let bytes = entries[name.as_str()];
                let decoder = rodio::Decoder::new(Cursor::new(bytes.to_vec()))?;
                assert!(decoder.count() > 1000);
            }
        }
        Ok(())
    }

    #[test]
    fn spark_dynamic_light_activates_with_sparks_and_stays_bounded() {
        let mut effects = Effects::new(Weather::Clear, None, false, None);
        let (_, _, _, off_i) = effects.spark_dynamic_light();
        assert_eq!(off_i, 0.0);

        let origin = vec3(10.0, 0.5, -4.0);
        effects.emit_panel_sparks(origin, Vec3::Y, vec3(0.0, 0.0, 12.0), 1.0);
        let (pos, radius, color, intensity) = effects.spark_dynamic_light();
        assert!(intensity > 0.1 && intensity <= 0.75, "expected active spark light, got {intensity}");
        assert!((2.2..=3.8).contains(&radius), "unexpected spark radius {radius}");
        assert!(pos.distance(origin) < 1.0, "spark light should sit near impact, got {pos:?}");
        assert!(color.x > color.y && color.y > color.z, "expected warm molten color, got {color:?}");
    }

    #[test]
    fn sparks_are_pinpoint_and_never_invert_size() {
        let (terrain, car, _) = strip(ASPHALT, ASPHALT);
        let mut effects = Effects::new(Weather::Clear, None, false, None);
        effects.emit_panel_sparks(vec3(0.0, 0.5, 0.0), Vec3::Y, vec3(0.0, 0.0, 12.0), 1.0);
        let hit = Impact {
            position: car.position + vec3(0.5, 0.4, 0.5),
            strength: 12.0,
            energy_j: 0.5 * crate::drive::damage::REF_MASS_KG * 12.0 * 12.0,
            pan: 0.0,
            normal: Vec3::Y,
        };
        effects.impact(&car, &terrain, hit, 12.0, false);

        let sparks: Vec<_> = effects
            .pending_gpu_emitters
            .iter()
            .filter(|e| (e.params_b[1].to_bits() & 0xF) == PARTICLE_KIND_SPARK)
            .collect();
        assert!(!sparks.is_empty());
        for em in sparks {
            assert!(em.params_a[1] <= 0.025, "spark size too large: {}", em.params_a[1]);
            assert!(em.color_alpha[3] >= 2800.0, "spark initial temperature must be blackbody Kelvin, got {}", em.color_alpha[3]);
            assert!(em.params_a[2] > 0.0 && em.params_a[3] >= em.params_a[2]);
        }
    }

    #[test]
    fn gpu_frame_preserves_emitters_on_pause_and_resets_cursor_cleanly() {
        let (terrain, car, axles) = strip(13, 13);
        let obstacles = Obstacles::default();
        let mut effects = Effects::new(Weather::Clear, None, false, Some(Stage::FINLAND));
        effects.emit_panel_sparks(Vec3::Y, Vec3::Y, Vec3::Z * 10.0, 1.0);
        let pending_before = effects.gpu_pending_count();
        assert!(pending_before > 0);
        assert!(effects.gpu_cursor() > 0);

        // First call with dt == 0.0 (pause): must NOT consume/drop pending emitters!
        let paused_frame = effects.take_gpu_frame(
            &car,
            &terrain,
            &obstacles,
            axles,
            Vec3::new(0.0, 2.0, -6.0),
            Vec3::Y,
            Vec3::Y,
            0.9,
            16.0 / 9.0,
            false,
            0.0,
        );
        assert!(paused_frame.emitters.is_empty());
        assert_eq!(paused_frame.uniforms.dt_time_flags[0], 0.0);
        assert_eq!(effects.gpu_pending_count(), pending_before);

        // Reset clears cursor and sets reset flag.
        effects.reset();
        assert_eq!(effects.gpu_cursor(), 0);
        assert_eq!(effects.gpu_pending_count(), 0);
        assert!(effects.pending_gpu_reset);
    }

    #[test]
    fn marks_use_per_surface_style_and_continuous_arc_length() {
        let (terrain, mut car, mut effects) = roll(ASPHALT, ASPHALT, Weather::Clear);
        car.tire_contacts
            .iter_mut()
            .for_each(|wheel| wheel.slip_speed = 9.0);
        effects.wheel_effects(&car, &terrain);
        for contact in &mut car.suspension_contacts {
            contact.patch_position.z += 0.35;
        }
        effects.wheel_effects(&car, &terrain);
        for contact in &mut car.suspension_contacts {
            contact.patch_position.z += 0.40;
        }
        effects.wheel_effects(&car, &terrain);
        assert_eq!(effects.marks.len(), 8);
        let first = &effects.marks[0];
        let second = &effects.marks[4];
        assert_eq!(first.start.style, MarkStyle::Asphalt);
        assert_eq!(first.start.v, 0.0);
        assert_eq!(first.start.opacity, 0.0, "first segment must fade in from 0");
        assert!(first.end.opacity > 0.1);
        assert!((second.start.v - first.end.v).abs() < 1e-4, "v must be continuous across segments");
        assert!(second.end.v > second.start.v + 0.35);
    }

    #[test]
    fn gravel_and_snow_marks_are_ground_tinted_and_not_black() {
        let (terrain, mut car, mut effects) = roll(13, 13, Weather::Clear);
        car.tire_contacts
            .iter_mut()
            .for_each(|wheel| wheel.slip_speed = 4.0);
        effects.wheel_effects(&car, &terrain);
        for contact in &mut car.suspension_contacts {
            contact.patch_position.z += 0.30;
        }
        effects.wheel_effects(&car, &terrain);
        assert_eq!(effects.marks.len(), 4);
        let gm = &effects.marks[0].end;
        assert_eq!(gm.style, MarkStyle::Gravel);
        assert!(gm.color.r > gm.color.b, "gravel fallback tint should be warm brown/tan, got {:?}", gm.color);
        assert!(gm.color.r > 0.25, "gravel mark must not be flat black, got {:?}", gm.color);

        let (snow_terrain, mut snow_car, mut snow_effects) =
            roll(PACKED_SNOW, PACKED_SNOW, Weather::Clear);
        snow_effects.marks.clear();
        snow_effects.wheels.iter_mut().for_each(|w| w.mark = None);
        snow_car
            .tire_contacts
            .iter_mut()
            .for_each(|wheel| wheel.slip_speed = 0.0);
        snow_effects.wheel_effects(&snow_car, &snow_terrain);
        for contact in &mut snow_car.suspension_contacts {
            contact.patch_position.z += 0.30;
        }
        snow_effects.wheel_effects(&snow_car, &snow_terrain);
        assert_eq!(snow_effects.marks.len(), 4, "rolling wheels should leave tracks on snow");
        assert_eq!(snow_effects.marks[0].end.style, MarkStyle::Snow);
        assert!(snow_effects.marks[0].end.color.b > snow_effects.marks[0].end.color.r);

        let (mud_terrain, mut mud_car, mut mud_effects) = roll(MUD, MUD, Weather::Rain(0.6));
        mud_effects.marks.clear();
        mud_effects.wheels.iter_mut().for_each(|w| w.mark = None);
        mud_car
            .tire_contacts
            .iter_mut()
            .for_each(|wheel| wheel.slip_speed = 0.0);
        mud_effects.wheel_effects(&mud_car, &mud_terrain);
        for contact in &mut mud_car.suspension_contacts {
            contact.patch_position.z += 0.30;
        }
        mud_effects.wheel_effects(&mud_car, &mud_terrain);
        assert_eq!(mud_effects.marks.len(), 4, "rolling wheels should leave ruts in mud");
        assert_eq!(mud_effects.marks[0].end.style, MarkStyle::Mud);

        let (dry_terrain, mut dry_car, mut dry_effects) = roll(ASPHALT, ASPHALT, Weather::Clear);
        dry_car
            .tire_contacts
            .iter_mut()
            .for_each(|wheel| wheel.slip_speed = 0.5);
        dry_effects.wheel_effects(&dry_car, &dry_terrain);
        for contact in &mut dry_car.suspension_contacts {
            contact.patch_position.z += 0.30;
        }
        dry_effects.wheel_effects(&dry_car, &dry_terrain);
        assert!(dry_effects.marks.is_empty(), "dry asphalt rolling without slip should not leave marks");
    }

    #[test]
    fn straw_prop_burst_matches_grass_blade_sizes_and_samples_bale_color() {
        let (terrain, _, mut effects) = roll(ASPHALT, ASPHALT, Weather::Clear);
        effects.pending_gpu_emitters.clear();
        effects.smoke.clear();
        let bale_srgb = Color::new(0.42, 0.34, 0.16, 1.0);
        effects.emit_soft_prop_burst(
            Vec3::new(0.0, 0.5, 0.0),
            Vec3::NEG_Z,
            Vec3::new(0.0, 0.0, 12.0),
            1.0,
            true,
            Some(bale_srgb),
            &terrain,
        );
        assert!(!effects.pending_gpu_emitters.is_empty());
        for em in &effects.pending_gpu_emitters {
            let kind = em.params_b[1].to_bits() & 0xF;
            assert_eq!(kind, PARTICLE_KIND_GRASS_LEAF);
            assert!(em.params_a[1] <= 0.035, "straw blades must match grass size, got {}", em.params_a[1]);
            // Linearized bale color must be significantly darker than the old hardcoded [0.62, 0.48, 0.16]
            assert!(em.color_alpha[0] < 0.25 && em.color_alpha[1] < 0.18 && em.color_alpha[2] < 0.06);
        }
        assert!(
            effects.smoke.len() <= 2 && effects.smoke.iter().all(|s| s.color.a <= 0.10),
            "straw haze must stay very subtle so blades stay readable"
        );
    }
