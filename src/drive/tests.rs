use super::*;
use crate::{car, car_materials};
use scene::{car_geometry, load_race_206};

#[test]
#[ignore = "requiert les données de l’installation PC"]
fn drives_installed_sdk_cars_on_finland() -> Result<()> {
    use powertrain::DriveLayout;

    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let data = DriveData::load(&game, true)?;
    let nearby = data.obstacles.at(BillboardBasis::new(Vec3::Z));
    for (id, layout) in [
        ("stratos", DriveLayout::Rwd),
        ("mini", DriveLayout::Fwd),
        ("impreza", DriveLayout::Awd),
        ("205", DriveLayout::Awd),
    ] {
        let package = vehicle::Package::load(&game, id)?;
        let (geometry, _) = package.model()?;
        let axles = geometry.axles;
        println!("{id}: visual wheel widths (m) = {:?}", axles.wheel_widths);
        let [front_track, rear_track, wheelbase] = match id {
            "stratos" => [1.430, 1.460, 2.180],
            "mini" => [1.242, 1.203, 2.035],
            "205" => [1.440, 1.450, 2.540],
            _ => [1.478, 1.478, 2.520],
        };
        let [fl, fr, rl, rr] = axles.wheels.map(|wheel| wheel.hub);
        assert!((fl.x - fr.x - front_track).abs() < 1e-6, "{id}");
        assert!((rl.x - rr.x - rear_track).abs() < 1e-6, "{id}");
        assert!((fl.z - rl.z - wheelbase).abs() < 1e-6, "{id}");
        let stock = CarSetup::with_tires(package.vehicle.tires);
        let mut neutral = axles;
        neutral.apply_suspension_setup(stock);
        assert_eq!(neutral.static_ride_height(), axles.static_ride_height());
        assert_eq!(stock.final_drive_scale(), 1.0);
        assert_eq!(stock.brake_scale(), 1.0);
        assert_eq!(stock.steering_scale(), 1.0);
        let mut setup = stock;
        for item in [
            Adjustment::Gearing,
            Adjustment::Suspension,
            Adjustment::BrakeBias,
        ] {
            setup.adjust(item, 1);
        }
        let mut axles = axles;
        axles.apply_suspension_setup(setup);
        assert!((neutral.static_ride_height() - axles.static_ride_height() - 0.005).abs() < 1e-6);
        let powertrain = package.vehicle.powertrain(setup);
        let [power, brake] = powertrain.front_setup_shares();
        let expected_power = match (id, layout) {
            ("205", _) => 0.36,
            (_, DriveLayout::Rwd) => 0.0,
            (_, DriveLayout::Fwd) => 1.0,
            (_, DriveLayout::Awd) => 0.5,
        };
        assert_eq!(power, expected_power);
        assert!(
            (brake - package.vehicle.powertrain(stock).front_setup_shares()[1] - 0.03).abs() < 1e-6
        );
        let mut car = Car::at_start(data.position, data.heading, data.ground, axles)
            .with_sdk_setup(setup, powertrain);
        let (driven, free) = match layout {
            DriveLayout::Rwd => (2, Some(0)),
            DriveLayout::Fwd => (0, Some(2)),
            DriveLayout::Awd => (0, None),
        };
        let mut peak_torque = 0.0_f32;
        for tick in 0..360 {
            let controls = Controls {
                accelerate: if tick < 120 { 0.0 } else { 0.75 },
                handbrake: tick < 120,
                ..Default::default()
            };
            assert!(
                car.step(controls, &data.terrain, nearby, &geometry.collider, axles),
                "{id}, pas {tick}"
            );
            let torques = car.powertrain.shaft_torque;
            if let Some(free) = free {
                assert_eq!(&torques[free..free + 2], &[0.0; 2], "{id}");
                assert_eq!(car.powertrain.diff_torque[0], 0.0, "{id}");
            }
            peak_torque = peak_torque.max(torques[driven].abs());
            if tick == 119 {
                assert!(
                    car.suspension_contacts
                        .iter()
                        .all(|contact| contact.tire_load > 100.0),
                    "{id}"
                );
                assert!(car.velocity.length() < 0.8, "{id}");
            }
        }
        assert!(peak_torque > 80.0, "{id} : {peak_torque} N·m");
        assert!(
            car.velocity.length() > 4.0,
            "{id} : {} m/s",
            car.velocity.length()
        );
    }
    Ok(())
}

#[test]
#[ignore = "requiert France 1 et la Peugeot 206 SDK"]
fn steering_assist_stays_stable_on_the_france_start() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let package = vehicle::Package::load(&game, DEFAULT_CAR)?;
    let data = DriveData::load_installed(&game, true, Stage::FRANCE)?;
    let nearby = data.obstacles.at(BillboardBasis::new(Vec3::Z));
    let setup = Stage::FRANCE.default_206_setup();
    let (geometry, _) = package.model_for_tires(setup.tires)?;
    let mut axles = geometry.axles;
    axles.apply_suspension_setup(setup);
    let mut car = Car::at_start_with_setup(
        data.position,
        data.heading,
        data.ground,
        axles,
        setup,
        package.vehicle.powertrain(setup),
    );
    let mut peak_jump = 0.0_f32;
    let mut peak_bias = 0.0_f32;
    let mut rolling_steps = 0;
    for tick in 0..720 {
        let previous_bias = car.steering_bias;
        let controls = Controls {
            accelerate: if tick < 120 { 0.0 } else { 0.7 },
            steering_assist: true,
            ..Controls::default()
        };
        assert!(car.step(controls, &data.terrain, nearby, &geometry.collider, axles));
        if car.velocity.length() * 3.6 > 15.0 {
            rolling_steps += 1;
            peak_bias = peak_bias.max(car.steering_bias.abs());
            peak_jump = peak_jump.max((car.steering_bias - previous_bias).abs());
        }
    }
    assert!(rolling_steps > 200);
    assert!(peak_bias.to_degrees() > 0.2, "assistance inactive");
    eprintln!(
        "France 1 : variation par pas {:.2}°, correction maximale {:.2}°",
        peak_jump.to_degrees(),
        peak_bias.to_degrees()
    );
    assert!(
        peak_jump.to_degrees() < 2.0,
        "variation sur un pas : {:.2}°, correction maximale : {:.2}°",
        peak_jump.to_degrees(),
        peak_bias.to_degrees()
    );
    Ok(())
}

#[test]
#[ignore = "requiert les données PC et la Peugeot 206 SDK"]
fn drives_with_distributed_footprint_on_installed_stages() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let package = vehicle::Package::load(&game, DEFAULT_CAR)?;
    for stage in [
        Stage::FRANCE,
        Stage::FINLAND,
        Stage::new(crate::drive::RallyCountry::Finland, 2),
        Stage::new(crate::drive::RallyCountry::Finland, 3),
        Stage::new(crate::drive::RallyCountry::Finland, 4),
        Stage::new(crate::drive::RallyCountry::Finland, 5),
        Stage::new(crate::drive::RallyCountry::Finland, 6),
        Stage::new(crate::drive::RallyCountry::Finland, 7),
        Stage::new(crate::drive::RallyCountry::Finland, 8),
        Stage::new(crate::drive::RallyCountry::Finland, 9),
        Stage::new(crate::drive::RallyCountry::Finland, 10),
        Stage::GREECE,
        Stage::SWEDEN,
        Stage::AUSTRALIA,
        Stage::KENYA,
        Stage::ITALY,
        Stage::UK,
    ] {
        let data = DriveData::load_installed(&game, true, stage)?;
        let nearby = data.obstacles.at(BillboardBasis::new(Vec3::Z));
        let setup = stage.default_206_setup();
        let (geometry, _) = package.model_for_tires(setup.tires)?;
        let mut axles = geometry.axles;
        axles.apply_suspension_setup(setup);
        let spawn = Car::at_start_with_setup(
            data.position,
            data.heading,
            data.ground,
            axles,
            setup,
            package.vehicle.powertrain(setup),
        );
        let controls: Vec<_> = (0..600)
            .map(|tick| Controls {
                accelerate: if tick < 370 { 0.7 } else { 0.0 },
                brake: if tick >= 370 {
                    (0.7 - (tick - 370) as f32 / 120.0).max(0.0)
                } else {
                    0.0
                },
                steer: if (240..430).contains(&tick) {
                    0.16
                } else {
                    0.0
                },
                brake_only: true,
                ..Controls::default()
            })
            .collect();
        let mut car = spawn;
        let mut projected = 0;
        let mut loaded = 0;
        let mut mixed = 0;
        let start = Instant::now();
        for (tick, &input) in controls.iter().enumerate() {
            assert!(
                car.step(input, &data.terrain, nearby, &geometry.collider, axles),
                "{} pas {tick}",
                stage.name()
            );
            assert!(car.position.is_finite() && car.velocity.is_finite());
            for contact in car.suspension_contacts {
                let patch = contact.footprint;
                if contact.tire_load > 0.0 {
                    loaded += 1;
                    projected += usize::from(patch.projected);
                    mixed += usize::from(patch.surfaces.as_slice().len() > 1);
                    assert!(patch.pressure_pa.is_finite() && patch.pressure_pa > 0.0);
                } else if contact.tire_load == 0.0 {
                    assert_eq!(patch.length_m, 0.0);
                    assert_eq!(contact.tire.force, Vec2::ZERO);
                }
            }
        }
        assert!(
            projected > loaded / 2,
            "{} : {projected}/{loaded}",
            stage.name()
        );
        eprintln!(
            "{} : {:.1} µs/pas, {projected}/{loaded} empreintes projetées, {mixed} mixtes",
            stage.name(),
            start.elapsed().as_secs_f64() * 1e6 / controls.len() as f64,
        );
    }
    Ok(())
}

#[test]
#[ignore = "requiert les données PC et la Peugeot 206 SDK"]
fn greece_1_bush_passage_stays_fast_and_soft() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let package = vehicle::Package::load(&game, DEFAULT_CAR)?;
    let data = DriveData::load_installed(&game, true, Stage::GREECE)?;
    let nearby = data.obstacles.at(BillboardBasis::new(Vec3::Z));
    let setup = Stage::GREECE.default_206_setup();
    let (geometry, _) = package.model_for_tires(setup.tires)?;
    let mut axles = geometry.axles;
    axles.apply_suspension_setup(setup);
    let pos = vec2(-1184.5, 221.3);
    let ground = data
        .terrain
        .ground(pos, 45.0)
        .ok_or("Sol absent près du buisson Grèce 1")?;
    let heading = std::f32::consts::FRAC_PI_2; // +X toward (-1182.0, 221.45)
    let mut car = Car::at_start_with_setup(
        vec3(pos.x, ground.height, pos.y),
        heading,
        ground,
        axles,
        setup,
        package.vehicle.powertrain(setup),
    );
    car.velocity = vec3(12.0, 0.0, 0.0);
    let mut props = data.stage.props;
    let mut brush_hits = 0usize;
    let mut rigid_hits = 0usize;
    let start = Instant::now();
    for _ in 0..120 {
        let previous = car;
        let input = Controls {
            accelerate: 0.5,
            ..Controls::default()
        };
        assert!(car.step(input, &data.terrain, nearby, &geometry.collider, axles));
        if car.scenery_hits > 0 {
            rigid_hits += 1;
        }
        if data
            .obstacles
            .brush_contact(&geometry.collider, previous.pose(), car.pose())
            .is_some()
        {
            brush_hits += 1;
        }
        props::step_props(
            &mut props,
            &data.obstacles,
            &geometry.collider,
            &data.terrain,
            BillboardBasis::new(Vec3::Z),
            previous.pose(),
            &mut car,
            axles,
            None,
        );
    }
    let avg_ms = start.elapsed().as_secs_f64() * 1000.0 / 120.0;
    eprintln!(
        "Grèce 1 buisson : {avg_ms:.3} ms/pas, brush_hits={brush_hits}, rigid_hits={rigid_hits}"
    );
    assert!(avg_ms < 0.5, "pas physique trop lent sur le buisson Grèce : {avg_ms:.3} ms/pas");
    assert!(brush_hits > 0, "le buisson Grèce 1 doit déclencher brush_contact");
    assert_eq!(rigid_hits, 0, "le buisson Grèce 1 ne doit plus bloquer comme un mur rigide");
    Ok(())
}

#[test]
#[ignore = "requiert l’installation PC et l’export Blender SDK 206 sous CMR2_CARS ou dans les exports locaux"]
fn drives_exported_206_sdk_on_finland() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let package = vehicle::Package::load(&game, DEFAULT_CAR)?;
    package.validate_assets(&game)?;
    assert!(package.vehicle.adjustable_power_split());
    let (exported, _) = package.model()?;
    assert_eq!(
        exported.panel_triangle_count(panels::PanelId::MirrorL),
        14,
        "base 206 should auto-extract left mirror"
    );
    assert_eq!(
        exported.panel_triangle_count(panels::PanelId::MirrorR),
        14,
        "base 206 should auto-extract right mirror"
    );
    let archive = decode(&game.join("Game/Cars/206a1.bfl"))?;
    let setup = CarSetup::default();
    let (installed, _) = load_race_206(&game, &archive, setup.tires)?;
    let profile = std::fs::read_to_string(suspension_profile::PROFILE_PATH)?;
    let mut installed_axles = installed.axles.with_profile(&profile)?;
    let mut exported_axles = exported.axles;
    installed_axles.apply_suspension_setup(setup);
    exported_axles.apply_suspension_setup(setup);
    for (original, sdk) in installed_axles.wheels.iter().zip(exported_axles.wheels) {
        assert!(original.hub.distance(sdk.hub) < 0.00005);
    }
    for (original, sdk) in installed_axles
        .underbody
        .iter()
        .zip(exported_axles.underbody)
    {
        assert!(original.distance(sdk) < 0.00005);
    }
    let data = DriveData::load(&game, false)?;
    let nearby = data.obstacles.at(BillboardBasis::new(Vec3::Z));
    let spawn = |axles| Car::at_start(data.position, data.heading, data.ground, axles);
    let mut original = spawn(installed_axles).with_setup(setup);
    let mut sdk = spawn(exported_axles).with_sdk_setup(setup, package.vehicle.powertrain(setup));
    let mut axle_torque = [0.0_f32; 2];
    let mut peak_speed = 0.0_f32;
    for tick in 0..480 {
        let controls = Controls {
            accelerate: if (120..400).contains(&tick) {
                0.75
            } else {
                0.0
            },
            handbrake: tick < 120,
            steer: if (220..320).contains(&tick) {
                0.10
            } else {
                0.0
            },
            brake: if tick >= 400 { 0.5 } else { 0.0 },
            ..Default::default()
        };
        for (car, geometry, axles) in [
            (&mut original, &installed, installed_axles),
            (&mut sdk, &exported, exported_axles),
        ] {
            assert!(car.step(controls, &data.terrain, nearby, &geometry.collider, axles));
        }
        let distance = original.position.distance(sdk.position);
        assert!(distance < 0.08, "écart {distance:.3} m au pas {tick}");
        peak_speed = peak_speed.max(sdk.velocity.length());
        for (peak, wheels) in axle_torque
            .iter_mut()
            .zip(sdk.powertrain.shaft_torque.chunks_exact(2))
        {
            *peak = peak.max((wheels[0] + wheels[1]).abs());
        }
    }
    assert!(axle_torque.into_iter().all(|torque| torque > 100.0));
    assert!(peak_speed > 8.0 && sdk.velocity.length() < peak_speed);
    println!(
        "206 SDK : {:.1} km/h, couples AV/AR {axle_torque:?} N·m",
        peak_speed * 3.6
    );
    Ok(())
}


#[cfg(all(test, windows))]
fn assert_installed_sign_folds(
    props: &mut [Prop],
    obstacles: &Obstacles,
    terrain: &Terrain,
    collider: &obstacles::CarCollider,
    axles: suspension::Axles,
    sign: Vec3,
    direction: Vec2,
) {
    let approach = sign.xz() - direction * 3.5;
    let ground = terrain.ground(approach, sign.y).unwrap();
    let billboard = BillboardBasis::new(vec3(direction.x, 0.0, direction.y));
    let heading = direction.x.atan2(direction.y);
    let mut car = Car::at_start(
        vec3(approach.x, ground.height, approach.y),
        heading,
        ground,
        axles,
    );
    car.set_rolling_velocity(direction * 9.0, axles);
    for _ in 0..80 {
        let before = car;
        let travel = vec3(car.velocity.x, 0.0, car.velocity.y) * STEP;
        car.position += travel;
        step_props(
            props,
            obstacles,
            collider,
            terrain,
            billboard,
            before.pose(),
            &mut car,
            axles,
            None,
        );
    }
    let folded = props
        .iter()
        .filter_map(|prop| prop.transform(billboard, 1.0))
        .find(|pose| pose.origin.xz().distance(sign.xz()) < 0.35)
        .unwrap_or_else(|| panic!("Sign at {sign} did not fold"));
    assert_eq!(folded.position, folded.origin);
    assert!(folded.axes.y_axis.xz().dot(direction) > 0.85);
    props.iter_mut().for_each(Prop::reset);
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn sliding_along_finland_wooden_fence_does_not_snag() -> Result<()> {
    let game = std::path::PathBuf::from(std::env::var_os("ProgramFiles(x86)").unwrap())
        .join("Codemasters/Colin McRae Rally 2");
    let stage = decode(&game.join("Game/Tracks/Finland/fin01hi.bfl"))?;
    let entries = archive(&stage)?;
    let stage_textures = decode(&game.join("Game/Tracks/Finland/finhit.bfl"))?;
    let (_stage, obstacles) = StageModel::load(&entries, &archive(&stage_textures)?)?;
    let terrain = Terrain::new(collision_mesh(entries["fin01.hpc"])?);
    let car_model = car::export_206(
        &decode(&game.join("Game/Cars/206a1N.c3d"))?,
        "peugeot-206.mtl",
    )?;
    let textures = decode(&game.join("Game/Cars/206a1.bfl"))?;
    let materials = car_materials(&car_model, &textures)?;
    let geometry = car_geometry(&car_model.obj, &materials)?;
    let axles = geometry
        .axles
        .with_profile(suspension_profile::DEFAULT_PROFILE)?;
    let collider = &geometry.collider;

    // Approach along fen_wd3b (obj#289 -> obj#287 seam at (-800.219, 372.273)) at ~95 km/h.
    let start_pos = vec3(-804.028, 1.724, 370.20);
    let ground = terrain.ground(start_pos.xz(), start_pos.y).unwrap();
    let heading = 77.89_f32.to_radians();
    let mut car = Car::at_start(start_pos, heading, ground, axles);
    let initial_nearby = obstacles.at(billboard_basis(
        camera_target(&car),
        chase_camera(&car, &terrain),
    ));
    assert!(!initial_nearby.overlaps(collider, car.pose()));
    let forward = car.forward();
    car.set_rolling_velocity(forward * (95.0 / 3.6), axles);

    let controls = Controls {
        accelerate: 1.0,
        steer: -0.15, // lean gently left into the wooden fence
        ..Controls::default()
    };
    let mut max_drop_kmh = 0.0_f32;
    let mut min_speed_kmh = f32::INFINITY;
    let mut max_vertical_mps = 0.0_f32;
    let mut total_hits = 0_u32;
    let mut stall_ticks = 0_u32;
    let mut blocked_ticks = 0_u32;
    let mut total_scrape_energy_j = 0.0_f32;
    for _ in 0..240 {
        let prev_pos = car.position.xz();
        let prev_speed = car.velocity.length() * 3.6;
        let expected_step = (prev_speed / 3.6) / 120.0;
        let nearby = obstacles.at(billboard_basis(
            camera_target(&car),
            chase_camera(&car, &terrain),
        ));
        assert!(car.step(controls, &terrain, nearby, collider, axles));
        let speed = car.velocity.length() * 3.6;
        let step_dist = car.position.xz().distance(prev_pos);
        if prev_speed > 20.0 && step_dist < expected_step * 0.5 {
            stall_ticks += 1;
        }
        if car.scenery_blocked_pose {
            blocked_ticks += 1;
        }
        let before_e = car.impacts.scrape.energy_j + car.impacts.scenery.energy_j;
        if car.scenery_hits > 0 && total_hits < 12 {
            eprintln!(
                "FEN x={:.2} z={:.2} v={:.2} km/h hits={} e={:.0} J blk={}",
                car.position.x, car.position.z, speed, car.scenery_hits, before_e, u8::from(car.scenery_blocked_pose)
            );
        }
        max_drop_kmh = max_drop_kmh.max(prev_speed - speed);
        min_speed_kmh = min_speed_kmh.min(speed);
        max_vertical_mps = max_vertical_mps.max(car.velocity.y);
        total_hits += u32::from(car.scenery_hits);
        total_scrape_energy_j += car.impacts.scrape.energy_j + car.impacts.scenery.energy_j;
    }
    let end_speed_kmh = car.velocity.length() * 3.6;
    println!(
        "Glisse clôture Finlande 1 : x={:.2}, hits={total_hits}, stalls={stall_ticks}, blocked={blocked_ticks}, end={end_speed_kmh:.1} km/h, min={min_speed_kmh:.1} km/h, max_drop={max_drop_kmh:.2} km/h, max_vy={max_vertical_mps:.2} m/s, scrape={total_scrape_energy_j:.0} J",
        car.position.x
    );
    assert!(
        car.position.x > -765.0,
        "la 206 doit franchir toute la courbe de clôture sans rester bloquée : x={:.2}",
        car.position.x
    );
    assert_eq!(
        stall_ticks, 0,
        "des gels/rollbacks de position ont été détectés pendant la glisse ({stall_ticks} ticks)"
    );
    assert!(
        max_drop_kmh < 5.0,
        "accrochage détecté sur la clôture : chute max {max_drop_kmh:.2} km/h en un pas"
    );
    assert!(
        end_speed_kmh < 90.0 && min_speed_kmh > 40.0,
        "la friction doit ralentir nettement la glisse sans provoquer d'arrêt brutal : end={end_speed_kmh:.1} km/h, min={min_speed_kmh:.1} km/h"
    );
    assert!(
        total_scrape_energy_j > 5_000.0,
        "le frottement prolongé doit transmettre de l'énergie de dégâts : {total_scrape_energy_j:.0} J"
    );
    assert!(
        max_vertical_mps < 1.0,
        "impulsion verticale anormale sur la clôture : {max_vertical_mps:.2} m/s"
    );
    Ok(())
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn collisions_on_installed_finland() -> Result<()> {
    let game = std::path::PathBuf::from(std::env::var_os("ProgramFiles(x86)").unwrap())
        .join("Codemasters/Colin McRae Rally 2");
    let stage = decode(&game.join("Game/Tracks/Finland/fin01hi.bfl"))?;
    let entries = archive(&stage)?;
    let stage_textures = decode(&game.join("Game/Tracks/Finland/finhit.bfl"))?;
    let (stage, obstacles) = StageModel::load(&entries, &archive(&stage_textures)?)?;
    let mut props = stage.props;
    let terrain = Terrain::new(collision_mesh(entries["fin01.hpc"])?);
    let (position, heading) = start_pose(entries["fin01.bsp"])?;
    let ground = terrain.ground(position.xz(), position.y).unwrap();
    let car = car::export_206(
        &decode(&game.join("Game/Cars/206a1N.c3d"))?,
        "peugeot-206.mtl",
    )?;
    let textures = decode(&game.join("Game/Cars/206a1.bfl"))?;
    let materials = car_materials(&car, &textures)?;
    let geometry = car_geometry(&car.obj, &materials)?;
    let axles = geometry
        .axles
        .with_profile(suspension_profile::DEFAULT_PROFILE)?;
    let sprung_cg_height = axles.center_of_mass.y + axles.static_ride_height();
    assert!(
        (0.51..=0.55).contains(&sprung_cg_height),
        "206 : centre de gravité suspendu à {sprung_cg_height:.3} m"
    );
    println!("206 : centre de gravité suspendu à {sprung_cg_height:.3} m");
    let collider = &geometry.collider;
    assert_installed_sign_folds(
        &mut props,
        &obstacles,
        &terrain,
        collider,
        axles,
        vec3(-842.17, 2.5, 357.57),
        vec2(0.259, 0.966),
    );

    let spawn = Car::at_start(position, heading, ground, axles);
    let nearby = obstacles.at(billboard_basis(
        camera_target(&spawn),
        chase_camera(&spawn, &terrain),
    ));
    assert!(!nearby.overlaps(collider, spawn.pose()));
    let mut parked = spawn;
    let parking = Controls {
        handbrake: true,
        ..Controls::default()
    };
    for _ in 0..240 {
        assert!(parked.step(parking, &terrain, nearby, collider, axles));
    }
    assert!(
        parked.position.xz().distance(spawn.position.xz()) < 0.08,
        "Repos au départ : {} / {} ({} m/s)",
        spawn.position,
        parked.position,
        parked.velocity.length()
    );
    let started = std::time::Instant::now();
    let mut straight = spawn;
    let throttle = Controls {
        accelerate: 1.0,
        ..Default::default()
    };
    for _ in 0..300 {
        assert!(straight.step(throttle, &terrain, nearby, collider, axles));
        assert!(!nearby.overlaps(collider, straight.pose()));
    }
    let distance = (straight.position.xz() - spawn.position.xz()).dot(spawn.forward());
    assert!(
        distance > 20.0,
        "Parcours {distance:.2} m, départ {}, fin {}, vitesse {}",
        spawn.position,
        straight.position,
        straight.velocity
    );
    println!("300 pas depuis le portique : {:?}", started.elapsed());

    let forward = spawn.forward();
    let left = -forward.perp();
    for direction in [left, -left] {
        let mut hit = spawn;
        hit.set_rolling_velocity(direction * 42.0, axles);
        for _ in 0..45 {
            assert!(hit.step(Controls::default(), &terrain, nearby, collider, axles));
            assert!(!nearby.overlaps(collider, hit.pose()));
            if hit.horizontal_velocity().dot(direction) < 30.0 {
                break;
            }
        }
        assert!(hit.horizontal_velocity().dot(direction) < 30.0);
    }

    // An imported tree on the slope near the start. The same pass with a
    // small sideways offset gives the fender clearance around the trunk.
    let trunk = track_to_world(vec3(989.4848, 7.24004, 212.78557));
    let heading = -7.0 * std::f32::consts::FRAC_PI_4;
    let (sin, cos) = heading.sin_cos();
    let direction = vec3(sin, 0.0, cos);
    let side = Vec3::Y.cross(direction);
    let tree_pose = obstacles::CarPose {
        position: trunk - 4.0 * direction + Vec3::Y * axles.ride_height,
        rotation: Quat::from_rotation_y(heading),
        ..spawn.pose()
    };
    assert!(!nearby.overlaps(collider, tree_pose));
    let hit = nearby.cast(collider, tree_pose, direction * 4.0).unwrap();
    assert!((0.4..0.52).contains(&hit.time));
    assert!(
        [-1.15, 1.15, -1.45, 1.45, -1.75, 1.75]
            .into_iter()
            .any(|offset| {
                let around_tree = obstacles::CarPose {
                    position: tree_pose.position + side * offset,
                    ..tree_pose
                };
                !nearby.overlaps(collider, around_tree)
                    && nearby
                        .cast(collider, around_tree, direction * 5.0)
                        .is_none()
            })
    );

    let mut grove = Obstacles::default();
    // Two alternating trunks with a 2 m opening for the 206's 1.97 m widest points.
    for (x, z) in [(-1.13, 4.0), (1.13, 5.0), (-1.13, 12.0), (1.13, 13.0)] {
        grove.insert_trunk(vec3(x, 0.0, z), 10.0, 0.13);
    }
    let nearby = grove.at(BillboardBasis::new(Vec3::Z));
    let pose = obstacles::CarPose {
        position: Vec3::Y * axles.ride_height,
        rotation: Quat::IDENTITY,
        ..spawn.pose()
    };
    assert!(nearby.cast(collider, pose, Vec3::Z * 20.0).is_none());
    let nose_into_trunk = obstacles::CarPose {
        position: pose.position + Vec3::X * 0.2,
        ..pose
    };
    assert!(
        nearby
            .cast(collider, nose_into_trunk, Vec3::Z * 20.0)
            .is_some()
    );
    println!("Passage vérifié avec 1,6 cm de jeu de chaque côté. Décalage de 20 cm : impact.");

    // The foliage at this position used to stop the car before it reached the stem.
    let approach = track_to_world(vec3(807.06, 15.42, 646.0));
    let ground = terrain
        .ground(approach.xz(), approach.y - axles.ride_height)
        .unwrap();
    let mut collision = Car::at_start(approach, 0.0, ground, axles);
    collision.set_rolling_velocity(collision.forward() * 21.0, axles);
    for _ in 0..140 {
        let eye = chase_camera(&collision, &terrain);
        let nearby = obstacles.at(billboard_basis(camera_target(&collision), eye));
        assert!(collision.step(throttle, &terrain, nearby, collider, axles));
    }
    assert!(collision.position.z > 651.0);

    // Start at the F9 marker, with shr_01 just ahead of the bumper.
    let marked = track_to_world(vec3(609.63745, 10.41479, 840.8418));
    let ground = terrain.ground(marked.xz(), marked.y).unwrap();
    let mut through_shrub = Car::at_start(marked, -1.643378, ground, axles);
    let mut speed_lost = 0.0;
    // Allow the clutch launch transient before checking passage past the shrub.
    for _ in 0..180 {
        let before = through_shrub;
        assert!(through_shrub.step(throttle, &terrain, nearby, collider, axles));
        let unhindered_speed = through_shrub.velocity.length();
        step_props(
            &mut props,
            &obstacles,
            collider,
            &terrain,
            BillboardBasis::new(-Vec3::X),
            before.pose(),
            &mut through_shrub,
            axles,
            None,
        );
        speed_lost += unhindered_speed - through_shrub.velocity.length();
    }
    let shrub = props
        .iter()
        .filter_map(|prop| prop.transform(BillboardBasis::new(-Vec3::X), 1.0))
        .find(|pose| {
            pose.origin
                .xz()
                .distance(track_to_world(vec3(612.139, 0.0, 840.760)).xz())
                < 0.03
        })
        .expect("Le buisson marqué doit se coucher");
    assert_eq!(shrub.position, shrub.origin);
    assert!(shrub.axes.y_axis.x < -0.8 && shrub.axes.y_axis.y.abs() < 0.45);
    assert!(
        speed_lost > 0.15,
        "Perte de vitesse au contact : {speed_lost} m/s"
    );
    assert!(
        through_shrub.position.x < -613.5 && through_shrub.velocity.x < -2.0,
        "Passage du buisson : {} / {}, perte de {speed_lost:.2} m/s",
        through_shrub.position,
        through_shrub.velocity
    );

    // Strike a timing board along an unobstructed approach.
    let board = track_to_world(vec3(804.173, 14.893, 640.773));
    let approach = board - Vec3::Z * 4.0;
    let ground = terrain.ground(approach.xz(), approach.y).unwrap();
    let mut through_sign = Car::at_start(approach, 0.0, ground, axles);
    through_sign.set_rolling_velocity(Vec2::Y * 8.0, axles);
    let basis = BillboardBasis::new(Vec3::Z);
    let mut flight = None;
    let mut sign_impact = 0.0_f32;
    for _ in 0..120 {
        let before = through_sign;
        assert!(through_sign.step(throttle, &terrain, obstacles.at(basis), collider, axles));
        step_props(
            &mut props,
            &obstacles,
            collider,
            &terrain,
            basis,
            before.pose(),
            &mut through_sign,
            axles,
            None,
        );
        sign_impact = sign_impact.max(through_sign.impacts.sign.strength);
        flight = props
            .iter()
            .filter_map(|prop| prop.transform(basis, 1.0))
            .find(|pose| pose.origin.xz().distance(board.xz()) < 0.05);
        if flight.is_some_and(|pose| pose.position.y > pose.origin.y + 0.15) {
            break;
        }
    }
    let sign = flight.unwrap_or_else(|| {
        panic!(
            "Le panneau doit être éjecté : voiture à {}, vitesse {}, chocs {}",
            through_sign.position, through_sign.velocity, through_sign.scenery_hits
        )
    });
    assert!(sign.position.z > sign.origin.z && sign.position.y > sign.origin.y + 0.15);
    assert!(sign_impact > 5.0);
    assert_ne!(sign.axes, Mat3::IDENTITY);
    assert!(through_sign.velocity.y > 5.0);
    for _ in 0..720 {
        let before = through_sign;
        step_props(
            &mut props,
            &obstacles,
            collider,
            &terrain,
            basis,
            before.pose(),
            &mut through_sign,
            axles,
            None,
        );
    }
    let landed = props
        .iter()
        .filter_map(|prop| prop.transform(basis, 1.0))
        .find(|pose| pose.origin == sign.origin)
        .unwrap();
    let ground = terrain
        .ground(landed.position.xz(), landed.position.y)
        .unwrap();
    assert!(
        (landed.position.y - ground.height).abs() < 0.65,
        "Panneau à {}, terrain à {}, pose après l'envol {}",
        landed.position,
        ground.height,
        sign.position
    );
    assert!(landed.position.z > sign.position.z + 1.0);
    props.iter_mut().for_each(Prop::reset);
    assert!(
        props
            .iter()
            .all(|prop| prop.transform(basis, 1.0).is_none())
    );

    // A pose that was locked at the position sampled in the user's session.
    let stuck = track_to_world(vec3(629.66, 11.66, 833.60));
    let ground = terrain
        .ground(stuck.xz(), stuck.y - axles.ride_height)
        .unwrap();
    let mut collision = Car::at_start(stuck, -35.0_f32.to_radians(), ground, axles);
    collision.position = stuck;
    let eye = chase_camera(&collision, &terrain);
    let nearby = obstacles.at(billboard_basis(camera_target(&collision), eye));
    assert!(!nearby.overlaps(collider, collision.pose()));
    let reverse = Controls {
        brake: 1.0,
        ..Default::default()
    };
    for _ in 0..120 {
        let eye = chase_camera(&collision, &terrain);
        let nearby = obstacles.at(billboard_basis(camera_target(&collision), eye));
        assert!(collision.step(reverse, &terrain, nearby, collider, axles));
    }
    assert!((collision.position.xz() - stuck.xz()).dot(collision.forward()) < -0.8);
    assert!(collision.horizontal_velocity().dot(collision.forward()) < -0.5);
    Ok(())
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn uk3_roadside_bollards_break_eject_and_stay_interactive() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let data = DriveData::load_installed(&game, false, Stage::new(RallyCountry::Uk, 3))?;
    let mut props = data.stage.props;
    let obstacles = data.obstacles;
    let terrain = data.terrain;

    let plastic_count = props
        .iter()
        .filter(|p| p.material() == Some(stage_model::PropMaterial::Plastic))
        .count();
    let concrete_count = props
        .iter()
        .filter(|p| p.material() == Some(stage_model::PropMaterial::Concrete))
        .count();
    let straw_count = props
        .iter()
        .filter(|p| p.material() == Some(stage_model::PropMaterial::Straw))
        .count();
    assert_eq!(plastic_count, 12, "UK3 doit contenir 12 potelets plastique bol_bw1a");
    assert_eq!(concrete_count, 8, "UK3 doit contenir 8 bornes béton pst_1a (u >= 0.5)");
    assert_eq!(straw_count, 71, "UK3 doit contenir 67 bottes rect + 4 rondes = 71");

    let car_export = car::export_206(
        &decode(&game.join("Game/Cars/206a1N.c3d"))?,
        "peugeot-206.mtl",
    )?;
    let textures = decode(&game.join("Game/Cars/206a1.bfl"))?;
    let materials = car_materials(&car_export, &textures)?;
    let geometry = car_geometry(&car_export.obj, &materials)?;
    let axles = geometry
        .axles
        .with_profile(suspension_profile::DEFAULT_PROFILE)?;
    let collider = &geometry.collider;

    // Bollard `bol_bw1a #8` from user F9 snapshot in UK 3.
    let target = vec3(-421.09, 9.41, 1200.43);
    let f9_pos = vec3(-423.433, 9.734965, 1202.3236);
    let dir = (target - f9_pos).with_y(0.0).normalize();
    let heading = dir.x.atan2(dir.z);
    let start = (target - dir * 3.5).with_y(f9_pos.y);
    let ground = terrain
        .ground(start.xz(), start.y)
        .expect("Terrain sous le point de départ d'approche du potelet UK3");
    let mut car = Car::at_start(start, heading, ground, axles);
    car.set_rolling_velocity(vec2(dir.x, dir.z) * 10.0, axles);
    let basis = BillboardBasis::new(dir);

    let mut max_sign_strength = 0.0_f32;
    let mut max_sign_energy = 0.0_f32;
    let mut scenery_hits = 0u32;
    for _ in 0..90 {
        let before = car;
        let nearby = obstacles.at(billboard_basis(
            camera_target(&car),
            chase_camera(&car, &terrain),
        ));
        assert!(car.step(Controls::default(), &terrain, nearby, collider, axles));
        step_props(
            &mut props,
            &obstacles,
            collider,
            &terrain,
            basis,
            before.pose(),
            &mut car,
            axles,
            None,
        );
        scenery_hits = scenery_hits.max(u32::from(car.scenery_hits));
        max_sign_strength = max_sign_strength.max(car.impacts.sign.strength);
        max_sign_energy = max_sign_energy.max(car.impacts.sign.energy_j);
    }

    let along = (car.position - target).with_y(0.0).dot(dir);
    let end_speed = car.horizontal_speed();
    let bollard_id = props
        .iter()
        .position(|p| p.origin().xz().distance(target.xz()) < 0.35)
        .expect("Le potelet bol_bw1a #8 doit exister");
    let bollard = props[bollard_id]
        .transform(basis, 1.0)
        .expect("Le potelet bol_bw1a #8 doit casser et être éjecté à l'impact");

    println!(
        "UK3 bol_bw1a #8 : scenery_hits={scenery_hits}, max_sign_strength={max_sign_strength:.2}, max_sign_energy={max_sign_energy:.1} J, along={along:.2} m, end_speed={end_speed:.2} m/s, pos={:?}",
        bollard.position
    );
    assert_eq!(scenery_hits, 0, "aucun choc rigide ne doit survenir sur le potelet plastique");
    assert!(
        bollard.position.distance(bollard.origin) > 1.0,
        "le potelet plastique doit être éjecté en corps libre 6 DDL, got {:?}",
        bollard.position
    );
    assert!(
        max_sign_energy < 300.0,
        "l'énergie transmise par le potelet plastique doit rester faible : {max_sign_energy:.1} J"
    );
    assert!(
        end_speed > 6.5 && along > 1.0,
        "la voiture doit traverser le potelet sans blocage : end_speed={end_speed:.2} m/s, along={along:.2} m"
    );

    // Let it settle to sleep, then drive over its resting spot -> MUST wake and move again!
    for _ in 0..480 {
        step_props(
            &mut props,
            &obstacles,
            collider,
            &terrain,
            basis,
            car.pose(),
            &mut car,
            axles,
            None,
        );
    }
    let settled_pos = props[bollard_id].dynamic_body().unwrap().position;
    let repass_start = (settled_pos - dir * 2.5).with_y(settled_pos.y + 0.3);
    if let Some(rg) = terrain.ground(repass_start.xz(), repass_start.y) {
        let mut car2 = Car::at_start(repass_start, heading, rg, axles);
        car2.set_rolling_velocity(vec2(dir.x, dir.z) * 14.0, axles);
        for _ in 0..60 {
            let before = car2;
            car2.position += vec3(car2.velocity.x, 0.0, car2.velocity.z) * STEP;
            step_props(
                &mut props,
                &obstacles,
                collider,
                &terrain,
                basis,
                before.pose(),
                &mut car2,
                axles,
                None,
            );
        }
        let after_repass = props[bollard_id].dynamic_body().unwrap().position;
        assert!(
            after_repass.distance(settled_pos) > 0.25,
            "le potelet au sol doit rester interactif au 2e passage: before={settled_pos:?}, after={after_repass:?}"
        );
    }

    props.iter_mut().for_each(Prop::reset);
    assert!(
        props
            .iter()
            .all(|prop| prop.transform(basis, 1.0).is_none()),
        "tous les props doivent revenir à leur pose initiale après reset"
    );
    Ok(())
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn uk3_concrete_pst1a_blocks_at_medium_speed_and_uproots_at_high_speed() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let data = DriveData::load_installed(&game, false, Stage::new(RallyCountry::Uk, 3))?;
    let mut props = data.stage.props;
    let obstacles = data.obstacles;
    let terrain = data.terrain;

    let car_export = car::export_206(
        &decode(&game.join("Game/Cars/206a1N.c3d"))?,
        "peugeot-206.mtl",
    )?;
    let textures = decode(&game.join("Game/Cars/206a1.bfl"))?;
    let materials = car_materials(&car_export, &textures)?;
    let geometry = car_geometry(&car_export.obj, &materials)?;
    let axles = geometry.axles.with_profile(suspension_profile::DEFAULT_PROFILE)?;
    let collider = &geometry.collider;
    let basis = BillboardBasis::new(Vec3::Z);

    let pst_id = props
        .iter()
        .position(|p| p.material() == Some(stage_model::PropMaterial::Concrete))
        .expect("UK3 doit avoir au moins une borne béton pst_1a");
    let target = props[pst_id].origin();
    let dir = Vec3::Z;
    let start = target - dir * 3.5;
    let ground = terrain.ground(start.xz(), start.y).expect("sol devant borne béton");

    // 1. Medium speed (30 km/h = 8.33 m/s): must rigidly block/deflect with real crash damage & stay anchored!
    let mut slow = Car::at_start(start, 0.0, ground, axles);
    slow.set_rolling_velocity(vec2(0.0, 8.33), axles);
    let mut slow_scenery_e = 0.0_f32;
    let mut slow_max_roll_r = 0.0_f32;
    let mut slow_max_vy = 0.0_f32;
    for _ in 0..80 {
        let before = slow;
        slow.position += vec3(slow.velocity.x, 0.0, slow.velocity.z) * STEP;
        step_props(&mut props, &obstacles, collider, &terrain, basis, before.pose(), &mut slow, axles, None);
        slow_scenery_e = slow_scenery_e.max(slow.impacts.scenery.energy_j);
        slow_max_roll_r = slow_max_roll_r.max(slow.angular_speed.z.abs());
        slow_max_vy = slow_max_vy.max(slow.velocity.y.abs());
    }
    assert_eq!(props[pst_id].is_anchored(), Some(true), "la borne béton doit rester ancrée à 30 km/h");
    assert!(slow_scenery_e > 3_000.0, "choc réel attendu sur borne béton à 30 km/h, got {slow_scenery_e:.1} J");
    assert!(slow.horizontal_speed() < 4.0, "la borne béton doit stopper/freiner fortement à 30 km/h, got {:.2}", slow.horizontal_speed());
    assert!(slow_max_roll_r < 2.5 && slow_max_vy < 1.2, "borne béton basse ne doit pas envoyer la voiture sur 2 roues: roll_r={slow_max_roll_r:.2}, vy={slow_max_vy:.2}");

    // 2. Extreme violent hit (120 km/h = 33.3 m/s): uproots the bollard while dissipating huge energy!
    props.iter_mut().for_each(Prop::reset);
    let mut fast = Car::at_start(start, 0.0, ground, axles);
    fast.set_rolling_velocity(vec2(0.0, 33.3), axles);
    let mut fast_scenery_e = 0.0_f32;
    for _ in 0..40 {
        let before = fast;
        fast.position += vec3(fast.velocity.x, 0.0, fast.velocity.z) * STEP;
        step_props(&mut props, &obstacles, collider, &terrain, basis, before.pose(), &mut fast, axles, None);
        fast_scenery_e = fast_scenery_e.max(fast.impacts.scenery.energy_j);
    }
    assert_eq!(props[pst_id].is_anchored(), Some(false), "la borne béton doit se desceller à choc violent 120 km/h");
    assert!(fast_scenery_e > 15_000.0, "grosse dissipation d'énergie attendue, got {fast_scenery_e:.1} J");
    Ok(())
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn uk3_hay_bales_are_stable_at_spawn_compress_softly_and_collapse_stacks() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let data = DriveData::load_installed(&game, false, Stage::new(RallyCountry::Uk, 3))?;
    let mut props = data.stage.props;
    let obstacles = data.obstacles;
    let terrain = data.terrain;

    let car_export = car::export_206(
        &decode(&game.join("Game/Cars/206a1N.c3d"))?,
        "peugeot-206.mtl",
    )?;
    let textures = decode(&game.join("Game/Cars/206a1.bfl"))?;
    let materials = car_materials(&car_export, &textures)?;
    let geometry = car_geometry(&car_export.obj, &materials)?;
    let axles = geometry.axles.with_profile(suspension_profile::DEFAULT_PROFILE)?;
    let collider = &geometry.collider;
    let basis = BillboardBasis::new(Vec3::Z);

    // 0. Verify 360° watertight closure on UK3 rectangular hay bales (bottom faces synthesized).
    let bot_tris: usize = data
        .stage
        .scenery
        .iter()
        .filter(|m| m.name.starts_with("hay_ba"))
        .flat_map(|m| m.cells.values())
        .flat_map(|verts| verts.chunks_exact(3))
        .filter(|t| {
            let n = (t[1].vertex.position - t[0].vertex.position)
                .cross(t[2].vertex.position - t[0].vertex.position)
                .normalize_or_zero();
            n.y < -0.7
        })
        .count();
    println!("UK3 hay_ba bottom-facing tris: {bot_tris}");
    assert!(bot_tris >= 134, "67 bottes rect UK3 doivent être fermées 360° (attendu >=134 tris dessous, got {bot_tris})");

    // 1. Spawn stability: 240 ticks (2 s) far from bales -> ZERO movement & tiny CPU cost!
    let far_ground = terrain.ground(data.position.xz(), data.position.y).unwrap();
    let mut parked = Car::at_start(data.position, data.heading, far_ground, axles);
    let t0 = std::time::Instant::now();
    for _ in 0..240 {
        step_props(&mut props, &obstacles, collider, &terrain, basis, parked.pose(), &mut parked, axles, None);
    }
    let avg_ms = t0.elapsed().as_secs_f64() * 1000.0 / 240.0;
    println!("UK3 71 bottes au repos : {avg_ms:.4} ms/step");
    assert!(
        props
            .iter()
            .filter(|p| p.material() == Some(stage_model::PropMaterial::Straw))
            .all(|p| p.transform(basis, 1.0).is_none()),
        "aucune botte de paille ne doit bouger ni s'écrouler au spawn"
    );
    assert!(avg_ms < 0.15, "coût CPU au repos trop élevé : {avg_ms:.4} ms/step");

    // 2. Hit a stacked rectangular hay bale pair at 55 km/h (15.3 m/s) -> soft compliant impact, 0 sparks,
    //    straw burst, and upper stacked bale wakes & collapses downward!
    let mut stack_pair = None;
    for (i, pi) in props.iter().enumerate() {
        if pi.material() != Some(stage_model::PropMaterial::Straw)
            || !matches!(pi.dynamic_body().unwrap().shape, dynamic_body::BodyShape::Box { .. })
            || terrain.ground(pi.origin().xz(), pi.origin().y).is_none()
        {
            continue;
        }
        if let Some(j) = props.iter().enumerate().position(|(j, pj)| {
            j != i
                && pj.material() == Some(stage_model::PropMaterial::Straw)
                && matches!(pj.dynamic_body().unwrap().shape, dynamic_body::BodyShape::Box { .. })
                && pj.origin().y > pi.origin().y + 0.30
                && pj.origin().xz().distance(pi.origin().xz()) < 1.3
        }) {
            stack_pair = Some((i, j));
            break;
        }
    }
    let (rect_id, upper_id) = stack_pair.expect("UK3 doit contenir une paire de bottes empilées sur HPC");
    let rect_pos = props[rect_id].origin();
    let upper_before = props[upper_id].origin();
    let start = rect_pos - Vec3::Z * 4.0;
    let rg = terrain.ground(start.xz(), start.y).unwrap_or(far_ground);
    let mut car = Car::at_start(start, 0.0, rg, axles);
    car.position.y = rect_pos.y + 0.15;
    car.set_rolling_velocity(vec2(0.0, 15.3), axles);
    let mut soft_strength = 0.0_f32;
    let mut scenery_e = 0.0_f32;
    let mut straw_fx = 0usize;
    let mut straw_sampled_color = None;
    let mut max_vy = 0.0_f32;
    let mut max_rp = 0.0_f32;
    for _ in 0..160 {
        let before = car;
        car.position += vec3(car.velocity.x, 0.0, car.velocity.z) * STEP;
        let fx = step_props(&mut props, &obstacles, collider, &terrain, basis, before.pose(), &mut car, axles, None);
        for e in fx.iter().filter(|e| e.straw) {
            straw_fx += 1;
            if straw_sampled_color.is_none() {
                straw_sampled_color = e.color;
            }
        }
        soft_strength = soft_strength.max(car.impacts.soft.strength);
        scenery_e = scenery_e.max(car.impacts.scenery.energy_j);
        max_vy = max_vy.max(car.velocity.y.abs());
        max_rp = max_rp.max(car.angular_speed.x.abs()).max(car.angular_speed.z.abs());
    }
    let rect_after = props[rect_id].dynamic_body().unwrap().position;
    let upper_after = props[upper_id].dynamic_body().unwrap().position;
    let rect_car_speed_loss = 15.3 - car.velocity.z;
    println!(
        "UK3 pile rect : lower_move={:.2} m, upper_dy={:.2} m, car_v_z={:.2} (loss={rect_car_speed_loss:.2}), soft={soft_strength:.2}, scenery_e={scenery_e:.1}, straw_fx={straw_fx}, max_vy={max_vy:.3}, max_rp={max_rp:.3}",
        rect_after.distance(rect_pos),
        upper_after.y - upper_before.y,
        car.velocity.z
    );
    assert!(max_vy < 0.8 && max_rp < 1.2, "voiture instable sur pile paille: max_vy={max_vy:.3}, max_rp={max_rp:.3}");
    assert_eq!(scenery_e, 0.0, "la paille ne doit jamais déclencher de choc rigide/étincelle");
    assert!(soft_strength > 0.5, "choc doux attendu sur la paille");
    assert!(straw_fx > 0, "des particules de paille doivent être émises");
    let sc = straw_sampled_color.expect("la couleur réelle DDS de la botte doit être échantillonnée");
    println!("UK3 straw sampled sRGB: ({:.3}, {:.3}, {:.3})", sc.r, sc.g, sc.b);
    assert!(rect_after.distance(rect_pos) > 0.5, "la botte inférieure doit bouger");
    assert!(car.velocity.z < 15.0, "la botte de paille doit freiner sensiblement la voiture");
    assert!(
        upper_after.y < upper_before.y - 0.15,
        "la botte supérieure empilée doit se réveiller et tomber : before={:.2}, after={:.2}",
        upper_before.y,
        upper_after.y
    );

    // 3. Reset cleanly, then hit a round rolling hay bale (`hay_ro1*`) -> heavier braking & rolling!
    props.iter_mut().for_each(Prop::reset);
    let round_id = props
        .iter()
        .position(|p| {
            p.material() == Some(stage_model::PropMaterial::Straw)
                && matches!(p.dynamic_body().unwrap().shape, dynamic_body::BodyShape::Cylinder { .. })
        })
        .expect("UK3 doit contenir une botte ronde hay_ro1*");
    let round_pos = props[round_id].origin();
    let r_start = round_pos - Vec3::Z * 4.5;
    let r_ground = terrain.ground(r_start.xz(), r_start.y).unwrap_or(far_ground);
    let mut r_car = Car::at_start(r_start, 0.0, r_ground, axles);
    r_car.position.y = round_pos.y - 0.25;
    r_car.set_rolling_velocity(vec2(0.0, 15.3), axles);
    let mut r_scenery_e = 0.0_f32;
    let mut r_straw_fx = 0usize;
    for _ in 0..100 {
        let before = r_car;
        r_car.position += vec3(r_car.velocity.x, 0.0, r_car.velocity.z) * STEP;
        let fx = step_props(&mut props, &obstacles, collider, &terrain, basis, before.pose(), &mut r_car, axles, None);
        r_straw_fx += fx.iter().filter(|e| e.straw).count();
        r_scenery_e = r_scenery_e.max(r_car.impacts.scenery.energy_j);
    }
    let round_after = props[round_id].dynamic_body().unwrap().position;
    let round_car_speed_loss = 15.3 - r_car.velocity.z;
    println!(
        "UK3 botte ronde : move={:.2} m, car_v_z={:.2} (loss={round_car_speed_loss:.2}), scenery_e={r_scenery_e:.1}, straw_fx={r_straw_fx}",
        round_after.distance(round_pos),
        r_car.velocity.z
    );
    assert_eq!(r_scenery_e, 0.0, "la botte ronde en paille ne doit pas déclencher d'étincelle");
    assert!(r_straw_fx > 0, "la botte ronde doit émettre des particules de paille");
    assert!(round_after.distance(round_pos) > 0.3, "la botte ronde doit rouler/bouger");
    assert!(
        round_car_speed_loss > rect_car_speed_loss,
        "la botte ronde (~500 kg) doit freiner plus fort que la rectangulaire (~180 kg): round={round_car_speed_loss:.2}, rect={rect_car_speed_loss:.2}"
    );

    props.iter_mut().for_each(Prop::reset);
    assert!(
        props.iter().all(|p| p.transform(basis, 1.0).is_none()),
        "toutes les bottes doivent revenir exactement au repos après reset"
    );
    Ok(())
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn audited_prop_materials_match_real_installed_stages() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let count_mat = |country, stage: u8, mat: stage_model::PropMaterial| -> Result<usize> {
        let data = DriveData::load_installed(&game, false, Stage::new(country, stage))?;
        Ok(data.stage.props.iter().filter(|p| p.material() == Some(mat)).count())
    };
    assert!(count_mat(RallyCountry::Uk, 2, stage_model::PropMaterial::Wood)? >= 3, "uk02 pst_1a bois");
    assert!(count_mat(RallyCountry::Uk, 2, stage_model::PropMaterial::Concrete)? >= 10, "uk02 pst_1a béton");
    assert_eq!(count_mat(RallyCountry::Uk, 11, stage_model::PropMaterial::Rubber)?, 13, "uk11 tyr_st1a");
    assert!(count_mat(RallyCountry::France, 1, stage_model::PropMaterial::Plastic)? >= 1, "fra01 con_rd1");
    assert!(count_mat(RallyCountry::Italy, 1, stage_model::PropMaterial::Plastic)? >= 1, "ita01 bol_bwa");
    assert_eq!(count_mat(RallyCountry::Sweden, 1, stage_model::PropMaterial::HollowMetal)?, 8, "swe01 drm_*");
    assert_eq!(count_mat(RallyCountry::Uk, 1, stage_model::PropMaterial::Wood)?, 16, "uk01 wd_box1a");
    Ok(())
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn installed_ground_textures_supply_particle_colors() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    for rally in RallyCountry::ALL {
      for num in 1..=rally.supported_stage_count() {
        let stage = Stage::new(rally, num);
        let data = DriveData::load_installed(&game, false, stage)?;
        let colors = ground_color::GroundColors::new(&data.stage.ground)?;
        assert!(
            colors
                .at(data.position.with_y(data.ground.height))
                .is_some(),
            "{} start",
            stage.name()
        );
        // Check across each installed map, using HPC contacts rather than visual centroids.
        let mut checked = 0;
        let mut matched = 0;
        for material in &data.stage.ground {
            for face in material.vertices.chunks_exact(3).step_by(20) {
                let center = face.iter().map(|v| v.position).sum::<Vec3>() / 3.0;
                if let Some(ground) = data.terrain.ground(center.xz(), center.y) {
                    checked += 1;
                    matched += usize::from(colors.at(center.with_y(ground.height)).is_some());
                }
            }
        }
        println!(
            "{}: {matched}/{checked} ground contacts with texture colour",
            stage.name()
        );
        assert!(checked > 100 && matched * 100 / checked >= 95);
      }
    }
    Ok(())
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn loads_installed_finland_3_and_4_and_follows_route_to_finish() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let finhit = decode(&game.join("Game/Tracks/Finland/finhit.bfl"))?;
    let finhit_entries = archive(&finhit)?;
    let invis_dds = finhit_entries["invis.dds"];
    for stage in [Stage::new(crate::drive::RallyCountry::Finland, 3), Stage::new(crate::drive::RallyCountry::Finland, 4)] {
        let data = DriveData::load_installed(&game, true, stage)?;
        assert!(data.stage.ground.iter().any(|m| !m.vertices.is_empty()));
        assert!(!data.stage.scenery.is_empty());
        if stage == Stage::new(crate::drive::RallyCountry::Finland, 3) {
            assert!(
                data.stage
                    .ground
                    .iter()
                    .all(|m| m.vertices.is_empty() || m.texture.as_slice() != invis_dds),
                "Finlande 3 ne doit pas conserver de faces de sol invisibles"
            );
        }
        let mut route = data.route.ok_or("Tracé chronométré absent")?;
        let points = route.polyline_xz();
        assert!(points.len() > 20, "{} : tracé trop court", stage.name());
        let mut previous = data.position.xz();
        let mut elapsed = 0.0;
        let mut calls = 0;
        let mut finished = false;
        'walk: for &next in &points {
            let from = previous;
            for step in 1..=10 {
                let current = from.lerp(next, step as f32 / 10.0);
                elapsed += 0.05;
                calls += usize::from(route.next_call(previous, 22.0).is_some());
                if route.update(previous, current, elapsed) {
                    finished = true;
                    break 'walk;
                }
                previous = current;
            }
        }
        assert!(finished, "{} : arrivée non atteinte", stage.name());
        assert_eq!(route.progress(), 1.0);
        assert!(calls > 5, "{} : trop peu d’annonces copilote ({calls})", stage.name());
        println!(
            "{} : tracé validé ({} points, {} partiels, {calls} annonces copilote)",
            stage.name(),
            points.len(),
            route.split_times().len(),
        );
    }
    Ok(())
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn loads_installed_finland_5_to_10_and_follows_route_to_finish() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    for stage in [
        Stage::new(crate::drive::RallyCountry::Finland, 5),
        Stage::new(crate::drive::RallyCountry::Finland, 6),
        Stage::new(crate::drive::RallyCountry::Finland, 7),
        Stage::new(crate::drive::RallyCountry::Finland, 8),
        Stage::new(crate::drive::RallyCountry::Finland, 9),
        Stage::new(crate::drive::RallyCountry::Finland, 10),
    ] {
        let data = DriveData::load_installed(&game, true, stage)?;
        assert!(data.stage.ground.iter().any(|m| !m.vertices.is_empty()));
        assert!(!data.stage.scenery.is_empty());
        for (_, surface) in data.terrain.acoustic_mesh().1 {
            assert!(
                matches!(
                    surface,
                    13 | 19
                        | 21
                        | 22
                        | 26
                        | 32
                        | 38
                        | 46
                        | 47
                        | 48
                        | 50
                        | terrain::ROCK
                        | terrain::DEEP_WATER
                ),
                "{} : surface HPC non mappée ({surface})",
                stage.name()
            );
        }
        let mut route = data.route.ok_or("Tracé chronométré absent")?;
        let points = route.polyline_xz();
        assert!(points.len() > 20, "{} : tracé trop court", stage.name());
        let mut previous = data.position.xz();
        let mut elapsed = 0.0;
        let mut calls = 0;
        let mut finished = false;
        'walk: for &next in &points {
            let from = previous;
            for step in 1..=10 {
                let current = from.lerp(next, step as f32 / 10.0);
                elapsed += 0.05;
                calls += usize::from(route.next_call(previous, 22.0).is_some());
                if route.update(previous, current, elapsed) {
                    finished = true;
                    break 'walk;
                }
                previous = current;
            }
        }
        assert!(finished, "{} : arrivée non atteinte", stage.name());
        assert_eq!(route.progress(), 1.0);
        assert!(
            !route.split_times().is_empty(),
            "{} : aucun temps partiel",
            stage.name()
        );
        assert!(
            calls > 5,
            "{} : trop peu d’annonces copilote ({calls})",
            stage.name()
        );
        println!(
            "{} : tracé validé ({} points, {} partiels, {calls} annonces copilote)",
            stage.name(),
            points.len(),
            route.split_times().len(),
        );
    }
    Ok(())
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn loads_installed_greece_2_to_11_and_follows_route_to_finish() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let package = vehicle::Package::load(&game, DEFAULT_CAR)?;
    let (car_model, _) = package.model()?;
    let grehit = decode(&game.join("Game/Tracks/Greece/grehit.bfl"))?;
    let grehit_entries = archive(&grehit)?;
    let gre_invis_dds = grehit_entries["invis.dds"];
    for stage in [
        Stage::new(crate::drive::RallyCountry::Greece, 2),
        Stage::new(crate::drive::RallyCountry::Greece, 3),
        Stage::new(crate::drive::RallyCountry::Greece, 4),
        Stage::new(crate::drive::RallyCountry::Greece, 5),
        Stage::new(crate::drive::RallyCountry::Greece, 6),
        Stage::new(crate::drive::RallyCountry::Greece, 7),
        Stage::new(crate::drive::RallyCountry::Greece, 8),
        Stage::new(crate::drive::RallyCountry::Greece, 9),
        Stage::new(crate::drive::RallyCountry::Greece, 10),
        Stage::new(crate::drive::RallyCountry::Greece, 11),
    ] {
        let data = DriveData::load_installed(&game, true, stage)?;
        assert!(data.stage.ground.iter().any(|m| !m.vertices.is_empty()));
        assert!(!data.stage.scenery.is_empty());
        assert!(
            terrain::is_road(data.ground.surface),
            "{} : le départ doit être sur la route (surface={})",
            stage.name(),
            data.ground.surface
        );
        let start_car = Car::at_start(data.position, data.heading, data.ground, car_model.axles);
        assert!(
            !data
                .obstacles
                .at(BillboardBasis::new(Vec3::Z))
                .overlaps(&car_model.collider, start_car.pose()),
            "{} : la voiture spawne dans un obstacle",
            stage.name()
        );
        if stage == Stage::new(crate::drive::RallyCountry::Greece, 11) {
            // Regression check for the overhead Michelin arch (`bar_gy1b` in temp.c3d):
            // the archway under the banner must remain freely drivable.
            let forward = vec3(0.487, 0.0, -0.873).normalize();
            let heading = forward.x.atan2(forward.z);
            let arch_mid = vec3(-172.575, 3.9, 111.065);
            let approach = arch_mid - forward * 3.0;
            let approach_ground = data
                .terrain
                .ground(approach.xz(), approach.y + 2.0)
                .expect("sol présent devant l'arche de Grèce 11");
            let approach_car = Car::at_start(
                vec3(approach.x, approach_ground.height, approach.z),
                heading,
                approach_ground,
                car_model.axles,
            );
            assert!(
                data.obstacles
                    .at(BillboardBasis::new(Vec3::Z))
                    .cast(&car_model.collider, approach_car.pose(), forward * 6.0)
                    .is_none(),
                "Grèce 11 : mur invisible sous l'arche Michelin"
            );
        }
        assert!(
            data.stage
                .ground
                .iter()
                .all(|m| m.vertices.is_empty() || m.texture.as_slice() != gre_invis_dds),
            "{} ne doit pas conserver de faces de sol invisibles",
            stage.name()
        );
        assert!(
            data.stage
                .scenery
                .iter()
                .all(|m| m.texture.as_slice() != gre_invis_dds),
            "{} ne doit pas conserver de faces de décor invisibles",
            stage.name()
        );
        for (_, surface) in data.terrain.acoustic_mesh().1 {
            assert!(
                matches!(
                    surface,
                    13 | 19
                        | 21
                        | 22
                        | 26
                        | 32
                        | 38
                        | 46
                        | 47
                        | 48
                        | 50
                        | terrain::ROCK
                        | terrain::DEEP_WATER
                ),
                "{} : surface HPC non mappée ({surface})",
                stage.name()
            );
        }
        let mut route = data.route.ok_or("Tracé chronométré absent")?;
        let points = route.polyline_xz();
        assert!(points.len() > 20, "{} : tracé trop court", stage.name());
        let mut previous = data.position.xz();
        let mut elapsed = 0.0;
        let mut calls = 0;
        let mut finished = false;
        'walk: for &next in &points {
            let from = previous;
            for step in 1..=10 {
                let current = from.lerp(next, step as f32 / 10.0);
                elapsed += 0.05;
                calls += usize::from(route.next_call(previous, 22.0).is_some());
                if route.update(previous, current, elapsed) {
                    finished = true;
                    break 'walk;
                }
                previous = current;
            }
        }
        assert!(finished, "{} : arrivée non atteinte", stage.name());
        assert_eq!(route.progress(), 1.0);
        assert!(
            !route.split_times().is_empty(),
            "{} : aucun temps partiel",
            stage.name()
        );
        assert!(
            calls > 5,
            "{} : trop peu d’annonces copilote ({calls})",
            stage.name()
        );
        println!(
            "{} : tracé validé ({} points, {} partiels, {calls} annonces copilote)",
            stage.name(),
            points.len(),
            route.split_times().len(),
        );
    }
    Ok(())
}

#[cfg(all(test, windows))]
fn verify_installed_country_stages(
    rally: RallyCountry,
    stage_numbers: impl IntoIterator<Item = u8>,
    expected_splits: impl Fn(u8) -> usize,
) -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let package = vehicle::Package::load(&game, DEFAULT_CAR)?;
    let (car_model, _) = package.model()?;
    let hit = decode(
        &game
            .join("Game/Tracks")
            .join(rally.folder())
            .join(format!("{}hit.bfl", rally.code())),
    )?;
    let hit_entries = archive(&hit)?;
    let invis_dds = hit_entries.get("invis.dds").copied();
    for num in stage_numbers {
        let stage = Stage::new(rally, num);
        let data = DriveData::load_installed(&game, true, stage)?;
        assert!(data.stage.ground.iter().any(|m| !m.vertices.is_empty()));
        assert!(!data.stage.scenery.is_empty());
        assert!(
            terrain::is_road(data.ground.surface),
            "{} : le départ doit être sur la route (surface={})",
            stage.name(),
            data.ground.surface
        );
        let start_car = Car::at_start(data.position, data.heading, data.ground, car_model.axles);
        assert!(
            !data
                .obstacles
                .at(BillboardBasis::new(Vec3::Z))
                .overlaps(&car_model.collider, start_car.pose()),
            "{} : la voiture spawne dans un obstacle",
            stage.name()
        );
        if let Some(invis) = invis_dds {
            assert!(
                data.stage
                    .ground
                    .iter()
                    .all(|m| m.vertices.is_empty() || m.texture.as_slice() != invis),
                "{} ne doit pas conserver de faces de sol invisibles",
                stage.name()
            );
            assert!(
                data.stage
                    .scenery
                    .iter()
                    .all(|m| m.texture.as_slice() != invis),
                "{} ne doit pas conserver de faces de décor invisibles",
                stage.name()
            );
        }
        let unknown = data.terrain.unknown_surface_ids();
        assert!(
            unknown.is_empty(),
            "{} : surface HPC non mappée ({unknown:?})",
            stage.name()
        );
        for (_, surface) in data.terrain.acoustic_mesh().1 {
            assert_ne!(
                terrain::SurfaceKind::from_id(surface),
                terrain::SurfaceKind::Default,
                "{} : surface acoustique non mappée ({surface})",
                stage.name()
            );
        }
        let colors = ground_color::GroundColors::new(&data.stage.ground)?;
        assert!(
            colors
                .at(data.position.with_y(data.ground.height))
                .is_some(),
            "{} : ground_colors absent au départ",
            stage.name()
        );
        let mut checked = 0usize;
        let mut matched = 0usize;
        for material in &data.stage.ground {
            for face in material.vertices.chunks_exact(3).step_by(20) {
                let center = face.iter().map(|v| v.position).sum::<Vec3>() / 3.0;
                if let Some(ground) = data.terrain.ground(center.xz(), center.y) {
                    checked += 1;
                    matched += usize::from(colors.at(center.with_y(ground.height)).is_some());
                }
            }
        }
        assert!(
            checked > 100 && matched * 100 / checked >= 95,
            "{} : couverture ground_colors insuffisante ({matched}/{checked})",
            stage.name()
        );
        let mut route = data.route.ok_or("Tracé chronométré absent")?;
        let points = route.polyline_xz();
        assert!(points.len() > 20, "{} : tracé trop court", stage.name());
        let mut previous = data.position.xz();
        let mut elapsed = 0.0;
        let mut calls = 0;
        let mut finished = false;
        'walk: for &next in &points {
            let from = previous;
            for step in 1..=10 {
                let current = from.lerp(next, step as f32 / 10.0);
                elapsed += 0.05;
                calls += usize::from(route.next_call(previous, 22.0).is_some());
                if route.update(previous, current, elapsed) {
                    finished = true;
                    break 'walk;
                }
                previous = current;
            }
        }
        assert!(finished, "{} : arrivée non atteinte", stage.name());
        assert_eq!(route.progress(), 1.0);
        let want_splits = expected_splits(num);
        assert_eq!(
            route.split_times().len(),
            want_splits,
            "{} : {want_splits} temps partiels attendus",
            stage.name()
        );
        assert!(
            calls > 5,
            "{} : trop peu d’annonces copilote ({calls})",
            stage.name()
        );
        println!(
            "{} : tracé validé ({} points, {} partiels, {calls} annonces, gc={matched}/{checked})",
            stage.name(),
            points.len(),
            route.split_times().len(),
        );
    }
    Ok(())
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn loads_installed_france_2_to_10_and_follows_route_to_finish() -> Result<()> {
    verify_installed_country_stages(RallyCountry::France, 2..=10, |_| 8)
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn loads_installed_italy_2_to_10_and_follows_route_to_finish() -> Result<()> {
    verify_installed_country_stages(RallyCountry::Italy, 2..=10, |_| 8)
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn loads_installed_sweden_2_to_11_and_follows_route_to_finish() -> Result<()> {
    verify_installed_country_stages(RallyCountry::Sweden, 2..=11, |n| {
        if n == 11 { 2 } else { 8 }
    })
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn loads_installed_australia_2_to_10_and_follows_route_to_finish() -> Result<()> {
    verify_installed_country_stages(RallyCountry::Australia, 2..=10, |_| 8)
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn loads_installed_kenya_2_to_11_and_follows_route_to_finish() -> Result<()> {
    verify_installed_country_stages(RallyCountry::Kenya, 2..=11, |n| {
        if n == 11 { 2 } else { 8 }
    })?;
    // Regression check for corrupted single-node spike in ken04.cat (node 14).
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let data = DriveData::load_installed(&game, true, Stage::new(RallyCountry::Kenya, 4))?;
    let pts = data.route.ok_or("Tracé Kenya 4 absent")?.polyline_xz();
    for pair in pts.windows(2) {
        let step = pair[0].distance(pair[1]);
        assert!(
            step < 30.0,
            "Kenya 4 : saut anormal du tracé CAT ({step:.1} m entre {:?} et {:?})",
            pair[0],
            pair[1]
        );
    }
    Ok(())
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn loads_installed_uk_2_to_11_and_follows_route_to_finish() -> Result<()> {
    verify_installed_country_stages(RallyCountry::Uk, 2..=11, |n| {
        if n == 11 { 2 } else { 8 }
    })
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn loads_installed_first_stages_of_other_rallies_and_follows_route_to_finish() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let package = vehicle::Package::load(&game, DEFAULT_CAR)?;
    let grehit = decode(&game.join("Game/Tracks/Greece/grehit.bfl"))?;
    let grehit_entries = archive(&grehit)?;
    let gre_invis_dds = grehit_entries["invis.dds"];
    for stage in [
        Stage::GREECE,
        Stage::AUSTRALIA,
        Stage::KENYA,
        Stage::ITALY,
        Stage::UK,
    ] {
        let data = DriveData::load_installed(&game, true, stage)?;
        assert!(data.stage.ground.iter().any(|m| !m.vertices.is_empty()));
        assert!(!data.stage.scenery.is_empty());
        if stage == Stage::GREECE {
            assert!(
                data.stage
                    .ground
                    .iter()
                    .all(|m| m.vertices.is_empty() || m.texture.as_slice() != gre_invis_dds),
                "Grèce 1 ne doit pas conserver de faces de sol invisibles"
            );
            assert!(
                data.stage
                    .scenery
                    .iter()
                    .all(|m| m.texture.as_slice() != gre_invis_dds),
                "Grèce 1 ne doit pas conserver de faces de décor invisibles"
            );
        }
        let unknown = data.terrain.unknown_surface_ids();
        assert!(
            unknown.is_empty(),
            "{} : surface HPC non mappée ({unknown:?})",
            stage.name()
        );
        let setup = stage.default_206_setup();
        let (geometry, _) = package.model_for_tires(setup.tires)?;
        let mut axles = geometry.axles;
        axles.apply_suspension_setup(setup);
        let spawn = Car::at_start_with_setup(
            data.position,
            data.heading,
            data.ground,
            axles,
            setup,
            package.vehicle.powertrain(setup),
        );
        let nearby = data.obstacles.at(billboard_basis(
            camera_target(&spawn),
            chase_camera(&spawn, &data.terrain),
        ));
        assert!(
            !nearby.overlaps(&geometry.collider, spawn.pose()),
            "{} : grille de départ occupée par un obstacle rigide",
            stage.name()
        );
        let mut route = data.route.ok_or("Tracé chronométré absent")?;
        let points = route.polyline_xz();
        assert!(points.len() > 20, "{} : tracé trop court", stage.name());
        let mut previous = data.position.xz();
        let mut elapsed = 0.0;
        let mut calls = 0;
        let mut finished = false;
        'walk: for &next in &points {
            let from = previous;
            for step in 1..=10 {
                let current = from.lerp(next, step as f32 / 10.0);
                elapsed += 0.05;
                calls += usize::from(route.next_call(previous, 22.0).is_some());
                if route.update(previous, current, elapsed) {
                    finished = true;
                    break 'walk;
                }
                previous = current;
            }
        }
        assert!(finished, "{} : arrivée non atteinte", stage.name());
        assert_eq!(route.progress(), 1.0);
        assert_eq!(
            route.split_times().len(),
            8,
            "{} : 8 temps partiels attendus",
            stage.name()
        );
        assert!(
            calls > 5,
            "{} : trop peu d’annonces copilote ({calls})",
            stage.name()
        );
        println!(
            "{} : tracé validé ({} points, {} partiels, {calls} annonces copilote, départ surface {})",
            stage.name(),
            points.len(),
            route.split_times().len(),
            data.ground.surface,
        );
    }
    Ok(())
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn greece_start_cables_italy_cliff_wall_and_uk_sharp_corners_regressions() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let package = vehicle::Package::load(&game, DEFAULT_CAR)?;

    // 1. Grèce 1 & Italie 1 : franchissement fluide des câbles de départ sans blocage ni choc rigide.
    for stage in [Stage::GREECE, Stage::ITALY] {
        let data = DriveData::load_installed(&game, true, stage)?;
        assert!(
            !data.terrain.road_cables().is_empty(),
            "{} : câbles de départ attendus sur le terrain",
            stage.name()
        );
        let setup = stage.default_206_setup();
        let (geometry, _) = package.model_for_tires(setup.tires)?;
        let mut axles = geometry.axles;
        axles.apply_suspension_setup(setup);
        let mut car = Car::at_start_with_setup(
            data.position,
            data.heading,
            data.ground,
            axles,
            setup,
            package.vehicle.powertrain(setup),
        );
        let forward = car.forward();
        let nearby = data
            .obstacles
            .at(BillboardBasis::new(vec3(forward.x, 0.0, forward.y)));
        let initial = car.position;
        for tick in 0..240 {
            assert!(
                car.step(
                    Controls {
                        accelerate: 1.0,
                        ..Controls::default()
                    },
                    &data.terrain,
                    nearby,
                    &geometry.collider,
                    axles,
                ),
                "{} : sortie de terrain au tick {tick}",
                stage.name()
            );
            assert_eq!(
                car.scenery_hits, 0,
                "{} : choc rigide sur les câbles de départ au tick {tick}",
                stage.name()
            );
            assert!(
                !car.scenery_blocked_pose,
                "{} : voiture bloquée sur les câbles de départ au tick {tick}",
                stage.name()
            );
        }
        let progress = (car.position - initial).xz().dot(forward);
        assert!(
            progress > 8.0,
            "{} : progression insuffisante au départ ({progress:.2} m)",
            stage.name()
        );
    }

    // 2. Italie 1 : mur de soutènement en pierre (bnk2_a) présent dans les obstacles et aucune téléportation falaise.
    {
        let data = DriveData::load_installed(&game, true, Stage::ITALY)?;
        let setup = Stage::ITALY.default_206_setup();
        let (geometry, _) = package.model_for_tires(setup.tires)?;
        let mut axles = geometry.axles;
        axles.apply_suspension_setup(setup);
        let start = vec3(-261.0, 26.0, 887.2);
        let ground = data
            .terrain
            .ground(start.xz(), start.y)
            .ok_or("Sol absent près du mur de soutènement d’Italie 1")?;
        // Angle toward the stone retaining wall on the left edge of the road (~z=885.3).
        let heading = (vec2(1.0, -0.7)).x.atan2(-0.7);
        let mut car = Car::at_start_with_setup(
            start,
            heading,
            ground,
            axles,
            setup,
            package.vehicle.powertrain(setup),
        );
        car.set_rolling_velocity(vec2(12.0, -8.5), axles);
        let nearby = data.obstacles.at(BillboardBasis::new(Vec3::Z));
        let mut hit_wall = false;
        for _ in 0..90 {
            car.step(Controls::default(), &data.terrain, nearby, &geometry.collider, axles);
            if car.scenery_hits > 0 {
                hit_wall = true;
            }
            assert!(
                car.position.y < 28.0,
                "Italie 1 : téléportation verticale sur la falaise (y={:.2})",
                car.position.y
            );
        }
        assert!(
            hit_wall,
            "Italie 1 : le mur de soutènement bnk2_a doit bloquer la voiture"
        );
    }

    // 3. Royaume-Uni 1 : coupe à la corde dans les virages serrés (53->54, 155->156, 418->419) jusqu’à l’arrivée.
    {
        let data = DriveData::load_installed(&game, true, Stage::UK)?;
        let mut route = data.route.ok_or("Tracé chronométré UK 1 absent")?;
        let mut points = route.polyline_xz();
        // Smoothly cut inside sharp corner vertices (matching real driving lines).
        let cut_indices: Vec<usize> = (1..points.len() - 1)
            .filter(|&i| {
                let d0 = (points[i] - points[i - 1]).normalize_or_zero();
                let d1 = (points[i + 1] - points[i]).normalize_or_zero();
                d0.dot(d1) < 0.75
            })
            .collect();
        for i in cut_indices {
            points[i] = points[i].lerp(0.5 * (points[i - 1] + points[i + 1]), 0.45);
        }
        let mut previous = data.position.xz();
        let mut elapsed = 0.0;
        let mut finished = false;
        'walk: for &next in &points {
            let from = previous;
            for step in 1..=10 {
                let current = from.lerp(next, step as f32 / 10.0);
                elapsed += 0.05;
                if route.update(previous, current, elapsed) {
                    finished = true;
                    break 'walk;
                }
                previous = current;
            }
        }
        assert!(
            finished,
            "Royaume-Uni 1 : arrivée non déclenchée en coupant les virages serrés (progression {:.1}%)",
            route.progress() * 100.0
        );
        assert_eq!(route.split_times().len(), 8);
    }

    Ok(())
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn loads_installed_france_and_follows_route_to_finish() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let data = DriveData::load_installed(&game, true, Stage::FRANCE)?;
    assert!(data.stage.ground.iter().any(|m| !m.vertices.is_empty()));
    assert!(!data.stage.scenery.is_empty());
    // Single sponsor sheets must show their reverse, and authored pairs must cull it.
    let faces_at = |point: Vec3| {
        data.stage.scenery.iter().flat_map(move |material| {
            material
                .cells
                .iter()
                .flat_map(move |(&(_, _, double_sided), vertices)| {
                    vertices.chunks_exact(3).filter_map(move |face| {
                        let center = face.iter().map(|v| v.vertex.position).sum::<Vec3>() / 3.0;
                        (center.distance(point) < 0.02).then_some(double_sided)
                    })
                })
        })
    };
    assert_eq!(
        faces_at(vec3(-1436.8734, 26.774872, 534.01044)).collect::<Vec<_>>(),
        [true]
    );
    assert_eq!(
        faces_at(vec3(-734.67706, 13.019028, 858.4135)).collect::<Vec<_>>(),
        [false, false]
    );
    assert_eq!(data.ground.surface, terrain::ASPHALT);
    let textures = decode(&game.join("Game/Cars/206a1.bfl"))?;
    let setup = Stage::FRANCE.default_206_setup();
    let (geometry, _) = load_race_206(&game, &textures, setup.tires)?;
    let mut axles = geometry
        .axles
        .with_profile(suspension_profile::DEFAULT_PROFILE)?;
    axles.apply_suspension_setup(setup);
    let spawn = Car::at_start(data.position, data.heading, data.ground, axles).with_setup(setup);
    let nearby = data.obstacles.at(billboard_basis(
        camera_target(&spawn),
        chase_camera(&spawn, &data.terrain),
    ));
    assert!(
        !nearby.overlaps(&geometry.collider, spawn.pose()),
        "Grille occupée par le décor"
    );
    // Start each controlled sweep just before the rigid hit preceding an F9 marker.
    let mut props = data.stage.props;
    let sites = [
        (
            vec3(-1424.4073, 15.906762, 948.24695),
            4.751742,
            0.012264207,
            0.045477286,
            vec2(-9.799708, 0.4880467),
            vec2(-1426.478, 946.93304),
        ),
        (
            vec3(-1600.0785, 37.492508, 433.09482),
            2.8379803,
            0.0067265476,
            -0.035593037,
            vec2(4.6077375, -9.191246),
            vec2(-1600.3229, 430.83606),
        ),
    ];
    for (position, heading, pitch, roll, velocity, shrub_center) in sites {
        let direction = velocity.normalize();
        let billboard = BillboardBasis::new(vec3(direction.x, 0.0, direction.y));
        let fixed = data.obstacles.at(billboard);
        let mut car = Car::at_start(position, heading, data.ground, axles);
        car.position = position;
        car.pitch = pitch;
        car.roll = roll;
        car.set_rolling_velocity(velocity, axles);
        for _ in 0..48 {
            let before = car;
            let travel = vec3(car.velocity.x, 0.0, car.velocity.y) * STEP;
            assert!(
                fixed.cast(&geometry.collider, car.pose(), travel).is_none(),
                "Rigid obstacle at {}",
                car.position
            );
            car.position += travel;
            step_props(
                &mut props,
                &data.obstacles,
                &geometry.collider,
                &data.terrain,
                billboard,
                before.pose(),
                &mut car,
                axles,
                None,
            );
        }
        let shrub = props
            .iter()
            .filter_map(|prop| prop.transform(billboard, 1.0))
            .find(|pose| pose.origin.xz().distance(shrub_center) < 0.05)
            .expect("The shrub at the F9 marker must bend");
        assert!(shrub.axes.y_axis.xz().dot(direction) > 0.8);
        let speed_lost = velocity.length() - car.velocity.length();
        println!("Shrub at {shrub_center}: speed loss {speed_lost:.2} m/s");
        assert!((0.85..1.6).contains(&speed_lost), "{speed_lost:.2} m/s");
        assert!((car.position - position).xz().dot(direction) > 3.0);
        props.iter_mut().for_each(Prop::reset);
    }

    // The red sign struck by the Stratos at the second session's F9 location.
    let package = vehicle::Package::load(&game, "stratos")?;
    let (stratos, _) = package.model()?;
    let stratos_axles = stratos.axles;
    let billboard = BillboardBasis::new(Vec3::Z);
    let position = vec3(-1601.747, 37.25214, 459.98007);
    let ground = data.terrain.ground(position.xz(), position.y).unwrap();
    let mut car = Car::at_start(position, 0.66596866, ground, stratos_axles);
    car.position = position;
    let velocity = vec2(2.2817788, 15.393917);
    car.set_rolling_velocity(velocity, stratos_axles);
    let mut peak_loss = 0.0_f32;
    for _ in 0..35 {
        let before = car;
        let travel = vec3(car.velocity.x, 0.0, car.velocity.y) * STEP;
        assert!(
            data.obstacles
                .at(billboard)
                .cast(&stratos.collider, car.pose(), travel)
                .is_none()
        );
        car.position += travel;
        step_props(
            &mut props,
            &data.obstacles,
            &stratos.collider,
            &data.terrain,
            billboard,
            before.pose(),
            &mut car,
            stratos_axles,
            None,
        );
        peak_loss = peak_loss.max(before.velocity.length() - car.velocity.length());
    }
    let sign = props
        .iter()
        .filter_map(|prop| prop.transform(billboard, 1.0))
        .find(|pose| pose.origin.xz().distance(vec2(-1600.9, 461.7)) < 0.1)
        .expect("The roadside sign at the F9 collision must fold");
    assert_eq!(sign.position, sign.origin);
    assert!(sign.axes.y_axis.z > 0.9);
    println!(
        "Red sign: initial hit {peak_loss:.2} m/s at {:.1} km/h",
        velocity.length() * 3.6
    );
    assert!(peak_loss > 3.2, "Initial hit: {peak_loss:.2} m/s");

    // A fresh pass presses the already flat sign on the chosen side of the car.
    let sign_tip = sign.origin.xz() + vec2(0.15, 1.2);
    for (offset, expected_yaw) in [(-0.55, 1.0), (0.55, -1.0), (2.0, 0.0)] {
        let point = sign_tip + vec2(offset, 0.0);
        let ground = data.terrain.ground(point, sign.origin.y).unwrap();
        let mut crossing = Car::at_start(
            vec3(point.x, ground.height, point.y),
            0.0,
            ground,
            stratos_axles,
        );
        crossing.set_rolling_velocity(Vec2::Y * 8.0, stratos_axles);
        let before = crossing;
        crossing.position.z += 8.0 * STEP;
        step_props(
            &mut props,
            &data.obstacles,
            &stratos.collider,
            &data.terrain,
            billboard,
            before.pose(),
            &mut crossing,
            stratos_axles,
            None,
        );
        let loss = 8.0 - crossing.velocity.length();
        if expected_yaw == 0.0 {
            assert_eq!(loss, 0.0);
        } else {
            assert!((0.03..0.034).contains(&loss), "Flat sign: {loss:.3} m/s");
            assert!(crossing.angular_speed.y * expected_yaw > 0.005);
        }
    }

    // Cross the foliage near the marker from the track side. It brakes only
    // while the masked mesh touches the car, without moving any scenery.
    let hedge = vec2(-713.2254, 865.3571);
    let direction = vec2(0.915, -0.395).normalize();
    let approach = hedge - direction * 2.5;
    let ground = data.terrain.ground(approach, 12.6).unwrap();
    let mut crossing = Car::at_start(
        vec3(approach.x, ground.height, approach.y),
        direction.x.atan2(direction.y),
        ground,
        axles,
    );
    crossing.set_rolling_velocity(direction * 8.0, axles);
    props.iter_mut().for_each(Prop::reset);
    let mut brushes = 0;
    for _ in 0..80 {
        let before = crossing;
        let travel = vec3(crossing.velocity.x, 0.0, crossing.velocity.y) * STEP;
        crossing.position += travel;
        let brushing = data
            .obstacles
            .brush_contact(&geometry.collider, before.pose(), crossing.pose())
            .is_some();
        step_props(
            &mut props,
            &data.obstacles,
            &geometry.collider,
            &data.terrain,
            billboard,
            before.pose(),
            &mut crossing,
            axles,
            None,
        );
        let loss = before.velocity.length() - crossing.velocity.length();
        if brushing {
            assert!(
                data.obstacles
                    .at(billboard)
                    .cast(&geometry.collider, before.pose(), travel)
                    .is_none()
            );
            assert!((0.01..0.06).contains(&loss), "Brushing loss: {loss}");
            brushes += 1;
        } else {
            assert_eq!(loss, 0.0);
        }
    }
    assert!(brushes > 5 && brushes < 75, "{brushes} brush contact steps");
    assert!(
        props
            .iter()
            .all(|prop| prop.transform(billboard, 1.0).is_none())
    );

    assert_installed_sign_folds(
        &mut props,
        &data.obstacles,
        &data.terrain,
        &geometry.collider,
        axles,
        vec3(-995.8, 19.5, 361.8),
        vec2(0.966, -0.259),
    );

    let mut parked = spawn;
    for _ in 0..240 {
        assert!(parked.step(
            Controls {
                handbrake: true,
                ..Controls::default()
            },
            &data.terrain,
            nearby,
            &geometry.collider,
            axles
        ));
    }
    assert!(parked.position.xz().distance(spawn.position.xz()) < 0.15);
    let mut driving = parked;
    for _ in 0..360 {
        assert!(driving.step(
            Controls {
                accelerate: 0.65,
                ..Controls::default()
            },
            &data.terrain,
            nearby,
            &geometry.collider,
            axles
        ));
    }
    assert!(
        driving.position.xz().distance(parked.position.xz()) > 5.0,
        "Départ bloqué"
    );
    let bytes = decode(&game.join("Game/Tracks/France/fra01hi.bfl"))?;
    let entries = archive(&bytes)?;
    let cat = entries["fra01.cat"];
    let mut route = data.route.unwrap();
    assert_eq!(route.splits(), 8);
    let mut previous = data.position.xz();
    let mut elapsed = 0.0;
    let mut calls = 0;
    let mut coverage = 0;
    let mut surfaces = std::collections::BTreeMap::<u16, usize>::new();
    for node in cat.chunks_exact(44).skip(2) {
        let fixed = |offset| -> Result<f32> {
            Ok(i32::from_le_bytes(crate::field(node, offset)?) as f32 / 65536.0)
        };
        let point = track_to_world(vec3(fixed(0)?, fixed(4)?, fixed(8)?));
        if let Some(hit) = data.terrain.ground(point.xz(), point.y) {
            coverage += 1;
            *surfaces.entry(hit.surface).or_default() += 1;
        }
        let from = previous;
        for step in 1..=10 {
            let current = from.lerp(point.xz(), step as f32 / 10.0);
            elapsed += 0.05;
            calls += usize::from(route.next_call(previous, 22.0).is_some());
            if route.update(previous, current, elapsed) {
                println!(
                    "France 1: sol sur {coverage} points, surfaces {surfaces:?}, {calls} annonces, départ {:?}",
                    data.ground.surface
                );
                assert_eq!(route.progress(), 1.0);
                assert_eq!(route.split_times().len(), 8);
                assert!(route.split_times().windows(2).all(|p| p[0] < p[1]));
                assert!(calls > 10);
                assert!(coverage > 490);
                assert!(surfaces.get(&terrain::ASPHALT).copied().unwrap_or(0) > 490);
                return Ok(());
            }
            previous = current;
        }
    }
    Err("Arrivée de France 1 non atteinte".into())
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn italy_1_uncovered_embankments_block_car() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let package = vehicle::Package::load(&game, DEFAULT_CAR)?;
    let data = DriveData::load_installed(&game, true, Stage::ITALY)?;
    let setup = Stage::ITALY.default_206_setup();
    let (geometry, _) = package.model_for_tires(setup.tires)?;
    let mut axles = geometry.axles;
    axles.apply_suspension_setup(setup);
    let nearby = data.obstacles.at(BillboardBasis::new(Vec3::Z));

    for (label, start, max_x) in [
        (
            "premier virage (gr5_t3)",
            vec3(-991.5, 19.0, 767.0),
            -987.5,
        ),
        (
            "entrée d’épingle (gr5_t3/gr5_t4)",
            vec3(-995.0, 24.5, 971.0),
            -991.5,
        ),
    ] {
        let ground = data
            .terrain
            .ground(start.xz(), start.y)
            .ok_or_else(|| format!("Sol absent près de {label} en Italie 1"))?;
        let mut car = Car::at_start_with_setup(
            start,
            std::f32::consts::FRAC_PI_2,
            ground,
            axles,
            setup,
            package.vehicle.powertrain(setup),
        );
        car.set_rolling_velocity(vec2(12.0, 0.0), axles);
        let mut hit = false;
        for _ in 0..90 {
            car.step(
                Controls::default(),
                &data.terrain,
                nearby,
                &geometry.collider,
                axles,
            );
            if car.scenery_hits > 0 {
                hit = true;
            }
            assert!(
                car.position.x < max_x,
                "Italie 1 {label} : la voiture a traversé le talus (x={:.2}, limite {max_x:.2})",
                car.position.x
            );
        }
        assert!(
            hit,
            "Italie 1 {label} : le talus hors HPC doit bloquer la voiture"
        );
    }
    Ok(())
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn italy_10_apex_grass_and_kenya_11_bridge_deck_regressions() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let package = vehicle::Package::load(&game, DEFAULT_CAR)?;

    // 1. Italie 10 : la bande d'herbe plate gr3_t4 en bord de corde doit être portée par Terrain.
    let ita10 = DriveData::load_installed(
        &game,
        false,
        Stage {
            rally: RallyCountry::Italy,
            number: 10,
        },
    )?;
    for (x, z, expected_y) in [
        (-1799.5, 733.0, 18.60),
        (-1821.5, 698.0, 18.34),
        (-1826.5, 684.0, 18.42),
    ] {
        let g = ita10
            .terrain
            .ground(vec2(x, z), expected_y)
            .ok_or_else(|| format!("Sol absent sur l’herbe de corde d’Italie 10 en ({x}, {z})"))?;
        assert_eq!(
            g.surface,
            terrain::GRASS_VERGE_A,
            "surface inattendue en ({x}, {z}) : {}",
            g.surface
        );
        assert!(
            (g.height - expected_y).abs() < 0.35,
            "hauteur inattendue en ({x}, {z}) : {:.2} vs {:.2}",
            g.height,
            expected_y
        );
    }

    // 2. Kenya 11 : le passage du premier pont ne doit déclencher aucun choc de tablier.
    let ken11_stage = Stage {
        rally: RallyCountry::Kenya,
        number: 11,
    };
    let ken11 = DriveData::load_installed(&game, false, ken11_stage)?;
    let setup = ken11_stage.default_206_setup();
    let (geometry, _) = package.model_for_tires(setup.tires)?;
    let mut axles = geometry.axles;
    axles.apply_suspension_setup(setup);
    let start_xz = vec2(-595.0, 456.4);
    let target_xz = vec2(-612.0, 463.2);
    let dir = (target_xz - start_xz).normalize();
    let heading = dir.x.atan2(dir.y);
    let ground = ken11
        .terrain
        .ground(start_xz, 4.8)
        .ok_or("Sol absent avant le premier pont de Kenya 11")?;
    let mut car = Car::at_start_with_setup(
        vec3(start_xz.x, ground.height, start_xz.y),
        heading,
        ground,
        axles,
        setup,
        package.vehicle.powertrain(setup),
    );
    car.set_rolling_velocity(dir * (70.0 / 3.6), axles);
    let nearby = ken11.obstacles.at(BillboardBasis::new(Vec3::Z));
    let mut max_vy = 0.0_f32;
    let mut total_hits = 0usize;
    for _ in 0..120 {
        car.step(
            Controls::default(),
            &ken11.terrain,
            nearby,
            &geometry.collider,
            axles,
        );
        total_hits += usize::from(car.scenery_hits);
        max_vy = max_vy.max(car.velocity.y.abs());
    }
    assert_eq!(
        total_hits, 0,
        "Kenya 11 premier pont : choc de tablier détecté ({total_hits} impacts)"
    );
    assert!(
        max_vy < 0.6,
        "Kenya 11 premier pont : rebond vertical brutal (max |vy| = {max_vy:.3} m/s)"
    );
    Ok(())
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn italy_10_guardrail_and_wall_sliding_regressions() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let package = vehicle::Package::load(&game, DEFAULT_CAR)?;
    let stage = Stage {
        rally: RallyCountry::Italy,
        number: 10,
    };
    let ita10 = DriveData::load_installed(&game, false, stage)?;
    let setup = stage.default_206_setup();
    let (geometry, _) = package.model_for_tires(setup.tires)?;
    let mut axles = geometry.axles;
    axles.apply_suspension_setup(setup);
    let nearby = ita10.obstacles.at(BillboardBasis::new(Vec3::Z));

    let init_car = |pos: Vec3,
                    vel: Vec3,
                    heading: f32,
                    pitch: f32,
                    roll: f32,
                    ang: Vec3|
     -> Result<Car> {
        let ground = ita10
            .terrain
            .ground(pos.xz(), pos.y)
            .ok_or_else(|| format!("Sol absent en {pos:?} sur Italie 10"))?;
        let mut car = Car::at_start_with_setup(
            pos,
            heading,
            ground,
            axles,
            setup,
            package.vehicle.powertrain(setup),
        );
        car.position = pos;
        car.heading = heading;
        car.pitch = pitch;
        car.roll = roll;
        car.velocity = vel;
        car.angular_speed = ang;
        let forward = car.forward();
        for (wheel, strut) in car.wheels.iter_mut().zip(axles.wheels) {
            wheel.spin_rate = vel.xz().dot(forward) / strut.free_radius;
        }
        car.powertrain
            .set_rolling(car.wheels.map(|wheel| wheel.spin_rate));
        car.update_wheel_poses(axles);
        Ok(car)
    };

    // 1. run 4 t=245.142 : multi-tick crawl / rollback against guardrail seam.
    {
        let mut car = init_car(
            vec3(-919.596, 35.454, 602.886),
            vec3(10.99, 1.99, 11.46),
            1.4903,
            -0.147,
            -0.009,
            vec3(-0.082, 1.230, -0.078),
        )?;
        let mut crawl_streak = 0usize;
        let mut blocked_streak = 0usize;
        let road_dir = vec2(10.99, 11.46).normalize();
        for tick in 0..25 {
            let (steer, throttle) = match tick {
                0 => (-1.0, 0.97),
                1 => (-1.0, 0.81),
                2 => (-1.0, 0.68),
                3 => (-0.98, 0.60),
                4 => (-0.86, 0.41),
                5 => (-0.74, 0.31),
                6 => (-0.59, 0.23),
                7 => (-0.43, 0.17),
                8 => (-0.28, 0.11),
                9 => (-0.13, 0.07),
                _ => (0.0, 0.0),
            };
            let prev_pos = car.position;
            let prev_speed = car.horizontal_speed();
            car.step(
                Controls {
                    steer,
                    accelerate: throttle,
                    ..Controls::default()
                },
                &ita10.terrain,
                nearby,
                &geometry.collider,
                axles,
            );
            let delta = car.position - prev_pos;
            let ds = delta.length();
            let expected_ds = prev_speed * STEP;
            assert!(
                !nearby.overlaps(&geometry.collider, car.pose()),
                "run 4 tick {tick} : overlap persistant"
            );
            assert!(
                delta.x > 0.0 && delta.xz().dot(road_dir) > 0.04,
                "run 4 tick {tick} : recul ou blocage sur la route d=({:+.4},{:+.4},{:+.4}) ds={ds:.4}/{expected_ds:.4}",
                delta.x,
                delta.y,
                delta.z
            );
            if prev_speed > 8.0 {
                assert!(
                    ds <= expected_ds * 1.40,
                    "run 4 tick {tick} : saut latéral excessif ds={ds:.4} vs expected={expected_ds:.4} (hits={})",
                    car.scenery_hits
                );
                if ds < expected_ds * 0.55 {
                    crawl_streak += 1;
                } else {
                    crawl_streak = 0;
                }
                assert!(
                    crawl_streak < 3,
                    "run 4 tick {tick} : rampement multi-ticks ds={ds:.4} vs expected={expected_ds:.4} (hits={})",
                    car.scenery_hits
                );
            }
            if car.scenery_blocked_pose {
                blocked_streak += 1;
                assert!(
                    blocked_streak < 3,
                    "run 4 tick {tick} : scenery_blocked_pose persistant"
                );
            } else {
                blocked_streak = 0;
            }
        }
    }

    // 2. run 2 t=75.900 (f9-002 guardrail) & run 1 t=44.250 (f9-001).
    for (label, pos, vel, heading, pitch, roll, ang, steer, throttle) in [
        (
            "run 2 f9-002",
            vec3(-1834.394, 19.583, 653.666),
            vec3(-5.85, -0.66, -16.69),
            3.5767,
            0.016,
            0.087,
            vec3(0.020, -0.543, -0.407),
            -1.0,
            0.0,
        ),
        (
            "run 1 f9-001",
            vec3(-1707.604, 22.885, 182.751),
            vec3(13.53, -0.35, -4.62),
            0.8070,
            -0.010,
            -0.122,
            vec3(0.173, -1.183, 0.276),
            0.0,
            0.0,
        ),
    ] {
        let mut car = init_car(pos, vel, heading, pitch, roll, ang)?;
        let mut crawl_streak = 0usize;
        let mut blocked_streak = 0usize;
        for tick in 0..15 {
            let prev_pos = car.position;
            let prev_speed = car.horizontal_speed();
            car.step(
                Controls {
                    steer,
                    accelerate: throttle,
                    ..Controls::default()
                },
                &ita10.terrain,
                nearby,
                &geometry.collider,
                axles,
            );
            let ds = (car.position - prev_pos).length();
            let expected_ds = prev_speed * STEP;
            assert!(
                !nearby.overlaps(&geometry.collider, car.pose()),
                "{label} tick {tick} : overlap persistant"
            );
            if prev_speed > 8.0 && ds < expected_ds * 0.55 {
                crawl_streak += 1;
            } else {
                crawl_streak = 0;
            }
            assert!(
                crawl_streak < 3,
                "{label} tick {tick} : rampement multi-ticks ds={ds:.4} vs expected={expected_ds:.4}"
            );
            if car.scenery_blocked_pose {
                blocked_streak += 1;
                assert!(
                    blocked_streak < 4,
                    "{label} tick {tick} : scenery_blocked_pose persistant"
                );
            } else {
                blocked_streak = 0;
            }
        }
    }

    // 3. Impreza run 1 t=99.142
    {
        let imp_pkg = vehicle::Package::load(&game, "impreza")?;
        let (imp_geom, _) = imp_pkg.model_for_tires(setup.tires)?;
        let mut imp_axles = imp_geom.axles;
        imp_axles.apply_suspension_setup(setup);
        let pos = vec3(-1173.666, 41.978, 446.540);
        let vel = vec3(25.24, 0.44, 15.02);
        let ground = ita10
            .terrain
            .ground(pos.xz(), pos.y)
            .ok_or("Sol absent pour impreza t=99.142")?;
        let mut car = Car::at_start_with_setup(
            pos,
            1.0679,
            ground,
            imp_axles,
            setup,
            imp_pkg.vehicle.powertrain(setup),
        );
        car.position = pos;
        car.heading = 1.0679;
        car.pitch = -0.017;
        car.roll = 0.021;
        car.velocity = vel;
        car.angular_speed = vec3(-0.023, 0.671, 0.050);
        let forward = car.forward();
        for (wheel, strut) in car.wheels.iter_mut().zip(imp_axles.wheels) {
            wheel.spin_rate = vel.xz().dot(forward) / strut.free_radius;
        }
        car.powertrain
            .set_rolling(car.wheels.map(|wheel| wheel.spin_rate));
        car.update_wheel_poses(imp_axles);
        let mut crawl_streak = 0usize;
        let mut blocked_streak = 0usize;
        for tick in 0..10 {
            let prev_pos = car.position;
            let prev_speed = car.horizontal_speed();
            car.step(
                Controls {
                    accelerate: 1.0,
                    ..Controls::default()
                },
                &ita10.terrain,
                nearby,
                &imp_geom.collider,
                imp_axles,
            );
            let ds = (car.position - prev_pos).length();
            let expected_ds = prev_speed * STEP;
            assert!(
                !nearby.overlaps(&imp_geom.collider, car.pose()),
                "impreza tick {tick} : overlap persistant"
            );
            if prev_speed > 8.0 && ds < expected_ds * 0.55 {
                crawl_streak += 1;
            } else {
                crawl_streak = 0;
            }
            assert!(
                crawl_streak < 3,
                "impreza tick {tick} : rampement multi-ticks ds={ds:.4} vs expected={expected_ds:.4}"
            );
            if car.scenery_blocked_pose {
                blocked_streak += 1;
                assert!(
                    blocked_streak < 4,
                    "impreza tick {tick} : scenery_blocked_pose persistant"
                );
            } else {
                blocked_streak = 0;
            }
        }
    }

    Ok(())
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn italy_1_guardrail_belly_and_stratos_low_impact_regressions() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let package = vehicle::Package::load(&game, DEFAULT_CAR)?;
    let stage = Stage::ITALY;
    let ita1 = DriveData::load_installed(&game, false, stage)?;
    let setup = stage.default_206_setup();
    let (geometry, _) = package.model_for_tires(setup.tires)?;
    let mut axles = geometry.axles;
    axles.apply_suspension_setup(setup);
    let nearby = ita1.obstacles.at(BillboardBasis::new(Vec3::Z));

    let init_car = |pos: Vec3,
                    vel: Vec3,
                    heading: f32,
                    pitch: f32,
                    roll: f32,
                    ang: Vec3|
     -> Result<Car> {
        let ground = ita1
            .terrain
            .ground(pos.xz(), pos.y)
            .ok_or_else(|| format!("Sol absent en {pos:?} sur Italie 1"))?;
        let mut car = Car::at_start_with_setup(
            pos,
            heading,
            ground,
            axles,
            setup,
            package.vehicle.powertrain(setup),
        );
        car.position = pos;
        car.heading = heading;
        car.pitch = pitch;
        car.roll = roll;
        car.velocity = vel;
        car.angular_speed = ang;
        let forward = car.forward();
        for (wheel, strut) in car.wheels.iter_mut().zip(axles.wheels) {
            wheel.spin_rate = vel.xz().dot(forward) / strut.free_radius;
        }
        car.powertrain
            .set_rolling(car.wheels.map(|wheel| wheel.spin_rate));
        car.update_wheel_poses(axles);
        Ok(car)
    };

    // 1. Replay Italy 1 Run 1 guardrail overpass (ticks 4570 & 4611) and Run 5 guardrail contact (tick 39398).
    for (label, pos, vel, heading, pitch, roll, ang, ticks) in [
        (
            "run 1 tick 4570",
            vec3(-848.365, 17.823, 1186.911),
            vec3(10.61, 1.69, 12.32),
            1.788,
            0.529,
            -2.028,
            vec3(-1.38, -1.64, 3.93),
            30usize,
        ),
        (
            "run 1 tick 4611",
            vec3(-844.846, 18.166, 1188.893),
            vec3(9.65, 1.21, 5.77),
            1.788,
            0.026,
            0.405,
            vec3(-2.19, 1.99, 9.04),
            20usize,
        ),
        (
            "run 5 tick 39398",
            vec3(-341.614, 24.179, 912.112),
            vec3(11.39, 0.56, -8.63),
            2.18,
            -0.017,
            -0.028,
            vec3(-0.07, -2.29, 0.69),
            40usize,
        ),
    ] {
        let mut car = init_car(pos, vel, heading, pitch, roll, ang)?;
        let travel_dir = vel.xz().normalize_or_zero();
        for tick in 0..ticks {
            let prev_pos = car.position;
            car.step(
                Controls::default(),
                &ita1.terrain,
                nearby,
                &geometry.collider,
                axles,
            );
            let delta = car.position - prev_pos;
            if tick < 5 {
                eprintln!(
                    "ITA1 {label} t={tick} p=({:.3},{:.3},{:.3}) v=({:.2},{:.2},{:.2}) d=({:+.3},{:+.3},{:+.3}) hits={} blk={} ov={}",
                    car.position.x, car.position.y, car.position.z,
                    car.velocity.x, car.velocity.y, car.velocity.z,
                    delta.x, delta.y, delta.z,
                    car.scenery_hits, u8::from(car.scenery_blocked_pose),
                    u8::from(nearby.overlaps(&geometry.collider, car.pose())),
                );
            }
            assert!(
                !nearby.overlaps(&geometry.collider, car.pose()),
                "Italie 1 {label} tick {tick} : overlap persistant"
            );
            assert!(
                delta.length() < 0.45,
                "Italie 1 {label} tick {tick} : téléportation détectée d={delta:?}"
            );
            if tick < 10 && travel_dir != Vec2::ZERO {
                assert!(
                    delta.xz().dot(travel_dir) >= -0.02,
                    "Italie 1 {label} tick {tick} : mini-rollback détecté d={delta:?}"
                );
            }
        }
    }

    // 2. Stratos low vertical impact below ShellDeformation::min.y must never panic on f32::clamp.
    let stratos_pkg = vehicle::Package::load(&game, "stratos")?;
    let (stratos_geom, _) = stratos_pkg.model()?;
    let wheel_centers = std::array::from_fn(|i| stratos_geom.axles.wheels[i].hub);
    let wheel_radii = std::array::from_fn(|i| stratos_geom.axles.wheels[i].free_radius);
    let (mut shell, _) = damage::ShellDeformation::from_body_positions_with_config(
        stratos_geom.body_positions(),
        wheel_centers,
        wheel_radii,
        stratos_geom.architecture,
        stratos_geom.damage.as_ref(),
    );
    let _out = shell.apply_impact(
        vec3(0.75, -0.52, 0.8),
        vec3(-1.0, 0.0, 0.0),
        8_000.0,
        stratos_geom.axles.chassis.mass_kg,
    );

    Ok(())
}

#[test]
#[ignore = "requiert les données de l’installation PC"]
fn spawn_settle_and_staged_start_work_on_installed_stages() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let package = vehicle::Package::load(&game, DEFAULT_CAR)?;
    for stage in [
        Stage::FINLAND,
        Stage::GREECE,
        Stage::FRANCE,
        Stage::SWEDEN,
        Stage::AUSTRALIA,
        Stage::KENYA,
        Stage::ITALY,
        Stage::UK,
    ] {
        let data = DriveData::load_installed(&game, true, stage)?;
        let setup = stage.default_206_setup();
        let (geometry, _) = package.model_for_tires(setup.tires)?;
        let mut axles = geometry.axles;
        axles.apply_suspension_setup(setup);
        let mut car = Car::at_start_with_setup(
            data.position,
            data.heading,
            data.ground,
            axles,
            setup,
            package.vehicle.powertrain(setup),
        );
        let nearby = data.obstacles.at(billboard_basis(
            camera_target(&car),
            chase_camera(&car, &data.terrain),
        ));
        car.settle_at_spawn(&data.terrain, nearby, &geometry.collider, axles);
        let anchor = physics::StagingAnchor {
            position_xz: car.position.xz(),
            heading: car.heading,
        };
        let settled_y = car.position.y;
        assert!(
            !nearby.overlaps(&geometry.collider, car.pose()),
            "{} : chevauchement d'obstacle après settle_at_spawn",
            stage.name()
        );
        assert_eq!(car.velocity, Vec3::ZERO, "{}", stage.name());
        assert_eq!(car.angular_speed, Vec3::ZERO, "{}", stage.name());
        assert_eq!(car.impacts.ground.energy_j, 0.0, "{}", stage.name());
        assert!(
            car.suspension_contacts.iter().all(|c| c.tire_load > 500.0),
            "{} : charges pneus au spawn = {:?}",
            stage.name(),
            car.suspension_contacts.map(|c| c.tire_load)
        );

        for _ in 0..120 {
            assert!(car.step_staged(
                anchor,
                Controls::default(),
                &data.terrain,
                nearby,
                &geometry.collider,
                axles
            ));
        }
        assert!(
            car.position.xz().distance(anchor.position_xz) < 1e-6,
            "{} : dérive XZ pendant step_staged",
            stage.name()
        );
        assert!(
            (car.heading - anchor.heading).abs() < 1e-6,
            "{} : dérive lacet pendant step_staged",
            stage.name()
        );
        assert!(
            (car.position.y - settled_y).abs() < 0.01,
            "{} : saut vertical pendant step_staged ({} vs {})",
            stage.name(),
            car.position.y,
            settled_y
        );

        for _ in 0..30 {
            assert!(car.step(
                Controls::default(),
                &data.terrain,
                nearby,
                &geometry.collider,
                axles
            ));
            assert_eq!(
                car.impacts.ground.energy_j, 0.0,
                "{} : choc sol inattendu au GO",
                stage.name()
            );
        }
    }
    Ok(())
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn uk10_bridge_crossing_at_120_kmh_does_not_eject_car() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let stage = Stage::new(RallyCountry::Uk, 10);
    let data = DriveData::load_installed(&game, false, stage)?;

    // Sanity check: bridge parapets (`brg_lw1b`) around y = -5.91..-5.41 must remain solid.
    let parapet_present = data.obstacles.acoustic_faces().any(|(tri, _)| {
        let min_x = tri[0].x.min(tri[1].x).min(tri[2].x);
        let max_x = tri[0].x.max(tri[1].x).max(tri[2].x);
        let min_z = tri[0].z.min(tri[1].z).min(tri[2].z);
        let max_z = tri[0].z.max(tri[1].z).max(tri[2].z);
        let max_y = tri[0].y.max(tri[1].y).max(tri[2].y);
        max_x >= -1690.0
            && min_x <= -1681.0
            && max_z >= 721.0
            && min_z <= 732.0
            && max_y >= -5.50
            && max_y <= -5.30
    });
    assert!(
        parapet_present,
        "parapet brg_lw1b du pont UK 10 absent des obstacles"
    );

    let package = vehicle::Package::load(&game, DEFAULT_CAR)?;
    let setup = stage.default_206_setup();
    let (geometry, _) = package.model_for_tires(setup.tires)?;
    let mut axles = geometry.axles;
    axles.apply_suspension_setup(setup);

    let start_pos = vec3(-1685.36, -5.32, 734.94);
    let ground = data
        .terrain
        .ground(start_pos.xz(), start_pos.y)
        .ok_or("Sol absent avant le pont UK 10")?;
    let mut car = Car::at_start_with_setup(
        start_pos,
        3.907,
        ground,
        axles,
        setup,
        package.vehicle.powertrain(setup),
    );
    let initial_nearby = data.obstacles.at(billboard_basis(
        camera_target(&car),
        chase_camera(&car, &data.terrain),
    ));
    car.settle_at_spawn(&data.terrain, initial_nearby, &geometry.collider, axles);
    car.set_rolling_velocity(vec2(-23.6, -23.3), axles);

    let mut total_scenery_hits = 0u32;
    let mut bridge_max_abs_vy = 0.0f32;
    let mut overall_max_abs_vy = 0.0f32;
    let mut max_abs_roll_deg = 0.0f32;
    let mut max_abs_pitch_deg = 0.0f32;
    for tick in 0..144 {
        let nearby = data.obstacles.at(billboard_basis(
            camera_target(&car),
            chase_camera(&car, &data.terrain),
        ));
        let on_terrain = car.step(
            Controls::default(),
            &data.terrain,
            nearby,
            &geometry.collider,
            axles,
        );
        assert!(on_terrain, "voiture hors terrain au tick {tick}");
        total_scenery_hits += u32::from(car.scenery_hits);
        overall_max_abs_vy = overall_max_abs_vy.max(car.velocity.y.abs());
        if car.position.z >= 716.0 {
            bridge_max_abs_vy = bridge_max_abs_vy.max(car.velocity.y.abs());
        }
        let (yaw, pitch, roll) = car.pose().rotation.to_euler(glam::EulerRot::YXZ);
        let _ = yaw;
        max_abs_pitch_deg = max_abs_pitch_deg.max(pitch.to_degrees().abs());
        max_abs_roll_deg = max_abs_roll_deg.max(roll.to_degrees().abs());
    }
    let speed_kmh = car.velocity.xz().length() * 3.6;
    println!(
        "UK10 bridge: end_pos={:?} speed={speed_kmh:.1} km/h hits={total_scenery_hits} bridge_max_|vy|={bridge_max_abs_vy:.2} m/s overall_max_|vy|={overall_max_abs_vy:.2} m/s max_|pitch|={max_abs_pitch_deg:.1} deg max_|roll|={max_abs_roll_deg:.1} deg",
        car.position
    );
    assert_eq!(
        total_scenery_hits, 0,
        "contacts décor inattendus sur le pont UK 10 : {total_scenery_hits}"
    );
    assert!(
        bridge_max_abs_vy < 2.0,
        "vitesse verticale excessive sur le tablier du pont UK 10 : {bridge_max_abs_vy:.2} m/s"
    );
    assert!(
        max_abs_roll_deg < 15.0,
        "roulis excessif sur le pont UK 10 : {max_abs_roll_deg:.1} deg"
    );
    assert!(
        max_abs_pitch_deg < 15.0,
        "tangage excessif sur le pont UK 10 : {max_abs_pitch_deg:.1} deg"
    );
    assert!(
        car.position.z < 715.0,
        "la voiture n'a pas franchi le pont UK 10 (z={:.2})",
        car.position.z
    );
    assert!(
        speed_kmh > 90.0,
        "perte de vitesse excessive sur le pont UK 10 ({speed_kmh:.1} km/h)"
    );
    Ok(())
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn finland_5_run_6_v_trunk_lateral_impact_does_not_freeze_or_catapult() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let stage = Stage::new(RallyCountry::Finland, 5);
    let data = DriveData::load_installed(&game, false, stage)?;
    let package = vehicle::Package::load(&game, "205")?;
    let setup = stage.default_206_setup();
    let (geometry, _) = package.model_for_tires(setup.tires)?;
    let mut axles = geometry.axles;
    axles.apply_suspension_setup(setup);

    let pos = vec3(-1265.020, 25.586, 958.889);
    let vel = vec3(-6.28, 0.24, 20.12);
    let ground = data
        .terrain
        .ground(pos.xz(), pos.y)
        .ok_or("Sol absent à la position exacte du run 6 Finlande 5")?;
    let mut car = Car::at_start_with_setup(
        pos,
        0.040,
        ground,
        axles,
        setup,
        package.vehicle.powertrain(setup),
    );
    car.position = pos;
    car.heading = 0.040;
    car.pitch = 5.3_f32.to_radians();
    car.roll = (-11.3_f32).to_radians();
    car.velocity = vel;
    car.angular_speed = vec3(0.24, 0.05, -0.33);
    let forward = car.forward();
    for (wheel, strut) in car.wheels.iter_mut().zip(axles.wheels) {
        wheel.spin_rate = vel.xz().dot(forward) / strut.free_radius;
    }
    car.powertrain
        .set_rolling(car.wheels.map(|wheel| wheel.spin_rate));
    car.update_wheel_poses(axles);

    let mut frozen_streak = 0usize;
    let mut max_frozen_streak = 0usize;
    let mut max_delta = 0.0_f32;
    let mut min_vy_stopped = 0.0_f32;
    let mut total_hits = 0u32;

    for tick in 0..240 {
        let prev_pos = car.position;
        let nearby = data.obstacles.at(billboard_basis(
            camera_target(&car),
            chase_camera(&car, &data.terrain),
        ));
        assert!(
            car.step(
                Controls::default(),
                &data.terrain,
                nearby,
                &geometry.collider,
                axles,
            ),
            "Finlande 5 run 6 tick {tick} : voiture hors terrain"
        );
        let delta = car.position - prev_pos;
        let ds = delta.length();
        max_delta = max_delta.max(ds);
        total_hits += u32::from(car.scenery_hits);
        if tick < 50 && (tick % 5 == 0 || tick >= 35 || car.scenery_hits > 0) {
            eprintln!(
                "F5 t={tick:03} p=({:.3},{:.3},{:.3}) v=({:.2},{:.2},{:.2}) hdg={:.3} pit={:.2} rol={:.2} ang=({:.2},{:.2},{:.2}) hits={} blk={} ds={ds:.4}",
                car.position.x, car.position.y, car.position.z,
                car.velocity.x, car.velocity.y, car.velocity.z,
                car.heading, car.pitch.to_degrees(), car.roll.to_degrees(),
                car.angular_speed.x, car.angular_speed.y, car.angular_speed.z,
                car.scenery_hits, u8::from(car.scenery_blocked_pose),
            );
        }
        assert!(
            !nearby.overlaps(&geometry.collider, car.pose()),
            "Finlande 5 run 6 tick {tick} : overlap persistant en {:?}",
            car.position
        );
        assert!(
            ds < 0.35,
            "Finlande 5 run 6 tick {tick} : téléportation détectée d={delta:?} (ds={ds:.4})"
        );
        if ds < 0.005 && car.velocity.length() > 2.0 {
            frozen_streak += 1;
            max_frozen_streak = max_frozen_streak.max(frozen_streak);
        } else {
            frozen_streak = 0;
        }
        assert!(
            frozen_streak <= 2,
            "Finlande 5 run 6 tick {tick} : gel détecté ({frozen_streak} ticks), pos={:?}, v={:?}, hits={}",
            car.position,
            car.velocity,
            car.scenery_hits
        );
        if car.horizontal_speed() < 1.5 {
            min_vy_stopped = min_vy_stopped.min(car.velocity.y);
            assert!(
                car.velocity.y > -2.5,
                "Finlande 5 run 6 tick {tick} : accumulation gravitaire fantôme vy={:.2} m/s",
                car.velocity.y
            );
        }
    }

    let settled_pos = car.position;
    let mut rev = car;
    for tick in 0..120 {
        let nearby = data.obstacles.at(billboard_basis(
            camera_target(&rev),
            chase_camera(&rev, &data.terrain),
        ));
        assert!(
            rev.step(
                Controls {
                    brake: 1.0,
                    ..Controls::default()
                },
                &data.terrain,
                nearby,
                &geometry.collider,
                axles,
            ),
            "Finlande 5 run 6 reprise arrière tick {tick} : hors terrain"
        );
        assert!(!nearby.overlaps(&geometry.collider, rev.pose()));
    }
    let mut fwd = car;
    for tick in 0..120 {
        let nearby = data.obstacles.at(billboard_basis(
            camera_target(&fwd),
            chase_camera(&fwd, &data.terrain),
        ));
        assert!(
            fwd.step(
                Controls {
                    accelerate: 1.0,
                    ..Controls::default()
                },
                &data.terrain,
                nearby,
                &geometry.collider,
                axles,
            ),
            "Finlande 5 run 6 reprise avant tick {tick} : hors terrain"
        );
        assert!(!nearby.overlaps(&geometry.collider, fwd.pose()));
    }

    let rev_escape = rev.position.xz().distance(settled_pos.xz());
    let fwd_escape = fwd.position.xz().distance(settled_pos.xz());
    println!(
        "Finlande 5 run 6 (205 T16) : hits={total_hits}, max_ds={max_delta:.4} m, max_frozen={max_frozen_streak}, min_vy_stop={min_vy_stopped:.2} m/s, escape_rev={rev_escape:.2} m, escape_fwd={fwd_escape:.2} m, settled={settled_pos:?}"
    );
    assert!(
        rev_escape.max(fwd_escape) > 1.5,
        "la 205 doit rester pilotable après le choc en V (rev={rev_escape:.2} m, fwd={fwd_escape:.2} m)"
    );
    Ok(())
}
