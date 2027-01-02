use super::chassis::{AIR_DENSITY_KG_M3, midpoint_tire_reaction};
use super::steering::{
    STEERING_ASSIST_FULL_TORQUE_NM, STEERING_ASSIST_LIMIT, steering_alignment_bias,
};
use super::*;
use crate::CollisionMesh;
use crate::drive::{
    Adjustment, CarSetup,
    obstacles::{BillboardBasis, CarCollider, Obstacles},
    suspension::{Axles, GRAVITY, STEERING_LOCK},
    tarmac_hard,
    terrain::Terrain,
};

#[test]
fn returning_tire_uses_the_deflection_that_generated_its_normal_reaction() {
    let start = 0.00001;
    let speed = -1.25;
    let acceleration = -35.0;
    let inverse_mass = 1.0 / 38.0;
    let alignment = 0.999;
    let rate = tarmac_hard::vertical_rate(tarmac_hard::IDEAL_PRESSURE);
    let (load, compression) =
        midpoint_tire_reaction(start, speed, acceleration, inverse_mass, alignment, rate);
    let midpoint_speed = speed + (acceleration + inverse_mass * load) * STEP * 0.5;
    assert!((load - (rate * compression - tarmac_hard::DAMPING * midpoint_speed)).abs() < 1e-3);
    assert!(compression > 0.004);
    let build = |deflection| {
        Footprint::distributed(
            Profile::for_tires(Tires::Snow),
            0.33,
            deflection,
            0.005,
            load,
        )
        .unwrap()
        .0
    };
    let synchronous = build(compression);
    let old_timing = build(start);
    assert!(synchronous.area_m2 > 100.0 * old_timing.area_m2);
    assert!(synchronous.pressure_pa < old_timing.pressure_pa / 100.0);
}

fn setup(slope: f64) -> (Terrain, Car, Axles) {
    setup_on_surface(slope, 13)
}

fn setup_on_surface(slope: f64, surface: u16) -> (Terrain, Car, Axles) {
    let terrain = Terrain::new(CollisionMesh {
        vertices: vec![
            [-2000.0, slope, -2000.0],
            [2000.0, slope, -2000.0],
            [-2000.0, -slope, 2000.0],
            [2000.0, -slope, 2000.0],
        ],
        surfaces: [(surface, vec![[0, 1, 2], [1, 3, 2]])].into(),
    });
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
    (
        terrain,
        Car::at_start(Vec3::ZERO, 0.0, ground, axles),
        axles,
    )
}

fn suspension_test_spawn(
    terrain: &Terrain,
    mut axles: Axles,
    detent: Option<i32>,
) -> (Car, Axles) {
    if let Some(detent) = detent {
        let mut settings = CarSetup::default();
        settings.set_position(Adjustment::Suspension, detent);
        axles.tune_suspension(settings);
    }
    let ground = terrain.ground(Vec2::ZERO, 0.0).unwrap();
    (Car::at_start(Vec3::ZERO, 0.0, ground, axles), axles)
}

fn run(car: &mut Car, controls: Controls, terrain: &Terrain, axles: Axles, steps: usize) {
    let obstacles = Obstacles::default();
    let nearby = obstacles.at(BillboardBasis::new(Vec3::Z));
    let collider = CarCollider::single(Vec::new());
    for _ in 0..steps {
        assert!(car.step(controls, terrain, nearby, &collider, axles));
    }
}

fn with_original_gearing(car: Car) -> Car {
    // Keep the suspension and wall tests at their original 100% final drive.
    car.with_setup(CarSetup::PHYSICS_REFERENCE)
}

fn slip_angle(car: &Car) -> f32 {
    let forward = car.forward();
    forward
        .perp_dot(car.horizontal_velocity())
        .atan2(forward.dot(car.horizontal_velocity()))
        .abs()
}

#[test]
fn suspension_detents_settle_at_the_requested_ride_height() {
    let (terrain, _, base_axles) = setup(0.0);
    let ground = terrain.ground(Vec2::ZERO, 0.0).unwrap();
    for (stock, heights) in [
        (CarSetup::default(), [25, 20, 15, 10, 5, 0, -5, -10, -15, -20, -25]),
        (CarSetup::sweden(), [50, 45, 40, 35, 30, 25, 20, 15, 10, 5, 0]),
        (CarSetup::france(), [-24, -28, -32, -36, -40, -44, -45, -46, -47, -48, -49]),
    ] {
        let mut settings = stock;
        let mut center_axles = base_axles;
        center_axles.tune_suspension(settings);
        let center_bars = center_axles.anti_roll([0.0; 4]);
        let mut previous_wheel_rates = [0.0; 4];
        for detent in 0..=Adjustment::Suspension.last_position() {
            settings.set_position_from(Adjustment::Suspension, detent, stock);
            let mut axles = base_axles;
            axles.tune_suspension(settings);
            let mut car = Car::at_start(Vec3::ZERO, 0.0, ground, axles).with_setup(settings);
            let spawn_ride_height = base_axles.static_ride_height_for(CarSetup::default().tires);
            let target = spawn_ride_height + heights[detent as usize] as f32 * 0.001;
            assert!((car.position.y - target).abs() < 1e-6);
            for (i, (wheel, strut)) in car.wheels.into_iter().zip(axles.wheels).enumerate() {
                let hub_offset = strut.pose(wheel.travel, 0.0).offset.y;
                assert!((car.position.y + hub_offset - spawn_ride_height).abs() < 1e-6);
                let force = strut.suspension_force(wheel, 0.0);
                let sprung_load = (strut.static_load - strut.setup.unsprung_mass * GRAVITY)
                    * strut.hub_vertical_ratio(wheel.travel);
                assert!((force.total - sprung_load).abs() < 0.01);
                assert_eq!(force.bump_stop, 0.0);
                assert_eq!(force.top_out, 0.0);
                let compressed = Wheel {
                    travel: wheel.travel + 0.005,
                    ..wheel
                };
                let wheel_rate =
                    (strut.suspension_force(compressed, 0.0).spring - force.spring) / 0.005;
                assert!(wheel_rate > previous_wheel_rates[i]);
                previous_wheel_rates[i] = wheel_rate;
            }
            for (bar, center) in axles
                .anti_roll(car.wheels.map(|wheel| wheel.travel))
                .into_iter()
                .zip(&center_bars)
            {
                assert_eq!(bar.stiffness, center.stiffness);
                assert!(bar.twist.abs() < 1e-5);
            }
            run(
                &mut car,
                Controls {
                    handbrake: true,
                    ..Controls::default()
                },
                &terrain,
                axles,
                360,
            );
            assert!(
                (car.position.y - target).abs() < 0.004,
                "detent {detent}: {}",
                car.position.y - target
            );
        }
    }
}

#[test]
fn tarmac_206_controls_roll_pitch_and_repeated_bumps() {
    use super::super::{suspension::Strut, terrain::ASPHALT};

    let (flat, _, base_axles) = setup_on_surface(0.0, ASPHALT);
    let road = CarSetup::france();
    let mut asphalt_axles = base_axles;
    asphalt_axles.tune_suspension(road);
    assert_eq!(asphalt_axles.center_of_mass, base_axles.center_of_mass);
    for (i, (asphalt, gravel)) in asphalt_axles
        .wheels
        .iter()
        .zip(base_axles.wheels)
        .enumerate()
    {
        let range = |strut: Strut| {
            strut.pose(strut.setup.bump, 0.0).offset.y
                - strut.pose(-strut.setup.droop, 0.0).offset.y
        };
        assert!(range(gravel) > range(*asphalt) + 0.09);
        for rack in [-STEERING_LOCK, 0.0, STEERING_LOCK] {
            let a = asphalt.linkage(0.0, rack);
            let b = gravel.linkage(0.0, rack);
            assert_eq!(a.arm_pivots, b.arm_pivots);
            assert_eq!(a.ball, b.ball);
            assert_eq!(a.upper, b.upper);
            assert_eq!(a.link_inner, b.link_inner);
            assert_eq!(a.link_outer, b.link_outer);
        }
        let a = asphalt.alignment(Wheel::default(), 0.0);
        let b = gravel.alignment(Wheel::default(), 0.0);
        let (camber, toe) = if i < 2 { (0.5, 0.15) } else { (1.15, 0.0) };
        assert!((a.camber_deg - b.camber_deg - camber).abs() < 0.001);
        assert!((a.toe_in_deg - b.toe_in_deg - toe).abs() < 0.001);
    }
    let previous: CarSetup =
        serde_json::from_str(r#"{"tires":"dry_tarmac","gearing":-12.5,"suspension":10}"#)
            .unwrap();
    let braking = Controls {
        brake: 0.65,
        ..Controls::default()
    };
    let steering = Controls {
        steer: 0.22,
        ..Controls::default()
    };
    let rows = [
        (-10.0, 0.0),
        (4.0, 0.0),
        (4.65, 0.035),
        (5.3, 0.0),
        (6.1, 0.0),
        (6.75, 0.035),
        (7.4, 0.0),
        (60.0, 0.0),
    ];
    let bumps = Terrain::new(CollisionMesh {
        vertices: rows
            .into_iter()
            .flat_map(|(z, height)| [[-5.0, height, z], [5.0, height, z]])
            .collect(),
        surfaces: [(
            ASPHALT,
            (0..rows.len() - 1)
                .flat_map(|row| {
                    let a = row * 2;
                    [[a, a + 1, a + 2], [a + 2, a + 1, a + 3]]
                })
                .collect(),
        )]
        .into(),
    });
    let prepare = |settings, terrain: &Terrain| {
        let mut axles = base_axles;
        axles.tune_suspension(settings);
        let ground = terrain.ground(Vec2::ZERO, 0.0).unwrap();
        let mut car = Car::at_start(Vec3::ZERO, 0.0, ground, axles).with_setup(settings);
        car.set_rolling_velocity(Vec2::Y * 20.0, axles);
        (car, axles)
    };
    let maneuver = |settings, input| {
        let (mut car, axles) = prepare(settings, &flat);
        let mut pitch_peak = 0.0_f32;
        let mut roll_peak = 0.0_f32;
        for _ in 0..60 {
            run(&mut car, input, &flat, axles, 1);
            pitch_peak = pitch_peak.max(car.pitch.abs());
            roll_peak = roll_peak.max(car.roll.abs());
        }
        (car, pitch_peak, roll_peak)
    };
    let (_, old_pitch, _) = maneuver(previous, braking);
    let (braked, pitch, _) = maneuver(road, braking);
    let (_, _, old_roll) = maneuver(previous, steering);
    let (cornered, _, roll) = maneuver(road, steering);
    println!(
        "Peak braking pitch {:.2}Â° â†’ {:.2}Â°, peak cornering roll {:.2}Â° â†’ {:.2}Â°",
        old_pitch.to_degrees(),
        pitch.to_degrees(),
        old_roll.to_degrees(),
        roll.to_degrees(),
    );
    assert!(braked.velocity.length() < 17.5 && pitch < old_pitch * 0.85);
    assert!(cornered.velocity.x > 0.5 && roll < old_roll * 0.85);

    for detent in [0, 5, 10] {
        let mut settings = road;
        settings.set_position_from(Adjustment::Suspension, detent, road);
        let (mut car, axles) = prepare(settings, &bumps);
        for strut in axles.wheels {
            let wheel = |travel| strut.pose(travel, 0.0).offset.y;
            let range = wheel(strut.setup.bump) - wheel(-strut.setup.droop);
            let available_bump = wheel(strut.setup.bump) - wheel(strut.static_travel);
            let available_droop = wheel(strut.static_travel) - wheel(-strut.setup.droop);
            assert!((0.14..0.18).contains(&range));
            assert!(available_bump > 0.05 && available_droop > 0.05);
        }
        let mut unloaded = [0; 4];
        for _ in 0..120 {
            run(&mut car, Controls::default(), &bumps, axles, 1);
            assert_eq!(car.underbody_loads, [0.0; 3], "detent {detent}");
            for (lost, contact) in unloaded.iter_mut().zip(car.suspension_contacts) {
                *lost += usize::from(contact.tire_load < 50.0);
                assert!(contact.hard_limit_force.abs() < 1.0, "detent {detent}");
            }
        }
        println!("Detent {detent}: unloaded ticks {unloaded:?}");
        assert!(unloaded.into_iter().all(|ticks| ticks < 15));
        assert!(car.velocity.y.abs() < 0.1 && car.position.z > 17.0);
    }

    let (mut landing, axles) = prepare(road, &flat);
    landing.position.y += 0.08;
    let mut peak_hydraulic_force = 0.0_f32;
    for _ in 0..180 {
        run(&mut landing, Controls::default(), &flat, axles, 1);
        assert_eq!(landing.underbody_loads, [0.0; 3]);
        for contact in landing.suspension_contacts {
            peak_hydraulic_force = peak_hydraulic_force.max(contact.bump_stop_force);
            assert!(contact.hard_limit_force.abs() < 1.0);
        }
    }
    assert!(peak_hydraulic_force > 100.0);
    assert!(landing.velocity.y.abs() < 0.02);
}

#[test]
fn tarmac_stratos_controls_roll_pitch_bumps_and_balance() {
    use super::super::{terrain::ASPHALT, vehicle::Vehicle};

    let vehicle: Vehicle =
        serde_json::from_str(include_str!("../../../cars/stratos/car.json")).unwrap();
    let centers = vehicle.wheel_centers_m.unwrap().map(Vec3::from_array);
    let mut base_axles = Axles::from_config(
        centers,
        [0.275, 0.275, 0.285, 0.285],
        vehicle.chassis,
        include_str!("../../../cars/stratos/suspension.json"),
    )
    .unwrap();
    base_axles.tarmac = vehicle.tarmac_suspension;
    base_axles.wheel_widths = [0.240, 0.240, 0.325, 0.325];
    base_axles.underbody = vehicle.underbody(&base_axles);

    let (flat, _, _) = setup_on_surface(0.0, ASPHALT);
    let road = CarSetup::stratos_france();
    let previous: CarSetup =
        serde_json::from_str(r#"{"tires":"dry_tarmac","suspension":10,"steering":-1}"#)
            .unwrap();

    let rows = [
        (-10.0, 0.0),
        (4.0, 0.0),
        (4.65, 0.035),
        (5.3, 0.0),
        (6.1, 0.0),
        (6.75, 0.035),
        (7.4, 0.0),
        (60.0, 0.0),
    ];
    let bumps = Terrain::new(CollisionMesh {
        vertices: rows
            .into_iter()
            .flat_map(|(z, height)| [[-5.0, height, z], [5.0, height, z]])
            .collect(),
        surfaces: [(
            ASPHALT,
            (0..rows.len() - 1)
                .flat_map(|row| {
                    let a = row * 2;
                    [[a, a + 1, a + 2], [a + 2, a + 1, a + 3]]
                })
                .collect(),
        )]
        .into(),
    });

    let prepare = |settings: CarSetup, terrain: &Terrain, speed: f32| {
        let mut axles = base_axles;
        axles.apply_suspension_setup(settings);
        let ground = terrain.ground(Vec2::ZERO, 0.0).unwrap();
        let mut car = Car::at_start_with_setup(
            Vec3::ZERO,
            0.0,
            ground,
            axles,
            settings,
            vehicle.powertrain(settings),
        );
        car.set_rolling_velocity(Vec2::Y * speed, axles);
        (car, axles)
    };

    let braking = Controls {
        brake: 0.70,
        ..Controls::default()
    };
    let steering = Controls {
        steer: 0.14,
        ..Controls::default()
    };
    let maneuver = |settings: CarSetup, input: Controls, speed: f32, ticks: usize| {
        let (mut car, axles) = prepare(settings, &flat, speed);
        let mut pitch_peak = 0.0_f32;
        let mut roll_peak = 0.0_f32;
        let mut slip_peak = 0.0_f32;
        let mut max_front_ns = 0.0_f32;
        let mut max_rear_ns = 0.0_f32;
        for _ in 0..ticks {
            run(&mut car, input, &flat, axles, 1);
            pitch_peak = pitch_peak.max(car.pitch.abs());
            roll_peak = roll_peak.max(car.roll.abs());
            let fwd = car.forward();
            let right = vec2(fwd.y, -fwd.x);
            let slip_deg = car
                .horizontal_velocity()
                .dot(right)
                .atan2(car.horizontal_velocity().dot(fwd).max(1.0))
                .to_degrees()
                .abs();
            slip_peak = slip_peak.max(slip_deg);
            max_front_ns = max_front_ns.max(
                car.suspension_contacts[0]
                    .tire
                    .normalized_slip
                    .max(car.suspension_contacts[1].tire.normalized_slip),
            );
            max_rear_ns = max_rear_ns.max(
                car.suspension_contacts[2]
                    .tire
                    .normalized_slip
                    .max(car.suspension_contacts[3].tire.normalized_slip),
            );
        }
        (car, pitch_peak, roll_peak, slip_peak, max_front_ns, max_rear_ns)
    };

    let (_, old_pitch, _, _, _, _) = maneuver(previous, braking, 25.0, 60);
    let (braked, pitch, _, _, _, _) = maneuver(road, braking, 25.0, 60);
    let (_, _, old_roll, old_slip, _, _) = maneuver(previous, steering, 24.0, 120);
    let (cornered, _, roll, slip, f_ns, r_ns) = maneuver(road, steering, 24.0, 120);
    println!(
        "Stratos tarmac: braking pitch {:.2}Â° -> {:.2}Â°, roll {:.2}Â° -> {:.2}Â°, slip {:.2}Â° -> {:.2}Â°, norm_slip F={:.2} R={:.2}",
        old_pitch.to_degrees(),
        pitch.to_degrees(),
        old_roll.to_degrees(),
        roll.to_degrees(),
        old_slip,
        slip,
        f_ns,
        r_ns,
    );
    assert!(
        braked.velocity.length() < 23.0 && pitch < old_pitch * 0.92,
        "braked speed {:.2} m/s, pitch {:.2}Â° -> {:.2}Â°",
        braked.velocity.length(),
        old_pitch.to_degrees(),
        pitch.to_degrees(),
    );
    assert!(cornered.velocity.x > 0.5 && roll < old_roll * 0.92);
    assert!(slip < 12.0, "excessive body slip in steady corner: {slip:.2}Â°");

    // Throttle-on corner exit balance check.
    let (exit_car, _, _, exit_slip, exit_f_ns, exit_r_ns) = maneuver(
        road,
        Controls {
            accelerate: 0.85,
            steer: 0.25,
            ..Controls::default()
        },
        18.0,
        120,
    );
    println!(
        "Stratos tarmac exit: speed {:.1} m/s, slip {:.2}Â°, norm_slip F={:.2} R={:.2}",
        exit_car.velocity.length(),
        exit_slip,
        exit_f_ns,
        exit_r_ns,
    );
    assert!(exit_car.velocity.length() > 20.0);
    assert!(exit_slip < 15.0, "unstable throttle-on exit slip: {exit_slip:.2}Â°");

    // Left-right transition + lift-off recovery check (both slow user steering -1 and center 4).
    let slow_road = serde_json::from_str::<CarSetup>(
        r#"{"tires":"dry_tarmac","suspension":10,"steering":-1}"#,
    )
    .unwrap()
    .fit_range(road);
    for (label, settings) in [("center_steer", road), ("slow_steer_-1", slow_road)] {
        let (mut car, axles) = prepare(settings, &flat, 22.0);
        let mut max_roll = 0.0_f32;
        let mut max_slip = 0.0_f32;
        for tick in 0..240 {
            let steer = if tick < 45 {
                0.18
            } else if tick < 95 {
                -0.18
            } else {
                0.0
            };
            let input = Controls {
                accelerate: if tick < 45 { 0.4 } else { 0.0 },
                steer,
                ..Controls::default()
            };
            run(&mut car, input, &flat, axles, 1);
            max_roll = max_roll.max(car.roll.abs().to_degrees());
            let fwd = car.forward();
            let right = vec2(fwd.y, -fwd.x);
            let slip_deg = car
                .horizontal_velocity()
                .dot(right)
                .atan2(car.horizontal_velocity().dot(fwd).max(1.0))
                .to_degrees()
                .abs();
            max_slip = max_slip.max(slip_deg);
        }
        let final_yaw = car.angular_speed.y.abs();
        println!(
            "Stratos slalom ({label}): max_roll={max_roll:.2}Â°, max_slip={max_slip:.2}Â°, settled_yaw={final_yaw:.3} rad/s"
        );
        assert!(max_roll < 3.8, "{label}: excessive roll {max_roll:.2}Â°");
        assert!(max_slip < 12.0, "{label}: excessive slalom slip {max_slip:.2}Â°");
        assert!(final_yaw < 0.25, "{label}: did not settle, yaw {final_yaw:.3}");
    }

    for detent in [0, 5, 10] {
        let mut settings = road;
        settings.set_position_from(Adjustment::Suspension, detent, road);
        let (mut car, axles) = prepare(settings, &bumps, 20.0);
        for strut in axles.wheels {
            let wheel = |travel| strut.pose(travel, 0.0).offset.y;
            let range = wheel(strut.setup.bump) - wheel(-strut.setup.droop);
            let available_bump = wheel(strut.setup.bump) - wheel(strut.static_travel);
            let available_droop = wheel(strut.static_travel) - wheel(-strut.setup.droop);
            assert!((0.14..0.21).contains(&range), "range {range}");
            assert!(
                available_bump > 0.05 && available_droop > 0.05,
                "detent {detent}: bump {available_bump}, droop {available_droop}"
            );
        }
        let mut unloaded = [0; 4];
        for _ in 0..120 {
            run(&mut car, Controls::default(), &bumps, axles, 1);
            assert_eq!(car.underbody_loads, [0.0; 3], "detent {detent}");
            for (lost, contact) in unloaded.iter_mut().zip(car.suspension_contacts) {
                *lost += usize::from(contact.tire_load < 50.0);
                assert!(contact.hard_limit_force.abs() < 1.0, "detent {detent}");
            }
        }
        println!("Stratos detent {detent}: unloaded ticks {unloaded:?}");
        assert!(unloaded.into_iter().all(|ticks| ticks < 15));
        assert!(car.velocity.y.abs() < 0.1 && car.position.z > 17.0);
    }
}

#[test]
fn tarmac_205_controls_bumps_braking_and_liftoff() {
    use super::super::{
        Stage,
        terrain::{ASPHALT, GRAVEL_ROAD_A},
        vehicle::Vehicle,
    };

    let vehicle: Vehicle =
        serde_json::from_str(include_str!("../../../cars/205/car.json")).unwrap();
    let centers = vehicle.wheel_centers_m.unwrap().map(Vec3::from_array);
    let mut base_axles = Axles::from_config(
        centers,
        [0.315; 4],
        vehicle.chassis,
        include_str!("../../../cars/205/suspension.json"),
    )
    .unwrap();
    base_axles.tarmac = vehicle.tarmac_suspension;
    base_axles.wheel_widths = [0.235; 4];
    base_axles.underbody = vehicle.underbody(&base_axles);

    let (flat_tarmac, _, _) = setup_on_surface(0.0, ASPHALT);
    let (flat_gravel, _, _) = setup_on_surface(0.0, GRAVEL_ROAD_A);
    let rows = [
        (-10.0, 0.0),
        (4.0, 0.0),
        (4.65, 0.035),
        (5.3, 0.0),
        (6.1, 0.0),
        (6.75, 0.035),
        (7.4, 0.0),
        (60.0, 0.0),
    ];
    let bumps_tarmac = Terrain::new(CollisionMesh {
        vertices: rows
            .into_iter()
            .flat_map(|(z, height)| [[-5.0, height, z], [5.0, height, z]])
            .collect(),
        surfaces: [(
            ASPHALT,
            (0..rows.len() - 1)
                .flat_map(|row| {
                    let a = row * 2;
                    [[a, a + 1, a + 2], [a + 2, a + 1, a + 3]]
                })
                .collect(),
        )]
        .into(),
    });

    let prepare = |settings: CarSetup, terrain: &Terrain, speed: f32| {
        let mut axles = base_axles;
        axles.apply_suspension_setup(settings);
        let ground = terrain.ground(Vec2::ZERO, 0.0).unwrap();
        let mut car = Car::at_start_with_setup(
            Vec3::ZERO,
            0.0,
            ground,
            axles,
            settings,
            vehicle.powertrain(settings),
        );
        car.set_rolling_velocity(Vec2::Y * speed, axles);
        (car, axles)
    };

    for (label, setup, max_unloaded) in [
        (
            "France stock (-24mm)",
            Stage::FRANCE.default_car_setup(Some("205"), Tires::DryTarmac),
            14usize,
        ),
        (
            "France low (-44mm)",
            CarSetup::stock(Tires::DryTarmac, -20, 15, 15, -1, true),
            18usize,
        ),
    ] {
        // 1. Double 35mm bump at 25 m/s (90 km/h), 120 ticks.
        let (mut bump_car, bump_axles) = prepare(setup, &bumps_tarmac, 25.0);
        let mut unloaded = [0usize; 4];
        let mut max_pitch_rate = 0.0_f32;
        for _ in 0..120 {
            run(&mut bump_car, Controls::default(), &bumps_tarmac, bump_axles, 1);
            assert_eq!(bump_car.underbody_loads, [0.0; 3], "{label}");
            max_pitch_rate = max_pitch_rate.max(bump_car.angular_speed.x.abs().to_degrees());
            for (lost, contact) in unloaded.iter_mut().zip(bump_car.suspension_contacts) {
                *lost += usize::from(contact.tire_load < 50.0);
                assert!(contact.hard_limit_force.abs() < 1.0, "{label}");
            }
        }
        println!(
            "205 {label} bumps: unloaded={unloaded:?}, max|pitch_rate|={max_pitch_rate:.1}°/s"
        );
        assert!(
            unloaded.into_iter().all(|ticks| ticks <= max_unloaded),
            "{label}: unloaded={unloaded:?} (limit {max_unloaded})"
        );
        assert!(
            max_pitch_rate < 16.0,
            "{label}: pitch rate {max_pitch_rate:.1}°/s"
        );

        // 2. Trail braking (brake 0.60, steer 0.10, 24 m/s, 90 ticks).
        let (mut brk_car, brk_axles) = prepare(setup, &flat_tarmac, 24.0);
        let mut slip_peak = 0.0_f32;
        let mut max_sa_f = 0.0_f32;
        let mut max_sa_r = 0.0_f32;
        let mut max_front_ns = 0.0_f32;
        let mut max_rear_ns = 0.0_f32;
        let trail_brake = Controls {
            brake: 0.60,
            steer: 0.10,
            ..Controls::default()
        };
        for _ in 0..90 {
            run(&mut brk_car, trail_brake, &flat_tarmac, brk_axles, 1);
            let fwd = brk_car.forward();
            let right = vec2(fwd.y, -fwd.x);
            let slip_deg = brk_car
                .horizontal_velocity()
                .dot(right)
                .atan2(brk_car.horizontal_velocity().dot(fwd).max(1.0))
                .to_degrees()
                .abs();
            slip_peak = slip_peak.max(slip_deg);
            let sa_f = 0.5
                * (brk_car.suspension_contacts[0].tire.slip_angle.abs()
                    + brk_car.suspension_contacts[1].tire.slip_angle.abs())
                    .to_degrees();
            let sa_r = 0.5
                * (brk_car.suspension_contacts[2].tire.slip_angle.abs()
                    + brk_car.suspension_contacts[3].tire.slip_angle.abs())
                    .to_degrees();
            max_sa_f = max_sa_f.max(sa_f);
            max_sa_r = max_sa_r.max(sa_r);
            max_front_ns = max_front_ns.max(
                brk_car.suspension_contacts[0]
                    .tire
                    .normalized_slip
                    .max(brk_car.suspension_contacts[1].tire.normalized_slip),
            );
            max_rear_ns = max_rear_ns.max(
                brk_car.suspension_contacts[2]
                    .tire
                    .normalized_slip
                    .max(brk_car.suspension_contacts[3].tire.normalized_slip),
            );
        }
        println!(
            "205 {label} trail-brake: slip_peak={slip_peak:.2}°, max_sa F={max_sa_f:.2}° R={max_sa_r:.2}°, norm_slip F={max_front_ns:.2} R={max_rear_ns:.2}"
        );
        assert!(slip_peak < 8.0, "{label}: trail-brake slip {slip_peak:.2}°");
        assert!(
            max_sa_r <= max_sa_f + 2.0,
            "{label}: rear stepped out on braking: SA_R={max_sa_r:.2}° vs SA_F={max_sa_f:.2}°"
        );
        assert!(
            max_rear_ns < 0.85,
            "{label}: rear approached lockup on trail-brake: R={max_rear_ns:.2} (F={max_front_ns:.2})"
        );

        // 3. Slalom + lift-off recovery (24 m/s).
        let (mut slalom_car, slalom_axles) = prepare(setup, &flat_tarmac, 24.0);
        let mut max_roll = 0.0_f32;
        let mut max_slip = 0.0_f32;
        for tick in 0..240 {
            let input = if tick < 45 {
                Controls {
                    accelerate: 0.50,
                    steer: 0.22,
                    ..Controls::default()
                }
            } else if tick < 95 {
                Controls {
                    steer: -0.22,
                    ..Controls::default()
                }
            } else {
                Controls::default()
            };
            run(&mut slalom_car, input, &flat_tarmac, slalom_axles, 1);
            max_roll = max_roll.max(slalom_car.roll.abs().to_degrees());
            let fwd = slalom_car.forward();
            let right = vec2(fwd.y, -fwd.x);
            let slip_deg = slalom_car
                .horizontal_velocity()
                .dot(right)
                .atan2(slalom_car.horizontal_velocity().dot(fwd).max(1.0))
                .to_degrees()
                .abs();
            max_slip = max_slip.max(slip_deg);
        }
        let settled_yaw = slalom_car.angular_speed.y.abs();
        println!(
            "205 {label} slalom: max_roll={max_roll:.2}°, max_slip={max_slip:.2}°, settled_yaw={settled_yaw:.3} rad/s"
        );
        assert!(max_roll < 4.5, "{label}: roll {max_roll:.2}°");
        assert!(max_slip < 10.0, "{label}: slalom slip {max_slip:.2}°");
        assert!(settled_yaw < 0.20, "{label}: settled_yaw {settled_yaw:.3}");

        // 4. Throttle-on exit (accelerate 0.85, steer 0.22, 20 m/s, 120 ticks).
        let (mut exit_car, exit_axles) = prepare(setup, &flat_tarmac, 20.0);
        let mut exit_slip = 0.0_f32;
        for _ in 0..120 {
            run(
                &mut exit_car,
                Controls {
                    accelerate: 0.85,
                    steer: 0.22,
                    ..Controls::default()
                },
                &flat_tarmac,
                exit_axles,
                1,
            );
            let fwd = exit_car.forward();
            let right = vec2(fwd.y, -fwd.x);
            let slip_deg = exit_car
                .horizontal_velocity()
                .dot(right)
                .atan2(exit_car.horizontal_velocity().dot(fwd).max(1.0))
                .to_degrees()
                .abs();
            exit_slip = exit_slip.max(slip_deg);
        }
        println!("205 {label} exit: max_slip={exit_slip:.2}°");
        assert!(exit_slip < 12.0, "{label}: exit slip {exit_slip:.2}°");
    }

    // 5. Gravel neutral slalom + lift-off recovery (suspension=5, DryGravel, 24 m/s).
    let gravel_setup = CarSetup::stock(Tires::DryGravel, -15, 5, 15, -1, false);
    let (mut gravel_car, gravel_axles) = prepare(gravel_setup, &flat_gravel, 24.0);
    let mut gravel_max_slip = 0.0_f32;
    for tick in 0..240 {
        let input = if tick < 45 {
            Controls {
                accelerate: 0.50,
                steer: 0.22,
                ..Controls::default()
            }
        } else if tick < 95 {
            Controls {
                steer: -0.22,
                ..Controls::default()
            }
        } else {
            Controls::default()
        };
        run(&mut gravel_car, input, &flat_gravel, gravel_axles, 1);
        let fwd = gravel_car.forward();
        let right = vec2(fwd.y, -fwd.x);
        let slip_deg = gravel_car
            .horizontal_velocity()
            .dot(right)
            .atan2(gravel_car.horizontal_velocity().dot(fwd).max(1.0))
            .to_degrees()
            .abs();
        gravel_max_slip = gravel_max_slip.max(slip_deg);
    }
    let gravel_settled_yaw = gravel_car.angular_speed.y.abs();
    println!(
        "205 Gravel neutral slalom: max_slip={gravel_max_slip:.2}°, settled_yaw={gravel_settled_yaw:.3} rad/s"
    );
    assert!(
        gravel_max_slip < 18.0,
        "Gravel slalom slip {gravel_max_slip:.2}°"
    );
    assert!(
        gravel_settled_yaw < 0.45,
        "Gravel settled_yaw {gravel_settled_yaw:.3}"
    );
}

#[test]
fn tarmac_lancer_controls_bumps_braking_and_liftoff() {
    use super::super::{
        Stage,
        terrain::{ASPHALT, GRAVEL_ROAD_A},
        vehicle::Vehicle,
    };

    let vehicle: Vehicle =
        serde_json::from_str(include_str!("../../../cars/lancer/car.json")).unwrap();
    let centers = vehicle.wheel_centers_m.unwrap().map(Vec3::from_array);
    let [fr, rr] = vehicle.chassis.wheel_radius_m;
    let mut base_axles = Axles::from_config(
        centers,
        [fr, fr, rr, rr],
        vehicle.chassis,
        include_str!("../../../cars/lancer/suspension.json"),
    )
    .unwrap();
    base_axles.tarmac = vehicle.tarmac_suspension;
    base_axles.wheel_widths = [0.235; 4];
    base_axles.underbody = vehicle.underbody(&base_axles);

    let (flat_tarmac, _, _) = setup_on_surface(0.0, ASPHALT);
    let (flat_gravel, _, _) = setup_on_surface(0.0, GRAVEL_ROAD_A);
    let rows = [
        (-10.0, 0.0),
        (4.0, 0.0),
        (4.65, 0.035),
        (5.3, 0.0),
        (6.1, 0.0),
        (6.75, 0.035),
        (7.4, 0.0),
        (60.0, 0.0),
    ];
    let bumps_tarmac = Terrain::new(CollisionMesh {
        vertices: rows
            .into_iter()
            .flat_map(|(z, height)| [[-5.0, height, z], [5.0, height, z]])
            .collect(),
        surfaces: [(
            ASPHALT,
            (0..rows.len() - 1)
                .flat_map(|row| {
                    let a = row * 2;
                    [[a, a + 1, a + 2], [a + 2, a + 1, a + 3]]
                })
                .collect(),
        )]
        .into(),
    });

    let prepare = |settings: CarSetup, terrain: &Terrain, speed: f32| {
        let mut axles = base_axles;
        axles.apply_suspension_setup(settings);
        let ground = terrain.ground(Vec2::ZERO, 0.0).unwrap();
        let mut car = Car::at_start_with_setup(
            Vec3::ZERO,
            0.0,
            ground,
            axles,
            settings,
            vehicle.powertrain(settings),
        );
        car.set_rolling_velocity(Vec2::Y * speed, axles);
        (car, axles)
    };

    for (label, setup, max_unloaded) in [
        (
            "France stock (-24mm)",
            Stage::FRANCE.default_car_setup(Some("lancer"), Tires::DryTarmac),
            14usize,
        ),
        (
            "France low (-44mm)",
            CarSetup::stock(Tires::DryTarmac, -20, 15, 15, -1, true),
            18usize,
        ),
    ] {
        // 1. Double 35mm bump at 25 m/s (90 km/h), 120 ticks.
        let (mut bump_car, bump_axles) = prepare(setup, &bumps_tarmac, 25.0);
        let mut unloaded = [0usize; 4];
        let mut max_pitch_rate = 0.0_f32;
        for _ in 0..120 {
            run(&mut bump_car, Controls::default(), &bumps_tarmac, bump_axles, 1);
            assert_eq!(bump_car.underbody_loads, [0.0; 3], "{label}");
            max_pitch_rate = max_pitch_rate.max(bump_car.angular_speed.x.abs().to_degrees());
            for (lost, contact) in unloaded.iter_mut().zip(bump_car.suspension_contacts) {
                *lost += usize::from(contact.tire_load < 50.0);
                assert!(contact.hard_limit_force.abs() < 1.0, "{label}");
            }
        }
        println!(
            "Lancer {label} bumps: unloaded={unloaded:?}, max|pitch_rate|={max_pitch_rate:.1}°/s"
        );
        assert!(
            unloaded.into_iter().all(|ticks| ticks <= max_unloaded),
            "{label}: unloaded={unloaded:?} (limit {max_unloaded})"
        );
        assert!(
            max_pitch_rate < 16.0,
            "{label}: pitch rate {max_pitch_rate:.1}°/s"
        );

        // 2. Trail braking (brake 0.60, steer 0.10, 24 m/s, 90 ticks).
        let (mut brk_car, brk_axles) = prepare(setup, &flat_tarmac, 24.0);
        let mut slip_peak = 0.0_f32;
        let mut max_sa_f = 0.0_f32;
        let mut max_sa_r = 0.0_f32;
        let mut max_front_ns = 0.0_f32;
        let mut max_rear_ns = 0.0_f32;
        let trail_brake = Controls {
            brake: 0.60,
            steer: 0.10,
            ..Controls::default()
        };
        for _ in 0..90 {
            run(&mut brk_car, trail_brake, &flat_tarmac, brk_axles, 1);
            let fwd = brk_car.forward();
            let right = vec2(fwd.y, -fwd.x);
            let slip_deg = brk_car
                .horizontal_velocity()
                .dot(right)
                .atan2(brk_car.horizontal_velocity().dot(fwd).max(1.0))
                .to_degrees()
                .abs();
            slip_peak = slip_peak.max(slip_deg);
            let sa_f = 0.5
                * (brk_car.suspension_contacts[0].tire.slip_angle.abs()
                    + brk_car.suspension_contacts[1].tire.slip_angle.abs())
                    .to_degrees();
            let sa_r = 0.5
                * (brk_car.suspension_contacts[2].tire.slip_angle.abs()
                    + brk_car.suspension_contacts[3].tire.slip_angle.abs())
                    .to_degrees();
            max_sa_f = max_sa_f.max(sa_f);
            max_sa_r = max_sa_r.max(sa_r);
            max_front_ns = max_front_ns.max(
                brk_car.suspension_contacts[0]
                    .tire
                    .normalized_slip
                    .max(brk_car.suspension_contacts[1].tire.normalized_slip),
            );
            max_rear_ns = max_rear_ns.max(
                brk_car.suspension_contacts[2]
                    .tire
                    .normalized_slip
                    .max(brk_car.suspension_contacts[3].tire.normalized_slip),
            );
        }
        println!(
            "Lancer {label} trail-brake: slip_peak={slip_peak:.2}°, max_sa F={max_sa_f:.2}° R={max_sa_r:.2}°, norm_slip F={max_front_ns:.2} R={max_rear_ns:.2}"
        );
        assert!(slip_peak < 8.0, "{label}: trail-brake slip {slip_peak:.2}°");
        assert!(
            max_sa_r <= max_sa_f + 2.0,
            "{label}: rear stepped out on braking: SA_R={max_sa_r:.2}° vs SA_F={max_sa_f:.2}°"
        );
        assert!(
            max_rear_ns < 0.85,
            "{label}: rear approached lockup on trail-brake: R={max_rear_ns:.2} (F={max_front_ns:.2})"
        );

        // 3. Slalom + lift-off recovery (24 m/s).
        let (mut slalom_car, slalom_axles) = prepare(setup, &flat_tarmac, 24.0);
        let mut max_roll = 0.0_f32;
        let mut max_slip = 0.0_f32;
        for tick in 0..240 {
            let input = if tick < 45 {
                Controls {
                    accelerate: 0.50,
                    steer: 0.22,
                    ..Controls::default()
                }
            } else if tick < 95 {
                Controls {
                    steer: -0.22,
                    ..Controls::default()
                }
            } else {
                Controls::default()
            };
            run(&mut slalom_car, input, &flat_tarmac, slalom_axles, 1);
            max_roll = max_roll.max(slalom_car.roll.abs().to_degrees());
            let fwd = slalom_car.forward();
            let right = vec2(fwd.y, -fwd.x);
            let slip_deg = slalom_car
                .horizontal_velocity()
                .dot(right)
                .atan2(slalom_car.horizontal_velocity().dot(fwd).max(1.0))
                .to_degrees()
                .abs();
            max_slip = max_slip.max(slip_deg);
        }
        let settled_yaw = slalom_car.angular_speed.y.abs();
        println!(
            "Lancer {label} slalom: max_roll={max_roll:.2}°, max_slip={max_slip:.2}°, settled_yaw={settled_yaw:.3} rad/s"
        );
        assert!(max_roll < 4.5, "{label}: roll {max_roll:.2}°");
        assert!(max_slip < 10.0, "{label}: slalom slip {max_slip:.2}°");
        assert!(settled_yaw < 0.20, "{label}: settled_yaw {settled_yaw:.3}");

        // 4. Throttle-on exit (accelerate 0.85, steer 0.22, 20 m/s, 120 ticks).
        let (mut exit_car, exit_axles) = prepare(setup, &flat_tarmac, 20.0);
        let mut exit_slip = 0.0_f32;
        for _ in 0..120 {
            run(
                &mut exit_car,
                Controls {
                    accelerate: 0.85,
                    steer: 0.22,
                    ..Controls::default()
                },
                &flat_tarmac,
                exit_axles,
                1,
            );
            let fwd = exit_car.forward();
            let right = vec2(fwd.y, -fwd.x);
            let slip_deg = exit_car
                .horizontal_velocity()
                .dot(right)
                .atan2(exit_car.horizontal_velocity().dot(fwd).max(1.0))
                .to_degrees()
                .abs();
            exit_slip = exit_slip.max(slip_deg);
        }
        println!("Lancer {label} exit: max_slip={exit_slip:.2}°");
        assert!(exit_slip < 12.0, "{label}: exit slip {exit_slip:.2}°");
    }

    // 5. Gravel neutral slalom + lift-off recovery (suspension=5, DryGravel, 24 m/s).
    let gravel_setup = CarSetup::stock(Tires::DryGravel, -15, 5, 15, -1, false);
    let (mut gravel_car, gravel_axles) = prepare(gravel_setup, &flat_gravel, 24.0);
    let mut gravel_max_slip = 0.0_f32;
    for tick in 0..240 {
        let input = if tick < 45 {
            Controls {
                accelerate: 0.50,
                steer: 0.22,
                ..Controls::default()
            }
        } else if tick < 95 {
            Controls {
                steer: -0.22,
                ..Controls::default()
            }
        } else {
            Controls::default()
        };
        run(&mut gravel_car, input, &flat_gravel, gravel_axles, 1);
        let fwd = gravel_car.forward();
        let right = vec2(fwd.y, -fwd.x);
        let slip_deg = gravel_car
            .horizontal_velocity()
            .dot(right)
            .atan2(gravel_car.horizontal_velocity().dot(fwd).max(1.0))
            .to_degrees()
            .abs();
        gravel_max_slip = gravel_max_slip.max(slip_deg);
    }
    let gravel_settled_yaw = gravel_car.angular_speed.y.abs();
    println!(
        "Lancer Gravel neutral slalom: max_slip={gravel_max_slip:.2}°, settled_yaw={gravel_settled_yaw:.3} rad/s"
    );
    assert!(
        gravel_max_slip < 18.0,
        "Gravel slalom slip {gravel_max_slip:.2}°"
    );
    assert!(
        gravel_settled_yaw < 0.45,
        "Gravel settled_yaw {gravel_settled_yaw:.3}"
    );
}

#[test]
fn tarmac_sierra_controls_bumps_braking_and_liftoff() {
    use super::super::{
        Stage,
        terrain::{ASPHALT, GRAVEL_ROAD_A},
        vehicle::Vehicle,
    };

    let vehicle: Vehicle =
        serde_json::from_str(include_str!("../../../cars/sierra/car.json")).unwrap();
    let centers = vehicle.wheel_centers_m.unwrap().map(Vec3::from_array);
    let [fr, rr] = vehicle.chassis.wheel_radius_m;
    let mut base_axles = Axles::from_config(
        centers,
        [fr, fr, rr, rr],
        vehicle.chassis,
        include_str!("../../../cars/sierra/suspension.json"),
    )
    .unwrap();
    base_axles.tarmac = vehicle.tarmac_suspension;
    base_axles.wheel_widths = [0.225; 4];
    base_axles.underbody = vehicle.underbody(&base_axles);

    let (flat_tarmac, _, _) = setup_on_surface(0.0, ASPHALT);
    let (flat_gravel, _, _) = setup_on_surface(0.0, GRAVEL_ROAD_A);
    let rows = [
        (-10.0, 0.0),
        (4.0, 0.0),
        (4.65, 0.035),
        (5.3, 0.0),
        (6.1, 0.0),
        (6.75, 0.035),
        (7.4, 0.0),
        (60.0, 0.0),
    ];
    let bumps_tarmac = Terrain::new(CollisionMesh {
        vertices: rows
            .into_iter()
            .flat_map(|(z, height)| [[-5.0, height, z], [5.0, height, z]])
            .collect(),
        surfaces: [(
            ASPHALT,
            (0..rows.len() - 1)
                .flat_map(|row| {
                    let a = row * 2;
                    [[a, a + 1, a + 2], [a + 2, a + 1, a + 3]]
                })
                .collect(),
        )]
        .into(),
    });

    let prepare = |settings: CarSetup, terrain: &Terrain, speed: f32| {
        let mut axles = base_axles;
        axles.apply_suspension_setup(settings);
        let ground = terrain.ground(Vec2::ZERO, 0.0).unwrap();
        let mut car = Car::at_start_with_setup(
            Vec3::ZERO,
            0.0,
            ground,
            axles,
            settings,
            vehicle.powertrain(settings),
        );
        car.set_rolling_velocity(Vec2::Y * speed, axles);
        (car, axles)
    };

    for (label, setup, max_unloaded) in [
        (
            "France stock (-24mm)",
            Stage::FRANCE.default_car_setup(Some("sierra"), Tires::DryTarmac),
            14usize,
        ),
        (
            "France low (-44mm)",
            CarSetup::stock(Tires::DryTarmac, -20, 15, 15, -1, true),
            18usize,
        ),
    ] {
        // 1. Double 35mm bump at 25 m/s (90 km/h), 120 ticks.
        let (mut bump_car, bump_axles) = prepare(setup, &bumps_tarmac, 25.0);
        let mut unloaded = [0usize; 4];
        let mut max_pitch_rate = 0.0_f32;
        for _ in 0..120 {
            run(&mut bump_car, Controls::default(), &bumps_tarmac, bump_axles, 1);
            assert_eq!(bump_car.underbody_loads, [0.0; 3], "{label}");
            max_pitch_rate = max_pitch_rate.max(bump_car.angular_speed.x.abs().to_degrees());
            for (lost, contact) in unloaded.iter_mut().zip(bump_car.suspension_contacts) {
                *lost += usize::from(contact.tire_load < 50.0);
                assert!(contact.hard_limit_force.abs() < 1.0, "{label}");
            }
        }
        println!(
            "Sierra {label} bumps: unloaded={unloaded:?}, max|pitch_rate|={max_pitch_rate:.1}°/s"
        );
        assert!(
            unloaded.into_iter().all(|ticks| ticks <= max_unloaded),
            "{label}: unloaded={unloaded:?} (limit {max_unloaded})"
        );
        assert!(
            max_pitch_rate < 16.0,
            "{label}: pitch rate {max_pitch_rate:.1}°/s"
        );

        // 2. Trail braking (brake 0.60, steer 0.10, 24 m/s, 90 ticks).
        let (mut brk_car, brk_axles) = prepare(setup, &flat_tarmac, 24.0);
        let mut slip_peak = 0.0_f32;
        let mut max_sa_f = 0.0_f32;
        let mut max_sa_r = 0.0_f32;
        let mut max_front_ns = 0.0_f32;
        let mut max_rear_ns = 0.0_f32;
        let trail_brake = Controls {
            brake: 0.60,
            steer: 0.10,
            ..Controls::default()
        };
        for _ in 0..90 {
            run(&mut brk_car, trail_brake, &flat_tarmac, brk_axles, 1);
            let fwd = brk_car.forward();
            let right = vec2(fwd.y, -fwd.x);
            let slip_deg = brk_car
                .horizontal_velocity()
                .dot(right)
                .atan2(brk_car.horizontal_velocity().dot(fwd).max(1.0))
                .to_degrees()
                .abs();
            slip_peak = slip_peak.max(slip_deg);
            let sa_f = 0.5
                * (brk_car.suspension_contacts[0].tire.slip_angle.abs()
                    + brk_car.suspension_contacts[1].tire.slip_angle.abs())
                    .to_degrees();
            let sa_r = 0.5
                * (brk_car.suspension_contacts[2].tire.slip_angle.abs()
                    + brk_car.suspension_contacts[3].tire.slip_angle.abs())
                    .to_degrees();
            max_sa_f = max_sa_f.max(sa_f);
            max_sa_r = max_sa_r.max(sa_r);
            max_front_ns = max_front_ns.max(
                brk_car.suspension_contacts[0]
                    .tire
                    .normalized_slip
                    .max(brk_car.suspension_contacts[1].tire.normalized_slip),
            );
            max_rear_ns = max_rear_ns.max(
                brk_car.suspension_contacts[2]
                    .tire
                    .normalized_slip
                    .max(brk_car.suspension_contacts[3].tire.normalized_slip),
            );
        }
        println!(
            "Sierra {label} trail-brake: slip_peak={slip_peak:.2}°, max_sa F={max_sa_f:.2}° R={max_sa_r:.2}°, norm_slip F={max_front_ns:.2} R={max_rear_ns:.2}"
        );
        assert!(slip_peak < 10.0, "{label}: trail-brake slip {slip_peak:.2}°");
        assert!(
            max_sa_r <= max_sa_f + 2.5,
            "{label}: rear stepped out on braking: SA_R={max_sa_r:.2}° vs SA_F={max_sa_f:.2}°"
        );
        assert!(
            max_rear_ns < 0.85,
            "{label}: rear approached lockup on trail-brake: R={max_rear_ns:.2} (F={max_front_ns:.2})"
        );

        // 3. Slalom + lift-off recovery (24 m/s).
        let (mut slalom_car, slalom_axles) = prepare(setup, &flat_tarmac, 24.0);
        let mut max_roll = 0.0_f32;
        let mut max_slip = 0.0_f32;
        for tick in 0..240 {
            let input = if tick < 45 {
                Controls {
                    accelerate: 0.50,
                    steer: 0.22,
                    ..Controls::default()
                }
            } else if tick < 95 {
                Controls {
                    steer: -0.22,
                    ..Controls::default()
                }
            } else {
                Controls::default()
            };
            run(&mut slalom_car, input, &flat_tarmac, slalom_axles, 1);
            max_roll = max_roll.max(slalom_car.roll.abs().to_degrees());
            let fwd = slalom_car.forward();
            let right = vec2(fwd.y, -fwd.x);
            let slip_deg = slalom_car
                .horizontal_velocity()
                .dot(right)
                .atan2(slalom_car.horizontal_velocity().dot(fwd).max(1.0))
                .to_degrees()
                .abs();
            max_slip = max_slip.max(slip_deg);
        }
        let settled_yaw = slalom_car.angular_speed.y.abs();
        println!(
            "Sierra {label} slalom: max_roll={max_roll:.2}°, max_slip={max_slip:.2}°, settled_yaw={settled_yaw:.3} rad/s"
        );
        assert!(max_roll < 4.8, "{label}: roll {max_roll:.2}°");
        assert!(max_slip < 12.0, "{label}: slalom slip {max_slip:.2}°");
        assert!(settled_yaw < 0.25, "{label}: settled_yaw {settled_yaw:.3}");

        // 4. Throttle-on exit (RWD moderate throttle 0.65, steer 0.20, 20 m/s, 120 ticks).
        let (mut exit_car, exit_axles) = prepare(setup, &flat_tarmac, 20.0);
        let mut exit_slip = 0.0_f32;
        for _ in 0..120 {
            run(
                &mut exit_car,
                Controls {
                    accelerate: 0.65,
                    steer: 0.20,
                    ..Controls::default()
                },
                &flat_tarmac,
                exit_axles,
                1,
            );
            let fwd = exit_car.forward();
            let right = vec2(fwd.y, -fwd.x);
            let slip_deg = exit_car
                .horizontal_velocity()
                .dot(right)
                .atan2(exit_car.horizontal_velocity().dot(fwd).max(1.0))
                .to_degrees()
                .abs();
            exit_slip = exit_slip.max(slip_deg);
        }
        println!("Sierra {label} exit: max_slip={exit_slip:.2}°");
        assert!(exit_slip < 18.0, "{label}: exit slip {exit_slip:.2}°");
    }

    // 5. Gravel neutral slalom + lift-off recovery (suspension=5, DryGravel, 24 m/s).
    let gravel_setup = CarSetup::stock(Tires::DryGravel, -20, 5, 15, -1, false);
    let (mut gravel_car, gravel_axles) = prepare(gravel_setup, &flat_gravel, 24.0);
    let mut gravel_max_slip = 0.0_f32;
    for tick in 0..240 {
        let input = if tick < 45 {
            Controls {
                accelerate: 0.50,
                steer: 0.22,
                ..Controls::default()
            }
        } else if tick < 95 {
            Controls {
                steer: -0.22,
                ..Controls::default()
            }
        } else {
            Controls::default()
        };
        run(&mut gravel_car, input, &flat_gravel, gravel_axles, 1);
        let fwd = gravel_car.forward();
        let right = vec2(fwd.y, -fwd.x);
        let slip_deg = gravel_car
            .horizontal_velocity()
            .dot(right)
            .atan2(gravel_car.horizontal_velocity().dot(fwd).max(1.0))
            .to_degrees()
            .abs();
        gravel_max_slip = gravel_max_slip.max(slip_deg);
    }
    let gravel_settled_yaw = gravel_car.angular_speed.y.abs();
    println!(
        "Sierra Gravel neutral slalom: max_slip={gravel_max_slip:.2}°, settled_yaw={gravel_settled_yaw:.3} rad/s"
    );
    assert!(
        gravel_max_slip < 22.0,
        "Gravel slalom slip {gravel_max_slip:.2}°"
    );
    assert!(
        gravel_settled_yaw < 0.50,
        "Gravel settled_yaw {gravel_settled_yaw:.3}"
    );
}

#[test]
fn tarmac_escort_controls_bumps_braking_and_liftoff() {
    use super::super::{
        Stage,
        terrain::{ASPHALT, GRAVEL_ROAD_A},
        vehicle::Vehicle,
    };

    let vehicle: Vehicle =
        serde_json::from_str(include_str!("../../../cars/escort/car.json")).unwrap();
    let centers = vehicle.wheel_centers_m.unwrap().map(Vec3::from_array);
    let [fr, rr] = vehicle.chassis.wheel_radius_m;
    let mut base_axles = Axles::from_config(
        centers,
        [fr, fr, rr, rr],
        vehicle.chassis,
        include_str!("../../../cars/escort/suspension.json"),
    )
    .unwrap();
    base_axles.tarmac = vehicle.tarmac_suspension;
    base_axles.wheel_widths = [0.225; 4];
    base_axles.underbody = vehicle.underbody(&base_axles);

    let (flat_tarmac, _, _) = setup_on_surface(0.0, ASPHALT);
    let (flat_gravel, _, _) = setup_on_surface(0.0, GRAVEL_ROAD_A);
    let rows = [
        (-10.0, 0.0),
        (4.0, 0.0),
        (4.65, 0.035),
        (5.3, 0.0),
        (6.1, 0.0),
        (6.75, 0.035),
        (7.4, 0.0),
        (60.0, 0.0),
    ];
    let bumps_tarmac = Terrain::new(CollisionMesh {
        vertices: rows
            .into_iter()
            .flat_map(|(z, height)| [[-5.0, height, z], [5.0, height, z]])
            .collect(),
        surfaces: [(
            ASPHALT,
            (0..rows.len() - 1)
                .flat_map(|row| {
                    let a = row * 2;
                    [[a, a + 1, a + 2], [a + 2, a + 1, a + 3]]
                })
                .collect(),
        )]
        .into(),
    });

    let prepare = |settings: CarSetup, terrain: &Terrain, speed: f32| {
        let mut axles = base_axles;
        axles.apply_suspension_setup(settings);
        let ground = terrain.ground(Vec2::ZERO, 0.0).unwrap();
        let mut car = Car::at_start_with_setup(
            Vec3::ZERO,
            0.0,
            ground,
            axles,
            settings,
            vehicle.powertrain(settings),
        );
        car.set_rolling_velocity(Vec2::Y * speed, axles);
        (car, axles)
    };

    for (label, setup, max_unloaded) in [
        (
            "France stock (-24mm)",
            Stage::FRANCE.default_car_setup(Some("escort"), Tires::DryTarmac),
            14usize,
        ),
        (
            "France low (-44mm)",
            CarSetup::stock(Tires::DryTarmac, -20, 15, 15, -1, true),
            18usize,
        ),
    ] {
        // 1. Double 35mm bump at 25 m/s (90 km/h), 120 ticks.
        let (mut bump_car, bump_axles) = prepare(setup, &bumps_tarmac, 25.0);
        let mut unloaded = [0usize; 4];
        let mut max_pitch_rate = 0.0_f32;
        for _ in 0..120 {
            run(&mut bump_car, Controls::default(), &bumps_tarmac, bump_axles, 1);
            assert_eq!(bump_car.underbody_loads, [0.0; 3], "{label}");
            max_pitch_rate = max_pitch_rate.max(bump_car.angular_speed.x.abs().to_degrees());
            for (lost, contact) in unloaded.iter_mut().zip(bump_car.suspension_contacts) {
                *lost += usize::from(contact.tire_load < 50.0);
                assert!(contact.hard_limit_force.abs() < 1.0, "{label}");
            }
        }
        println!(
            "Escort {label} bumps: unloaded={unloaded:?}, max|pitch_rate|={max_pitch_rate:.1}°/s"
        );
        assert!(
            unloaded.into_iter().all(|ticks| ticks <= max_unloaded),
            "{label}: unloaded={unloaded:?} (limit {max_unloaded})"
        );
        assert!(
            max_pitch_rate < 16.0,
            "{label}: pitch rate {max_pitch_rate:.1}°/s"
        );

        // 2. Trail braking (brake 0.60, steer 0.10, 24 m/s, 90 ticks).
        let (mut brk_car, brk_axles) = prepare(setup, &flat_tarmac, 24.0);
        let mut slip_peak = 0.0_f32;
        let mut max_sa_f = 0.0_f32;
        let mut max_sa_r = 0.0_f32;
        let mut max_front_ns = 0.0_f32;
        let mut max_rear_ns = 0.0_f32;
        let trail_brake = Controls {
            brake: 0.60,
            steer: 0.10,
            ..Controls::default()
        };
        for _ in 0..90 {
            run(&mut brk_car, trail_brake, &flat_tarmac, brk_axles, 1);
            let fwd = brk_car.forward();
            let right = vec2(fwd.y, -fwd.x);
            let slip_deg = brk_car
                .horizontal_velocity()
                .dot(right)
                .atan2(brk_car.horizontal_velocity().dot(fwd).max(1.0))
                .to_degrees()
                .abs();
            slip_peak = slip_peak.max(slip_deg);
            let sa_f = 0.5
                * (brk_car.suspension_contacts[0].tire.slip_angle.abs()
                    + brk_car.suspension_contacts[1].tire.slip_angle.abs())
                    .to_degrees();
            let sa_r = 0.5
                * (brk_car.suspension_contacts[2].tire.slip_angle.abs()
                    + brk_car.suspension_contacts[3].tire.slip_angle.abs())
                    .to_degrees();
            max_sa_f = max_sa_f.max(sa_f);
            max_sa_r = max_sa_r.max(sa_r);
            max_front_ns = max_front_ns.max(
                brk_car.suspension_contacts[0]
                    .tire
                    .normalized_slip
                    .max(brk_car.suspension_contacts[1].tire.normalized_slip),
            );
            max_rear_ns = max_rear_ns.max(
                brk_car.suspension_contacts[2]
                    .tire
                    .normalized_slip
                    .max(brk_car.suspension_contacts[3].tire.normalized_slip),
            );
        }
        println!(
            "Escort {label} trail-brake: slip_peak={slip_peak:.2}°, max_sa F={max_sa_f:.2}° R={max_sa_r:.2}°, norm_slip F={max_front_ns:.2} R={max_rear_ns:.2}"
        );
        assert!(slip_peak < 10.0, "{label}: trail-brake slip {slip_peak:.2}°");
        assert!(
            max_sa_r <= max_sa_f + 2.5,
            "{label}: rear stepped out on braking: SA_R={max_sa_r:.2}° vs SA_F={max_sa_f:.2}°"
        );
        assert!(
            max_rear_ns < 0.85,
            "{label}: rear approached lockup on trail-brake: R={max_rear_ns:.2} (F={max_front_ns:.2})"
        );

        // 3. Slalom + lift-off recovery (24 m/s).
        let (mut slalom_car, slalom_axles) = prepare(setup, &flat_tarmac, 24.0);
        let mut max_roll = 0.0_f32;
        let mut max_slip = 0.0_f32;
        for tick in 0..240 {
            let input = if tick < 45 {
                Controls {
                    accelerate: 0.50,
                    steer: 0.22,
                    ..Controls::default()
                }
            } else if tick < 95 {
                Controls {
                    steer: -0.22,
                    ..Controls::default()
                }
            } else {
                Controls::default()
            };
            run(&mut slalom_car, input, &flat_tarmac, slalom_axles, 1);
            max_roll = max_roll.max(slalom_car.roll.abs().to_degrees());
            let fwd = slalom_car.forward();
            let right = vec2(fwd.y, -fwd.x);
            let slip_deg = slalom_car
                .horizontal_velocity()
                .dot(right)
                .atan2(slalom_car.horizontal_velocity().dot(fwd).max(1.0))
                .to_degrees()
                .abs();
            max_slip = max_slip.max(slip_deg);
        }
        let settled_yaw = slalom_car.angular_speed.y.abs();
        println!(
            "Escort {label} slalom: max_roll={max_roll:.2}°, max_slip={max_slip:.2}°, settled_yaw={settled_yaw:.3} rad/s"
        );
        assert!(max_roll < 4.8, "{label}: roll {max_roll:.2}°");
        assert!(max_slip < 12.0, "{label}: slalom slip {max_slip:.2}°");
        assert!(settled_yaw < 0.25, "{label}: settled_yaw {settled_yaw:.3}");

        // 4. Throttle-on exit (RWD moderate throttle 0.65, steer 0.20, 20 m/s, 120 ticks).
        let (mut exit_car, exit_axles) = prepare(setup, &flat_tarmac, 20.0);
        let mut exit_slip = 0.0_f32;
        for _ in 0..120 {
            run(
                &mut exit_car,
                Controls {
                    accelerate: 0.65,
                    steer: 0.20,
                    ..Controls::default()
                },
                &flat_tarmac,
                exit_axles,
                1,
            );
            let fwd = exit_car.forward();
            let right = vec2(fwd.y, -fwd.x);
            let slip_deg = exit_car
                .horizontal_velocity()
                .dot(right)
                .atan2(exit_car.horizontal_velocity().dot(fwd).max(1.0))
                .to_degrees()
                .abs();
            exit_slip = exit_slip.max(slip_deg);
        }
        println!("Escort {label} exit: max_slip={exit_slip:.2}°");
        assert!(exit_slip < 18.0, "{label}: exit slip {exit_slip:.2}°");
    }

    // 5. Gravel neutral slalom + lift-off recovery (suspension=5, DryGravel, 24 m/s).
    let gravel_setup = CarSetup::stock(Tires::DryGravel, -20, 5, 15, -1, false);
    let (mut gravel_car, gravel_axles) = prepare(gravel_setup, &flat_gravel, 24.0);
    let mut gravel_max_slip = 0.0_f32;
    for tick in 0..240 {
        let input = if tick < 45 {
            Controls {
                accelerate: 0.50,
                steer: 0.22,
                ..Controls::default()
            }
        } else if tick < 95 {
            Controls {
                steer: -0.22,
                ..Controls::default()
            }
        } else {
            Controls::default()
        };
        run(&mut gravel_car, input, &flat_gravel, gravel_axles, 1);
        let fwd = gravel_car.forward();
        let right = vec2(fwd.y, -fwd.x);
        let slip_deg = gravel_car
            .horizontal_velocity()
            .dot(right)
            .atan2(gravel_car.horizontal_velocity().dot(fwd).max(1.0))
            .to_degrees()
            .abs();
        gravel_max_slip = gravel_max_slip.max(slip_deg);
    }
    let gravel_settled_yaw = gravel_car.angular_speed.y.abs();
    println!(
        "Escort Gravel neutral slalom: max_slip={gravel_max_slip:.2}°, settled_yaw={gravel_settled_yaw:.3} rad/s"
    );
    assert!(
        gravel_max_slip < 22.0,
        "Gravel slalom slip {gravel_max_slip:.2}°"
    );
    assert!(
        gravel_settled_yaw < 0.50,
        "Gravel settled_yaw {gravel_settled_yaw:.3}"
    );
}

#[test]
fn tarmac_focus_controls_bumps_braking_and_liftoff() {
    use super::super::{
        Stage,
        terrain::{ASPHALT, GRAVEL_ROAD_A},
        vehicle::Vehicle,
    };

    let vehicle: Vehicle =
        serde_json::from_str(include_str!("../../../cars/focus/car.json")).unwrap();
    let centers = vehicle.wheel_centers_m.unwrap().map(Vec3::from_array);
    let [fr, rr] = vehicle.chassis.wheel_radius_m;
    let mut base_axles = Axles::from_config(
        centers,
        [fr, fr, rr, rr],
        vehicle.chassis,
        include_str!("../../../cars/focus/suspension.json"),
    )
    .unwrap();
    base_axles.tarmac = vehicle.tarmac_suspension;
    base_axles.wheel_widths = [0.225; 4];
    base_axles.underbody = vehicle.underbody(&base_axles);

    let (flat_tarmac, _, _) = setup_on_surface(0.0, ASPHALT);
    let (flat_gravel, _, _) = setup_on_surface(0.0, GRAVEL_ROAD_A);
    let rows = [
        (-10.0, 0.0),
        (4.0, 0.0),
        (4.65, 0.035),
        (5.3, 0.0),
        (6.1, 0.0),
        (6.75, 0.035),
        (7.4, 0.0),
        (60.0, 0.0),
    ];
    let bumps_tarmac = Terrain::new(CollisionMesh {
        vertices: rows
            .into_iter()
            .flat_map(|(z, height)| [[-5.0, height, z], [5.0, height, z]])
            .collect(),
        surfaces: [(
            ASPHALT,
            (0..rows.len() - 1)
                .flat_map(|row| {
                    let a = row * 2;
                    [[a, a + 1, a + 2], [a + 2, a + 1, a + 3]]
                })
                .collect(),
        )]
        .into(),
    });

    let prepare = |settings: CarSetup, terrain: &Terrain, speed: f32| {
        let mut axles = base_axles;
        axles.apply_suspension_setup(settings);
        let ground = terrain.ground(Vec2::ZERO, 0.0).unwrap();
        let mut car = Car::at_start_with_setup(
            Vec3::ZERO,
            0.0,
            ground,
            axles,
            settings,
            vehicle.powertrain(settings),
        );
        car.set_rolling_velocity(Vec2::Y * speed, axles);
        (car, axles)
    };

    for (label, setup, max_unloaded) in [
        (
            "France stock (-24mm)",
            Stage::FRANCE.default_car_setup(Some("focus"), Tires::DryTarmac),
            14usize,
        ),
        (
            "France low (-44mm)",
            CarSetup::stock(Tires::DryTarmac, -20, 15, 15, -1, true),
            18usize,
        ),
    ] {
        // 1. Double 35mm bump at 25 m/s (90 km/h), 120 ticks.
        let (mut bump_car, bump_axles) = prepare(setup, &bumps_tarmac, 25.0);
        let mut unloaded = [0usize; 4];
        let mut max_pitch_rate = 0.0_f32;
        for _ in 0..120 {
            run(&mut bump_car, Controls::default(), &bumps_tarmac, bump_axles, 1);
            assert_eq!(bump_car.underbody_loads, [0.0; 3], "{label}");
            max_pitch_rate = max_pitch_rate.max(bump_car.angular_speed.x.abs().to_degrees());
            for (lost, contact) in unloaded.iter_mut().zip(bump_car.suspension_contacts) {
                *lost += usize::from(contact.tire_load < 50.0);
                assert!(contact.hard_limit_force.abs() < 1.0, "{label}");
            }
        }
        println!(
            "Focus {label} bumps: unloaded={unloaded:?}, max|pitch_rate|={max_pitch_rate:.1}°/s"
        );
        assert!(
            unloaded.into_iter().all(|ticks| ticks <= max_unloaded),
            "{label}: unloaded={unloaded:?} (limit {max_unloaded})"
        );
        assert!(
            max_pitch_rate < 16.0,
            "{label}: pitch rate {max_pitch_rate:.1}°/s"
        );

        // 2. Trail braking (brake 0.60, steer 0.10, 24 m/s, 90 ticks).
        let (mut brk_car, brk_axles) = prepare(setup, &flat_tarmac, 24.0);
        let mut slip_peak = 0.0_f32;
        let mut max_sa_f = 0.0_f32;
        let mut max_sa_r = 0.0_f32;
        let mut max_front_ns = 0.0_f32;
        let mut max_rear_ns = 0.0_f32;
        let trail_brake = Controls {
            brake: 0.60,
            steer: 0.10,
            ..Controls::default()
        };
        for _ in 0..90 {
            run(&mut brk_car, trail_brake, &flat_tarmac, brk_axles, 1);
            let fwd = brk_car.forward();
            let right = vec2(fwd.y, -fwd.x);
            let slip_deg = brk_car
                .horizontal_velocity()
                .dot(right)
                .atan2(brk_car.horizontal_velocity().dot(fwd).max(1.0))
                .to_degrees()
                .abs();
            slip_peak = slip_peak.max(slip_deg);
            let sa_f = 0.5
                * (brk_car.suspension_contacts[0].tire.slip_angle.abs()
                    + brk_car.suspension_contacts[1].tire.slip_angle.abs())
                    .to_degrees();
            let sa_r = 0.5
                * (brk_car.suspension_contacts[2].tire.slip_angle.abs()
                    + brk_car.suspension_contacts[3].tire.slip_angle.abs())
                    .to_degrees();
            max_sa_f = max_sa_f.max(sa_f);
            max_sa_r = max_sa_r.max(sa_r);
            max_front_ns = max_front_ns.max(
                brk_car.suspension_contacts[0]
                    .tire
                    .normalized_slip
                    .max(brk_car.suspension_contacts[1].tire.normalized_slip),
            );
            max_rear_ns = max_rear_ns.max(
                brk_car.suspension_contacts[2]
                    .tire
                    .normalized_slip
                    .max(brk_car.suspension_contacts[3].tire.normalized_slip),
            );
        }
        println!(
            "Focus {label} trail-brake: slip_peak={slip_peak:.2}°, max_sa F={max_sa_f:.2}° R={max_sa_r:.2}°, norm_slip F={max_front_ns:.2} R={max_rear_ns:.2}"
        );
        assert!(slip_peak < 10.0, "{label}: trail-brake slip {slip_peak:.2}°");
        assert!(
            max_sa_r <= max_sa_f + 2.5,
            "{label}: rear stepped out on braking: SA_R={max_sa_r:.2}° vs SA_F={max_sa_f:.2}°"
        );
        assert!(
            max_rear_ns < 0.85,
            "{label}: rear approached lockup on trail-brake: R={max_rear_ns:.2} (F={max_front_ns:.2})"
        );

        // 3. Slalom + lift-off recovery (24 m/s).
        let (mut slalom_car, slalom_axles) = prepare(setup, &flat_tarmac, 24.0);
        let mut max_roll = 0.0_f32;
        let mut max_slip = 0.0_f32;
        for tick in 0..240 {
            let input = if tick < 45 {
                Controls {
                    accelerate: 0.50,
                    steer: 0.22,
                    ..Controls::default()
                }
            } else if tick < 95 {
                Controls {
                    steer: -0.22,
                    ..Controls::default()
                }
            } else {
                Controls::default()
            };
            run(&mut slalom_car, input, &flat_tarmac, slalom_axles, 1);
            max_roll = max_roll.max(slalom_car.roll.abs().to_degrees());
            let fwd = slalom_car.forward();
            let right = vec2(fwd.y, -fwd.x);
            let slip_deg = slalom_car
                .horizontal_velocity()
                .dot(right)
                .atan2(slalom_car.horizontal_velocity().dot(fwd).max(1.0))
                .to_degrees()
                .abs();
            max_slip = max_slip.max(slip_deg);
        }
        let settled_yaw = slalom_car.angular_speed.y.abs();
        println!(
            "Focus {label} slalom: max_roll={max_roll:.2}°, max_slip={max_slip:.2}°, settled_yaw={settled_yaw:.3} rad/s"
        );
        assert!(max_roll < 4.5, "{label}: roll {max_roll:.2}°");
        assert!(max_slip < 12.0, "{label}: slalom slip {max_slip:.2}°");
        assert!(settled_yaw < 0.25, "{label}: settled_yaw {settled_yaw:.3}");

        // 4. Throttle-on exit (AWD throttle 0.80, steer 0.20, 20 m/s, 120 ticks).
        let (mut exit_car, exit_axles) = prepare(setup, &flat_tarmac, 20.0);
        let mut exit_slip = 0.0_f32;
        for _ in 0..120 {
            run(
                &mut exit_car,
                Controls {
                    accelerate: 0.80,
                    steer: 0.20,
                    ..Controls::default()
                },
                &flat_tarmac,
                exit_axles,
                1,
            );
            let fwd = exit_car.forward();
            let right = vec2(fwd.y, -fwd.x);
            let slip_deg = exit_car
                .horizontal_velocity()
                .dot(right)
                .atan2(exit_car.horizontal_velocity().dot(fwd).max(1.0))
                .to_degrees()
                .abs();
            exit_slip = exit_slip.max(slip_deg);
        }
        println!("Focus {label} exit: max_slip={exit_slip:.2}°");
        assert!(exit_slip < 16.0, "{label}: exit slip {exit_slip:.2}°");
    }

    // 5. Gravel neutral slalom + lift-off recovery (suspension=5, DryGravel, 24 m/s).
    let gravel_setup = CarSetup::stock(Tires::DryGravel, -15, 5, 15, -1, false);
    let (mut gravel_car, gravel_axles) = prepare(gravel_setup, &flat_gravel, 24.0);
    let mut gravel_max_slip = 0.0_f32;
    for tick in 0..240 {
        let input = if tick < 45 {
            Controls {
                accelerate: 0.50,
                steer: 0.22,
                ..Controls::default()
            }
        } else if tick < 95 {
            Controls {
                steer: -0.22,
                ..Controls::default()
            }
        } else {
            Controls::default()
        };
        run(&mut gravel_car, input, &flat_gravel, gravel_axles, 1);
        let fwd = gravel_car.forward();
        let right = vec2(fwd.y, -fwd.x);
        let slip_deg = gravel_car
            .horizontal_velocity()
            .dot(right)
            .atan2(gravel_car.horizontal_velocity().dot(fwd).max(1.0))
            .to_degrees()
            .abs();
        gravel_max_slip = gravel_max_slip.max(slip_deg);
    }
    let gravel_settled_yaw = gravel_car.angular_speed.y.abs();
    println!(
        "Focus Gravel neutral slalom: max_slip={gravel_max_slip:.2}°, settled_yaw={gravel_settled_yaw:.3} rad/s"
    );
    assert!(
        gravel_max_slip < 22.0,
        "Gravel slalom slip {gravel_max_slip:.2}°"
    );
    assert!(
        gravel_settled_yaw < 0.50,
        "Gravel settled_yaw {gravel_settled_yaw:.3}"
    );
}

#[test]
fn tarmac_focus99_controls_bumps_braking_and_liftoff() {
    use super::super::{
        Stage,
        terrain::{ASPHALT, GRAVEL_ROAD_A},
        vehicle::Vehicle,
    };

    let vehicle: Vehicle =
        serde_json::from_str(include_str!("../../../cars/focus99/car.json")).unwrap();
    let centers = vehicle.wheel_centers_m.unwrap().map(Vec3::from_array);
    let [fr, rr] = vehicle.chassis.wheel_radius_m;
    let mut base_axles = Axles::from_config(
        centers,
        [fr, fr, rr, rr],
        vehicle.chassis,
        include_str!("../../../cars/focus99/suspension.json"),
    )
    .unwrap();
    base_axles.tarmac = vehicle.tarmac_suspension;
    base_axles.wheel_widths = [0.225; 4];
    base_axles.underbody = vehicle.underbody(&base_axles);

    let (flat_tarmac, _, _) = setup_on_surface(0.0, ASPHALT);
    let (flat_gravel, _, _) = setup_on_surface(0.0, GRAVEL_ROAD_A);
    let rows = [
        (-10.0, 0.0),
        (4.0, 0.0),
        (4.65, 0.035),
        (5.3, 0.0),
        (6.1, 0.0),
        (6.75, 0.035),
        (7.4, 0.0),
        (60.0, 0.0),
    ];
    let bumps_tarmac = Terrain::new(CollisionMesh {
        vertices: rows
            .into_iter()
            .flat_map(|(z, height)| [[-5.0, height, z], [5.0, height, z]])
            .collect(),
        surfaces: [(
            ASPHALT,
            (0..rows.len() - 1)
                .flat_map(|row| {
                    let a = row * 2;
                    [[a, a + 1, a + 2], [a + 2, a + 1, a + 3]]
                })
                .collect(),
        )]
        .into(),
    });

    let prepare = |settings: CarSetup, terrain: &Terrain, speed: f32| {
        let mut axles = base_axles;
        axles.apply_suspension_setup(settings);
        let ground = terrain.ground(Vec2::ZERO, 0.0).unwrap();
        let mut car = Car::at_start_with_setup(
            Vec3::ZERO,
            0.0,
            ground,
            axles,
            settings,
            vehicle.powertrain(settings),
        );
        car.set_rolling_velocity(Vec2::Y * speed, axles);
        (car, axles)
    };

    for (label, setup, max_unloaded) in [
        (
            "France stock (-24mm)",
            Stage::FRANCE.default_car_setup(Some("focus99"), Tires::DryTarmac),
            14usize,
        ),
        (
            "France low (-44mm)",
            CarSetup::stock(Tires::DryTarmac, -20, 15, 15, -1, true),
            18usize,
        ),
    ] {
        // 1. Double 35mm bump at 25 m/s (90 km/h), 120 ticks.
        let (mut bump_car, bump_axles) = prepare(setup, &bumps_tarmac, 25.0);
        let mut unloaded = [0usize; 4];
        let mut max_pitch_rate = 0.0_f32;
        for _ in 0..120 {
            run(&mut bump_car, Controls::default(), &bumps_tarmac, bump_axles, 1);
            assert_eq!(bump_car.underbody_loads, [0.0; 3], "{label}");
            max_pitch_rate = max_pitch_rate.max(bump_car.angular_speed.x.abs().to_degrees());
            for (lost, contact) in unloaded.iter_mut().zip(bump_car.suspension_contacts) {
                *lost += usize::from(contact.tire_load < 50.0);
                assert!(contact.hard_limit_force.abs() < 1.0, "{label}");
            }
        }
        println!(
            "Focus99 {label} bumps: unloaded={unloaded:?}, max|pitch_rate|={max_pitch_rate:.1}°/s"
        );
        assert!(
            unloaded.into_iter().all(|ticks| ticks <= max_unloaded),
            "{label}: unloaded={unloaded:?} (limit {max_unloaded})"
        );
        assert!(
            max_pitch_rate < 16.0,
            "{label}: pitch rate {max_pitch_rate:.1}°/s"
        );

        // 2. Trail braking (brake 0.60, steer 0.10, 24 m/s, 90 ticks).
        let (mut brk_car, brk_axles) = prepare(setup, &flat_tarmac, 24.0);
        let mut slip_peak = 0.0_f32;
        let mut max_sa_f = 0.0_f32;
        let mut max_sa_r = 0.0_f32;
        let mut max_front_ns = 0.0_f32;
        let mut max_rear_ns = 0.0_f32;
        let trail_brake = Controls {
            brake: 0.60,
            steer: 0.10,
            ..Controls::default()
        };
        for _ in 0..90 {
            run(&mut brk_car, trail_brake, &flat_tarmac, brk_axles, 1);
            let fwd = brk_car.forward();
            let right = vec2(fwd.y, -fwd.x);
            let slip_deg = brk_car
                .horizontal_velocity()
                .dot(right)
                .atan2(brk_car.horizontal_velocity().dot(fwd).max(1.0))
                .to_degrees()
                .abs();
            slip_peak = slip_peak.max(slip_deg);
            let sa_f = 0.5
                * (brk_car.suspension_contacts[0].tire.slip_angle.abs()
                    + brk_car.suspension_contacts[1].tire.slip_angle.abs())
                    .to_degrees();
            let sa_r = 0.5
                * (brk_car.suspension_contacts[2].tire.slip_angle.abs()
                    + brk_car.suspension_contacts[3].tire.slip_angle.abs())
                    .to_degrees();
            max_sa_f = max_sa_f.max(sa_f);
            max_sa_r = max_sa_r.max(sa_r);
            max_front_ns = max_front_ns.max(
                brk_car.suspension_contacts[0]
                    .tire
                    .normalized_slip
                    .max(brk_car.suspension_contacts[1].tire.normalized_slip),
            );
            max_rear_ns = max_rear_ns.max(
                brk_car.suspension_contacts[2]
                    .tire
                    .normalized_slip
                    .max(brk_car.suspension_contacts[3].tire.normalized_slip),
            );
        }
        println!(
            "Focus99 {label} trail-brake: slip_peak={slip_peak:.2}°, max_sa F={max_sa_f:.2}° R={max_sa_r:.2}°, norm_slip F={max_front_ns:.2} R={max_rear_ns:.2}"
        );
        assert!(slip_peak < 10.0, "{label}: trail-brake slip {slip_peak:.2}°");
        assert!(
            max_sa_r <= max_sa_f + 2.5,
            "{label}: rear stepped out on braking: SA_R={max_sa_r:.2}° vs SA_F={max_sa_f:.2}°"
        );
        assert!(
            max_rear_ns < 0.85,
            "{label}: rear approached lockup on trail-brake: R={max_rear_ns:.2} (F={max_front_ns:.2})"
        );

        // 3. Slalom + lift-off recovery (24 m/s).
        let (mut slalom_car, slalom_axles) = prepare(setup, &flat_tarmac, 24.0);
        let mut max_roll = 0.0_f32;
        let mut max_slip = 0.0_f32;
        for tick in 0..240 {
            let input = if tick < 45 {
                Controls {
                    accelerate: 0.50,
                    steer: 0.22,
                    ..Controls::default()
                }
            } else if tick < 95 {
                Controls {
                    steer: -0.22,
                    ..Controls::default()
                }
            } else {
                Controls::default()
            };
            run(&mut slalom_car, input, &flat_tarmac, slalom_axles, 1);
            max_roll = max_roll.max(slalom_car.roll.abs().to_degrees());
            let fwd = slalom_car.forward();
            let right = vec2(fwd.y, -fwd.x);
            let slip_deg = slalom_car
                .horizontal_velocity()
                .dot(right)
                .atan2(slalom_car.horizontal_velocity().dot(fwd).max(1.0))
                .to_degrees()
                .abs();
            max_slip = max_slip.max(slip_deg);
        }
        let settled_yaw = slalom_car.angular_speed.y.abs();
        println!(
            "Focus99 {label} slalom: max_roll={max_roll:.2}°, max_slip={max_slip:.2}°, settled_yaw={settled_yaw:.3} rad/s"
        );
        assert!(max_roll < 4.5, "{label}: roll {max_roll:.2}°");
        assert!(max_slip < 12.0, "{label}: slalom slip {max_slip:.2}°");
        assert!(settled_yaw < 0.25, "{label}: settled_yaw {settled_yaw:.3}");

        // 4. Throttle-on exit (AWD throttle 0.80, steer 0.20, 20 m/s, 120 ticks).
        let (mut exit_car, exit_axles) = prepare(setup, &flat_tarmac, 20.0);
        let mut exit_slip = 0.0_f32;
        for _ in 0..120 {
            run(
                &mut exit_car,
                Controls {
                    accelerate: 0.80,
                    steer: 0.20,
                    ..Controls::default()
                },
                &flat_tarmac,
                exit_axles,
                1,
            );
            let fwd = exit_car.forward();
            let right = vec2(fwd.y, -fwd.x);
            let slip_deg = exit_car
                .horizontal_velocity()
                .dot(right)
                .atan2(exit_car.horizontal_velocity().dot(fwd).max(1.0))
                .to_degrees()
                .abs();
            exit_slip = exit_slip.max(slip_deg);
        }
        println!("Focus99 {label} exit: max_slip={exit_slip:.2}°");
        assert!(exit_slip < 16.0, "{label}: exit slip {exit_slip:.2}°");
    }

    // 5. Gravel neutral slalom + lift-off recovery (suspension=5, DryGravel, 24 m/s).
    let gravel_setup = CarSetup::stock(Tires::DryGravel, -15, 5, 15, -1, false);
    let (mut gravel_car, gravel_axles) = prepare(gravel_setup, &flat_gravel, 24.0);
    let mut gravel_max_slip = 0.0_f32;
    for tick in 0..240 {
        let input = if tick < 45 {
            Controls {
                accelerate: 0.50,
                steer: 0.22,
                ..Controls::default()
            }
        } else if tick < 95 {
            Controls {
                steer: -0.22,
                ..Controls::default()
            }
        } else {
            Controls::default()
        };
        run(&mut gravel_car, input, &flat_gravel, gravel_axles, 1);
        let fwd = gravel_car.forward();
        let right = vec2(fwd.y, -fwd.x);
        let slip_deg = gravel_car
            .horizontal_velocity()
            .dot(right)
            .atan2(gravel_car.horizontal_velocity().dot(fwd).max(1.0))
            .to_degrees()
            .abs();
        gravel_max_slip = gravel_max_slip.max(slip_deg);
    }
    let gravel_settled_yaw = gravel_car.angular_speed.y.abs();
    println!(
        "Focus99 Gravel neutral slalom: max_slip={gravel_max_slip:.2}°, settled_yaw={gravel_settled_yaw:.3} rad/s"
    );
    assert!(
        gravel_max_slip < 22.0,
        "Gravel slalom slip {gravel_max_slip:.2}°"
    );
    assert!(
        gravel_settled_yaw < 0.50,
        "Gravel settled_yaw {gravel_settled_yaw:.3}"
    );
}

#[test]
fn tarmac_puma_controls_bumps_braking_and_liftoff() {
    use super::super::{
        Stage,
        terrain::{ASPHALT, GRAVEL_ROAD_A},
        vehicle::Vehicle,
    };

    let vehicle: Vehicle =
        serde_json::from_str(include_str!("../../../cars/puma/car.json")).unwrap();
    let centers = vehicle.wheel_centers_m.unwrap().map(Vec3::from_array);
    let [fr, rr] = vehicle.chassis.wheel_radius_m;
    let mut base_axles = Axles::from_config(
        centers,
        [fr, fr, rr, rr],
        vehicle.chassis,
        include_str!("../../../cars/puma/suspension.json"),
    )
    .unwrap();
    base_axles.tarmac = vehicle.tarmac_suspension;
    base_axles.wheel_widths = [0.225; 4];
    base_axles.underbody = vehicle.underbody(&base_axles);

    let (flat_tarmac, _, _) = setup_on_surface(0.0, ASPHALT);
    let (flat_gravel, _, _) = setup_on_surface(0.0, GRAVEL_ROAD_A);
    let rows = [
        (-10.0, 0.0),
        (4.0, 0.0),
        (4.65, 0.035),
        (5.3, 0.0),
        (6.1, 0.0),
        (6.75, 0.035),
        (7.4, 0.0),
        (60.0, 0.0),
    ];
    let bumps_tarmac = Terrain::new(CollisionMesh {
        vertices: rows
            .into_iter()
            .flat_map(|(z, height)| [[-5.0, height, z], [5.0, height, z]])
            .collect(),
        surfaces: [(
            ASPHALT,
            (0..rows.len() - 1)
                .flat_map(|row| {
                    let a = row * 2;
                    [[a, a + 1, a + 2], [a + 2, a + 1, a + 3]]
                })
                .collect(),
        )]
        .into(),
    });

    let prepare = |settings: CarSetup, terrain: &Terrain, speed: f32| {
        let mut axles = base_axles;
        axles.apply_suspension_setup(settings);
        let ground = terrain.ground(Vec2::ZERO, 0.0).unwrap();
        let mut car = Car::at_start_with_setup(
            Vec3::ZERO,
            0.0,
            ground,
            axles,
            settings,
            vehicle.powertrain(settings),
        );
        car.set_rolling_velocity(Vec2::Y * speed, axles);
        (car, axles)
    };

    for (label, setup, max_unloaded) in [
        (
            "France stock (-24mm)",
            Stage::FRANCE.default_car_setup(Some("puma"), Tires::DryTarmac),
            14usize,
        ),
        (
            "France low (-44mm)",
            CarSetup::stock(Tires::DryTarmac, -20, 15, 15, -1, true),
            18usize,
        ),
    ] {
        // 1. Double 35mm bump at 25 m/s (90 km/h), 120 ticks.
        let (mut bump_car, bump_axles) = prepare(setup, &bumps_tarmac, 25.0);
        let mut unloaded = [0usize; 4];
        let mut max_pitch_rate = 0.0_f32;
        for _ in 0..120 {
            run(&mut bump_car, Controls::default(), &bumps_tarmac, bump_axles, 1);
            assert_eq!(bump_car.underbody_loads, [0.0; 3], "{label}");
            max_pitch_rate = max_pitch_rate.max(bump_car.angular_speed.x.abs().to_degrees());
            for (lost, contact) in unloaded.iter_mut().zip(bump_car.suspension_contacts) {
                *lost += usize::from(contact.tire_load < 50.0);
                assert!(contact.hard_limit_force.abs() < 1.0, "{label}");
            }
        }
        println!(
            "Puma {label} bumps: unloaded={unloaded:?}, max|pitch_rate|={max_pitch_rate:.1}°/s"
        );
        assert!(
            unloaded.into_iter().all(|ticks| ticks <= max_unloaded),
            "{label}: unloaded={unloaded:?} (limit {max_unloaded})"
        );
        assert!(
            max_pitch_rate < 16.0,
            "{label}: pitch rate {max_pitch_rate:.1}°/s"
        );

        // 2. Trail braking (brake 0.60, steer 0.10, 24 m/s, 90 ticks).
        let (mut brk_car, brk_axles) = prepare(setup, &flat_tarmac, 24.0);
        let mut slip_peak = 0.0_f32;
        let mut max_sa_f = 0.0_f32;
        let mut max_sa_r = 0.0_f32;
        let mut max_front_ns = 0.0_f32;
        let mut max_rear_ns = 0.0_f32;
        let trail_brake = Controls {
            brake: 0.60,
            steer: 0.10,
            ..Controls::default()
        };
        for _ in 0..90 {
            run(&mut brk_car, trail_brake, &flat_tarmac, brk_axles, 1);
            let fwd = brk_car.forward();
            let right = vec2(fwd.y, -fwd.x);
            let slip_deg = brk_car
                .horizontal_velocity()
                .dot(right)
                .atan2(brk_car.horizontal_velocity().dot(fwd).max(1.0))
                .to_degrees()
                .abs();
            slip_peak = slip_peak.max(slip_deg);
            let sa_f = 0.5
                * (brk_car.suspension_contacts[0].tire.slip_angle.abs()
                    + brk_car.suspension_contacts[1].tire.slip_angle.abs())
                    .to_degrees();
            let sa_r = 0.5
                * (brk_car.suspension_contacts[2].tire.slip_angle.abs()
                    + brk_car.suspension_contacts[3].tire.slip_angle.abs())
                    .to_degrees();
            max_sa_f = max_sa_f.max(sa_f);
            max_sa_r = max_sa_r.max(sa_r);
            max_front_ns = max_front_ns.max(
                brk_car.suspension_contacts[0]
                    .tire
                    .normalized_slip
                    .max(brk_car.suspension_contacts[1].tire.normalized_slip),
            );
            max_rear_ns = max_rear_ns.max(
                brk_car.suspension_contacts[2]
                    .tire
                    .normalized_slip
                    .max(brk_car.suspension_contacts[3].tire.normalized_slip),
            );
        }
        println!(
            "Puma {label} trail-brake: slip_peak={slip_peak:.2}°, max_sa F={max_sa_f:.2}° R={max_sa_r:.2}°, norm_slip F={max_front_ns:.2} R={max_rear_ns:.2}"
        );
        assert!(slip_peak < 10.0, "{label}: trail-brake slip {slip_peak:.2}°");
        assert!(
            max_sa_r <= max_sa_f + 2.5,
            "{label}: rear stepped out on braking: SA_R={max_sa_r:.2}° vs SA_F={max_sa_f:.2}°"
        );
        assert!(
            max_rear_ns < 0.85,
            "{label}: rear approached lockup on trail-brake: R={max_rear_ns:.2} (F={max_front_ns:.2})"
        );

        // 3. Slalom + lift-off recovery (24 m/s).
        let (mut slalom_car, slalom_axles) = prepare(setup, &flat_tarmac, 24.0);
        let mut max_roll = 0.0_f32;
        let mut max_slip = 0.0_f32;
        for tick in 0..240 {
            let input = if tick < 45 {
                Controls {
                    accelerate: 0.50,
                    steer: 0.22,
                    ..Controls::default()
                }
            } else if tick < 95 {
                Controls {
                    steer: -0.22,
                    ..Controls::default()
                }
            } else {
                Controls::default()
            };
            run(&mut slalom_car, input, &flat_tarmac, slalom_axles, 1);
            max_roll = max_roll.max(slalom_car.roll.abs().to_degrees());
            let fwd = slalom_car.forward();
            let right = vec2(fwd.y, -fwd.x);
            let slip_deg = slalom_car
                .horizontal_velocity()
                .dot(right)
                .atan2(slalom_car.horizontal_velocity().dot(fwd).max(1.0))
                .to_degrees()
                .abs();
            max_slip = max_slip.max(slip_deg);
        }
        let settled_yaw = slalom_car.angular_speed.y.abs();
        println!(
            "Puma {label} slalom: max_roll={max_roll:.2}°, max_slip={max_slip:.2}°, settled_yaw={settled_yaw:.3} rad/s"
        );
        assert!(max_roll < 4.5, "{label}: roll {max_roll:.2}°");
        assert!(max_slip < 12.0, "{label}: slalom slip {max_slip:.2}°");
        assert!(settled_yaw < 0.25, "{label}: settled_yaw {settled_yaw:.3}");

        // 4. Throttle-on exit (FWD throttle 0.80, steer 0.20, 20 m/s, 120 ticks).
        let (mut exit_car, exit_axles) = prepare(setup, &flat_tarmac, 20.0);
        let mut exit_slip = 0.0_f32;
        for _ in 0..120 {
            run(
                &mut exit_car,
                Controls {
                    accelerate: 0.80,
                    steer: 0.20,
                    ..Controls::default()
                },
                &flat_tarmac,
                exit_axles,
                1,
            );
            let fwd = exit_car.forward();
            let right = vec2(fwd.y, -fwd.x);
            let slip_deg = exit_car
                .horizontal_velocity()
                .dot(right)
                .atan2(exit_car.horizontal_velocity().dot(fwd).max(1.0))
                .to_degrees()
                .abs();
            exit_slip = exit_slip.max(slip_deg);
        }
        println!("Puma {label} exit: max_slip={exit_slip:.2}°");
        assert!(exit_slip < 16.0, "{label}: exit slip {exit_slip:.2}°");
    }

    // 5. Gravel neutral slalom + lift-off recovery (suspension=5, DryGravel, 24 m/s).
    let gravel_setup = CarSetup::stock(Tires::DryGravel, -20, 5, 15, -1, false);
    let (mut gravel_car, gravel_axles) = prepare(gravel_setup, &flat_gravel, 24.0);
    let mut gravel_max_slip = 0.0_f32;
    for tick in 0..240 {
        let input = if tick < 45 {
            Controls {
                accelerate: 0.50,
                steer: 0.22,
                ..Controls::default()
            }
        } else if tick < 95 {
            Controls {
                steer: -0.22,
                ..Controls::default()
            }
        } else {
            Controls::default()
        };
        run(&mut gravel_car, input, &flat_gravel, gravel_axles, 1);
        let fwd = gravel_car.forward();
        let right = vec2(fwd.y, -fwd.x);
        let slip_deg = gravel_car
            .horizontal_velocity()
            .dot(right)
            .atan2(gravel_car.horizontal_velocity().dot(fwd).max(1.0))
            .to_degrees()
            .abs();
        gravel_max_slip = gravel_max_slip.max(slip_deg);
    }
    let gravel_settled_yaw = gravel_car.angular_speed.y.abs();
    println!(
        "Puma Gravel neutral slalom: max_slip={gravel_max_slip:.2}°, settled_yaw={gravel_settled_yaw:.3} rad/s"
    );
    assert!(
        gravel_max_slip < 22.0,
        "Gravel slalom slip {gravel_max_slip:.2}°"
    );
    assert!(
        gravel_settled_yaw < 0.50,
        "Gravel settled_yaw {gravel_settled_yaw:.3}"
    );
}

#[test]
fn tarmac_metro_controls_bumps_braking_and_liftoff() {
    use super::super::{
        Stage,
        terrain::{ASPHALT, GRAVEL_ROAD_A},
        vehicle::Vehicle,
    };

    let vehicle: Vehicle =
        serde_json::from_str(include_str!("../../../cars/metro/car.json")).unwrap();
    let centers = vehicle.wheel_centers_m.unwrap().map(Vec3::from_array);
    let [fr, rr] = vehicle.chassis.wheel_radius_m;
    let mut base_axles = Axles::from_config(
        centers,
        [fr, fr, rr, rr],
        vehicle.chassis,
        include_str!("../../../cars/metro/suspension.json"),
    )
    .unwrap();
    base_axles.tarmac = vehicle.tarmac_suspension;
    base_axles.wheel_widths = [0.235; 4];
    base_axles.underbody = vehicle.underbody(&base_axles);

    let (flat_tarmac, _, _) = setup_on_surface(0.0, ASPHALT);
    let (flat_gravel, _, _) = setup_on_surface(0.0, GRAVEL_ROAD_A);
    let rows = [
        (-10.0, 0.0),
        (4.0, 0.0),
        (4.65, 0.035),
        (5.3, 0.0),
        (6.1, 0.0),
        (6.75, 0.035),
        (7.4, 0.0),
        (60.0, 0.0),
    ];
    let bumps_tarmac = Terrain::new(CollisionMesh {
        vertices: rows
            .into_iter()
            .flat_map(|(z, height)| [[-5.0, height, z], [5.0, height, z]])
            .collect(),
        surfaces: [(
            ASPHALT,
            (0..rows.len() - 1)
                .flat_map(|row| {
                    let a = row * 2;
                    [[a, a + 1, a + 2], [a + 2, a + 1, a + 3]]
                })
                .collect(),
        )]
        .into(),
    });

    let prepare = |settings: CarSetup, terrain: &Terrain, speed: f32| {
        let mut axles = base_axles;
        axles.apply_suspension_setup(settings);
        let ground = terrain.ground(Vec2::ZERO, 0.0).unwrap();
        let mut car = Car::at_start_with_setup(
            Vec3::ZERO,
            0.0,
            ground,
            axles,
            settings,
            vehicle.powertrain(settings),
        );
        car.set_rolling_velocity(Vec2::Y * speed, axles);
        (car, axles)
    };

    for (label, setup, max_unloaded) in [
        (
            "France stock (-24mm)",
            Stage::FRANCE.default_car_setup(Some("metro"), Tires::DryTarmac),
            14usize,
        ),
        (
            "France low (-44mm)",
            CarSetup::stock(Tires::DryTarmac, -20, 15, 15, -1, true),
            18usize,
        ),
    ] {
        // 1. Double 35mm bump at 25 m/s (90 km/h), 120 ticks.
        let (mut bump_car, bump_axles) = prepare(setup, &bumps_tarmac, 25.0);
        let mut unloaded = [0usize; 4];
        let mut max_pitch_rate = 0.0_f32;
        for _ in 0..120 {
            run(&mut bump_car, Controls::default(), &bumps_tarmac, bump_axles, 1);
            assert_eq!(bump_car.underbody_loads, [0.0; 3], "{label}");
            max_pitch_rate = max_pitch_rate.max(bump_car.angular_speed.x.abs().to_degrees());
            for (lost, contact) in unloaded.iter_mut().zip(bump_car.suspension_contacts) {
                *lost += usize::from(contact.tire_load < 50.0);
                assert!(contact.hard_limit_force.abs() < 1.0, "{label}");
            }
        }
        println!(
            "Metro {label} bumps: unloaded={unloaded:?}, max|pitch_rate|={max_pitch_rate:.1}°/s"
        );
        assert!(
            unloaded.into_iter().all(|ticks| ticks <= max_unloaded),
            "{label}: unloaded={unloaded:?} (limit {max_unloaded})"
        );
        assert!(
            max_pitch_rate < 16.0,
            "{label}: pitch rate {max_pitch_rate:.1}°/s"
        );

        // 2. Trail braking (brake 0.60, steer 0.10, 24 m/s, 90 ticks).
        let (mut brk_car, brk_axles) = prepare(setup, &flat_tarmac, 24.0);
        let mut slip_peak = 0.0_f32;
        let mut max_sa_f = 0.0_f32;
        let mut max_sa_r = 0.0_f32;
        let mut max_front_ns = 0.0_f32;
        let mut max_rear_ns = 0.0_f32;
        let trail_brake = Controls {
            brake: 0.60,
            steer: 0.10,
            ..Controls::default()
        };
        for _ in 0..90 {
            run(&mut brk_car, trail_brake, &flat_tarmac, brk_axles, 1);
            let fwd = brk_car.forward();
            let right = vec2(fwd.y, -fwd.x);
            let slip_deg = brk_car
                .horizontal_velocity()
                .dot(right)
                .atan2(brk_car.horizontal_velocity().dot(fwd).max(1.0))
                .to_degrees()
                .abs();
            slip_peak = slip_peak.max(slip_deg);
            let sa_f = 0.5
                * (brk_car.suspension_contacts[0].tire.slip_angle.abs()
                    + brk_car.suspension_contacts[1].tire.slip_angle.abs())
                    .to_degrees();
            let sa_r = 0.5
                * (brk_car.suspension_contacts[2].tire.slip_angle.abs()
                    + brk_car.suspension_contacts[3].tire.slip_angle.abs())
                    .to_degrees();
            max_sa_f = max_sa_f.max(sa_f);
            max_sa_r = max_sa_r.max(sa_r);
            max_front_ns = max_front_ns.max(
                brk_car.suspension_contacts[0]
                    .tire
                    .normalized_slip
                    .max(brk_car.suspension_contacts[1].tire.normalized_slip),
            );
            max_rear_ns = max_rear_ns.max(
                brk_car.suspension_contacts[2]
                    .tire
                    .normalized_slip
                    .max(brk_car.suspension_contacts[3].tire.normalized_slip),
            );
        }
        println!(
            "Metro {label} trail-brake: slip_peak={slip_peak:.2}°, max_sa F={max_sa_f:.2}° R={max_sa_r:.2}°, norm_slip F={max_front_ns:.2} R={max_rear_ns:.2}"
        );
        assert!(slip_peak < 10.0, "{label}: trail-brake slip {slip_peak:.2}°");
        assert!(
            max_sa_r <= max_sa_f + 2.5,
            "{label}: rear stepped out on braking: SA_R={max_sa_r:.2}° vs SA_F={max_sa_f:.2}°"
        );
        assert!(
            max_rear_ns < 0.85,
            "{label}: rear approached lockup on trail-brake: R={max_rear_ns:.2} (F={max_front_ns:.2})"
        );

        // 3. Slalom + lift-off recovery (24 m/s).
        let (mut slalom_car, slalom_axles) = prepare(setup, &flat_tarmac, 24.0);
        let mut max_roll = 0.0_f32;
        let mut max_slip = 0.0_f32;
        for tick in 0..240 {
            let input = if tick < 45 {
                Controls {
                    accelerate: 0.50,
                    steer: 0.22,
                    ..Controls::default()
                }
            } else if tick < 95 {
                Controls {
                    steer: -0.22,
                    ..Controls::default()
                }
            } else {
                Controls::default()
            };
            run(&mut slalom_car, input, &flat_tarmac, slalom_axles, 1);
            max_roll = max_roll.max(slalom_car.roll.abs().to_degrees());
            let fwd = slalom_car.forward();
            let right = vec2(fwd.y, -fwd.x);
            let slip_deg = slalom_car
                .horizontal_velocity()
                .dot(right)
                .atan2(slalom_car.horizontal_velocity().dot(fwd).max(1.0))
                .to_degrees()
                .abs();
            max_slip = max_slip.max(slip_deg);
        }
        let settled_yaw = slalom_car.angular_speed.y.abs();
        println!(
            "Metro {label} slalom: max_roll={max_roll:.2}°, max_slip={max_slip:.2}°, settled_yaw={settled_yaw:.3} rad/s"
        );
        assert!(max_roll < 4.5, "{label}: roll {max_roll:.2}°");
        assert!(max_slip < 12.0, "{label}: slalom slip {max_slip:.2}°");
        assert!(settled_yaw < 0.25, "{label}: settled_yaw {settled_yaw:.3}");

        // 4. Throttle-on exit (AWD full throttle 0.80, steer 0.20, 20 m/s, 120 ticks).
        let (mut exit_car, exit_axles) = prepare(setup, &flat_tarmac, 20.0);
        let mut exit_slip = 0.0_f32;
        for _ in 0..120 {
            run(
                &mut exit_car,
                Controls {
                    accelerate: 0.80,
                    steer: 0.20,
                    ..Controls::default()
                },
                &flat_tarmac,
                exit_axles,
                1,
            );
            let fwd = exit_car.forward();
            let right = vec2(fwd.y, -fwd.x);
            let slip_deg = exit_car
                .horizontal_velocity()
                .dot(right)
                .atan2(exit_car.horizontal_velocity().dot(fwd).max(1.0))
                .to_degrees()
                .abs();
            exit_slip = exit_slip.max(slip_deg);
        }
        println!("Metro {label} exit: max_slip={exit_slip:.2}°");
        assert!(exit_slip < 16.0, "{label}: exit slip {exit_slip:.2}°");
    }

    // 5. Gravel neutral slalom + lift-off recovery (suspension=5, DryGravel, 24 m/s).
    let gravel_setup = CarSetup::stock(Tires::DryGravel, -20, 5, 15, -1, false);
    let (mut gravel_car, gravel_axles) = prepare(gravel_setup, &flat_gravel, 24.0);
    let mut gravel_max_slip = 0.0_f32;
    for tick in 0..240 {
        let input = if tick < 45 {
            Controls {
                accelerate: 0.50,
                steer: 0.22,
                ..Controls::default()
            }
        } else if tick < 95 {
            Controls {
                steer: -0.22,
                ..Controls::default()
            }
        } else {
            Controls::default()
        };
        run(&mut gravel_car, input, &flat_gravel, gravel_axles, 1);
        let fwd = gravel_car.forward();
        let right = vec2(fwd.y, -fwd.x);
        let slip_deg = gravel_car
            .horizontal_velocity()
            .dot(right)
            .atan2(gravel_car.horizontal_velocity().dot(fwd).max(1.0))
            .to_degrees()
            .abs();
        gravel_max_slip = gravel_max_slip.max(slip_deg);
    }
    let gravel_settled_yaw = gravel_car.angular_speed.y.abs();
    println!(
        "Metro Gravel neutral slalom: max_slip={gravel_max_slip:.2}°, settled_yaw={gravel_settled_yaw:.3} rad/s"
    );
    assert!(
        gravel_max_slip < 22.0,
        "Gravel slalom slip {gravel_max_slip:.2}°"
    );
    assert!(
        gravel_settled_yaw < 0.50,
        "Gravel settled_yaw {gravel_settled_yaw:.3}"
    );
}

#[test]
fn setup_changes_gravel_braking_grip() {
    let (terrain, mut gravel, axles) = setup(0.0);
    let mut settings = CarSetup::default();
    settings.tires = Tires::Snow;
    let mut snow = gravel.with_setup(settings);
    let brake = Controls {
        brake: 1.0,
        ..Controls::default()
    };
    for car in [&mut gravel, &mut snow] {
        car.set_rolling_velocity(Vec2::Y * 22.0, axles);
        run(car, brake, &terrain, axles, 45);
    }
    assert!(snow.velocity.length() > gravel.velocity.length() + 0.5);
}

#[test]
fn render_pose_advances_between_ticks_and_crosses_the_angle_wrap() {
    let (_, spawn, axles) = setup(0.0);
    let mut previous = Car {
        heading: 350.0_f32.to_radians(),
        ..spawn
    };
    previous.wheels[0].spin = 350.0_f32.to_radians();
    previous.wheels[2].spin = 10.0_f32.to_radians();
    previous.update_wheel_poses(axles);
    let mut current = Car {
        position: previous.position + Vec3::Z * (50.0 * STEP),
        heading: 10.0_f32.to_radians(),
        ..previous
    };
    current.wheels[0].spin = 10.0_f32.to_radians();
    current.wheels[2].spin = 350.0_f32.to_radians();
    current.wheels[1].travel = 0.060;
    current.update_wheel_poses(axles);
    let half = previous.interpolate_for_render(current, 0.5);
    assert!((half.position.z - 50.0 / 240.0).abs() < 1e-6);
    assert!(half.forward().abs_diff_eq(Vec2::Y, 1e-5));
    for i in [0, 2] {
        assert!(
            half.wheel_poses[i]
                .rotation
                .dot(spawn.wheel_poses[i].rotation)
                .abs()
                > 1.0 - 1e-5
        );
    }
    assert!(
        half.wheel_poses[1]
            .offset
            .abs_diff_eq(current.wheel_poses[1].offset * 0.5, 1e-6)
    );

    let next = Car {
        position: current.position + Vec3::Z * (50.0 * STEP),
        ..current
    };
    let at_tick = current.interpolate_for_render(next, 0.0);
    assert!((at_tick.position.z - half.position.z - 50.0 / 240.0).abs() < 1e-6);

    let steering = Car {
        steering: 0.2,
        steering_command: 0.3,
        steering_bias: -0.02,
        ..next
    };
    let half = current.interpolate_for_render(steering, 0.5);
    assert_eq!(half.steering, 0.1);
    assert_eq!(half.steering_command, 0.15);
    assert_eq!(half.steering_bias, -0.01);
}

#[test]
fn handbrake_holds_the_start_on_a_slope_then_the_car_drives_and_brakes() {
    let (terrain, mut car, axles) = setup(240.0);
    let start = car.position;
    let mut released = car;
    run(&mut released, Controls::default(), &terrain, axles, 240);
    assert!(released.position.z - start.z > 1.0);
    let parking = Controls {
        handbrake: true,
        ..Controls::default()
    };
    run(&mut car, parking, &terrain, axles, 240);
    assert!(car.position.xz().distance(start.xz()) < 0.08);

    let throttle = Controls {
        accelerate: 1.0,
        ..Default::default()
    };
    run(&mut car, throttle, &terrain, axles, 120);
    assert!(car.velocity.length() > 5.0);
    assert!(
        car.position.z > 2.0 && car.position.y < start.y,
        "{} / {} (pitch {}, travel {:?})",
        car.position,
        start,
        car.pitch,
        car.wheels.map(|wheel| wheel.travel)
    );

    let turn = Controls {
        steer: 1.0,
        ..throttle
    };
    run(&mut car, turn, &terrain, axles, 90);
    assert!(car.heading > 0.3 && car.position.x > 0.5);

    let brake = Controls {
        brake: 1.0,
        ..Default::default()
    };
    let speed = car.velocity.length();
    run(&mut car, brake, &terrain, axles, 120);
    assert!(
        car.velocity.length() < speed - 5.0,
        "braking from {speed:.2} to {:.2} m/s, wheel speeds {:?}",
        car.velocity.length(),
        car.wheels.map(|wheel| wheel.spin_rate)
    );
}

#[test]
fn staged_start_drives_away_on_gravel_without_the_brake_pedal() {
    let (terrain, mut car, axles) = setup(0.0);
    run(&mut car, Controls::default(), &terrain, axles, 120);
    let start = car.position.xz();
    let throttle = Controls {
        accelerate: 1.0,
        ..Controls::default()
    };
    for _ in 0..360 {
        car.powertrain.stage_start(throttle.accelerate);
    }
    assert_eq!(car.position.xz(), start);
    assert!((car.powertrain.engine.rpm() - 4_200.0).abs() < 1.0);
    assert_eq!(car.powertrain.clutch_torque, 0.0);

    let mut coasting = car;
    for _ in 0..240 {
        coasting.powertrain.stage_start(0.0);
    }
    coasting.powertrain.release_start();
    run(&mut coasting, Controls::default(), &terrain, axles, 30);
    assert!(
        (0.05..1.0).contains(&coasting.velocity.z),
        "launch at idle: {} m/s",
        coasting.velocity.z
    );

    car.powertrain.release_start();
    run(&mut car, throttle, &terrain, axles, 1);
    assert!(car.powertrain.clutch > 0.0 && car.powertrain.clutch < 0.04);
    run(&mut car, throttle, &terrain, axles, 120);
    assert!(
        car.velocity.z > 5.0,
        "launch speed: {} m/s",
        car.velocity.length()
    );
}

#[test]
fn scales_traction_and_braking_with_analog_pedal_travel() {
    let (terrain, mut full, axles) = setup(0.0);
    let mut partial = full;
    let throttle = Controls {
        accelerate: 1.0,
        ..Controls::default()
    };
    run(&mut full, throttle, &terrain, axles, 120);
    run(
        &mut partial,
        Controls {
            accelerate: 0.5,
            ..throttle
        },
        &terrain,
        axles,
        120,
    );
    let speed = partial.velocity.length();
    assert!(
        speed > 2.0 && speed < full.velocity.length() * 0.8,
        "half pedal {speed:.2} m/s, full pedal {:.2} m/s",
        full.velocity.length()
    );

    full = partial;
    let brake = Controls {
        brake: 1.0,
        ..Controls::default()
    };
    run(&mut full, brake, &terrain, axles, 24);
    run(
        &mut partial,
        Controls {
            brake: 0.5,
            ..brake
        },
        &terrain,
        axles,
        24,
    );
    assert!(full.velocity.length() < partial.velocity.length());
    assert!(partial.velocity.length() < speed);
}

#[test]
fn finish_locks_all_wheels_and_holds_the_car_without_reversing() {
    let (terrain, mut car, axles) = setup(0.0);
    car.set_rolling_velocity(Vec2::Y * 20.0, axles);
    let wheel_angles = car.wheels.map(|wheel| wheel.spin);
    let lock = Controls::finish_wheel_lock();
    run(&mut car, lock, &terrain, axles, 1);
    assert_eq!(car.wheels.map(|wheel| wheel.spin_rate), [0.0; 4]);
    assert_eq!(car.wheels.map(|wheel| wheel.spin), wheel_angles);
    assert!(car.velocity.length() > 19.0);
    assert!(
        car.suspension_contacts
            .iter()
            .all(|contact| contact.tire.slip_ratio < -0.99)
    );

    run(&mut car, lock, &terrain, axles, 479);
    let stopped = car.position.xz();
    assert!(
        car.velocity.length() < 0.15,
        "{} m/s",
        car.velocity.length()
    );
    run(&mut car, lock, &terrain, axles, 120);
    assert_eq!(car.wheels.map(|wheel| wheel.spin_rate), [0.0; 4]);
    assert_eq!(car.wheels.map(|wheel| wheel.spin), wheel_angles);
    assert!(car.position.xz().distance(stopped) < 0.15);
    assert!(car.powertrain.gear() > 0);
}

#[test]
fn brakes_at_speed_on_gravel_without_erasing_the_turn_at_half_pedal() {
    let (terrain, _, base_axles) = setup(0.0);
    for detent in [None, Some(0), Some(5), Some(10)] {
        let (mut start, axles) = suspension_test_spawn(&terrain, base_axles, detent);
        // Keep the final drive used to calibrate this braking test.
        let braking_setup: CarSetup = serde_json::from_str(r#"{"gearing":-7.5}"#).unwrap();
        start.powertrain = Powertrain::new(braking_setup);
        run(&mut start, Controls::default(), &terrain, axles, 120);
        start.set_rolling_velocity(Vec2::Y * (110.0 / 3.6), axles);
        let turn = Controls {
            steer: 0.451, // About 37% rack travel at steady input.
            ..Controls::default()
        };
        let mut car = start;
        run(&mut car, turn, &terrain, axles, 24);
        let before_braking = car;
        let mut coast = before_braking;
        run(&mut coast, turn, &terrain, axles, 60);
        let braking = Controls { brake: 0.5, ..turn };
        let mut peak_front_slip = 0.0_f32;
        let mut high_slip_steps = [0; 2];
        for _ in 0..60 {
            run(&mut car, braking, &terrain, axles, 1);
            for (steps, front) in high_slip_steps
                .iter_mut()
                .zip(&car.suspension_contacts[..2])
            {
                let braking_slip = -front.tire.slip_ratio;
                peak_front_slip = peak_front_slip.max(braking_slip);
                *steps = if braking_slip > 0.30 { *steps + 1 } else { 0 };
                assert!(
                    *steps < 6,
                    "{detent:?}: sustained front slip {braking_slip:.3}"
                );
            }
        }
        assert!(
            peak_front_slip < 0.5,
            "{detent:?}: peak front slip {peak_front_slip:.3}"
        );
        let turn_angle = before_braking
            .velocity
            .angle_between(car.velocity)
            .abs()
            .to_degrees();
        let extra_deceleration = coast.velocity.length() - car.velocity.length();
        assert!(
            turn_angle > 5.0 && extra_deceleration > 0.7,
            "{turn_angle} / {extra_deceleration}"
        );

        let mut straight = start;
        run(
            &mut straight,
            Controls {
                brake: 1.0,
                ..Controls::default()
            },
            &terrain,
            axles,
            120,
        );
        let deceleration = start.velocity.length() - straight.velocity.length();
        assert!(deceleration > 6.0, "{detent:?}: {deceleration}");
    }
}

#[test]
fn exceeds_180_on_flat_gravel() {
    let (terrain, mut car, axles) = setup(0.0);
    car = car.with_setup(CarSetup::SPEED_TEST_SETUP);
    let throttle = Controls {
        accelerate: 1.0,
        ..Default::default()
    };
    run(&mut car, throttle, &terrain, axles, 20 * 120);
    let speed = car.velocity.length() * 3.6;
    println!(
        "Flat gravel after 20 s: {speed:.1} km/h in gear {}",
        car.powertrain.gear()
    );
    assert!(speed >= 180.0, "top speed at 20 seconds: {speed:.1} km/h");
    assert_eq!(car.powertrain.gear(), 6);
}

#[test]
fn reads_each_wheel_surface_on_its_own_side() {
    let (_, mut car, axles) = setup(0.0);
    let terrain = Terrain::new(CollisionMesh {
        vertices: vec![
            [-10.0, 0.0, -10.0],
            [0.0, 0.0, -10.0],
            [10.0, 0.0, -10.0],
            [-10.0, 0.0, 10.0],
            [0.0, 0.0, 10.0],
            [10.0, 0.0, 10.0],
        ],
        surfaces: [
            (13, vec![[1, 2, 4], [2, 5, 4]]),
            (21, vec![[0, 1, 3], [1, 4, 3]]),
        ]
        .into(),
    });
    car.set_rolling_velocity(vec2(0.0, 10.0), axles);
    let obstacles = Obstacles::default();
    let collider = CarCollider::single(Vec::new());
    assert!(car.step(
        Controls::default(),
        &terrain,
        obstacles.at(BillboardBasis::new(Vec3::Z)),
        &collider,
        axles
    ));
    assert_eq!(
        car.tire_contacts.map(|contact| contact.surface),
        [13, 21, 13, 21]
    );
}

#[test]
fn turns_at_speed_and_handbrake_rotates_the_rear() {
    let (terrain, mut car, axles) = setup(0.0);
    car.set_rolling_velocity(vec2(0.0, 20.0), axles);
    let mut slide = car;
    let steer = Controls {
        steer: 0.35,
        ..Default::default()
    };
    run(&mut car, steer, &terrain, axles, 72);
    run(
        &mut slide,
        Controls {
            handbrake: true,
            ..steer
        },
        &terrain,
        axles,
        72,
    );
    assert!(
        car.position.x > 0.85 && car.heading > 0.16,
        "x={:.3}, heading={:.3}",
        car.position.x,
        car.heading
    );
    assert!(slip_angle(&slide) > slip_angle(&car) + 0.15);
    assert!(slide.velocity.length() > 15.0 && slide.velocity.length() < car.velocity.length());
    assert!(slide.wheels[2].spin_rate.abs() < 1e-5);
    assert!(slide.wheels[0].spin > 0.0);
    // The inside rear can lift. The loaded rear tyre should still scrub
    // more than either front tyre while the handbrake locks the rear.
    let [fl, fr, rl, rr] = slide.tire_contacts.map(|contact| contact.slip_speed);
    assert!(rl.max(rr) > fl.max(fr), "{fl} / {fr} / {rl} / {rr}");

    let before = slide.angular_speed.y;
    println!(
        "handbrake release: {:.1}Â° slip",
        slip_angle(&slide).to_degrees()
    );
    let countersteer = Controls {
        steer: -1.0,
        ..Default::default()
    };
    for _ in 0..66 {
        run(&mut slide, countersteer, &terrain, axles, 1);
        if slide.angular_speed.y < 0.2 {
            break;
        }
    }
    assert!(
        slide.angular_speed.y.abs() < before * 0.6,
        "yaw {:.2} to {:.2} rad/s, slip {:.1}Â°",
        before,
        slide.angular_speed.y,
        slip_angle(&slide).to_degrees()
    );
    assert!(slide.wheels[2].spin > 0.0);

    run(&mut slide, Controls::default(), &terrain, axles, 108);
    let slip = slip_angle(&slide).to_degrees();
    let speed = slide.velocity.length() * 3.6;
    println!("after recovery: {slip:.1}Â° slip, {speed:.1} km/h");
    assert!(
        slip < 15.0 && speed > 18.0,
        "after recovery: {slip:.1}Â° slip, {speed:.1} km/h"
    );
}

#[test]
fn a_broadside_slide_sheds_speed_faster_on_grass_than_gravel() {
    let initial = vec2(18.0, 0.6);
    let coast = |surface| {
        let (terrain, mut car, axles) = setup_on_surface(0.0, surface);
        run(&mut car, Controls::default(), &terrain, axles, 120);
        car.set_rolling_velocity(initial, axles);
        run(&mut car, Controls::default(), &terrain, axles, 12);
        println!(
            "Surface {surface}: {:.1} km/h, {:.1}Â° slip after 0.1 s",
            car.velocity.length() * 3.6,
            slip_angle(&car).to_degrees()
        );
        car
    };
    let gravel = coast(13);
    let grass = coast(21);
    assert!(gravel.velocity.length() < initial.length());
    assert!(grass.velocity.length() + 0.5 < gravel.velocity.length());
    assert!(gravel.velocity.x > 0.0 && grass.velocity.x > 0.0);
}

#[test]
fn holds_a_fast_turn_under_throttle() {
    let (terrain, _, base_axles) = setup(0.0);
    for detent in [None, Some(0), Some(5), Some(10)] {
        let (mut car, axles) = suspension_test_spawn(&terrain, base_axles, detent);
        car.set_rolling_velocity(vec2(0.0, 24.0), axles);
        let turn = Controls {
            accelerate: 1.0,
            steer: 0.155, // About 11% rack travel at steady input.
            ..Default::default()
        };
        run(&mut car, turn, &terrain, axles, 180);
        let slip = slip_angle(&car).to_degrees();
        println!(
            "fast turn: {slip:.1}Â° slip, {:.2} m lateral displacement",
            car.position.x
        );
        // A partial steering input should still trace a fast turn on line.
        assert!(
            slip < 12.0 && car.position.x > 6.0,
            "fast turn: {slip:.1}Â° slip, {:.2} m lateral displacement",
            car.position.x
        );
    }
}

#[test]
fn steering_assist_moves_the_position_target_and_preserves_full_lock() {
    let (terrain, initial, axles) = setup(0.0);
    let released = Controls {
        steering_assist: true,
        ..Controls::default()
    };
    for side in [-1.0, 1.0] {
        let mut straight = initial;
        straight.velocity = vec3(0.0, 0.0, 15.0);
        for _ in 0..40 {
            let expected = steering_alignment_bias(
                0.0,
                straight.velocity.length(),
                straight.steering_road_torque,
                straight.steering_bias,
            );
            run(&mut straight, released, &terrain, axles, 1);
            assert_eq!(straight.steering, expected);
        }

        let light_input = Controls {
            steer: side * 0.25,
            ..released
        };
        let mut stock = straight;
        run(
            &mut stock,
            Controls {
                steering_assist: false,
                ..light_input
            },
            &terrain,
            axles,
            1,
        );
        straight.steering_road_torque = -side * 500.0;
        let previous_bias = straight.steering_bias;
        run(&mut straight, light_input, &terrain, axles, 1);
        assert!(straight.steering_bias * side > -STEERING_ASSIST_LIMIT);
        assert!((straight.steering_bias - previous_bias) * side < 0.0);
        assert!((stock.steering - straight.steering) * side > 0.001);
        run(&mut straight, released, &terrain, axles, 84);
        assert!(straight.steering.abs() <= STEERING_ASSIST_LIMIT);

        for lateral_speed in [0.7, 5.0] {
            let mut sliding = initial;
            sliding.velocity = vec3(side * lateral_speed, 0.0, 15.0);
            for wheel in &mut sliding.wheels {
                wheel.spin_rate = 15.0 / tarmac_hard::RADIUS;
            }
            run(&mut sliding, released, &terrain, axles, 25);
            assert!(
                sliding.steering.abs() <= STEERING_ASSIST_LIMIT,
                "side={side}, lateral speed={lateral_speed}, steering={}, road torque={}",
                sliding.steering,
                sliding.steering_road_torque,
            );
            let mut free = sliding;
            let mut restrained = sliding;
            run(&mut free, released, &terrain, axles, 1);
            run(
                &mut restrained,
                Controls {
                    steer: -side * 0.25,
                    ..released
                },
                &terrain,
                axles,
                1,
            );
            assert!((free.steering - restrained.steering) * side > 0.01);
            run(
                &mut sliding,
                Controls {
                    steer: -side,
                    ..released
                },
                &terrain,
                axles,
                90,
            );
            assert!((sliding.steering + side * STEERING_LOCK).abs() < 0.001);
            assert_eq!(sliding.steering_bias, 0.0);
            run(&mut sliding, released, &terrain, axles, 84);
            assert!(
                sliding.steering.abs() < STEERING_ASSIST_LIMIT + 0.01,
                "release at {}",
                sliding.velocity.length()
            );
        }
    }
}

#[test]
fn steering_assist_caps_the_offset_and_leaves_room_at_the_stops() {
    for side in [-1.0, 1.0] {
        let road_torque = 500.0 * side;
        assert_eq!(
            steering_alignment_bias(0.0, 0.0, road_torque, side * STEERING_ASSIST_LIMIT),
            0.0
        );
        for target in [-0.4_f32, 0.0, 0.4] {
            let remaining_travel = STEERING_LOCK - target.abs();
            assert_eq!(
                steering_alignment_bias(target, 30.0, road_torque, side * STEERING_ASSIST_LIMIT),
                side * STEERING_ASSIST_LIMIT.min(remaining_travel)
            );
            assert_eq!(
                steering_alignment_bias(
                    target,
                    30.0,
                    side * STEERING_ASSIST_FULL_TORQUE_NM / 2.0,
                    side * (STEERING_ASSIST_LIMIT / 2.0).min(remaining_travel),
                ),
                side * (STEERING_ASSIST_LIMIT / 2.0).min(remaining_travel)
            );
        }
        for stop in [-STEERING_LOCK, STEERING_LOCK] {
            assert_eq!(
                steering_alignment_bias(stop, 30.0, road_torque, side * STEERING_ASSIST_LIMIT),
                0.0
            );
        }
    }
}

#[test]
fn steering_smoothing_preserves_linear_response_and_full_travel_at_any_speed() {
    let (terrain, spawn, axles) = setup(0.0);
    for speed in [0.0, 20.0, 100.0, 160.0] {
        let mut car = spawn;
        car.set_rolling_velocity(Vec2::Y * (speed / 3.6), axles);
        for steer in [1.0, -0.5, 0.25, 0.0, -1.0] {
            let controls = Controls { steer, ..Controls::default() };
            let target = steer * STEERING_LOCK;
            let previous = car.steering;
            run(&mut car, controls, &terrain, axles, 1);
            let expected = previous.lerp(target, STEP / (0.060 + STEP));
            assert!((car.steering - expected).abs() < 1e-6);
            run(&mut car, controls, &terrain, axles, 100);
            assert_eq!(car.steering, target);
            assert_eq!(car.rack_mm, axles.rack_displacement(car.steering) * 1000.0);
        }
    }
}

#[test]
fn firmer_steering_improves_turn_in_on_both_206_kits() {
    for (surface, settings) in [
        (super::super::terrain::ASPHALT, CarSetup::france()),
        (13, CarSetup::default()),
    ] {
        let (terrain, _, base) = setup_on_surface(0.0, surface);
        let ground = terrain.ground(Vec2::ZERO, 0.0).unwrap();
        let corner = |compliance| {
            let mut axles = base;
            axles.chassis.steering_compliance_scale = compliance;
            axles.tune_suspension(settings);
            let mut car = Car::at_start(Vec3::ZERO, 0.0, ground, axles).with_setup(settings);
            car.set_rolling_velocity(Vec2::Y * (85.0 / 3.6), axles);
            run(
                &mut car,
                Controls {
                    steer: 0.12,
                    steering_assist: true,
                    ..Controls::default()
                },
                &terrain,
                axles,
                96,
            );
            car
        };
        let reference = corner(None);
        let firmer = corner(Some(0.80));
        assert_eq!(firmer.steering_command, reference.steering_command);
        assert!(firmer.steering.abs() > reference.steering.abs());
        assert!(firmer.velocity.x > reference.velocity.x * 1.1);
        assert!(firmer.wheels.iter().all(|wheel| wheel.normalized_slip < 1.0));
    }
}

#[test]
fn setup_changes_steering_response_time() {
    let (terrain, spawn, axles) = setup(0.0);
    let controls = Controls { steer: 1.0, ..Controls::default() };
    let mut previous = 0.0;
    for detent in 0..=Adjustment::Steering.last_position() {
        let mut setup = CarSetup::default();
        setup.set_position(Adjustment::Steering, detent);
        let mut car = spawn.with_setup(setup);
        run(&mut car, controls, &terrain, axles, 1);
        assert!(car.steering > previous && car.steering < STEERING_LOCK);
        previous = car.steering;
        run(&mut car, controls, &terrain, axles, 180);
        assert_eq!(car.steering, STEERING_LOCK);
    }
}

#[test]
fn full_steering_turns_the_velocity_on_loose_ground() {
    const TURN_STEPS: usize = 96;
    for surface in [13, 48] {
        let (terrain, mut spawn, axles) = setup_on_surface(0.0, surface);
        run(&mut spawn, Controls::default(), &terrain, axles, 120);
        for speed in [85.0, 110.0] {
            let after = |steer| {
                let mut car = spawn;
                car.set_rolling_velocity(Vec2::Y * (speed / 3.6), axles);
                run(
                    &mut car,
                    Controls {
                        steer,
                        ..Controls::default()
                    },
                    &terrain,
                    axles,
                    TURN_STEPS,
                );
                (
                    car.steering,
                    car.velocity.x.atan2(car.velocity.z).to_degrees(),
                )
            };
            let [partial, full] = [0.417, 1.0].map(after);
            assert!((full.0 - STEERING_LOCK).abs() < 0.001 * STEERING_LOCK);
            assert!(
                full.1 > 7.0 && partial.1 > 5.0,
                "surface {surface} at {speed} km/h: {partial:?} / {full:?}"
            );
        }
    }
}

#[test]
fn steering_changes_the_angle_of_an_established_slide_under_power() {
    let (terrain, mut spawn, axles) = setup(0.0);
    run(&mut spawn, Controls::default(), &terrain, axles, 120);

    for direction in [-1.0, 1.0] {
        let mut slide = spawn;
        slide.heading = direction * 26.0_f32.to_radians();
        slide.angular_speed.y = direction * 0.12;
        slide.set_rolling_velocity(Vec2::Y * (106.0 / 3.6), axles);
        slide.powertrain.engine.boost = 1.0;

        let drift_angle =
            |car: &Car| -direction * car.horizontal_velocity().angle_between(car.forward()).to_degrees();
        let after = |steer| {
            let mut car = slide;
            run(
                &mut car,
                Controls {
                    steer: direction * steer,
                    accelerate: 1.0,
                    shift: Some(0),
                    ..Controls::default()
                },
                &terrain,
                axles,
                72,
            );
            drift_angle(&car)
        };
        let initial = drift_angle(&slide);
        let [counter, neutral, partial, full] = [-0.451, 0.0, 0.531, 1.0].map(after);
        assert!(
            counter.abs() < initial - 5.0
                && counter < neutral
                && neutral < partial
                && full > neutral + 3.0,
            "{initial:.1}Â° to {counter:.1}Â°, {neutral:.1}Â°, {partial:.1}Â°, {full:.1}Â°"
        );
    }
}

#[test]
fn applies_balanced_downforce_perpendicular_to_airflow() {
    let (terrain, mut start, axles) = setup(0.0);
    start.position.y += 2.0;

    let step = |mut car| {
        run(&mut car, Controls::default(), &terrain, axles, 1);
        assert!(
            car.suspension_contacts
                .iter()
                .all(|wheel| wheel.tire_load == 0.0)
        );
        car
    };
    let stopped = step(start);
    assert_eq!(stopped.aero_loads, [0.0, 0.0]);
    for (speed, scale) in [(150.0 / 3.6, 1.0_f32), (75.0 / 3.6, 0.25_f32)] {
        let [front_load, rear_load] = axles.chassis.aero_n_at_150_kmh.map(|load| load * scale);
        let moving = step(Car {
            velocity: Vec3::Z * speed,
            ..start
        });
        assert!((moving.aero_loads[0] - front_load).abs() < 0.001);
        assert!((moving.aero_loads[1] - rear_load).abs() < 0.001);
        let half_wing = step(Car {
            velocity: Vec3::Z * speed,
            damage: DamageEffects {
                aero_rear_scale: 0.5,
                ..DamageEffects::NONE
            },
            ..start
        });
        assert!((half_wing.aero_loads[0] - front_load).abs() < 0.001);
        assert!((half_wing.aero_loads[1] - rear_load * 0.5).abs() < 0.001);
        let no_wing = step(Car {
            velocity: Vec3::Z * speed,
            damage: DamageEffects {
                aero_rear_scale: 0.0,
                ..DamageEffects::NONE
            },
            ..start
        });
        assert!((no_wing.aero_loads[0] - front_load).abs() < 0.001);
        assert!(no_wing.aero_loads[1].abs() < 0.001);
        let expected_drag = 0.5 * AIR_DENSITY_KG_M3 * axles.chassis.drag_area_m2() * speed * speed;
        let expected_dv_z = -expected_drag / MASS * STEP;
        let d_vel = moving.velocity - stopped.velocity - Vec3::Z * speed;
        let d_omega = moving.angular_speed - stopped.angular_speed;
        let mut total_dp = d_vel * MASS;
        for (i, strut) in axles.wheels.iter().enumerate() {
            let jac = strut.jacobian(start.wheels[i].travel, start.steering);
            let d_wheel_speed = moving.wheels[i].speed - stopped.wheels[i].speed;
            total_dp += jac.hub * (d_wheel_speed * strut.setup.unsprung_mass);
        }
        assert!(
            d_vel.x.abs() < 1e-4,
            "straight-line aero should add no lateral force: {}",
            d_vel.x
        );
        assert!(
            (total_dp.z / STEP + expected_drag).abs() < 0.5,
            "expected total drag {:.3} N, got {:.3} N (chassis dv_z={:.6}, expected {expected_dv_z:.6})",
            -expected_drag,
            total_dp.z / STEP,
            d_vel.z
        );
        let extra_force = total_dp.y / STEP;
        assert!(
            (extra_force + front_load + rear_load).abs() < 0.5,
            "total vertical aero force {extra_force:.3} N vs expected {:.3} N",
            -(front_load + rear_load)
        );
        // Exact angular impulse conservation about the center of mass:
        // I * d_omega + sum(m_i * hub_arm x (dv_c + j_hub * d_wheel_speed)) == torque_ext * STEP.
        let mut total_d_ang_mom_x = CHASSIS_INERTIA.x * d_omega.x;
        for (i, strut) in axles.wheels.iter().enumerate() {
            let jac = strut.jacobian(start.wheels[i].travel, start.steering);
            let hub_arm = strut.hub
                + strut.pose(start.wheels[i].travel, start.steering).offset
                - axles.center_of_mass;
            let d_wheel_speed = moving.wheels[i].speed - stopped.wheels[i].speed;
            total_d_ang_mom_x += hub_arm
                .cross((d_vel + jac.hub * d_wheel_speed) * strut.setup.unsprung_mass)
                .x;
        }
        let expected_torque_ext_x = ((axles.axle_z[0] - axles.center_of_mass.z) * front_load
            + (axles.axle_z[1] - axles.center_of_mass.z) * rear_load)
            * STEP;
        assert!(
            (total_d_ang_mom_x - expected_torque_ext_x).abs() < 0.05,
            "pitch angular impulse {} vs expected {expected_torque_ext_x}",
            total_d_ang_mom_x
        );
    }

    start.pitch = 0.17;
    start.roll = -0.20;
    let still = step(start);
    let airflow = vec3(9.0, -4.0, 32.0);
    let tilted = step(Car {
        velocity: airflow,
        ..start
    });
    let body_rotation = start.rotation();
    let dv = tilted.velocity - airflow - still.velocity;
    let mut aero_impulse = dv * MASS;
    for (i, strut) in axles.wheels.iter().enumerate() {
        let jac = strut.jacobian(start.wheels[i].travel, start.steering);
        let j_hub = body_rotation * jac.hub;
        let d_wheel_speed = tilted.wheels[i].speed - still.wheels[i].speed;
        aero_impulse += j_hub * (d_wheel_speed * strut.setup.unsprung_mass);
    }
    let airflow_dir = airflow.normalize();
    let expected_drag_impulse =
        -0.5 * AIR_DENSITY_KG_M3 * axles.chassis.drag_area_m2() * airflow.length_squared() * STEP;
    let drag_component = aero_impulse.dot(airflow_dir);
    assert!(
        (drag_component - expected_drag_impulse).abs() < 0.02,
        "drag impulse {drag_component:.4} vs expected {expected_drag_impulse:.4}"
    );
    let downforce_impulse = aero_impulse - airflow_dir * drag_component;
    assert!(downforce_impulse.y < 0.0);
    assert!(downforce_impulse.dot(airflow_dir).abs() < 0.003);
}

#[test]
fn applies_quadratic_aero_drag_for_intact_cars() {
    let (terrain, mut start, base_axles) = setup(0.0);
    start.position.y += 2.0;

    let read_drag_area = |json: &str| -> f32 {
        let value: serde_json::Value = serde_json::from_str(json).unwrap();
        value["chassis"]["drag_area_m2"]
            .as_f64()
            .expect("missing drag_area_m2") as f32
    };
    let cases = [
        ("206", base_axles.chassis.drag_area_m2()),
        ("stratos", read_drag_area(include_str!("../../../cars/stratos/car.json"))),
        ("mini", read_drag_area(include_str!("../../../cars/mini/car.json"))),
    ];
    assert!((cases[0].1 - 0.82).abs() < 1e-6);
    assert!((cases[1].1 - 0.62).abs() < 1e-6);
    assert!((cases[2].1 - 0.85).abs() < 1e-6);

    for (name, drag_area) in cases {
        let mut axles = base_axles;
        axles.chassis.drag_area_m2 = Some(drag_area);
        axles.chassis.aero_n_at_150_kmh = [0.0, 0.0];
        let mut stopped = start;
        run(&mut stopped, Controls::default(), &terrain, axles, 1);

        let mut fast = Car {
            velocity: Vec3::Z * (150.0 / 3.6),
            ..start
        };
        run(&mut fast, Controls::default(), &terrain, axles, 1);
        let drag_150 = {
            let mut dp_z = (fast.velocity.z - 150.0 / 3.6 - stopped.velocity.z) * MASS;
            for (i, strut) in axles.wheels.iter().enumerate() {
                let jac = strut.jacobian(start.wheels[i].travel, start.steering);
                dp_z += jac.hub.z
                    * (fast.wheels[i].speed - stopped.wheels[i].speed)
                    * strut.setup.unsprung_mass;
            }
            -dp_z / STEP
        };
        let expected_150 = 0.5 * AIR_DENSITY_KG_M3 * drag_area * (150.0 / 3.6_f32).powi(2);
        assert!(
            (drag_150 - expected_150).abs() < 0.5,
            "{name}: drag@150 {drag_150:.2} N vs expected {expected_150:.2} N"
        );

        let mut half = Car {
            velocity: Vec3::Z * (75.0 / 3.6),
            ..start
        };
        run(&mut half, Controls::default(), &terrain, axles, 1);
        let drag_75 = {
            let mut dp_z = (half.velocity.z - 75.0 / 3.6 - stopped.velocity.z) * MASS;
            for (i, strut) in axles.wheels.iter().enumerate() {
                let jac = strut.jacobian(start.wheels[i].travel, start.steering);
                dp_z += jac.hub.z
                    * (half.wheels[i].speed - stopped.wheels[i].speed)
                    * strut.setup.unsprung_mass;
            }
            -dp_z / STEP
        };
        assert!(
            (drag_75 - expected_150 * 0.25).abs() < 0.5,
            "{name}: drag@75 {drag_75:.2} N vs expected {:.2} N",
            expected_150 * 0.25
        );
    }

    // Damage extra drag adds on top of base aerodynamic drag.
    let mut base_car = Car {
        velocity: Vec3::Z * (150.0 / 3.6),
        ..start
    };
    let mut damaged_car = Car {
        damage: DamageEffects {
            aero_drag_extra: 0.45,
            ..DamageEffects::NONE
        },
        ..base_car
    };
    run(&mut base_car, Controls::default(), &terrain, base_axles, 1);
    run(&mut damaged_car, Controls::default(), &terrain, base_axles, 1);
    let extra_drag = (base_car.velocity.z - damaged_car.velocity.z) * MASS / STEP;
    let expected_extra = 0.35 * 0.45 * (150.0 / 3.6_f32).powi(2);
    assert!(
        (extra_drag - expected_extra).abs() < 0.5,
        "extra damage drag {extra_drag:.2} N vs expected {expected_extra:.2} N"
    );
}

#[test]
fn aero_drag_decelerates_high_speed_coasting() {
    let (terrain, start, base_axles) = setup(0.0);
    let initial_speed = 160.0 / 3.6;
    let steps = 240; // 2 seconds at 120 Hz

    let mut with_drag_axles = base_axles;
    with_drag_axles.chassis.drag_area_m2 = Some(0.82);
    let mut with_drag = start;
    with_drag.set_rolling_velocity(vec2(0.0, initial_speed), with_drag_axles);
    run(&mut with_drag, Controls::default(), &terrain, with_drag_axles, steps);

    let mut no_drag_axles = base_axles;
    no_drag_axles.chassis.drag_area_m2 = Some(0.0);
    let mut no_drag = start;
    no_drag.set_rolling_velocity(vec2(0.0, initial_speed), no_drag_axles);
    run(&mut no_drag, Controls::default(), &terrain, no_drag_axles, steps);

    let v_drag = with_drag.horizontal_speed();
    let v_none = no_drag.horizontal_speed();
    assert!(
        v_drag < v_none - 1.0,
        "expected drag coasting speed {v_drag:.2} m/s to be well below no-drag {v_none:.2} m/s"
    );
}

#[test]
fn downforce_vanishes_in_reverse_and_sideways_drift() {
    let (terrain, mut start, axles) = setup(0.0);
    start.position.y += 2.0;
    let speed = 150.0 / 3.6;
    let [front_load, rear_load] = axles.chassis.aero_n_at_150_kmh;

    let step = |vel: Vec3| {
        let mut car = Car {
            velocity: vel,
            ..start
        };
        run(&mut car, Controls::default(), &terrain, axles, 1);
        car.aero_loads
    };

    let fwd = step(Vec3::Z * speed);
    assert!((fwd[0] - front_load).abs() < 0.01);
    assert!((fwd[1] - rear_load).abs() < 0.01);

    let rev = step(-Vec3::Z * speed);
    assert_eq!(rev, [0.0, 0.0], "reverse should produce zero downforce");

    let side_l = step(Vec3::X * speed);
    let side_r = step(-Vec3::X * speed);
    assert!(side_l[0] < 1e-4 && side_l[1] < 1e-4, "90° drift left: {side_l:?}");
    assert!(side_r[0] < 1e-4 && side_r[1] < 1e-4, "90° drift right: {side_r:?}");

    let drift_45 = step(vec3(speed, 0.0, speed).normalize() * speed);
    assert!(
        (drift_45[0] - front_load * 0.5).abs() < 0.1
            && (drift_45[1] - rear_load * 0.5).abs() < 0.1,
        "45° drift should halve downforce (cos²45° = 0.5): {drift_45:?}"
    );
}

#[test]
fn settles_after_an_airborne_drop_without_support_or_traction_in_the_air() {
    let (terrain, mut car, axles) = setup(0.0);
    car.position.y += 0.6;
    let throttle = Controls {
        accelerate: 1.0,
        ..Default::default()
    };
    run(&mut car, throttle, &terrain, axles, 15);
    assert!(
        car.horizontal_speed() < 0.05,
        "airborne horizontal speed {} m/s",
        car.horizontal_speed()
    );
    assert!(car.velocity.y < -1.0);
    assert!(car.wheels.iter().all(|wheel| wheel.travel < -0.04));
    let mut maximum_bump = 0.0_f32;
    let mut minimum_height = car.position.y;
    for _ in 0..360 {
        run(&mut car, Controls::default(), &terrain, axles, 1);
        maximum_bump = maximum_bump.max(car.wheels[0].travel);
        minimum_height = minimum_height.min(car.position.y);
    }
    assert!(
        maximum_bump > 0.07 && maximum_bump <= axles.wheels[0].setup.bump,
        "{maximum_bump}"
    );
    assert!(
        minimum_height > axles.ride_height - 0.22,
        "{minimum_height}"
    );
    assert!(
        (car.position.y - axles.ride_height).abs() < 0.015,
        "{}",
        car.position.y
    );
    assert!(car.velocity.y.abs() < 0.015);
}

#[test]
fn limits_rebound_after_a_hard_landing() {
    let (terrain, _, base_axles) = setup(0.0);
    for detent in [None, Some(0), Some(5), Some(10)] {
        let (mut car, axles) = suspension_test_spawn(&terrain, base_axles, detent);
        car.position.y += 0.50;
        car.velocity.y = -4.5;
        car.set_rolling_velocity(Vec2::Y * 32.0, axles);
        let mut rebound: f32 = 0.0;
        let mut peak_stop: f32 = 0.0;
        for _ in 0..120 {
            run(&mut car, Controls::default(), &terrain, axles, 1);
            rebound = rebound.max(car.velocity.y);
            let stop_load = car
                .suspension_contacts
                .iter()
                .map(|wheel| wheel.stop_force)
                .sum();
            peak_stop = peak_stop.max(stop_load);
        }
        println!("{detent:?} landing: rebound {rebound:.3}, peak stop {peak_stop:.0}");
        assert!(
            peak_stop < 97_000.0,
            "{detent:?}: bump stop load {peak_stop:.0} N"
        );
        assert!(
            rebound < 2.88,
            "{detent:?}: landing rebound {rebound:.3} m/s"
        );
    }
}

#[test]
fn catches_the_shell_on_either_side_the_roof_and_both_bumpers() {
    let (terrain, spawn, axles) = setup(0.0);
    let collider = CarCollider::single(
        [-2.0, 2.0]
            .into_iter()
            .flat_map(|z| {
                let a = vec3(-1.0, -0.58, z);
                let b = vec3(1.0, -0.58, z);
                let c = vec3(1.0, 0.67, z);
                let d = vec3(-1.0, 0.67, z);
                [[a, b, c], [a, c, d]]
            })
            .collect(),
    );
    let world = Obstacles::default();
    let nearby = world.at(BillboardBasis::new(Vec3::Z));
    let right_angle = std::f32::consts::FRAC_PI_2;
    for (pitch, roll) in [
        (0.0, right_angle),
        (0.0, -right_angle),
        (0.0, 2.0 * right_angle),
        (right_angle, 0.0),
        (-right_angle, 0.0),
    ] {
        let mut car = Car {
            pitch,
            roll,
            velocity: vec3(0.0, -5.0, 0.0),
            ..spawn
        };
        let clearance = |car: &Car| {
            collider
                .body_points()
                .iter()
                .fold(f32::INFINITY, |min, &point| {
                    min.min(car.position.y + (car.rotation() * point).y)
                })
        };
        car.position.y += 0.02 - clearance(&car);
        assert!(car.step(Controls::default(), &terrain, nearby, &collider, axles));
        assert!(car.body_contact.load > 0.0, "pitch {pitch}, roll {roll}");
        assert!(car.impacts.ground.strength > 0.80);
        assert!(clearance(&car) > -0.003, "clearance {}", clearance(&car));
        assert!(car.velocity.y < 0.5, "rebound {}", car.velocity.y);
        assert!(
            car.suspension_contacts
                .iter()
                .all(|wheel| wheel.tire_load < 0.01)
        );
        if roll > right_angle {
            for _ in 0..240 {
                assert!(car.step(Controls::default(), &terrain, nearby, &collider, axles));
            }
            assert!(clearance(&car) > -0.003);
            assert!(car.velocity.y.abs() < 0.05);
            assert!(car.impacts.ground.strength < 0.80);
            assert!(
                (car.rotation() * Vec3::Y).y < -0.99,
                "pitch {} roll {} pos {} load {} omega {}",
                car.pitch.to_degrees(),
                car.roll.to_degrees(),
                car.position,
                car.body_contact.load,
                car.angular_speed,
            );
        }
    }
}

#[test]
fn a_buried_wheel_hub_cannot_push_the_car_out_of_the_ground() {
    let (terrain, mut car, axles) = setup(0.0);
    car.position.y = 0.1;
    assert!(
        axles
            .wheels
            .iter()
            .all(|wheel| car.position.y + wheel.hub.y < 0.0)
    );
    run(&mut car, Controls::default(), &terrain, axles, 1);
    assert!(
        car.suspension_contacts
            .iter()
            .all(|wheel| wheel.tire_load == 0.0)
    );
}

#[test]
fn tire_load_fades_smoothly_near_zero_hub_distance_and_stays_bounded() {
    let (terrain, base_car, axles) = setup(0.0);
    let hub_y = axles.wheels[0].hub.y;
    let radius = axles.wheels[0].free_radius;
    let load_at_distance = |dist: f32| {
        let mut car = base_car;
        car.position.y = dist - hub_y;
        car.wheels.iter_mut().for_each(|w| w.travel = 0.0);
        run(&mut car, Controls::default(), &terrain, axles, 1);
        car.suspension_contacts[0].tire_load
    };

    let load_buried = load_at_distance(-0.02);
    let load_zero = load_at_distance(0.0);
    let load_tiny = load_at_distance(0.002);
    let load_mid = load_at_distance(0.10 * radius);
    let load_full = load_at_distance(0.25 * radius);

    assert_eq!(load_buried, 0.0);
    assert_eq!(load_zero, 0.0);
    assert!(load_tiny.is_finite() && load_tiny >= 0.0 && load_tiny < load_mid);
    assert!(load_mid.is_finite() && load_mid < load_full);
    assert!(load_full.is_finite() && load_full > 0.0);
    assert!(load_tiny < 500.0, "tiny distance load spiked: {load_tiny}");
}

#[test]
fn carcass_static_deflection_reflects_tire_type_and_vehicle_mass() {
    let (_, _, wrc_axles) = setup(0.0);
    let wrc_dry_r = wrc_axles.wheels[0].static_radius_for(Tires::DryTarmac);
    let wrc_gravel_r = wrc_axles.wheels[0].static_radius_for(Tires::DryGravel);
    let wrc_snow_r = wrc_axles.wheels[0].static_radius_for(Tires::Snow);

    // Softer sidewalls compress more under the same static load.
    assert!(wrc_dry_r > wrc_gravel_r, "dry={wrc_dry_r}, gravel={wrc_gravel_r}");
    assert!(wrc_gravel_r > wrc_snow_r, "gravel={wrc_gravel_r}, snow={wrc_snow_r}");

    // Lighter car (Mini-like) has a proportionally lower tire reference load.
    let mut mini_chassis = crate::drive::suspension::ChassisSpec::default();
    mini_chassis.mass_kg = 690.0;
    let wrc_ref = wrc_axles.chassis.tire_reference_load();
    let mini_ref = mini_chassis.tire_reference_load();
    assert!((wrc_ref - tarmac_hard::REFERENCE_LOAD).abs() < 1e-3);
    assert!(mini_ref < wrc_ref * 0.65);
}

#[test]
fn loads_the_front_under_braking_and_the_outside_wheels_when_cornering() {
    let (terrain, mut car, axles) = setup(0.0);
    car = with_original_gearing(car);
    car.set_rolling_velocity(Vec2::Y * 20.0, axles);
    let mut turning = car;
    let mut coasting = car;
    run(&mut coasting, Controls::default(), &terrain, axles, 35);
    run(
        &mut car,
        Controls {
            brake: 1.0,
            ..Default::default()
        },
        &terrain,
        axles,
        35,
    );
    assert!(car.pitch - coasting.pitch > 0.01, "{}", car.pitch);
    assert!(car.wheels[0].travel - coasting.wheels[0].travel > 0.01);
    assert!(coasting.wheels[2].travel - car.wheels[2].travel > 0.01);
    run(
        &mut turning,
        Controls {
            steer: 0.35,
            ..Default::default()
        },
        &terrain,
        axles,
        55,
    );
    assert!(turning.roll > 0.02, "{}", turning.roll);
    for (inside, outside) in [(0, 1), (2, 3)] {
        let travel_diff = turning.wheels[outside].travel - turning.wheels[inside].travel;
        let load_diff = turning.suspension_contacts[outside].tire_load
            - turning.suspension_contacts[inside].tire_load;
        assert!(
            travel_diff > 0.0 && load_diff > 0.0,
            "{travel_diff} m / {load_diff} N"
        );
    }
}

#[test]
#[ignore = "requiert les donnÃ©es de lâ€™installation PC"]
fn transfers_load_across_drivetrains_and_surfaces() -> crate::Result<()> {
    use super::super::vehicle::Package;

    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let (_, _, mut axles_206) = setup(0.0);
    let stock = CarSetup::default();
    axles_206.apply_suspension_setup(stock);
    let mut cars = vec![("206", axles_206, stock, Powertrain::new(stock))];
    for id in ["mini", "stratos"] {
        let package = Package::load(&game, id)?;
        let (geometry, _) = package.model()?;
        let mut axles = geometry.axles;
        let setup = CarSetup::with_tires(package.vehicle.tires);
        axles.apply_suspension_setup(setup);
        cars.push((id, axles, setup, package.vehicle.powertrain(setup)));
    }

    // Compare the hard-ground contact with gravel, earth, grass and the mixed shoulder.
    for surface in [0, 13, 26, 22, 48] {
        let (terrain, _, _) = setup_on_surface(0.0, surface);
        let ground = terrain.ground(Vec2::ZERO, 0.0).unwrap();
        for &(id, axles, setup, powertrain) in &cars {
            let mut start =
                Car::at_start(Vec3::ZERO, 0.0, ground, axles).with_sdk_setup(setup, powertrain);
            run(&mut start, Controls::default(), &terrain, axles, 120);
            let loads = |car: Car| car.suspension_contacts.map(|contact| contact.tire_load);
            let static_load = loads(start);
            start.set_rolling_velocity(Vec2::Y * 18.0, axles);
            let mut braking = start;
            run(
                &mut braking,
                Controls {
                    brake: 0.5,
                    ..Controls::default()
                },
                &terrain,
                axles,
                36,
            );
            let [fl, fr, rl, rr] = loads(braking);
            let scenario = || format!("{id}, surface {surface}");
            assert!(braking.velocity.length() < 17.7, "{}", scenario());
            assert!(fl + fr > static_load[0] + static_load[1], "{}", scenario());
            assert!(rl + rr < static_load[2] + static_load[3], "{}", scenario());

            for steer in [-0.2, 0.2] {
                let mut cornering = start;
                run(
                    &mut cornering,
                    Controls {
                        steer,
                        ..Controls::default()
                    },
                    &terrain,
                    axles,
                    36,
                );
                let [fl, fr, rl, rr] = loads(cornering);
                assert!(cornering.velocity.x * steer > 0.1, "{}", scenario());
                assert!(((fr + rr) - (fl + rl)) * steer > 0.0, "{}", scenario());
            }
        }
    }
    Ok(())
}

#[test]
fn each_wheel_follows_its_own_side_of_a_bump() {
    let (_, mut car, axles) = setup(0.0);
    let rows = [
        (-10.0, 0.0),
        (2.0, 0.0),
        (2.6, 0.10),
        (3.2, 0.0),
        (10.0, 0.0),
    ];
    let vertices = rows
        .into_iter()
        .flat_map(|(z, h)| [[-5.0, 0.0, z], [0.0, 0.0, z], [1.0, h, z], [5.0, h, z]])
        .collect();
    let mut faces = Vec::new();
    for row in 0..(rows.len() - 1) {
        for col in 0..3 {
            let a = row * 4 + col;
            faces.extend([[a, a + 1, a + 4], [a + 4, a + 1, a + 5]]);
        }
    }
    let terrain = Terrain::new(CollisionMesh {
        vertices,
        surfaces: [(13, faces)].into(),
    });
    car.set_rolling_velocity(Vec2::Y * 8.0, axles);
    run(&mut car, Controls::default(), &terrain, axles, 22);
    let [fl, fr, rl, rr] = car.wheels.map(|wheel| wheel.travel);
    assert!(
        fl > 0.04 && fl - fr > 0.04 && fl - rl > 0.04 && fl - rr > 0.04,
        "{fl} / {fr} / {rl} / {rr}"
    );
}

#[test]
fn controls_rebound_over_sharp_bumps() {
    let (_, _, base_axles) = setup(0.0);
    let rows = [
        (-10.0, 0.0),
        (4.0, 0.0),
        (4.45, 0.14),
        (5.0, 0.0),
        (7.0, 0.0),
        (7.45, 0.14),
        (8.0, 0.0),
        (100.0, 0.0),
    ];
    let faces = (0..rows.len() - 1)
        .flat_map(|row| {
            let a = row * 2;
            [[a, a + 1, a + 2], [a + 2, a + 1, a + 3]]
        })
        .collect();
    let terrain = Terrain::new(CollisionMesh {
        vertices: rows
            .into_iter()
            .flat_map(|(z, height)| [[-5.0, height, z], [5.0, height, z]])
            .collect(),
        surfaces: [(13, faces)].into(),
    });
    for (detent, rise_limit) in [
        (None, 0.15),
        (Some(0), 0.15),
        (Some(5), 0.15),
        (Some(10), 0.19),
    ] {
        let (start, axles) = suspension_test_spawn(&terrain, base_axles, detent);
        let mut car = with_original_gearing(start);
        car.set_rolling_velocity(Vec2::Y * 18.0, axles);
        let mut peak_height: f32 = 0.0;
        let mut rebound_speed: f32 = 0.0;
        for _ in 0..160 {
            run(&mut car, Controls::default(), &terrain, axles, 1);
            peak_height = peak_height.max(car.position.y - axles.static_ride_height());
            if car.position.z > 13.0 {
                rebound_speed = rebound_speed.max(car.velocity.y);
            }
        }
        // The carcass runs at 29 psi. The lowered setup still has less
        // compression travel at rest and a separate rise limit.
        println!("{detent:?} bumps: rise {peak_height:.3}, rebound {rebound_speed:.3}");
        assert!(
            peak_height < rise_limit,
            "{detent:?}: chassis rose {peak_height:.3} m"
        );
        assert!(
            rebound_speed < 0.48,
            "{detent:?}: post-bump rebound {rebound_speed:.3} m/s"
        );
    }
}

#[test]
fn passes_under_a_structure_stops_at_the_wall_and_can_reverse() {
    let (terrain, car, axles) = setup(0.0);
    let mut car = with_original_gearing(car);
    let triangle = |y, z| [vec3(-3.0, y, z), vec3(3.0, y, z), vec3(0.0, y + 2.0, z)];
    let wall = triangle(0.0, 10.0);
    let overhead = triangle(3.0, 4.0);
    let mut world = Obstacles::default();
    world.insert(wall, None);
    world.insert(overhead, None);
    let obstacles = world.at(BillboardBasis::new(Vec3::Z));
    // Put this sweep fixture near the CG so the stop does not throw the
    // chassis onto its nose. The frontal-contact test covers that moment.
    let nose_tip = vec3(0.0, axles.center_of_mass.y, 2.0);
    let collider = CarCollider::single(vec![[
        vec3(-1.0, 0.65, 1.8),
        vec3(1.0, 0.65, 1.8),
        nose_tip,
    ]]);
    let throttle = Controls {
        accelerate: 1.0,
        ..Default::default()
    };
    car.set_rolling_velocity(vec2(0.0, 52.0), axles);
    let mut closest_nose_z = f32::NEG_INFINITY;
    for _ in 0..120 {
        assert!(car.step(throttle, &terrain, obstacles, &collider, axles));
        assert!(!obstacles.overlaps(&collider, car.pose()));
        closest_nose_z = closest_nose_z.max((car.position + car.rotation() * nose_tip).z);
    }
    let nose = car.position + car.rotation() * nose_tip;
    assert!(
        (9.95..10.001).contains(&closest_nose_z) && nose.z >= 9.70,
        "closest nose {closest_nose_z}, settled nose {}",
        nose.z,
    );
    assert!(car.velocity.z.abs() < 1.0, "{}", car.velocity);

    let reverse = Controls {
        brake: 1.0,
        ..Default::default()
    };
    for _ in 0..150 {
        assert!(car.step(reverse, &terrain, obstacles, &collider, axles));
    }
    assert!(
        car.position.z < 7.0,
        "{} / {} (pitch {}, travel {:?})",
        car.position,
        car.velocity,
        car.pitch,
        car.wheels.map(|wheel| wheel.travel)
    );
}

#[test]
fn frontal_contact_at_the_bumper_pitches_the_car_after_impact() {
    let (terrain, mut car, axles) = setup(0.0);
    let collider = CarCollider::single(vec![[
        vec3(-0.75, -0.34, 2.0),
        vec3(0.75, -0.34, 2.0),
        vec3(0.0, -0.24, 1.95),
    ]]);
    let mut world = Obstacles::default();
    world.insert(
        [
            vec3(-10.0, -2.0, 3.0),
            vec3(10.0, -2.0, 3.0),
            vec3(0.0, 4.0, 3.0),
        ],
        None,
    );
    let nearby = world.at(BillboardBasis::new(Vec3::Z));
    car.set_rolling_velocity(Vec2::Y * 19.0, axles);
    for _ in 0..6 {
        assert!(car.step(Controls::default(), &terrain, nearby, &collider, axles));
        assert_eq!(car.scenery_hits, 0);
        assert!(car.velocity.z > 18.0);
    }
    assert!(car.step(Controls::default(), &terrain, nearby, &collider, axles));
    assert!(car.scenery_hits > 0);
    assert!(car.impacts.scenery.strength > 5.0);
    assert_eq!(car.impacts.scrape.strength, 0.0);
    assert!(car.angular_speed.x > 0.25, "{}", car.angular_speed);
    let mut peak_pitch = car.pitch;
    let mut peak_load = 0.0_f32;
    for _ in 0..72 {
        assert!(car.step(Controls::default(), &terrain, nearby, &collider, axles));
        assert!(!nearby.overlaps(&collider, car.pose()));
        peak_pitch = peak_pitch.max(car.pitch);
        peak_load = peak_load.max(car.suspension_contacts[0].tire_load);
    }
    assert!(peak_pitch > 0.04, "{peak_pitch}");
    assert!(peak_load > 4_000.0, "{peak_load}");
    assert!(car.velocity.z.abs() < 0.5, "{}", car.velocity);
}

#[test]
fn a_glancing_wall_contact_keeps_tangential_speed_without_rebound() {
    let (terrain, mut car, axles) = setup(0.0);
    let collider = CarCollider::single(vec![[
        vec3(1.0, -0.35, -1.0),
        vec3(1.0, -0.35, 1.0),
        vec3(0.95, -0.15, 0.0),
    ]]);
    let mut world = Obstacles::default();
    world.insert(
        [
            vec3(1.02, -2.0, -10.0),
            vec3(1.02, -2.0, 10.0),
            vec3(1.02, 4.0, 0.0),
        ],
        None,
    );
    let nearby = world.at(BillboardBasis::new(Vec3::Z));
    car.set_rolling_velocity(vec2(6.0, 25.0), axles);
    assert!(car.step(Controls::default(), &terrain, nearby, &collider, axles));
    assert!(car.scenery_hits > 0);
    assert!(car.impacts.scenery.pan < -0.5 || car.impacts.scrape.pan < -0.5);
    let hit = if car.impacts.scenery.strength > 0.0 {
        car.impacts.scenery
    } else {
        car.impacts.scrape
    };
    let rotation = car.rotation();
    let center = car.position + rotation * axles.center_of_mass;
    let contact_speed_x = car.velocity.x
        + (rotation * car.angular_speed)
            .cross(hit.position - center)
            .x;
    assert!(contact_speed_x.abs() < 0.5, "{contact_speed_x} m/s");
    assert!(
        car.velocity.z > 20.0 && car.velocity.z < 24.0,
        "{}",
        car.velocity
    );
    assert!(!nearby.overlaps(&collider, car.pose()));
}

#[test]
fn heavily_damaged_running_gear_settles_quietly_at_rest() {
    let (terrain, mut car, axles) = setup(0.0);
    let collider = CarCollider::single(Vec::new());
    let world = Obstacles::default();
    let nearby = world.at(BillboardBasis::new(Vec3::Z));
    let mut fx = DamageEffects::NONE;
    for c in [0, 2] {
        fx.wheel_camber_bend_rad[c] = 0.45;
        fx.wheel_toe_bend_rad[c] = 0.42;
        fx.wheel_hub_bend_m[c] = vec3(-0.06, 0.035, 0.0);
        fx.wheel_tie_rod_play_rad[c] = 0.40;
        fx.wheel_rim_wobble_rad[c] = 0.18;
        fx.wheel_rim_runout_m[c] = 0.028;
        fx.wheel_bearing_play_rad[c] = 0.28;
        fx.wheel_bearing_hub_play_m[c] = 0.050;
        fx.wheel_wishbone_play_m[c] = 0.060;
        fx.wheel_wishbone_angle_play_rad[c] = 0.26;
        fx.wheel_damper_mount_play_m[c] = 0.028;
    }
    car.damage = fx;
    let parked = Controls {
        handbrake: true,
        ..Controls::default()
    };
    for _ in 0..360 {
        assert!(car.step(parked, &terrain, nearby, &collider, axles));
    }
    assert!(
        car.velocity.y.abs() < 0.02,
        "oscillation verticale Ã  l'arrÃªt : {}",
        car.velocity.y
    );
    assert!(
        car.angular_speed.length() < 0.05,
        "oscillation angulaire Ã  l'arrÃªt : {:?}",
        car.angular_speed
    );
    assert!(
        car.velocity.length() < 0.05,
        "dÃ©rive Ã  l'arrÃªt : {:?}",
        car.velocity
    );
}

#[test]
fn cambered_wheel_on_terrain_slope_seam_settles_at_rest() {
    let (_, _, axles) = setup(0.0);
    // CollisionMesh vertices use native Y-up engine axes [x, y, z].
    let seam_x = -axles.wheels[0].hub.x as f64;
    let bank_slope = 12.0_f64.to_radians().tan();
    let mesh = CollisionMesh {
        vertices: vec![
            [-20.0, 0.0, 20.0],
            [seam_x, 0.0, 20.0],
            [seam_x, 0.0, -20.0],
            [-20.0, 0.0, -20.0],
            [20.0, (20.0 - seam_x) * bank_slope, 20.0],
            [20.0, (20.0 - seam_x) * bank_slope, -20.0],
        ],
        surfaces: std::collections::BTreeMap::from([
            (13, vec![[0, 1, 2], [0, 2, 3]]),
            (21, vec![[1, 4, 5], [1, 5, 2]]),
        ]),
    };
    let terrain = Terrain::new(mesh);
    let ground = terrain.ground(Vec2::ZERO, 0.0).unwrap();
    let mut car = Car::at_start(Vec3::ZERO, 0.0, ground, axles);
    let mut fx = DamageEffects::NONE;
    fx.wheel_camber_bend_rad[0] = 0.45;
    fx.wheel_toe_bend_rad[0] = 0.35;
    fx.wheel_hub_bend_m[0] = vec3(-0.06, 0.035, 0.0);
    car.damage = fx;
    let collider = CarCollider::single(Vec::new());
    let world = Obstacles::default();
    let nearby = world.at(BillboardBasis::new(Vec3::Z));
    for _ in 0..360 {
        assert!(car.step(Controls::default(), &terrain, nearby, &collider, axles));
    }
    assert!(
        car.velocity.y.abs() < 0.02,
        "oscillation verticale sur couture de terrain : {}",
        car.velocity.y
    );
    assert!(
        car.angular_speed.length() < 0.05,
        "oscillation angulaire sur couture de terrain : {:?}",
        car.angular_speed
    );
}

#[test]
fn wedged_car_in_barrier_escapes_without_catapulting() {
    let (terrain, mut car, axles) = setup(0.0);
    let collider = CarCollider::single(vec![[
        vec3(0.95, -0.35, -1.0),
        vec3(0.95, -0.35, 1.0),
        vec3(0.90, 0.25, 0.0),
    ]]);
    let mut world = Obstacles::default();
    // Barrier straddles the car side triangle (0.90..0.95) simulating sudden wheel bend / crash landing.
    world.insert(
        [
            vec3(0.92, -2.0, -10.0),
            vec3(0.92, -2.0, 10.0),
            vec3(0.92, 4.0, 0.0),
        ],
        None,
    );
    let nearby = world.at(BillboardBasis::new(Vec3::Z));
    assert!(nearby.overlaps(&collider, car.pose()));
    for _ in 0..60 {
        assert!(car.step(Controls::default(), &terrain, nearby, &collider, axles));
        assert!(
            car.velocity.y.abs() < 2.0,
            "catapulte verticale : {}",
            car.velocity.y
        );
        assert!(
            car.angular_speed.length() < 2.0,
            "catapulte angulaire : {:?}",
            car.angular_speed
        );
    }
    assert!(
        !nearby.overlaps(&collider, car.pose()),
        "la voiture coincÃ©e doit se dÃ©gager proprement de la barriÃ¨re"
    );
}

#[test]
fn overhanging_cliff_ledge_does_not_teleport_car_upward() {
    // Road at y = 0 for x >= 0, and a 4.5 m elevated rock terrace for x <= -0.5.
    let terrain = Terrain::from_geometry(
        vec![
            vec3(0.0, 0.0, -20.0),
            vec3(15.0, 0.0, -20.0),
            vec3(0.0, 0.0, 20.0),
            vec3(15.0, 0.0, 20.0),
            vec3(-10.0, 4.5, -20.0),
            vec3(-0.5, 4.5, -20.0),
            vec3(-10.0, 4.5, 20.0),
            vec3(-0.5, 4.5, 20.0),
        ],
        [
            (crate::drive::terrain::ASPHALT, vec![[0, 1, 2], [1, 3, 2]]),
            (crate::drive::terrain::ROCK, vec![[4, 5, 6], [5, 7, 6]]),
        ],
    );
    let (_, _, axles) = setup(0.0);
    let ground = terrain.ground(vec2(1.0, 0.0), 0.0).unwrap();
    let mut car = Car::at_start(vec3(0.3, 0.0, 0.0), 0.0, ground, axles);
    let collider = CarCollider::single(vec![[
        vec3(-0.95, 0.0, -1.0),
        vec3(-0.95, 0.0, 1.0),
        vec3(0.95, 0.0, 0.0),
    ]]);
    let world = Obstacles::default();
    let nearby = world.at(BillboardBasis::new(Vec3::Z));
    car.set_rolling_velocity(vec2(-1.5, 10.0), axles);
    for _ in 0..30 {
        car.step(Controls::default(), &terrain, nearby, &collider, axles);
        assert!(
            car.position.y < 1.5,
            "un rebord de falaise en surplomb ne doit pas tÃ©lÃ©porter la voiture : y={}",
            car.position.y
        );
    }
}

#[test]
fn deeply_impaled_car_escapes_thin_vertical_banner() {
    let (terrain, mut car, axles) = setup(0.0);
    let collider = CarCollider::single(vec![
        [
            vec3(-0.9, -0.3, -1.8),
            vec3(0.9, -0.3, -1.8),
            vec3(0.9, -0.3, 1.8),
        ],
        [
            vec3(-0.9, -0.3, -1.8),
            vec3(0.9, -0.3, 1.8),
            vec3(-0.9, -0.3, 1.8),
        ],
    ]);
    // Thin zero-thickness vertical banner slicing 0.8 m into the car body.
    let mut world = Obstacles::default();
    world.insert(
        [
            vec3(0.1, -1.0, -4.0),
            vec3(0.1, -1.0, 4.0),
            vec3(0.1, 2.0, 4.0),
        ],
        None,
    );
    world.insert(
        [
            vec3(0.1, -1.0, -4.0),
            vec3(0.1, 2.0, 4.0),
            vec3(0.1, 2.0, -4.0),
        ],
        None,
    );
    let nearby = world.at(BillboardBasis::new(Vec3::Z));
    assert!(nearby.overlaps(&collider, car.pose()));
    for tick in 0..4 {
        let prev = car.position;
        assert!(car.step(Controls::default(), &terrain, nearby, &collider, axles));
        assert!(
            car.position.distance(prev) < 0.35,
            "téléportation au tick {tick} : {:?}",
            car.position - prev
        );
    }
    assert!(
        !nearby.overlaps(&collider, car.pose()),
        "une voiture encastrée dans une bannière fine doit être dégagée proprement sans téléportation"
    );
}

#[test]
fn hard_sideways_hit_against_thin_banner_edge_never_wedges_car() {
    let (terrain, mut car, axles) = setup(0.0);
    let collider = CarCollider::single(vec![
        [
            vec3(-0.9, -0.3, -1.8),
            vec3(0.9, -0.3, -1.8),
            vec3(0.9, -0.3, 1.8),
        ],
        [
            vec3(-0.9, -0.3, -1.8),
            vec3(0.9, -0.3, 1.8),
            vec3(-0.9, -0.3, 1.8),
        ],
    ]);
    // Thin banner ending right at z = 0, struck sideways at 18 m/s.
    let mut world = Obstacles::default();
    world.insert(
        [
            vec3(1.1, -1.0, 0.0),
            vec3(1.1, -1.0, 6.0),
            vec3(1.1, 2.0, 6.0),
        ],
        None,
    );
    world.insert(
        [
            vec3(1.1, -1.0, 0.0),
            vec3(1.1, 2.0, 6.0),
            vec3(1.1, 2.0, 0.0),
        ],
        None,
    );
    let nearby = world.at(BillboardBasis::new(Vec3::Z));
    car.set_rolling_velocity(vec2(18.0, 6.0), axles);
    for step in 0..24 {
        assert!(car.step(Controls::default(), &terrain, nearby, &collider, axles));
        assert!(
            !nearby.overlaps(&collider, car.pose()),
            "la voiture reste encastrÃ©e au pas {step}"
        );
    }
}

#[test]
fn unified_3d_velocity_decouples_sprung_mass_along_tilted_chassis_up() {
    let (terrain, mut start, axles) = setup(0.0);
    // Lift high in the air and roll 90 degrees so chassis `up` points horizontally (-X).
    start.position.y += 20.0;
    start.roll = std::f32::consts::FRAC_PI_2;
    let up = start.rotation() * Vec3::Y;
    assert!(up.y.abs() < 1e-5, "rolled chassis up should be horizontal");

    let mut car = start;
    run(&mut car, Controls::default(), &terrain, axles, 1);
    // In free fall at 90 deg roll, gravity acts perpendicular to chassis `up` (total mass_kg
    // carries the unsprung wheels in that plane), while the statically compressed springs
    // recoil along `up` (accelerating `sprung_mass`).
    assert!(
        car.velocity.dot(up) > 0.0,
        "statically compressed springs should recoil along rolled chassis up: {}",
        car.velocity.dot(up)
    );
    assert!(
        (car.velocity.y - (-GRAVITY * STEP)).abs() < 1e-2,
        "vertical free-fall step should match -g*dt: got {}",
        car.velocity.y
    );
}

#[test]
#[ignore]
fn benchmark_load_transfer_metrics() {
    use super::super::{terrain::ASPHALT, vehicle::Vehicle};

    let configs: Vec<(&str, Axles, CarSetup, Powertrain, u16)> = {
        let mut v = Vec::new();
        // 206 gravel
        let (_, _, a206_base) = setup(0.0);
        let s206_g = CarSetup::default();
        let mut a206_g = a206_base;
        a206_g.tune_suspension(s206_g);
        v.push(("206_gravel", a206_g, s206_g, Powertrain::new(s206_g), 13));
        // 206 tarmac
        let s206_t = CarSetup::france();
        let mut a206_t = a206_base;
        a206_t.tune_suspension(s206_t);
        v.push(("206_tarmac", a206_t, s206_t, Powertrain::new(s206_t), ASPHALT));
        // Stratos
        let stratos: Vehicle =
            serde_json::from_str(include_str!("../../../cars/stratos/car.json")).unwrap();
        let stratos_centers = stratos.wheel_centers_m.unwrap().map(Vec3::from_array);
        let mut astr_base = Axles::from_config(
            stratos_centers,
            [0.275, 0.275, 0.285, 0.285],
            stratos.chassis,
            include_str!("../../../cars/stratos/suspension.json"),
        )
        .unwrap();
        astr_base.tarmac = stratos.tarmac_suspension;
        astr_base.wheel_widths = [0.240, 0.240, 0.325, 0.325];
        astr_base.underbody = stratos.underbody(&astr_base);
        let sstr_g = CarSetup::with_tires(stratos.tires);
        let mut astr_g = astr_base;
        astr_g.apply_suspension_setup(sstr_g);
        v.push((
            "stratos_gravel",
            astr_g,
            sstr_g,
            stratos.powertrain(sstr_g),
            13,
        ));
        let sstr_t = CarSetup::stratos_france();
        let mut astr_t = astr_base;
        astr_t.apply_suspension_setup(sstr_t);
        v.push((
            "stratos_tarmac",
            astr_t,
            sstr_t,
            stratos.powertrain(sstr_t),
            ASPHALT,
        ));
        // Mini
        let mini: Vehicle =
            serde_json::from_str(include_str!("../../../cars/mini/car.json")).unwrap();
        let mini_centers = mini.wheel_centers_m.unwrap().map(Vec3::from_array);
        let mut amini_g = Axles::from_config(
            mini_centers,
            [0.248; 4],
            mini.chassis,
            include_str!("../../../cars/mini/suspension.json"),
        )
        .unwrap();
        amini_g.underbody = mini.underbody(&amini_g);
        let smini_g = CarSetup::with_tires(mini.tires);
        amini_g.apply_suspension_setup(smini_g);
        v.push((
            "mini_gravel",
            amini_g,
            smini_g,
            mini.powertrain(smini_g),
            13,
        ));
        v
    };

    for (name, axles, settings, pt, surface) in configs {
        let (flat, _, _) = setup_on_surface(0.0, surface);
        let rows = [
            (-10.0, 0.0),
            (4.0, 0.0),
            (4.65, 0.035),
            (5.3, 0.0),
            (6.1, 0.0),
            (6.75, 0.035),
            (7.4, 0.0),
            (60.0, 0.0),
        ];
        let bumps = Terrain::new(CollisionMesh {
            vertices: rows
                .into_iter()
                .flat_map(|(z, h)| [[-5.0, h, z], [5.0, h, z]])
                .collect(),
            surfaces: [(
                surface,
                (0..rows.len() - 1)
                    .flat_map(|r| {
                        let a = r * 2;
                        [[a, a + 1, a + 2], [a + 2, a + 1, a + 3]]
                    })
                    .collect(),
            )]
            .into(),
        });
        let spawn = |terrain: &Terrain, speed: f32| {
            let g = terrain.ground(Vec2::ZERO, 0.0).unwrap();
            let mut c = Car::at_start_with_setup(Vec3::ZERO, 0.0, g, axles, settings, pt);
            c.set_rolling_velocity(Vec2::Y * speed, axles);
            c
        };
        // Cornering
        let mut c = spawn(&flat, 22.0);
        let y0 = c.position.y;
        let steer_in = Controls {
            steer: 0.22,
            ..Controls::default()
        };
        let mut roll_peak = 0.0_f32;
        let mut lat_lt_5 = 0.0_f32;
        let mut lat_lt_120 = 0.0_f32;
        let mut jack_mm = 0.0_f32;
        for tick in 1..=120 {
            run(&mut c, steer_in, &flat, axles, 1);
            roll_peak = roll_peak.max(c.roll.abs().to_degrees());
            let outer = c.suspension_contacts[0].tire_load + c.suspension_contacts[2].tire_load;
            let inner = c.suspension_contacts[1].tire_load + c.suspension_contacts[3].tire_load;
            let lt = (outer - inner).abs() / (outer + inner).max(1.0);
            if tick == 5 {
                lat_lt_5 = lt * 100.0;
            }
            if tick == 120 {
                lat_lt_120 = lt * 100.0;
                jack_mm = (c.position.y - y0) * 1000.0;
            }
        }
        let roll_120 = c.roll.abs().to_degrees();
        // Braking
        let mut cb = spawn(&flat, 22.0);
        let mut brk_pitch = 0.0_f32;
        let mut brk_lt = 0.0_f32;
        for tick in 1..=60 {
            run(
                &mut cb,
                Controls {
                    brake: 0.7,
                    ..Controls::default()
                },
                &flat,
                axles,
                1,
            );
            brk_pitch = brk_pitch.max(cb.pitch.abs().to_degrees());
            if tick == 60 {
                let f = cb.suspension_contacts[0].tire_load + cb.suspension_contacts[1].tire_load;
                let r = cb.suspension_contacts[2].tire_load + cb.suspension_contacts[3].tire_load;
                brk_lt = (f / (f + r).max(1.0)) * 100.0;
            }
        }
        // Accel
        let mut ca = spawn(&flat, 15.0);
        let mut acc_pitch = 0.0_f32;
        for _ in 0..60 {
            run(
                &mut ca,
                Controls {
                    accelerate: 1.0,
                    ..Controls::default()
                },
                &flat,
                axles,
                1,
            );
            acc_pitch = acc_pitch.max(ca.pitch.abs().to_degrees());
        }
        // Bumps
        let mut cbm = spawn(&bumps, 20.0);
        let mut unloaded = 0usize;
        let mut peak_load = 0.0_f32;
        for _ in 0..120 {
            run(&mut cbm, Controls::default(), &bumps, axles, 1);
            for ct in cbm.suspension_contacts {
                if ct.tire_load < 50.0 {
                    unloaded += 1;
                }
                peak_load = peak_load.max(ct.tire_load);
            }
        }
        // Drop landing (0.15 m)
        let mut cd = spawn(&flat, 0.0);
        cd.position.y += 0.15;
        let mut peak_hyd = 0.0_f32;
        let mut peak_drop_load = 0.0_f32;
        for _ in 0..180 {
            run(&mut cd, Controls::default(), &flat, axles, 1);
            for ct in cd.suspension_contacts {
                peak_hyd = peak_hyd.max(ct.bump_stop_force);
                peak_drop_load = peak_drop_load.max(ct.tire_load);
            }
        }
        println!(
            "BENCH,{name},roll_pk={roll_peak:.2},roll_120={roll_120:.2},lt5={lat_lt_5:.2}%,lt120={lat_lt_120:.2}%,jack={jack_mm:+.1}mm,brk_p={brk_pitch:.2},brk_F={brk_lt:.1}%,acc_p={acc_pitch:.2},unld={unloaded},bump_pk={peak_load:.0}N,drop_hyd={peak_hyd:.0}N,drop_pk={peak_drop_load:.0}N"
        );
    }
}

#[test]
fn roll_torque_balance_matches_cg_minus_roll_center() {
    let (terrain, _, axles) = setup(0.0);
    let g = terrain.ground(Vec2::ZERO, 0.0).unwrap();
    let mut car = Car::at_start(Vec3::ZERO, 0.0, g, axles);
    car.set_rolling_velocity(Vec2::Y * 22.0, axles);
    let steer = Controls {
        steer: 0.22,
        ..Controls::default()
    };
    run(&mut car, steer, &terrain, axles, 120);

    let f_lat: f32 = car
        .suspension_contacts
        .iter()
        .map(|c| c.tire.force.y)
        .sum::<f32>()
        .abs();
    let h_cg = axles.center_of_mass.y + axles.static_ride_height();
    let total_roll_moment_ground = f_lat * h_cg;
    let elastic_moment: f32 = [0, 1]
        .iter()
        .map(|&axle| {
            let l = &car.suspension_contacts[2 * axle];
            let r = &car.suspension_contacts[2 * axle + 1];
            let f_l = l.spring_force + l.anti_roll_force + l.bump_stop_force + l.top_out_force;
            let f_r = r.spring_force + r.anti_roll_force + r.bump_stop_force + r.top_out_force;
            (f_l - f_r).abs() * axles.half_track
        })
        .sum();
    // With positive front/rear roll centers on the 206 gravel (+148 / +169 mm),
    // the elastic (springs + ARB) roll moment must be strictly smaller than Fy * h_CG.
    let h_rc_avg = 0.5
        * (axles.roll_center_height(0, car.wheels.map(|w| w.travel)).unwrap_or(0.0)
            + axles.roll_center_height(1, car.wheels.map(|w| w.travel)).unwrap_or(0.0));
    assert!(h_rc_avg > 0.05, "expected positive roll center, got {h_rc_avg}");
    assert!(
        elastic_moment < total_roll_moment_ground * 0.85,
        "elastic moment {elastic_moment:.1} N·m should be well below Fy*h_CG {total_roll_moment_ground:.1} N·m (h_RC={h_rc_avg:.3} m)"
    );
    let expected_upper = f_lat * (h_cg - h_rc_avg * 0.5);
    assert!(
        elastic_moment < expected_upper * 1.15,
        "elastic moment {elastic_moment:.1} N·m exceeds expected reduced roll moment {expected_upper:.1} N·m"
    );
}

#[test]
fn instantaneous_geometric_lateral_load_transfer_precedes_body_roll() {
    let (terrain, _, axles) = setup(0.0);
    let g = terrain.ground(Vec2::ZERO, 0.0).unwrap();
    let mut car = Car::at_start(Vec3::ZERO, 0.0, g, axles);
    car.set_rolling_velocity(Vec2::Y * 22.0, axles);
    let steer = Controls {
        steer: 0.40,
        ..Controls::default()
    };
    run(&mut car, steer, &terrain, axles, 5);
    let total_lt = (car.suspension_contacts[0].tire_load + car.suspension_contacts[2].tire_load
        - (car.suspension_contacts[1].tire_load + car.suspension_contacts[3].tire_load))
        .abs();
    let elastic_lt: f32 = [0, 1]
        .iter()
        .map(|&axle| {
            let l = &car.suspension_contacts[2 * axle];
            let r = &car.suspension_contacts[2 * axle + 1];
            ((l.spring_force + l.anti_roll_force) - (r.spring_force + r.anti_roll_force)).abs()
        })
        .sum();
    assert!(
        car.roll.abs().to_degrees() < 0.5,
        "body should barely have rolled after 5 ticks, got {:.3}°",
        car.roll.to_degrees()
    );
    assert!(
        total_lt > elastic_lt * 1.5,
        "instantaneous geometric LT ({total_lt:.1} N) should significantly exceed elastic LT ({elastic_lt:.1} N) before body roll"
    );
}

#[test]
fn positive_roll_center_produces_upward_jacking_under_cornering() {
    use super::super::terrain::ASPHALT;

    let (terrain, _, axles) = setup_on_surface(0.0, ASPHALT);
    let g = terrain.ground(Vec2::ZERO, 0.0).unwrap();
    let mut car = Car::at_start(Vec3::ZERO, 0.0, g, axles);
    let mut straight = car;
    car.set_rolling_velocity(Vec2::Y * 22.0, axles);
    straight.set_rolling_velocity(Vec2::Y * 22.0, axles);
    run(
        &mut car,
        Controls {
            steer: 0.25,
            ..Controls::default()
        },
        &terrain,
        axles,
        60,
    );
    run(&mut straight, Controls::default(), &terrain, axles, 60);
    // Positive roll center heights on 206 gravel geometry (+148/+169 mm) should keep
    // the cornering car body higher than the straight-running baseline (upward jacking).
    let jack = car.position.y - straight.position.y;
    assert!(
        jack > 0.0,
        "expected positive upward jacking vs straight baseline, got {:.2} mm",
        jack * 1000.0
    );
}

#[test]
fn braking_uses_patch_jacobian_while_drive_uses_hub_jacobian() {
    use super::super::vehicle::Vehicle;

    let mini: Vehicle =
        serde_json::from_str(include_str!("../../../cars/mini/car.json")).unwrap();
    let centers = mini.wheel_centers_m.unwrap().map(Vec3::from_array);
    let axles = Axles::from_config(
        centers,
        [0.248; 4],
        mini.chassis,
        include_str!("../../../cars/mini/suspension.json"),
    )
    .unwrap();
    let rear_left = axles.wheels[2];
    let jac = rear_left.jacobian(0.0, 0.0);
    let d_patch = vec3(0.0, -rear_left.free_radius, 0.0);
    let j_patch = jac.hub + jac.upright_omega.cross(d_patch);
    // On the Mini rear trailing arm, caliper braking acts on j_patch (strong anti-lift)
    // while driveshaft/hub forces act on j_hub (much smaller slope).
    assert!(
        j_patch.z.abs() > jac.hub.z.abs() * 5.0,
        "expected trailing-arm patch Jacobian z ({:.3}) to greatly exceed hub Jacobian z ({:.3})",
        j_patch.z,
        jac.hub.z
    );

    // WheelRotation::caliper_reaction_torque should distinguish braking from pure drive and locked wheel.
    let brake_rot = crate::drive::tire::WheelRotation::new(50.0, false, 0.0, 800.0);
    let tau_brake = brake_rot.caliper_reaction_torque(-200.0, 0.0).unwrap();
    assert!(tau_brake > 0.0, "expected positive caliper reaction under forward braking, got {tau_brake}");
    let drive_rot = crate::drive::tire::WheelRotation::new(50.0, false, 400.0, 0.0);
    let tau_drive = drive_rot.caliper_reaction_torque(200.0, 0.0).unwrap();
    assert_eq!(tau_drive, 0.0, "expected zero caliper reaction under pure drive");
    let locked_rot = crate::drive::tire::WheelRotation::locked();
    assert!(locked_rot.caliper_reaction_torque(-200.0, 0.0).is_none());
}

#[test]
fn unsprung_mass_inertial_reaction_reduces_sprung_roll_and_pitch_torque() {
    let (terrain, _, base_axles) = setup(0.0);
    let mut heavy_unsprung = base_axles;
    for strut in &mut heavy_unsprung.wheels {
        strut.setup.unsprung_mass += 20.0;
    }
    heavy_unsprung.chassis.unsprung_kg = [
        base_axles.chassis.unsprung_kg[0] + 20.0,
        base_axles.chassis.unsprung_kg[1] + 20.0,
    ];
    let g = terrain.ground(Vec2::ZERO, 0.0).unwrap();
    let mut c_base = Car::at_start(Vec3::ZERO, 0.0, g, base_axles);
    let mut c_heavy = Car::at_start(Vec3::ZERO, 0.0, g, heavy_unsprung);
    c_base.set_rolling_velocity(Vec2::Y * 22.0, base_axles);
    c_heavy.set_rolling_velocity(Vec2::Y * 22.0, heavy_unsprung);
    let steer = Controls {
        steer: 0.25,
        ..Controls::default()
    };
    run(&mut c_base, steer, &terrain, base_axles, 60);
    run(&mut c_heavy, steer, &terrain, heavy_unsprung, 60);
    assert!(
        c_heavy.roll.abs() < c_base.roll.abs(),
        "heavier unsprung mass (at same total mass) should reduce sprung body roll: {:.3}° vs {:.3}°",
        c_heavy.roll.abs().to_degrees(),
        c_base.roll.abs().to_degrees()
    );
}

#[test]
fn virtual_work_load_transfer_stays_stable_at_120hz_on_bumps_and_landings() {
    use super::super::terrain::ASPHALT;

    let rows = [
        (-10.0, 0.0),
        (4.0, 0.0),
        (4.65, 0.045),
        (5.3, 0.0),
        (6.1, 0.0),
        (6.75, 0.045),
        (7.4, 0.0),
        (60.0, 0.0),
    ];
    let bumps = Terrain::new(CollisionMesh {
        vertices: rows
            .into_iter()
            .flat_map(|(z, h)| [[-5.0, h, z], [5.0, h, z]])
            .collect(),
        surfaces: [(
            ASPHALT,
            (0..rows.len() - 1)
                .flat_map(|r| {
                    let a = r * 2;
                    [[a, a + 1, a + 2], [a + 2, a + 1, a + 3]]
                })
                .collect(),
        )]
        .into(),
    });
    let (_, _, axles) = setup_on_surface(0.0, ASPHALT);
    let g = bumps.ground(Vec2::ZERO, 0.0).unwrap();
    let mut car = Car::at_start(Vec3::ZERO, 0.0, g, axles);
    car.set_rolling_velocity(Vec2::Y * 22.0, axles);
    for tick in 0..180 {
        run(&mut car, Controls::default(), &bumps, axles, 1);
        assert!(car.position.is_finite(), "non-finite position at tick {tick}");
        assert!(car.velocity.is_finite(), "non-finite velocity at tick {tick}");
        for (i, w) in car.wheels.iter().enumerate() {
            assert!(w.travel.is_finite() && w.speed.is_finite(), "wheel {i} diverged at tick {tick}");
            assert!(
                car.suspension_contacts[i].tire_load.is_finite()
                    && car.suspension_contacts[i].tire_load < 40_000.0,
                "unrealistic tire load at wheel {i} tick {tick}: {}",
                car.suspension_contacts[i].tire_load
            );
        }
    }
    assert!(car.velocity.y.abs() < 0.25, "car did not settle after bumps: vy={}", car.velocity.y);
}

#[test]
fn free_fall_accelerates_chassis_and_wheels_at_exact_one_g() {
    let (terrain, mut car, mut axles) = setup(0.0);
    // Isolate pure gravity (no aerodynamic drag at 5 m/s vertical speed).
    axles.chassis.drag_area_m2 = Some(0.0);
    car.position.y += 50.0;
    // Put all wheels on the droop hard stop: no relative wheel motion is possible,
    // so the whole car must fall at exactly -1.0 g (never -1.154 g).
    for (wheel, strut) in car.wheels.iter_mut().zip(axles.wheels) {
        wheel.travel = -strut.setup.droop;
        wheel.speed = 0.0;
    }
    let ticks = 60;
    run(&mut car, Controls::default(), &terrain, axles, ticks);
    let expected_vy = -GRAVITY * (ticks as f32 * STEP);
    assert!(
        (car.velocity.y - expected_vy).abs() < 1e-3,
        "free-fall on droop stops should be -1.0 g: got {} vs expected {expected_vy}",
        car.velocity.y
    );
    for (i, wheel) in car.wheels.iter().enumerate() {
        assert!(
            wheel.speed.abs() < 5e-3,
            "wheel {i} should settle near droop stop in free fall (top-out relaxation): speed={}",
            wheel.speed
        );
    }
    assert!(
        car.angular_speed.length() < 1e-3,
        "free-fall should not spin chassis: omega={:?}",
        car.angular_speed
    );

    // Free-falling from static travel with active springs: total system vertical momentum
    // (sprung chassis + 4 unsprung wheels) must fall at exactly -1.0 g, and no wheel
    // should plummet at -2 g relative to the chassis.
    let (_, mut free_car, _) = setup(0.0);
    free_car.position.y += 50.0;
    let free_ticks = 30;
    let mut max_abs_wheel_speed = 0.0_f32;
    for _ in 0..free_ticks {
        run(&mut free_car, Controls::default(), &terrain, axles, 1);
        for wheel in &free_car.wheels {
            max_abs_wheel_speed = max_abs_wheel_speed.max(wheel.speed.abs());
        }
    }
    let rot = free_car.rotation();
    let omega = rot * free_car.angular_speed;
    let mut total_py = axles.chassis.sprung_mass() * free_car.velocity.y;
    for (i, strut) in axles.wheels.iter().enumerate() {
        let wheel = free_car.wheels[i];
        let pose = strut.pose(wheel.travel, free_car.steering);
        let hub_arm = rot * (strut.hub + pose.offset - axles.center_of_mass);
        let j_hub = rot * strut.jacobian(wheel.travel, free_car.steering).hub;
        let hub_vy = (free_car.velocity + omega.cross(hub_arm) + j_hub * wheel.speed).y;
        total_py += strut.setup.unsprung_mass * hub_vy;
    }
    let com_vy = total_py / axles.chassis.mass_kg;
    let expected_free_vy = -GRAVITY * (free_ticks as f32 * STEP);
    assert!(
        (com_vy - expected_free_vy).abs() < 5e-3,
        "total system COM in free fall should be -1.0 g: got {com_vy} vs expected {expected_free_vy}"
    );
    assert!(
        max_abs_wheel_speed < 1.5,
        "wheels should not suffer artificial -2 g relative drop: max |wheel.speed|={max_abs_wheel_speed}"
    );
}

#[test]
fn chassis_inverse_mass_rotates_with_body_frame() {
    let (_, _, axles) = setup(0.0);
    let chassis = axles.chassis;
    let arm_local = vec3(0.75, -0.25, 1.35);
    let dir_local = vec3(0.3, 0.8, -0.5).normalize();
    let base_inv = chassis.inverse_mass_at(Quat::IDENTITY, arm_local, dir_local);

    let rotations = [
        Quat::IDENTITY,
        Quat::from_rotation_x(35.0_f32.to_radians()),
        Quat::from_rotation_z(std::f32::consts::FRAC_PI_2),
        Quat::from_rotation_z(std::f32::consts::PI),
        Quat::from_euler(EulerRot::YXZ, 0.7, -0.45, 1.2),
    ];
    for q in rotations {
        let rotated_inv = chassis.inverse_mass_at(q, q * arm_local, q * dir_local);
        assert!(
            (rotated_inv - base_inv).abs() < 1e-6,
            "inverse_mass_at must be rotation-invariant: got {rotated_inv} vs {base_inv} for {q:?}"
        );
    }

    // Rolled 90° around +Z: chassis local +Y points along world -X.
    let rolled = Quat::from_rotation_z(std::f32::consts::FRAC_PI_2);
    let world_y = chassis.inverse_mass(rolled, Vec3::Y);
    let expected_world_y = vec3(0.0, 1.0 / chassis.mass_kg, 0.0);
    assert!(
        (world_y - expected_world_y).length() < 1e-6,
        "at 90 deg roll world Y uses total mass: got {world_y:?} vs {expected_world_y:?}"
    );
    let chassis_up = chassis.inverse_mass(rolled, -Vec3::X);
    let expected_up = vec3(-1.0 / chassis.sprung_mass(), 0.0, 0.0);
    assert!(
        (chassis_up - expected_up).length() < 1e-6,
        "at 90 deg roll chassis up (-X) uses sprung mass: got {chassis_up:?} vs {expected_up:?}"
    );
}

#[test]
fn resting_and_heavy_landing_stay_stable_without_drift_or_oscillation() {
    let (terrain, mut rest_car, axles) = setup(0.0);
    run(&mut rest_car, Controls::default(), &terrain, axles, 240);
    assert!(
        rest_car.velocity.xz().length() < 1e-3 && rest_car.velocity.length() < 2e-3,
        "resting car drifted: vel={:?}",
        rest_car.velocity
    );
    assert!(
        rest_car.angular_speed.length() < 1e-3,
        "resting car rotated: omega={:?}",
        rest_car.angular_speed
    );
    let expected_ride_height = axles.static_ride_height_for(rest_car.tires);
    assert!(
        (rest_car.position.y - expected_ride_height).abs() < 5e-3,
        "resting ride height drifted: {} vs {}",
        rest_car.position.y,
        expected_ride_height
    );
    for (i, wheel) in rest_car.wheels.iter().enumerate() {
        assert!(
            wheel.speed.abs() < 1e-3,
            "resting wheel {i} oscillated: speed={}",
            wheel.speed
        );
    }

    let (_, mut drop_car, _) = setup(0.0);
    drop_car.position.y += 1.2;
    drop_car.velocity.y = -5.0;
    for tick in 0..360 {
        run(&mut drop_car, Controls::default(), &terrain, axles, 1);
        assert!(drop_car.position.is_finite(), "non-finite position at tick {tick}");
        assert!(drop_car.velocity.is_finite(), "non-finite velocity at tick {tick}");
        for (i, (wheel, strut)) in drop_car.wheels.iter().zip(axles.wheels).enumerate() {
            assert!(
                wheel.travel >= -strut.setup.droop - 1e-6
                    && wheel.travel <= strut.setup.bump + 1e-6,
                "wheel {i} travel out of bounds at tick {tick}: {}",
                wheel.travel
            );
        }
    }
    assert!(
        drop_car.velocity.y.abs() < 0.02,
        "heavy landing did not settle vertically: vy={}",
        drop_car.velocity.y
    );
    assert!(
        drop_car.angular_speed.length() < 0.02,
        "heavy landing did not settle angularly: omega={:?}",
        drop_car.angular_speed
    );
    assert!(
        (drop_car.position.y - axles.ride_height).abs() < 0.02,
        "heavy landing settled at wrong height: {} vs {}",
        drop_car.position.y,
        axles.ride_height
    );
}

#[test]
fn rain_wetness_lengthens_asphalt_braking_and_deep_water_slows_car() {
    use crate::drive::terrain::{ASPHALT, DEEP_WATER, MUD};

    let (asphalt, _, axles) = setup_on_surface(0.0, ASPHALT);
    let brake_speed_after = |tires: Tires, wetness: f32| {
        let mut s = CarSetup::default();
        s.tires = tires;
        let mut car = Car::at_start_with_setup(
            Vec3::ZERO,
            0.0,
            asphalt.ground(Vec2::ZERO, 0.0).unwrap(),
            axles,
            s,
            Powertrain::new(s),
        );
        car.surface_wetness = wetness;
        car.set_rolling_velocity(vec2(0.0, 25.0), axles);
        run(
            &mut car,
            Controls {
                brake: 1.0,
                brake_only: true,
                ..Controls::default()
            },
            &asphalt,
            axles,
            180,
        );
        car.horizontal_speed()
    };

    let dry_slick = brake_speed_after(Tires::DryTarmac, 0.0);
    let wet_slick = brake_speed_after(Tires::DryTarmac, 1.0);
    let wet_rain = brake_speed_after(Tires::WetTarmac, 1.0);
    assert!(
        wet_slick > dry_slick + 2.0,
        "rain should lengthen DryTarmac braking: dry={dry_slick:.2}, wet={wet_slick:.2}"
    );
    assert!(
        wet_rain < wet_slick,
        "WetTarmac ({wet_rain:.2}) should brake better than DryTarmac ({wet_slick:.2}) in full rain"
    );

    // Coasting resistance: deep water and mud slow the car noticeably faster than dry asphalt.
    let coast_speed_after = |surface: u16| {
        let (terrain, mut car, axles) = setup_on_surface(0.0, surface);
        car.set_rolling_velocity(vec2(0.0, 22.0), axles);
        run(&mut car, Controls::default(), &terrain, axles, 120);
        car.horizontal_speed()
    };
    let on_asphalt = coast_speed_after(ASPHALT);
    let on_mud = coast_speed_after(MUD);
    let on_deep_water = coast_speed_after(DEEP_WATER);
    assert!(
        on_deep_water < on_asphalt - 2.0,
        "deep water should slow car: water={on_deep_water:.2}, asphalt={on_asphalt:.2}"
    );
    // Mud drag was tuned to stay drivable (b29165e: linear_drag=3.5, quad_drag=0.12).
    assert!(
        on_mud < on_asphalt - 0.3,
        "mud should slow car: mud={on_mud:.2}, asphalt={on_asphalt:.2}"
    );
}

#[test]
fn coasting_deceleration_scales_from_asphalt_to_gravel_and_snow_bank() {
    use crate::drive::terrain::{ASPHALT, GRAVEL_ROAD_A, SNOW_BANK};

    let coast = |surface: u16| {
        let (terrain, mut car, axles) = setup_on_surface(0.0, surface);
        car.set_rolling_velocity(vec2(0.0, 22.0), axles);
        run(&mut car, Controls::default(), &terrain, axles, 240);
        assert!(car.velocity.is_finite(), "non-finite velocity on surface {surface}");
        for (i, wheel) in car.wheels.iter().enumerate() {
            assert!(
                wheel.spin_rate.is_finite() && wheel.spin_rate > 10.0,
                "wheel {i} stalled or invalid on surface {surface}: spin_rate={}",
                wheel.spin_rate
            );
        }
        car.horizontal_speed()
    };

    let speed_asphalt = coast(ASPHALT);
    let speed_gravel = coast(GRAVEL_ROAD_A);
    let speed_snow_bank = coast(SNOW_BANK);
    assert!(
        speed_asphalt > speed_gravel + 0.25,
        "gravel should slow more than asphalt: asphalt={speed_asphalt:.2}, gravel={speed_gravel:.2}"
    );
    assert!(
        speed_gravel > speed_snow_bank + 0.6,
        "snow bank should slow more than gravel: gravel={speed_gravel:.2}, snow_bank={speed_snow_bank:.2}"
    );
}

#[test]
fn gravel_rolling_bumps_limit_bounce_without_packing_down() {
    let mut rows = vec![(-10.0, 0.0)];
    for k in 0..=180 {
        let z = 4.0 + k as f64 * 0.25;
        let mut h = 0.0_f64;
        for center in [10.0, 24.0, 38.0] {
            let d = (z - center) / 3.5;
            if d.abs() < 1.0 {
                let s = (std::f64::consts::FRAC_PI_2 * (d + 1.0)).sin();
                h += 0.09 * s * s;
            }
        }
        rows.push((z, h));
    }
    rows.push((160.0, 0.0));
    let terrain = Terrain::new(CollisionMesh {
        vertices: rows
            .iter()
            .flat_map(|&(z, h)| [[-5.0, h, z], [5.0, h, z]])
            .collect(),
        surfaces: [(
            13,
            (0..rows.len() - 1)
                .flat_map(|r| {
                    let a = r * 2;
                    [[a, a + 1, a + 2], [a + 2, a + 1, a + 3]]
                })
                .collect(),
        )]
        .into(),
    });
    let (_, _, base_axles) = setup(0.0);
    let (mut car, axles) = suspension_test_spawn(&terrain, base_axles, Some(5));
    car.set_rolling_velocity(Vec2::Y * 28.0, axles);
    let target_h = axles.static_ride_height_for(car.tires);
    let mut rel_overshoot = 0.0_f32;
    let mut sum_pitch_rate_sq = 0.0_f64;
    let mut max_rear_tire = 0.0_f32;
    let mut air_ticks = 0_usize;
    let ticks = 280;
    for _ in 0..ticks {
        run(&mut car, Controls::default(), &terrain, axles, 1);
        let ground_y = terrain
            .ground(car.position.xz(), car.position.y)
            .map_or(0.0, |g| g.height);
        rel_overshoot = rel_overshoot.max(car.position.y - ground_y - target_h);
        let pr = car.angular_speed.x.to_degrees();
        sum_pitch_rate_sq += f64::from(pr * pr);
        max_rear_tire = max_rear_tire
            .max(car.suspension_contacts[2].tire_load)
            .max(car.suspension_contacts[3].tire_load);
        if car.suspension_contacts.iter().any(|c| c.tire_load < 10.0) {
            air_ticks += 1;
        }
    }
    let rms_pitch_rate = (sum_pitch_rate_sq / ticks as f64).sqrt();
    assert!(
        rel_overshoot < 0.088,
        "excessive vertical bounce overshoot on gravel bumps: {:.1} mm",
        rel_overshoot * 1000.0
    );
    assert!(
        rms_pitch_rate < 16.5,
        "excessive pitch oscillation on gravel bumps: {rms_pitch_rate:.2} deg/s"
    );
    assert!(
        max_rear_tire < 6_000.0,
        "excessive rear tire spike on gravel bumps: {max_rear_tire:.0} N"
    );
    assert!(
        air_ticks <= 105,
        "excessive wheel lift (packing-down) on gravel bumps: {air_ticks} ticks"
    );
}

#[test]
fn steering_road_torque_is_computed_without_steering_assist() {
    let (terrain, mut car, axles) = setup(0.0);
    car.velocity = vec3(0.0, 0.0, 18.0);
    let controls = Controls {
        accelerate: 0.25,
        steer: 0.6,
        steering_assist: false,
        ..Controls::default()
    };
    run(&mut car, controls, &terrain, axles, 30);
    assert!(
        car.steering_road_torque.abs() > 0.1,
        "expected non-zero steering_road_torque with steering_assist=false, got {}",
        car.steering_road_torque
    );
}

#[test]
fn impacts_accumulate_keeps_max_energy_and_max_strength() {
    let mut a = Impacts::default();
    a.scenery.record_with_energy(2.0, 50_000.0, 0.5, vec3(1.0, 0.0, 0.0), Vec3::X);

    let mut b = Impacts::default();
    b.scenery.record_with_energy(5.0, 1_000.0, -0.5, vec3(-1.0, 0.0, 0.0), Vec3::NEG_X);

    a.accumulate(b);
    assert_eq!(a.scenery.energy_j, 50_000.0);
    assert_eq!(a.scenery.strength, 5.0);
    assert_eq!(a.scenery.position, vec3(1.0, 0.0, 0.0));
}

fn box_collider(half: Vec3, y_min: f32, y_max: f32) -> CarCollider {
    let corners = [
        vec3(-half.x, y_min, -half.z),
        vec3(half.x, y_min, -half.z),
        vec3(half.x, y_min, half.z),
        vec3(-half.x, y_min, half.z),
        vec3(-half.x, y_max, -half.z),
        vec3(half.x, y_max, -half.z),
        vec3(half.x, y_max, half.z),
        vec3(-half.x, y_max, half.z),
    ];
    CarCollider::single(vec![
        [corners[1], corners[2], corners[6]],
        [corners[1], corners[6], corners[5]],
        [corners[0], corners[4], corners[7]],
        [corners[0], corners[7], corners[3]],
        [corners[2], corners[3], corners[7]],
        [corners[2], corners[7], corners[6]],
        [corners[0], corners[1], corners[5]],
        [corners[0], corners[5], corners[4]],
    ])
}

#[test]
fn grazing_segmented_wall_seam_slides_without_crawl_or_rollback() {
    let (terrain, mut car, axles) = setup(0.0);
    let collider = box_collider(vec3(0.85, 0.0, 1.9), -0.35, 0.85);
    let mut world = Obstacles::default();
    // Segmented wall on the left side (+X) curving slightly inward along +Z,
    // with a 1.5 cm inward seam step at z = 1.5 to reproduce guardrail/wall joints.
    let segments = [
        (vec3(0.86, -1.0, -4.0), vec3(0.84, -1.0, 1.5)),
        (vec3(0.825, -1.0, 1.5), vec3(0.62, -1.0, 6.0)),
        (vec3(0.62, -1.0, 6.0), vec3(0.32, -1.0, 12.0)),
    ];
    for (p0, p1) in segments {
        let p0_top = p0 + Vec3::Y * 3.0;
        let p1_top = p1 + Vec3::Y * 3.0;
        world.insert([p0, p1, p1_top], None);
        world.insert([p0, p1_top, p0_top], None);
    }
    let nearby = world.at(BillboardBasis::new(Vec3::Z));
    // Match Italy 10 run 4 speed (~55 km/h = 15.3 m/s) and slight yaw into the wall.
    car.set_rolling_velocity(vec2(0.8, 15.3), axles);
    car.angular_speed = vec3(0.0, 1.2, 0.0);
    let mut crawl_streak = 0usize;
    let start_z = car.position.z;
    for tick in 0..30 {
        let prev_pos = car.position;
        let prev_speed = car.horizontal_speed();
        assert!(car.step(Controls::default(), &terrain, nearby, &collider, axles));
        assert!(
            !nearby.overlaps(&collider, car.pose()),
            "overlap against segmented wall at tick {tick}"
        );
        let delta = car.position - prev_pos;
        assert!(
            delta.z > 0.0,
            "backward rollback along wall at tick {tick}: dz={:.4} (vz={:.2})",
            delta.z,
            car.velocity.z
        );
        let ds = delta.length();
        let expected_ds = prev_speed * STEP;
        if prev_speed > 8.0 {
            if ds < expected_ds * 0.55 {
                crawl_streak += 1;
            } else {
                crawl_streak = 0;
            }
            assert!(
                crawl_streak < 3,
                "multi-tick crawl at tick {tick}: ds={ds:.4} vs expected={expected_ds:.4} (speed={prev_speed:.2}, hits={})",
                car.scenery_hits
            );
        }
        assert!(
            car.scenery_hits < 6,
            "exhausted slide iteration cap at tick {tick}: hits={}",
            car.scenery_hits
        );
    }
    assert!(
        car.position.z - start_z > 2.5,
        "car stalled against segmented wall: progressed {:.2} m in 30 ticks",
        car.position.z - start_z
    );
    assert!(
        car.horizontal_speed() > 8.0,
        "excessive wall-suck speed loss: {:.2} m/s",
        car.horizontal_speed()
    );
}

#[test]
fn low_yaw_rate_and_pitched_rotational_wall_contact_applies_impulse_and_releases() {
    let (_, _, axles) = setup(0.0);
    let collider = box_collider(vec3(0.8, 0.0, 1.8), 0.0, 1.2);
    let mut world = Obstacles::default();
    let wall = [
        vec3(0.85, -1.0, -10.0),
        vec3(0.85, 3.0, -10.0),
        vec3(0.85, 3.0, 10.0),
    ];
    let wall2 = [
        vec3(0.85, -1.0, -10.0),
        vec3(0.85, 3.0, 10.0),
        vec3(0.85, -1.0, 10.0),
    ];
    world.insert(wall, None);
    world.insert(wall2, None);
    let nearby = world.at(BillboardBasis::new(Vec3::Z));
    let ground = Ground {
        height: 0.0,
        normal: Vec3::Y,
        surface: crate::drive::terrain::ASPHALT,
    };

    // Sub-case (a): low yaw rate (0.8 rad/s <= 1.5) swings front corner into wall.
    {
        let mut car = Car::at_start(vec3(0.0, 0.2, 0.0), 0.0, ground, axles);
        car.position = vec3(0.0, 0.2, 0.0);
        car.angular_speed = vec3(0.0, 0.8, 0.0);
        car.set_rotation(Quat::from_rotation_y(0.08));
        assert!(nearby.overlaps(&collider, car.pose()));

        car.resolve_static_scenery_overlap(nearby, &collider, axles);
        assert!(!nearby.overlaps(&collider, car.pose()));
        assert!(
            car.scenery_hits > 0,
            "low yaw rate rotational contact should record a scenery hit"
        );
        assert!(
            car.angular_speed.y < 0.8,
            "low yaw rate into wall should be damped/reversed (got {})",
            car.angular_speed.y
        );
        assert!(
            car.impacts.scenery.strength > 0.0 || car.impacts.scrape.strength > 0.0,
            "low yaw rate rotational contact should record an impact"
        );
    }

    // Sub-case (b): pitched/rolling orientation rotates roof edge into wall.
    {
        let mut car = Car::at_start(vec3(0.0, 0.2, 0.0), 0.0, ground, axles);
        car.position = vec3(0.0, 0.2, 0.0);
        car.pitch = -0.15;
        car.angular_speed = vec3(0.0, 0.0, -1.0);
        car.roll = -0.12;
        assert!(nearby.overlaps(&collider, car.pose()));

        car.resolve_static_scenery_overlap(nearby, &collider, axles);
        assert!(!nearby.overlaps(&collider, car.pose()));
        assert!(
            car.scenery_hits > 0,
            "roll/pitch rotational contact should record a scenery hit"
        );
        assert!(
            car.angular_speed.z > -1.0,
            "roll rate into wall should be damped/reversed (got {})",
            car.angular_speed.z
        );
    }
}

#[test]
fn concave_wall_corner_reconciles_velocity_with_blocked_position() {
    let (terrain, mut car, axles) = setup(0.0);
    let collider = box_collider(vec3(0.85, 0.0, 1.8), -0.35, 0.85);
    let mut world = Obstacles::default();
    // Acute corner formed by two walls meeting at (0.85, z=2.0).
    world.insert(
        [
            vec3(0.85, -1.0, -5.0),
            vec3(0.85, -1.0, 2.0),
            vec3(0.85, 3.0, 2.0),
        ],
        None,
    );
    world.insert(
        [
            vec3(0.85, -1.0, -5.0),
            vec3(0.85, 3.0, 2.0),
            vec3(0.85, 3.0, -5.0),
        ],
        None,
    );
    world.insert(
        [
            vec3(-5.0, -1.0, 2.0),
            vec3(0.85, -1.0, 2.0),
            vec3(0.85, 3.0, 2.0),
        ],
        None,
    );
    world.insert(
        [
            vec3(-5.0, -1.0, 2.0),
            vec3(0.85, 3.0, 2.0),
            vec3(-5.0, 3.0, 2.0),
        ],
        None,
    );
    let nearby = world.at(BillboardBasis::new(Vec3::Z));
    car.set_rolling_velocity(vec2(8.0, 12.0), axles);
    for tick in 0..10 {
        assert!(car.step(Controls::default(), &terrain, nearby, &collider, axles));
        assert!(
            !nearby.overlaps(&collider, car.pose()),
            "overlap in concave corner at tick {tick}"
        );
    }
    assert!(
        car.velocity.x <= 0.5 && car.velocity.z <= 0.5,
        "phantom velocity persisted into concave corner: {:?}",
        car.velocity
    );
}

#[test]
fn impact_reverses_yaw_before_committing_rotation_into_wall() {
    let (terrain, mut car, axles) = setup(0.0);
    let collider = box_collider(vec3(0.85, 0.0, 1.8), -0.35, 0.85);
    let mut world = Obstacles::default();
    // Vertical wall right next to the car's left (+X) front side.
    world.insert(
        [
            vec3(0.90, -1.0, -8.0),
            vec3(0.90, -1.0, 8.0),
            vec3(0.90, 3.0, 8.0),
        ],
        None,
    );
    world.insert(
        [
            vec3(0.90, -1.0, -8.0),
            vec3(0.90, 3.0, 8.0),
            vec3(0.90, 3.0, -8.0),
        ],
        None,
    );
    let nearby = world.at(BillboardBasis::new(Vec3::Z));
    car.set_rolling_velocity(vec2(8.0, 12.0), axles);
    car.angular_speed = vec3(0.0, 1.2, 0.0);
    let initial_heading = car.heading;
    let initial_z = car.position.z;

    assert!(car.step(Controls::default(), &terrain, nearby, &collider, axles));
    assert!(car.scenery_hits > 0, "expected impact with wall");
    assert!(!nearby.overlaps(&collider, car.pose()));
    assert!(
        car.position.z > initial_z,
        "unexpected backward rollback on impact tick: dz={:.4}",
        car.position.z - initial_z
    );
    let d_heading = (car.heading - initial_heading + std::f32::consts::PI)
        .rem_euclid(std::f32::consts::TAU)
        - std::f32::consts::PI;
    // With pre-impact rotation committed blindly, heading would advance by ~1.2 * STEP = +0.010 rad.
    assert!(
        d_heading < 0.008,
        "heading should reflect post-impact yaw rather than full pre-impact +1.2 rad/s: d_heading={d_heading:.5}"
    );
}

#[test]
fn belly_landing_on_segmented_guardrail_slides_and_supports_without_rollback_or_teleport() {
    let (terrain, mut car, axles) = setup(0.0);
    let collider = box_collider(vec3(0.85, 0.0, 1.9), -0.35, 0.85);
    let mut world = Obstacles::default();
    // Segmented vertical guardrail along Z at x = 0.0 with 1 cm height/seam variation.
    let segments = [
        (-8.0_f32, -4.0_f32, 0.75_f32),
        (-4.0_f32, 0.0_f32, 0.75_f32),
        (0.0_f32, 4.0_f32, 0.76_f32),
        (4.0_f32, 8.0_f32, 0.75_f32),
        (8.0_f32, 12.0_f32, 0.76_f32),
    ];
    for (z0, z1, top_y) in segments {
        let a = vec3(0.0, 0.0, z0);
        let b = vec3(0.0, 0.0, z1);
        let c = vec3(0.0, top_y, z1);
        let d = vec3(0.0, top_y, z0);
        world.insert([a, b, c], None);
        world.insert([a, c, d], None);
    }
    let nearby = world.at(BillboardBasis::new(Vec3::Z));
    car.position = vec3(0.0, 1.15, 0.0);
    car.pitch = 0.03;
    car.roll = -0.02;
    car.velocity = vec3(0.2, -2.0, 8.0);
    car.update_wheel_poses(axles);

    let mut blocked_streak = 0usize;
    let start_z = car.position.z;
    for tick in 0..60 {
        let prev_pos = car.position;
        assert!(car.step(Controls::default(), &terrain, nearby, &collider, axles));
        assert!(
            !nearby.overlaps(&collider, car.pose()),
            "overlap persistant sur la glissière au tick {tick}"
        );
        let delta = car.position - prev_pos;
        assert!(
            delta.z >= -1e-3,
            "mini-rollback détecté au tick {tick} : dz={:.4}",
            delta.z
        );
        assert!(
            delta.x.abs() < 0.15,
            "téléportation latérale détectée au tick {tick} : dx={:.4}",
            delta.x
        );
        if car.position.x.abs() < 0.6 {
            assert!(
                car.position.y > 0.95,
                "la voiture a perdu son support vertical sur la glissière au tick {tick} : y={:.3}",
                car.position.y
            );
        }
        if car.scenery_blocked_pose {
            blocked_streak += 1;
            assert!(
                blocked_streak < 4,
                "scenery_blocked_pose persistant sur la glissière au tick {tick}"
            );
        } else {
            blocked_streak = 0;
        }
    }
    assert!(
        car.position.z - start_z > 2.5,
        "progression bloquée sur la glissière : {:.2} m en 60 ticks",
        car.position.z - start_z
    );
}

#[test]
fn stuck_belly_on_guardrail_depenetrates_upward_not_sideways() {
    let (_, mut car, axles) = setup(0.0);
    let collider = box_collider(vec3(0.85, 0.0, 1.9), -0.35, 0.85);
    let mut world = Obstacles::default();
    world.insert(
        [
            vec3(0.0, 0.0, -4.0),
            vec3(0.0, 0.0, 4.0),
            vec3(0.0, 0.75, 4.0),
        ],
        None,
    );
    world.insert(
        [
            vec3(0.0, 0.0, -4.0),
            vec3(0.0, 0.75, 4.0),
            vec3(0.0, 0.75, -4.0),
        ],
        None,
    );
    let nearby = world.at(BillboardBasis::new(Vec3::Z));
    // Belly at y = 1.08 - 0.35 = 0.73, overlapping guardrail top at y = 0.75 by 2 cm.
    car.position = vec3(0.0, 1.08, 0.0);
    car.update_wheel_poses(axles);
    assert!(nearby.overlaps(&collider, car.pose()));

    let before = car.position;
    assert!(
        car.resolve_static_scenery_overlap(nearby, &collider, axles),
        "le solveur doit sortir la voiture du haut de la glissière"
    );
    assert!(!nearby.overlaps(&collider, car.pose()));
    let delta = car.position - before;
    assert!(
        delta.y > 0.01 && delta.y < 0.08,
        "la sortie doit être verticale vers le haut (2 cm), pas : {delta:?}"
    );
    assert!(
        delta.x.abs() < 0.05,
        "la sortie ne doit pas téléporter latéralement : {delta:?}"
    );
}

#[test]
fn lateral_trunk_impacts_across_speeds_and_yaw_rates_never_freeze_or_catapult() {
    let (terrain, base_car, axles) = setup(0.0);
    let collider = box_collider(vec3(0.85, 0.0, 1.9), -0.35, 0.85);
    for radius in [0.06_f32, 0.15] {
        for speed_kmh in [30.0_f32, 60.0, 100.0] {
            for yaw_rate in [-4.0_f32, 4.0] {
                let mut world = Obstacles::default();
                let side = if yaw_rate > 0.0 { 1.0_f32 } else { -1.0_f32 };
                // Trunk right opposite the front wheel arch region.
                world.insert_trunk(vec3(side * (0.85 + radius + 0.18), -1.0, 1.25), 5.0, radius);
                let nearby = world.at(BillboardBasis::new(Vec3::Z));
                let mut car = base_car;
                let speed = speed_kmh / 3.6;
                car.set_rolling_velocity(vec2(side * speed * 0.45, speed * 0.89), axles);
                car.angular_speed = vec3(0.0, yaw_rate, 0.0);

                let mut frozen_streak = 0usize;
                for tick in 0..90 {
                    let prev_pos = car.position;
                    assert!(car.step(Controls::default(), &terrain, nearby, &collider, axles));
                    let delta = car.position - prev_pos;
                    assert!(
                        delta.length() < 0.35,
                        "teleport r={radius} v={speed_kmh} w={yaw_rate} tick={tick}: d={delta:?}"
                    );
                    assert!(
                        !nearby.overlaps(&collider, car.pose()),
                        "overlap r={radius} v={speed_kmh} w={yaw_rate} tick={tick}"
                    );
                    if delta.length() < 0.005 && car.velocity.length() > 2.0 {
                        frozen_streak += 1;
                    } else {
                        frozen_streak = 0;
                    }
                    assert!(
                        frozen_streak <= 2,
                        "frozen r={radius} v={speed_kmh} w={yaw_rate} tick={tick}"
                    );
                    if car.horizontal_speed() < 1.5 {
                        assert!(
                            car.velocity.y > -2.5,
                            "gravity windup vy={} r={radius} v={speed_kmh} w={yaw_rate} tick={tick}",
                            car.velocity.y
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn v_shaped_twin_trunks_lateral_impact_never_freezes_or_catapults() {
    let (terrain, mut car, axles) = setup(0.0);
    let collider = box_collider(vec3(0.85, 0.0, 1.9), -0.35, 0.85);
    let mut world = Obstacles::default();
    // Two thin trunks separated by 0.9 m forming a V-trap.
    world.insert_trunk(vec3(-0.65, -1.0, 3.2), 6.0, 0.09);
    world.insert_trunk(vec3(0.25, -1.0, 3.5), 6.0, 0.09);
    let nearby = world.at(BillboardBasis::new(Vec3::Z));
    car.set_rolling_velocity(vec2(-5.5, 19.5), axles);
    car.angular_speed = vec3(0.0, 3.2, 0.0);

    let mut frozen_streak = 0usize;
    for tick in 0..240 {
        let prev_pos = car.position;
        assert!(car.step(Controls::default(), &terrain, nearby, &collider, axles));
        let delta = car.position - prev_pos;
        assert!(delta.length() < 0.35, "teleport in V-trunks at tick {tick}: {delta:?}");
        assert!(!nearby.overlaps(&collider, car.pose()), "overlap in V-trunks at tick {tick}");
        if delta.length() < 0.005 && car.velocity.length() > 2.0 {
            frozen_streak += 1;
        } else {
            frozen_streak = 0;
        }
        assert!(frozen_streak <= 2, "freeze in V-trunks at tick {tick} (v={:?})", car.velocity);
        if car.horizontal_speed() < 1.5 {
            assert!(car.velocity.y > -2.5, "gravity windup in V-trunks at tick {tick}: vy={}", car.velocity.y);
        }
    }

    let mut rev = car;
    for _ in 0..120 {
        assert!(rev.step(
            Controls { brake: 1.0, ..Default::default() },
            &terrain,
            nearby,
            &collider,
            axles
        ));
    }
    let mut fwd = car;
    for _ in 0..120 {
        assert!(fwd.step(
            Controls { accelerate: 1.0, ..Default::default() },
            &terrain,
            nearby,
            &collider,
            axles
        ));
    }
    let escape_dist = rev.position.xz().distance(car.position.xz())
        .max(fwd.position.xz().distance(car.position.xz()));
    assert!(escape_dist > 1.5, "car should remain drivable after V-trunk hit (escape={escape_dist:.2} m)");
}

#[test]
fn deeply_embedded_trunk_depenetrates_smoothly_without_inversion_or_teleport() {
    let (terrain, mut car, axles) = setup(0.0);
    let collider = box_collider(vec3(0.85, 0.0, 1.9), -0.35, 0.85);
    let mut world = Obstacles::default();
    // Trunk deeply inside +X side of car (depth = 0.30 + 0.08 = 0.38 m).
    world.insert_trunk(vec3(0.55, -1.0, 0.0), 5.0, 0.08);
    let nearby = world.at(BillboardBasis::new(Vec3::Z));
    assert!(nearby.overlaps(&collider, car.pose()));

    let start_x = car.position.x;
    for tick in 0..4 {
        let prev_pos = car.position;
        assert!(car.step(Controls::default(), &terrain, nearby, &collider, axles));
        let delta = car.position - prev_pos;
        assert!(delta.length() < 0.35, "depenetration teleport at tick {tick}: {delta:?}");
        assert!(
            car.position.x <= prev_pos.x + 1e-3,
            "inverted push direction at tick {tick}: prev_x={}, x={}",
            prev_pos.x,
            car.position.x
        );
    }
    assert!(car.position.x < start_x - 0.35, "expected exit toward -X");
    assert!(!nearby.overlaps(&collider, car.pose()), "deep trunk should clear cleanly within 4 ticks");
}

#[test]
fn narrow_grove_low_arch_and_lateral_banner_hit() {
    let (terrain, base_car, axles) = setup(0.0);
    let mut car_tris = Vec::new();
    let half = vec3(0.985, 0.0, 1.9);
    let c = [
        vec3(-half.x, -0.35, -half.z), vec3(half.x, -0.35, -half.z),
        vec3(half.x, -0.35, half.z), vec3(-half.x, -0.35, half.z),
        vec3(-half.x, 0.85, -half.z), vec3(half.x, 0.85, -half.z),
        vec3(half.x, 0.85, half.z), vec3(-half.x, 0.85, half.z),
    ];
    for [i, j, k] in [
        [0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7],
        [1, 2, 6], [1, 6, 5], [0, 4, 7], [0, 7, 3],
        [2, 3, 7], [2, 7, 6], [0, 1, 5], [0, 5, 4],
    ] {
        car_tris.push([c[i], c[j], c[k]]);
    }
    let collider = CarCollider::single(car_tris);

    // 1. Grove with 1.6 cm clearance per side (trunk edge at +/- 1.001 m vs body +/- 0.985 m).
    let mut grove = Obstacles::default();
    grove.insert_trunk(vec3(-1.131, -1.0, 5.0), 6.0, 0.13);
    grove.insert_trunk(vec3(1.131, -1.0, 6.0), 6.0, 0.13);
    let nearby = grove.at(BillboardBasis::new(Vec3::Z));
    assert!(nearby.cast(&collider, base_car.pose(), Vec3::Z * 12.0).is_none());

    // 2. Low overhead arch clearing roof by 10 cm.
    let mut arch = Obstacles::default();
    let roof_y = base_car.position.y + 0.85;
    let arch_y = roof_y + 0.10;
    arch.insert([vec3(-3.0, arch_y, 4.0), vec3(3.0, arch_y, 4.0), vec3(3.0, arch_y + 1.0, 4.0)], None);
    assert!(arch.at(BillboardBasis::new(Vec3::Z)).cast(&collider, base_car.pose(), Vec3::Z * 10.0).is_none());

    // 3. Thin vertical banner struck laterally at 100 km/h.
    let mut banner = Obstacles::default();
    banner.insert([vec3(1.1, -1.0, 0.0), vec3(1.1, 2.5, 0.0), vec3(1.1, 2.5, 4.0)], None);
    banner.insert([vec3(1.1, -1.0, 0.0), vec3(1.1, 2.5, 4.0), vec3(1.1, -1.0, 4.0)], None);
    let b_nearby = banner.at(BillboardBasis::new(Vec3::Z));
    let mut car = base_car;
    car.set_rolling_velocity(vec2(27.8, 0.0), axles);
    for tick in 0..30 {
        assert!(car.step(Controls::default(), &terrain, b_nearby, &collider, axles));
        assert!(!b_nearby.overlaps(&collider, car.pose()), "banner overlap at tick {tick}");
    }
    assert!(car.position.x < 0.2, "thin banner must stop high-speed lateral impact");
}

fn terrain_from_height_fn(surface: u16, height: impl Fn(f32, f32) -> f32) -> Terrain {
    let min = -6.0_f32;
    let max = 6.0_f32;
    let cells = 24usize;
    let step = (max - min) / cells as f32;
    let mut vertices = Vec::with_capacity((cells + 1) * (cells + 1));
    for iz in 0..=cells {
        let z = min + iz as f32 * step;
        for ix in 0..=cells {
            let x = min + ix as f32 * step;
            vertices.push(vec3(x, height(x, z), z));
        }
    }
    let mut tris = Vec::with_capacity(cells * cells * 2);
    let stride = cells + 1;
    for iz in 0..cells {
        for ix in 0..cells {
            let i00 = iz * stride + ix;
            let i10 = i00 + 1;
            let i01 = i00 + stride;
            let i11 = i01 + 1;
            tris.push([i00, i01, i10]);
            tris.push([i10, i01, i11]);
        }
    }
    Terrain::from_geometry(vertices, [(surface, tris)])
}

#[test]
fn settle_at_spawn_seats_all_four_wheels_on_flat_sloped_banked_and_crested_terrain() {
    let obstacles = Obstacles::default();
    let nearby = obstacles.at(BillboardBasis::new(Vec3::Z));
    let collider = CarCollider::single(Vec::new());
    let default_axles = Axles::new(
        [
            vec3(0.76, -0.323, 1.16),
            vec3(-0.76, -0.323, 1.16),
            vec3(0.76, -0.323, -1.29),
            vec3(-0.76, -0.323, -1.29),
        ],
        [0.327; 4],
    );

    // 1. Flat terrain: exact static ride height, 4 loaded wheels, zero drift/velocity/impacts.
    let (flat, mut car, axles) = setup(0.0);
    let expected_y = axles.static_ride_height_for(car.tires);
    let start_xz = car.position.xz();
    let start_heading = car.heading;
    car.settle_at_spawn(&flat, nearby, &collider, axles);
    assert!((car.position.y - expected_y).abs() < 0.004, "y={} expected={expected_y}", car.position.y);
    assert!(car.position.xz().distance(start_xz) < 1e-6);
    assert!((car.heading - start_heading).abs() < 1e-6);
    assert_eq!(car.velocity, Vec3::ZERO);
    assert_eq!(car.angular_speed, Vec3::ZERO);
    assert_eq!(car.impacts.ground.energy_j, 0.0);
    assert!(car.suspension_contacts.iter().all(|c| c.tire_load > 1_500.0));

    // 2. Steep longitudinal slopes (uphill and downhill ~14 deg) and lateral bank (~12 deg).
    let pitch_slope = 14.0_f32.to_radians().tan();
    let bank_slope = 12.0_f32.to_radians().tan();
    for (label, terrain, expected_pitch, expected_roll) in [
        (
            "uphill 14°",
            terrain_from_height_fn(13, |_, z| pitch_slope * z),
            -14.0_f32.to_radians(),
            0.0_f32,
        ),
        (
            "downhill 14°",
            terrain_from_height_fn(13, |_, z| -pitch_slope * z),
            14.0_f32.to_radians(),
            0.0_f32,
        ),
        (
            "banked 12°",
            terrain_from_height_fn(13, |x, _| bank_slope * x),
            0.0_f32,
            12.0_f32.to_radians(),
        ),
    ] {
        let g = terrain.ground(Vec2::ZERO, 0.0).unwrap();
        let mut c = Car::at_start(Vec3::ZERO, 0.0, g, default_axles);
        c.settle_at_spawn(&terrain, nearby, &collider, default_axles);
        assert!(c.position.xz().length() < 1e-6, "{label}: xz drifted {:?}", c.position.xz());
        assert!(c.heading.abs() < 1e-6, "{label}: heading drifted {}", c.heading);
        assert_eq!(c.velocity, Vec3::ZERO);
        assert_eq!(c.angular_speed, Vec3::ZERO);
        assert_eq!(c.impacts.ground.energy_j, 0.0);
        assert!(
            (c.pitch - expected_pitch).abs() < 0.03,
            "{label}: pitch={} expected={expected_pitch}",
            c.pitch
        );
        assert!(
            (c.roll - expected_roll).abs() < 0.03,
            "{label}: roll={} expected={expected_roll}",
            c.roll
        );
        assert!(
            c.suspension_contacts.iter().all(|s| s.tire_load > 1_000.0),
            "{label}: loads={:?}",
            c.suspension_contacts.map(|s| s.tire_load)
        );
    }

    // 3. Non-planar terrain: crest + asymmetric +10 cm bump under front-left wheel.
    let bumpy = terrain_from_height_fn(13, |x, z| {
        let crest = -0.025 * z * z;
        let dx = x - 0.76;
        let dz = z - 1.16;
        let fl_bump = 0.10 * (-(dx * dx + dz * dz) / 0.18).exp();
        crest + fl_bump
    });
    let g = bumpy.ground(Vec2::ZERO, 0.0).unwrap();
    let mut c = Car::at_start(Vec3::ZERO, 0.0, g, default_axles);
    c.settle_at_spawn(&bumpy, nearby, &collider, default_axles);
    assert!(c.position.xz().length() < 1e-6);
    assert!(c.heading.abs() < 1e-6);
    assert_eq!(c.impacts.ground.energy_j, 0.0);
    assert!(
        c.suspension_contacts.iter().all(|s| s.tire_load > 500.0),
        "bumpy crest loads={:?}",
        c.suspension_contacts.map(|s| s.tire_load)
    );
    assert!(
        c.pitch < 0.0 && c.roll > 0.0,
        "FL bump should raise nose & left side: pitch={} roll={}",
        c.pitch,
        c.roll
    );

    // 4. Steep icy slope (15 deg where tan(15°) > mu): staged constraint holds XZ & heading exactly.
    let ice_slope = 15.0_f32.to_radians().tan();
    let ice = terrain_from_height_fn(crate::drive::terrain::ICE, |_, z| -ice_slope * z);
    let g = ice.ground(Vec2::ZERO, 0.0).unwrap();
    let mut iced = Car::at_start(Vec3::ZERO, 0.35, g, default_axles);
    iced.settle_at_spawn(&ice, nearby, &collider, default_axles);
    let anchor = super::StagingAnchor {
        position_xz: iced.position.xz(),
        heading: iced.heading,
    };
    for _ in 0..240 {
        assert!(iced.step_staged(anchor, Controls::default(), &ice, nearby, &collider, default_axles));
    }
    assert!(iced.position.xz().distance(anchor.position_xz) < 1e-6);
    assert!((iced.heading - anchor.heading).abs() < 1e-6);
    assert_eq!(iced.velocity.x, 0.0);
    assert_eq!(iced.velocity.z, 0.0);
}

#[test]
fn staged_countdown_transition_to_driving_has_no_vertical_drop_or_bounce() {
    let obstacles = Obstacles::default();
    let nearby = obstacles.at(BillboardBasis::new(Vec3::Z));
    let collider = CarCollider::single(Vec::new());
    let axles = Axles::new(
        [
            vec3(0.76, -0.323, 1.16),
            vec3(-0.76, -0.323, 1.16),
            vec3(0.76, -0.323, -1.29),
            vec3(-0.76, -0.323, -1.29),
        ],
        [0.327; 4],
    );
    let terrain = terrain_from_height_fn(13, |x, z| 0.10 * z + 0.08 * x - 0.015 * z * z);
    let g = terrain.ground(Vec2::ZERO, 0.0).unwrap();
    let mut car = Car::at_start(Vec3::ZERO, 0.0, g, axles);
    car.settle_at_spawn(&terrain, nearby, &collider, axles);
    let anchor = super::StagingAnchor {
        position_xz: car.position.xz(),
        heading: car.heading,
    };
    let settled_y = car.position.y;
    let staging_ctrl = Controls {
        accelerate: 1.0,
        steer: 0.65,
        ..Controls::default()
    };
    for _ in 0..240 {
        car.powertrain.stage_start(staging_ctrl.accelerate);
        assert!(car.step_staged(anchor, staging_ctrl, &terrain, nearby, &collider, axles));
    }
    assert!(car.steering.abs() > 0.25, "steering should respond while staged: {}", car.steering);
    assert!(car.cockpit.throttle > 0.95, "throttle pedal should animate while staged: {}", car.cockpit.throttle);
    assert!(car.position.xz().distance(anchor.position_xz) < 1e-6);
    assert!((car.heading - anchor.heading).abs() < 1e-6);
    assert!((car.position.y - settled_y).abs() < 0.01);

    // Transition to driving at GO: no vertical slam or bounce.
    car.powertrain.release_start();
    let mut max_y_jump = 0.0_f32;
    let mut max_ground_energy = 0.0_f32;
    for _ in 0..60 {
        assert!(car.step(Controls::default(), &terrain, nearby, &collider, axles));
        max_y_jump = max_y_jump.max((car.position.y - settled_y).abs());
        max_ground_energy = max_ground_energy.max(car.impacts.ground.energy_j);
    }
    assert_eq!(max_ground_energy, 0.0, "unexpected ground impact at GO: {max_ground_energy}");
    assert!(max_y_jump < 0.05, "unexpected vertical jump/drop after GO: {max_y_jump}");
}

#[test]
fn staged_physics_adapts_live_to_ride_height_change() {
    let obstacles = Obstacles::default();
    let nearby = obstacles.at(BillboardBasis::new(Vec3::Z));
    let collider = CarCollider::single(Vec::new());
    let (terrain, mut car, mut axles) = setup(0.0);
    car.settle_at_spawn(&terrain, nearby, &collider, axles);
    let anchor = super::StagingAnchor {
        position_xz: car.position.xz(),
        heading: car.heading,
    };
    let base_y = car.position.y;
    let mut raised = CarSetup::default();
    raised.set_position(Adjustment::Suspension, -2);
    axles.tune_suspension(raised);
    let expected_delta = axles.ride_height_offset;
    assert!(expected_delta.abs() > 0.01);
    for _ in 0..240 {
        assert!(car.step_staged(anchor, Controls::default(), &terrain, nearby, &collider, axles));
    }
    assert!(car.position.xz().distance(anchor.position_xz) < 1e-6);
    assert!((car.heading - anchor.heading).abs() < 1e-6);
    assert!(
        ((car.position.y - base_y) - expected_delta).abs() < 0.008,
        "dy={} expected={expected_delta}",
        car.position.y - base_y
    );
}

#[test]
fn tire_model_hydroplaning_wet_gravel_and_dry_tarmac_at_vehicle_level() {
    use crate::drive::terrain::{ASPHALT, GRAVEL_ROAD_A};

    let brake_speed_after = |surface: u16, tires: Tires, wetness: f32, v0: f32, steps: usize| {
        let (terrain, _, axles) = setup_on_surface(0.0, surface);
        let mut s = CarSetup::default();
        s.tires = tires;
        let mut car = Car::at_start_with_setup(
            Vec3::ZERO,
            0.0,
            terrain.ground(Vec2::ZERO, 0.0).unwrap(),
            axles,
            s,
            Powertrain::new(s),
        );
        car.surface_wetness = wetness;
        car.set_rolling_velocity(vec2(0.0, v0), axles);
        run(
            &mut car,
            Controls {
                brake: 1.0,
                brake_only: true,
                ..Controls::default()
            },
            &terrain,
            axles,
            steps,
        );
        car.horizontal_speed()
    };

    let corner_lat_g = |surface: u16, tires: Tires, wetness: f32, v0: f32| {
        let (terrain, _, axles) = setup_on_surface(0.0, surface);
        let mut s = CarSetup::default();
        s.tires = tires;
        let mut car = Car::at_start_with_setup(
            Vec3::ZERO,
            0.0,
            terrain.ground(Vec2::ZERO, 0.0).unwrap(),
            axles,
            s,
            Powertrain::new(s),
        );
        car.surface_wetness = wetness;
        car.set_rolling_velocity(vec2(0.0, v0), axles);
        run(
            &mut car,
            Controls {
                steer: 0.45,
                ..Controls::default()
            },
            &terrain,
            axles,
            90,
        );
        // Lateral speed built up from straight-ahead heading (approx lateral cornering grip).
        car.velocity.x.abs()
    };

    // High-speed wet asphalt (36 m/s ~ 130 km/h): WetTarmac brakes and corners far better than DryTarmac.
    let wet_slick_brake = brake_speed_after(ASPHALT, Tires::DryTarmac, 1.0, 36.0, 180);
    let wet_rain_brake = brake_speed_after(ASPHALT, Tires::WetTarmac, 1.0, 36.0, 180);
    assert!(
        wet_rain_brake + 5.0 < wet_slick_brake,
        "at 130 km/h in heavy rain, WetTarmac ({wet_rain_brake:.2}) should brake far better than DryTarmac ({wet_slick_brake:.2})"
    );
    let wet_slick_lat = corner_lat_g(ASPHALT, Tires::DryTarmac, 1.0, 36.0);
    let wet_rain_lat = corner_lat_g(ASPHALT, Tires::WetTarmac, 1.0, 36.0);
    assert!(
        wet_rain_lat > wet_slick_lat + 2.0,
        "at 130 km/h in heavy rain, WetTarmac ({wet_rain_lat:.2}) should turn far better than DryTarmac ({wet_slick_lat:.2})"
    );

    // Wet gravel (full rain): WetGravel beats DryGravel in braking.
    let wet_dg_brake = brake_speed_after(GRAVEL_ROAD_A, Tires::DryGravel, 1.0, 25.0, 150);
    let wet_wg_brake = brake_speed_after(GRAVEL_ROAD_A, Tires::WetGravel, 1.0, 25.0, 150);
    assert!(
        wet_wg_brake + 0.5 < wet_dg_brake,
        "in heavy rain on gravel, WetGravel ({wet_wg_brake:.2}) should brake better than DryGravel ({wet_dg_brake:.2})"
    );

    // Dry asphalt: DryTarmac dominates Snow in braking and cornering.
    let dry_tarmac_brake = brake_speed_after(ASPHALT, Tires::DryTarmac, 0.0, 28.0, 150);
    let dry_snow_brake = brake_speed_after(ASPHALT, Tires::Snow, 0.0, 28.0, 150);
    assert!(
        dry_tarmac_brake + 5.5 < dry_snow_brake,
        "on dry asphalt, DryTarmac ({dry_tarmac_brake:.2}) should crush Snow ({dry_snow_brake:.2})"
    );
    let dry_tarmac_lat = corner_lat_g(ASPHALT, Tires::DryTarmac, 0.0, 28.0);
    let dry_snow_lat = corner_lat_g(ASPHALT, Tires::Snow, 0.0, 28.0);
    assert!(
        dry_tarmac_lat > dry_snow_lat + 2.5,
        "on dry asphalt, DryTarmac ({dry_tarmac_lat:.2}) should corner far better than Snow ({dry_snow_lat:.2})"
    );
}
