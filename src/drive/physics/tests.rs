use super::chassis::midpoint_tire_reaction;
use super::steering::{
    STEERING_ASSIST_FULL_TORQUE_NM, STEERING_ASSIST_LIMIT, steering_alignment_bias,
};
use super::*;
use crate::CollisionMesh;
use crate::drive::{
    Adjustment, CarSetup,
    obstacles::{BillboardBasis, CarCollider, Obstacles},
    suspension::{Axles, GRAVITY, SPRUNG_MASS, STEERING_LOCK},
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
            [-2000.0, 2000.0, slope],
            [2000.0, 2000.0, slope],
            [-2000.0, -2000.0, -slope],
            [2000.0, -2000.0, -slope],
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
            let target = base_axles.ride_height + heights[detent as usize] as f32 * 0.001;
            assert!((car.position.y - target).abs() < 1e-6);
            for (i, (wheel, strut)) in car.wheels.into_iter().zip(axles.wheels).enumerate() {
                let hub_offset = strut.pose(wheel.travel, 0.0).offset.y;
                assert!((car.position.y + hub_offset - base_axles.ride_height).abs() < 1e-6);
                let force = strut.suspension_force(wheel, 0.0);
                let sprung_load = strut.static_load - strut.setup.unsprung_mass * GRAVITY;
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
                (car.position.y - target).abs() < 0.002,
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
            .flat_map(|(z, height)| [[-5.0, -z, height], [5.0, -z, height]])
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
            .flat_map(|(z, height)| [[-5.0, -z, height], [5.0, -z, height]])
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
                *steps = if braking_slip > 0.25 { *steps + 1 } else { 0 };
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
            [-10.0, 10.0, 0.0],
            [0.0, 10.0, 0.0],
            [10.0, 10.0, 0.0],
            [-10.0, -10.0, 0.0],
            [0.0, -10.0, 0.0],
            [10.0, -10.0, 0.0],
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
    assert!(car.position.x > 1.0 && car.heading > 0.20);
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
        assert_eq!(moving.horizontal_velocity(), Vec2::Y * speed);
        let extra_force = (moving.velocity.y - stopped.velocity.y) * SPRUNG_MASS / STEP;
        assert!((extra_force + front_load + rear_load).abs() < 0.003);
        let expected_pitch_rate = ((axles.axle_z[0] - axles.center_of_mass.z) * front_load
            + (axles.axle_z[1] - axles.center_of_mass.z) * rear_load)
            / CHASSIS_INERTIA.x
            * STEP;
        assert!(
            (moving.angular_speed.x - stopped.angular_speed.x - expected_pitch_rate).abs()
                < 1e-6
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
    let dv = tilted.velocity - airflow - still.velocity;
    let up = start.rotation() * Vec3::Y;
    let dv_up = dv.dot(up);
    let dv_perp = dv - up * dv_up;
    let aero_impulse = dv_perp * MASS + up * (dv_up * SPRUNG_MASS);
    assert!(aero_impulse.y < 0.0);
    assert!(aero_impulse.dot(airflow.normalize()).abs() < 0.003);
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
    assert!(car.horizontal_speed() < 0.001);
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
        .flat_map(|(z, h)| [[-5.0, -z, 0.0], [0.0, -z, 0.0], [1.0, -z, h], [5.0, -z, h]])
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
            .flat_map(|(z, height)| [[-5.0, -z, height], [5.0, -z, height]])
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
    for _ in 0..48 {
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
    // CollisionMesh vertices are [x, z, y] (Z-up HPC convention); Terrain::new reflects X.
    let seam_x = -axles.wheels[0].hub.x as f64;
    let bank_slope = 12.0_f64.to_radians().tan();
    let mesh = CollisionMesh {
        vertices: vec![
            [-20.0, -20.0, 0.0],
            [seam_x, -20.0, 0.0],
            [seam_x, 20.0, 0.0],
            [-20.0, 20.0, 0.0],
            [20.0, -20.0, (20.0 - seam_x) * bank_slope],
            [20.0, 20.0, (20.0 - seam_x) * bank_slope],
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
    assert!(car.step(Controls::default(), &terrain, nearby, &collider, axles));
    assert!(
        !nearby.overlaps(&collider, car.pose()),
        "une voiture encastrÃ©e dans une banniÃ¨re fine doit Ãªtre dÃ©gagÃ©e"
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
