use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use crate::frontend::{FinishExit, RaceInput, RaceOverlay, RaceResult, Telemetry, ViewDistance};
use crate::gamepad::{Gamepads, PadInput};
use crate::gfx::{
    Camera3D, Color, KeyCode, LensCameraProfile, Quat, Vec2, Vec3, WHITE, clear_background,
    draw_rectangle, draw_text, get_screen_data, is_key_down, is_key_pressed, mouse_wheel,
    screen_height, screen_width, set_camera, set_default_camera,
    set_lens_params, vec2, vec3,
};
use glam::{FloatExt, Vec3Swizzles};

use super::camera;
use super::development;
use super::effects;
use super::footprint;
use super::frame_log;
#[cfg(not(feature = "demo"))]
use super::map_sdk;
use super::physics::{self, Car, Controls, STEP};
use super::props::step_props;
use super::replay::Replay;
use super::review;
use super::route::{self, Route};
use super::session::{
    DriveSession, acoustic_camera, apply_step_impacts, billboard_basis, bound_controls,
    camera_target, chase_camera, listener_cone_and_distance,
};
use super::stage::PersistentCarState;
use super::terrain;
use super::vehicle;

const CAR_RESET_HOLD_S: f32 = 1.5;

fn advance_reset_hold(
    held: bool,
    hold_s: &mut f32,
    armed: &mut bool,
    dt: f32,
    active: bool,
) -> bool {
    if !active {
        *hold_s = 0.0;
        if !held {
            *armed = true;
        }
        return false;
    }
    if !held {
        *hold_s = 0.0;
        *armed = true;
        return false;
    }
    if !*armed {
        return false;
    }
    *hold_s += dt.max(0.0);
    if *hold_s >= CAR_RESET_HOLD_S {
        *hold_s = 0.0;
        *armed = false;
        return true;
    }
    false
}

fn recover_car_to_pose(session: &mut DriveSession, position_xz: Vec2, heading: f32) {
    session.sim.off_track_timer = 0.0;
    let ground = session
        .terrain
        .ground(position_xz, session.sim.car.position.y)
        .unwrap_or(terrain::Ground {
            height: session.sim.car.position.y,
            normal: Vec3::Y,
            surface: session.sim.car.surface,
        });
    let normal = Quat::from_rotation_y(-heading) * ground.normal;
    session.sim.car.position = vec3(
        position_xz.x,
        ground.height
            + session
                .scene
                .axles
                .static_ride_height_for(session.sim.car.tires),
        position_xz.y,
    );
    session.sim.car.heading = heading;
    session.sim.car.pitch = normal.z.atan2(normal.y);
    session.sim.car.roll = -normal.x.asin();
    session.sim.car.velocity = Vec3::ZERO;
    session.sim.car.angular_speed = Vec3::ZERO;
    session.sim.car.steering = 0.0;
    session.sim.car.steering_command = 0.0;
    for (wheel, strut) in session
        .sim
        .car
        .wheels
        .iter_mut()
        .zip(session.scene.axles.wheels)
    {
        wheel.travel = strut.static_travel;
        wheel.speed = 0.0;
        wheel.spin_rate = 0.0;
        wheel.contact_deflection = Vec2::ZERO;
        wheel.lateral_shear_m = 0.0;
        wheel.relaxed_slip = Vec2::ZERO;
        wheel.normalized_slip = 0.0;
    }
    session.sim.car.powertrain.output_spin = [0.0; 4];
    session.sim.car.powertrain.input_spin = 0.0;
    session.sim.car.powertrain.shaft_twist = [0.0; 4];
    session.sim.car.powertrain.shaft_torque = [0.0; 4];
    session.sim.car.powertrain.clutch = 0.0;
    session.sim.car.powertrain.selected_gear = 1;
    session.sim.car.powertrain.engine.reset_als();
    session.audio_fx.exhaust.reset();
    session.sim.car.impacts = physics::Impacts::default();
    session.sim.car.settle_at_spawn(
        &session.terrain,
        session.obstacles.at(session.camera.billboard),
        &session.scene.collider,
        session.scene.axles,
    );
    session.sim.previous_car = session.sim.car;
    session.camera.eye = chase_camera(&session.sim.car, &session.terrain);
    session.camera.head_motion.reset();
    session.scene.reset_motion_history();
    if let Some(audio) = session.audio_fx.audio.as_ref() {
        audio.reset_transients();
    }
}

pub(super) struct PhysicsStepOutput {
    pub(super) input: Controls,
    pub(super) particle_time: Duration,
    pub(super) physics_steps: u32,
    pub(super) impacts: physics::Impacts,
    pub(super) f9_pressed: bool,
    pub(super) driving: bool,
    pub(super) map_review_active: bool,
    pub(super) reset: bool,
}

pub(super) struct RenderFrameOutput {
    pub(super) cockpit_view: bool,
    pub(super) camera_end: Instant,
    pub(super) audio_end: Instant,
    pub(super) render_end: Instant,
    pub(super) size: (u32, u32),
    pub(super) submitted_particles: usize,
    pub(super) exit_review: bool,
    pub(super) cloth_ms: f64,
    pub(super) render_shadows_ms: f64,
    pub(super) render_mirrors_ms: f64,
    pub(super) render_scene_ms: f64,
    pub(super) render_ui_ms: f64,
}

#[allow(clippy::too_many_arguments)]
pub(super) fn step_race_physics(
    session: &mut DriveSession,
    race: &mut RaceOverlay<'_>,
    pad: &PadInput,
    paused: bool,
    mut reset: bool,
    real_frame_time: f32,
    frame_time: f32,
    profile_path: Option<&Path>,
    tire_profile_path: Option<&PathBuf>,
) -> PhysicsStepOutput {
    if is_key_pressed(KeyCode::F2) {
        session.dev.grip_overlay.cycle();
    }
    if is_key_pressed(KeyCode::F5) {
        session.dev.damage_overlay = !session.dev.damage_overlay;
    }
    if is_key_pressed(KeyCode::F8) {
        session.dev.development_mode = !session.dev.development_mode;
        crate::gfx::set_gpu_profile_consumer(
            crate::gfx::ProfileConsumer::DevHud,
            session.dev.development_mode,
        );
    }
    if !paused && is_key_pressed(KeyCode::O) {
        session.scene.panels_mut().toggle_openings();
    }
    if paused
        && is_key_pressed(KeyCode::F10)
        && let Some(path) = tire_profile_path
    {
        match footprint::Profile::read(path) {
            Ok(profile) => {
                session.sim.spawn.footprint_profile = profile;
                reset = true;
                eprintln!("Profil de pneu rechargé.");
            }
            Err(error) => eprintln!("Profil de pneu refusé : {error}"),
        }
    }
    if paused
        && is_key_pressed(KeyCode::F10)
        && let Some(path) = profile_path
    {
        let car_dir = path
            .parent()
            .filter(|dir| dir.join("car.json").is_file());
        if let Some(dir) = car_dir {
            let result = vehicle::read_manifest(dir)
                .map_err(|error| error.to_string())
                .and_then(|vehicle| {
                    let json = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
                    let mut axles = session.scene.axles.with_vehicle_and_profile(
                        vehicle.chassis,
                        vehicle.tarmac_suspension,
                        &json,
                    )?;
                    axles.underbody = vehicle.underbody(&axles);
                    Ok((vehicle, axles))
                });
            match result {
                Ok((vehicle, mut axles)) => {
                    axles.apply_suspension_setup(session.sim.setup);
                    session
                        .sim
                        .spawn
                        .update_spawn_suspension(session.scene.axles, axles);
                    session.sim.spawn.powertrain = vehicle.powertrain(session.sim.setup);
                    session.sim.spawn.footprint_profile =
                        vehicle.footprint_profile(session.sim.setup.tires);
                    if let Some(tire_path) = tire_profile_path
                        && let Ok(profile) = footprint::Profile::read(tire_path)
                    {
                        session.sim.spawn.footprint_profile = profile;
                    }
                    session.scene.axles = axles;
                    session
                        .sim
                        .live_tuning
                        .recapture_stock(&session.sim.spawn, &session.scene.axles);
                    reset = true;
                    eprintln!("Configuration véhicule rechargée (car.json + suspension.json).");
                }
                Err(error) => eprintln!("Configuration véhicule refusée : {error}"),
            }
        } else {
            let result = std::fs::read_to_string(path)
                .map_err(|error| error.to_string())
                .and_then(|json| session.scene.axles.with_profile(&json));
            match result {
                Ok(mut axles) => {
                    axles.apply_suspension_setup(session.sim.setup);
                    session
                        .sim
                        .spawn
                        .update_spawn_suspension(session.scene.axles, axles);
                    session.scene.axles = axles;
                    session
                        .sim
                        .live_tuning
                        .recapture_stock(&session.sim.spawn, &session.scene.axles);
                    reset = true;
                    eprintln!("Profil de suspension rechargé.");
                }
                Err(error) => eprintln!("Profil de suspension refusé : {error}"),
            }
        }
    }
    let f9_pressed = is_key_pressed(KeyCode::F9);
    if f9_pressed && let Some(log) = &mut session.dev.suspension_log {
        log.mark();
    }
    let recover_held = !session.sim.live_tuning.is_capturing_text()
        && (is_key_down(KeyCode::R)
            || is_key_down(KeyCode::Backspace)
            || pad.held(race.pad_buttons()[6]));
    #[cfg(not(feature = "demo"))]
    let map_review_active = session.dev.map_review.is_some();
    #[cfg(feature = "demo")]
    let map_review_active = false;
    let recover_active = !paused
        && !reset
        && !map_review_active
        && race.countdown() == Some(0.0)
        && session.replay.finish.is_none();
    let mut manual_recover = advance_reset_hold(
        recover_held,
        &mut session.sim.recover_hold_s,
        &mut session.sim.recover_hold_armed,
        frame_time,
        recover_active,
    );
    let mut pending_recovery: Option<Option<route::RecoveryPose>> = None;
    let mut input = if session.sim.live_tuning.is_capturing_text() {
        Controls::default()
    } else {
        bound_controls(race.keys())
    };
    input.accelerate = input.accelerate.max(pad.throttle);
    input.brake = input.brake.max(pad.brake);
    input.handbrake |= pad.held(race.pad_buttons()[0]);
    if input.steer == 0.0 {
        input.steer = pad.steer;
        input.steering_assist = pad.steering_assist;
    }
    let mut particle_time = Duration::ZERO;
    let mut staging_time = 0.0;
    let mut physics_steps = 0;
    if !paused && !reset && !map_review_active {
        let countdown = race.countdown();
        if countdown != Some(0.0) {
            let anchor = physics::StagingAnchor {
                position_xz: session.sim.spawn.position.xz(),
                heading: session.sim.spawn.heading,
            };
            staging_time = frame_time.min(countdown.unwrap_or(frame_time));
            session.sim.elapsed += staging_time;
            while session.sim.elapsed >= STEP {
                session.sim.elapsed -= STEP;
                physics_steps += 1;
                session.sim.previous_car = session.sim.car;
                session.sim.car.surface_wetness =
                    session.audio_fx.particles.wetness().clamp(0.0, 1.0);
                let already_at_launch_rpm = session
                    .sim
                    .car
                    .powertrain
                    .holding_launch_rpm(input.accelerate);
                session.sim.car.powertrain.stage_start(input.accelerate);
                session.sim.car.step_staged(
                    anchor,
                    input,
                    &session.terrain,
                    session.obstacles.at(session.camera.billboard),
                    &session.scene.collider,
                    session.scene.axles,
                );
                let launch_step = session.audio_fx.exhaust.update_launch(
                    session
                        .sim
                        .car
                        .powertrain
                        .holding_launch_rpm(input.accelerate),
                );
                session
                    .sim
                    .car
                    .powertrain
                    .engine
                    .inject_als_impulse(launch_step.als_impulse);
                session
                    .scene
                    .trigger_exhaust(&session.sim.car, launch_step.flash);
                session
                    .scene
                    .advance_exhaust(&session.sim.car, &mut session.audio_fx.exhaust_elapsed);
                let particle_start = Instant::now();
                session.audio_fx.particles.tick(
                    &session.sim.car,
                    &session.terrain,
                    session.camera.weather_eye,
                    false,
                    None,
                );
                particle_time += particle_start.elapsed();
                if countdown.is_none() {
                    race.stage_start(
                        already_at_launch_rpm
                            && session
                                .sim
                                .car
                                .powertrain
                                .holding_launch_rpm(input.accelerate),
                        STEP,
                    );
                }
            }
        }
        if let Some(remaining) = countdown {
            race.tick(real_frame_time);
            if remaining > 0.0 && race.countdown() == Some(0.0) {
                session.sim.elapsed = 0.0;
                session.sim.previous_car = session.sim.car;
                if session.replay.route.is_some() {
                    session.replay.replay = Some(Replay::new(session.sim.car));
                }
                let _ = session.audio_fx.exhaust.update_launch(false);
                session.sim.car.powertrain.release_start();
            }
        }
    }
    let driving = !paused && !reset && !map_review_active && race.countdown() == Some(0.0);
    let mut impacts = physics::Impacts::default();
    if driving {
        let dt = frame_time - staging_time;
        session.sim.elapsed += dt;
        session.sim.sim_clock_s += dt;
    }
    while session.sim.elapsed >= STEP && driving && !reset {
        session.sim.elapsed -= STEP;
        physics_steps += 1;
        session.sim.previous_car = session.sim.car;
        input.shift = race.manual.then(|| race.take_shift());
        session.sim.car.surface_wetness = session.audio_fx.particles.wetness().clamp(0.0, 1.0);
        if !session.sim.car.step(
            input,
            &session.terrain,
            session.obstacles.at(session.camera.billboard),
            &session.scene.collider,
            session.scene.axles,
        ) {
            reset = true;
        } else {
            let exhaust_step = session.audio_fx.exhaust.update(&session.sim.car.powertrain);
            let flashes = exhaust_step.flash;
            session
                .sim
                .car
                .powertrain
                .engine
                .inject_als_impulse(exhaust_step.als_impulse);
            session.scene.trigger_exhaust(&session.sim.car, flashes);
            session
                .scene
                .advance_exhaust(&session.sim.car, &mut session.audio_fx.exhaust_elapsed);
            let prop_fx = step_props(
                &mut session.props,
                &session.obstacles,
                &session.scene.collider,
                &session.terrain,
                session.camera.billboard,
                session.sim.previous_car.pose(),
                &mut session.sim.car,
                session.scene.axles,
                session.replay.replay.as_mut().map(Replay::prop_strikes),
            );
            for fx in prop_fx {
                session.audio_fx.particles.emit_soft_prop_burst(
                    fx.position,
                    fx.normal,
                    fx.velocity,
                    fx.intensity,
                    fx.straw,
                    fx.color,
                    &session.terrain,
                );
            }
            impacts.accumulate(session.sim.car.impacts);
            apply_step_impacts(
                &session.sim.car,
                session.scene.axles.chassis.mass_kg,
                &mut session.scene,
                Some(&mut session.sim.damage),
                &mut session.audio_fx.particles,
            );
            let panel_hits = session.scene.panels_mut().step(
                &session.sim.car,
                &session.terrain,
                Some(session.obstacles.at(session.camera.billboard)),
                STEP,
            );
            session.scene.sync_panel_collider();
            for ev in panel_hits {
                let car_vel = session.sim.car.velocity;
                let mut p_imp = physics::Impacts::default();
                if ev.is_scrape {
                    session.audio_fx.particles.emit_panel_sparks(
                        ev.world_point,
                        ev.world_normal,
                        car_vel,
                        ev.audio_strength,
                    );
                    if ev.audio_strength >= 2.2 {
                        // Genuine hard obstacle snag above threshold -> collision sound.
                        p_imp.scrape.record_with_energy(
                            ev.audio_strength,
                            ev.energy_j,
                            ev.local_point.x,
                            ev.world_point,
                            ev.world_normal,
                        );
                    } else {
                        // Normal ground/surface dragging -> smooth tire-scrub friction audio
                        // instead of repetitive collision thuds.
                        let corner = usize::from(ev.local_point.z < 0.0) * 2
                            + usize::from(ev.local_point.x < 0.0);
                        let scrub = (car_vel.length() * 0.45).clamp(1.8, 7.5);
                        session.sim.car.tire_contacts[corner].slip_speed =
                            session.sim.car.tire_contacts[corner].slip_speed.max(scrub);
                        if session.sim.car.tire_contacts[corner].surface == 0 {
                            session.sim.car.tire_contacts[corner].surface = session.sim.car.surface;
                        }
                    }
                } else {
                    if ev.audio_strength >= 0.8 {
                        session.audio_fx.particles.emit_panel_sparks(
                            ev.world_point,
                            ev.world_normal,
                            car_vel,
                            ev.audio_strength,
                        );
                    }
                    p_imp.scenery.record_with_energy(
                        ev.audio_strength,
                        ev.energy_j,
                        ev.local_point.x,
                        ev.world_point,
                        ev.world_normal,
                    );
                }
                impacts.accumulate(p_imp);
                if ev.energy_j > 0.0 {
                    let chassis_mass = session.scene.axles.chassis.mass_kg;
                    session.scene.shell_mut().apply_impact(
                        ev.local_point,
                        ev.local_normal,
                        ev.energy_j,
                        chassis_mass,
                    );
                }
                session.sim.car.velocity.x += ev.car_dv_xz.x;
                session.sim.car.velocity.z += ev.car_dv_xz.y;
                session.sim.car.angular_speed.y += ev.car_dyaw;
            }
            let hard_limits = session
                .sim
                .car
                .suspension_contacts
                .map(|c| c.hard_limit_force);
            session.sim.damage.step_mechanical_wear(hard_limits, STEP);
            let mut fx = session.sim.damage.effects();
            fx.aero_front_scale *= session.scene.shell().front_aero_scale();
            fx.aero_rear_scale *= session.scene.panels().rear_aero_scale();
            session.sim.car.damage = fx;
            let particle_start = Instant::now();
            session.audio_fx.particles.tick(
                &session.sim.car,
                &session.terrain,
                session.camera.weather_eye,
                true,
                Some(effects::ParticleScene {
                    previous_car: session.sim.previous_car.pose(),
                    collider: &session.scene.collider,
                    scenery: session.obstacles.at(session.camera.billboard),
                    props: &session.props,
                }),
            );
            particle_time += particle_start.elapsed();
            if let Some(log) = &mut session.dev.suspension_log {
                log.record(
                    input,
                    session.camera.billboard,
                    session.sim.previous_car,
                    session.sim.car,
                );
            }
            if let Some(route) = &mut session.replay.route {
                let crossed_finish = route.update(
                    session.sim.previous_car.position.xz(),
                    session.sim.car.position.xz(),
                    race.elapsed(),
                );
                if let Some(replay) = session.replay.replay.as_mut() {
                    replay.record(
                        session.sim.car,
                        session.audio_fx.exhaust.sound(),
                        flashes,
                        crossed_finish,
                    );
                }
                if crossed_finish {
                    let result = RaceResult {
                        time: race.elapsed(),
                        splits: route.split_times().to_vec(),
                        exit: FinishExit::Service,
                        car_state: PersistentCarState {
                            damage: session.sim.damage.clone(),
                            shell_offsets: session.scene.shell().offsets(),
                            broken_windows: session.audio_fx.particles.broken_windows(),
                            detached_panels: session.scene.panels().detached_flags(),
                        },
                    };
                    let forward = session.sim.car.forward();
                    session.replay.arrival_eye = session.sim.car.position
                        + vec3(forward.y, 0.0, -forward.x) * 9.0
                        + vec3(forward.x, 0.0, forward.y) * 6.0
                        + Vec3::Y * 2.5;
                    if let Some(ground) = session
                        .terrain
                        .ground(session.replay.arrival_eye.xz(), session.sim.car.position.y)
                    {
                        session.replay.arrival_eye.y =
                            session.replay.arrival_eye.y.max(ground.height + 1.7);
                    }
                    if let (Some(replay), Some(path)) = (
                        session.replay.replay.as_ref(),
                        session.replay.ghost_path.as_ref(),
                    ) {
                        let is_better = session
                            .replay
                            .ghost
                            .as_ref()
                            .is_none_or(|existing| result.time < existing.total_time_s);
                        if is_better {
                            let saved = replay.to_saved_replay(
                                &session.replay.stage_id,
                                &session.replay.car_id,
                                result.time,
                            );
                            if let Err(error) = saved.save(path) {
                                eprintln!("Sauvegarde replay fantôme impossible : {error}");
                            } else {
                                session.replay.ghost = Some(saved);
                            }
                        }
                    }
                    race.begin_replay(&result);
                    session.replay.finish = Some(result);
                    session.replay.finish_impacts = impacts;
                    session.sim.elapsed = 0.0;
                    break;
                }
                if let Some(word) =
                    route.next_call(session.sim.car.position.xz(), session.sim.car.velocity.length())
                {
                    race.call(word);
                }
                if !crossed_finish {
                    let up = session.sim.car.pose().rotation * Vec3::Y;
                    let upside_down = up.y < 0.25 && session.sim.car.velocity.length() < 1.0;
                    let off_track = matches!(
                        route.track_status(session.sim.car.position.xz()),
                        route::TrackStatus::OffTrack { .. }
                    );
                    if off_track || upside_down {
                        session.sim.off_track_timer += STEP;
                    } else {
                        session.sim.off_track_timer = 0.0;
                    }
                    if (manual_recover || session.sim.off_track_timer > 2.5)
                        && let Some(pose) = route.recovery_pose(session.sim.car.position.xz())
                    {
                        manual_recover = false;
                        pending_recovery = Some(Some(pose));
                        session.sim.elapsed = 0.0;
                        break;
                    }
                }
            }
        }
    }
    if pending_recovery.is_none() && manual_recover && recover_active {
        let route_pose = session
            .replay
            .route
            .as_ref()
            .and_then(|route| route.recovery_pose(session.sim.car.position.xz()));
        pending_recovery = Some(route_pose);
    }
    if let Some(maybe_pose) = pending_recovery {
        if let Some(pose) = maybe_pose {
            recover_car_to_pose(session, pose.position, pose.heading);
            if let Some(route) = &mut session.replay.route {
                route.align_after_recovery(pose.gate_index);
            }
            race.add_penalty(5.0);
        } else {
            let pos = session.sim.car.position.xz();
            let heading = session.sim.car.heading;
            recover_car_to_pose(session, pos, heading);
        }
    }
    PhysicsStepOutput {
        input,
        particle_time,
        physics_steps,
        impacts,
        f9_pressed,
        driving,
        map_review_active,
        reset,
    }
}

#[allow(clippy::too_many_arguments)]
pub(super) fn render_race_frame(
    session: &mut DriveSession,
    race: &mut RaceOverlay<'_>,
    pads: &mut Gamepads,
    pad: &PadInput,
    signal: RaceInput,
    paused: bool,
    reset: bool,
    driving: bool,
    map_review_active: bool,
    f9_pressed: bool,
    impacts: physics::Impacts,
    speed_kmh: f32,
    frame_time: f32,
) -> RenderFrameOutput {
    // Advance the drawing pose between physics ticks, even on frames without a tick.
    let fraction = session.sim.elapsed / STEP;
    let mut render_car = session
        .sim
        .previous_car
        .interpolate_for_render(session.sim.car, fraction);
    session
        .dev
        .harnesses
        .apply_cockpit_pose(&mut race.camera, &mut render_car);
    let target_eye = chase_camera(&render_car, &session.terrain);
    session.camera.eye = session
        .camera
        .eye
        .lerp(target_eye, 1.0 - (-14.0 * frame_time).exp());
    let mut camera_eye = session.camera.eye;
    let mut target = camera_target(&render_car);
    let camera_mode = camera::CameraMode::from_index(race.camera);
    let camera_changed = camera_mode != session.camera.last_camera_mode;
    if camera_changed {
        if camera_mode == camera::CameraMode::Cockpit {
            session.camera.head_motion.reset();
        }
        session.camera.last_camera_mode = camera_mode;
    }
    let rear_view = race.rear_view() || pad.held(race.pad_buttons()[2]);
    let impact_energy = impacts.scenery.energy_j
        + impacts.scrape.energy_j
        + impacts.ground.energy_j
        + impacts.sign.energy_j
        + impacts.soft.energy_j * 0.4;
    if driving && !paused && session.replay.finish.is_none() {
        let roughness = match render_car.surface {
            terrain::ASPHALT => 0.08,
            _ => 0.68,
        };
        let avg_slip = render_car
            .tire_contacts
            .iter()
            .map(|c| (c.slip_speed.abs() / c.rolling_speed.abs().max(2.0)).clamp(0.0, 1.0))
            .sum::<f32>()
            * 0.25;
        let (low, high) = crate::gamepad::compute_rumble(
            render_car.velocity.length(),
            roughness,
            avg_slip,
            impact_energy,
            race.rumble_scale(),
        );
        pads.set_rumble(low, high, 80);
        let aligning = render_car.last_aligning_moment.iter().sum::<f32>() * 0.5;
        let ffb = crate::gamepad::compute_ffb_torque(
            render_car.steering_road_torque,
            aligning,
            impact_energy,
            render_car.velocity.length(),
            race.wheel_config().ffb_gain,
        );
        pads.set_ffb(ffb);
    } else {
        pads.stop_rumble();
        pads.stop_ffb();
    }
    if camera_mode == camera::CameraMode::Cockpit && !rear_view && !paused {
        let world_vel = render_car.velocity;
        session
            .camera
            .head_motion
            .step(frame_time, render_car.pose(), world_vel, impact_energy);
    }
    let forward = render_car.forward();
    let forward = vec3(forward.x, 0.0, forward.y);
    let mut up = Vec3::Y;
    let mut fovy = camera::DRIVING_FOVY;
    let mut z_near = 0.12;
    if rear_view {
        camera_eye = render_car.position + forward * 1.3 + Vec3::Y * 1.45;
        target = camera_eye - forward * 5.0;
    } else {
        match camera_mode {
            camera::CameraMode::ChaseFar | camera::CameraMode::ChaseNear => {}
            camera::CameraMode::Cockpit => {
                let pose = render_car.pose();
                let (eye_w, target_w, up_w) = session.camera.head_motion.apply_to_camera(
                    pose,
                    session.scene.cockpit_eye(),
                    race.cockpit_head_motion_scale(),
                );
                camera_eye = eye_w;
                target = target_w;
                up = up_w;
                fovy = race.cockpit_fov_rad();
                z_near = 0.05;
            }
            camera::CameraMode::Hood => {
                let pose = render_car.pose();
                camera_eye = pose.position + pose.rotation * session.scene.hood_eye();
                target = camera_eye + pose.rotation * (Vec3::Z * 10.0 - Vec3::Y * 0.65);
                up = pose.rotation * Vec3::Y;
                z_near = 0.05;
            }
            camera::CameraMode::Bumper => {
                let pose = render_car.pose();
                camera_eye = pose.position + pose.rotation * session.scene.bumper_eye();
                target = camera_eye + pose.rotation * (Vec3::Z * 10.0 - Vec3::Y * 0.25);
                up = pose.rotation * Vec3::Y;
                z_near = 0.05;
            }
        }
    }
    let orbit_view = camera_mode.is_chase() && !rear_view;
    if driving {
        let look = if orbit_view { pad.look } else { Vec2::ZERO };
        session.camera.orbit.update(
            look,
            !session.dev.development_mode && speed_kmh > 3.0,
            frame_time,
        );
    }
    if orbit_view {
        let car_center = render_car.position + Vec3::Y * 0.3;
        let orbiting = session
            .camera
            .orbit
            .apply(car_center, &mut camera_eye, &mut target, |xz| {
                session
                    .terrain
                    .ground(xz, render_car.position.y)
                    .map(|ground| ground.height)
            });
        if orbiting
            && let Some(ground) = session
                .terrain
                .ground(camera_eye.xz(), render_car.position.y)
        {
            camera_eye.y = camera_eye.y.max(ground.height + 1.1);
        }
        camera_eye = if camera_mode == camera::CameraMode::ChaseNear {
            camera::near_chase_eye(camera_eye, target, car_center)
        } else {
            camera::far_chase_eye(camera_eye, target, car_center)
        };
        if let Some(ground) = session
            .terrain
            .ground(camera_eye.xz(), render_car.position.y)
        {
            camera_eye.y = camera_eye.y.max(ground.height + 0.80);
        }
        fovy = camera::CHASE_FOVY;
    }
    if !session.sim.automated_review && !map_review_active && is_key_pressed(KeyCode::F4) {
        if session.camera.free_camera.is_active() {
            session.camera.free_camera.exit();
        } else {
            session.camera.free_camera.enter(camera_eye, target, fovy);
        }
    }
    if session.camera.free_camera.is_active() {
        let move_local = vec3(
            f32::from(is_key_down(KeyCode::D) || is_key_down(KeyCode::Right))
                - f32::from(is_key_down(KeyCode::A) || is_key_down(KeyCode::Left)),
            f32::from(is_key_down(KeyCode::E)) - f32::from(is_key_down(KeyCode::Q)),
            f32::from(is_key_down(KeyCode::W) || is_key_down(KeyCode::Up))
                - f32::from(is_key_down(KeyCode::S) || is_key_down(KeyCode::Down)),
        );
        let look_delta = vec2(
            pad.look.x + (f32::from(is_key_down(KeyCode::L)) - f32::from(is_key_down(KeyCode::J))),
            pad.look.y + (f32::from(is_key_down(KeyCode::K)) - f32::from(is_key_down(KeyCode::I))),
        );
        let (_, wheel_y) = mouse_wheel();
        let zoom_delta = wheel_y
            + (f32::from(is_key_down(KeyCode::Equal) || is_key_down(KeyCode::KpAdd))
                - f32::from(is_key_down(KeyCode::Minus) || is_key_down(KeyCode::KpSubtract)))
                * frame_time
                * 6.0;
        let roll_delta = f32::from(is_key_down(KeyCode::RightBracket))
            - f32::from(is_key_down(KeyCode::LeftBracket));
        let speed_mult = if is_key_down(KeyCode::LeftShift) || is_key_down(KeyCode::RightShift) {
            3.0
        } else if is_key_down(KeyCode::LeftControl) || is_key_down(KeyCode::RightControl) {
            0.25
        } else {
            1.0
        };
        session.camera.free_camera.update(
            frame_time,
            move_local,
            look_delta,
            zoom_delta,
            roll_delta,
            speed_mult,
            |xz| {
                session
                    .terrain
                    .ground(xz, render_car.position.y)
                    .map(|g| g.height)
            },
        );
        let (free_eye, free_target, free_up, free_fovy) = session.camera.free_camera.camera();
        camera_eye = free_eye;
        target = free_target;
        up = free_up;
        fovy = free_fovy;
        z_near = 0.08;
    }
    let camera_end = Instant::now();
    {
        if !paused && is_key_pressed(KeyCode::F7) {
            session.camera.trackside = !session.camera.trackside;
        }
        if session.camera.trackside {
            camera_eye = session.camera.trackside_eye;
            target = camera_target(&render_car);
            up = Vec3::Y;
            fovy = camera::DRIVING_FOVY;
            z_near = 0.12;
        }
        let view = (
            race.camera,
            rear_view,
            session.camera.trackside,
            paused,
            session.audio_fx.acoustic_enabled,
        );
        if reset || session.audio_fx.previous_view != Some(view) {
            session.audio_fx.audio_cut = session.audio_fx.audio_cut.wrapping_add(1);
            session.audio_fx.previous_view = Some(view);
        }
        if let Some(audio) = &session.audio_fx.audio {
            audio.acoustic_pose(acoustic_camera(
                &render_car,
                &session.scene,
                camera_eye,
                target,
                session.audio_fx.audio_cut,
                session.audio_fx.acoustic_enabled && !paused,
            ));
        }
    }
    let audio_end = Instant::now();
    #[cfg(not(feature = "demo"))]
    if let Some(review) = &session.dev.map_review
        && let Some(shot) = review.current_shot()
    {
        camera_eye = shot.eye;
        target = shot.target;
        up = Vec3::Y;
        fovy = shot.fovy;
        z_near = 0.12;
        if let Some((park_pos, park_heading)) = shot.park_car
            && let Some(ground) = session.terrain.ground(park_pos.xz(), park_pos.y)
        {
            render_car = Car::at_start_with_setup(
                vec3(park_pos.x, ground.height, park_pos.z),
                park_heading,
                ground,
                session.scene.axles,
                session.sim.setup,
                session.sim.spawn.powertrain,
            );
            render_car.settle_at_spawn(
                &session.terrain,
                session.obstacles.at(session.camera.billboard),
                &session.scene.collider,
                session.scene.axles,
            );
        }
    }
    let trackside_active = session.camera.trackside;
    let mut cockpit_view = !map_review_active
        && !session.camera.free_camera.is_active()
        && camera_mode == camera::CameraMode::Cockpit
        && !rear_view
        && !trackside_active;
    if let Some(audio) = &session.audio_fx.audio {
        let (cone_angle, listener_dist) = listener_cone_and_distance(render_car.pose(), camera_eye);
        audio.set_listener_context(cockpit_view, cone_angle, listener_dist);
        let audio_profile = if trackside_active {
            super::engine_audio::AudioCameraProfile::ReplayTv
        } else if session.camera.free_camera.is_active() {
            super::engine_audio::AudioCameraProfile::Exterior
        } else if cockpit_view {
            super::engine_audio::AudioCameraProfile::Cockpit
        } else if rear_view
            || matches!(
                camera_mode,
                camera::CameraMode::Hood | camera::CameraMode::Bumper
            )
        {
            super::engine_audio::AudioCameraProfile::Onboard
        } else {
            super::engine_audio::AudioCameraProfile::Exterior
        };
        audio.set_camera_profile(audio_profile, session.audio_fx.audio_cut);
    }
    let mut mirrors_enabled = session.camera.env_mirrors_enabled
        && crate::gfx::profiler_mirrors_enabled()
        && !map_review_active
        && !session.camera.free_camera.is_active()
        && !matches!(
            camera_mode,
            camera::CameraMode::Hood | camera::CameraMode::Bumper
        )
        && !rear_view
        && !trackside_active;
    let view_distance = if session.dev.harnesses.perf_bench_active() {
        ViewDistance::Infinite
    } else {
        race.view_distance()
    };
    let mut view_forward = (target - camera_eye).normalize_or_zero();
    session.scene.set_time_of_day(race.time_of_day());
    let review_overrides = session.dev.harnesses.apply_scene_and_camera(
        session.sim.installed_stage,
        &session.terrain,
        &session.obstacles,
        &session.props,
        &mut session.scene,
        &mut session.audio_fx.particles,
        &mut session.sim.car,
        &mut session.sim.previous_car,
        &mut render_car,
        &mut session.sim.live_tuning,
        &mut session.dev.grip_overlay,
        &mut review::ReviewFrameCamera {
            camera_eye: &mut camera_eye,
            target: &mut target,
            up: &mut up,
            fovy: &mut fovy,
            z_near: &mut z_near,
            view_forward: &mut view_forward,
            cockpit_view: &mut cockpit_view,
            mirrors_enabled: &mut mirrors_enabled,
        },
    );
    if !paused && !session.sim.automated_review {
        session.scene.advance_atmosphere_clock(frame_time);
    }
    let perf_open = crate::gfx::perf_ui::is_open();
    let t_cloth_start = perf_open.then(Instant::now);
    if !paused && !session.dev.harnesses.cloth_review_active() {
        session.scene.step_cloth(frame_time, render_car.position);
    }
    let cloth_ms = t_cloth_start.map_or(0.0, |t| t.elapsed().as_secs_f64() * 1000.0);
    session
        .scene
        .begin_frame(&render_car, &session.terrain, &session.audio_fx.particles);
    let (phys_w, phys_h) = crate::gfx::screen_phys_size();
    let cam_aspect = (phys_w / phys_h.max(1.0)).max(0.5);
    #[allow(unused_mut)]
    let mut gpu_dt = if !paused && driving && !reset {
        frame_time.clamp(0.0, 0.05)
    } else {
        0.0
    };
    #[cfg(not(feature = "demo"))]
    if let Some(ov_dt) = review_overrides.particles_dt {
        gpu_dt = ov_dt;
    }
    let gpu_frame = session.audio_fx.particles.take_gpu_frame(
        &render_car,
        &session.terrain,
        &session.obstacles,
        session.scene.axles,
        camera_eye,
        target,
        up,
        fovy,
        cam_aspect,
        cockpit_view,
        gpu_dt,
    );
    crate::gfx::submit_gpu_particles_frame(gpu_frame);
    let t_shadows_start = perf_open.then(Instant::now);
    session.scene.render_shadows(
        &render_car,
        target,
        view_forward,
        &session.props,
        fraction,
        &session.audio_fx.particles,
    );
    let render_shadows_ms = t_shadows_start.map_or(0.0, |t| t.elapsed().as_secs_f64() * 1000.0);
    let camera = Camera3D {
        position: camera_eye,
        target,
        up,
        fovy,
        z_near,
        z_far: view_distance.camera_z_far(),
        ..Default::default()
    };
    let camera_vp = camera.matrix();
    let t_mirrors_start = perf_open.then(Instant::now);
    if mirrors_enabled {
        if !paused {
            session
                .scene
                .update_mirrors(frame_time, &render_car, impact_energy);
        }
        session.scene.render_mirrors(
            &render_car,
            camera_eye,
            &session.props,
            fraction,
            &session.audio_fx.particles,
            view_distance,
            cockpit_view,
            camera_vp,
            (phys_w, phys_h),
        );
    }
    let render_mirrors_ms = t_mirrors_start.map_or(0.0, |t| t.elapsed().as_secs_f64() * 1000.0);
    session.camera.billboard = billboard_basis(target, camera_eye);
    clear_background(session.scene.horizon_clear_color(&session.audio_fx.particles));
    let mut lens_profile = if trackside_active {
        LensCameraProfile::ReplayTv
    } else if cockpit_view {
        LensCameraProfile::Cockpit
    } else {
        LensCameraProfile::Exterior
    };
    #[cfg(not(feature = "demo"))]
    if let Some(ov) = review_overrides.lens_profile {
        lens_profile = ov;
    }
    let car_pose = render_car.pose();
    let focus_distance_m = camera_eye.distance(render_car.position + Vec3::Y * 0.55);
    let exhaust_world_pos = session
        .scene
        .exhaust_position
        .map(|local| car_pose.position + car_pose.rotation * local);
    let rpm_norm = (session.sim.car.powertrain.engine.rpm() / 7500.0).clamp(0.0, 1.0);
    let mut exhaust_heat =
        (1.0 - (speed_kmh / 95.0).clamp(0.0, 1.0)) * (0.45 + 0.55 * rpm_norm);
    #[cfg(not(feature = "demo"))]
    if let Some(h) = review_overrides.lens_heat {
        exhaust_heat = h;
    }
    let camera_flags = (
        rear_view,
        session.camera.free_camera.is_active(),
        trackside_active,
    );
    let camera_flags_changed = camera_flags != session.camera.last_camera_flags;
    session.camera.last_camera_flags = camera_flags;
    let camera_cut = reset || camera_changed || camera_flags_changed;
    set_lens_params(session.scene.lens_frame_params(
        lens_profile,
        &session.audio_fx.particles,
        focus_distance_m,
        exhaust_world_pos,
        exhaust_heat,
        frame_time,
        camera_cut,
    ));
    let t_scene_start = perf_open.then(Instant::now);
    set_camera(&camera);
    session.camera.weather_eye = camera_eye;
    let submitted_particles = session.scene.draw(
        &render_car,
        &session.terrain,
        camera_eye,
        camera_vp,
        session.camera.billboard,
        &session.props,
        fraction,
        fraction,
        &session.audio_fx.particles,
        (camera.target - camera.position).normalize_or_zero(),
        cockpit_view,
        view_distance,
    );
    if !map_review_active
        && race.time_trial
        && race.ghost_car_enabled()
        && race.elapsed() > 0.0
        && let Some(sample) = session
            .replay
            .ghost
            .as_ref()
            .and_then(|g| g.sample_at(race.elapsed()))
    {
        session.scene.draw_ghost(sample.pose());
    }
    let render_scene_ms = t_scene_start.map_or(0.0, |t| t.elapsed().as_secs_f64() * 1000.0);
    let t_ui_start = perf_open.then(Instant::now);
    set_default_camera();
    if !map_review_active {
        if !paused
            && session.replay.finish.is_none()
            && camera_mode.is_chase()
            && !crate::gfx::lens_ui::is_open()
            && !crate::gfx::perf_ui::is_mouse_over_panel()
            && !session.sim.live_tuning.is_open()
        {
            session
                .scene
                .panels_mut()
                .interact_and_draw_latches(&camera, render_car.pose());
        }
        if session.dev.development_mode {
            let mut linkage_car = render_car;
            for (i, wheel) in linkage_car.wheels.iter_mut().enumerate() {
                wheel.travel = session.sim.previous_car.wheels[i]
                    .travel
                    .lerp(wheel.travel, fraction);
            }
            development::draw_geometry(&camera, &linkage_car, session.scene.axles);
            if matches!(signal, RaceInput::Run) {
                development::draw_panel(&session.sim.car, session.scene.axles);
                development::draw_frametime_graph(&session.dev.frametime_history);
            }
        }
        if session.dev.grip_overlay.is_active() && matches!(signal, RaceInput::Run) {
            session
                .dev
                .grip_overlay
                .draw(&camera, &render_car, &session.terrain);
        }
        if session.dev.damage_overlay
            && !session.dev.grip_overlay.is_active()
            && matches!(signal, RaceInput::Run)
            && session.replay.finish.is_none()
            && !session.sim.live_tuning.is_open()
        {
            development::draw_damage_overlay(&session.sim.damage);
        }
        if session.camera.free_camera.is_active() {
            draw_rectangle(
                0.0,
                screen_height() - 28.0,
                screen_width(),
                28.0,
                Color::new(0.0, 0.0, 0.0, 0.55),
            );
            draw_text(
                &format!(
                    "PHOTO MODE (F4: quitter) | WASD/Flèches: déplacer | Q/E: haut/bas | IJKL/Stick D: orienter | Molette/+-: FOV {:.0}° | [/]: roulis {:.0}° | Shift/Ctrl: vitesse",
                    session.camera.free_camera.fovy_deg, session.camera.free_camera.roll_deg
                ),
                12.0,
                screen_height() - 9.0,
                14.0,
                WHITE,
            );
        } else {
            race.draw(Telemetry {
                speed: speed_kmh,
                rpm: session.sim.car.powertrain.engine.rpm(),
                gear: session.sim.car.powertrain.gear(),
                progress: session.replay.route.as_ref().map_or(0.0, Route::progress),
                splits: session.replay.route.as_ref().map_or(0, Route::splits),
                last_split: session
                    .replay
                    .route
                    .as_ref()
                    .and_then(|route| route.split_times().last().copied()),
                last_split_index: session
                    .replay
                    .route
                    .as_ref()
                    .and_then(|route| route.split_times().len().checked_sub(1)),
                reset_hold: (session.sim.recover_hold_s / CAR_RESET_HOLD_S).clamp(0.0, 1.0),
            });
        }
        let _ = crate::gfx::lens_ui::tick_and_draw();
        let _ = session.sim.live_tuning.tick_and_draw(
            &mut session.sim.spawn,
            &mut session.sim.car,
            &mut session.sim.previous_car,
            &mut session.scene.axles,
            &session.terrain,
            paused,
        );
        if let Some(snaps) = &mut session.dev.f9_snaps {
            let proj = session
                .replay
                .route_track
                .as_ref()
                .and_then(|track| track.project(render_car.position.xz()));
            let sample = frame_log::F9PoseSample {
                sim_s: session.sim.sim_clock_s,
                position: render_car.position.to_array(),
                heading_rad: render_car.heading,
                speed_kmh,
                surface: render_car.surface,
                station_m: proj.map(|p| p.station_m),
                lateral_offset_m: proj.map(|p| p.lateral_offset_m),
                side: proj.map(|p| {
                    if p.lateral_offset_m > 0.05 {
                        "left".to_owned()
                    } else if p.lateral_offset_m < -0.05 {
                        "right".to_owned()
                    } else {
                        "center".to_owned()
                    }
                }),
                camera_eye: camera_eye.to_array(),
                camera_target: target.to_array(),
            };
            if f9_pressed {
                snaps.capture(sample.clone(), get_screen_data());
            }
            if !paused && session.replay.finish.is_none() {
                snaps.push_pose(sample);
            }
        }
    }
    let render_ui_ms = t_ui_start.map_or(0.0, |t| t.elapsed().as_secs_f64() * 1000.0);
    let size = (screen_width() as u32, screen_height() as u32);
    let render_end = Instant::now();
    let exit_review = {
        #[cfg(not(feature = "demo"))]
        let map_done = session
            .dev
            .map_review
            .as_mut()
            .is_some_and(map_sdk::MapReview::capture_and_advance);
        #[cfg(feature = "demo")]
        let map_done = false;
        map_done || session.dev.harnesses.capture_before_present(session.sim.installed_stage)
    };
    RenderFrameOutput {
        cockpit_view,
        camera_end,
        audio_end,
        render_end,
        size,
        submitted_particles,
        exit_review,
        cloth_ms,
        render_shadows_ms,
        render_mirrors_ms,
        render_scene_ms,
        render_ui_ms,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reset_hold_requires_sustained_press_and_rearm() {
        let mut hold_s = 0.0;
        let mut armed = true;

        assert!(!advance_reset_hold(true, &mut hold_s, &mut armed, 0.8, true));
        assert!((hold_s - 0.8).abs() < 1e-6);

        // Releasing before the threshold cancels and resets progress.
        assert!(!advance_reset_hold(false, &mut hold_s, &mut armed, 0.1, true));
        assert_eq!(hold_s, 0.0);
        assert!(armed);

        // Holding across the threshold triggers exactly once.
        assert!(!advance_reset_hold(true, &mut hold_s, &mut armed, 1.0, true));
        assert!(advance_reset_hold(true, &mut hold_s, &mut armed, 0.6, true));
        assert_eq!(hold_s, 0.0);
        assert!(!armed);

        // Staying held does not re-trigger.
        assert!(!advance_reset_hold(true, &mut hold_s, &mut armed, 2.0, true));
        assert_eq!(hold_s, 0.0);
        assert!(!armed);

        // Pause / inactive state clears progress without re-arming while held.
        assert!(!advance_reset_hold(true, &mut hold_s, &mut armed, 0.5, false));
        assert!(!armed);

        // Releasing re-arms.
        assert!(!advance_reset_hold(false, &mut hold_s, &mut armed, 0.1, true));
        assert!(armed);
        assert!(advance_reset_hold(true, &mut hold_s, &mut armed, 1.5, true));
    }
}
