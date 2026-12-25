pub(crate) mod astronomy;
pub(crate) mod atmosphere;
mod body_contact;
mod camera;
pub(crate) mod championship_calendar;
pub(crate) mod cloth;
pub(crate) mod damage;
mod development;
mod effects;
mod engine;
mod engine_audio;
mod exhaust;
mod footprint;
mod frame_log;
mod scene;
mod ground_color;
pub(crate) mod map_sdk;
mod mirrors;
mod obstacles;
mod panels;
mod physics;
mod poles;
mod powertrain;
mod props;
mod replay;
mod review;
mod route;
mod setup;
mod smoke_atlas;
mod stage_model;
mod suspension;
mod suspension_profile;
mod tarmac_hard;
mod terrain;
mod texture_mask;
mod tire;
mod vehicle;

const BODY_VERTICAL_OFFSET: f32 = 0.12;

use std::{path::Path, time::Instant};

use crate::gfx::*;

use crate::frontend::{RaceInput, RaceOverlay, RaceResult, Telemetry};
use crate::gamepad::{Button, Gamepads};
use crate::{Result, archive, collision_mesh, decode};
#[cfg(test)]
use crate::car_materials;
use engine_audio::{AudioSource, CarAudio, EngineAudio};
use exhaust::Exhaust;
use frame_log::{FrameLog, FrameTiming, SuspensionLog};
use scene::Scene;
pub(crate) use scene::SetupCar;
#[cfg(test)]
use scene::car_geometry;
use obstacles::{BillboardBasis, Obstacles};
use physics::{Car, Controls, STEP};
use props::{Prop, replay_props, step_props};
use replay::{Replay, ReplayCamera, SavedReplay, ghost_replay_path};
use route::Route;
pub(crate) use setup::{Adjustment, CarSetup, Tires};
use stage_model::StageModel;
use terrain::{Terrain, start_pose};
pub(crate) const DEFAULT_CAR: &str = "206";

mod session;
mod stage;
#[cfg(test)]
mod tests;

pub(crate) use stage::*;
use session::{
    DriveSession, apply_step_impacts, billboard_basis, bound_controls, camera_target,
    chase_camera, play_fireworks, reset_replay_effects,
};
use session::acoustic_camera;

fn listener_cone_and_distance(car_pose: obstacles::CarPose, eye: Vec3) -> (f32, f32) {
    let local = car_pose.rotation.inverse() * (eye - car_pose.position);
    let dist = local.length();
    let angle = if dist > 1e-4 {
        (-local.z / dist).clamp(-1.0, 1.0).acos().to_degrees()
    } else {
        15.0
    };
    (angle, dist)
}

async fn drive(
    terrain: Terrain,
    obstacles: Obstacles,
    props: Vec<Prop>,
    mut scene: Scene,
    mut spawn: Car,
    game: &Path,
    mut route: Option<Route>,
    route_track: Option<map_sdk::RouteTrack>,
    stage_label: String,
    race: &mut RaceOverlay<'_>,
    setup: CarSetup,
    pads: &mut Gamepads,
    profile_path: Option<&Path>,
    vehicle_id: &str,
    sound: Option<AudioSource<'_>>,
    installed_stage: Option<Stage>,
    initial_car: Option<PersistentCarState>,
) -> Option<RaceResult> {
    prevent_quit();
    obstacles.prepare_particle_casts();
    let tire_profile_path = (!cfg!(feature = "demo"))
        .then(|| std::env::var_os("CMR2_TIRE_PROFILE").map(std::path::PathBuf::from))
        .flatten();
    if let Some(path) = &tire_profile_path {
        match footprint::Profile::read(path) {
            Ok(profile) => spawn.footprint_profile = profile,
            Err(error) => eprintln!("Profil de pneu refusé : {error}"),
        }
    }
    let mut car = spawn;
    let previous_car = spawn;
    let diff = match race.difficulty {
        0 => damage::Difficulty::Novice,
        1 => damage::Difficulty::Intermediate,
        _ => damage::Difficulty::Expert,
    };
    let mut damage = initial_car
        .as_ref()
        .map(|s| s.damage.clone())
        .unwrap_or_else(|| damage::DamageState::new(diff));
    damage.difficulty = diff;
    damage.set_damage_spec(scene.damage_spec());
    let initial_shell_offsets = scene.shell().offsets();
    if let Some(state) = &initial_car {
        if state.shell_offsets.len() == initial_shell_offsets.len() {
            scene.shell_mut().restore_offsets(&state.shell_offsets);
        }
        scene.panels_mut().apply_detached_flags(state.detached_panels);
        scene.sync_panel_collider();
    }
    let weather = {
        #[cfg(not(feature = "demo"))]
        let env_weather = effects::Weather::from_env();
        #[cfg(feature = "demo")]
        let env_weather: Option<effects::Weather> = None;
        env_weather.unwrap_or_else(|| {
            race.weather_choice
                .map_or(effects::Weather::Clear, |choice| {
                    effects::Weather::from_menu(
                        choice,
                        matches!(
                            spawn.surface,
                            terrain::PACKED_SNOW | terrain::GRAINY_SNOW | terrain::ICE
                        ),
                    )
                })
        })
    };
    let mut particles = effects::Effects::new(
        weather,
        effects::Preview::from_env(),
        race.championship_finale,
        installed_stage,
    );
    spawn.surface_wetness = particles.wetness().clamp(0.0, 1.0);
    car.surface_wetness = spawn.surface_wetness;
    if let Some(exhaust_pos) = scene.exhaust_position {
        particles.set_exhaust_pose(exhaust_pos, scene.exhaust_direction);
    }
    particles.set_rain_surfaces(std::mem::take(&mut scene.rain_surfaces));
    if let Some(state) = &initial_car {
        particles.set_broken_windows(state.broken_windows);
    }
    let fireworks_audio = particles
        .fires_rockets()
        .then(|| {
            decode(&game.join("Game/Bigfiles/FireWork.bfl"))
                .inspect_err(|error| eprintln!("Sons des feux d’artifice indisponibles : {error}"))
                .ok()
        })
        .flatten();
    let firework_samples = fireworks_audio.as_deref().and_then(|data| {
        archive(data)
            .inspect_err(|error| eprintln!("Sons des feux d’artifice indisponibles : {error}"))
            .ok()
    });
    let firework_sinks = Vec::new();
    let volume = race.effects();
    let mut exhaust = Exhaust::new([0.0; 5]);
    let exhaust_elapsed = 0.0;
    let audio = EngineAudio::start_with_volume(
        game,
        sound,
        scene.exhaust_pan,
        volume,
        spawn.powertrain.engine.spec.idle_rpm,
        spawn.powertrain.engine.spec.redline_rpm,
        &mut exhaust,
        engine_audio::acoustics::Geometry::new(&terrain, &obstacles),
        race.binaural(),
    )
    .inspect_err(|error| eprintln!("Sortie audio indisponible : {error}"))
    .ok();
    let env_mirrors_enabled = if cfg!(feature = "demo") {
        true
    } else {
        std::env::var("CMR2_MIRRORS").as_deref() != Ok("0")
    };
    let harnesses = review::ReviewHarnesses::from_env(&mut race.camera);
    #[cfg(not(feature = "demo"))]
    let map_review = map_sdk::MapReview::from_env(
        &stage_label,
        route_track.as_ref(),
        &terrain,
        camera::DRIVING_FOVY,
    );
    #[cfg(not(feature = "demo"))]
    let automated_review = harnesses.is_active() || map_review.is_some();
    #[cfg(feature = "demo")]
    let automated_review = harnesses.is_active();
    let (frame_log, suspension_log, f9_snaps) = if automated_review
        || (cfg!(feature = "demo") && std::env::var("CMR2_DEMO_LOGS").as_deref() != Ok("1"))
    {
        (None, None, None)
    } else {
        (
            FrameLog::start()
                .inspect_err(|error| eprintln!("Journal de roulage indisponible : {error}"))
                .ok(),
            SuspensionLog::start(setup, vehicle_id, &spawn.powertrain)
                .inspect_err(|error| eprintln!("Journal des suspensions indisponible : {error}"))
                .ok(),
            Some(frame_log::F9SnapRecorder::new(&stage_label)),
        )
    };
    let sim_clock_s = 0.0_f32;
    let eye = chase_camera(&car, &terrain);
    let weather_eye = eye;
    let billboard = billboard_basis(camera_target(&car), eye);
    let elapsed = 0.0;
    let development_mode = false;
    let damage_overlay = true;
    let orbit = camera::Orbit::default();
    let head_motion = camera::CockpitHeadMotion::default();
    let free_camera = camera::FreeCamera::default();
    let last_camera_mode = camera::CameraMode::from_index(race.camera);
    let (acoustic_enabled, trackside, audio_cut, previous_view, last_camera_flags) =
        (true, false, 0_u32, None, (false, false, false));
    let trackside_eye = {
        let direction = spawn.forward();
        let ahead = vec3(direction.x, 0.0, direction.y);
        let position = spawn.position + ahead * 12.0 + ahead.cross(Vec3::Y) * 8.0;
        let height = terrain
            .ground(position.xz(), spawn.position.y)
            .map_or(spawn.position.y, |ground| ground.height);
        vec3(position.x, height + 1.7, position.z)
    };
    race.reset();
    let mut replay = route.as_ref().map(|_| Replay::new(spawn));
    let stage_id = race.stage_label.clone();
    let car_id = race.vehicle_label.clone();
    let ghost_path = (!automated_review && route.is_some() && race.time_trial)
        .then(|| ghost_replay_path(&stage_id, &car_id));
    let ghost = ghost_path
        .as_ref()
        .and_then(|path| SavedReplay::load(path).ok());
    let mut finish: Option<RaceResult> = None;
    let mut arrival_eye = eye;
    let arrival_cut = true;
    let replay_started = false;
    let finish_impacts = physics::Impacts::default();
    let review_loops = 0;
    #[cfg(not(feature = "demo"))]
    if race.review.is_some() {
        // Explicit rendering fixture: traverse the installed timing gates,
        // without claiming this is a physical or manually driven stage.
        let Some(route) = route.as_mut() else {
            eprintln!("Review fixture ignorée : spéciale non chronométrée");
            return None;
        };
        let points = route.review_points();
        let mut previous = spawn.position.xz();
        for (index, point) in points.iter().enumerate() {
            let direction = (*point - previous).normalize_or_zero();
            let Some(ground) = terrain.ground(*point, car.position.y) else {
                eprintln!("Review fixture interrompue : sol introuvable au point {index}");
                return None;
            };
            car = Car::at_start_with_setup(
                vec3(point.x, ground.height, point.y),
                direction.x.atan2(direction.y),
                ground,
                scene.axles,
                setup,
                spawn.powertrain,
            );
            let time = (index + 1) as f32 * STEP;
            let done = route.update(previous, *point, time);
            if let Some(replay) = replay.as_mut() {
                replay.record(car, Default::default(), 0, done);
            }
            previous = *point;
            if done {
                race.review_clock(time);
                finish = Some(RaceResult {
                    time,
                    splits: route.split_times().to_vec(),
                    exit: crate::frontend::FinishExit::Service,
                    car_state: PersistentCarState {
                        damage: damage.clone(),
                        shell_offsets: scene.shell().offsets(),
                        broken_windows: particles.broken_windows(),
                        detached_panels: scene.panels().detached_flags(),
                    },
                });
                break;
            }
        }
        let Some(result) = finish.as_ref() else {
            eprintln!("Review fixture interrompue : ligne d'arrivée non franchie");
            return None;
        };
        assert_eq!(result.splits.len(), 8);
        race.begin_replay(result);
        arrival_eye = chase_camera(&car, &terrain);
        eprintln!(
            "Review fixture: {} cumulative gates, total {:.3}s; not a driven stage",
            result.splits.len(),
            result.time
        );
    }
    pads.set_wheel_config(race.wheel_config());
    let mut session = Box::new(DriveSession {
        terrain,
        obstacles,
        props,
        scene,
        spawn,
        car,
        previous_car,
        damage,
        initial_shell_offsets,
        particles,
        exhaust,
        exhaust_elapsed,
        audio,
        firework_sinks,
        frame_log,
        suspension_log,
        f9_snaps,
        sim_clock_s,
        eye,
        weather_eye,
        billboard,
        elapsed,
        development_mode,
        frametime_history: development::FrametimeHistory::default(),
        damage_overlay,
        orbit,
        head_motion,
        free_camera,
        last_camera_mode,
        route,
        route_track,
        replay,
        ghost,
        ghost_path,
        stage_id,
        car_id,
        finish,
        arrival_eye,
        arrival_cut,
        replay_started,
        finish_impacts,
        review_loops,
        harnesses,
        #[cfg(not(feature = "demo"))]
        map_review,
        acoustic_enabled,
        trackside,
        audio_cut,
        previous_view,
        last_camera_flags,
        trackside_eye,
        initial_car,
        stage_label,
        setup,
        installed_stage,
        env_mirrors_enabled,
        automated_review,
        off_track_timer: 0.0,
    });
    loop {
        let pad = pads.poll();
        if session.finish.is_some() {
            let early_exit: Option<Option<RaceResult>> = {
                let DriveSession {
                    terrain,
                    obstacles,
                    props,
                    scene,
                    car,
                    initial_shell_offsets,
                    particles,
                    exhaust,
                    exhaust_elapsed,
                    audio,
                    firework_sinks,
                    billboard,
                    weather_eye,
                    elapsed,
                    replay,
                    finish,
                    arrival_eye,
                    arrival_cut,
                    replay_started,
                    finish_impacts,
                    review_loops,
                    acoustic_enabled,
                    audio_cut,
                    ..
                } = &mut *session;
                if let Some(result) = finish.as_mut() {
                    let Some(replay) = replay.as_mut() else {
                        return finish.take();
                    };
            let rewound = match race.finish_input(&pad) {
                crate::frontend::FinishInput::Exit(exit) => {
                    #[cfg(not(feature = "demo"))]
                    if race.review.is_some() {
                        assert!(
                            *review_loops > 0,
                            "review must loop the replay before exiting"
                        );
                        eprintln!("Review replay wrapped {} times before {exit:?}", *review_loops);
                    }
                    result.exit = exit;
                    return finish.take();
                }
                crate::frontend::FinishInput::Rewind => true,
                crate::frontend::FinishInput::None => false,
            };
            let holding = race.holding_arrival();
            #[cfg(not(feature = "demo"))]
            let replay_review = race.review.is_some();
            #[cfg(feature = "demo")]
            let replay_review = false;
            if !holding && !replay_review {
                if is_key_pressed(race.keys()[5]) || pad.pressed(Button::Back) {
                    replay.cycle_camera();
                }
                if is_key_pressed(KeyCode::Space)
                    || is_key_pressed(KeyCode::P)
                    || pad.pressed(Button::West)
                {
                    replay.toggle_pause();
                }
                if is_key_pressed(KeyCode::LeftBracket)
                    || is_key_pressed(KeyCode::Minus)
                    || pad.pressed(Button::LeftShoulder)
                {
                    replay.slower();
                }
                if is_key_pressed(KeyCode::RightBracket)
                    || is_key_pressed(KeyCode::Equal)
                    || pad.pressed(Button::RightShoulder)
                {
                    replay.faster();
                }
            }
            if rewound || (!holding && !*replay_started) {
                *replay_started = true;
                replay.rewind();
                *elapsed = 0.0;
                *finish_impacts = physics::Impacts::default();
                reset_replay_effects(
                    props,
                    particles,
                    scene,
                    firework_sinks,
                    exhaust_elapsed,
                    audio.as_ref(),
                );
                scene.shell_mut().restore_offsets(initial_shell_offsets);
            } else if (!holding && !replay.is_paused()) || (holding && !*arrival_cut) {
                let speed = if holding { 1.0 } else { replay.speed() };
                *elapsed = (*elapsed + get_frame_time().min(0.1) * speed).min(0.25);
            }
            while *elapsed >= STEP {
                *elapsed -= STEP;
                let (recorded, previous_pose, flashes) = if holding {
                    // The timing gate stops the clock and recording. The scene
                    // keeps running with locked wheels in the arrival shot.
                    let previous = *car;
                    car.surface_wetness = particles.wetness().clamp(0.0, 1.0);
                    if !car.step(
                        Controls::finish_wheel_lock(),
                        terrain,
                        obstacles.at(*billboard),
                        &scene.collider,
                        scene.axles,
                    ) {
                        *car = previous;
                        break;
                    }
                    step_props(
                        props,
                        obstacles,
                        &scene.collider,
                        terrain,
                        *billboard,
                        previous.pose(),
                        car,
                        scene.axles,
                        None,
                    );
                    (*car, previous.pose(), exhaust.update(&car.powertrain))
                } else {
                    let tick = replay.advance();
                    if tick.looped {
                        *review_loops += 1;
                        *finish_impacts = physics::Impacts::default();
                        reset_replay_effects(
                            props,
                            particles,
                            scene,
                            firework_sinks,
                            exhaust_elapsed,
                            audio.as_ref(),
                        );
                        scene.shell_mut().restore_offsets(initial_shell_offsets);
                    }
                    replay_props(props, tick.strikes, terrain);
                    (tick.car, tick.previous_car, tick.flashes)
                };
                if !holding {
                    apply_step_impacts(
                        &recorded,
                        scene.axles.chassis.mass_kg,
                        scene,
                        None,
                        particles,
                    );
                }
                scene
                    .panels_mut()
                    .step(&recorded, terrain, Some(obstacles.at(*billboard)), STEP);
                scene.sync_panel_collider();
                finish_impacts.accumulate(recorded.impacts);
                scene.trigger_exhaust(&recorded, flashes);
                scene.advance_exhaust(&recorded, exhaust_elapsed);
                particles.tick(
                    &recorded,
                    terrain,
                    if holding { *arrival_eye } else { *weather_eye },
                    true,
                    Some(effects::ParticleScene {
                        previous_car: previous_pose,
                        collider: &scene.collider,
                        scenery: obstacles.at(*billboard),
                        props,
                    }),
                );
                if !holding && replay.at_end() {
                    // Publish the final step before clearing sound and effects on the loop.
                    break;
                }
            }
            play_fireworks(
                particles,
                &firework_samples,
                &race,
                firework_sinks,
                false,
            );
            let (recorded, eye, target, up, fovy, z_near, cockpit_view, _cut) = if holding {
                (
                    *car,
                    *arrival_eye,
                    car.position + Vec3::Y * 0.65,
                    Vec3::Y,
                    50.0_f32.to_radians(),
                    0.12_f32,
                    false,
                    std::mem::take(arrival_cut),
                )
            } else {
                let (recorded, tv_eye, tv_target, tv_fovy, cut) = replay.frame(terrain, obstacles);
                match replay.camera() {
                    ReplayCamera::Tv => (recorded, tv_eye, tv_target, Vec3::Y, tv_fovy, 0.12, false, cut),
                    ReplayCamera::ChaseFar | ReplayCamera::ChaseNear => {
                        let base_eye = chase_camera(&recorded, terrain);
                        let tgt = camera_target(&recorded);
                        let center = recorded.position + Vec3::Y * 0.3;
                        let mut cam_eye = if replay.camera() == ReplayCamera::ChaseNear {
                            camera::near_chase_eye(base_eye, tgt, center)
                        } else {
                            camera::far_chase_eye(base_eye, tgt, center)
                        };
                        if let Some(ground) = terrain.ground(cam_eye.xz(), recorded.position.y) {
                            cam_eye.y = cam_eye.y.max(ground.height + 0.80);
                        }
                        (recorded, cam_eye, tgt, Vec3::Y, camera::CHASE_FOVY, 0.12, false, false)
                    }
                    ReplayCamera::Cockpit => {
                        let pose = recorded.pose();
                        let eye_w = pose.position + pose.rotation * scene.cockpit_eye();
                        let look = pose.rotation * (Vec3::Z * 10.0 - Vec3::Y * 0.45).normalize();
                        let up_w = (pose.rotation * Vec3::Y).normalize();
                        (recorded, eye_w, eye_w + look * 10.0, up_w, race.cockpit_fov_rad(), 0.05, true, false)
                    }
                    ReplayCamera::Hood => {
                        let pose = recorded.pose();
                        let eye_w = pose.position + pose.rotation * scene.hood_eye();
                        let tgt = eye_w + pose.rotation * (Vec3::Z * 10.0 - Vec3::Y * 0.65);
                        (recorded, eye_w, tgt, pose.rotation * Vec3::Y, camera::DRIVING_FOVY, 0.05, false, false)
                    }
                    ReplayCamera::Bumper => {
                        let pose = recorded.pose();
                        let eye_w = pose.position + pose.rotation * scene.bumper_eye();
                        let tgt = eye_w + pose.rotation * (Vec3::Z * 10.0 - Vec3::Y * 0.25);
                        (recorded, eye_w, tgt, pose.rotation * Vec3::Y, camera::DRIVING_FOVY, 0.05, false, false)
                    }
                }
            };
            if let Some(audio) = &audio {
                {
                    if _cut {
                        *audio_cut = audio_cut.wrapping_add(1);
                    }
                    audio.acoustic_pose(acoustic_camera(
                        &recorded,
                        scene,
                        eye,
                        target,
                        *audio_cut,
                        *acoustic_enabled,
                    ));
                }
                let (cone_angle, listener_dist) = listener_cone_and_distance(recorded.pose(), eye);
                audio.set_listener_context(cockpit_view, cone_angle, listener_dist);
                let (car_audio, exhaust_sound) = if holding {
                    (CarAudio::from(&*car), exhaust.sound())
                } else {
                    replay.audio()
                };
                audio.update(car_audio, exhaust_sound, !holding && replay.is_paused(), false);
                audio.impacts(std::mem::take(finish_impacts));
            }
            *billboard = billboard_basis(target, eye);
            *weather_eye = eye;
            let view_distance = race.view_distance();
            let view_forward = (target - eye).normalize_or_zero();
            scene.set_time_of_day(race.time_of_day());
            scene.advance_atmosphere_clock(get_frame_time());
            scene.begin_frame(&recorded, terrain, particles);
            scene.render_shadows(&recorded, target, view_forward, props, 1.0, particles);
            clear_background(scene.horizon_clear_color(particles));
            let replay_cam = Camera3D {
                position: eye,
                target,
                up,
                fovy,
                z_near,
                z_far: view_distance.camera_z_far(),
                ..Default::default()
            };
            let replay_vp = replay_cam.matrix();
            let replay_pose = recorded.pose();
            let replay_focus = eye.distance(recorded.position + Vec3::Y * 0.55);
            let replay_exhaust = scene
                .exhaust_position
                .map(|local| replay_pose.position + replay_pose.rotation * local);
            let replay_speed_kmh = recorded.velocity.length() * 3.6;
            let replay_heat = (1.0 - (replay_speed_kmh / 95.0).clamp(0.0, 1.0)) * 0.85;
            set_lens_params(scene.lens_frame_params(
                LensCameraProfile::ReplayTv,
                particles,
                replay_focus,
                replay_exhaust,
                replay_heat,
                get_frame_time().min(0.1),
                false,
            ));
            set_camera(&replay_cam);
            scene.draw(
                &recorded,
                terrain,
                eye,
                replay_vp,
                *billboard,
                props,
                1.0,
                (*elapsed / STEP).min(1.0),
                particles,
                (target - eye).normalize_or_zero(),
                cockpit_view,
                view_distance,
            );
            set_default_camera();
            if !holding
                && !replay_review
                && (replay.is_paused()
                    || replay.camera() != ReplayCamera::Tv
                    || (replay.speed() - 1.0).abs() > 0.01)
            {
                let status = if replay.is_paused() {
                    format!("REPLAY [PAUSE] | Cam: {} | {:.2}x", replay.camera().label(), replay.speed())
                } else {
                    format!("REPLAY | Cam: {} | {:.2}x", replay.camera().label(), replay.speed())
                };
                draw_rectangle(10.0, screen_height() - 32.0, 340.0, 24.0, Color::new(0.0, 0.0, 0.0, 0.55));
                draw_text(&status, 18.0, screen_height() - 14.0, 15.0, WHITE);
            }
            race.draw_finish(
                result,
                Telemetry {
                    speed: car.velocity.length() * 3.6,
                    rpm: car.powertrain.engine.rpm(),
                    gear: car.powertrain.gear(),
                    progress: 1.0,
                    splits: result.splits.len(),
                    last_split: None,
                    last_split_index: None,
                },
            );
            #[cfg(not(feature = "demo"))]
            race.capture_review();
            let _ = crate::gfx::lens_ui::tick_and_draw();
                }
                None
            };
            if let Some(result) = early_exit {
                return result;
            }
            next_frame().await;
            continue;
        }
        let signal = race.input(&pad);
        if matches!(signal, RaceInput::Return) {
            pads.stop_rumble();
            pads.stop_ffb();
            return None;
        }
        let frame_start = Instant::now();
        let real_frame_time = get_frame_time();
        let frame_time = real_frame_time.min(0.1);
        let mut reset = matches!(signal, RaceInput::Restart);
        let paused = matches!(signal, RaceInput::Pause)
            || session.free_camera.is_active();
        let (input, particle_time, physics_steps, impacts, f9_pressed, driving, map_review_active) = {
            let DriveSession {
                terrain,
                obstacles,
                props,
                scene,
                car,
                previous_car,
                damage,
                particles,
                exhaust,
                exhaust_elapsed,
                audio,
                suspension_log,
                sim_clock_s,
                billboard,
                weather_eye,
                elapsed,
                off_track_timer,
                development_mode,
                frametime_history,
                damage_overlay,
                route,
                replay,
                ghost,
                ghost_path,
                stage_id,
                car_id,
                finish,
                arrival_eye,
                finish_impacts,
                #[cfg(not(feature = "demo"))]
                map_review,
                ..
            } = &mut *session;
        if is_key_pressed(KeyCode::F5) {
            *damage_overlay = !*damage_overlay;
        }
        if is_key_pressed(KeyCode::F8) {
            *development_mode = !*development_mode;
            set_gpu_timestamp_readback(*development_mode);
        }
        if !paused && is_key_pressed(KeyCode::O) {
            scene.panels_mut().toggle_openings();
        }
        if paused
            && is_key_pressed(KeyCode::F10)
            && let Some(path) = &tire_profile_path
        {
            match footprint::Profile::read(path) {
                Ok(profile) => {
                    spawn.footprint_profile = profile;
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
                        let mut axles = scene.axles.with_vehicle_and_profile(
                            vehicle.chassis,
                            vehicle.tarmac_suspension,
                            &json,
                        )?;
                        axles.underbody = vehicle.underbody(&axles);
                        Ok((vehicle, axles))
                    });
                match result {
                    Ok((vehicle, mut axles)) => {
                        axles.apply_suspension_setup(setup);
                        spawn.update_spawn_suspension(scene.axles, axles);
                        spawn.powertrain = vehicle.powertrain(setup);
                        spawn.footprint_profile = vehicle.footprint_profile(setup.tires);
                        if let Some(tire_path) = &tire_profile_path
                            && let Ok(profile) = footprint::Profile::read(tire_path)
                        {
                            spawn.footprint_profile = profile;
                        }
                        scene.axles = axles;
                        reset = true;
                        eprintln!("Configuration véhicule rechargée (car.json + suspension.json).");
                    }
                    Err(error) => eprintln!("Configuration véhicule refusée : {error}"),
                }
            } else {
                let result = std::fs::read_to_string(path)
                    .map_err(|error| error.to_string())
                    .and_then(|json| scene.axles.with_profile(&json));
                match result {
                    Ok(mut axles) => {
                        axles.apply_suspension_setup(setup);
                        spawn.update_spawn_suspension(scene.axles, axles);
                        scene.axles = axles;
                        reset = true;
                        eprintln!("Profil de suspension rechargé.");
                    }
                    Err(error) => eprintln!("Profil de suspension refusé : {error}"),
                }
            }
        }
        let f9_pressed = is_key_pressed(KeyCode::F9);
        if f9_pressed && let Some(log) = suspension_log {
            log.mark();
        }
        let mut manual_recover = is_key_pressed(KeyCode::Backspace);
        let mut input = bound_controls(race.keys());
        input.accelerate = input.accelerate.max(pad.throttle);
        input.brake = input.brake.max(pad.brake);
        input.handbrake |= pad.held(race.pad_buttons()[0]);
        if input.steer == 0.0 {
            input.steer = pad.steer;
            input.steering_assist = pad.steering_assist;
        }
        let mut particle_time = std::time::Duration::ZERO;
        let mut staging_time = 0.0;
        if !paused && !reset {
            let countdown = race.countdown();
            if countdown != Some(0.0) {
                staging_time = frame_time.min(countdown.unwrap_or(frame_time));
                *elapsed += staging_time;
                while *elapsed >= STEP {
                    *elapsed -= STEP;
                    let already_at_launch_rpm = car.powertrain.holding_launch_rpm(input.accelerate);
                    car.powertrain.stage_start(input.accelerate);
                    let launch_flash = exhaust.update_launch(
                        car.powertrain.holding_launch_rpm(input.accelerate),
                    );
                    scene.trigger_exhaust(car, launch_flash);
                    scene.advance_exhaust(car, exhaust_elapsed);
                    let particle_start = Instant::now();
                    particles.tick(car, terrain, *weather_eye, false, None);
                    particle_time += particle_start.elapsed();
                    if countdown.is_none() {
                        race.stage_start(
                            already_at_launch_rpm
                                && car.powertrain.holding_launch_rpm(input.accelerate),
                            STEP,
                        );
                    }
                }
            }
            if let Some(remaining) = countdown {
                race.tick(real_frame_time);
                if remaining > 0.0 && race.countdown() == Some(0.0) {
                    *elapsed = 0.0;
                    exhaust.update_launch(false);
                    car.powertrain.release_start();
                }
            }
        }
        #[cfg(not(feature = "demo"))]
        let map_review_active = map_review.is_some();
        #[cfg(feature = "demo")]
        let map_review_active = false;
        let driving = !paused && !reset && !map_review_active && race.countdown() == Some(0.0);
        let mut physics_steps = 0;
        let mut impacts = physics::Impacts::default();
        if driving {
            let dt = frame_time - staging_time;
            *elapsed += dt;
            *sim_clock_s += dt;
        }
        while *elapsed >= STEP && driving && !reset {
            *elapsed -= STEP;
            physics_steps += 1;
            *previous_car = *car;
            input.shift = race.manual.then(|| race.take_shift());
            car.surface_wetness = particles.wetness().clamp(0.0, 1.0);
            if !car.step(
                input,
                terrain,
                obstacles.at(*billboard),
                &scene.collider,
                scene.axles,
            ) {
                reset = true;
            } else {
                let flashes = exhaust.update(&car.powertrain);
                scene.trigger_exhaust(car, flashes);
                scene.advance_exhaust(car, exhaust_elapsed);
                step_props(
                    props,
                    obstacles,
                    &scene.collider,
                    terrain,
                    *billboard,
                    previous_car.pose(),
                    car,
                    scene.axles,
                    replay.as_mut().map(Replay::prop_strikes),
                );
                impacts.accumulate(car.impacts);
                apply_step_impacts(
                    car,
                    scene.axles.chassis.mass_kg,
                    scene,
                    Some(damage),
                    particles,
                );
                let panel_hits = scene
                    .panels_mut()
                    .step(car, terrain, Some(obstacles.at(*billboard)), STEP);
                scene.sync_panel_collider();
                for ev in panel_hits {
                    let car_vel = car.velocity;
                    let mut p_imp = physics::Impacts::default();
                    if ev.is_scrape {
                        particles.emit_panel_sparks(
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
                            car.tire_contacts[corner].slip_speed =
                                car.tire_contacts[corner].slip_speed.max(scrub);
                            if car.tire_contacts[corner].surface == 0 {
                                car.tire_contacts[corner].surface = car.surface;
                            }
                        }
                    } else {
                        if ev.audio_strength >= 0.8 {
                            particles.emit_panel_sparks(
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
                        let chassis_mass = scene.axles.chassis.mass_kg;
                        scene.shell_mut().apply_impact(
                            ev.local_point,
                            ev.local_normal,
                            ev.energy_j,
                            chassis_mass,
                        );
                    }
                    car.velocity.x += ev.car_dv_xz.x;
                    car.velocity.z += ev.car_dv_xz.y;
                    car.angular_speed.y += ev.car_dyaw;
                }
                let hard_limits = car.suspension_contacts.map(|c| c.hard_limit_force);
                damage.step_mechanical_wear(hard_limits, STEP);
                let mut fx = damage.effects();
                fx.aero_front_scale *= scene.shell().front_aero_scale();
                fx.aero_rear_scale *= scene.panels().rear_aero_scale();
                car.damage = fx;
                let particle_start = Instant::now();
                particles.tick(
                    car,
                    terrain,
                    *weather_eye,
                    true,
                    Some(effects::ParticleScene {
                        previous_car: previous_car.pose(),
                        collider: &scene.collider,
                        scenery: obstacles.at(*billboard),
                        props,
                    }),
                );
                particle_time += particle_start.elapsed();
                if let Some(log) = suspension_log {
                    log.record(input, *billboard, *previous_car, *car);
                }
                if let Some(route) = route {
                    let crossed_finish = route.update(
                        previous_car.position.xz(),
                        car.position.xz(),
                        race.elapsed(),
                    );
                    if let Some(replay) = replay.as_mut() {
                        replay.record(*car, exhaust.sound(), flashes, crossed_finish);
                    }
                    if crossed_finish {
                        let result = RaceResult {
                            time: race.elapsed(),
                            splits: route.split_times().to_vec(),
                            exit: crate::frontend::FinishExit::Service,
                            car_state: PersistentCarState {
                                damage: damage.clone(),
                                shell_offsets: scene.shell().offsets(),
                                broken_windows: particles.broken_windows(),
                                detached_panels: scene.panels().detached_flags(),
                            },
                        };
                        let forward = car.forward();
                        *arrival_eye = car.position
                            + vec3(forward.y, 0.0, -forward.x) * 9.0
                            + vec3(forward.x, 0.0, forward.y) * 6.0
                            + Vec3::Y * 2.5;
                        if let Some(ground) = terrain.ground(arrival_eye.xz(), car.position.y) {
                            arrival_eye.y = arrival_eye.y.max(ground.height + 1.7);
                        }
                        if let (Some(replay), Some(path)) = (replay.as_ref(), ghost_path.as_ref()) {
                            let is_better = ghost
                                .as_ref()
                                .is_none_or(|existing| result.time < existing.total_time_s);
                            if is_better {
                                let saved = replay.to_saved_replay(stage_id, car_id, result.time);
                                if let Err(error) = saved.save(path) {
                                    eprintln!("Sauvegarde replay fantôme impossible : {error}");
                                } else {
                                    *ghost = Some(saved);
                                }
                            }
                        }
                        race.begin_replay(&result);
                        *finish = Some(result);
                        *finish_impacts = impacts;
                        *elapsed = 0.0;
                        break;
                    }
                    if let Some(word) = route.next_call(car.position.xz(), car.velocity.length()) {
                        race.call(word);
                    }
                    if !crossed_finish {
                        let up = car.pose().rotation * Vec3::Y;
                        let upside_down = up.y < 0.25 && car.velocity.length() < 1.0;
                        let off_track = matches!(
                            route.track_status(car.position.xz()),
                            route::TrackStatus::OffTrack { .. }
                        );
                        if off_track || upside_down {
                            *off_track_timer += STEP;
                        } else {
                            *off_track_timer = 0.0;
                        }
                        if (manual_recover || *off_track_timer > 2.5)
                            && let Some(pose) = route.recovery_pose(car.position.xz())
                        {
                            manual_recover = false;
                            *off_track_timer = 0.0;
                            let ground = terrain
                                .ground(pose.position, car.position.y)
                                .unwrap_or(terrain::Ground {
                                    height: car.position.y,
                                    normal: Vec3::Y,
                                    surface: car.surface,
                                });
                            let normal = Quat::from_rotation_y(-pose.heading) * ground.normal;
                            car.position = vec3(
                                pose.position.x,
                                ground.height + scene.axles.static_ride_height_for(car.tires),
                                pose.position.y,
                            );
                            car.heading = pose.heading;
                            car.pitch = normal.z.atan2(normal.y);
                            car.roll = -normal.x.asin();
                            car.velocity = Vec3::ZERO;
                            car.angular_speed = Vec3::ZERO;
                            car.steering = 0.0;
                            car.steering_command = 0.0;
                            for (wheel, strut) in car.wheels.iter_mut().zip(scene.axles.wheels) {
                                wheel.travel = strut.static_travel;
                                wheel.speed = 0.0;
                                wheel.spin_rate = 0.0;
                                wheel.contact_deflection = Vec2::ZERO;
                                wheel.lateral_shear_m = 0.0;
                                wheel.relaxed_slip = Vec2::ZERO;
                                wheel.normalized_slip = 0.0;
                            }
                            car.powertrain.output_spin = [0.0; 4];
                            car.powertrain.input_spin = 0.0;
                            car.powertrain.shaft_twist = [0.0; 4];
                            car.powertrain.shaft_torque = [0.0; 4];
                            car.powertrain.clutch = 0.0;
                            car.powertrain.selected_gear = 1;
                            car.impacts = physics::Impacts::default();
                            *previous_car = *car;
                            route.align_after_recovery(pose.gate_index);
                            if let Some(audio) = audio.as_ref() {
                                audio.reset_transients();
                            }
                            race.add_penalty(5.0);
                        }
                    }
                }
            }
        }
            (input, particle_time, physics_steps, impacts, f9_pressed, driving, map_review_active)
        };
        if session.finish.is_some() {
            continue;
        }
        if reset {
            session.reset_stage(race);
        }
        play_fireworks(
            &mut session.particles,
            &firework_samples,
            &race,
            &mut session.firework_sinks,
            paused,
        );
        let simulation_end = Instant::now();
        let speed_kmh = session.car.velocity.length() * 3.6;
        session.update_audio(paused, reset, impacts, input.accelerate, &race);
        let audio_parameters_end = Instant::now();
        let (
            cockpit_view,
            camera_end,
            audio_end,
            render_end,
            size,
            submitted_particles,
            exit_review,
        ) = {
            let DriveSession {
                terrain,
                obstacles,
                props,
                scene,
                spawn,
                car,
                previous_car,
                damage,
                particles,
                exhaust_elapsed,
                audio,
                f9_snaps,
                sim_clock_s,
                eye,
                weather_eye,
                billboard,
                elapsed,
                development_mode,
                frametime_history,
                damage_overlay,
                orbit,
                head_motion,
                free_camera,
                last_camera_mode,
                route,
                route_track,
                ghost,
                finish,
                harnesses,
                #[cfg(not(feature = "demo"))]
                map_review,
                acoustic_enabled,
                trackside,
                audio_cut,
                previous_view,
                last_camera_flags,
                trackside_eye,
                setup,
                installed_stage,
                env_mirrors_enabled,
                automated_review,
                ..
            } = &mut *session;
        // Advance the drawing pose between physics ticks, even on frames without a tick.
        let fraction = *elapsed / STEP;
        let mut render_car = previous_car.interpolate_for_render(*car, fraction);
        harnesses.apply_cockpit_pose(&mut race.camera, &mut render_car);
        let target_eye = chase_camera(&render_car, terrain);
        *eye = eye.lerp(target_eye, 1.0 - (-14.0 * frame_time).exp());
        let mut camera_eye = *eye;
        let mut target = camera_target(&render_car);
        let camera_mode = camera::CameraMode::from_index(race.camera);
        let camera_changed = camera_mode != *last_camera_mode;
        if camera_changed {
            if camera_mode == camera::CameraMode::Cockpit {
                head_motion.reset();
            }
            *last_camera_mode = camera_mode;
        }
        let rear_view = race.rear_view() || pad.held(race.pad_buttons()[2]);
        let impact_energy = impacts.scenery.energy_j
            + impacts.scrape.energy_j
            + impacts.ground.energy_j
            + impacts.sign.energy_j;
        if driving && !paused && finish.is_none() {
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
            head_motion.step(frame_time, render_car.pose(), world_vel, impact_energy);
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
                    let (eye_w, target_w, up_w) = head_motion.apply_to_camera(
                        pose,
                        scene.cockpit_eye(),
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
                    camera_eye = pose.position + pose.rotation * scene.hood_eye();
                    target = camera_eye + pose.rotation * (Vec3::Z * 10.0 - Vec3::Y * 0.65);
                    up = pose.rotation * Vec3::Y;
                    z_near = 0.05;
                }
                camera::CameraMode::Bumper => {
                    let pose = render_car.pose();
                    camera_eye = pose.position + pose.rotation * scene.bumper_eye();
                    target = camera_eye + pose.rotation * (Vec3::Z * 10.0 - Vec3::Y * 0.25);
                    up = pose.rotation * Vec3::Y;
                    z_near = 0.05;
                }
            }
        }
        let orbit_view = camera_mode.is_chase() && !rear_view;
        if driving {
            let look = if orbit_view { pad.look } else { Vec2::ZERO };
            orbit.update(look, !*development_mode && speed_kmh > 3.0, frame_time);
        }
        if orbit_view {
            let car_center = render_car.position + Vec3::Y * 0.3;
            let orbiting = orbit.apply(car_center, &mut camera_eye, &mut target, |xz| {
                terrain
                    .ground(xz, render_car.position.y)
                    .map(|ground| ground.height)
            });
            if orbiting && let Some(ground) = terrain.ground(camera_eye.xz(), render_car.position.y)
            {
                camera_eye.y = camera_eye.y.max(ground.height + 1.1);
            }
            camera_eye = if camera_mode == camera::CameraMode::ChaseNear {
                camera::near_chase_eye(camera_eye, target, car_center)
            } else {
                camera::far_chase_eye(camera_eye, target, car_center)
            };
            if let Some(ground) = terrain.ground(camera_eye.xz(), render_car.position.y) {
                camera_eye.y = camera_eye.y.max(ground.height + 0.80);
            }
            fovy = camera::CHASE_FOVY;
        }
        if !*automated_review && !map_review_active && is_key_pressed(KeyCode::F4) {
            if free_camera.is_active() {
                free_camera.exit();
            } else {
                free_camera.enter(camera_eye, target, fovy);
            }
        }
        if free_camera.is_active() {
            let move_local = vec3(
                f32::from(is_key_down(KeyCode::D) || is_key_down(KeyCode::Right))
                    - f32::from(is_key_down(KeyCode::A) || is_key_down(KeyCode::Left)),
                f32::from(is_key_down(KeyCode::E)) - f32::from(is_key_down(KeyCode::Q)),
                f32::from(is_key_down(KeyCode::W) || is_key_down(KeyCode::Up))
                    - f32::from(is_key_down(KeyCode::S) || is_key_down(KeyCode::Down)),
            );
            let look_delta = vec2(
                pad.look.x
                    + (f32::from(is_key_down(KeyCode::L)) - f32::from(is_key_down(KeyCode::J))),
                pad.look.y
                    + (f32::from(is_key_down(KeyCode::K)) - f32::from(is_key_down(KeyCode::I))),
            );
            let (_, wheel_y) = crate::gfx::mouse_wheel();
            let zoom_delta = wheel_y
                + (f32::from(is_key_down(KeyCode::Equal) || is_key_down(KeyCode::KpAdd))
                    - f32::from(is_key_down(KeyCode::Minus) || is_key_down(KeyCode::KpSubtract)))
                    * frame_time
                    * 6.0;
            let roll_delta = f32::from(is_key_down(KeyCode::RightBracket))
                - f32::from(is_key_down(KeyCode::LeftBracket));
            let speed_mult = if is_key_down(KeyCode::LeftShift) || is_key_down(KeyCode::RightShift)
            {
                3.0
            } else if is_key_down(KeyCode::LeftControl) || is_key_down(KeyCode::RightControl) {
                0.25
            } else {
                1.0
            };
            free_camera.update(
                frame_time,
                move_local,
                look_delta,
                zoom_delta,
                roll_delta,
                speed_mult,
                |xz| terrain.ground(xz, render_car.position.y).map(|g| g.height),
            );
            let (free_eye, free_target, free_up, free_fovy) = free_camera.camera();
            camera_eye = free_eye;
            target = free_target;
            up = free_up;
            fovy = free_fovy;
            z_near = 0.08;
        }
        let camera_end = Instant::now();
        {
            if !paused && is_key_pressed(KeyCode::F7) {
                *trackside = !*trackside;
            }
            if *trackside {
                camera_eye = *trackside_eye;
                target = camera_target(&render_car);
                up = Vec3::Y;
                fovy = camera::DRIVING_FOVY;
                z_near = 0.12;
            }
            let view = (race.camera, rear_view, *trackside, paused, *acoustic_enabled);
            if reset || *previous_view != Some(view) {
                *audio_cut = audio_cut.wrapping_add(1);
                *previous_view = Some(view);
            }
            if let Some(audio) = &audio {
                audio.acoustic_pose(acoustic_camera(
                    &render_car,
                    scene,
                    camera_eye,
                    target,
                    *audio_cut,
                    *acoustic_enabled && !paused,
                ));
            }
        }
        let audio_end = Instant::now();
        #[cfg(not(feature = "demo"))]
        if let Some(review) = &map_review
            && let Some(shot) = review.current_shot()
        {
            camera_eye = shot.eye;
            target = shot.target;
            up = Vec3::Y;
            fovy = shot.fovy;
            z_near = 0.12;
            if let Some((park_pos, park_heading)) = shot.park_car
                && let Some(ground) = terrain.ground(park_pos.xz(), park_pos.y)
            {
                render_car = Car::at_start_with_setup(
                    vec3(park_pos.x, ground.height, park_pos.z),
                    park_heading,
                    ground,
                    scene.axles,
                    *setup,
                    spawn.powertrain,
                );
            }
        }
        let trackside_active = *trackside;
        let mut cockpit_view = !map_review_active
            && !free_camera.is_active()
            && camera_mode == camera::CameraMode::Cockpit
            && !rear_view
            && !trackside_active;
        if let Some(audio) = &audio {
            let (cone_angle, listener_dist) =
                listener_cone_and_distance(render_car.pose(), camera_eye);
            audio.set_listener_context(cockpit_view, cone_angle, listener_dist);
        }
        let mut mirrors_enabled = *env_mirrors_enabled
            && !map_review_active
            && !free_camera.is_active()
            && !matches!(
                camera_mode,
                camera::CameraMode::Hood | camera::CameraMode::Bumper
            )
            && !rear_view
            && !trackside_active;
        let view_distance = if harnesses.perf_bench_active() {
            crate::frontend::ViewDistance::Infinite
        } else {
            race.view_distance()
        };
        let mut view_forward = (target - camera_eye).normalize_or_zero();
        scene.set_time_of_day(race.time_of_day());
        let review_overrides = harnesses.apply_scene_and_camera(
            *installed_stage,
            terrain,
            obstacles,
            props,
            scene,
            particles,
            car,
            previous_car,
            &mut render_car,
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
        if !paused && !*automated_review {
            scene.advance_atmosphere_clock(frame_time);
        }
        if !paused && !harnesses.cloth_review_active() {
            scene.step_cloth(frame_time, render_car.position);
        }
        scene.begin_frame(&render_car, terrain, &particles);
        scene.render_shadows(&render_car, target, view_forward, &props, fraction, &particles);
        if mirrors_enabled {
            if !paused {
                scene.update_mirrors(frame_time, &render_car, impact_energy);
            }
            scene.render_mirrors(
                &render_car,
                camera_eye,
                &props,
                fraction,
                &particles,
                view_distance,
                cockpit_view,
            );
        }
        *billboard = billboard_basis(target, camera_eye);
        clear_background(scene.horizon_clear_color(particles));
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
        let exhaust_world_pos = scene
            .exhaust_position
            .map(|local| car_pose.position + car_pose.rotation * local);
        let rpm_norm = (car.powertrain.engine.rpm() / 7500.0).clamp(0.0, 1.0);
        let mut exhaust_heat =
            (1.0 - (speed_kmh / 95.0).clamp(0.0, 1.0)) * (0.45 + 0.55 * rpm_norm);
        #[cfg(not(feature = "demo"))]
        if let Some(h) = review_overrides.lens_heat {
            exhaust_heat = h;
        }
        let camera_flags = (rear_view, free_camera.is_active(), trackside_active);
        let camera_flags_changed = camera_flags != *last_camera_flags;
        *last_camera_flags = camera_flags;
        let camera_cut = reset || camera_changed || camera_flags_changed;
        set_lens_params(scene.lens_frame_params(
            lens_profile,
            particles,
            focus_distance_m,
            exhaust_world_pos,
            exhaust_heat,
            frame_time,
            camera_cut,
        ));
        set_camera(&camera);
        *weather_eye = camera_eye;
        let submitted_particles = scene.draw(
            &render_car,
            terrain,
            camera_eye,
            camera_vp,
            *billboard,
            props,
            fraction,
            fraction,
            particles,
            (camera.target - camera.position).normalize_or_zero(),
            cockpit_view,
            view_distance,
        );
        if !map_review_active
            && race.time_trial
            && race.ghost_car_enabled()
            && race.elapsed() > 0.0
            && let Some(sample) = ghost.as_ref().and_then(|g| g.sample_at(race.elapsed()))
        {
            scene.draw_ghost(sample.pose());
        }
        set_default_camera();
        if !map_review_active {
            if !paused
                && finish.is_none()
                && camera_mode.is_chase()
                && !crate::gfx::lens_ui::is_open()
            {
                scene
                    .panels_mut()
                    .interact_and_draw_latches(&camera, render_car.pose());
            }
            if *development_mode {
                let mut linkage_car = render_car;
                for (i, wheel) in linkage_car.wheels.iter_mut().enumerate() {
                    wheel.travel = previous_car.wheels[i].travel.lerp(wheel.travel, fraction);
                }
                development::draw_geometry(&camera, &linkage_car, scene.axles);
                if matches!(signal, RaceInput::Run) {
                    development::draw_panel(car, scene.axles);
                    development::draw_frametime_graph(frametime_history);
                }
            }
            if *damage_overlay && matches!(signal, RaceInput::Run) && finish.is_none() {
                development::draw_damage_overlay(&damage);
            }
            if free_camera.is_active() {
                draw_rectangle(0.0, screen_height() - 28.0, screen_width(), 28.0, Color::new(0.0, 0.0, 0.0, 0.55));
                draw_text(
                    &format!(
                        "PHOTO MODE (F4: quitter) | WASD/Flèches: déplacer | Q/E: haut/bas | IJKL/Stick D: orienter | Molette/+-: FOV {:.0}° | [/]: roulis {:.0}° | Shift/Ctrl: vitesse",
                        free_camera.fovy_deg, free_camera.roll_deg
                    ),
                    12.0,
                    screen_height() - 9.0,
                    14.0,
                    WHITE,
                );
            } else {
                race.draw(Telemetry {
                    speed: speed_kmh,
                    rpm: car.powertrain.engine.rpm(),
                    gear: car.powertrain.gear(),
                    progress: route.as_ref().map_or(0.0, Route::progress),
                    splits: route.as_ref().map_or(0, Route::splits),
                    last_split: route
                        .as_ref()
                        .and_then(|route| route.split_times().last().copied()),
                    last_split_index: route
                        .as_ref()
                        .and_then(|route| route.split_times().len().checked_sub(1)),
                });
            }
            let _ = crate::gfx::lens_ui::tick_and_draw();
            if let Some(snaps) = f9_snaps {
                let proj = route_track
                    .as_ref()
                    .and_then(|track| track.project(render_car.position.xz()));
                let sample = frame_log::F9PoseSample {
                    sim_s: *sim_clock_s,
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
                if !paused && finish.is_none() {
                    snaps.push_pose(sample);
                }
            }
        }
        let size = (screen_width() as u32, screen_height() as u32);
        let render_end = Instant::now();
        let exit_review = {
            #[cfg(not(feature = "demo"))]
            let map_done = map_review
                .as_mut()
                .is_some_and(map_sdk::MapReview::capture_and_advance);
            #[cfg(feature = "demo")]
            let map_done = false;
            map_done || harnesses.capture_before_present(*installed_stage)
        };
        (
            cockpit_view,
            camera_end,
            audio_end,
            render_end,
            size,
            submitted_particles,
            exit_review,
        )
        };
        if exit_review {
            return None;
        }
        next_frame().await;
        if session.development_mode {
            let cpu_ms = (Instant::now() - frame_start).as_secs_f32() * 1000.0;
            let gpu_ms = last_gpu_profile_stats().and_then(|st| {
                st.has_gpu_timestamps.then_some(
                    (st.shadow_c0_ms
                        + st.shadow_c1_ms
                        + st.mirrors_ms
                        + st.main_3d_ms
                        + st.post_process_ms
                        + st.tonemap_ms
                        + st.ui2d_ms
                        + st.blit_ms) as f32,
                )
            });
            session.frametime_history.push(cpu_ms, gpu_ms);
        }
        if session.harnesses.record_perf_after_present(
            &session.stage_label,
            cockpit_view,
            frame_start,
            simulation_end,
            audio_parameters_end,
            camera_end,
            audio_end,
            render_end,
        ) {
            return None;
        }
        if let Some(log) = &mut session.frame_log {
            let now = Instant::now();
            log.record(
                now,
                FrameTiming {
                    simulation: simulation_end - frame_start,
                    particles: particle_time,
                    audio: (audio_parameters_end - simulation_end) + (audio_end - camera_end),
                    render: (camera_end - audio_parameters_end) + (render_end - audio_end),
                    // Includes Macroquad's final draw calls, swap and OS scheduling.
                    between_frames: now - render_end,
                    physics_steps,
                    position: session.car.position,
                    speed_kmh,
                    size,
                    submitted_particles,
                },
                || session.particles.particle_counts(),
            );
        }
    }
}

