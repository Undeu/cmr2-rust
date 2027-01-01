pub(crate) mod astronomy;
pub(crate) mod atmosphere;
mod body_contact;
mod camera;
pub(crate) mod championship_calendar;
pub(crate) mod cloth;
mod convex;
pub(crate) mod damage;
mod development;
mod dynamic_body;
mod effects;
mod engine;
mod engine_audio;
mod exhaust;
mod footprint;
mod frame_log;
mod grip_overlay;
mod ground_color;
mod live_tuning;
pub(crate) mod map_sdk;
mod mirrors;
mod obstacles;
mod panels;
mod physics;
mod poles;
mod powertrain;
mod props;
mod race_loop;
mod replay;
mod replay_loop;
mod review;
mod route;
mod scene;
mod setup;
mod smoke_atlas;
mod stage_model;
mod surface_detail;
mod suspension;
mod suspension_profile;
mod tarmac_hard;
mod terrain;
mod texture_mask;
mod tire;
mod tire_model;
mod vehicle;

const BODY_VERTICAL_OFFSET: f32 = 0.12;

use std::{path::Path, time::Instant};

use crate::frontend::{RaceInput, RaceOverlay, RaceResult};
use crate::gamepad::Gamepads;
use crate::gfx::{
    KeyCode, Vec3, get_frame_time, is_key_pressed, last_gpu_profile_stats, next_frame,
    prevent_quit, vec3,
};
use glam::Vec3Swizzles;
#[cfg(test)]
use crate::gfx::{Mat3, Quat, Vec2, vec2};
#[cfg(test)]
use crate::car_materials;
use crate::{Result, archive, collision_mesh, decode};
use engine_audio::{AudioSource, EngineAudio};
use exhaust::Exhaust;
use frame_log::{FrameLog, FrameTiming, SuspensionLog};
use obstacles::{BillboardBasis, Obstacles};
#[cfg(test)]
use physics::Controls;
use physics::{Car, STEP};
use props::Prop;
#[cfg(test)]
use props::step_props;
use replay::{Replay, SavedReplay, ghost_replay_path};
use route::Route;
#[cfg(test)]
use scene::car_geometry;
pub(crate) use scene::SetupCar;
use scene::Scene;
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
    AudioFxState, CameraState, DevState, DriveSession, ReplayState, SimState, billboard_basis,
    camera_target, chase_camera, play_fireworks,
};

#[allow(clippy::too_many_arguments)]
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
    {
        let mut initial_fx = damage.effects();
        initial_fx.aero_front_scale *= scene.shell().front_aero_scale();
        initial_fx.aero_rear_scale *= scene.panels().rear_aero_scale();
        spawn.damage = initial_fx;
    }
    let initial_billboard = billboard_basis(camera_target(&spawn), chase_camera(&spawn, &terrain));
    spawn.settle_at_spawn(
        &terrain,
        obstacles.at(initial_billboard),
        &scene.collider,
        scene.axles,
    );
    let mut car = spawn;
    let previous_car = spawn;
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
    let automated_review =
        harnesses.is_active() || map_review.is_some() || crate::storage::is_automated_review_env();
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
    let eye = chase_camera(&car, &terrain);
    let weather_eye = eye;
    let billboard = billboard_basis(camera_target(&car), eye);
    let last_camera_mode = camera::CameraMode::from_index(race.camera);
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
    let live_tuning = live_tuning::LiveTuningState::new(
        vehicle_id,
        &race.vehicle_label,
        &spawn,
        &scene.axles,
    );
    let mut session = Box::new(DriveSession {
        terrain,
        obstacles,
        props,
        scene,
        sim: SimState {
            spawn,
            car,
            previous_car,
            damage,
            initial_shell_offsets,
            sim_clock_s: 0.0,
            elapsed: 0.0,
            auto_recovery: route::AutoRecoveryTracker::default(),
            recover_hold_s: 0.0,
            recover_hold_armed: true,
            initial_car,
            stage_label,
            setup,
            live_tuning,
            installed_stage,
            automated_review,
        },
        audio_fx: AudioFxState {
            particles,
            exhaust,
            exhaust_elapsed,
            audio,
            firework_sinks,
            acoustic_enabled: true,
            audio_cut: 0,
            previous_view: None,
        },
        camera: CameraState {
            eye,
            weather_eye,
            billboard,
            orbit: camera::Orbit::default(),
            head_motion: camera::CockpitHeadMotion::default(),
            free_camera: camera::FreeCamera::default(),
            last_camera_mode,
            trackside: false,
            last_camera_flags: (false, false, false),
            trackside_eye,
            env_mirrors_enabled,
        },
        replay: ReplayState {
            route,
            route_track,
            replay,
            ghost,
            ghost_path,
            stage_id,
            car_id,
            finish,
            arrival_eye,
            arrival_cut: true,
            replay_started: false,
            finish_impacts: physics::Impacts::default(),
            review_loops: 0,
        },
        dev: DevState {
            frame_log,
            suspension_log,
            f9_snaps,
            development_mode: !cfg!(feature = "demo")
                && crate::storage::is_automated_review_env()
                && std::env::var_os("CMR2_DEV_GEOMETRY").is_some(),
            frametime_history: development::FrametimeHistory::default(),
            damage_overlay: true,
            grip_overlay: grip_overlay::GripOverlayState::default(),
            harnesses,
            #[cfg(not(feature = "demo"))]
            map_review,
        },
    });
    loop {
        let pad = pads.poll();
        if session.replay.finish.is_some() {
            if let Some(result) =
                replay_loop::step_replay_frame(&mut session, race, &pad, &firework_samples)
            {
                return result;
            }
            next_frame().await;
            continue;
        }
        if !session.sim.automated_review && !session.sim.live_tuning.is_capturing_text() {
            if is_key_pressed(KeyCode::F6) {
                session.sim.live_tuning.toggle_open();
            } else if session.sim.live_tuning.is_open()
                && !session.sim.live_tuning.ui.preset_drawer_open
                && is_key_pressed(KeyCode::Escape)
            {
                session.sim.live_tuning.toggle_open();
            }
        }
        let overlay_open = session.sim.live_tuning.is_open();
        let capturing_text = session.sim.live_tuning.is_capturing_text();
        crate::gfx::perf_ui::set_keyboard_blocked(capturing_text);
        let signal = race.input_with_overlay(&pad, overlay_open, capturing_text);
        if matches!(signal, RaceInput::Return) {
            pads.stop_rumble();
            pads.stop_ffb();
            return None;
        }
        if matches!(signal, RaceInput::LiveTuning) {
            session.sim.live_tuning.open_from_pause();
        }
        let frame_start = Instant::now();
        let real_frame_time = get_frame_time();
        let frame_time = real_frame_time.min(0.1);
        let reset = matches!(signal, RaceInput::Restart);
        let paused = matches!(signal, RaceInput::Pause)
            || session.camera.free_camera.is_active()
            || (session.sim.live_tuning.is_open() && session.sim.live_tuning.paused_by_workshop);
        let step_out = race_loop::step_race_physics(
            &mut session,
            race,
            &pad,
            paused,
            reset,
            real_frame_time,
            frame_time,
            profile_path,
            tire_profile_path.as_ref(),
        );
        if session.replay.finish.is_some() {
            continue;
        }
        if step_out.reset {
            session.reset_stage(race);
        }
        play_fireworks(
            &mut session.audio_fx.particles,
            &firework_samples,
            race,
            &mut session.audio_fx.firework_sinks,
            paused,
        );
        let simulation_end = Instant::now();
        let speed_kmh = session.sim.car.velocity.length() * 3.6;
        session.update_audio(
            paused,
            step_out.reset,
            step_out.impacts,
            step_out.input.accelerate,
            race,
        );
        let audio_parameters_end = Instant::now();
        let render_out = race_loop::render_race_frame(
            &mut session,
            race,
            pads,
            &pad,
            signal,
            paused,
            step_out.reset,
            step_out.driving,
            step_out.map_review_active,
            step_out.f9_pressed,
            step_out.impacts,
            speed_kmh,
            frame_time,
        );
        if render_out.exit_review {
            return None;
        }
        if crate::gfx::perf_ui::is_open() {
            let sim_total_ms = (simulation_end - frame_start).as_secs_f64() * 1000.0;
            let part_cpu_ms = step_out.particle_time.as_secs_f64() * 1000.0;
            let audio_ms = ((audio_parameters_end - simulation_end)
                + (render_out.audio_end - render_out.camera_end))
                .as_secs_f64()
                * 1000.0;
            let (p_alive, _) = session.audio_fx.particles.particle_counts();
            crate::gfx::perf_ui::record_drive_cpu_sample(crate::gfx::perf_ui::CpuDriveSample {
                physics_ms: (sim_total_ms - part_cpu_ms).max(0.0),
                particles_cpu_ms: part_cpu_ms,
                cloth_ms: render_out.cloth_ms,
                audio_ms,
                render_shadows_ms: render_out.render_shadows_ms,
                render_mirrors_ms: render_out.render_mirrors_ms,
                render_scene_ms: render_out.render_scene_ms,
                render_ui_ms: render_out.render_ui_ms,
                physics_steps: step_out.physics_steps,
                particles_alive: p_alive,
            });
        }
        next_frame().await;
        if session.dev.development_mode {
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
            session.dev.frametime_history.push(cpu_ms, gpu_ms);
        }
        if session.dev.harnesses.record_perf_after_present(
            &session.sim.stage_label,
            render_out.cockpit_view,
            frame_start,
            simulation_end,
            audio_parameters_end,
            render_out.camera_end,
            render_out.audio_end,
            render_out.render_end,
        ) {
            return None;
        }
        if let Some(log) = &mut session.dev.frame_log {
            let now = Instant::now();
            log.record(
                now,
                FrameTiming {
                    simulation: simulation_end - frame_start,
                    particles: step_out.particle_time,
                    audio: (audio_parameters_end - simulation_end)
                        + (render_out.audio_end - render_out.camera_end),
                    render: (render_out.camera_end - audio_parameters_end)
                        + (render_out.render_end - render_out.audio_end),
                    // Includes Macroquad's final draw calls, swap and OS scheduling.
                    between_frames: now - render_out.render_end,
                    physics_steps: step_out.physics_steps,
                    position: session.sim.car.position,
                    speed_kmh,
                    size: render_out.size,
                    submitted_particles: render_out.submitted_particles,
                },
                || session.audio_fx.particles.particle_counts(),
            );
        }
    }
}
