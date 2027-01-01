use std::collections::BTreeMap;

use crate::frontend::{FinishInput, RaceOverlay, RaceResult, Telemetry};
use crate::gamepad::{Button, PadInput};
use crate::gfx::{
    Camera3D, Color, KeyCode, LensCameraProfile, Vec3, WHITE, clear_background, draw_rectangle,
    draw_text, get_frame_time, is_key_pressed, screen_height, set_camera, set_default_camera,
    set_lens_params,
};
use glam::Vec3Swizzles;

use super::camera;
use super::effects;
use super::engine_audio::CarAudio;
use super::physics::{self, Controls, STEP};
use super::props::{replay_props_in_world, step_props};
use super::replay::ReplayCamera;
use super::session::{
    DriveSession, acoustic_camera, apply_step_impacts, billboard_basis, camera_target,
    chase_camera, listener_cone_and_distance, play_fireworks,
};

pub(super) fn step_replay_frame(
    session: &mut DriveSession,
    race: &mut RaceOverlay<'_>,
    pad: &PadInput,
    firework_samples: &Option<BTreeMap<&str, &[u8]>>,
) -> Option<Option<RaceResult>> {
    let Some(result) = session.replay.finish.as_mut() else {
        return None;
    };
    let Some(replay) = session.replay.replay.as_mut() else {
        return Some(session.replay.finish.take());
    };
    let rewound = match race.finish_input(pad) {
        FinishInput::Exit(exit) => {
            #[cfg(not(feature = "demo"))]
            if race.review.is_some() {
                assert!(
                    session.replay.review_loops > 0,
                    "review must loop the replay before exiting"
                );
                eprintln!(
                    "Review replay wrapped {} times before {exit:?}",
                    session.replay.review_loops
                );
            }
            result.exit = exit;
            return Some(session.replay.finish.take());
        }
        FinishInput::Rewind => true,
        FinishInput::None => false,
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
    if rewound || (!holding && !session.replay.replay_started) {
        session.replay.replay_started = true;
        replay.rewind();
        session.sim.elapsed = 0.0;
        session.replay.finish_impacts = physics::Impacts::default();
        super::session::reset_replay_effects(
            &mut session.props,
            &mut session.audio_fx.particles,
            &mut session.scene,
            &mut session.audio_fx.firework_sinks,
            &mut session.audio_fx.exhaust_elapsed,
            session.audio_fx.audio.as_ref(),
        );
        session
            .scene
            .shell_mut()
            .restore_offsets(&session.sim.initial_shell_offsets);
    } else if (!holding && !replay.is_paused()) || (holding && !session.replay.arrival_cut) {
        let speed = if holding { 1.0 } else { replay.speed() };
        session.sim.elapsed = (session.sim.elapsed + get_frame_time().min(0.1) * speed).min(0.25);
    }
    while session.sim.elapsed >= STEP {
        session.sim.elapsed -= STEP;
        let (recorded, previous_pose, flashes) = if holding {
            // The timing gate stops the clock and recording. The scene
            // keeps running with locked wheels in the arrival shot.
            let previous = session.sim.car;
            session.sim.car.surface_wetness = session.audio_fx.particles.wetness().clamp(0.0, 1.0);
            if !session.sim.car.step(
                Controls::finish_wheel_lock(),
                &session.terrain,
                session.obstacles.at(session.camera.billboard),
                &session.scene.collider,
                session.scene.axles,
            ) {
                session.sim.car = previous;
                break;
            }
            step_props(
                &mut session.props,
                &session.obstacles,
                &session.scene.collider,
                &session.terrain,
                session.camera.billboard,
                previous.pose(),
                &mut session.sim.car,
                session.scene.axles,
                None,
            );
            (
                session.sim.car,
                previous.pose(),
                session
                    .audio_fx
                    .exhaust
                    .update(&session.sim.car.powertrain)
                    .flash,
            )
        } else {
            let tick = replay.advance();
            if tick.looped {
                session.replay.review_loops += 1;
                session.replay.finish_impacts = physics::Impacts::default();
                super::session::reset_replay_effects(
                    &mut session.props,
                    &mut session.audio_fx.particles,
                    &mut session.scene,
                    &mut session.audio_fx.firework_sinks,
                    &mut session.audio_fx.exhaust_elapsed,
                    session.audio_fx.audio.as_ref(),
                );
                session
                    .scene
                    .shell_mut()
                    .restore_offsets(&session.sim.initial_shell_offsets);
            }
            replay_props_in_world(
                &mut session.props,
                tick.strikes,
                &session.terrain,
                Some(session.obstacles.at(session.camera.billboard)),
            );
            let mut car = tick.car;
            car.populate_replay_contacts(tick.previous_car, &session.terrain, session.scene.axles);
            (car, tick.previous_car, tick.flashes)
        };
        if !holding {
            apply_step_impacts(
                &recorded,
                session.scene.axles.chassis.mass_kg,
                &mut session.scene,
                None,
                &mut session.audio_fx.particles,
            );
        }
        session.scene.panels_mut().step(
            &recorded,
            &session.terrain,
            Some(session.obstacles.at(session.camera.billboard)),
            STEP,
        );
        session.scene.sync_panel_collider();
        session.replay.finish_impacts.accumulate(recorded.impacts);
        session.scene.trigger_exhaust(&recorded, flashes);
        session
            .scene
            .advance_exhaust(&recorded, &mut session.audio_fx.exhaust_elapsed);
        session.audio_fx.particles.tick(
            &recorded,
            &session.terrain,
            if holding {
                session.replay.arrival_eye
            } else {
                session.camera.weather_eye
            },
            true,
            Some(effects::ParticleScene {
                previous_car: previous_pose,
                collider: &session.scene.collider,
                scenery: session.obstacles.at(session.camera.billboard),
                props: &session.props,
            }),
        );
        if !holding && replay.at_end() {
            // Publish the final step before clearing sound and effects on the loop.
            break;
        }
    }
    play_fireworks(
        &mut session.audio_fx.particles,
        firework_samples,
        race,
        &mut session.audio_fx.firework_sinks,
        false,
    );
    let (recorded, eye, target, up, fovy, z_near, cockpit_view, cut) = if holding {
        (
            session.sim.car,
            session.replay.arrival_eye,
            session.sim.car.position + Vec3::Y * 0.65,
            Vec3::Y,
            50.0_f32.to_radians(),
            0.12_f32,
            false,
            std::mem::take(&mut session.replay.arrival_cut),
        )
    } else {
        let (recorded, tv_eye, tv_target, tv_fovy, cut) =
            replay.frame(&session.terrain, &session.obstacles);
        match replay.camera() {
            ReplayCamera::Tv => (recorded, tv_eye, tv_target, Vec3::Y, tv_fovy, 0.12, false, cut),
            ReplayCamera::ChaseFar | ReplayCamera::ChaseNear => {
                let base_eye = chase_camera(&recorded, &session.terrain);
                let tgt = camera_target(&recorded);
                let center = recorded.position + Vec3::Y * 0.3;
                let mut cam_eye = if replay.camera() == ReplayCamera::ChaseNear {
                    camera::near_chase_eye(base_eye, tgt, center)
                } else {
                    camera::far_chase_eye(base_eye, tgt, center)
                };
                if let Some(ground) = session.terrain.ground(cam_eye.xz(), recorded.position.y) {
                    cam_eye.y = cam_eye.y.max(ground.height + 0.80);
                }
                (
                    recorded,
                    cam_eye,
                    tgt,
                    Vec3::Y,
                    camera::CHASE_FOVY,
                    0.12,
                    false,
                    false,
                )
            }
            ReplayCamera::Cockpit => {
                let pose = recorded.pose();
                let eye_w = pose.position + pose.rotation * session.scene.cockpit_eye();
                let look = pose.rotation * (Vec3::Z * 10.0 - Vec3::Y * 0.45).normalize();
                let up_w = (pose.rotation * Vec3::Y).normalize();
                (
                    recorded,
                    eye_w,
                    eye_w + look * 10.0,
                    up_w,
                    race.cockpit_fov_rad(),
                    0.05,
                    true,
                    false,
                )
            }
            ReplayCamera::Hood => {
                let pose = recorded.pose();
                let eye_w = pose.position + pose.rotation * session.scene.hood_eye();
                let tgt = eye_w + pose.rotation * (Vec3::Z * 10.0 - Vec3::Y * 0.65);
                (
                    recorded,
                    eye_w,
                    tgt,
                    pose.rotation * Vec3::Y,
                    camera::DRIVING_FOVY,
                    0.05,
                    false,
                    false,
                )
            }
            ReplayCamera::Bumper => {
                let pose = recorded.pose();
                let eye_w = pose.position + pose.rotation * session.scene.bumper_eye();
                let tgt = eye_w + pose.rotation * (Vec3::Z * 10.0 - Vec3::Y * 0.25);
                (
                    recorded,
                    eye_w,
                    tgt,
                    pose.rotation * Vec3::Y,
                    camera::DRIVING_FOVY,
                    0.05,
                    false,
                    false,
                )
            }
        }
    };
    if let Some(audio) = &session.audio_fx.audio {
        if cut {
            session.audio_fx.audio_cut = session.audio_fx.audio_cut.wrapping_add(1);
        }
        audio.acoustic_pose(acoustic_camera(
            &recorded,
            &session.scene,
            eye,
            target,
            session.audio_fx.audio_cut,
            session.audio_fx.acoustic_enabled,
        ));
        let (cone_angle, listener_dist) = listener_cone_and_distance(recorded.pose(), eye);
        audio.set_listener_context(cockpit_view, cone_angle, listener_dist);
        let audio_profile = if holding {
            super::engine_audio::AudioCameraProfile::ReplayTv
        } else {
            match replay.camera() {
                ReplayCamera::Tv => super::engine_audio::AudioCameraProfile::ReplayTv,
                ReplayCamera::ChaseFar | ReplayCamera::ChaseNear => {
                    super::engine_audio::AudioCameraProfile::Exterior
                }
                ReplayCamera::Cockpit => super::engine_audio::AudioCameraProfile::Cockpit,
                ReplayCamera::Hood | ReplayCamera::Bumper => {
                    super::engine_audio::AudioCameraProfile::Onboard
                }
            }
        };
        audio.set_camera_profile(audio_profile, session.audio_fx.audio_cut);
        let (car_audio, exhaust_sound) = if holding {
            (
                CarAudio::from(&session.sim.car),
                session.audio_fx.exhaust.sound(),
            )
        } else {
            replay.audio()
        };
        audio.update(
            car_audio,
            exhaust_sound,
            !holding && replay.is_paused(),
            false,
        );
        let (ub_int, ub_wet) = if !holding && replay.is_paused() {
            (0.0, 0.0)
        } else {
            session.audio_fx.particles.underbody_spray()
        };
        audio.set_underbody_spray(ub_int, ub_wet);
        audio.impacts(std::mem::take(&mut session.replay.finish_impacts));
    }
    session.camera.billboard = billboard_basis(target, eye);
    session.camera.weather_eye = eye;
    let view_distance = race.view_distance();
    let view_forward = (target - eye).normalize_or_zero();
    session.scene.set_time_of_day(race.time_of_day());
    session.scene.advance_atmosphere_clock(get_frame_time());
    session
        .scene
        .begin_frame(&recorded, &session.terrain, &session.audio_fx.particles);
    let (phys_w, phys_h) = crate::gfx::screen_phys_size();
    let cam_aspect = (phys_w / phys_h.max(1.0)).max(0.5);
    let replay_dt = if holding || !replay.is_paused() {
        (get_frame_time() * if holding { 1.0 } else { replay.speed() }).clamp(0.0, 0.05)
    } else {
        0.0
    };
    let gpu_frame = session.audio_fx.particles.take_gpu_frame(
        &recorded,
        &session.terrain,
        &session.obstacles,
        session.scene.axles,
        eye,
        target,
        up,
        fovy,
        cam_aspect,
        cockpit_view,
        replay_dt,
    );
    crate::gfx::submit_gpu_particles_frame(gpu_frame);
    session.scene.render_shadows(
        &recorded,
        target,
        view_forward,
        &session.props,
        1.0,
        &session.audio_fx.particles,
    );
    clear_background(session.scene.horizon_clear_color(&session.audio_fx.particles));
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
    let replay_exhaust = session
        .scene
        .exhaust_position
        .map(|local| replay_pose.position + replay_pose.rotation * local);
    let replay_speed_kmh = recorded.velocity.length() * 3.6;
    let replay_heat = (1.0 - (replay_speed_kmh / 95.0).clamp(0.0, 1.0)) * 0.85;
    set_lens_params(session.scene.lens_frame_params(
        LensCameraProfile::ReplayTv,
        &session.audio_fx.particles,
        replay_focus,
        replay_exhaust,
        replay_heat,
        get_frame_time().min(0.1),
        false,
    ));
    set_camera(&replay_cam);
    session.scene.draw(
        &recorded,
        &session.terrain,
        eye,
        replay_vp,
        session.camera.billboard,
        &session.props,
        1.0,
        (session.sim.elapsed / STEP).min(1.0),
        &session.audio_fx.particles,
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
            format!(
                "REPLAY [PAUSE] | Cam: {} | {:.2}x",
                replay.camera().label(),
                replay.speed()
            )
        } else {
            format!(
                "REPLAY | Cam: {} | {:.2}x",
                replay.camera().label(),
                replay.speed()
            )
        };
        draw_rectangle(
            10.0,
            screen_height() - 32.0,
            340.0,
            24.0,
            Color::new(0.0, 0.0, 0.0, 0.55),
        );
        draw_text(&status, 18.0, screen_height() - 14.0, 15.0, WHITE);
    }
    race.draw_finish(
        result,
        Telemetry {
            speed: session.sim.car.velocity.length() * 3.6,
            rpm: session.sim.car.powertrain.engine.rpm(),
            gear: session.sim.car.powertrain.gear(),
            progress: 1.0,
            splits: result.splits.len(),
            last_split: None,
            last_split_index: None,
            reset_hold: 0.0,
        },
    );
    #[cfg(not(feature = "demo"))]
    race.capture_review();
    let _ = crate::gfx::lens_ui::tick_and_draw();
    None
}
