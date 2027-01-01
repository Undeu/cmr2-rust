use std::collections::BTreeMap;

use crate::frontend::{RaceOverlay, RaceResult};
use crate::gfx::{KeyCode, Vec3, is_key_down, is_key_pressed, rand, vec3};
use glam::Vec3Swizzles;

use super::{
    PersistentCarState, Stage, camera, damage, development, effects, engine_audio, exhaust,
    frame_log, grip_overlay, live_tuning, map_sdk, obstacles, physics, props, replay, review,
    route, scene, setup, terrain,
};
use engine_audio::{CarAudio, EngineAudio};
use exhaust::Exhaust;
use frame_log::{FrameLog, SuspensionLog};
use obstacles::{BillboardBasis, CarPose, Obstacles};
use physics::{Car, Controls};
use props::Prop;
use replay::{Replay, SavedReplay};
use route::Route;
use scene::Scene;
use setup::CarSetup;
use terrain::Terrain;

pub(super) fn bound_controls(keys: [KeyCode; 10]) -> Controls {
    let active = |key| is_key_down(key) || is_key_pressed(key);
    Controls {
        accelerate: f32::from(active(keys[2])),
        brake: f32::from(active(keys[3])),
        handbrake: active(keys[4]),
        steer: f32::from(active(keys[0])) - f32::from(active(keys[1])),
        ..Controls::default()
    }
}

pub(super) fn listener_cone_and_distance(car_pose: CarPose, eye: Vec3) -> (f32, f32) {
    let local = car_pose.rotation.inverse() * (eye - car_pose.position);
    let dist = local.length();
    let angle = if dist > 1e-4 {
        (-local.z / dist).clamp(-1.0, 1.0).acos().to_degrees()
    } else {
        15.0
    };
    (angle, dist)
}

pub(super) fn apply_step_impacts(
    car: &Car,
    chassis_mass_kg: f32,
    scene: &mut Scene,
    mut damage: Option<&mut damage::DamageState>,
    particles: &mut effects::Effects,
) {
    let pose = car.pose();
    let inv_rot = pose.rotation.inverse();
    for (hit, is_ground, is_scrape) in [
        (car.impacts.scenery, false, false),
        (car.impacts.ground, true, false),
        (car.impacts.scrape, false, true),
        (car.impacts.sign, false, false),
        (car.impacts.soft, false, false),
    ] {
        if hit.energy_j <= 0.0 {
            continue;
        }
        let local_point = inv_rot * (hit.position - pose.position);
        let local_normal = inv_rot * hit.normal;
        let mut def = scene.shell_mut().apply_impact(
            local_point,
            local_normal,
            hit.energy_j,
            chassis_mass_kg,
        );
        if def.total_displacement_m <= 1e-6 {
            def = scene.shell().sample_distribution(local_point, 0.55);
        }
        scene.check_panel_latch_deformation();
        if !is_ground {
            let car_vel = car.velocity;
            scene.panels_mut().apply_impact_ex(
                local_point,
                hit.energy_j,
                pose,
                car_vel,
                chassis_mass_kg,
                is_scrape,
            );
        }
        let body_ratio = scene.shell().body_damage_ratio();
        let center = scene.shell().center();
        let half = scene.shell().half_extents();
        if let Some(dmg) = damage.as_deref_mut() {
            dmg.apply_impact(
                local_point,
                center,
                half,
                hit.energy_j,
                chassis_mass_kg,
                is_ground,
                is_scrape,
                &def,
                body_ratio,
            );
        }
        for zone in 0..4 {
            if scene.shell().window_zone_max_dent(zone) > 0.026 {
                particles.break_window(zone, car);
            }
        }
    }
}

pub(super) fn chase_camera(car: &Car, terrain: &Terrain) -> Vec3 {
    let forward = car.forward();
    let offset = vec3(-forward.x * 6.9, 2.10, -forward.y * 6.9);
    let mut eye = car.position + offset;
    if let Some(ground) = terrain.ground(eye.xz(), car.position.y) {
        eye.y = eye.y.max(ground.height + 0.80);
    }
    eye
}

pub(super) fn camera_target(car: &Car) -> Vec3 {
    let forward = car.forward();
    car.position + vec3(forward.x * 4.1, 0.35, forward.y * 4.1)
}

pub(super) struct SimState {
    pub(super) spawn: Car,
    pub(super) car: Car,
    pub(super) previous_car: Car,
    pub(super) damage: damage::DamageState,
    pub(super) initial_shell_offsets: Vec<Vec3>,
    pub(super) sim_clock_s: f32,
    pub(super) elapsed: f32,
    pub(super) auto_recovery: route::AutoRecoveryTracker,
    pub(super) recover_hold_s: f32,
    pub(super) recover_hold_armed: bool,
    pub(super) initial_car: Option<PersistentCarState>,
    pub(super) stage_label: String,
    pub(super) setup: CarSetup,
    pub(super) live_tuning: live_tuning::LiveTuningState,
    pub(super) installed_stage: Option<Stage>,
    pub(super) automated_review: bool,
}

pub(super) struct AudioFxState {
    pub(super) particles: effects::Effects,
    pub(super) exhaust: Exhaust,
    pub(super) exhaust_elapsed: f32,
    pub(super) audio: Option<EngineAudio>,
    pub(super) firework_sinks: Vec<rodio::Sink>,
    pub(super) acoustic_enabled: bool,
    pub(super) audio_cut: u32,
    pub(super) previous_view: Option<(usize, bool, bool, bool, bool)>,
}

pub(super) struct CameraState {
    pub(super) eye: Vec3,
    pub(super) weather_eye: Vec3,
    pub(super) billboard: BillboardBasis,
    pub(super) orbit: camera::Orbit,
    pub(super) head_motion: camera::CockpitHeadMotion,
    pub(super) free_camera: camera::FreeCamera,
    pub(super) last_camera_mode: camera::CameraMode,
    pub(super) trackside: bool,
    pub(super) last_camera_flags: (bool, bool, bool),
    pub(super) trackside_eye: Vec3,
    pub(super) env_mirrors_enabled: bool,
}

pub(super) struct ReplayState {
    pub(super) route: Option<Route>,
    pub(super) route_track: Option<map_sdk::RouteTrack>,
    pub(super) replay: Option<Replay>,
    pub(super) ghost: Option<SavedReplay>,
    pub(super) ghost_path: Option<std::path::PathBuf>,
    pub(super) stage_id: String,
    pub(super) car_id: String,
    pub(super) finish: Option<RaceResult>,
    pub(super) arrival_eye: Vec3,
    pub(super) arrival_cut: bool,
    pub(super) replay_started: bool,
    pub(super) finish_impacts: physics::Impacts,
    pub(super) review_loops: u32,
}

pub(super) struct DevState {
    pub(super) frame_log: Option<FrameLog>,
    pub(super) suspension_log: Option<SuspensionLog>,
    pub(super) f9_snaps: Option<frame_log::F9SnapRecorder>,
    pub(super) development_mode: bool,
    pub(super) frametime_history: development::FrametimeHistory,
    pub(super) damage_overlay: bool,
    pub(super) grip_overlay: grip_overlay::GripOverlayState,
    pub(super) harnesses: review::ReviewHarnesses,
    #[cfg(not(feature = "demo"))]
    pub(super) map_review: Option<map_sdk::MapReview>,
}

pub(super) struct DriveSession {
    pub(super) terrain: Terrain,
    pub(super) obstacles: Obstacles,
    pub(super) props: Vec<Prop>,
    pub(super) scene: Scene,
    pub(super) sim: SimState,
    pub(super) audio_fx: AudioFxState,
    pub(super) camera: CameraState,
    pub(super) replay: ReplayState,
    pub(super) dev: DevState,
}

impl DriveSession {
    pub(super) fn reset_stage(&mut self, race: &mut RaceOverlay<'_>) {
        if let Some(log) = &mut self.dev.suspension_log {
            log.reset();
        }
        if let Some(snaps) = &mut self.dev.f9_snaps {
            snaps.reset();
        }
        self.sim.sim_clock_s = 0.0;
        self.sim.car = self.sim.spawn;
        self.sim.previous_car = self.sim.spawn;
        self.sim.live_tuning.on_stage_reset(
            &mut self.sim.spawn,
            &mut self.sim.car,
            &mut self.sim.previous_car,
            &mut self.scene.axles,
        );
        self.props.iter_mut().for_each(Prop::reset);
        self.camera.eye = chase_camera(&self.sim.car, &self.terrain);
        self.sim.elapsed = 0.0;
        self.audio_fx.exhaust_elapsed = 0.0;
        self.sim.auto_recovery.reset();
        self.sim.recover_hold_s = 0.0;
        self.sim.recover_hold_armed = true;
        self.audio_fx.exhaust.reset();
        if let Some(audio) = &self.audio_fx.audio {
            audio.reset_transients();
        }
        self.scene.reset_exhaust();
        self.scene.reset_cloth();
        if let Some(state) = &self.sim.initial_car {
            if state.shell_offsets.len() == self.sim.initial_shell_offsets.len() {
                self.scene.shell_mut().restore_offsets(&state.shell_offsets);
            } else {
                self.scene
                    .shell_mut()
                    .restore_offsets(&self.sim.initial_shell_offsets);
            }
            self.scene
                .panels_mut()
                .apply_detached_flags(state.detached_panels);
            self.sim.damage = state.damage.clone();
            self.audio_fx.particles.reset();
            self.audio_fx
                .particles
                .set_broken_windows(state.broken_windows);
        } else {
            self.scene
                .shell_mut()
                .restore_offsets(&self.sim.initial_shell_offsets);
            self.scene.panels_mut().reset();
            self.sim.damage = damage::DamageState::new(self.sim.damage.difficulty);
            self.audio_fx.particles.reset();
        }
        self.sim.damage.set_damage_spec(self.scene.damage_spec());
        self.scene.sync_panel_collider();
        {
            let mut reset_fx = self.sim.damage.effects();
            reset_fx.aero_front_scale *= self.scene.shell().front_aero_scale();
            reset_fx.aero_rear_scale *= self.scene.panels().rear_aero_scale();
            self.sim.spawn.damage = reset_fx;
        }
        self.sim.spawn.surface_wetness = self.audio_fx.particles.wetness().clamp(0.0, 1.0);
        let reset_billboard = billboard_basis(
            camera_target(&self.sim.spawn),
            chase_camera(&self.sim.spawn, &self.terrain),
        );
        self.sim.spawn.settle_at_spawn(
            &self.terrain,
            self.obstacles.at(reset_billboard),
            &self.scene.collider,
            self.scene.axles,
        );
        self.sim.car = self.sim.spawn;
        self.sim.previous_car = self.sim.spawn;
        self.camera.eye = chase_camera(&self.sim.car, &self.terrain);
        self.scene.reset_mirrors();
        self.scene.reset_motion_history();
        crate::gfx::reset_gpu_particles();
        self.camera.head_motion.reset();
        self.audio_fx.firework_sinks.clear();
        self.camera.orbit = camera::Orbit::default();
        self.camera.free_camera.exit();
        if let Some(route) = &mut self.replay.route {
            route.reset();
            self.replay.replay = Some(Replay::new(self.sim.spawn));
        }
        race.reset();
    }

    pub(super) fn reset_replay_effects(&mut self) {
        reset_replay_effects(
            &mut self.props,
            &mut self.audio_fx.particles,
            &mut self.scene,
            &mut self.audio_fx.firework_sinks,
            &mut self.audio_fx.exhaust_elapsed,
            self.audio_fx.audio.as_ref(),
        );
    }

    pub(super) fn update_audio(
        &self,
        paused: bool,
        reset: bool,
        impacts: physics::Impacts,
        accelerate: f32,
        race: &RaceOverlay<'_>,
    ) {
        if let Some(audio) = &self.audio_fx.audio {
            if !reset {
                audio.impacts(impacts);
            }
            audio.volume(if paused { 0.0 } else { race.effects() });
            let (ub_int, ub_wet) = if paused {
                (0.0, 0.0)
            } else {
                self.audio_fx.particles.underbody_spray()
            };
            audio.set_underbody_spray(ub_int, ub_wet);
            audio.update(
                CarAudio::from(&self.sim.car),
                self.audio_fx.exhaust.sound(),
                paused,
                !reset
                    && race.countdown() != Some(0.0)
                    && self.sim.car.powertrain.holding_launch_rpm(accelerate),
            );
        }
    }
}

pub(super) fn reset_replay_effects(
    props: &mut [Prop],
    particles: &mut effects::Effects,
    scene: &mut Scene,
    firework_sinks: &mut Vec<rodio::Sink>,
    exhaust_elapsed: &mut f32,
    audio: Option<&EngineAudio>,
) {
    props.iter_mut().for_each(Prop::reset);
    particles.reset();
    crate::gfx::reset_gpu_particles();
    scene.reset_exhaust();
    scene.panels_mut().reset();
    scene.sync_panel_collider();
    scene.reset_cloth();
    scene.reset_motion_history();
    firework_sinks.clear();
    *exhaust_elapsed = 0.0;
    if let Some(audio) = audio {
        audio.reset_transients();
    }
}

pub(super) fn play_fireworks(
    particles: &mut effects::Effects,
    samples: &Option<BTreeMap<&str, &[u8]>>,
    race: &RaceOverlay<'_>,
    sinks: &mut Vec<rodio::Sink>,
    paused: bool,
) {
    sinks.retain(|sink| !sink.empty());
    for sink in sinks.iter() {
        if paused {
            sink.pause();
        } else {
            sink.set_volume(race.effects());
            sink.play();
        }
    }
    for sound in particles.sounds() {
        use effects::FireworkSound::{Burst, Falling, Launch};
        let (names, count) = match sound {
            Launch => ("launch", 3),
            Burst if rand::gen_range(0, 3) == 0 => ("loud_bang", 3),
            Burst => ("bang", 3),
            Falling => ("falling", 2),
        };
        let name = format!("{names}_{}.wav", rand::gen_range(1, count + 1));
        if let Some(sample) = samples
            .as_ref()
            .and_then(|entries| entries.get(name.as_str()))
            && let Some(sink) = race.play_effect(sample)
        {
            sinks.push(sink);
        }
    }
}

pub(super) fn acoustic_camera(
    car: &Car,
    scene: &Scene,
    eye: Vec3,
    target: Vec3,
    cut: u32,
    enabled: bool,
) -> engine_audio::acoustics::Pose {
    let pose = car.pose();
    let world = |local| pose.position + pose.rotation * local;
    let hubs = scene.axles.wheels.each_ref().map(|wheel| wheel.hub);
    let front_z = (hubs[0].z + hubs[1].z) * 0.5;
    let rear_z = (hubs[2].z + hubs[3].z) * 0.5;
    let engine = world(vec3(0.0, 0.45, front_z * 0.85));
    let exhaust_local = scene
        .exhaust_position
        .unwrap_or(vec3(0.0, 0.1, rear_z - 0.65));
    let exhaust = world(exhaust_local);
    let listener_local = pose.rotation.inverse() * (eye - pose.position);
    let exhaust_occlusion = scene
        .panels()
        .exhaust_occlusion(exhaust_local, listener_local, pose);
    let [fl, fr, rl, rr] = std::array::from_fn(|i| {
        world(hubs[i] + pose.wheels[i].offset - Vec3::Y * scene.axles.wheels[i].free_radius * 0.65)
    });
    engine_audio::acoustics::Pose {
        listener: eye,
        ahead: target - eye,
        up: Vec3::Y,
        sources: [engine, exhaust, fl, fr, rl, rr],
        exhaust_occlusion,
        cut,
        enabled,
    }
}

pub(super) fn billboard_basis(target: Vec3, eye: Vec3) -> BillboardBasis {
    BillboardBasis::new((target - eye).with_y(0.0).normalize_or_zero())
}
