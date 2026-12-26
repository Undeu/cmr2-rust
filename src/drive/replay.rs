use std::io::{Read, Write};
use std::path::{Path, PathBuf};

use flate2::{Compression, read::GzDecoder, write::GzEncoder};
use glam::*;
use serde::{Deserialize, Serialize};

use super::{
    billboard_basis,
    engine::RPM_PER_RADIAN,
    engine_audio::CarAudio,
    exhaust::ExhaustSound,
    obstacles::{CarPose, Obstacles},
    physics::{Car, CockpitInputs, Impacts, STEP},
    props::PropStrike,
    suspension::WheelPose,
    terrain::Terrain,
};

const STEPS_PER_SAMPLE: usize = 4;
const SAMPLE_PERIOD: f32 = STEP * STEPS_PER_SAMPLE as f32;
const MAX_SHOT_DURATION: f32 = 4.5;
const SAVED_REPLAY_VERSION: u32 = 1;

pub(super) const REPLAY_SPEEDS: [f32; 4] = [0.25, 0.5, 1.0, 2.0];

#[derive(Clone, Copy, Debug, Eq, PartialEq, Default)]
pub(super) enum ReplayCamera {
    #[default]
    Tv,
    ChaseFar,
    ChaseNear,
    Cockpit,
    Hood,
    Bumper,
}

impl ReplayCamera {
    pub(super) fn next(self) -> Self {
        match self {
            Self::Tv => Self::ChaseFar,
            Self::ChaseFar => Self::ChaseNear,
            Self::ChaseNear => Self::Cockpit,
            Self::Cockpit => Self::Hood,
            Self::Hood => Self::Bumper,
            Self::Bumper => Self::Tv,
        }
    }

    pub(super) fn label(self) -> &'static str {
        match self {
            Self::Tv => "TV",
            Self::ChaseFar => "EXT. LOIN",
            Self::ChaseNear => "EXT. PROCHE",
            Self::Cockpit => "COCKPIT",
            Self::Hood => "CAPOT",
            Self::Bumper => "PARE-CHOCS",
        }
    }
}

/// Compact per-sample car state for replay playback, serialization, and ghost rendering.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub(crate) struct ReplayCarSample {
    pub position: [f32; 3],
    pub heading: f32,
    pub pitch: f32,
    pub roll: f32,
    pub velocity: [f32; 3],
    pub steering: f32,
    pub steering_command: f32,
    pub steering_bias: f32,
    pub wheel_offsets: [[f32; 3]; 4],
    pub wheel_rotations: [[f32; 4]; 4],
    pub wheel_travel: [f32; 4],
    pub wheel_spin: [f32; 4],
    pub wheel_spin_rate: [f32; 4],
    pub cockpit: [f32; 5],
    pub surface: u16,
    pub rpm: f32,
    pub gear: i8,
    #[serde(default)]
    pub service_brake: f32,
}

impl ReplayCarSample {
    pub(crate) fn from_car(car: &Car) -> Self {
        let pose = car.pose();
        Self {
            position: car.position.to_array(),
            heading: car.heading,
            pitch: car.pitch,
            roll: car.roll,
            velocity: car.velocity.to_array(),
            steering: car.steering,
            steering_command: car.steering_command,
            steering_bias: car.steering_bias,
            wheel_offsets: std::array::from_fn(|i| pose.wheels[i].offset.to_array()),
            wheel_rotations: std::array::from_fn(|i| pose.wheels[i].rotation.to_array()),
            wheel_travel: std::array::from_fn(|i| car.wheels[i].travel),
            wheel_spin: std::array::from_fn(|i| car.wheels[i].spin),
            wheel_spin_rate: std::array::from_fn(|i| car.wheels[i].spin_rate),
            cockpit: [
                car.cockpit.throttle,
                car.cockpit.brake,
                car.cockpit.clutch,
                car.cockpit.handbrake,
                car.cockpit.shifter,
            ],
            surface: car.surface,
            rpm: car.powertrain.engine.rpm(),
            gear: car.powertrain.gear() as i8,
            service_brake: car.powertrain.service_brake_pedal(),
        }
    }

    pub(crate) fn pose(&self) -> CarPose {
        let rotation = Quat::from_rotation_y(self.heading)
            * Quat::from_rotation_x(self.pitch)
            * Quat::from_rotation_z(self.roll);
        CarPose {
            position: Vec3::from_array(self.position),
            rotation,
            wheels: std::array::from_fn(|i| WheelPose {
                offset: Vec3::from_array(self.wheel_offsets[i]),
                rotation: Quat::from_array(self.wheel_rotations[i]).normalize(),
            }),
        }
    }

    pub(crate) fn interpolate(self, next: Self, t: f32) -> Self {
        let t = t.clamp(0.0, 1.0);
        let pose = self.pose().interpolate(next.pose(), t);
        let (heading, pitch, roll) = pose.rotation.to_euler(EulerRot::YXZ);
        let vel = Vec3::from_array(self.velocity).lerp(Vec3::from_array(next.velocity), t);
        Self {
            position: pose.position.to_array(),
            heading,
            pitch,
            roll,
            velocity: vel.to_array(),
            steering: self.steering.lerp(next.steering, t),
            steering_command: self.steering_command.lerp(next.steering_command, t),
            steering_bias: self.steering_bias.lerp(next.steering_bias, t),
            wheel_offsets: std::array::from_fn(|i| pose.wheels[i].offset.to_array()),
            wheel_rotations: std::array::from_fn(|i| pose.wheels[i].rotation.to_array()),
            wheel_travel: std::array::from_fn(|i| self.wheel_travel[i].lerp(next.wheel_travel[i], t)),
            wheel_spin: std::array::from_fn(|i| {
                let tau = std::f32::consts::TAU;
                let delta = (next.wheel_spin[i] - self.wheel_spin[i]).rem_euclid(tau);
                let shortest = if delta > std::f32::consts::PI {
                    delta - tau
                } else {
                    delta
                };
                (self.wheel_spin[i] + shortest * t).rem_euclid(tau)
            }),
            wheel_spin_rate: std::array::from_fn(|i| {
                self.wheel_spin_rate[i].lerp(next.wheel_spin_rate[i], t)
            }),
            cockpit: std::array::from_fn(|i| self.cockpit[i].lerp(next.cockpit[i], t)),
            surface: next.surface,
            rpm: self.rpm.lerp(next.rpm, t),
            gear: next.gear,
            service_brake: next.service_brake,
        }
    }

    pub(crate) fn apply_to_car(&self, base: &Car) -> Car {
        let pose = self.pose();
        let mut car = *base;
        car.position = pose.position;
        car.set_rotation(pose.rotation);
        car.velocity = Vec3::from_array(self.velocity);
        car.steering = self.steering;
        car.steering_command = self.steering_command;
        car.steering_bias = self.steering_bias;
        car.wheel_poses = pose.wheels;
        for i in 0..4 {
            car.wheels[i].travel = self.wheel_travel[i];
            car.wheels[i].spin = self.wheel_spin[i];
            car.wheels[i].spin_rate = self.wheel_spin_rate[i];
        }
        car.cockpit = CockpitInputs {
            throttle: self.cockpit[0],
            brake: self.cockpit[1],
            clutch: self.cockpit[2],
            handbrake: self.cockpit[3],
            shifter: self.cockpit[4],
        };
        car.surface = self.surface;
        car.powertrain.engine.spin = self.rpm / RPM_PER_RADIAN;
        car.powertrain.selected_gear = self.gear;
        car.powertrain.set_service_brake_pedal(self.service_brake);
        car
    }
}

/// Serializable replay file (gzip-compressed JSON) used for saved replays and Time Trial ghosts.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub(crate) struct SavedReplay {
    pub version: u32,
    pub stage: String,
    pub car_id: String,
    pub total_time_s: f32,
    pub sample_period_s: f32,
    pub samples: Vec<ReplayCarSample>,
}

impl SavedReplay {
    pub(crate) fn save(&self, path: &Path) -> crate::Result<()> {
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent)?;
        }
        let json = serde_json::to_vec(self)?;
        let file = std::fs::File::create(path)?;
        let mut encoder = GzEncoder::new(file, Compression::fast());
        encoder.write_all(&json)?;
        encoder.finish()?;
        Ok(())
    }

    pub(crate) fn load(path: &Path) -> crate::Result<Self> {
        let file = std::fs::File::open(path)?;
        let mut decoder = GzDecoder::new(file);
        let mut bytes = Vec::new();
        decoder.read_to_end(&mut bytes)?;
        let saved: Self = serde_json::from_slice(&bytes)?;
        if saved.samples.is_empty() || saved.sample_period_s <= 0.0 {
            return Err("replay vide ou invalide".into());
        }
        Ok(saved)
    }

    pub(crate) fn sample_at(&self, time_s: f32) -> Option<ReplayCarSample> {
        if self.samples.is_empty() || time_s < 0.0 {
            return None;
        }
        if time_s >= self.total_time_s || self.samples.len() == 1 {
            return self.samples.last().copied();
        }
        let interval = time_s / self.sample_period_s;
        let index = (interval as usize).min(self.samples.len() - 2);
        let start_time = index as f32 * self.sample_period_s;
        let span = (self.total_time_s - start_time).min(self.sample_period_s).max(1e-4);
        let frac = ((time_s - start_time) / span).clamp(0.0, 1.0);
        Some(self.samples[index].interpolate(self.samples[index + 1], frac))
    }
}

pub(crate) fn ghost_replay_path(stage_id: &str, car_id: &str) -> PathBuf {
    crate::storage::time_trial_ghost_path(stage_id, car_id)
}

pub(super) struct Replay {
    base_car: Car,
    samples: Vec<ReplayCarSample>,
    steps: Vec<RecordedStep>,
    prop_strikes: Vec<PropStrike>,
    playhead: usize,
    shot: Option<(usize, Shot)>,
    camera: ReplayCamera,
    paused: bool,
    speed_index: usize,
}

struct RecordedStep {
    audio: CarAudio,
    exhaust: ExhaustSound,
    flashes: u8,
    impacts: Impacts,
    strike_end: usize,
}

pub(super) struct ReplayTick<'a> {
    pub car: Car,
    pub previous_car: CarPose,
    pub flashes: u8,
    pub strikes: &'a [PropStrike],
    pub looped: bool,
}

enum Shot {
    Trackside(Vec3),
    Chase,
    High,
}

impl Replay {
    pub fn new(car: Car) -> Self {
        Self {
            base_car: car,
            samples: vec![ReplayCarSample::from_car(&car)],
            steps: Vec::new(),
            prop_strikes: Vec::new(),
            playhead: 0,
            shot: None,
            camera: ReplayCamera::Tv,
            paused: false,
            speed_index: 2,
        }
    }

    pub fn cycle_camera(&mut self) {
        self.camera = self.camera.next();
    }

    pub fn camera(&self) -> ReplayCamera {
        self.camera
    }

    pub fn toggle_pause(&mut self) {
        self.paused = !self.paused;
    }

    pub fn is_paused(&self) -> bool {
        self.paused
    }

    pub fn slower(&mut self) {
        self.speed_index = self.speed_index.saturating_sub(1);
    }

    pub fn faster(&mut self) {
        self.speed_index = (self.speed_index + 1).min(REPLAY_SPEEDS.len() - 1);
    }

    pub fn speed(&self) -> f32 {
        REPLAY_SPEEDS[self.speed_index]
    }

    pub fn to_saved_replay(&self, stage: &str, car_id: &str, total_time_s: f32) -> SavedReplay {
        SavedReplay {
            version: SAVED_REPLAY_VERSION,
            stage: stage.to_owned(),
            car_id: car_id.to_owned(),
            total_time_s,
            sample_period_s: SAMPLE_PERIOD,
            samples: self.samples.clone(),
        }
    }

    pub fn prop_strikes(&mut self) -> &mut Vec<PropStrike> {
        &mut self.prop_strikes
    }

    pub fn record(&mut self, car: Car, exhaust: ExhaustSound, flashes: u8, finish: bool) {
        self.steps.push(RecordedStep {
            audio: CarAudio::from(&car),
            exhaust,
            flashes,
            impacts: car.impacts,
            strike_end: self.prop_strikes.len(),
        });
        if self.steps.len() % STEPS_PER_SAMPLE == 0 || finish {
            self.samples.push(ReplayCarSample::from_car(&car));
        }
    }

    pub fn advance(&mut self) -> ReplayTick<'_> {
        let looped = self.at_end();
        if looped {
            self.rewind();
        }
        let previous_car = self.current_car().pose();
        let strike_start = self.current_step().map_or(0, |step| step.strike_end);
        self.playhead += 1;
        let step = &self.steps[self.playhead - 1];
        let mut car = self.current_car();
        car.impacts = step.impacts;
        ReplayTick {
            car,
            previous_car,
            flashes: step.flashes,
            strikes: &self.prop_strikes[strike_start..step.strike_end],
            looped,
        }
    }

    pub fn at_end(&self) -> bool {
        self.playhead == self.steps.len()
    }

    fn duration(&self) -> f32 {
        self.steps.len() as f32 * STEP
    }

    pub fn rewind(&mut self) {
        self.playhead = 0;
        self.shot = None;
    }

    fn current_step(&self) -> Option<&RecordedStep> {
        self.playhead.checked_sub(1).map(|index| &self.steps[index])
    }

    pub fn audio(&self) -> (CarAudio, ExhaustSound) {
        self.current_step().map_or_else(
            || (CarAudio::from(&self.base_car), ExhaustSound::default()),
            |step| (step.audio, step.exhaust),
        )
    }

    pub fn current_car(&self) -> Car {
        self.sample(self.playhead as f32 * STEP)
    }

    fn sample(&self, time: f32) -> Car {
        let duration = self.duration();
        if time <= 0.0 || self.samples.len() == 1 {
            return self.samples[0].apply_to_car(&self.base_car);
        }
        if time >= duration {
            return self.samples[self.samples.len() - 1].apply_to_car(&self.base_car);
        }
        let interval = time / SAMPLE_PERIOD;
        let index = (interval as usize).min(self.samples.len() - 2);
        let start = self.samples[index];
        let end = self.samples[index + 1];
        let start_time = index as f32 * SAMPLE_PERIOD;
        let span = (duration - start_time).min(SAMPLE_PERIOD);
        start
            .interpolate(end, ((time - start_time) / span).clamp(0.0, 1.0))
            .apply_to_car(&self.base_car)
    }

    pub fn frame(
        &mut self,
        terrain: &Terrain,
        obstacles: &Obstacles,
    ) -> (Car, Vec3, Vec3, f32, bool) {
        let car = self.current_car();
        let shot_duration = (self.duration() * 0.5).clamp(1.5, MAX_SHOT_DURATION);
        let index = (self.playhead as f32 * STEP / shot_duration) as usize;
        let shot_start = index as f32 * shot_duration;
        let cut = self
            .shot
            .as_ref()
            .is_none_or(|(current, _)| *current != index);
        if cut {
            let duration = (self.duration() - shot_start).min(shot_duration);
            self.shot = Some((
                index,
                self.place_camera(terrain, obstacles, index, shot_start, duration),
            ));
        }
        let forward = car.forward();
        let forward = vec3(forward.x, 0.0, forward.y);
        let target = car.position + Vec3::Y * 0.65 + forward * 0.5;
        let (eye, target, fov): (_, _, f32) = match self
            .shot
            .as_ref()
            .expect("replay shot must be selected before evaluating camera")
            .1
        {
            Shot::Trackside(eye) => {
                let fov = (22.0 + eye.distance(target) * 0.55).clamp(28.0, 55.0);
                (eye, target, fov)
            }
            Shot::Chase => (
                car.position - forward * 6.6 + forward.cross(Vec3::Y) * 2.8 + Vec3::Y * 2.6,
                target,
                52.0,
            ),
            Shot::High => (
                car.position + forward * 4.5 - forward.cross(Vec3::Y) * 6.0 + Vec3::Y * 8.0,
                target,
                50.0,
            ),
        };
        let mut eye = eye;
        if let Some(ground) = terrain.ground(eye.xz(), car.position.y) {
            eye.y = eye.y.max(ground.height + 0.75);
        }
        (car, eye, target, fov.to_radians(), cut)
    }

    fn place_camera(
        &self,
        terrain: &Terrain,
        obstacles: &Obstacles,
        index: usize,
        start: f32,
        duration: f32,
    ) -> Shot {
        if index % 4 == 3 {
            return Shot::High;
        }
        if index % 4 == 1 {
            return Shot::Chase;
        }
        let first = self.sample(start);
        let last = self.sample(start + duration);
        let middle = self.sample(start + duration * 0.55);
        let forward = (last.position - first.position)
            .xz()
            .try_normalize()
            .unwrap_or(middle.forward());
        let right = vec3(forward.y, 0.0, -forward.x);
        let preferred_side = if index % 4 == 0 { 1.0 } else { -1.0 };
        for side in [preferred_side, -preferred_side] {
            let mut eye = middle.position + right * (8.5 * side);
            eye.y = terrain
                .ground(eye.xz(), middle.position.y)
                .map_or(middle.position.y + 1.9, |ground| ground.height + 2.55);
            let visible = [0.0, 0.25, 0.5, 0.75, 1.0].into_iter().all(|offset| {
                let target = self.sample(start + duration * offset).position + Vec3::Y * 0.7;
                eye.distance(target) < 90.0
                    && terrain.cast_particle(eye, target).is_none()
                    && obstacles
                        .at(billboard_basis(target, eye))
                        .particle_motion(&[])
                        .cast(eye, target)
                        .is_none()
            });
            if visible {
                return Shot::Trackside(eye);
            }
        }
        Shot::Chase
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drive::{
        effects::{Effects, Weather},
        obstacles::BillboardBasis,
        props::{Prop, replay_props},
        suspension::Axles,
        terrain::ASPHALT,
    };

    #[test]
    fn replays_short_events_between_pose_samples_and_at_the_finish() {
        let terrain = Terrain::from_geometry(
            vec![
                vec3(-20.0, 0.0, -20.0),
                vec3(0.0, 0.0, 20.0),
                vec3(20.0, 0.0, -20.0),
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
        let spawn = Car::at_start(
            Vec3::ZERO,
            0.0,
            terrain.ground(Vec2::ZERO, 0.0).unwrap(),
            axles,
        );
        let mut replay = Replay::new(spawn);
        let position = spawn.position + vec3(0.75, 1.2, 0.3);
        let billboard = BillboardBasis::new(Vec3::Z);
        let pop = ExhaustSound {
            detonation: 1 << 11 | 255,
            chatter: 3,
        };
        for index in 1..=5 {
            let mut car = spawn;
            if index == 2 {
                car.impacts.scenery.record(18.0, 0.75, position);
                replay.prop_strikes().push(PropStrike::FoldingOrFlying {
                    id: 0,
                    point: position,
                    direction: Vec3::Z,
                    speed: 15.0,
                    billboard,
                });
            }
            let sound = if index == 2 || index == 5 {
                pop
            } else {
                ExhaustSound::default()
            };
            replay.record(car, sound, if index == 2 { 2 } else { 0 }, index == 5);
        }

        let mut props = [Prop::folding_sign(Vec3::ZERO, 1.4)];
        let mut effects = Effects::new(Weather::Clear, None, false, None);
        for cycle in 0..3 {
            if cycle == 2 {
                replay.rewind();
                assert_eq!(replay.audio().1, ExhaustSound::default());
            }
            props.iter_mut().for_each(Prop::reset);
            effects.reset();
            for index in 1..=5 {
                let tick = replay.advance();
                assert_eq!(tick.looped, cycle == 1 && index == 1);
                assert_eq!(tick.flashes, if index == 2 { 2 } else { 0 });
                assert_eq!(
                    tick.car.impacts.scenery.strength,
                    if index == 2 { 18.0 } else { 0.0 }
                );
                replay_props(&mut props, tick.strikes, &terrain);
                effects.tick(&tick.car, &terrain, Vec3::ZERO, true, None);
                assert_eq!(props[0].transform(billboard, 1.0).is_some(), index >= 2);
                assert_eq!(effects.broken_windows(), [index >= 2, false, false, false]);
                assert_eq!(
                    replay.audio().1,
                    if index == 2 || index == 5 {
                        pop
                    } else {
                        ExhaustSound::default()
                    }
                );
            }
        }
    }

    #[test]
    fn replay_car_sample_is_compact_and_roundtrips_via_gzip() {
        assert!(
            std::mem::size_of::<ReplayCarSample>() * 3 < std::mem::size_of::<Car>(),
            "ReplayCarSample ({}) should be < 1/3 of Car ({})",
            std::mem::size_of::<ReplayCarSample>(),
            std::mem::size_of::<Car>()
        );
        let terrain = Terrain::from_geometry(
            vec![
                vec3(-20.0, 0.0, -20.0),
                vec3(0.0, 0.0, 20.0),
                vec3(20.0, 0.0, -20.0),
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
        let spawn = Car::at_start(
            Vec3::ZERO,
            0.0,
            terrain.ground(Vec2::ZERO, 0.0).unwrap(),
            axles,
        );
        let mut replay = Replay::new(spawn);
        // Playback controls: camera cycle, pause, speed bounds.
        assert_eq!(replay.camera(), ReplayCamera::Tv);
        replay.cycle_camera();
        assert_eq!(replay.camera(), ReplayCamera::ChaseFar);
        assert!(!replay.is_paused());
        replay.toggle_pause();
        assert!(replay.is_paused());
        replay.toggle_pause();
        assert_eq!(replay.speed(), 1.0);
        replay.slower();
        assert_eq!(replay.speed(), 0.5);
        replay.slower();
        assert_eq!(replay.speed(), 0.25);
        replay.slower();
        assert_eq!(replay.speed(), 0.25);
        replay.faster();
        replay.faster();
        replay.faster();
        replay.faster();
        assert_eq!(replay.speed(), 2.0);

        for i in 1..=8 {
            let mut car = spawn;
            car.position.z = i as f32 * 2.0;
            replay.record(car, ExhaustSound::default(), 0, i == 8);
        }
        let saved = replay.to_saved_replay("finland-1", "206", 8.0 * STEP);
        let path = std::env::temp_dir().join(format!(
            "cmr2_replay_test_{}.cmr2rep.gz",
            std::process::id()
        ));
        saved.save(&path).unwrap();
        let loaded = SavedReplay::load(&path).unwrap();
        let _ = std::fs::remove_file(&path);
        assert_eq!(loaded.stage, "finland-1");
        assert_eq!(loaded.car_id, "206");
        assert_eq!(loaded.samples.len(), saved.samples.len());
        let mid = loaded.sample_at(4.0 * STEP).unwrap();
        assert!((mid.position[2] - 8.0).abs() < 0.1, "mid.z={}", mid.position[2]);
    }

    #[test]
    fn replay_sample_restores_rpm_gear_and_wraps_wheel_spin_shortest_arc() {
        let terrain = Terrain::from_geometry(
            vec![
                vec3(-20.0, 0.0, -20.0),
                vec3(0.0, 0.0, 20.0),
                vec3(20.0, 0.0, -20.0),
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
        let base = Car::at_start(
            Vec3::ZERO,
            0.0,
            terrain.ground(Vec2::ZERO, 0.0).unwrap(),
            axles,
        );
        let mut a = ReplayCarSample::from_car(&base);
        let mut b = a;
        a.wheel_spin = [std::f32::consts::TAU - 0.2; 4];
        b.wheel_spin = [0.2; 4];
        a.rpm = 4200.0;
        a.gear = -1;
        b.rpm = 4200.0;
        b.gear = -1;

        let mid = a.interpolate(b, 0.5);
        for spin in mid.wheel_spin {
            assert!(
                spin < 0.05 || spin > std::f32::consts::TAU - 0.05,
                "wheel_spin should wrap across 2π without jumping backwards, got {spin}"
            );
        }
        let restored = mid.apply_to_car(&base);
        assert!((restored.powertrain.engine.rpm() - 4200.0).abs() < 1.0);
        assert_eq!(restored.powertrain.selected_gear, -1);
    }

    #[test]
    fn replay_reconstructs_wheel_contacts_and_emits_particles() {
        let terrain = Terrain::from_geometry(
            vec![
                vec3(-35.0, 0.0, -50.0),
                vec3(0.0, 0.0, -50.0),
                vec3(35.0, 0.0, -50.0),
                vec3(-35.0, 0.0, 200.0),
                vec3(0.0, 0.0, 200.0),
                vec3(35.0, 0.0, 200.0),
            ],
            [(13, vec![[1, 4, 2], [2, 4, 5], [0, 3, 1], [1, 3, 4]])],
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
        let spawn = Car::at_start(
            Vec3::ZERO,
            0.0,
            terrain.ground(Vec2::ZERO, 0.0).unwrap(),
            axles,
        );
        let mut car = spawn;
        car.set_rolling_velocity(vec2(0.0, 22.0), axles);
        let obstacles = Obstacles::default();
        let collider = crate::drive::obstacles::CarCollider::single(Vec::new());
        let mut replay = Replay::new(spawn);
        let controls = crate::drive::physics::Controls {
            accelerate: 1.0,
            ..Default::default()
        };
        for i in 1..=40 {
            assert!(car.step(
                controls,
                &terrain,
                obstacles.at(BillboardBasis::new(Vec3::Z)),
                &collider,
                axles,
            ));
            replay.record(car, ExhaustSound::default(), 0, i == 40);
        }

        let mut effects = Effects::new(Weather::Clear, None, false, Some(crate::drive::Stage::FINLAND));
        replay.rewind();
        let mut saw_all_four_grounded = false;
        for _ in 0..40 {
            let mut tick = replay.advance();
            tick.car
                .populate_replay_contacts(tick.previous_car, &terrain, axles);
            if tick
                .car
                .suspension_contacts
                .iter()
                .all(|c| c.ground.is_some() && c.tire_load > 100.0)
            {
                saw_all_four_grounded = true;
            }
            effects.tick(
                &tick.car,
                &terrain,
                tick.car.position - Vec3::Z * 6.0,
                true,
                None,
            );
        }
        assert!(
            saw_all_four_grounded,
            "expected replay contacts to ground all four wheels"
        );
        let (smoke_total, _) = effects.particle_counts();
        assert!(
            effects.gpu_pending_count() > 0,
            "replay must emit GPU wheel particles"
        );
        assert!(smoke_total > 0, "replay must emit volumetric wheel smoke");
    }
}
