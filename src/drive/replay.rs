use macroquad::prelude::*;

use super::{
    billboard_basis,
    obstacles::Obstacles,
    physics::{Car, STEP},
    terrain::Terrain,
};

const STEPS_PER_SAMPLE: usize = 4;
const SAMPLE_PERIOD: f32 = STEP * STEPS_PER_SAMPLE as f32;
const MAX_SHOT_DURATION: f32 = 4.5;

pub(super) struct Replay {
    cars: Vec<Car>,
    steps: usize,
    time: f64,
    shot: Option<(usize, Shot)>,
}

enum Shot {
    Trackside(Vec3),
    Chase,
    High,
}

impl Replay {
    pub fn new(car: Car) -> Self {
        Self {
            cars: vec![car],
            steps: 0,
            time: 0.0,
            shot: None,
        }
    }

    pub fn record(&mut self, car: Car, finish: bool) {
        self.steps += 1;
        if self.steps % STEPS_PER_SAMPLE == 0 || finish {
            self.cars.push(car);
        }
    }

    pub fn advance(&mut self, dt: f32) -> bool {
        let duration = f64::from(self.duration());
        self.time += f64::from(dt);
        if self.time >= duration {
            self.time = self.time.rem_euclid(duration);
            self.shot = None;
            return true;
        }
        false
    }

    fn duration(&self) -> f32 {
        self.steps as f32 * STEP
    }

    pub fn rewind(&mut self) {
        self.time = 0.0;
        self.shot = None;
    }

    pub fn current_car(&self) -> Car {
        self.sample(self.time as f32)
    }

    fn sample(&self, time: f32) -> Car {
        let duration = self.duration();
        if time >= duration {
            return self.cars[self.cars.len() - 1];
        }
        let interval = time / SAMPLE_PERIOD;
        let index = (interval as usize).min(self.cars.len() - 2);
        let start = self.cars[index];
        let end = self.cars[index + 1];
        let start_time = index as f32 * SAMPLE_PERIOD;
        let span = (duration - start_time).min(SAMPLE_PERIOD);
        start.interpolate_for_render(end, ((time - start_time) / span).clamp(0.0, 1.0))
    }

    pub fn frame(
        &mut self,
        terrain: &Terrain,
        obstacles: &Obstacles,
    ) -> (Car, Vec3, Vec3, f32, bool) {
        let car = self.current_car();
        let shot_duration = (self.duration() * 0.5).clamp(1.5, MAX_SHOT_DURATION);
        let index = (self.time / f64::from(shot_duration)) as usize;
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
        let (eye, target, fov): (_, _, f32) = match self.shot.as_ref().unwrap().1 {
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
