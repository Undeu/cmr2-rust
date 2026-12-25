use super::*;

impl Effects {
    pub(super) fn precipitate(&mut self, car: &Car, terrain: &Terrain, camera: Vec3) {
        let (intensity, velocity, texture, motion, size, lifetime) = match self.weather {
            Weather::Clear | Weather::Cloudy | Weather::Mist => return,
            Weather::Rain(amount) => (
                amount,
                vec3(2.0, -23.0, 0.6),
                RAIN,
                Motion::Streak,
                0.24,
                1.0,
            ),
            Weather::Snow(amount) => (
                amount,
                vec3(0.5 + amount * 2.3, -2.2, 0.5),
                variant(FLAKE, 3),
                Motion::Flake,
                0.075,
                4.2,
            ),
        };
        let rate = if motion == Motion::Streak {
            440.0
        } else {
            265.0
        };
        self.precipitation += intensity * rate * STEP;
        let count = self.precipitation as usize;
        self.precipitation -= count as f32;
        for _ in 0..count {
            let center = camera.lerp(car.position, 0.24);
            let point = center
                + vec3(
                    rand::gen_range(-20.0, 20.0),
                    0.0,
                    rand::gen_range(-20.0, 20.0),
                );
            let floor = terrain
                .ground(point.xz(), center.y)
                .map_or(center.y - 1.0, |ground| ground.height);
            let position = point.with_y(
                floor + rand::gen_range(2.0, if motion == Motion::Streak { 15.0 } else { 9.0 }),
            );
            self.spawn(
                position,
                velocity + jitter(0.6),
                texture,
                motion,
                Color::new(
                    0.82,
                    0.90,
                    0.98,
                    if motion == Motion::Streak { 0.59 } else { 0.85 },
                ),
                size * rand::gen_range(0.65, 1.35),
                0.0,
                lifetime,
            );
        }
        if motion == Motion::Streak
            && count > 0
            && !self.rain_surfaces.is_empty()
            && rand::gen_range(0.0, 1.0) < intensity * 0.65
        {
            let point = self.rain_surfaces[rand::gen_range(0, self.rain_surfaces.len())];
            self.spawn(
                point,
                Vec3::ZERO,
                SPLAT + 1,
                Motion::BodySplash,
                Color::new(0.90, 0.96, 1.0, 0.52),
                0.035,
                0.26,
                0.16,
            );
        }
    }

    pub(super) fn fireworks(&mut self, car: &Car, terrain: &Terrain) {
        self.launch_cooldown -= STEP;
        if self.launch_cooldown <= 0.0 {
            let fwd = car.forward();
            let forward = vec3(fwd.x, 0.0, fwd.y);
            let side = Vec3::Y.cross(forward);
            let position = car.position
                + forward * rand::gen_range(82.0, 96.0)
                + side * rand::gen_range(-3.0, 3.0);
            let position = terrain
                .ground(position.xz(), position.y)
                .map_or(position, |ground| position.with_y(ground.height));
            let color = [ORANGE, SKYBLUE, PINK, GOLD, GREEN][rand::gen_range(0, 5)];
            self.rockets.push(Rocket {
                position,
                velocity: Vec3::Y * 16.0 + jitter(2.4),
                age: 0.0,
                color,
            });
            self.sounds.push(FireworkSound::Launch);
            self.launch_cooldown = rand::gen_range(0.85, 1.65);
        }
        for i in (0..self.rockets.len()).rev() {
            let rocket = &mut self.rockets[i];
            rocket.age += STEP;
            rocket.velocity.y -= 5.0 * STEP;
            rocket.position += rocket.velocity * STEP;
            let rocket = *rocket;
            if rocket.age >= 1.4 {
                self.rockets.swap_remove(i);
                self.sounds.push(FireworkSound::Burst);
                self.sounds.push(FireworkSound::Falling);
                self.spawn(
                    rocket.position,
                    Vec3::ZERO,
                    SPARK,
                    Motion::Light,
                    WHITE,
                    3.6,
                    -7.0,
                    0.20,
                );
                for _ in 0..84 {
                    let velocity = jitter(1.0).normalize_or_zero() * rand::gen_range(3.0, 12.0);
                    self.spawn(
                        rocket.position,
                        velocity,
                        SPARK,
                        Motion::Light,
                        rocket.color,
                        rand::gen_range(0.26, 0.58),
                        0.0,
                        rand::gen_range(0.75, 1.70),
                    );
                }
            } else if (rocket.age / 0.025) as usize != ((rocket.age - STEP) / 0.025) as usize {
                self.spawn(
                    rocket.position,
                    Vec3::ZERO,
                    SPARK,
                    Motion::Light,
                    GOLD,
                    0.34,
                    -0.36,
                    0.55,
                );
            }
        }
    }
}
