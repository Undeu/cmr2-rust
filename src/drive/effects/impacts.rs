use super::*;

impl Effects {
    pub(super) fn impact_effects(&mut self, car: &Car, terrain: &Terrain) {
        self.scrape_cooldown -= STEP;
        if self.scrape_cooldown <= 0.0 && car.impacts.scrape.strength > 0.15 {
            self.impact(
                car,
                terrain,
                car.impacts.scrape,
                car.impacts.scrape.strength,
                false,
            );
            self.scrape_cooldown = 0.055;
        }
        for hit in [car.impacts.scenery, car.impacts.ground, car.impacts.sign] {
            let severity = hit.equivalent_speed_mps();
            if severity > 0.65 {
                self.impact(car, terrain, hit, severity, severity > 4.5);
            }
        }
    }

    pub(super) fn impact(&mut self, car: &Car, terrain: &Terrain, hit: Impact, severity: f32, shards: bool) {
        let velocity = vec3(car.velocity.x, 0.0, car.velocity.z) * 0.25;
        for _ in 0..(3.0 + severity * 1.6).clamp(3.0, 26.0) as usize {
            self.spawn(
                hit.position,
                velocity + Vec3::Y * 2.4 + jitter(5.0),
                SPARK,
                Motion::Spark,
                Color::new(1.0, 0.78, 0.34, 0.96),
                rand::gen_range(0.009, 0.019),
                -0.014,
                rand::gen_range(0.24, 0.48),
            );
        }
        if !shards {
            return;
        }
        let ground_y = terrain
            .ground(hit.position.xz(), hit.position.y)
            .map_or(hit.position.y - 0.5, |g| g.height);
        let dust_rgb = terrain
            .ground_colors
            .at(hit.position)
            .unwrap_or(Color::new(0.68, 0.61, 0.54, 1.0));
        for _ in 0..5 {
            self.spawn_smoke(
                hit.position + jitter(0.20),
                velocity * 0.4 + Vec3::Y * rand::gen_range(0.4, 1.0) + jitter(0.9),
                SmokeKind::ImpactDust,
                Color { a: 0.18, ..dust_rgb },
                0.20,
                1.45,
                rand::gen_range(1.1, 2.0),
                0.65,
                ground_y,
            );
        }
        for _ in 0..9 {
            self.spawn(
                hit.position,
                velocity + Vec3::Y * 2.5 + jitter(4.5),
                PAINT,
                Motion::Bounce,
                WHITE,
                rand::gen_range(0.04, 0.14),
                0.0,
                1.1,
            );
        }
        let pose = car.pose();
        let local = pose.rotation.inverse() * (hit.position - pose.position);
        if severity < 5.5 || local.y < 0.45 {
            return;
        }
        let panel = window_zone(local);
        if self.broken[panel] {
            return;
        }
        self.broken[panel] = true;
        for _ in 0..22 {
            self.spawn(
                hit.position,
                velocity + Vec3::Y * 2.0 + jitter(5.5),
                GLASS,
                Motion::Bounce,
                Color::new(0.80, 0.92, 1.0, 0.95),
                rand::gen_range(0.026, 0.092),
                0.0,
                1.4,
            );
        }
    }

}
