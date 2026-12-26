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
        let spark_count = (10.0 + severity * 4.5).clamp(10.0, 56.0) as u32;
        self.gpu_ring.push_sparks(
            &mut self.pending_gpu_emitters,
            hit.position,
            velocity + Vec3::Y * 2.4,
            5.2,
            if hit.normal.length_squared() > 0.01 {
                hit.normal
            } else {
                Vec3::Y
            },
            spark_count,
        );
        self.spark_lights.push((hit.position, (spark_count as f32) * 0.5, 0.36));
        if self.spark_lights.len() > 32 {
            self.spark_lights.remove(0);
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
        self.gpu_ring.push_paint_chips(
            &mut self.pending_gpu_emitters,
            hit.position,
            velocity + Vec3::Y * 2.5,
            18,
        );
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
        self.gpu_ring.push_glass_shards(
            &mut self.pending_gpu_emitters,
            hit.position,
            velocity + Vec3::Y * 2.0,
            40,
        );
    }

}
