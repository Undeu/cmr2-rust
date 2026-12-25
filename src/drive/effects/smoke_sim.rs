use super::*;

impl Effects {
    pub(super) fn tick_smoke(&mut self, terrain: &Terrain) {
        let time = self.sim_time;
        for puff in &mut self.smoke {
            puff.age += STEP;
            puff.previous = puff.position;
            let profile = puff.kind.profile();
            let t = puff.normalized_age();

            // 1. Aerodynamic car wake coupling (v² slipstream suction + twin trailing vortices).
            if profile.wake_coupling > 0.0 {
                let (wake_accel, boost, lat_sign) =
                    self.wake_trail.sample_force(puff.position, puff.ground_y);
                if boost > 0.0 {
                    puff.velocity += wake_accel * (profile.wake_coupling * STEP);
                    puff.turbulence = puff.turbulence.max(boost * profile.wake_coupling);
                    // Bias spin direction by side of the wake so twin vortices visibly curl.
                    if lat_sign != 0.0 {
                        let target_spin = lat_sign * (1.2 + boost * 1.4);
                        puff.spin += (target_spin - puff.spin) * (2.5 * STEP);
                    }
                }
            }

            // 2. Quasi-horizontal curl turbulence decaying with wake energy.
            let curl = curl_turbulence(puff.position, time, puff.seed);
            let turb_accel = 0.15 + puff.turbulence * 1.15;
            puff.velocity += curl * (turb_accel * STEP);
            puff.turbulence *= (1.0 - 0.55 * STEP).max(0.0);

            // 3. Horizontal aerodynamic drag toward gentle ambient wind + vertical buoyancy/settling.
            let target_vx = AMBIENT_WIND_XZ.x;
            let target_vz = AMBIENT_WIND_XZ.y;
            let mut target_vy = if profile.thermal_decay {
                profile.terminal_vy * (1.0 - t * 0.78)
            } else {
                profile.terminal_vy
            };
            // Keep road-surface dust/snow/mist hugging the road instead of ballooning into trees.
            if matches!(
                puff.kind,
                SmokeKind::GravelDust
                    | SmokeKind::SnowPlume
                    | SmokeKind::MudMist
                    | SmokeKind::WaterMist
                    | SmokeKind::ImpactDust
            ) {
                let excess_h = (puff.position.y - puff.ground_y - 1.45).max(0.0);
                target_vy -= 0.55 * excess_h;
            }
            let h_damp = (profile.drag * STEP).min(0.6);
            let v_damp = (profile.v_drag * STEP).min(0.6);
            puff.velocity.x += (target_vx - puff.velocity.x) * h_damp;
            puff.velocity.z += (target_vz - puff.velocity.z) * h_damp;
            puff.velocity.y += (target_vy - puff.velocity.y) * v_damp;

            puff.position += puff.velocity * STEP;
            puff.angle += puff.spin * STEP * (0.35 + 0.65 * puff.turbulence.min(1.5));

            // 4. Ground interaction & ground-effect roll-out.
            if let Some(ground) = terrain.ground(puff.position.xz(), puff.previous.y + 0.5) {
                puff.ground_y = ground.height;
                let rad = puff.radius();
                let clearance = rad * 0.36;
                let min_y = ground.height + clearance.min(0.32);
                if puff.position.y < min_y {
                    let push = (min_y - puff.position.y).min(0.45);
                    puff.position.y = min_y;
                    if puff.velocity.y < 0.0 {
                        // Deflect downward momentum into outward horizontal roll-out along terrain.
                        let down = -puff.velocity.y;
                        let spread_dir = vec2(curl.x, curl.z).normalize_or_zero();
                        let rollout = down * profile.ground_rollout;
                        puff.velocity.x += spread_dir.x * rollout;
                        puff.velocity.z += spread_dir.y * rollout;
                        puff.velocity.y = (puff.velocity.y * -0.15 + push * 0.4).max(0.0);
                    }
                }
            }
        }
        self.smoke.retain(|puff| puff.age < puff.life);
    }

    pub(super) fn vehicle_smokes(&mut self, car: &Car, terrain: &Terrain) {
        let pose = car.pose();
        let car_vel = car.velocity;
        let car_speed = car.horizontal_speed();
        let base_ground_y = terrain
            .ground(pose.position.xz(), pose.position.y)
            .map_or(pose.position.y - 0.5, |g| g.height);

        // 1. Radiator steam: continuous ribbon of hot buoyant white vapor rising from hood/grille seam.
        let rad = car.damage.radiator_steam_intensity;
        if rad > 0.0 {
            let min_rate = 24.0 + 18.0 * rad;
            let dist_rate = car_speed / 0.15;
            self.radiator_steam_accum += min_rate.max(dist_rate) * STEP;
            let count = (self.radiator_steam_accum as usize).min(3);
            self.radiator_steam_accum = (self.radiator_steam_accum - count as f32).min(1.0);
            for k in 0..count {
                let sub_frac = if count > 1 {
                    k as f32 / count as f32
                } else {
                    0.0
                };
                let grille = pose.position - car_vel * (STEP * sub_frac)
                    + pose.rotation
                        * vec3(
                            rand::gen_range(-0.28, 0.28),
                            0.26,
                            rand::gen_range(1.30, 1.60),
                        );
                let airflow_carry = (0.50 - (car_speed / 50.0).min(0.28)).max(0.18);
                let vel = car_vel * airflow_carry
                    + Vec3::Y * (1.55 + rad * 0.90)
                    + vec3(
                        rand::gen_range(-0.22, 0.22),
                        rand::gen_range(-0.10, 0.18),
                        rand::gen_range(-0.22, 0.22),
                    );
                let alpha = (0.14 + 0.15 * rad).min(0.28);
                let life = (0.52 + 0.38 * rad) / (1.0 + car_speed * 0.016);
                self.spawn_smoke(
                    grille,
                    vel,
                    SmokeKind::RadiatorSteam,
                    Color::new(0.95, 0.97, 0.99, alpha),
                    0.09 + 0.04 * rad,
                    0.58 + 0.30 * rad,
                    life,
                    0.35 + car_speed * 0.025,
                    base_ground_y,
                );
            }
        } else {
            self.radiator_steam_accum = 0.0;
        }

        // 2. Turbo oil smoke: continuous heavy bluish-grey plume from real 3D tailpipe,
        //    hanging low and captured strongly by the rear tailgate wake.
        let turbo_smoke = car.damage.exhaust_smoke_intensity;
        if turbo_smoke > 0.0 {
            let load_factor = 0.55 + 0.45 * car.powertrain.engine.combustion.clamp(0.0, 1.0);
            let min_rate = (20.0 + 16.0 * turbo_smoke) * load_factor;
            let dist_rate = car_speed / 0.18;
            self.turbo_smoke_accum += min_rate.max(dist_rate) * STEP;
            let count = (self.turbo_smoke_accum as usize).min(3);
            self.turbo_smoke_accum = (self.turbo_smoke_accum - count as f32).min(1.0);
            let world_dir = pose.rotation * self.exhaust_direction;
            for k in 0..count {
                let sub_frac = if count > 1 {
                    k as f32 / count as f32
                } else {
                    0.0
                };
                let tip = pose.position - car_vel * (STEP * sub_frac)
                    + pose.rotation * self.exhaust_local;
                let jet = world_dir * (1.8 + 2.4 * load_factor);
                let shade = 0.54 - 0.20 * turbo_smoke;
                let alpha = ((0.18 + 0.16 * turbo_smoke) * load_factor).min(0.34);
                self.spawn_smoke(
                    tip,
                    car_vel * 0.48
                        + jet
                        + vec3(
                            rand::gen_range(-0.18, 0.18),
                            rand::gen_range(-0.08, 0.08),
                            rand::gen_range(-0.18, 0.18),
                        ),
                    SmokeKind::TurboOilSmoke,
                    Color::new(shade * 0.86, shade * 0.95, (shade * 1.16).min(1.0), alpha),
                    0.12 + 0.06 * turbo_smoke,
                    1.05 + 0.52 * turbo_smoke,
                    2.4 + 1.5 * turbo_smoke,
                    0.40 + car_speed * 0.03,
                    base_ground_y,
                );
            }
        } else {
            self.turbo_smoke_accum = 0.0;
        }

        // 3. Electrical smoke: thin, dark acrid charcoal-grey ribbon from the firewall/cowl seam.
        let elec_smoke = car.damage.electrical_smoke_intensity;
        if elec_smoke > 0.0 {
            let min_rate = 22.0 + 16.0 * elec_smoke;
            let dist_rate = car_speed / 0.13;
            self.electrical_smoke_accum += min_rate.max(dist_rate) * STEP;
            let count = (self.electrical_smoke_accum as usize).min(3);
            self.electrical_smoke_accum = (self.electrical_smoke_accum - count as f32).min(1.0);
            for k in 0..count {
                let sub_frac = if count > 1 {
                    k as f32 / count as f32
                } else {
                    0.0
                };
                let cowl = pose.position - car_vel * (STEP * sub_frac)
                    + pose.rotation
                        * vec3(
                            rand::gen_range(-0.24, 0.24),
                            0.34,
                            rand::gen_range(0.62, 0.92),
                        );
                let shade = 0.20 - 0.09 * elec_smoke;
                let alpha = (0.18 + 0.16 * elec_smoke).min(0.34);
                let airflow_carry = (0.56 - (car_speed / 55.0).min(0.28)).max(0.22);
                self.spawn_smoke(
                    cowl,
                    car_vel * airflow_carry
                        + Vec3::Y * (0.95 + elec_smoke * 0.55)
                        + vec3(
                            rand::gen_range(-0.18, 0.18),
                            rand::gen_range(-0.08, 0.12),
                            rand::gen_range(-0.18, 0.18),
                        ),
                    SmokeKind::ElectricalSmoke,
                    Color::new(shade, shade * 0.99, shade * 1.04, alpha),
                    0.08 + 0.04 * elec_smoke,
                    0.45 + 0.25 * elec_smoke,
                    0.85 + 0.55 * elec_smoke,
                    0.45 + car_speed * 0.025,
                    base_ground_y,
                );
            }
        } else {
            self.electrical_smoke_accum = 0.0;
        }

        // 4. Normal exhaust smoke (unified from ExhaustVisuals): subtle continuous ribbon
        //    at idle or full-boost turbo load, ejected along real .cin exhaust direction.
        let engine = &car.powertrain.engine;
        let rpm = engine.rpm();
        let dense =
            engine.spec.turbo && engine.combustion > 0.70 && rpm > engine.spec.redline_rpm * 0.57;
        let idle_puff = rpm > 650.0 && car_speed < 2.2;
        if dense || idle_puff {
            let min_rate: f32 = if dense { 24.0 } else { 12.0 };
            let dist_rate = if dense { car_speed / 0.18 } else { 0.0 };
            self.exhaust_smoke_accum += min_rate.max(dist_rate) * STEP;
            let count = (self.exhaust_smoke_accum as usize).min(3);
            self.exhaust_smoke_accum = (self.exhaust_smoke_accum - count as f32).min(1.0);
            let world_dir = pose.rotation * self.exhaust_direction;
            for k in 0..count {
                let sub_frac = if count > 1 {
                    k as f32 / count as f32
                } else {
                    0.0
                };
                let tip = pose.position - car_vel * (STEP * sub_frac)
                    + pose.rotation * self.exhaust_local;
                let jet_speed = 2.4 * (rpm / crate::drive::engine::REDLINE_RPM).clamp(0.15, 1.2);
                let (color, r0, r_max, life) = if dense {
                    (Color::new(0.46, 0.48, 0.52, 0.11), 0.065, 0.44, 0.85)
                } else {
                    (Color::new(0.76, 0.78, 0.82, 0.06), 0.045, 0.30, 0.55)
                };
                self.spawn_smoke(
                    tip + world_dir * 0.04,
                    car_vel * 0.35 + world_dir * jet_speed + jitter(0.14),
                    SmokeKind::ExhaustSmoke,
                    color,
                    r0,
                    r_max,
                    life,
                    0.30 + car_speed * 0.02,
                    base_ground_y,
                );
            }
        } else {
            self.exhaust_smoke_accum = 0.0;
        }
    }

}
