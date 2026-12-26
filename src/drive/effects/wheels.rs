use super::*;

impl Effects {
    pub(super) fn wheel_effects(&mut self, car: &Car, terrain: &Terrain) {
        let car_speed = car.velocity.length();
        for i in 0..4 {
            let contact = car.suspension_contacts[i];
            let Some(ground) = contact.ground.filter(|_| contact.tire_load > 30.0) else {
                self.wheels[i] = WheelEmitter::default();
                self.was_airborne[i] = true;
                continue;
            };
            let just_landed = std::mem::replace(&mut self.was_airborne[i], false)
                && contact.tire_load > 1600.0;
            let slip = car.tire_contacts[i].slip_speed.abs();
            let id = match self.preview {
                Some(Preview::Water) if i < 2 => [SHALLOW_WATER, DEEP_WATER][i],
                Some(Preview::Mud) => MUD,
                Some(Preview::Terrain) => [13, 26, 21, SNOW_BANK][i],
                _ => ground.surface,
            };
            let surf_kind = crate::drive::terrain::SurfaceKind::from_id(id);
            let surf_props = crate::drive::tire::surface_properties(surf_kind);
            let normal = ground.normal;
            let position = contact.patch_position + normal * 0.045;
            let travel = contact.patch_velocity.reject_from_normalized(normal);
            let speed = travel.length();
            let forward = travel.try_normalize().unwrap_or(contact.patch_forward);
            let load = (contact.tire_load / 2400.0).clamp(0.0, 1.4);
            let wetness = self.weather.wetness();
            let dry_material = if self.france && matches!(id, 29 | 33 | 34) {
                Surface::Soil
            } else {
                surface(id)
            };
            let effective_kind = if self.france && matches!(id, 29 | 33 | 34) {
                crate::drive::terrain::SurfaceKind::Soil
            } else {
                surf_kind
            };
            let material = if wetness >= 0.54 && dry_material == Surface::Soil {
                Surface::Mud
            } else {
                dry_material
            };
            let mut intensity = ((speed * 0.43 + slip * 1.65 - 0.65) * load).clamp(0.0, 55.0);
            if let Surface::Water(depth) = material {
                intensity = ((speed * (1.15 + depth * 6.0) - 0.8) * load).clamp(0.0, 62.0);
            }
            if material == Surface::Hard {
                intensity = if wetness > 0.0 && id != ICE {
                    (speed * wetness * load * 1.65 - 2.0).clamp(0.0, 55.0)
                } else if id == ASPHALT {
                    // Friction-power driven tire smoke (smooth onset above ~1.8 m/s slip).
                    ((slip - 1.8) * load * 2.1).clamp(0.0, 32.0)
                } else {
                    0.0
                };
            }
            let _ = intensity;
            let tread_speed = contact.tire.tread_speed;
            let wheel_side = normal.cross(contact.patch_forward);
            let longitudinal_speed = travel.dot(contact.patch_forward);
            let lateral_speed = travel.dot(wheel_side);
            let longitudinal_slip = (tread_speed - longitudinal_speed).abs();
            let plowing_boost = 0.65 + surf_props.plowing * 0.85;
            let sidewall_rate =
                sidewall_spray_rate(longitudinal_speed, lateral_speed, tread_speed, load)
                    * plowing_boost;

            // v² + slip plume energy: strictly zero below ~20 km/h without wheelspin.
            let plume_energy = match material {
                Surface::Water(depth) => {
                    let v_plume = ((speed - 4.0).max(0.0) / 18.0).clamp(0.0, 1.5);
                    (v_plume * v_plume * (0.65 + depth * 3.0) * load.clamp(0.3, 1.25))
                        .clamp(0.0, 1.6)
                }
                Surface::Hard if wetness > 0.0 && id != ICE => {
                    let v_plume = ((speed - 4.0).max(0.0) / 18.0).clamp(0.0, 1.5);
                    (v_plume * v_plume * wetness * load.clamp(0.3, 1.25)).clamp(0.0, 1.6)
                }
                Surface::Hard if id == ASPHALT => {
                    (((slip - 2.0).max(0.0) / 8.0) * load.clamp(0.3, 1.3)).clamp(0.0, 1.5)
                }
                Surface::Hard => 0.0,
                Surface::Grass if wetness > 0.0 => 0.0,
                Surface::Gravel | Surface::Soil | Surface::Snow | Surface::Mud | Surface::Grass => {
                    let v_plume = ((speed - 5.5).max(0.0) / 17.5).clamp(0.0, 1.6);
                    let v2 = v_plume * v_plume;
                    let slip_plume = ((slip - 2.2).max(0.0) / 8.5).clamp(0.0, 1.3);
                    ((v2 + slip_plume * 0.65) * load.clamp(0.3, 1.25)).clamp(0.0, 1.6)
                }
            };
            let long_wake = self.gravel_wake || (self.france && matches!(id, 29 | 33 | 34));
            let spacing_m = if long_wake && matches!(material, Surface::Gravel | Surface::Soil) {
                0.28 + 0.12 * (speed / 30.0).clamp(0.0, 1.0)
            } else {
                0.22 + 0.10 * (speed / 30.0).clamp(0.0, 1.0)
            };

            let emitter = &mut self.wheels[i];
            let smoke_count = if plume_energy < 0.015 {
                emitter.smoke_distance = 0.0;
                0
            } else {
                emitter.smoke_distance += (speed + slip * 0.35) * STEP;
                let c = ((emitter.smoke_distance / spacing_m) as usize).min(2);
                emitter.smoke_distance = (emitter.smoke_distance - c as f32 * spacing_m).min(spacing_m);
                c
            };

            let sampled_ground = if !matches!(material, Surface::Hard | Surface::Water(_))
                || id == ICE
            {
                terrain.ground_colors.at(contact.patch_position)
            } else {
                None
            };

            let mark_style = match material {
                Surface::Water(_) => None,
                Surface::Hard if id == ICE => Some(MarkStyle::Ice),
                Surface::Hard => Some(MarkStyle::Asphalt),
                Surface::Gravel => Some(MarkStyle::Gravel),
                Surface::Soil => Some(MarkStyle::Soil),
                Surface::Mud => Some(MarkStyle::Mud),
                Surface::Snow => Some(MarkStyle::Snow),
                Surface::Grass => Some(MarkStyle::Grass),
            };
            let slip_ratio = slip / speed.max(2.0);
            let marking = match mark_style {
                None => false,
                Some(MarkStyle::Asphalt) => speed > 1.0 && slip > 2.2 && slip_ratio > 0.14,
                Some(MarkStyle::Gravel) => speed > 1.0 && slip > 1.2 && slip_ratio > 0.09,
                Some(MarkStyle::Soil) => speed > 1.0 && slip > 1.0 && slip_ratio > 0.08,
                Some(MarkStyle::Mud) => speed > 0.8 && load > 0.15,
                Some(MarkStyle::Snow) => speed > 0.8 && load > 0.15,
                Some(MarkStyle::Grass) => speed > 1.0 && slip > 1.3 && slip_ratio > 0.10,
                Some(MarkStyle::Ice) => speed > 1.0 && slip > 1.2 && slip_ratio > 0.10,
            };
            let base_half_width = if contact.footprint.width_m > 0.0 {
                0.5 * contact.footprint.width_m.clamp(0.08, 0.45)
            } else {
                0.10
            };
            let edge = |point: Vec3| {
                terrain
                    .ground(point.xz(), point.y)
                    .map_or(point, |hit| point.with_y(hit.height + 0.012))
            };
            if let (true, Some(style)) = (marking, mark_style) {
                let slip_norm = ((slip - 1.0) / 8.0).clamp(0.0, 1.0);
                let smear = smootherstep(0.0, 1.0, ((slip - 1.8) / 7.5).clamp(0.0, 1.0));
                let lateral_bias = (lateral_speed / speed.max(2.5)).clamp(-1.0, 1.0);
                let (width_scale, target_opacity, color, wetness_gloss) = match style {
                    MarkStyle::Asphalt => {
                        let ramp = smootherstep(2.2, 6.2, slip);
                        let c = if wetness > 0.25 {
                            Color::new(0.05, 0.055, 0.065, 1.0)
                        } else {
                            Color::new(0.06, 0.06, 0.07, 1.0)
                        };
                        let op = (0.18 + 0.68 * ramp) * load * (1.0 - wetness * 0.40);
                        (1.12, op.clamp(0.0, 0.86), c, (0.12 + wetness * 0.78).clamp(0.0, 1.0))
                    }
                    MarkStyle::Gravel => {
                        let ramp = smootherstep(1.2, 5.5, slip);
                        let g = sampled_ground.unwrap_or(Color::new(0.58, 0.50, 0.40, 1.0));
                        let c = Color::new(g.r * 0.50, g.g * 0.46, g.b * 0.41, 1.0);
                        let op = (0.16 + 0.42 * ramp) * load * (1.0 + wetness * 0.25);
                        (1.38, op.clamp(0.0, 0.60), c, (wetness * 0.35).clamp(0.0, 1.0))
                    }
                    MarkStyle::Soil => {
                        let ramp = smootherstep(1.0, 5.5, slip);
                        let g = sampled_ground.unwrap_or(Color::new(0.45, 0.34, 0.24, 1.0));
                        let c = Color::new(g.r * 0.48, g.g * 0.44, g.b * 0.39, 1.0);
                        let op = (0.12 + 0.38 * ramp) * load;
                        (1.32, op.clamp(0.0, 0.54), c, (wetness * 0.45).clamp(0.0, 1.0))
                    }
                    MarkStyle::Mud => {
                        let g = sampled_ground.unwrap_or(Color::new(0.32, 0.22, 0.14, 1.0));
                        let c = Color::new(g.r * 0.40, g.g * 0.35, g.b * 0.28, 1.0);
                        let op = (0.26 + 0.40 * slip_norm) * load;
                        (1.30, op.clamp(0.0, 0.68), c, (0.75 + 0.20 * wetness).clamp(0.0, 1.0))
                    }
                    MarkStyle::Snow => {
                        let g = sampled_ground.unwrap_or(Color::new(0.86, 0.90, 0.96, 1.0));
                        let c = Color::new(g.r * 0.66, g.g * 0.72, g.b * 0.82, 1.0);
                        let op = (0.28 + 0.36 * slip_norm) * load;
                        (1.28, op.clamp(0.0, 0.64), c, (0.22 + 0.16 * smear).clamp(0.0, 1.0))
                    }
                    MarkStyle::Grass => {
                        let ramp = smootherstep(1.3, 6.0, slip);
                        let g = sampled_ground.unwrap_or(Color::new(0.34, 0.44, 0.20, 1.0));
                        let darkened = Color::new(g.r * 0.58, g.g * 0.56, g.b * 0.48, 1.0);
                        let earth = Color::new(0.24, 0.19, 0.12, 1.0);
                        let c = blend_rgb(darkened, earth, 0.28 + 0.48 * smear);
                        let op = (0.12 + 0.36 * ramp) * load;
                        (1.32, op.clamp(0.0, 0.50), c, (wetness * 0.35).clamp(0.0, 1.0))
                    }
                    MarkStyle::Ice => {
                        let ramp = smootherstep(1.2, 5.5, slip);
                        let c = Color::new(0.82, 0.90, 0.96, 1.0);
                        let op = (0.10 + 0.26 * ramp) * load;
                        (1.15, op.clamp(0.0, 0.38), c, 0.65)
                    }
                };
                let side = normal.cross(forward) * (base_half_width * width_scale);
                let mut mark = Mark {
                    left: edge(position - side),
                    right: edge(position + side),
                    normal,
                    v: 0.0,
                    style,
                    color,
                    opacity: target_opacity,
                    smear,
                    wetness_gloss,
                    lateral_bias,
                };
                let center = (mark.left + mark.right) * 0.5;
                match emitter.mark {
                    Some(previous) if previous.style == style => {
                        let prev_center = (previous.left + previous.right) * 0.5;
                        let distance = (center - prev_center).length();
                        if (0.11..=1.8).contains(&distance) {
                            mark.v = previous.v + distance;
                            if self.marks.len() == MAX_MARKS {
                                self.marks.pop_front();
                            }
                            self.marks.push_back(MarkSegment {
                                start: previous,
                                end: mark,
                            });
                            emitter.mark = Some(mark);
                        } else if distance > 1.8 {
                            mark.v = 0.0;
                            mark.opacity = 0.0;
                            emitter.mark = Some(mark);
                        }
                    }
                    Some(previous) => {
                        if previous.opacity > 0.02 {
                            let prev_center = (previous.left + previous.right) * 0.5;
                            let distance = (center - prev_center).length();
                            if (0.06..=1.8).contains(&distance) {
                                let mut close = mark;
                                close.style = previous.style;
                                close.color = previous.color;
                                close.v = previous.v + distance;
                                close.opacity = 0.0;
                                if self.marks.len() == MAX_MARKS {
                                    self.marks.pop_front();
                                }
                                self.marks.push_back(MarkSegment {
                                    start: previous,
                                    end: close,
                                });
                            }
                        }
                        mark.v = 0.0;
                        mark.opacity = 0.0;
                        emitter.mark = Some(mark);
                    }
                    None => {
                        mark.v = 0.0;
                        mark.opacity = 0.0;
                        emitter.mark = Some(mark);
                    }
                }
            } else if let Some(previous) = emitter.mark.take() {
                if previous.opacity > 0.02 {
                    let side = normal.cross(forward) * (base_half_width * 1.15);
                    let left = edge(position - side);
                    let right = edge(position + side);
                    let center = (left + right) * 0.5;
                    let prev_center = (previous.left + previous.right) * 0.5;
                    let distance = (center - prev_center).length();
                    if (0.06..=1.8).contains(&distance) {
                        let close = Mark {
                            left,
                            right,
                            normal,
                            v: previous.v + distance,
                            style: previous.style,
                            color: previous.color,
                            opacity: 0.0,
                            smear: previous.smear,
                            wetness_gloss: previous.wetness_gloss,
                            lateral_bias: previous.lateral_bias,
                        };
                        if self.marks.len() == MAX_MARKS {
                            self.marks.pop_front();
                        }
                        self.marks.push_back(MarkSegment {
                            start: previous,
                            end: close,
                        });
                    }
                }
            }

            // Emit continuous distance-spaced volumetric wheel smoke veils.
            if smoke_count > 0 {
                let is_rear = i >= 2;
                let side_sign = if i % 2 == 0 { 1.0 } else { -1.0 };
                let wheel_out = normal.cross(forward) * side_sign;
                for k in 0..smoke_count {
                    let sub_frac = if smoke_count > 1 {
                        k as f32 / smoke_count as f32
                    } else {
                        0.0
                    };
                    let along_offset = -travel * (STEP * sub_frac)
                        + forward * rand::gen_range(-0.35 * spacing_m, 0.35 * spacing_m);
                    self.emit_wheel_smoke(
                        material,
                        id,
                        wetness,
                        position + along_offset,
                        normal,
                        travel,
                        forward,
                        contact.patch_forward,
                        wheel_out,
                        slip,
                        longitudinal_slip,
                        load,
                        car_speed,
                        plume_energy,
                        is_rear,
                        ground.height,
                        sampled_ground,
                    );
                }
            }

            // GPU granular solid particles (Phase 2 — replaces legacy CPU ballistic particles).
            let fallback_color = match material {
                Surface::Grass => GRASS_TINT,
                Surface::Mud => MUD_TINT,
                Surface::Snow => Color::new(0.92, 0.95, 1.0, 1.0),
                Surface::Hard if id == ICE => Color::new(0.72, 0.86, 1.0, 1.0),
                Surface::Water(_) => Color::new(0.80, 0.90, 0.96, 1.0),
                _ => Color::new(0.62, 0.54, 0.44, 1.0),
            };
            let grain_color = sampled_ground.unwrap_or(fallback_color);
            let gravel_size_scale = if self.gravel_wake
                && effective_kind == crate::drive::terrain::SurfaceKind::Gravel
            {
                GPU_FINLAND_GRAVEL_SIZE_SCALE
            } else {
                1.0
            };
            let is_rear = i >= 2;
            let side_sign = if i % 2 == 0 { 1.0 } else { -1.0 };
            let wheel_out = wheel_side * side_sign;
            let hard_brake = car.cockpit.brake > 0.45 && speed > 4.0;

            if let Surface::Water(depth) = material {
                if depth > 0.1 {
                    self.recent_splash = self.recent_splash.max((0.55 + depth * 1.4).min(1.0));
                }
                let water_rate =
                    ((speed - 2.5).max(0.0) * (28.0 + depth * 95.0) * load).clamp(0.0, 520.0);
                let emitter = &mut self.wheels[i];
                emitter.gpu_water_emission += water_rate * STEP;
                let w_count = (emitter.gpu_water_emission as u32).min(30);
                emitter.gpu_water_emission -= w_count as f32;
                if w_count > 0 {
                    let lift =
                        0.65 + (speed / 22.0).clamp(0.15, 1.3) * (1.5 + depth * 9.0);
                    // Rear curtain
                    self.gpu_ring.push_surface_burst(
                        &mut self.pending_gpu_emitters,
                        effective_kind,
                        1.0,
                        position + wheel_out * 0.08 + normal * 0.08,
                        travel * 0.25 - forward * (slip * 0.15).min(3.5) + normal * lift,
                        1.85,
                        normal,
                        0.13,
                        grain_color,
                        w_count,
                        0.015 + depth * 0.036,
                        1.0,
                    );
                    // Side curtain (ford double curtain)
                    let side_c = (w_count / 2).max(1);
                    self.gpu_ring.push_surface_burst(
                        &mut self.pending_gpu_emitters,
                        effective_kind,
                        1.0,
                        position + wheel_out * 0.18 + normal * 0.08,
                        travel * 0.22 + wheel_out * (2.2 + depth * 9.0) + normal * (lift * 0.80),
                        1.75,
                        wheel_out,
                        0.12,
                        grain_color,
                        side_c,
                        0.014 + depth * 0.030,
                        1.0,
                    );
                }
                let u_contrib = ((water_rate / 260.0) * 0.30).clamp(0.0, 0.45);
                self.underbody_accum += u_contrib;
                self.underbody_wet_accum += u_contrib;
            } else if material == Surface::Hard && id != ICE {
                if wetness > 0.05 && speed > 4.5 {
                    let spray_rate =
                        ((speed - 4.5) * 14.0 * wetness * load).clamp(0.0, 260.0);
                    let emitter = &mut self.wheels[i];
                    emitter.gpu_water_emission += spray_rate * STEP;
                    let spray_c = (emitter.gpu_water_emission as u32).min(20);
                    emitter.gpu_water_emission -= spray_c as f32;
                    if spray_c > 0 {
                        self.gpu_ring.push_surface_burst(
                            &mut self.pending_gpu_emitters,
                            effective_kind,
                            wetness,
                            position - forward * 0.22 + normal * 0.07,
                            travel * 0.28 + normal * (0.55 + speed * 0.045),
                            1.45,
                            normal,
                            0.11,
                            grain_color,
                            spray_c,
                            0.0125,
                            1.0,
                        );
                    }
                    let u_contrib = ((spray_rate / 180.0) * 0.25).clamp(0.0, 0.30);
                    self.underbody_accum += u_contrib;
                    self.underbody_wet_accum += u_contrib * wetness;
                }
            } else {
                // 1. Longitudinal rear jet (under mudflap / tangent to tire).
                let roll_rate = ((speed - 3.5).max(0.0) * 28.0 * load).clamp(0.0, 560.0);
                let spin_rate = ((longitudinal_slip - 0.4).max(0.0) * 95.0 * load).clamp(0.0, 900.0);
                let yield_mul = match id {
                    ICE => 0.45,
                    PACKED_SNOW => 0.85,
                    SNOW_BANK | SNOW_FIELD | SNOW_SCRUB => 1.40,
                    _ => 0.82 + surf_props.soil_yield * 0.65,
                };
                let rear_mul = if is_rear { 1.40 } else { 0.65 };
                let brake_mul = if hard_brake { 1.45 } else { 1.0 };
                let jet_rate = ((roll_rate + spin_rate) * yield_mul * rear_mul * brake_mul)
                    .clamp(0.0, 1400.0);
                let emitter = &mut self.wheels[i];
                emitter.gpu_jet_emission += jet_rate * STEP;
                let jet_count = (emitter.gpu_jet_emission as u32).min(48);
                emitter.gpu_jet_emission -= jet_count as f32;
                if jet_count > 0 {
                    let throw_sign = if -tread_speed
                        + longitudinal_speed * (1.0 - tread_speed.abs() / 3.0).max(0.0)
                        > 0.0
                    {
                        1.0
                    } else {
                        -1.0
                    };
                    let throw_dir = contact.patch_forward * throw_sign;
                    let rear_jet_speed =
                        (0.18 * speed + 0.50 * longitudinal_slip).clamp(2.2, 15.0);
                    let lift_y = (1.45 + 0.14 * rear_jet_speed + 0.12 * longitudinal_slip)
                        .clamp(1.25, 3.20);
                    let outlet = wheel_outlet(
                        terrain,
                        position + throw_dir * 0.38 + wheel_out * 0.08 + normal * 0.10,
                    );
                    let vel = travel * 0.18
                        + throw_dir * rear_jet_speed
                        + wheel_out * 0.42
                        + normal * lift_y;
                    self.gpu_ring.push_surface_burst(
                        &mut self.pending_gpu_emitters,
                        effective_kind,
                        wetness,
                        outlet,
                        vel,
                        (1.45 + rear_jet_speed * 0.17).min(3.4),
                        throw_dir,
                        0.12,
                        grain_color,
                        jet_count,
                        0.016,
                        gravel_size_scale,
                    );
                }
                let u_contrib = ((jet_rate / 900.0) * 0.28 * load).clamp(0.0, 0.35);
                self.underbody_accum += u_contrib;
                self.underbody_wet_accum += u_contrib
                    * if material == Surface::Mud { 1.0 } else { wetness };

                // 2. Lateral plowing wave (threshold lowered to ~12° slip angle).
                let emitter = &mut self.wheels[i];
                emitter.gpu_sidewall_emission += (sidewall_rate * 4.5).min(720.0) * STEP;
                let sw_count = (emitter.gpu_sidewall_emission as u32).min(36);
                emitter.gpu_sidewall_emission -= sw_count as f32;
                if sw_count > 0 {
                    let lat_dir = wheel_side * lateral_speed.signum();
                    let lat_speed = (lateral_speed.abs() * 0.64).clamp(2.2, 13.5);
                    let outlet = wheel_outlet(terrain, position + lat_dir * 0.24);
                    let vel = travel * 0.20 + lat_dir * lat_speed + normal * (1.65 + lat_speed * 0.14);
                    self.gpu_ring.push_surface_burst(
                        &mut self.pending_gpu_emitters,
                        effective_kind,
                        wetness,
                        outlet,
                        vel,
                        (1.3 + lat_speed * 0.17).min(3.1),
                        lat_dir,
                        0.12,
                        grain_color,
                        sw_count,
                        0.017,
                        gravel_size_scale,
                    );
                }

                // 3. Jump landing / hard limit compression burst.
                if just_landed {
                    let burst = if id == SNOW_BANK { 28 } else { 18 };
                    self.gpu_ring.push_surface_burst(
                        &mut self.pending_gpu_emitters,
                        effective_kind,
                        wetness,
                        position + normal * 0.06,
                        travel * 0.25 + wheel_out * 1.8 + normal * 2.4,
                        2.9,
                        normal,
                        0.22,
                        grain_color,
                        burst,
                        0.018,
                        gravel_size_scale,
                    );
                    self.underbody_accum += 0.35;
                    self.underbody_wet_accum += 0.35
                        * if material == Surface::Mud { 1.0 } else { wetness };
                }
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn emit_wheel_smoke(
        &mut self,
        material: Surface,
        id: u16,
        wetness: f32,
        position: Vec3,
        normal: Vec3,
        travel: Vec3,
        forward: Vec3,
        patch_forward: Vec3,
        wheel_out: Vec3,
        slip: f32,
        longitudinal_slip: f32,
        load: f32,
        car_speed: f32,
        plume_energy: f32,
        is_rear: bool,
        ground_y: f32,
        sampled_ground: Option<Color>,
    ) {
        let v2 = ((car_speed - 5.0).max(0.0) / 22.0).powi(2).clamp(0.0, 1.6);
        let slip_energy = ((slip - 1.5).max(0.0) / 9.0).clamp(0.0, 1.2);
        let rear_boost = if is_rear { 1.12 } else { 0.88 };
        let energy_sqrt = plume_energy.min(1.25).sqrt();

        // Spawn slightly behind the contact patch along the tire exit tangent, hugging the ground.
        let exit_dir = (-patch_forward * 0.7 - forward * 0.3).normalize_or_zero();
        let spawn_pos = position
            + exit_dir * rand::gen_range(0.10, 0.28)
            + wheel_out * rand::gen_range(-0.08, 0.14)
            + normal * rand::gen_range(0.04, 0.12);

        // Low, v²-scaled initial lift + mostly horizontal jitter so smoke stays glued to the road.
        let lift_y = (0.06 + 0.32 * v2.min(1.2) + 0.24 * slip_energy).min(0.75);
        let jitter_scale = 0.30 + 0.70 * plume_energy.min(1.0);
        let h_jitter = vec3(
            rand::gen_range(-0.26, 0.26),
            rand::gen_range(-0.04, 0.08),
            rand::gen_range(-0.26, 0.26),
        ) * jitter_scale;
        let base_vel = travel * 0.26
            + exit_dir * (0.9 + longitudinal_slip * 0.18).min(4.8)
            + wheel_out * rand::gen_range(0.10, 0.70) * jitter_scale
            + normal * lift_y
            + h_jitter;

        let turb = (0.12 + 0.60 * v2.min(1.3) + 0.24 * slip_energy).clamp(0.10, 1.20);

        match material {
            Surface::Water(depth) => {
                let alpha = (0.09 + (0.16 + depth * 0.22) * plume_energy.min(1.25)).clamp(0.08, 0.28);
                let extra_lift = (0.18 + v2.min(1.2) * (0.45 + depth * 2.2)).min(1.15);
                let r_max = ((1.05 + depth * 1.8) * (0.50 + 0.50 * energy_sqrt) * rear_boost)
                    .clamp(0.90, 1.85);
                self.spawn_smoke(
                    spawn_pos,
                    base_vel + normal * extra_lift,
                    SmokeKind::WaterMist,
                    Color::new(0.83, 0.90, 0.96, alpha),
                    0.20 + depth * 0.45,
                    r_max,
                    rand::gen_range(0.60, 1.15),
                    turb * 1.05,
                    ground_y,
                );
            }
            Surface::Hard if wetness > 0.0 && id != ICE => {
                let alpha = (0.07 + 0.18 * wetness * plume_energy.min(1.25)).clamp(0.07, 0.26);
                let r_max = (1.20 * (0.50 + 0.50 * energy_sqrt) * rear_boost).clamp(0.80, 1.55);
                self.spawn_smoke(
                    spawn_pos,
                    base_vel + normal * (0.18 * v2.min(1.0)),
                    SmokeKind::WaterMist,
                    Color::new(0.82, 0.88, 0.94, alpha),
                    0.18,
                    r_max,
                    rand::gen_range(0.55, 1.05),
                    turb,
                    ground_y,
                );
            }
            Surface::Hard if id == ASPHALT => {
                let heat = ((slip - 2.0) / 9.0).clamp(0.12, 1.0) * load.clamp(0.4, 1.3);
                let alpha = (0.11 + 0.19 * heat).clamp(0.10, 0.30);
                let r_max = ((1.00 + 0.52 * heat) * rear_boost).clamp(0.85, 1.65);
                self.spawn_smoke(
                    spawn_pos,
                    base_vel * 0.60 + normal * (0.25 + 0.30 * heat),
                    SmokeKind::TireSmoke,
                    Color::new(0.86, 0.88, 0.90, alpha),
                    0.16,
                    r_max,
                    rand::gen_range(1.6, 3.0),
                    turb * 0.85,
                    ground_y,
                );
            }
            Surface::Hard => {}
            Surface::Snow => {
                let snow_base = Color::new(0.94, 0.96, 1.0, 1.0);
                let rgb = sampled_ground.map_or(snow_base, |g| blend_rgb(g, snow_base, 0.28));
                let deep_snow = !matches!(id, PACKED_SNOW | GRAINY_SNOW);
                let alpha = ((if deep_snow { 0.11 } else { 0.09 })
                    + (if deep_snow { 0.21 } else { 0.19 }) * plume_energy.min(1.25))
                .clamp(0.08, 0.32);
                let r_max = (if deep_snow { 2.05 } else { 1.75 })
                    * (0.50 + 0.50 * energy_sqrt)
                    * rear_boost;
                self.spawn_smoke(
                    spawn_pos,
                    base_vel + normal * (0.14 + 0.24 * v2.min(1.2)),
                    SmokeKind::SnowPlume,
                    Color { a: alpha, ..rgb },
                    0.24,
                    r_max,
                    rand::gen_range(2.0, 3.4),
                    turb * 1.05,
                    ground_y,
                );
            }
            Surface::Mud => {
                let fallback = Color::new(0.42, 0.29, 0.18, 1.0);
                let rgb = sampled_ground.unwrap_or(fallback);
                let alpha = (0.10 + 0.18 * plume_energy.min(1.25)).clamp(0.09, 0.28);
                let r_max = (1.15 * (0.55 + 0.45 * energy_sqrt) * rear_boost).clamp(0.80, 1.35);
                self.spawn_smoke(
                    spawn_pos,
                    base_vel * 0.80,
                    SmokeKind::MudMist,
                    Color { a: alpha, ..rgb },
                    0.18,
                    r_max,
                    rand::gen_range(0.60, 1.10),
                    turb * 0.75,
                    ground_y,
                );
            }
            Surface::Grass => {
                let earth = Color::new(0.56, 0.45, 0.31, 1.0);
                let rgb = sampled_ground.map_or(earth, |g| blend_rgb(g, earth, 0.55));
                let alpha = (0.06 + 0.12 * plume_energy.min(1.1)).clamp(0.05, 0.18);
                let r_max = (1.10 * (0.50 + 0.50 * energy_sqrt) * rear_boost).clamp(0.70, 1.25);
                self.spawn_smoke(
                    spawn_pos,
                    base_vel * 0.72,
                    SmokeKind::GravelDust,
                    Color { a: alpha, ..rgb },
                    0.18,
                    r_max,
                    rand::gen_range(1.2, 2.2),
                    turb * 0.70,
                    ground_y,
                );
            }
            Surface::Gravel | Surface::Soil => {
                let fallback = Color::new(0.80, 0.68, 0.54, 1.0);
                let rgb = sampled_ground.unwrap_or(fallback);
                let rain_damp = (1.0 - wetness * 0.72).clamp(0.22, 1.0);
                let long_wake =
                    self.gravel_wake || (self.france && matches!(id, 29 | 33 | 34));
                let (life_min, life_max) = if wetness > 0.0 {
                    (0.8, 1.4)
                } else if long_wake {
                    (5.0, 8.0)
                } else {
                    (2.4, 4.0)
                };
                let alpha = ((0.09 + 0.22 * plume_energy.min(1.25)) * rain_damp).clamp(0.06, 0.31);
                let r_max = (if long_wake { 2.15 } else { 1.75 })
                    * (0.50 + 0.50 * energy_sqrt)
                    * rear_boost
                    * (0.55 + 0.45 * rain_damp);
                self.spawn_smoke(
                    spawn_pos,
                    base_vel,
                    SmokeKind::GravelDust,
                    Color { a: alpha, ..rgb },
                    0.24,
                    r_max,
                    rand::gen_range(life_min, life_max),
                    turb,
                    ground_y,
                );
            }
        }
    }

    #[cfg(test)]
    pub(super) fn throw_chip(
        &mut self,
        material: Surface,
        id: u16,
        position: Vec3,
        normal: Vec3,
        direction: Vec3,
        speed: f32,
    ) {
        let (texture, color) = match material {
            Surface::Hard => (variant(FLAKE, 3), Color::new(0.72, 0.86, 1.0, 1.0)),
            Surface::Snow if id == PACKED_SNOW => {
                (variant(FLAKE, 3), Color::new(0.84, 0.94, 1.0, 1.0))
            }
            Surface::Snow => (variant(FLAKE, 3), WHITE),
            Surface::Grass => (variant(GRASS, 4), GRASS_TINT),
            Surface::Mud => (variant(GRAVEL, 5), MUD_TINT),
            _ => (variant(GRAVEL, 5), WHITE),
        };
        let side = normal.cross(direction);
        let position = position
            + direction * rand::gen_range(-0.035, 0.05)
            + side * rand::gen_range(-0.13, 0.13)
            + normal * rand::gen_range(0.015, 0.08);
        let velocity = direction * speed * rand::gen_range(0.7, 1.18)
            + side * speed * rand::gen_range(-0.27, 0.27)
            + normal * (rand::gen_range(1.4, 2.9) + speed * rand::gen_range(0.05, 0.15));
        let size = if rand::gen_range(0, 4) == 0 {
            rand::gen_range(0.045, 0.073)
        } else {
            rand::gen_range(0.019, 0.048)
        };
        self.spawn(
            position,
            velocity,
            texture,
            Motion::Chip,
            color,
            size,
            0.0,
            1.85,
        );
    }

    #[cfg(test)]
    pub(super) fn project(
        &mut self,
        material: Surface,
        id: u16,
        wetness: f32,
        position: Vec3,
        normal: Vec3,
        travel: Vec3,
        forward: Vec3,
        slip: f32,
        projection: WheelProjection,
    ) {
        let (side, position, wake) = match projection {
            WheelProjection::Wake(wheel) => {
                let side = normal.cross(forward) * if wheel % 2 == 0 { 1.0 } else { -1.0 };
                let wake = travel * 0.20 + side * 0.5 - forward * (slip * 0.17).min(4.0);
                (side, position, wake)
            }
            WheelProjection::Sidewall(direction) => {
                let speed = (travel.dot(direction) * 0.72).clamp(3.0, 19.0);
                if id == ICE {
                    self.sidewall_fan(
                        position,
                        normal,
                        direction,
                        speed,
                        variant(FLAKE, 3),
                        Color::new(0.72, 0.86, 1.0, 1.0),
                    );
                    return;
                }
                (
                    direction,
                    position,
                    direction * speed
                        + normal.cross(direction) * speed * rand::gen_range(-0.25, 0.25),
                )
            }
        };
        let position = position + jitter(0.08) + normal * 0.08;
        let depth = match material {
            Surface::Water(depth) => depth,
            _ => 0.0,
        };
        if depth > 0.0 || (wetness > 0.0 && material == Surface::Hard) {
            let fast = (travel.length() / 22.0).clamp(0.2, 1.6);
            let lift = 0.55 + fast * (1.2 + depth * 11.0);
            let mist = Color::new(0.82, 0.91, 0.96, 0.43 + depth);
            if depth > 0.0 {
                if depth > 0.1 {
                    self.recent_splash = self.recent_splash.max((0.55 + depth * 1.4).min(1.0));
                }
                self.spawn(
                    position,
                    wake + side * fast + normal * lift,
                    if depth > 0.1 { SPLASH } else { SPRAY },
                    Motion::Drift,
                    mist,
                    0.12 + depth * 1.45,
                    1.30 + depth * 3.0,
                    0.45,
                );
            }
            self.spawn(
                position,
                wake + side * (1.0 + depth * 15.0) + normal * lift * 1.7 + jitter(0.8),
                RAIN,
                Motion::Drop,
                mist,
                0.07,
                0.0,
                1.0,
            );
            return;
        }
        if material == Surface::Hard {
            return;
        }
        let (texture, color) = match material {
            Surface::Grass if rand::gen_range(0, 4) == 0 => (variant(LEAF, 5), LEAF_TINT),
            Surface::Grass => (variant(GRASS, 4), GRASS_TINT),
            Surface::Snow => (SNOW_SPRAY, WHITE),
            Surface::Mud => (variant(GRAVEL, 5), MUD_TINT),
            _ => (variant(GRAVEL, 5), WHITE),
        };
        if let WheelProjection::Sidewall(direction) = projection {
            self.sidewall_fan(
                position,
                normal,
                direction,
                wake.dot(direction),
                texture,
                color,
            );
            return;
        }
        for _ in 0..4 {
            self.spawn(
                position + side * rand::gen_range(0.025, 0.14) + jitter(0.065),
                wake + normal * rand::gen_range(1.2, 3.8) + jitter(1.5),
                texture,
                Motion::Bounce,
                color,
                rand::gen_range(0.022, 0.061),
                0.0,
                1.2,
            );
        }
    }

    #[cfg(test)]
    pub(super) fn sidewall_fan(
        &mut self,
        outlet: Vec3,
        normal: Vec3,
        direction: Vec3,
        speed: f32,
        texture: usize,
        color: Color,
    ) {
        let across = normal.cross(direction);
        for sector in 0..4 {
            let angle = (-42.0 + (sector as f32 + rand::gen_range(0.1, 0.9)) * 21.0).to_radians();
            let (sin, cos) = angle.sin_cos();
            let heading = direction * cos + across * sin;
            let velocity = heading * speed * rand::gen_range(0.65, 1.22)
                + normal * (rand::gen_range(2.4, 4.3) + speed * 0.13);
            self.spawn(
                outlet + across * rand::gen_range(-0.07, 0.07),
                velocity,
                texture,
                Motion::Bounce,
                color,
                rand::gen_range(0.035, 0.078),
                0.0,
                1.4,
            );
        }
    }

}
