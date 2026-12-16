use glam::*;
use serde::{Deserialize, Serialize};
use crate::drive::{
    damage::REF_MASS_KG,
    obstacles::{CarPose, NearbyObstacles, PanelObstacleHit},
    physics::Car,
    terrain::Terrain,
};
use super::{PanelCollisionEvent, PanelId, PanelStatus, PanelSystem, panel_box_corners};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub(crate) enum PanelMaterial {
    /// Stiff GRP/CFRP rally composite (RearWing): small elastic limit (Â±14Â°), rigid isometric fold/twist.
    Composite,
    /// Ductile PP/EPDM thermoplastic (FrontBumper, RearBumper): larger elastic limit (Â±22Â°), ductile twist.
    Polymer,
    /// Stamped sheet steel (DoorL, DoorR): very stiff, tiny elastic limit (Â±5Â°), crisp permanent metallic warp.
    SheetSteel,
}

/// Inextensible 3D elastoplastic rotation for damaged/loose panels.
/// Because every vertex is transformed by a unit quaternion around `pivot`,
/// `||p' - pivot|| == ||p - pivot||` is strictly preserved (zero chewing-gum stretching),
/// while `plastic_rot` can fold and twist freely in 3D without artificial caps.
#[derive(Clone, Copy, Debug)]
pub(in crate::drive) struct PanelFlex {
    pub surviving_left: bool,
    pub material: PanelMaterial,
    /// Total 3D bend/twist Euler angles (pitch X, yaw Y, roll Z) in radians.
    pub rot: Vec3,
    pub pivot: Vec3,
    pub x_min: f32,
    pub x_max: f32,
}

impl PanelFlex {
    pub fn apply_to_point(&self, p: Vec3) -> Vec3 {
        self.apply_to_point_and_normal(p, Vec3::Y).0
    }

    pub fn apply_to_point_and_normal(&self, p: Vec3, n: Vec3) -> (Vec3, Vec3) {
        let rel = p - self.pivot;
        if rel.length_squared() < 1e-10 {
            return (p, n);
        }
        let w = match self.material {
            PanelMaterial::Composite | PanelMaterial::SheetSteel => 1.0,
            PanelMaterial::Polymer => {
                let span = (self.x_max - self.x_min).max(0.1);
                let u = if self.surviving_left {
                    ((self.x_max - p.x) / span).clamp(0.0, 1.0)
                } else {
                    ((p.x - self.x_min) / span).clamp(0.0, 1.0)
                };
                0.60 + 0.40 * u
            }
        };
        let q = Quat::from_euler(
            EulerRot::YXZ,
            self.rot.y * w,
            self.rot.x * w,
            self.rot.z * w,
        );
        (self.pivot + q * rel, (q * n).normalize_or_zero())
    }
}


impl PanelSystem {
    pub(super) fn damage_single_mount(
        &mut self,
        pid: PanelId,
        e: f32,
        loose_j: f32,
        detach_j: f32,
        car_pose: CarPose,
        car_velocity: Vec3,
        side_sgn: f32,
    ) {
        let slot = &mut self.slots[pid.index()];
        if !slot.geom.present || slot.status == PanelStatus::Detached {
            return;
        }
        slot.mount_left = (slot.mount_left - e / loose_j).max(0.0);
        slot.mount_right = (slot.mount_right - e / detach_j).max(0.0);
        if slot.mount_right <= 0.0 {
            self.detach_panel(pid, car_pose, car_velocity, vec3(side_sgn * 2.5, 2.2, -1.5));
        } else if slot.mount_left <= 0.0 && slot.status == PanelStatus::Intact {
            slot.status = PanelStatus::LooseSide {
                surviving_left: side_sgn > 0.0,
            };
            slot.angular_vel += side_sgn * 3.5;
        }
    }

    pub(super) fn damage_dual_mount(
        &mut self,
        pid: PanelId,
        local_point: Vec3,
        e: f32,
        single_break_j: f32,
        both_break_j: f32,
        car_pose: CarPose,
        car_velocity: Vec3,
    ) {
        let slot = &mut self.slots[pid.index()];
        if !slot.geom.present || slot.status == PanelStatus::Detached {
            return;
        }
        // Evaluate 3D signed distance to each physical mount volume so a hit on one side
        // leaves the opposite mount 100% intact instead of weakening both sides.
        let d_left = slot.geom.mount_left_vol.signed_distance(local_point).max(0.0);
        let d_right = slot.geom.mount_right_vol.signed_distance(local_point).max(0.0);
        let raw_left = if d_left > 0.55 {
            0.0
        } else {
            (-d_left / 0.28).exp()
        };
        let raw_right = if d_right > 0.55 {
            0.0
        } else {
            (-d_right / 0.28).exp()
        };
        let (left_share, right_share) = if raw_left > 0.0 || raw_right > 0.0 {
            let peak = raw_left.max(raw_right).max(1e-4);
            let mut ls = raw_left / peak;
            let mut rs = raw_right / peak;
            // If a centered hit touches both equally, bias toward the weaker side so one
            // mount breaks first (LooseSide) while the surviving side stays intact.
            if (ls - rs).abs() < 0.15 {
                if slot.mount_left <= slot.mount_right {
                    rs *= 0.25;
                } else {
                    ls *= 0.25;
                }
            }
            (ls, rs)
        } else if local_point.x > 0.10 {
            (1.0, 0.0)
        } else if local_point.x < -0.10 {
            (0.0, 1.0)
        } else if slot.mount_left <= slot.mount_right {
            (0.90, 0.0)
        } else {
            (0.0, 0.90)
        };
        let was_intact = slot.status == PanelStatus::Intact;
        slot.mount_left = (slot.mount_left - (e * left_share) / single_break_j).max(0.0);
        slot.mount_right = (slot.mount_right - (e * right_share) / single_break_j).max(0.0);
        // Progressive guarantee: when intact and below catastrophic energy, never snap both
        // mounts in one hit â€” leave the stronger side intact (LooseSide) first.
        if was_intact && e < both_break_j && slot.mount_left <= 0.0 && slot.mount_right <= 0.0 {
            if left_share >= right_share {
                slot.mount_right = 0.55;
            } else {
                slot.mount_left = 0.55;
            }
        }
        if e >= both_break_j || (slot.mount_left <= 0.0 && slot.mount_right <= 0.0) {
            let kick_x = local_point.x.signum() * 1.6;
            self.detach_panel(pid, car_pose, car_velocity, vec3(kick_x, 3.2, -2.0));
        } else if slot.mount_left <= 0.0 {
            slot.status = PanelStatus::LooseSide {
                surviving_left: false,
            };
            let kick = (e / single_break_j).clamp(0.25, 2.0);
            let bend = vec3(0.14 * kick, 0.22 * kick, -0.20 * kick);
            slot.plastic_rot += bend;
            let residual_cap = if pid == PanelId::RearWing { 0.25 } else { 0.32 };
            slot.residual_rot = (slot.residual_rot + bend * 0.20).clamp_length_max(residual_cap);
            slot.elastic_rot_vel += vec3(1.6 * kick, 2.0 * kick, -2.2 * kick);
        } else if slot.mount_right <= 0.0 {
            slot.status = PanelStatus::LooseSide {
                surviving_left: true,
            };
            let kick = (e / single_break_j).clamp(0.25, 2.0);
            let bend = vec3(0.14 * kick, -0.22 * kick, 0.20 * kick);
            slot.plastic_rot += bend;
            let residual_cap = if pid == PanelId::RearWing { 0.25 } else { 0.32 };
            slot.residual_rot = (slot.residual_rot + bend * 0.20).clamp_length_max(residual_cap);
            slot.elastic_rot_vel += vec3(1.6 * kick, -2.0 * kick, 2.2 * kick);
        }
    }

    pub(super) fn damage_opening(
        &mut self,
        pid: PanelId,
        e: f32,
        unlatch_j: f32,
        detach_j: f32,
        car_pose: CarPose,
        car_velocity: Vec3,
    ) {
        let slot = &mut self.slots[pid.index()];
        if !slot.geom.present || slot.status == PanelStatus::Detached {
            return;
        }
        let was_intact = slot.status == PanelStatus::Intact;
        slot.mount_left = (slot.mount_left - e / unlatch_j).max(0.0);
        slot.mount_right = (slot.mount_right - e / detach_j).max(0.0);
        if was_intact && e < detach_j && slot.mount_right <= 0.0 {
            slot.mount_right = 0.30;
        }
        if slot.mount_right <= 0.0 {
            let kick = match pid {
                PanelId::Hood => vec3(0.4, 4.2, -2.5),
                PanelId::Tailgate => vec3(-0.3, 3.4, -3.0),
                PanelId::DoorL => vec3(3.2, 2.2, -1.0),
                PanelId::DoorR => vec3(-3.2, 2.2, -1.0),
                _ => vec3(0.0, 3.0, -1.0),
            };
            self.detach_panel(pid, car_pose, car_velocity, kick);
        } else if slot.mount_left <= 0.0 && slot.status == PanelStatus::Intact {
            slot.status = PanelStatus::Unlatched;
            slot.angular_vel += slot.geom.open_angle_rad.signum() * 2.2;
            if matches!(pid, PanelId::DoorL | PanelId::DoorR) {
                // Sheet-steel door hinge twist/droop from side impact.
                let kick = (e / unlatch_j).clamp(0.2, 1.5);
                let side = if pid == PanelId::DoorL { 1.0 } else { -1.0 };
                slot.plastic_rot += vec3(-0.04 * kick, 0.0, side * 0.03 * kick);
                slot.elastic_rot_vel += vec3(-0.6 * kick, 0.0, side * 0.5 * kick);
            }
        }
    }


    pub(super) fn resolve_open_panel_collision(
        &mut self,
        pid: PanelId,
        prev_angle: f32,
        car: &Car,
        car_pose: CarPose,
        car_vel3: Vec3,
        terrain: &Terrain,
        obstacles: Option<NearbyObstacles<'_>>,
        dt: f32,
    ) -> Option<PanelCollisionEvent> {
        let corners = self.panel_world_corners(pid, car_pose)?;
        let sweep = car_vel3 * dt;
        let mut hit = obstacles.and_then(|obs| obs.panel_box_hit(&corners, sweep));

        // Also check terrain penetration on the open panel's corners (banks / rollovers)
        if hit.is_none() {
            for &c in &corners {
                if let Some(ground) = terrain.ground(c.xz(), c.y + 0.5) {
                    if c.y < ground.height {
                        hit = Some(PanelObstacleHit {
                            point: c,
                            normal: ground.normal,
                            time: 0.0,
                        });
                        break;
                    }
                }
            }
        }

        let hit = hit?;
        let inv_rot = car_pose.rotation.inverse();
        let local_point = inv_rot * (hit.point - car_pose.position);
        let local_normal = (inv_rot * hit.normal).normalize_or_zero();
        let geom = self.slots[pid.index()].geom;
        let lever = local_point - geom.hinge_pivot;
        let lever_len = lever.length().max(0.25);
        let tau = lever.cross(local_normal).dot(geom.hinge_axis);
        let open_dir = geom.open_angle_rad.signum();

        // World velocity of the struck point on the panel
        let r_world = hit.point - car_pose.position;
        let car_omega = car.angular_speed;
        let panel_omega_world = car_pose.rotation * (geom.hinge_axis * self.slots[pid.index()].angular_vel);
        let r_hinge_world = car_pose.rotation * lever;
        let v_point = car_vel3 + car_omega.cross(r_world) + panel_omega_world.cross(r_hinge_world);
        let v_approach = (-v_point.dot(hit.normal)).max(0.0);

        let eff_mass = 28.0_f32;
        let energy_j = (0.5 * eff_mass * v_approach * v_approach).min(45_000.0);
        let pushes_closed = tau * open_dir < 0.0;

        if pushes_closed {
            // Obstacle pushes the open panel toward closing (e.g. driving forward with open door into a tree):
            // Iteratively fold the panel back out of penetration so it never clips through the tree!
            let step_dir = -open_dir;
            for _ in 0..8 {
                let next_a = self.slots[pid.index()].angle + step_dir * 0.06;
                if next_a * open_dir <= 0.0 {
                    self.slots[pid.index()].angle = 0.0;
                    break;
                }
                self.slots[pid.index()].angle = next_a;
                let Some(obs) = obstacles else {
                    break;
                };
                if let Some(test_corners) = self.panel_world_corners(pid, car_pose) {
                    if obs.panel_box_hit(&test_corners, Vec3::ZERO).is_none() {
                        break;
                    }
                }
            }
            let close_omega = (v_approach / lever_len).clamp(2.5, 16.0);
            self.slots[pid.index()].angular_vel = step_dir * close_omega;
            if v_approach > 1.2 {
                self.slots[pid.index()].open_requested = false;
            }
        } else {
            // Obstacle pushes the panel further open / snags it (e.g. opening next to a tree or reversing into a tree)
            if v_approach < 1.5 && self.slots[pid.index()].status == PanelStatus::Intact {
                // Gently stop opening right against the obstacle!
                self.slots[pid.index()].angle = prev_angle;
                self.slots[pid.index()].angular_vel = 0.0;
            } else {
                // Hard snag against hinge stop: hyper-extend or rip the panel clean off!
                let slot = &mut self.slots[pid.index()];
                slot.status = PanelStatus::Unlatched;
                slot.open_requested = false;
                slot.mount_right = (slot.mount_right - energy_j / 3_500.0).max(0.0);
                if slot.mount_right <= 0.0 {
                    let kick = inv_rot * (hit.normal * (2.5 + v_approach * 0.35) + Vec3::Y * 1.8);
                    self.detach_panel(pid, car_pose, car_vel3, kick);
                } else {
                    let hyper = (slot.angle + open_dir * 0.12).clamp(-1.85, 1.85);
                    slot.angle = hyper;
                    slot.angular_vel = open_dir * (v_approach / lever_len).clamp(1.5, 10.0);
                }
            }
        }

        if v_approach <= 0.6 || self.slots[pid.index()].hit_cooldown > 0.0 {
            return None;
        }
        self.slots[pid.index()].hit_cooldown = 0.08;
        let car_mass = REF_MASS_KG;
        let impulse_scale = (eff_mass / car_mass).clamp(0.01, 0.08);
        let car_dv = hit.normal * (v_approach * impulse_scale * 1.4);
        let car_dyaw = ((r_world.z * car_dv.x - r_world.x * car_dv.z) * 0.45).clamp(-0.6, 0.6);

        Some(PanelCollisionEvent {
            local_point,
            local_normal,
            world_point: hit.point,
            world_normal: hit.normal,
            energy_j,
            audio_strength: v_approach.clamp(0.8, 12.0),
            car_dv_xz: car_dv.xz(),
            car_dyaw,
            is_scrape: false,
        })
    }

    pub(super) fn resolve_loose_panel_collision(
        &mut self,
        pid: PanelId,
        car_pose: CarPose,
        car_vel3: Vec3,
        terrain: &Terrain,
        obstacles: Option<NearbyObstacles<'_>>,
        dt: f32,
    ) -> Option<PanelCollisionEvent> {
        let PanelStatus::LooseSide { surviving_left } = self.slots[pid.index()].status else {
            return None;
        };
        let geom = self.slots[pid.index()].geom;
        let corners = if let Some((flex, parent_mat)) = self.panel_flex(pid) {
            panel_box_corners(geom.min, geom.max, |c| {
                let mut p = flex.apply_to_point(c);
                if let Some(pmat) = parent_mat {
                    p = pmat.transform_point3(p);
                }
                car_pose.position + car_pose.rotation * p
            })
        } else {
            self.panel_world_corners(pid, car_pose)?
        };

        let inv_rot = car_pose.rotation.inverse();
        let speed = car_vel3.length();
        let drop_sgn = if surviving_left { 1.0 } else { -1.0 };

        // 1. Ground collision: keep hanging bumpers/wing/mirrors from sinking through the road,
        // bouncing them upward and emitting sparks when dragging at speed!
        let mut deepest = 0.0_f32;
        let mut ground_pt = Vec3::ZERO;
        let mut ground_n = Vec3::Y;
        for &c in &corners {
            if let Some(ground) = terrain.ground(c.xz(), c.y + 0.5) {
                let depth = ground.height + 0.015 - c.y;
                if depth > deepest {
                    deepest = depth;
                    ground_pt = c.with_y(ground.height);
                    ground_n = ground.normal;
                }
            }
        }
        if deepest > 0.0 {
            let slot = &mut self.slots[pid.index()];
            let span = (geom.max.x - geom.min.x).max(0.25);
            let lift_rad = (deepest / span).clamp(0.0, 0.35);
            if pid.is_dual_mount() {
                // Push broken tip upward out of the ground.
                slot.elastic_rot.z -= drop_sgn * lift_rad;
                if slot.elastic_rot_vel.z * drop_sgn > 0.0 {
                    slot.elastic_rot_vel.z *= -0.35;
                }
                slot.plastic_rot.z -= drop_sgn * lift_rad * 0.35;
            } else {
                let m_drop = if surviving_left { -1.0 } else { 1.0 };
                slot.angle -= m_drop * lift_rad;
                if slot.angular_vel * m_drop > 0.0 {
                    slot.angular_vel *= -0.35;
                }
            }
            if speed > 2.5 && slot.hit_cooldown <= 0.0 {
                slot.hit_cooldown = 0.055;
                return Some(PanelCollisionEvent {
                    local_point: inv_rot * (ground_pt - car_pose.position),
                    local_normal: inv_rot * ground_n,
                    world_point: ground_pt,
                    world_normal: ground_n,
                    energy_j: 0.0,
                    audio_strength: (speed * 0.08).clamp(0.35, 1.8),
                    car_dv_xz: Vec2::ZERO,
                    car_dyaw: 0.0,
                    is_scrape: true,
                });
            }
            return None;
        }

        // 2. Scenery obstacle collision (trees, poles, walls) for hanging panels.
        if self.slots[pid.index()].hit_cooldown > 0.0 {
            return None;
        }
        let hit = obstacles.and_then(|obs| obs.panel_box_hit(&corners, car_vel3 * dt))?;
        let local_point = inv_rot * (hit.point - car_pose.position);
        let local_normal = (inv_rot * hit.normal).normalize_or_zero();
        let slot = &mut self.slots[pid.index()];
        slot.hit_cooldown = 0.09;
        let kick = (speed / 12.0).clamp(0.3, 1.8);
        if pid.is_dual_mount() {
            let bend = vec3(
                local_normal.z * 0.18 * kick,
                -drop_sgn * 0.28 * kick,
                drop_sgn * 0.14 * kick,
            );
            slot.plastic_rot += bend;
            let residual_cap = if pid == PanelId::RearWing { 0.25 } else { 0.32 };
            slot.residual_rot = (slot.residual_rot + bend * 0.20).clamp_length_max(residual_cap);
            slot.elastic_rot_vel += bend * 6.0;
            let surviving = if surviving_left {
                &mut slot.mount_left
            } else {
                &mut slot.mount_right
            };
            *surviving = (*surviving - 0.18 * kick).max(0.0);
        } else {
            slot.angular_vel += (if surviving_left { 3.0 } else { -3.0 }) * kick;
            slot.mount_right = (slot.mount_right - 0.25 * kick).max(0.0);
        }
        Some(PanelCollisionEvent {
            local_point,
            local_normal,
            world_point: hit.point,
            world_normal: hit.normal,
            energy_j: 0.0,
            audio_strength: (speed * 0.22).clamp(0.5, 4.0),
            car_dv_xz: Vec2::ZERO,
            car_dyaw: 0.0,
            is_scrape: true,
        })
    }

    pub(super) fn enforce_loose_body_collision(
        &mut self,
        pid: PanelId,
        car_pose: CarPose,
    ) -> Option<PanelCollisionEvent> {
        let PanelStatus::LooseSide { surviving_left } = self.slots[pid.index()].status else {
            return None;
        };
        let drop_sgn = if surviving_left { 1.0 } else { -1.0 };
        let mut inward_vel = 0.0_f32;
        let mut local_normal = Vec3::Y;
        let mut contact_local: Option<Vec3> = None;

        if pid.is_dual_mount() {
            let geom = self.slots[pid.index()].geom;
            let pivot = if surviving_left {
                geom.mount_left
            } else {
                geom.mount_right
            };
            let body_min = self.body_min;
            let body_max = self.body_max;

            // Iteratively test the actual 8 flexed 3D corners of the panel against the car body
            // and push the panel outward until no corner on the broken end clips into the car.
            for _ in 0..16 {
                let Some((flex, _)) = self.panel_flex(pid) else {
                    break;
                };
                let corners = panel_box_corners(geom.min, geom.max, |c| flex.apply_to_point(c));
                let mut pen_y = 0.0_f32;
                let mut pen_z = 0.0_f32;
                let mut deepest_corner = None;
                let mut deepest_pen = 0.0_f32;
                for c in corners {
                    // Ignore corners on the intact surviving-mount side (e.g. RearWing endplate
                    // directly below mount_right/mount_left).
                    if (c.x - pivot.x).abs() < 0.22 {
                        continue;
                    }
                    match pid {
                        PanelId::RearWing => {
                            // Tailgate/taillights are directly below (geom.min.y), rear window/roof is forward (geom.max.z).
                            let dy = (geom.min.y - 0.015) - c.y;
                            if dy > pen_y {
                                pen_y = dy;
                            }
                            let dz = c.z - (geom.max.z + 0.015);
                            if dz > pen_z {
                                pen_z = dz;
                            }
                            let p = dy.max(dz);
                            if p > deepest_pen {
                                deepest_pen = p;
                                deepest_corner = Some(c);
                            }
                        }
                        PanelId::RearBumper => {
                            let mut p = 0.0_f32;
                            if c.z > geom.max.z + 0.015
                                && c.y > body_min.y
                                && c.x.abs() < body_max.x + 0.02
                            {
                                let dz = c.z - (geom.max.z + 0.015);
                                pen_z = pen_z.max(dz);
                                p = p.max(dz);
                            }
                            if c.y > geom.max.y + 0.015 && c.x.abs() < body_max.x + 0.02 {
                                let dy = c.y - (geom.max.y + 0.015);
                                pen_y = pen_y.max(dy);
                                p = p.max(dy);
                            }
                            if p > deepest_pen {
                                deepest_pen = p;
                                deepest_corner = Some(c);
                            }
                        }
                        PanelId::FrontBumper => {
                            let mut p = 0.0_f32;
                            if c.z < geom.min.z - 0.015
                                && c.y > body_min.y
                                && c.x.abs() < body_max.x + 0.02
                            {
                                let dz = (geom.min.z - 0.015) - c.z;
                                pen_z = pen_z.max(dz);
                                p = p.max(dz);
                            }
                            if c.y > geom.max.y + 0.015 && c.x.abs() < body_max.x + 0.02 {
                                let dy = c.y - (geom.max.y + 0.015);
                                pen_y = pen_y.max(dy);
                                p = p.max(dy);
                            }
                            if p > deepest_pen {
                                deepest_pen = p;
                                deepest_corner = Some(c);
                            }
                        }
                        _ => {}
                    }
                }
                if pen_y <= 0.0 && pen_z <= 0.0 {
                    break;
                }
                if contact_local.is_none() {
                    contact_local = deepest_corner;
                }
                let slot = &mut self.slots[pid.index()];
                let step_rad = 0.06_f32;
                match pid {
                    PanelId::RearWing => {
                        if pen_y > 0.0 {
                            inward_vel = inward_vel.max((slot.elastic_rot_vel.z * drop_sgn).max(0.0));
                            // Lift broken wing end upward off the tailgate (-drop_sgn in Z).
                            slot.elastic_rot.z -= drop_sgn * step_rad;
                            if slot.plastic_rot.z * drop_sgn > 0.0 {
                                slot.plastic_rot.z -= drop_sgn * step_rad;
                            }
                            if slot.residual_rot.z * drop_sgn > 0.0 {
                                slot.residual_rot.z -= drop_sgn * step_rad;
                            }
                            if slot.elastic_rot_vel.z * drop_sgn > 0.0 {
                                slot.elastic_rot_vel.z *= -0.30;
                            }
                            local_normal = Vec3::Y;
                        }
                        if pen_z > 0.0 {
                            inward_vel = inward_vel
                                .max(slot.elastic_rot_vel.x.max(0.0))
                                .max((slot.elastic_rot_vel.y * drop_sgn).max(0.0));
                            // Push wing backward off rear window (-X pitch, -drop_sgn Y yaw).
                            slot.elastic_rot.x -= step_rad;
                            if slot.plastic_rot.x > 0.0 {
                                slot.plastic_rot.x = (slot.plastic_rot.x - step_rad).max(0.0);
                            }
                            if slot.residual_rot.x > 0.0 {
                                slot.residual_rot.x = (slot.residual_rot.x - step_rad).max(0.0);
                            }
                            if slot.elastic_rot_vel.x > 0.0 {
                                slot.elastic_rot_vel.x *= -0.30;
                            }
                            slot.elastic_rot.y -= drop_sgn * step_rad * 0.8;
                            if slot.plastic_rot.y * drop_sgn > 0.0 {
                                slot.plastic_rot.y -= drop_sgn * step_rad * 0.8;
                            }
                            if slot.residual_rot.y * drop_sgn > 0.0 {
                                slot.residual_rot.y -= drop_sgn * step_rad * 0.8;
                            }
                            if slot.elastic_rot_vel.y * drop_sgn > 0.0 {
                                slot.elastic_rot_vel.y *= -0.30;
                            }
                            local_normal = Vec3::Z;
                        }
                    }
                    PanelId::RearBumper => {
                        inward_vel = inward_vel
                            .max((slot.elastic_rot_vel.y * drop_sgn).max(0.0))
                            .max((-slot.elastic_rot_vel.z * drop_sgn).max(0.0));
                        // Swing rear bumper backward (-drop_sgn in Y) and downward (+drop_sgn in Z).
                        slot.elastic_rot.y -= drop_sgn * step_rad;
                        if slot.plastic_rot.y * drop_sgn > 0.0 {
                            slot.plastic_rot.y -= drop_sgn * step_rad;
                        }
                        if slot.residual_rot.y * drop_sgn > 0.0 {
                            slot.residual_rot.y -= drop_sgn * step_rad;
                        }
                        if slot.elastic_rot_vel.y * drop_sgn > 0.0 {
                            slot.elastic_rot_vel.y *= -0.30;
                        }
                        slot.elastic_rot.z += drop_sgn * step_rad * 0.5;
                        if slot.elastic_rot_vel.z * drop_sgn < 0.0 {
                            slot.elastic_rot_vel.z *= -0.30;
                        }
                        local_normal = Vec3::Z;
                    }
                    PanelId::FrontBumper => {
                        inward_vel = inward_vel
                            .max((-slot.elastic_rot_vel.y * drop_sgn).max(0.0))
                            .max((-slot.elastic_rot_vel.z * drop_sgn).max(0.0));
                        // Swing front bumper forward (+drop_sgn in Y) and downward (+drop_sgn in Z).
                        slot.elastic_rot.y += drop_sgn * step_rad;
                        if slot.plastic_rot.y * drop_sgn < 0.0 {
                            slot.plastic_rot.y += drop_sgn * step_rad;
                        }
                        if slot.residual_rot.y * drop_sgn < 0.0 {
                            slot.residual_rot.y += drop_sgn * step_rad;
                        }
                        if slot.elastic_rot_vel.y * drop_sgn < 0.0 {
                            slot.elastic_rot_vel.y *= -0.30;
                        }
                        slot.elastic_rot.z += drop_sgn * step_rad * 0.5;
                        if slot.elastic_rot_vel.z * drop_sgn < 0.0 {
                            slot.elastic_rot_vel.z *= -0.30;
                        }
                        local_normal = Vec3::NEG_Z;
                    }
                    _ => break,
                }
                let total = slot.plastic_rot + slot.elastic_rot;
                if pid == PanelId::RearWing {
                    // Prevent RearWing from ratcheting straight up into the air (max ~16 deg upward).
                    let max_up = 0.28_f32;
                    if -drop_sgn * total.z > max_up {
                        let clamped_z = -drop_sgn * max_up;
                        slot.elastic_rot.z = clamped_z - slot.plastic_rot.z;
                        if -drop_sgn * slot.elastic_rot_vel.z > 0.0 {
                            slot.elastic_rot_vel.z = 0.0;
                        }
                    }
                }
                let total = slot.plastic_rot + slot.elastic_rot;
                slot.angle = total.z;
                slot.secondary_angle = total.x;
            }
        } else {
            // Mirror: prevent swinging inward into the door/window.
            let slot = &mut self.slots[pid.index()];
            let m_drop = if surviving_left { -1.0 } else { 1.0 };
            if m_drop * slot.angle < -0.05 {
                inward_vel = (-m_drop * slot.angular_vel).max(0.0);
                slot.angle = -0.05 * m_drop;
                if m_drop * slot.angular_vel < 0.0 {
                    slot.angular_vel *= -0.28;
                }
                local_normal = if pid == PanelId::MirrorL {
                    Vec3::NEG_X
                } else {
                    Vec3::X
                };
                contact_local = Some((slot.geom.min + slot.geom.max) * 0.5);
            }
        }

        let slot = &mut self.slots[pid.index()];
        // Only emit impact/sparks on a genuine hard inward strike, at the actual flexed contact corner.
        if inward_vel > 2.5 && slot.hit_cooldown <= 0.0 {
            if let Some(local_point) = contact_local {
                slot.hit_cooldown = 0.12;
                let world_point = car_pose.position + car_pose.rotation * local_point;
                let world_normal = (car_pose.rotation * local_normal).normalize_or_zero();
                let strength = (inward_vel * 0.45).clamp(0.8, 4.5);
                return Some(PanelCollisionEvent {
                    local_point,
                    local_normal,
                    world_point,
                    world_normal,
                    energy_j: (strength * 900.0).min(4_500.0),
                    audio_strength: strength,
                    car_dv_xz: Vec2::ZERO,
                    car_dyaw: 0.0,
                    is_scrape: pid != PanelId::RearWing,
                });
            }
        }
        None
    }


    pub fn panel_flex(&self, pid: PanelId) -> Option<(PanelFlex, Option<Mat4>)> {
        let slot = &self.slots[pid.index()];
        if !slot.geom.present || slot.status == PanelStatus::Detached {
            return None;
        }
        if pid.is_dual_mount() {
            let PanelStatus::LooseSide { surviving_left } = slot.status else {
                return None;
            };
            let pivot = if surviving_left {
                slot.geom.mount_left
            } else {
                slot.geom.mount_right
            };
            let flex = PanelFlex {
                surviving_left,
                material: if pid == PanelId::RearWing {
                    PanelMaterial::Composite
                } else {
                    PanelMaterial::Polymer
                },
                rot: slot.plastic_rot + slot.elastic_rot,
                pivot,
                x_min: slot.geom.min.x,
                x_max: slot.geom.max.x,
            };
            let parent = if pid == PanelId::RearWing {
                self.local_matrix(PanelId::Tailgate)
            } else {
                None
            };
            Some((flex, parent))
        } else if matches!(pid, PanelId::DoorL | PanelId::DoorR) {
            let total_rot = slot.plastic_rot + slot.elastic_rot;
            if slot.status != PanelStatus::Unlatched && total_rot.length_squared() < 1e-6 {
                return None;
            }
            let flex = PanelFlex {
                surviving_left: pid == PanelId::DoorL,
                material: PanelMaterial::SheetSteel,
                rot: total_rot,
                pivot: slot.geom.hinge_pivot,
                x_min: slot.geom.min.x,
                x_max: slot.geom.max.x,
            };
            Some((flex, self.local_matrix(pid)))
        } else {
            None
        }
    }

}
