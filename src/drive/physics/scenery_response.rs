use glam::*;

use super::{Car, STEP};
use crate::drive::{
    convex::ContactManifoldPoint,
    obstacles::{CarCollider, NearbyObstacles, SceneryBroadphase},
    suspension::{Axles, ChassisSpec},
};

pub(super) const CONTACT_CLEARANCE: f32 = 0.0005;
const SCENERY_FRICTION: f32 = 0.35;
const MAX_SUBSTEP_DISP: f32 = 0.035;
const MAX_SUBSTEPS: usize = 24;
const PGS_VELOCITY_ITERS: usize = 10;
const PGS_POSITION_ITERS: usize = 6;
const MAX_POSITION_OUTER_PASSES: usize = 3;
const MAX_TICK_POS_CORRECTION: f32 = 0.30;
const MAX_PASS_ROT_CORRECTION_RAD: f32 = 0.06;
const MAX_MANIFOLD_CONTACTS: usize = 16;

#[derive(Clone, Copy)]
struct ActiveContact {
    point: Vec3,
    arm: Vec3,
    normal: Vec3,
    initial_approach: f32,
    initial_tangent_speed: f32,
    normal_impulse: f32,
    friction_impulse: Vec3,
}

impl Car {
    pub(super) fn advance_pose_with_obstacles(
        &mut self,
        obstacles: NearbyObstacles<'_>,
        collider: &CarCollider,
        axles: Axles,
        mid_spin: Vec3,
        staged: bool,
    ) {
        let com_local = axles.center_of_mass;
        let hull_radius = collider.hull_radius();

        let integrate_free = |car: &mut Car, spin: Vec3, dt: f32| {
            let lin_vel = if staged {
                vec3(0.0, car.velocity.y, 0.0)
            } else {
                car.velocity
            };
            let rot0 = car.rotation();
            let com0 = car.position + rot0 * com_local;
            let rot1 = (rot0 * Quat::from_scaled_axis(spin * dt)).normalize();
            let com1 = com0 + lin_vel * dt;
            car.position = com1 - rot1 * com_local;
            car.set_rotation(rot1);
        };

        // Fast path: no rigid hull (synthetic wheel-only/empty collider).
        if collider.rigid_hulls().is_empty() {
            integrate_free(self, mid_spin, STEP);
            self.scenery_hits = 0;
            self.scenery_blocked_pose = false;
            return;
        }

        // Tight swept AABB from the actual oriented convex hull bounds.
        let lin_disp = if staged {
            vec3(0.0, self.velocity.y * STEP, 0.0)
        } else {
            self.velocity * STEP
        };
        let max_ang = self.angular_speed.length().max(mid_spin.length());
        let rot_pad = hull_radius * max_ang * STEP + 0.04;
        let (h_min, h_max) = collider.hull_world_bounds(self.position, self.rotation());
        let query_min = h_min.min(h_min + lin_disp) - Vec3::splat(rot_pad);
        let query_max = h_max.max(h_max + lin_disp) + Vec3::splat(rot_pad);
        let mut scratch = collider.solver_scratch();
        let scratch = &mut *scratch;
        obstacles.query_broadphase(query_min, query_max, &mut scratch.broadphase);

        // Fast path in open space: zero substep overhead, identical free motion.
        if scratch.broadphase.trunks.is_empty() && scratch.broadphase.faces.is_empty() {
            integrate_free(self, mid_spin, STEP);
            self.scenery_hits = 0;
            self.scenery_blocked_pose = false;
            return;
        }

        // Adaptive substepping so no corner of the convex volume moves more than ~3.5 cm per substep.
        let max_disp = lin_disp.length() + hull_radius * max_ang * STEP;
        let sub_steps = ((max_disp / MAX_SUBSTEP_DISP).ceil() as usize).clamp(1, MAX_SUBSTEPS);
        let sub_dt = STEP / sub_steps as f32;

        scratch.contacts.clear();
        scratch.distinct_normals.clear();
        let mut total_pos_correction = 0.0_f32;
        let mut had_contact = false;

        for _ in 0..sub_steps {
            // 1. Coupled 6-DOF integration (CoM translation + body-frame rotation).
            let spin = if had_contact {
                self.angular_speed
            } else {
                mid_spin
            };
            integrate_free(self, spin, sub_dt);

            // 2. Collect full multi-contact manifold against solid cylinders and fixed triangles.
            obstacles.collect_contacts(
                collider,
                self.pose(),
                &scratch.broadphase,
                &mut scratch.contacts,
            );
            if scratch.contacts.is_empty() {
                continue;
            }
            had_contact = true;

            for c in &scratch.contacts {
                if scratch
                    .distinct_normals
                    .iter()
                    .all(|&n| n.dot(c.normal) <= 0.90)
                {
                    scratch.distinct_normals.push(c.normal);
                }
            }

            // 3. Coupled 6-DOF PGS velocity solver (inelastic normal + Coulomb friction).
            self.solve_manifold_velocities(&scratch.contacts, axles.chassis, com_local, staged);

            // 4. Split-impulse positional projection (never injects rebound velocity).
            self.project_manifold_positions(
                obstacles,
                collider,
                &scratch.broadphase,
                &mut scratch.contacts,
                axles.chassis,
                com_local,
                staged,
                &mut total_pos_correction,
            );
        }

        self.scenery_hits = scratch.distinct_normals.len().min(u8::MAX as usize) as u8;
        self.scenery_blocked_pose = if had_contact {
            obstacles.overlaps_broadphase(collider, self.pose(), &scratch.broadphase)
        } else {
            false
        };
    }

    fn solve_manifold_velocities(
        &mut self,
        contacts: &[ContactManifoldPoint],
        chassis: ChassisSpec,
        com_local: Vec3,
        staged: bool,
    ) {
        if contacts.is_empty() {
            return;
        }
        let rotation = self.rotation();
        let com = self.position + rotation * com_local;
        let mut velocity = self.velocity;
        let mut omega = rotation * self.angular_speed;

        let mut active: [ActiveContact; MAX_MANIFOLD_CONTACTS] = [ActiveContact {
            point: Vec3::ZERO,
            arm: Vec3::ZERO,
            normal: Vec3::Y,
            initial_approach: 0.0,
            initial_tangent_speed: 0.0,
            normal_impulse: 0.0,
            friction_impulse: Vec3::ZERO,
        }; MAX_MANIFOLD_CONTACTS];
        let count = contacts.len().min(MAX_MANIFOLD_CONTACTS);
        for (slot, c) in active[..count].iter_mut().zip(contacts.iter()) {
            let arm = c.point - com;
            let rel_v = velocity + omega.cross(arm);
            let vn = rel_v.dot(c.normal);
            let tangent = rel_v - c.normal * vn;
            *slot = ActiveContact {
                point: c.point,
                arm,
                normal: c.normal,
                initial_approach: (-vn).max(0.0),
                initial_tangent_speed: tangent.length(),
                normal_impulse: 0.0,
                friction_impulse: Vec3::ZERO,
            };
        }

        for _ in 0..PGS_VELOCITY_ITERS {
            for c in &mut active[..count] {
                let vn = (velocity + omega.cross(c.arm)).dot(c.normal);
                let inv_m_n = chassis.inverse_mass_at(rotation, c.arm, c.normal);
                if inv_m_n > 1e-12 {
                    let next_jn = (c.normal_impulse - vn / inv_m_n).max(0.0);
                    let delta_n = c.normal * (next_jn - c.normal_impulse);
                    c.normal_impulse = next_jn;
                    velocity += chassis.inverse_mass(rotation, delta_n);
                    omega += chassis.inverse_inertia(rotation, c.arm.cross(delta_n));
                }

                let speed = velocity + omega.cross(c.arm);
                let tangent = speed - c.normal * speed.dot(c.normal);
                let dir = tangent.normalize_or_zero();
                if dir != Vec3::ZERO {
                    let inv_m_t = chassis.inverse_mass_at(rotation, c.arm, dir);
                    if inv_m_t > 1e-12 {
                        let mut next_f = c.friction_impulse - tangent / inv_m_t;
                        next_f = next_f.clamp_length_max(SCENERY_FRICTION * c.normal_impulse);
                        let delta_f = next_f - c.friction_impulse;
                        c.friction_impulse = next_f;
                        velocity += chassis.inverse_mass(rotation, delta_f);
                        omega += chassis.inverse_inertia(rotation, c.arm.cross(delta_f));
                    }
                }
            }
        }

        self.velocity = velocity;
        self.angular_speed = rotation.conjugate() * omega;

        if staged {
            return;
        }

        // Aggregate exact dissipated energy across active manifold contacts for damage/audio/FFB.
        let mut total_jn = 0.0_f32;
        let mut total_normal_energy_j = 0.0_f32;
        let mut total_friction_energy_j = 0.0_f32;
        let mut weighted_point = Vec3::ZERO;
        let mut weighted_normal = Vec3::ZERO;
        let mut weighted_approach = 0.0_f32;
        let mut weighted_vt = 0.0_f32;
        for c in &active[..count] {
            if c.normal_impulse <= 0.0 {
                continue;
            }
            total_jn += c.normal_impulse;
            total_normal_energy_j += 0.5 * c.normal_impulse * c.initial_approach;
            total_friction_energy_j += c.friction_impulse.length() * c.initial_tangent_speed;
            weighted_point += c.point * c.normal_impulse;
            weighted_normal += c.normal * c.normal_impulse;
            weighted_approach += c.initial_approach * c.normal_impulse;
            weighted_vt += c.initial_tangent_speed * c.normal_impulse;
        }
        if total_jn > 1e-6 {
            let avg_point = weighted_point / total_jn;
            let avg_normal = weighted_normal.normalize_or_zero();
            let avg_approach = weighted_approach / total_jn;
            let avg_vt = weighted_vt / total_jn;
            let local_x = (rotation.conjugate() * (avg_point - com)).x;
            let shock = chassis.inverse_mass(rotation, avg_normal * total_jn).length();
            if avg_vt > avg_approach * 2.5 && shock < 2.7 {
                self.impacts.scrape.record_with_energy(
                    shock,
                    total_normal_energy_j + 0.35 * total_friction_energy_j,
                    local_x,
                    avg_point,
                    avg_normal,
                );
            } else {
                self.impacts.scenery.record_with_energy(
                    shock,
                    total_normal_energy_j + 0.20 * total_friction_energy_j,
                    local_x,
                    avg_point,
                    avg_normal,
                );
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn project_manifold_positions(
        &mut self,
        obstacles: NearbyObstacles<'_>,
        collider: &CarCollider,
        broadphase: &SceneryBroadphase,
        contacts: &mut Vec<ContactManifoldPoint>,
        chassis: ChassisSpec,
        com_local: Vec3,
        staged: bool,
        total_pos_correction: &mut f32,
    ) {
        for pass in 0..MAX_POSITION_OUTER_PASSES {
            if pass > 0 {
                obstacles.collect_contacts(collider, self.pose(), broadphase, contacts);
                if contacts.is_empty()
                    || contacts.iter().all(|c| c.depth <= 1e-4)
                {
                    break;
                }
            }
            let remaining_budget = (MAX_TICK_POS_CORRECTION - *total_pos_correction).max(0.0);
            if remaining_budget <= 1e-5 {
                break;
            }
            let count = contacts.len().min(MAX_MANIFOLD_CONTACTS);
            let cur_rot = self.rotation();
            let cur_com = self.position + cur_rot * com_local;
            let mut lambdas = [0.0_f32; MAX_MANIFOLD_CONTACTS];
            let mut dp = Vec3::ZERO;
            let mut dtheta = Vec3::ZERO;

            for _ in 0..PGS_POSITION_ITERS {
                if pass < 2 {
                    // Pure translational split-impulse on passes 0 & 1 prevents unwanted roll/yaw
                    // tip-outs during grazing wall slides and deep linear depenetrations.
                    for (i, c) in contacts[..count].iter().enumerate() {
                        let sep = dp.dot(c.normal);
                        let err = (c.depth + CONTACT_CLEARANCE) - sep;
                        let next_l = (lambdas[i] + err).max(0.0);
                        let dl = next_l - lambdas[i];
                        lambdas[i] = next_l;
                        dp += c.normal * dl;
                    }
                } else {
                    // Final 6-DOF fallback pass only runs when a residual pinch persists.
                    for (i, c) in contacts[..count].iter().enumerate() {
                        let arm = c.point - cur_com;
                        let sep = (dp + dtheta.cross(arm)).dot(c.normal);
                        let err = (c.depth + CONTACT_CLEARANCE) - sep;
                        let inv_m_n = chassis.inverse_mass_at(cur_rot, arm, c.normal);
                        if inv_m_n <= 1e-12 {
                            continue;
                        }
                        let next_l = (lambdas[i] + err / inv_m_n).max(0.0);
                        let dl = next_l - lambdas[i];
                        lambdas[i] = next_l;
                        let pseudo = c.normal * dl;
                        dp += chassis.inverse_mass(cur_rot, pseudo);
                        dtheta += chassis.inverse_inertia(cur_rot, arm.cross(pseudo));
                    }
                }
            }

            if staged {
                dp.x = 0.0;
                dp.z = 0.0;
            }
            let dp_len = dp.length();
            if dp_len > remaining_budget {
                let scale = remaining_budget / dp_len;
                dp *= scale;
                dtheta *= scale;
            }
            let dtheta_len = dtheta.length();
            if dtheta_len > MAX_PASS_ROT_CORRECTION_RAD {
                dtheta *= MAX_PASS_ROT_CORRECTION_RAD / dtheta_len;
            }
            if dp.length_squared() <= 1e-12 && dtheta.length_squared() <= 1e-12 {
                break;
            }
            let new_rot = (Quat::from_scaled_axis(dtheta) * cur_rot).normalize();
            let new_com = cur_com + dp;
            self.position = new_com - new_rot * com_local;
            self.set_rotation(new_rot);
            *total_pos_correction += dp.length();
        }
    }

    #[cfg(test)]
    pub(super) fn resolve_static_scenery_overlap(
        &mut self,
        obstacles: NearbyObstacles<'_>,
        collider: &CarCollider,
        axles: Axles,
    ) -> bool {
        let pad = Vec3::splat(collider.hull_radius() + 0.25);
        let mut broadphase = SceneryBroadphase::default();
        obstacles.query_broadphase(self.position - pad, self.position + pad, &mut broadphase);
        let mut contacts = Vec::with_capacity(MAX_MANIFOLD_CONTACTS);
        obstacles.collect_contacts(collider, self.pose(), &broadphase, &mut contacts);
        if contacts.is_empty() {
            self.scenery_blocked_pose = false;
            return false;
        }
        self.scenery_hits = 1;
        self.solve_manifold_velocities(&contacts, axles.chassis, axles.center_of_mass, false);
        let mut total_pos_correction = 0.0_f32;
        self.project_manifold_positions(
            obstacles,
            collider,
            &broadphase,
            &mut contacts,
            axles.chassis,
            axles.center_of_mass,
            false,
            &mut total_pos_correction,
        );
        self.scenery_blocked_pose = obstacles.overlaps(collider, self.pose());
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drive::{
        obstacles::{BillboardBasis, Obstacles, PartMount},
        terrain::{ASPHALT, Ground},
    };

    #[test]
    fn high_yaw_rate_grazing_wall_triggers_rotational_sweep_impulse() {
        let mut obstacles = Obstacles::default();
        // Vertical wall at x = 0.85, facing -X (normal = -X).
        let wall = [
            vec3(0.85, -1.0, -10.0),
            vec3(0.85, 3.0, -10.0),
            vec3(0.85, 3.0, 10.0),
        ];
        let wall2 = [
            vec3(0.85, -1.0, -10.0),
            vec3(0.85, 3.0, 10.0),
            vec3(0.85, -1.0, 10.0),
        ];
        obstacles.insert(wall, None);
        obstacles.insert(wall2, None);

        let corners = [
            vec3(-0.8, 0.0, -1.8),
            vec3(0.8, 0.0, -1.8),
            vec3(0.8, 0.0, 1.8),
            vec3(-0.8, 0.0, 1.8),
            vec3(-0.8, 1.2, -1.8),
            vec3(0.8, 1.2, -1.8),
            vec3(0.8, 1.2, 1.8),
            vec3(-0.8, 1.2, 1.8),
        ];
        let tris = vec![
            [corners[1], corners[2], corners[6]],
            [corners[1], corners[6], corners[5]],
            [corners[0], corners[4], corners[7]],
            [corners[0], corners[7], corners[3]],
            [corners[2], corners[3], corners[7]],
            [corners[2], corners[7], corners[6]],
            [corners[0], corners[1], corners[5]],
            [corners[0], corners[5], corners[4]],
        ];
        let collider = CarCollider::new([(
            PartMount {
                wheel: None,
                pivot: Vec3::ZERO,
                panel: None,
            },
            tris,
        )]);
        let axles = Axles::new(
            [
                vec3(0.75, 0.31, 1.2),
                vec3(-0.75, 0.31, 1.2),
                vec3(0.75, 0.31, -1.2),
                vec3(-0.75, 0.31, -1.2),
            ],
            [0.31; 4],
        );

        let ground = Ground {
            height: 0.0,
            normal: Vec3::Y,
            surface: ASPHALT,
        };
        let mut car = Car::at_start(vec3(0.0, 0.2, 0.0), 0.0, ground, axles);
        car.position = vec3(0.0, 0.2, 0.0);
        car.angular_speed = vec3(0.0, 6.0, 0.0);
        car.set_rotation(Quat::from_rotation_y(0.15));
        let nearby = obstacles.at(BillboardBasis::new(Vec3::Z));
        assert!(nearby.overlaps(&collider, car.pose()));

        car.resolve_static_scenery_overlap(nearby, &collider, axles);
        assert!(!nearby.overlaps(&collider, car.pose()), "car should not end overlapping wall");
        assert!(car.scenery_hits > 0, "rotational sweep should record a scenery hit");
        assert!(
            car.angular_speed.y < 6.0,
            "yaw rate into wall should be damped/reversed (got {})",
            car.angular_speed.y
        );
        assert!(
            car.impacts.scenery.strength > 0.0 || car.impacts.scrape.strength > 0.0,
            "rotational sweep should record an impact"
        );
    }
}
