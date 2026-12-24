use glam::*;

use super::{Car, STEP};
use crate::drive::{
    obstacles::{CarCollider, CarPose, NearbyObstacles},
    suspension::{Axles, ChassisSpec},
};

pub(super) const CONTACT_CLEARANCE: f32 = 0.0005;
const SCENERY_FRICTION: f32 = 0.70;
const POSE_SEARCH_ITERATIONS: usize = 8;

impl Car {
    pub(super) fn move_against_obstacles(
        &mut self,
        obstacles: NearbyObstacles<'_>,
        collider: &CarCollider,
        old_pose: CarPose,
        mut travel: Vec3,
        axles: Axles,
    ) {
        // Spend the rest of the step sliding along the plane of contact.
        let mut remaining = STEP;
        for _ in 0..4 {
            let pose = CarPose {
                position: self.position,
                ..old_pose
            };
            let Some(impact) = obstacles.cast(collider, pose, travel) else {
                self.position += travel;
                break;
            };
            self.scenery_hits += 1;
            let approach = -travel.dot(impact.normal);
            let fraction = (impact.time - CONTACT_CLEARANCE / approach.max(1e-7)).max(0.0);
            let center_at_impact = pose.position + travel * impact.time;
            self.position += travel * fraction;
            remaining *= 1.0 - impact.time;
            travel *= 1.0 - fraction;
            let center = center_at_impact + pose.rotation * axles.center_of_mass;
            let change = self.apply_scenery_impulse(
                impact.point,
                center,
                impact.response_normal,
                axles.chassis,
            );
            let smoothed = impact.response_normal.dot(impact.normal) < 0.95;
            let slide_normal = if smoothed {
                impact.response_normal
            } else {
                impact.normal
            };
            travel += change * remaining;
            travel -= slide_normal * travel.dot(slide_normal).min(0.0);
            if smoothed {
                let nudged = self.position + impact.response_normal * (CONTACT_CLEARANCE * 2.0);
                if !obstacles.overlaps(
                    collider,
                    CarPose {
                        position: nudged,
                        ..old_pose
                    },
                ) {
                    self.position = nudged;
                }
            }
        }
    }

    fn apply_scenery_impulse(
        &mut self,
        point: Vec3,
        center: Vec3,
        normal: Vec3,
        chassis: ChassisSpec,
    ) -> Vec3 {
        let arm = point - center;
        let rotation = self.rotation();
        let velocity = self.velocity;
        let omega = rotation * self.angular_speed;
        let speed = velocity + omega.cross(arm);
        let approach = speed.dot(normal);
        if approach >= 0.0 {
            return Vec3::ZERO;
        }
        // An inelastic normal impulse transfers translation to rotation at the
        // actual contact, with Coulomb friction retaining glancing motion.
        let magnitude = -approach / chassis.inverse_mass_at(rotation, arm, normal);
        let normal_impulse = normal * magnitude;
        let speed = speed
            + chassis.inverse_mass(rotation, normal_impulse)
            + chassis
                .inverse_inertia(rotation, arm.cross(normal_impulse))
                .cross(arm);
        let tangent = speed - normal * speed.dot(normal);
        let direction = tangent.normalize_or_zero();
        let friction = if direction == Vec3::ZERO {
            Vec3::ZERO
        } else {
            -direction
                * (tangent.length() / chassis.inverse_mass_at(rotation, arm, direction))
                    .min(SCENERY_FRICTION * magnitude)
        };
        let impulse = normal_impulse + friction;
        let local_x = (rotation.conjugate() * arm).x;
        let shock = chassis.inverse_mass(rotation, normal_impulse).length();
        // Exact kinetic energy dissipated in the inelastic normal collision:
        // E_n = 0.5 * m_eff * v_n^2 = 0.5 * J_n * v_n, plus frictional grinding work.
        let normal_energy_j = 0.5 * magnitude * (-approach);
        let friction_energy_j = friction.length() * tangent.length();
        if tangent.length() > -approach * 2.5 && shock < 2.7 {
            self.impacts.scrape.record_with_energy(
                shock,
                normal_energy_j + 0.35 * friction_energy_j,
                local_x,
                point,
                normal,
            );
        } else {
            self.impacts.scenery.record_with_energy(
                shock,
                normal_energy_j + 0.20 * friction_energy_j,
                local_x,
                point,
                normal,
            );
        }
        let change = chassis.inverse_mass(rotation, impulse);
        self.velocity += change;
        self.angular_speed +=
            (rotation.conjugate() * arm.cross(impulse)) / Vec3::from_array(chassis.inertia_kg_m2);
        change
    }

    pub(super) fn depenetrate_from_obstacles(
        &mut self,
        obstacles: NearbyObstacles<'_>,
        collider: &CarCollider,
        stuck: bool,
    ) -> bool {
        let max_push = if stuck { 0.25 } else { 0.04 };
        let iters = if stuck { 4 } else { 2 };
        for _ in 0..iters {
            let pose = self.pose();
            let Some(normal) = obstacles.overlap_normal(collider, pose) else {
                return true;
            };
            if !stuck {
                let velocity = self.velocity;
                let tangent_speed = (velocity - normal * velocity.dot(normal)).length();
                if tangent_speed < 1.0 {
                    return false;
                }
            }
            let max_pos = self.position + normal * max_push;
            if obstacles.overlaps(
                collider,
                CarPose {
                    position: max_pos,
                    ..pose
                },
            ) {
                if stuck {
                    return self.escape_stuck_from_obstacles(obstacles, collider, Some(normal));
                }
                return false;
            }
            let mut blocked = 0.0_f32;
            let mut clear = 1.0_f32;
            for _ in 0..POSE_SEARCH_ITERATIONS {
                let mid = (blocked + clear) * 0.5;
                let test_pos = self.position + normal * (max_push * mid);
                if obstacles.overlaps(
                    collider,
                    CarPose {
                        position: test_pos,
                        ..pose
                    },
                ) {
                    blocked = mid;
                } else {
                    clear = mid;
                }
            }
            let dist = (max_push * clear + CONTACT_CLEARANCE).min(max_push);
            let pushed = self.position + normal * dist;
            let final_pos = if !obstacles.overlaps(
                collider,
                CarPose {
                    position: pushed,
                    ..pose
                },
            ) {
                pushed
            } else {
                self.position + normal * (max_push * clear)
            };
            self.position = final_pos;
            if !obstacles.overlaps(collider, self.pose()) {
                return true;
            }
        }
        if !obstacles.overlaps(collider, self.pose()) {
            return true;
        }
        if stuck {
            let normal = obstacles.overlap_normal(collider, self.pose());
            return self.escape_stuck_from_obstacles(obstacles, collider, normal);
        }
        false
    }

    fn escape_stuck_from_obstacles(
        &mut self,
        obstacles: NearbyObstacles<'_>,
        collider: &CarCollider,
        normal: Option<Vec3>,
    ) -> bool {
        const PROBE_DISTANCES: [f32; 6] = [0.25, 0.5, 0.85, 1.25, 1.75, 2.5];
        let pose = self.pose();
        let mut horizontal = Vec::with_capacity(12);
        if let Some(n) = normal {
            if let Some(h) = vec3(n.x, 0.0, n.z).try_normalize() {
                horizontal.push((h, true));
                horizontal.push((-h, false));
            }
            if let Some(u) = n.try_normalize() {
                horizontal.push((u, true));
                horizontal.push((-u, false));
            }
        }
        for k in 0..8 {
            let angle = k as f32 * std::f32::consts::FRAC_PI_4;
            horizontal.push((vec3(angle.cos(), 0.0, angle.sin()), false));
        }

        let probe_dir = |dir: Vec3| -> Option<f32> {
            let mut prev = 0.0_f32;
            for &dist in &PROBE_DISTANCES {
                let test = self.position + dir * dist;
                if !obstacles.overlaps(collider, CarPose { position: test, ..pose }) {
                    let mut blocked = prev;
                    let mut clear = dist;
                    for _ in 0..POSE_SEARCH_ITERATIONS {
                        let mid = (blocked + clear) * 0.5;
                        let pos = self.position + dir * mid;
                        if obstacles.overlaps(collider, CarPose { position: pos, ..pose }) {
                            blocked = mid;
                        } else {
                            clear = mid;
                        }
                    }
                    let with_margin = clear + CONTACT_CLEARANCE;
                    let candidate = self.position + dir * with_margin;
                    if !obstacles.overlaps(
                        collider,
                        CarPose {
                            position: candidate,
                            ..pose
                        },
                    ) {
                        return Some(with_margin);
                    }
                    return Some(clear);
                }
                prev = dist;
            }
            None
        };

        let mut best: Option<(Vec3, f32, f32)> = None;
        for (dir, preferred) in horizontal {
            let Some(dist) = probe_dir(dir) else {
                continue;
            };
            // Slightly prefer the reported outward normal on near-ties so we push
            // back out the entry side rather than crossing a thin barrier.
            let score = if preferred { dist - 0.05 } else { dist };
            if best.is_none_or(|(_, _, best_score)| score < best_score) {
                best = Some((dir, dist, score));
            }
        }
        if best.is_none()
            && let Some(dist) = probe_dir(Vec3::Y)
        {
            best = Some((Vec3::Y, dist, dist));
        }
        let Some((best_dir, best_dist, _)) = best else {
            return false;
        };
        self.position += best_dir * best_dist;
        let into = self.velocity.dot(best_dir).min(0.0);
        self.velocity -= best_dir * into;
        !obstacles.overlaps(collider, self.pose())
    }

    pub(super) fn limit_pose_against_obstacles(
        &mut self,
        previous: Self,
        obstacles: NearbyObstacles<'_>,
        collider: &CarCollider,
        axles: Axles,
    ) {
        let end = self.position;
        let start = CarPose {
            position: self.position,
            ..previous.pose()
        };
        // A grazing translation can end up inside a triangle at float precision.
        // Find a clear origin with the original shape before advancing its pose.
        if obstacles.overlaps(collider, start) {
            let original = previous.pose();
            let fraction = clear_fraction(|fraction| {
                let pose = CarPose {
                    position: original.position.lerp(end, fraction),
                    ..original
                };
                obstacles.overlaps(collider, pose)
            });
            self.position = original.position.lerp(end, fraction);
        }
        let delta_angle = previous.rotation().angle_between(self.rotation());
        let fraction = clear_fraction(|fraction| {
            let pose = self.pose_at_fraction(previous, fraction, axles);
            obstacles.overlaps(collider, pose.pose())
        });
        let mut clear_pose = self.pose_at_fraction(previous, fraction, axles);
        if obstacles.overlaps(collider, clear_pose.pose())
            && !obstacles.overlaps(collider, previous.pose())
        {
            clear_pose.position = previous.position;
            clear_pose = clear_pose.pose_at_fraction(previous, 0.0, axles);
        }
        let rotational_contact =
            if fraction < 1.0 && delta_angle > 1e-4 && self.angular_speed.y.abs() > 1.5 {
            let blocked_fraction = (fraction + 1.0 / (1 << POSE_SEARCH_ITERATIONS) as f32).min(1.0);
            let blocked_pose = self.pose_at_fraction(previous, blocked_fraction, axles);
            obstacles
                .overlap_normal(collider, blocked_pose.pose())
                .map(|normal| {
                    if let Some(hit) = obstacles.cast(collider, clear_pose.pose(), -normal * 0.08) {
                        (hit.point, hit.response_normal)
                    } else {
                        (blocked_pose.position, normal)
                    }
                })
        } else {
            None
        };
        *self = clear_pose;
        if let Some((point, response_normal)) = rotational_contact {
            self.scenery_hits += 1;
            let center = self.position + self.rotation() * axles.center_of_mass;
            self.apply_scenery_impulse(point, center, response_normal, axles.chassis);
        }
        // Prevent spring/gravity velocity windup ("catapult") when a wedged car cannot move.
        if self.position.distance_squared(previous.position) < 1e-8 {
            self.velocity = vec3(
                self.velocity.x * 0.7,
                self.velocity.y * 0.5,
                self.velocity.z * 0.7,
            );
            self.angular_speed *= 0.5;
        }
    }

    fn pose_at_fraction(self, previous: Self, fraction: f32, axles: Axles) -> Self {
        let mut pose = self;
        if fraction == 0.0 {
            pose.heading = previous.heading;
            pose.pitch = previous.pitch;
            pose.roll = previous.roll;
        } else {
            pose.set_rotation(previous.rotation().slerp(self.rotation(), fraction));
        }
        pose.steering = previous.steering + fraction * (self.steering - previous.steering);
        for (wheel, old) in pose.wheels.iter_mut().zip(previous.wheels) {
            wheel.travel = old.travel + fraction * (wheel.travel - old.travel);
            wheel.spin =
                (old.spin + fraction * wheel.spin_rate * STEP).rem_euclid(std::f32::consts::TAU);
        }
        pose.update_wheel_poses(axles);
        pose
    }
}

fn clear_fraction(mut overlaps: impl FnMut(f32) -> bool) -> f32 {
    let mut safe = 0.0;
    let mut blocked = 1.0;
    for _ in 0..POSE_SEARCH_ITERATIONS {
        let fraction = (safe + blocked) * 0.5;
        if overlaps(fraction) {
            blocked = fraction;
        } else {
            safe = fraction;
        }
    }
    safe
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
        let mut previous = Car::at_start(vec3(0.0, 0.2, 0.0), 0.0, ground, axles);
        previous.position = vec3(0.0, 0.2, 0.0);
        let mut car = previous;
        // High yaw rate swings front-left (+X, +Z) or rear-left (+X, -Z) corner into the x=0.85 wall.
        car.angular_speed = vec3(0.0, 6.0, 0.0);
        car.set_rotation(Quat::from_rotation_y(0.15));
        let nearby = obstacles.at(BillboardBasis::new(Vec3::Z));
        assert!(nearby.overlaps(&collider, car.pose()));

        car.limit_pose_against_obstacles(previous, nearby, &collider, axles);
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
