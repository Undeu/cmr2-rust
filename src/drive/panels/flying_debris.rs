use glam::*;
use crate::drive::obstacles::CarPose;
use super::{PANEL_COUNT, PanelCollisionEvent, PanelId, PanelStatus, PanelSystem, PanelTransform};

#[derive(Clone, Copy, Debug)]
pub(super) struct FlyingPanel {
    pub(super) position: Vec3,
    pub(super) rotation: Quat,
    pub(super) velocity: Vec3,
    pub(super) spin: Vec3,
    pub(super) resting: bool,
}


impl PanelSystem {
    pub(super) fn detach_panel(
        &mut self,
        pid: PanelId,
        car_pose: CarPose,
        car_velocity: Vec3,
        local_kick: Vec3,
    ) {
        let current = self.panel_transform(pid, car_pose);
        let slot = &mut self.slots[pid.index()];
        let pivot = slot.geom.center;
        let (world_pos, world_rot) = match current {
            Some(PanelTransform::Local(mat)) => {
                let local_p = mat.transform_point3(pivot);
                let (_, local_r, _) = mat.to_scale_rotation_translation();
                (
                    car_pose.position + car_pose.rotation * local_p,
                    (car_pose.rotation * local_r).normalize(),
                )
            }
            Some(PanelTransform::World {
                position, rotation, ..
            }) => (position, rotation),
            None => (
                car_pose.position + car_pose.rotation * pivot,
                car_pose.rotation,
            ),
        };
        slot.status = PanelStatus::Detached;
        slot.flying = Some(FlyingPanel {
            position: world_pos,
            rotation: world_rot,
            velocity: car_velocity * 0.72 + car_pose.rotation * local_kick,
            spin: vec3(3.4, 2.8, -4.1),
            resting: false,
        });
    }


    pub(super) fn resolve_panel_to_panel_collisions(
        &mut self,
        car_pose: CarPose,
        car_vel3: Vec3,
        events: &mut Vec<PanelCollisionEvent>,
    ) {
        let inv_rot = car_pose.rotation.inverse();
        for a in 0..PANEL_COUNT {
            if self.slots[a].status != PanelStatus::Detached {
                continue;
            }
            let Some(fly_a) = self.slots[a].flying else {
                continue;
            };
            let half_a = (self.slots[a].geom.max - self.slots[a].geom.min) * 0.45;
            let min_a = fly_a.position - half_a;
            let max_a = fly_a.position + half_a;
            for b in (a + 1)..PANEL_COUNT {
                if self.slots[b].status != PanelStatus::Detached {
                    continue;
                }
                let Some(fly_b) = self.slots[b].flying else {
                    continue;
                };
                if fly_a.resting && fly_b.resting {
                    continue;
                }
                let half_b = (self.slots[b].geom.max - self.slots[b].geom.min) * 0.45;
                let min_b = fly_b.position - half_b;
                let max_b = fly_b.position + half_b;
                if !max_a.cmpge(min_b).all() || !min_a.cmple(max_b).all() {
                    continue;
                }
                let overlaps = [
                    (max_b.x - min_a.x, Vec3::X),
                    (max_a.x - min_b.x, Vec3::NEG_X),
                    (max_b.y - min_a.y, Vec3::Y),
                    (max_a.y - min_b.y, Vec3::NEG_Y),
                    (max_b.z - min_a.z, Vec3::Z),
                    (max_a.z - min_b.z, Vec3::NEG_Z),
                ];
                let (depth, normal) = overlaps
                    .into_iter()
                    .min_by(|x, y| x.0.total_cmp(&y.0))
                    .unwrap_or((0.0, Vec3::Y));
                if depth <= 0.0 {
                    continue;
                }
                let rel_v = fly_a.velocity - fly_b.velocity;
                let vn = rel_v.dot(normal);
                if let Some(fa) = self.slots[a].flying.as_mut() {
                    fa.resting = false;
                    fa.position += normal * (depth * 0.5 + 0.005);
                    if vn < 0.0 {
                        fa.velocity -= normal * (vn * 0.70);
                        fa.spin += normal.cross(rel_v) * 0.35;
                    }
                }
                if let Some(fb) = self.slots[b].flying.as_mut() {
                    fb.resting = false;
                    fb.position -= normal * (depth * 0.5 + 0.005);
                    if vn < 0.0 {
                        fb.velocity += normal * (vn * 0.70);
                        fb.spin -= normal.cross(rel_v) * 0.35;
                    }
                }
                if -vn > 0.8 && self.slots[a].hit_cooldown <= 0.0 {
                    self.slots[a].hit_cooldown = 0.08;
                    let world_point = (fly_a.position + fly_b.position) * 0.5;
                    events.push(PanelCollisionEvent {
                        local_point: inv_rot * (world_point - car_pose.position),
                        local_normal: (inv_rot * normal).normalize_or_zero(),
                        world_point,
                        world_normal: normal,
                        energy_j: 0.0,
                        audio_strength: (-vn * 0.5 + car_vel3.length() * 0.05).clamp(1.5, 5.0),
                        car_dv_xz: Vec2::ZERO,
                        car_dyaw: 0.0,
                        is_scrape: true,
                    });
                }
            }
        }
    }

}
