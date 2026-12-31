use glam::*;

use super::{PANEL_COUNT, PanelCollisionEvent, PanelId, PanelStatus, PanelSystem, PanelTransform};
use crate::drive::{
    dynamic_body::{BodyShape, DynamicBody, resolve_body_pair},
    obstacles::CarPose,
};

pub(super) fn panel_mass_kg(pid: PanelId) -> f32 {
    match pid {
        PanelId::Hood => 14.0,
        PanelId::Tailgate => 16.0,
        PanelId::RearWing => 4.5,
        PanelId::DoorL | PanelId::DoorR => 22.0,
        PanelId::MirrorL | PanelId::MirrorR => 1.4,
        PanelId::FrontBumper | PanelId::RearBumper => 7.5,
    }
}

pub(super) fn panel_aero_area_cd(pid: PanelId) -> f32 {
    match pid {
        PanelId::Hood => 1.45,
        PanelId::Tailgate => 1.10,
        PanelId::RearWing => 0.75,
        PanelId::DoorL | PanelId::DoorR => 1.15,
        PanelId::MirrorL | PanelId::MirrorR => 0.12,
        PanelId::FrontBumper | PanelId::RearBumper => 0.95,
    }
}

#[derive(Clone, Copy, Debug)]
pub(super) struct FlyingPanel {
    pub(super) body: DynamicBody,
}

impl FlyingPanel {
    pub(super) fn new(
        pid: PanelId,
        world_pos: Vec3,
        world_rot: Quat,
        half_extents: Vec3,
        velocity: Vec3,
        spin: Vec3,
    ) -> Self {
        let mut body = DynamicBody::new(
            world_pos,
            world_rot,
            BodyShape::Box {
                half_extents: half_extents.max(Vec3::splat(0.05)),
            },
            panel_mass_kg(pid),
            0.52,
            0.24,
            panel_aero_area_cd(pid),
            None,
        );
        body.wake();
        body.velocity = velocity;
        body.angular_velocity = spin;
        Self { body }
    }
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
        let half = (slot.geom.max - slot.geom.min) * 0.45;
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
        slot.flying = Some(FlyingPanel::new(
            pid,
            world_pos,
            world_rot,
            half,
            car_velocity * 0.72 + car_pose.rotation * local_kick,
            vec3(3.4, 2.8, -4.1),
        ));
    }

    pub(super) fn resolve_panel_to_panel_collisions(
        &mut self,
        car_pose: CarPose,
        car_vel3: Vec3,
        dt: f32,
        events: &mut Vec<PanelCollisionEvent>,
    ) {
        let inv_rot = car_pose.rotation.inverse();
        for a in 0..PANEL_COUNT {
            if self.slots[a].status != PanelStatus::Detached {
                continue;
            }
            if self.slots[a].flying.is_none() {
                continue;
            }
            for b in (a + 1)..PANEL_COUNT {
                if self.slots[b].status != PanelStatus::Detached {
                    continue;
                }
                if self.slots[b].flying.is_none() {
                    continue;
                }
                let (left, right) = self.slots.split_at_mut(b);
                let Some(fa) = left[a].flying.as_mut() else {
                    continue;
                };
                let Some(fb) = right[0].flying.as_mut() else {
                    continue;
                };
                if let Some(hit) = resolve_body_pair(&mut fa.body, &mut fb.body, dt)
                    && hit.approach_speed > 0.8
                    && left[a].hit_cooldown <= 0.0
                {
                    left[a].hit_cooldown = 0.08;
                    events.push(PanelCollisionEvent {
                        local_point: inv_rot * (hit.point - car_pose.position),
                        local_normal: (inv_rot * hit.normal).normalize_or_zero(),
                        world_point: hit.point,
                        world_normal: hit.normal,
                        energy_j: 0.0,
                        audio_strength: (hit.approach_speed * 0.5 + car_vel3.length() * 0.05)
                            .clamp(1.5, 5.0),
                        car_dv_xz: Vec2::ZERO,
                        car_dyaw: 0.0,
                        is_scrape: true,
                    });
                }
            }
        }
    }
}
