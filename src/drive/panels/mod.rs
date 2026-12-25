mod flying_debris;
mod panel_flex;
mod panel_geometry;

#[cfg(test)]
mod tests;

use flying_debris::FlyingPanel;
#[cfg(test)]
pub(super) use panel_flex::PanelFlex;
pub(super) use panel_flex::PanelMaterial;
pub(super) use panel_geometry::PanelsSpec;
use panel_geometry::{PanelGeometry, panel_box_corners, segment_hits_box};

use crate::gfx::*;
use serde::{Deserialize, Serialize};

use super::{
    damage::{REF_MASS_KG, VolumeShape},
    obstacles::{CarPose, NearbyObstacles},
    physics::Car,
    suspension::GRAVITY,
    terrain::Terrain,
};

#[derive(Clone, Copy, Debug)]
pub(super) struct PanelCollisionEvent {
    pub local_point: Vec3,
    pub local_normal: Vec3,
    pub world_point: Vec3,
    pub world_normal: Vec3,
    pub energy_j: f32,
    pub audio_strength: f32,
    pub car_dv_xz: Vec2,
    pub car_dyaw: f32,
    pub is_scrape: bool,
}

pub(super) const PANEL_COUNT: usize = 9;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
#[repr(usize)]
pub(crate) enum PanelId {
    Hood = 0,
    Tailgate = 1,
    RearWing = 2,
    DoorL = 3,
    DoorR = 4,
    MirrorL = 5,
    MirrorR = 6,
    FrontBumper = 7,
    RearBumper = 8,
}

impl PanelId {
    pub fn index(self) -> usize {
        self as usize
    }

    pub fn from_206_model_name(name: &str) -> Option<Self> {
        match name.to_ascii_lowercase().as_str() {
            "carrosserie_09" => Some(Self::Hood),
            "carrosserie_10" => Some(Self::RearBumper),
            "carrosserie_11" => Some(Self::Tailgate),
            "carrosserie_12" => Some(Self::RearWing),
            _ => None,
        }
    }

    pub fn from_model_name(name: &str) -> Option<Self> {
        let lower = name.to_ascii_lowercase();
        let n = lower.as_str();
        if n.starts_with("capot")
            || n.starts_with("hood")
            || n.starts_with("bonnet")
        {
            Some(Self::Hood)
        } else if n.starts_with("hayon")
            || n.starts_with("tailgate")
            || n.starts_with("trunk")
            || n.starts_with("boot")
            || n.starts_with("hatch")
        {
            Some(Self::Tailgate)
        } else if n.starts_with("aileron")
            || n.starts_with("rear_wing")
            || (n.starts_with("wing") && !n.starts_with("wing_mirror"))
            || n.starts_with("spoiler")
        {
            Some(Self::RearWing)
        } else if n.starts_with("pare_chocs_ar")
            || n.starts_with("rear_bumper")
            || n.starts_with("bumper_rear")
            || n.starts_with("bumper_r")
        {
            Some(Self::RearBumper)
        } else if n.starts_with("pare_chocs_av")
            || n.starts_with("front_bumper")
            || n.starts_with("bumper_front")
            || n.starts_with("bumper_f")
        {
            Some(Self::FrontBumper)
        } else if n.starts_with("porte_g")
            || n.starts_with("door_l")
            || n.starts_with("left_door")
            || n.starts_with("door_fl")
        {
            Some(Self::DoorL)
        } else if n.starts_with("porte_d")
            || n.starts_with("door_r")
            || n.starts_with("right_door")
            || n.starts_with("door_fr")
        {
            Some(Self::DoorR)
        } else if n.starts_with("retroviseur_g")
            || n.starts_with("mirror_l")
            || n.starts_with("left_mirror")
            || n.starts_with("wing_mirror_l")
        {
            Some(Self::MirrorL)
        } else if n.starts_with("retroviseur_d")
            || n.starts_with("mirror_r")
            || n.starts_with("right_mirror")
            || n.starts_with("wing_mirror_r")
        {
            Some(Self::MirrorR)
        } else {
            None
        }
    }

    pub(super) fn is_dual_mount(self) -> bool {
        matches!(self, Self::RearWing | Self::FrontBumper | Self::RearBumper)
    }

    pub(super) fn is_opening(self) -> bool {
        matches!(self, Self::Hood | Self::Tailgate | Self::DoorL | Self::DoorR)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum StrutRole {
    HoodLeftBody,
    HoodLeftRod,
    HoodRightBody,
    HoodRightRod,
    TailgateLeftBody,
    TailgateLeftRod,
    TailgateRightBody,
    TailgateRightRod,
}

impl StrutRole {
    pub fn from_model_name(name: &str) -> Option<Self> {
        let lower = name.to_ascii_lowercase();
        match lower.as_str() {
            "verin_capot_g_corps" | "strut_hood_l_body" | "hood_strut_l_body" => {
                Some(Self::HoodLeftBody)
            }
            "verin_capot_g_tige" | "strut_hood_l_rod" | "hood_strut_l_rod" => {
                Some(Self::HoodLeftRod)
            }
            "verin_capot_d_corps" | "strut_hood_r_body" | "hood_strut_r_body" => {
                Some(Self::HoodRightBody)
            }
            "verin_capot_d_tige" | "strut_hood_r_rod" | "hood_strut_r_rod" => {
                Some(Self::HoodRightRod)
            }
            "verin_hayon_g_corps"
            | "strut_tailgate_l_body"
            | "tailgate_strut_l_body"
            | "trunk_strut_l_body" => Some(Self::TailgateLeftBody),
            "verin_hayon_g_tige"
            | "strut_tailgate_l_rod"
            | "tailgate_strut_l_rod"
            | "trunk_strut_l_rod" => Some(Self::TailgateLeftRod),
            "verin_hayon_d_corps"
            | "strut_tailgate_r_body"
            | "tailgate_strut_r_body"
            | "trunk_strut_r_body" => Some(Self::TailgateRightBody),
            "verin_hayon_d_tige"
            | "strut_tailgate_r_rod"
            | "tailgate_strut_r_rod"
            | "trunk_strut_r_rod" => Some(Self::TailgateRightRod),
            _ => None,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub(super) enum PanelTransform {
    /// Car-local rigid transform (preserves shell deformation offsets).
    Local(Mat4),
    /// World-space detached flying/resting debris transform.
    World {
        position: Vec3,
        rotation: Quat,
        pivot: Vec3,
    },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum PanelStatus {
    Intact,
    Unlatched,
    LooseSide { surviving_left: bool },
    Detached,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct LatchTrigger {
    pub id: PanelId,
    pub label: &'static str,
    pub world_pos: Vec3,
    pub world_normal: Vec3,
    pub is_open: bool,
    pub is_unlatched: bool,
}

#[derive(Clone, Copy, Debug)]
struct PanelSlot {
    geom: PanelGeometry,
    status: PanelStatus,
    open_requested: bool,
    mount_left: f32,
    mount_right: f32,
    angle: f32,
    angular_vel: f32,
    secondary_angle: f32,
    plastic_rot: Vec3,
    residual_rot: Vec3,
    elastic_rot: Vec3,
    elastic_rot_vel: Vec3,
    hit_cooldown: f32,
    flying: Option<FlyingPanel>,
}

impl Default for PanelSlot {
    fn default() -> Self {
        Self {
            geom: PanelGeometry::default(),
            status: PanelStatus::Intact,
            open_requested: false,
            mount_left: 1.0,
            mount_right: 1.0,
            angle: 0.0,
            angular_vel: 0.0,
            secondary_angle: 0.0,
            plastic_rot: Vec3::ZERO,
            residual_rot: Vec3::ZERO,
            elastic_rot: Vec3::ZERO,
            elastic_rot_vel: Vec3::ZERO,
            hit_cooldown: 0.0,
            flying: None,
        }
    }
}

pub(super) struct PanelSystem {
    slots: [PanelSlot; PANEL_COUNT],
    body_min: Vec3,
    body_max: Vec3,
    prev_vel3: Vec3,
    filtered_accel: Vec3,
    has_prev_vel: bool,
    clock: f32,
}

impl Default for PanelSystem {
    fn default() -> Self {
        Self {
            slots: [PanelSlot::default(); PANEL_COUNT],
            body_min: vec3(-0.82, -0.25, -1.75),
            body_max: vec3(0.82, 0.95, 1.75),
            prev_vel3: Vec3::ZERO,
            filtered_accel: Vec3::ZERO,
            has_prev_vel: false,
            clock: 0.0,
        }
    }
}

impl PanelSystem {
    pub fn from_bounds(bounds: [(bool, Vec3, Vec3); PANEL_COUNT]) -> Self {
        Self::from_bounds_with_spec(bounds, None)
    }

    pub fn from_bounds_with_spec(
        bounds: [(bool, Vec3, Vec3); PANEL_COUNT],
        spec: Option<&PanelsSpec>,
    ) -> Self {
        let mut sys = Self::default();
        let mut core_min = Vec3::splat(f32::INFINITY);
        let mut core_max = Vec3::splat(f32::NEG_INFINITY);
        let mut has_core = false;
        for (i, (present, min, max)) in bounds.into_iter().enumerate() {
            if !present {
                continue;
            }
            if matches!(i, 0 | 1 | 3 | 4) {
                core_min = core_min.min(min);
                core_max = core_max.max(max);
                has_core = true;
            }
            let center = (min + max) * 0.5;
            let (hinge_pivot, hinge_axis, open_angle_rad, mount_left, mount_right) = match i {
                0 => (
                    // Hood: rear edge hinge, opens upward (-X rotation lifts +Z nose toward +Y).
                    vec3(0.0, max.y, min.z),
                    Vec3::X,
                    -52.0_f32.to_radians(),
                    vec3(max.x * 0.65, min.y, max.z - 0.10),
                    vec3(min.x * 0.65, min.y, max.z - 0.10),
                ),
                1 => (
                    // Tailgate: top roof hinge, opens upward (+X rotation lifts -Z bottom toward +Y).
                    vec3(0.0, max.y, max.z),
                    Vec3::X,
                    62.0_f32.to_radians(),
                    vec3(max.x * 0.65, min.y, min.z + 0.10),
                    vec3(min.x * 0.65, min.y, min.z + 0.10),
                ),
                2 => (
                    // WRC Rear Wing: dual endplate mounts (Left +X, Right -X).
                    vec3(0.0, min.y + 0.12, center.z),
                    Vec3::Z,
                    0.0,
                    vec3(max.x - 0.04, min.y + 0.12, center.z),
                    vec3(min.x + 0.04, min.y + 0.12, center.z),
                ),
                3 => (
                    // DoorL (+X): front A-pillar vertical hinge, swings outward (-Y rotation).
                    vec3(max.x - 0.02, min.y + (max.y - min.y) * 0.35, max.z - 0.06),
                    Vec3::Y,
                    -56.0_f32.to_radians(),
                    vec3(max.x, center.y, min.z + 0.08),
                    vec3(max.x, center.y, max.z - 0.06),
                ),
                4 => (
                    // DoorR (-X): front A-pillar vertical hinge, swings outward (+Y rotation).
                    vec3(min.x + 0.02, min.y + (max.y - min.y) * 0.35, max.z - 0.06),
                    Vec3::Y,
                    56.0_f32.to_radians(),
                    vec3(min.x, center.y, min.z + 0.08),
                    vec3(min.x, center.y, max.z - 0.06),
                ),
                5 => (
                    // MirrorL (+X): stalk base on left door.
                    vec3(min.x + 0.02, center.y, center.z),
                    Vec3::Z,
                    0.0,
                    vec3(min.x + 0.02, center.y, center.z),
                    vec3(min.x + 0.02, center.y, center.z),
                ),
                6 => (
                    // MirrorR (-X): stalk base on right door.
                    vec3(max.x - 0.02, center.y, center.z),
                    Vec3::Z,
                    0.0,
                    vec3(max.x - 0.02, center.y, center.z),
                    vec3(max.x - 0.02, center.y, center.z),
                ),
                7 => (
                    // FrontBumper: dual corner mounts.
                    vec3(0.0, center.y, min.z + 0.08),
                    Vec3::Z,
                    0.0,
                    vec3(max.x - 0.08, center.y, min.z + 0.10),
                    vec3(min.x + 0.08, center.y, min.z + 0.10),
                ),
                _ => (
                    // RearBumper: dual corner mounts.
                    vec3(0.0, center.y, max.z - 0.08),
                    Vec3::Z,
                    0.0,
                    vec3(max.x - 0.08, center.y, max.z - 0.10),
                    vec3(min.x + 0.08, center.y, max.z - 0.10),
                ),
            };
            let (latch_local, latch_normal, latch_radius) = match i {
                0 => (
                    vec3(0.0, min.y + 0.03, max.z - 0.05),
                    vec3(0.0, 0.75, 0.66).normalize(),
                    0.28,
                ),
                1 => (
                    vec3(0.0, min.y + 0.16, min.z + 0.04),
                    vec3(0.0, 0.25, -0.97).normalize(),
                    0.28,
                ),
                3 => (
                    vec3(max.x + 0.01, min.y + (max.y - min.y) * 0.48, min.z + 0.24),
                    Vec3::X,
                    0.26,
                ),
                4 => (
                    vec3(min.x - 0.01, min.y + (max.y - min.y) * 0.48, min.z + 0.24),
                    Vec3::NEG_X,
                    0.26,
                ),
                _ => (Vec3::ZERO, Vec3::Y, 0.0),
            };
            let mount_half = vec3(0.14, 0.14, 0.14);
            let mount_left_vol = VolumeShape::Box {
                min: mount_left - mount_half,
                max: mount_left + mount_half,
            };
            let mount_right_vol = VolumeShape::Box {
                min: mount_right - mount_half,
                max: mount_right + mount_half,
            };
            let latch_vol = (latch_radius > 0.0).then(|| {
                let r = latch_radius * 0.65;
                VolumeShape::Box {
                    min: latch_local - Vec3::splat(r),
                    max: latch_local + Vec3::splat(r),
                }
            });
            sys.slots[i].geom = PanelGeometry {
                present: true,
                min,
                max,
                center,
                hinge_pivot,
                hinge_axis,
                open_angle_rad,
                mount_left,
                mount_right,
                mount_left_vol,
                mount_right_vol,
                latch_local,
                latch_normal,
                latch_radius,
                latch_vol,
                material_override: None,
            };
        }
        if let Some(spec) = spec {
            for o in &spec.overrides {
                let geom = &mut sys.slots[o.panel.index()].geom;
                if let Some(mat) = o.material {
                    geom.material_override = Some(mat);
                }
                if let Some(p) = o.hinge_pivot {
                    geom.hinge_pivot = Vec3::from_array(p);
                }
                if let Some(a) = o.hinge_axis {
                    geom.hinge_axis = Vec3::from_array(a).normalize_or_zero();
                }
                if let Some(deg) = o.open_angle_deg {
                    geom.open_angle_rad = deg.to_radians();
                }
                if let Some(ml) = o.mount_left {
                    geom.mount_left = Vec3::from_array(ml);
                }
                if let Some(mr) = o.mount_right {
                    geom.mount_right = Vec3::from_array(mr);
                }
                if let Some(latch) = o.latch_local {
                    geom.latch_local = Vec3::from_array(latch);
                }
            }
        }
        // Recompute mount and latch volumes after overrides so anchors and hitboxes stay aligned.
        let mount_half = vec3(0.14, 0.14, 0.14);
        for slot in &mut sys.slots {
            if !slot.geom.present {
                continue;
            }
            let g = &mut slot.geom;
            g.mount_left_vol = VolumeShape::Box {
                min: g.mount_left - mount_half,
                max: g.mount_left + mount_half,
            };
            g.mount_right_vol = VolumeShape::Box {
                min: g.mount_right - mount_half,
                max: g.mount_right + mount_half,
            };
            g.latch_vol = (g.latch_radius > 0.0).then(|| {
                let r = g.latch_radius * 0.65;
                VolumeShape::Box {
                    min: g.latch_local - Vec3::splat(r),
                    max: g.latch_local + Vec3::splat(r),
                }
            });
        }
        if has_core {
            sys.body_min = core_min + vec3(0.02, 0.0, 0.02);
            sys.body_max = core_max - vec3(0.02, 0.0, 0.02);
        }
        sys
    }

    pub fn toggle_openings(&mut self) {
        let any_closed = [PanelId::Hood, PanelId::Tailgate, PanelId::DoorL, PanelId::DoorR]
            .into_iter()
            .any(|pid| {
                let s = &self.slots[pid.index()];
                s.geom.present && s.status == PanelStatus::Intact && !s.open_requested
            });
        for pid in [PanelId::Hood, PanelId::Tailgate, PanelId::DoorL, PanelId::DoorR] {
            let s = &mut self.slots[pid.index()];
            if s.geom.present && s.status == PanelStatus::Intact {
                s.open_requested = any_closed;
            }
        }
    }

    pub fn toggle_panel(&mut self, pid: PanelId) {
        let slot = &mut self.slots[pid.index()];
        if !slot.geom.present || !pid.is_opening() {
            return;
        }
        match slot.status {
            PanelStatus::Intact => {
                slot.open_requested = !slot.open_requested;
            }
            PanelStatus::Unlatched => {
                let dir = slot.geom.open_angle_rad.signum();
                if slot.angle.abs() < slot.geom.open_angle_rad.abs() * 0.4 {
                    slot.angular_vel = dir * 3.8;
                } else {
                    slot.angular_vel = -dir * 3.8;
                }
            }
            _ => {}
        }
    }

    pub fn detached_flags(&self) -> [bool; PANEL_COUNT] {
        std::array::from_fn(|i| matches!(self.slots[i].status, PanelStatus::Detached))
    }

    pub fn apply_detached_flags(&mut self, flags: [bool; PANEL_COUNT]) {
        self.reset();
        for (slot, &detached) in self.slots.iter_mut().zip(&flags) {
            if detached {
                slot.status = PanelStatus::Detached;
                slot.mount_left = 0.0;
                slot.mount_right = 0.0;
                slot.flying = None;
            }
        }
    }

    pub fn reset(&mut self) {
        self.prev_vel3 = Vec3::ZERO;
        self.filtered_accel = Vec3::ZERO;
        self.has_prev_vel = false;
        self.clock = 0.0;
        for slot in &mut self.slots {
            slot.status = PanelStatus::Intact;
            slot.open_requested = false;
            slot.mount_left = 1.0;
            slot.mount_right = 1.0;
            slot.angle = 0.0;
            slot.angular_vel = 0.0;
            slot.secondary_angle = 0.0;
            slot.plastic_rot = Vec3::ZERO;
            slot.residual_rot = Vec3::ZERO;
            slot.elastic_rot = Vec3::ZERO;
            slot.elastic_rot_vel = Vec3::ZERO;
            slot.hit_cooldown = 0.0;
            slot.flying = None;
        }
    }

    pub fn apply_impact(
        &mut self,
        local_point: Vec3,
        energy_j: f32,
        car_pose: CarPose,
        car_velocity: Vec3,
        chassis_mass_kg: f32,
    ) {
        self.apply_impact_ex(
            local_point,
            energy_j,
            car_pose,
            car_velocity,
            chassis_mass_kg,
            false,
        );
    }

    pub fn apply_impact_ex(
        &mut self,
        local_point: Vec3,
        energy_j: f32,
        car_pose: CarPose,
        car_velocity: Vec3,
        chassis_mass_kg: f32,
        is_scrape: bool,
    ) {
        if energy_j <= 0.0 {
            return;
        }
        let mass_ratio = (chassis_mass_kg / REF_MASS_KG).clamp(0.45, 2.0);
        let e = energy_j / mass_ratio;

        // 1. Mirrors: direct contact on the mirror housing (including tree scrapes!)
        // breaks or loosens the plastic stalk at realistic low energy; nearby side
        // impacts still require a non-scrape hit.
        for (pid, side_sgn) in [(PanelId::MirrorL, 1.0_f32), (PanelId::MirrorR, -1.0_f32)] {
            let slot = &self.slots[pid.index()];
            if !slot.geom.present || slot.status == PanelStatus::Detached {
                continue;
            }
            let clamped = local_point.clamp(slot.geom.min, slot.geom.max);
            let box_dist = local_point.distance(clamped);
            let dist = local_point.distance(slot.geom.center);
            if box_dist <= 0.18 {
                let speed = car_velocity.length();
                if e >= 180.0 || speed >= 2.5 {
                    let eff_e = e.max(0.5 * 8.0 * speed * speed);
                    self.damage_single_mount(
                        pid,
                        eff_e,
                        350.0,
                        3_200.0,
                        car_pose,
                        car_velocity,
                        side_sgn,
                    );
                }
            } else if !is_scrape && local_point.x * side_sgn > 0.45 && dist < 0.75 && e > 3_500.0 {
                self.damage_single_mount(
                    pid,
                    e,
                    3_500.0,
                    20_000.0,
                    car_pose,
                    car_velocity,
                    side_sgn,
                );
            }
        }
        if is_scrape {
            return;
        }

        let aabb_dists: [Option<f32>; PANEL_COUNT] = std::array::from_fn(|i| {
            let slot = &self.slots[i];
            if !slot.geom.present {
                return None;
            }
            let clamped = local_point.clamp(slot.geom.min, slot.geom.max);
            Some(local_point.distance(clamped))
        });
        let aabb_dist = |pid: PanelId| aabb_dists[pid.index()];

        // 2. WRC Rear Wing (independent left & right mounts -> progressive half-broken state!)
        {
            let pid = PanelId::RearWing;
            let slot = &self.slots[pid.index()];
            if slot.geom.present
                && slot.status != PanelStatus::Detached
                && aabb_dist(pid).is_some_and(|d| d <= 0.65)
                && e > 22_000.0
            {
                self.damage_dual_mount(pid, local_point, e, 22_000.0, 160_000.0, car_pose, car_velocity);
            }
        }

        // 3. Front & Rear Bumpers (independent left & right mounts)
        if aabb_dist(PanelId::FrontBumper).is_some_and(|d| d <= 0.65) && e > 32_000.0 {
            self.damage_dual_mount(
                PanelId::FrontBumper,
                local_point,
                e,
                32_000.0,
                180_000.0,
                car_pose,
                car_velocity,
            );
        }
        if aabb_dist(PanelId::RearBumper).is_some_and(|d| d <= 0.65) && e > 32_000.0 {
            self.damage_dual_mount(
                PanelId::RearBumper,
                local_point,
                e,
                32_000.0,
                180_000.0,
                car_pose,
                car_velocity,
            );
        }

        // 4. Direct hit near any opening panel's 3D latch volume pops the latch at low energy.
        for (pid, detach_j) in [
            (PanelId::Hood, 160_000.0),
            (PanelId::Tailgate, 175_000.0),
            (PanelId::DoorL, 165_000.0),
            (PanelId::DoorR, 165_000.0),
        ] {
            let geom = self.slots[pid.index()].geom;
            if geom.present
                && let Some(latch_vol) = geom.latch_vol
                && latch_vol.signed_distance(local_point) <= 0.16
                && e > 7_500.0
            {
                self.damage_opening(pid, e, 7_500.0, detach_j, car_pose, car_velocity);
            }
        }

        // 5. Hood (unlatches on moderate front hit, tears off on severe crash)
        if aabb_dist(PanelId::Hood).is_some_and(|d| d <= 0.60) && e > 26_000.0 {
            self.damage_opening(PanelId::Hood, e, 26_000.0, 160_000.0, car_pose, car_velocity);
        }

        // 6. Tailgate (unlatches on moderate rear hit, tears off on severe crash)
        if aabb_dist(PanelId::Tailgate).is_some_and(|d| d <= 0.60) && e > 30_000.0 {
            self.damage_opening(PanelId::Tailgate, e, 30_000.0, 175_000.0, car_pose, car_velocity);
        }

        // 7. Doors (unlatch on side impact, tear off on heavy side crash)
        if aabb_dist(PanelId::DoorL).is_some_and(|d| d <= 0.48) && e > 26_000.0 {
            self.damage_opening(PanelId::DoorL, e, 26_000.0, 165_000.0, car_pose, car_velocity);
        }
        if aabb_dist(PanelId::DoorR).is_some_and(|d| d <= 0.48) && e > 26_000.0 {
            self.damage_opening(PanelId::DoorR, e, 26_000.0, 165_000.0, car_pose, car_velocity);
        }
    }

    /// Pops any intact opening panel whose latch trigger zone polygons have
    /// deformed by >= 3.2 cm (e.g. from nearby structural crumpling).
    pub fn check_latch_deformation(&mut self, shell: &super::damage::ShellDeformation) {
        for pid in [PanelId::Hood, PanelId::Tailgate, PanelId::DoorL, PanelId::DoorR] {
            let slot = &mut self.slots[pid.index()];
            if !slot.geom.present || slot.status != PanelStatus::Intact || slot.geom.latch_radius <= 0.0 {
                continue;
            }
            if shell.max_dent_near(slot.geom.latch_local, slot.geom.latch_radius) >= 0.032 {
                slot.status = PanelStatus::Unlatched;
                slot.mount_left = 0.0;
                slot.angular_vel += slot.geom.open_angle_rad.signum() * 1.8;
            }
        }
    }

    pub fn step(
        &mut self,
        car: &Car,
        terrain: &Terrain,
        obstacles: Option<NearbyObstacles<'_>>,
        dt: f32,
    ) -> Vec<PanelCollisionEvent> {
        self.clock += dt;
        let mut events = Vec::new();
        let pose = car.pose();
        let inv_rot = pose.rotation.inverse();
        let vel3 = car.velocity;
        let local_vel = inv_rot * vel3;
        let forward_speed = local_vel.z;
        let airspeed_sq = car.horizontal_velocity().length_squared();
        let local_accel = if self.has_prev_vel && dt > 1e-5 {
            let world_accel =
                ((vel3 - self.prev_vel3) / dt).clamp(Vec3::splat(-140.0), Vec3::splat(140.0));
            inv_rot * world_accel
        } else {
            Vec3::ZERO
        };
        self.prev_vel3 = vel3;
        self.has_prev_vel = true;
        let filter_alpha = 1.0 - (-dt / 0.055).exp();
        self.filtered_accel += (local_accel - self.filtered_accel) * filter_alpha;
        let lat_accel = local_accel.x.clamp(-30.0, 30.0);
        let vert_jolt = local_accel.y.clamp(-120.0, 120.0);
        let long_accel = local_accel.z.clamp(-40.0, 40.0);
        let filt_horiz_g = vec2(self.filtered_accel.x, self.filtered_accel.z).length() / GRAVITY;
        let filt_total_g = self.filtered_accel.length() / GRAVITY;
        let mut pending_detaches: Vec<(PanelId, Vec3)> = Vec::new();

        let t = self.clock;
        for i in 0..PANEL_COUNT {
            let pid = match i {
                0 => PanelId::Hood,
                1 => PanelId::Tailgate,
                2 => PanelId::RearWing,
                3 => PanelId::DoorL,
                4 => PanelId::DoorR,
                5 => PanelId::MirrorL,
                6 => PanelId::MirrorR,
                7 => PanelId::FrontBumper,
                _ => PanelId::RearBumper,
            };
            let prev_angle = self.slots[i].angle;
            let slot = &mut self.slots[i];
            if !slot.geom.present {
                continue;
            }
            slot.hit_cooldown = (slot.hit_cooldown - dt).max(0.0);
            match slot.status {
                PanelStatus::Intact => {
                    // Normal road bumps/jumps never loosen intact mirrors; only a sustained
                    // extreme horizontal/crash deceleration can shake an intact mirror loose.
                    if matches!(pid, PanelId::MirrorL | PanelId::MirrorR)
                        && (filt_horiz_g >= 11.0 || filt_total_g >= 16.0)
                    {
                        slot.status = PanelStatus::LooseSide {
                            surviving_left: pid == PanelId::MirrorL,
                        };
                        slot.mount_left = 0.0;
                        slot.angular_vel += if pid == PanelId::MirrorL { 3.0 } else { -3.0 };
                        continue;
                    }
                    // Driving fast with manually opened hood or doors lets airflow catch/push them.
                    if slot.open_requested {
                        if pid == PanelId::Hood && forward_speed > 18.0 {
                            slot.status = PanelStatus::Unlatched;
                            slot.open_requested = false;
                            slot.mount_left = 0.0;
                            continue;
                        } else if matches!(pid, PanelId::DoorL | PanelId::DoorR)
                            && forward_speed > 11.0
                        {
                            slot.open_requested = false;
                        }
                    }
                    let target = if slot.open_requested && pid.is_opening() {
                        slot.geom.open_angle_rad
                    } else {
                        0.0
                    };
                    // Smooth gas-strut spring-damper animation
                    let stiffness = 26.0;
                    let damping = 8.5;
                    let accel = (target - slot.angle) * stiffness - slot.angular_vel * damping;
                    slot.angular_vel += accel * dt;
                    slot.angle += slot.angular_vel * dt;
                    if (slot.angle - target).abs() < 1e-4 && slot.angular_vel.abs() < 1e-3 {
                        slot.angle = target;
                        slot.angular_vel = 0.0;
                    }
                    slot.secondary_angle = 0.0;
                }
                PanelStatus::Unlatched => {
                    let flutter = (t * (8.5 + 0.35 * forward_speed.abs()) + i as f32 * 1.7).sin()
                        + 0.45 * (t * (17.0 + 0.6 * forward_speed.abs())).cos();
                    let (min_a, max_a, torque) = match pid {
                        PanelId::Hood => {
                            let aero_lift = -0.028 * forward_speed.max(0.0).powi(2);
                            let gravity = 5.5;
                            let bump = -0.68 * vert_jolt;
                            let long_g = -0.48 * long_accel;
                            let wind_flap = -0.012 * airspeed_sq * flutter;
                            (-1.28, -0.04, aero_lift + gravity + bump + long_g + wind_flap)
                        }
                        PanelId::Tailgate => {
                            let gravity = -6.0;
                            let bump = 0.62 * vert_jolt;
                            let long_g = 0.52 * long_accel;
                            let wind_flap = 0.008 * airspeed_sq * flutter;
                            (0.04, 1.15, gravity + bump + long_g + wind_flap)
                        }
                        PanelId::DoorL => {
                            let wind_shut =
                                0.012 * forward_speed.max(0.0).powi(2) * slot.angle.abs().sin();
                            let rev_open = -0.015 * (-forward_speed).max(0.0).powi(2);
                            let g_forces =
                                -0.55 * lat_accel - 0.45 * long_accel + 0.22 * vert_jolt;
                            let wind_flap = 0.008 * airspeed_sq * flutter;
                            (-1.85, -0.04, wind_shut + rev_open + g_forces + wind_flap)
                        }
                        PanelId::DoorR => {
                            let wind_shut =
                                -0.012 * forward_speed.max(0.0).powi(2) * slot.angle.abs().sin();
                            let rev_open = 0.015 * (-forward_speed).max(0.0).powi(2);
                            let g_forces =
                                -0.55 * lat_accel + 0.45 * long_accel - 0.22 * vert_jolt;
                            let wind_flap = 0.008 * airspeed_sq * flutter;
                            (0.04, 1.85, wind_shut + rev_open + g_forces + wind_flap)
                        }
                        _ => (0.0, 0.0, 0.0),
                    };
                    slot.angular_vel += (torque - slot.angular_vel * 1.7) * dt;
                    slot.angle += slot.angular_vel * dt;
                    if slot.angle < min_a {
                        slot.angle = min_a;
                        slot.angular_vel = slot.angular_vel.abs() * 0.32;
                    } else if slot.angle > max_a {
                        slot.angle = max_a;
                        slot.angular_vel = -slot.angular_vel.abs() * 0.32;
                    }
                    if pid == PanelId::DoorL || pid == PanelId::DoorR {
                        // Sheet-steel door elastoplastic flex: very stiff, tiny elastic limit (Â±5Â°),
                        // crisp permanent metallic warp only when slammed or over-stressed.
                        let side = if pid == PanelId::DoorL { 1.0 } else { -1.0 };
                        let target_rot = vec3(
                            (-0.015 - vert_jolt * 0.0022).clamp(-0.07, 0.07),
                            0.0,
                            (side * (0.010 + lat_accel * 0.0020)).clamp(-0.07, 0.07),
                        );
                        let rot_acc = (target_rot - slot.elastic_rot) * 95.0
                            - slot.elastic_rot_vel * 4.2;
                        slot.elastic_rot_vel += rot_acc * dt;
                        slot.elastic_rot =
                            (slot.elastic_rot + slot.elastic_rot_vel * dt).clamp_length_max(0.085);
                        let rot_mag = slot.elastic_rot.length();
                        if rot_mag > 0.065 {
                            let excess = rot_mag - 0.065;
                            let creep = slot.elastic_rot * (excess / rot_mag * dt * 0.35);
                            slot.plastic_rot += creep;
                            slot.elastic_rot -= creep;
                        }
                    }
                    // High-speed airflow catches an open hood and rips it clean off!
                    if pid == PanelId::Hood && slot.angle < -0.90 && forward_speed > 26.0 {
                        if forward_speed >= 36.0 {
                            slot.mount_right = 0.0;
                        } else {
                            let ratio = (forward_speed - 26.0) / 9.0;
                            slot.mount_right =
                                (slot.mount_right - ratio * ratio * dt * 1.6).max(0.0);
                        }
                        if slot.mount_right <= 0.0 {
                            pending_detaches.push((pid, vec3(0.0, 5.5, -4.5)));
                            continue;
                        }
                    }
                }
                PanelStatus::LooseSide { surviving_left } => {
                    let speed = car.velocity.length();
                    let freq = 8.5 + 0.45 * speed;
                    let flutter = (t * freq + i as f32 * 2.1).sin()
                        + 0.45 * (t * (freq * 1.85) + 0.9).cos();

                    if pid.is_dual_mount() {
                        // Inextensible 3D viscoelastic polymer/composite physics:
                        // - Normal driving (gravity, airflow, bumps) excites ONLY the lively elastic spring.
                        // - Viscoelastic shape memory relaxes impact bends (`plastic_rot`) back ~80% toward
                        //   a small permanent residual crease (`residual_rot`), unlike steel doors!
                        let (rot_stiff, rot_damp, max_elastic, recovery_tau, rest_roll, aero_gain) =
                            if pid == PanelId::RearWing {
                                (48.0_f32, 2.4_f32, 0.24_f32, 1.2_f32, -0.06_f32, 0.00022_f32)
                            } else {
                                (30.0_f32, 2.1_f32, 0.38_f32, 1.8_f32, 0.18_f32, 0.00028_f32)
                            };
                        let drop_sgn = if surviving_left { 1.0 } else { -1.0 };
                        let buzz = (speed / 14.0).clamp(0.0, 1.5) * 0.055 * flutter;
                        let aero_pitch = if pid == PanelId::RearWing {
                            -((aero_gain * airspeed_sq).min(0.20)) - 0.03
                        } else {
                            0.03 + (aero_gain * airspeed_sq).min(0.20)
                        };
                        let target_rot = vec3(
                            // Pitch (X): airflow & braking/accel twist
                            aero_pitch - long_accel * 0.016 + buzz,
                            // Yaw (Y): gentle rearward airflow drag + cornering sway
                            -drop_sgn * ((aero_gain * 1.1 * airspeed_sq).min(0.24) - long_accel * 0.014)
                                + lat_accel * 0.018,
                            // Roll (Z): gravity droops broken side downward + vertical bump bounce
                            drop_sgn * (rest_roll + vert_jolt * 0.016 + buzz) + lat_accel * 0.014,
                        );
                        let rot_acc = (target_rot - slot.elastic_rot) * rot_stiff
                            - slot.elastic_rot_vel * rot_damp
                            + vec3(-long_accel * 0.04, lat_accel * 0.04, drop_sgn * vert_jolt * 0.06);
                        slot.elastic_rot_vel += rot_acc * dt;
                        slot.elastic_rot = (slot.elastic_rot + slot.elastic_rot_vel * dt)
                            .clamp_length_max(max_elastic);

                        // Viscoelastic polymer shape-memory recovery back toward small residual crease.
                        let decay = (-dt / recovery_tau).exp();
                        slot.plastic_rot =
                            slot.residual_rot + (slot.plastic_rot - slot.residual_rot) * decay;
                        if !slot.plastic_rot.is_finite() {
                            slot.plastic_rot = Vec3::ZERO;
                        }

                        let total_rot = slot.plastic_rot + slot.elastic_rot;
                        slot.angle = total_rot.z;
                        slot.secondary_angle = total_rot.x;
                    } else {
                        // Dangling mirror on stalk: lively sway on bumps, braking, and turns.
                        let drop_sgn = if surviving_left { -1.0 } else { 1.0 };
                        let g_torque = drop_sgn * (-0.85 * vert_jolt) - 0.55 * lat_accel;
                        let twist_target = drop_sgn * (0.16 + (0.0007 * airspeed_sq).min(0.45))
                            - 0.040 * long_accel
                            + 0.035 * lat_accel
                            + 0.11 * (speed / 16.0).min(1.6) * flutter;
                        let target = drop_sgn * 0.85;
                        let torque = (target - slot.angle) * 14.0
                            - slot.angular_vel * 1.6
                            + g_torque
                            + drop_sgn * (0.016 * airspeed_sq * flutter);
                        slot.angular_vel += torque * dt;
                        slot.angle = (slot.angle + slot.angular_vel * dt).clamp(-1.45, 1.45);
                        slot.secondary_angle +=
                            (twist_target - slot.secondary_angle) * (12.0 * dt).min(1.0);
                    }

                    // Sustained heavy jolts/landings tear off an already-dangling mirror or rear wing.
                    if matches!(pid, PanelId::MirrorL | PanelId::MirrorR) {
                        if filt_total_g >= 7.5 {
                            slot.mount_right = 0.0;
                        } else if filt_total_g > 3.8 {
                            slot.mount_right =
                                (slot.mount_right - (filt_total_g - 3.8) * dt * 0.9).max(0.0);
                        }
                        if slot.mount_right <= 0.0 {
                            let side_sgn = if pid == PanelId::MirrorL { 1.0 } else { -1.0 };
                            pending_detaches.push((pid, vec3(side_sgn * 1.2, 0.8, -1.0)));
                            continue;
                        }
                    } else if pid == PanelId::RearWing {
                        let surviving = if surviving_left {
                            &mut slot.mount_left
                        } else {
                            &mut slot.mount_right
                        };
                        if filt_total_g >= 7.5 {
                            *surviving = 0.0;
                        } else if filt_total_g > 3.8 {
                            *surviving = (*surviving - (filt_total_g - 3.8) * dt * 0.9).max(0.0);
                        }
                        if *surviving <= 0.0 {
                            let kick_x = if surviving_left { 0.8 } else { -0.8 };
                            pending_detaches.push((pid, vec3(kick_x, 1.6, -2.0)));
                            continue;
                        }
                    }
                }
                PanelStatus::Detached => {
                    if let Some(fly) = &mut slot.flying {
                        let half = (slot.geom.max - slot.geom.min) * 0.45;
                        let inv_rot = pose.rotation.inverse();
                        // Wake a resting detached panel if the car drives back into it.
                        if fly.resting {
                            let local_c = inv_rot * (fly.position - pose.position);
                            let pad = half + Vec3::splat(0.05);
                            if (local_c + pad).cmpge(self.body_min).all()
                                && (local_c - pad).cmple(self.body_max).all()
                            {
                                fly.resting = false;
                            } else {
                                continue;
                            }
                        }
                        fly.velocity.y -= GRAVITY * dt;
                        let step_move = fly.velocity * dt;
                        // Bounce detached debris off fixed scenery (trees, walls, poles)
                        if let Some(obs) = obstacles {
                            let corners = panel_box_corners(-half, half, |c| {
                                fly.position + fly.rotation * c
                            });
                            if let Some(hit) = obs.panel_box_hit(&corners, step_move) {
                                let vn = fly.velocity.dot(hit.normal);
                                if vn < 0.0 {
                                    fly.velocity -= hit.normal * (vn * 1.45);
                                    fly.spin += hit.normal.cross(fly.velocity) * 0.4;
                                }
                            }
                        }
                        fly.position += fly.velocity * dt;
                        fly.rotation =
                            (Quat::from_scaled_axis(fly.spin * dt) * fly.rotation).normalize();
                        // Self-collision against the car body hull so detached panels bounce
                        // off and deform the car instead of clipping through it.
                        let corners = panel_box_corners(-half, half, |c| {
                            inv_rot * (fly.position + fly.rotation * c - pose.position)
                        });
                        let mut pmin = Vec3::splat(f32::INFINITY);
                        let mut pmax = Vec3::splat(f32::NEG_INFINITY);
                        for c in corners {
                            pmin = pmin.min(c);
                            pmax = pmax.max(c);
                        }
                        let bmin = self.body_min - Vec3::splat(0.02);
                        let bmax = self.body_max + Vec3::splat(0.02);
                        if pmax.cmpge(bmin).all() && pmin.cmple(bmax).all() {
                            let overlaps = [
                                (bmax.x - pmin.x, Vec3::X),
                                (pmax.x - bmin.x, Vec3::NEG_X),
                                (bmax.y - pmin.y, Vec3::Y),
                                (pmax.y - bmin.y, Vec3::NEG_Y),
                                (bmax.z - pmin.z, Vec3::Z),
                                (pmax.z - bmin.z, Vec3::NEG_Z),
                            ];
                            let (depth, local_normal) = overlaps
                                .into_iter()
                                .min_by(|a, b| a.0.total_cmp(&b.0))
                                .unwrap_or((0.0, Vec3::Y));
                            if depth > 0.0 {
                                let world_normal = (pose.rotation * local_normal).normalize_or_zero();
                                fly.position += world_normal * (depth + 0.015);
                                let v_rel = fly.velocity - vel3;
                                let vn = v_rel.dot(world_normal);
                                if vn < 0.0 {
                                    fly.velocity -= world_normal * (vn * 1.35);
                                    let tangent = v_rel - world_normal * vn;
                                    fly.velocity -= tangent * 0.25;
                                    fly.spin += world_normal.cross(v_rel) * 0.45;
                                    if -vn > 1.5 && slot.hit_cooldown <= 0.0 {
                                        slot.hit_cooldown = 0.09;
                                        let local_point =
                                            (inv_rot * (fly.position - pose.position))
                                                .clamp(self.body_min, self.body_max);
                                        let world_point = pose.position + pose.rotation * local_point;
                                        let energy_j = (0.5 * 14.0 * vn * vn).min(12_000.0);
                                        events.push(PanelCollisionEvent {
                                            local_point,
                                            local_normal: -local_normal,
                                            world_point,
                                            world_normal: -world_normal,
                                            energy_j,
                                            audio_strength: (-vn * 0.55).clamp(0.8, 8.0),
                                            car_dv_xz: Vec2::ZERO,
                                            car_dyaw: 0.0,
                                            is_scrape: false,
                                        });
                                    }
                                }
                            }
                        }
                        let half_h = ((slot.geom.max.y - slot.geom.min.y) * 0.35).max(0.05);
                        if let Some(ground) = terrain.ground(fly.position.xz(), fly.position.y) {
                            let depth = ground.height + half_h - fly.position.y;
                            if depth > 0.0 {
                                fly.position.y += depth;
                                let vn = fly.velocity.dot(ground.normal);
                                if vn < 0.0 {
                                    let rest = if vn < -1.2 { 0.28 } else { 0.0 };
                                    fly.velocity -= ground.normal * (vn * (1.0 + rest));
                                    let tangent =
                                        fly.velocity - ground.normal * fly.velocity.dot(ground.normal);
                                    fly.velocity -= tangent * 0.35;
                                    fly.spin *= 0.72;
                                }
                                if fly.velocity.length_squared() < 0.08
                                    && fly.spin.length_squared() < 0.25
                                {
                                    fly.velocity = Vec3::ZERO;
                                    fly.spin = Vec3::ZERO;
                                    fly.resting = true;
                                }
                            }
                        } else if fly.position.y < -15.0 {
                            fly.resting = true;
                        }
                    }
                    continue;
                }
            }

            // Physicalize open / loose attached panels against scenery obstacles & terrain!
            if pid.is_opening() && self.slots[i].angle.abs() > 0.03 {
                if let Some(ev) = self.resolve_open_panel_collision(
                    pid,
                    prev_angle,
                    car,
                    pose,
                    vel3,
                    terrain,
                    obstacles,
                    dt,
                ) {
                    events.push(ev);
                }
            } else if matches!(self.slots[i].status, PanelStatus::LooseSide { .. }) {
                if let Some(ev) = self.resolve_loose_panel_collision(
                    pid,
                    pose,
                    vel3,
                    terrain,
                    obstacles,
                    dt,
                ) {
                    events.push(ev);
                }
                if let Some(ev) = self.enforce_loose_body_collision(pid, pose) {
                    events.push(ev);
                }
            }
        }
        for (pid, kick) in pending_detaches {
            self.detach_panel(pid, pose, vel3, kick);
        }
        self.resolve_panel_to_panel_collisions(pose, vel3, &mut events);
        events
    }

    pub(super) fn local_matrix(&self, pid: PanelId) -> Option<Mat4> {
        let slot = &self.slots[pid.index()];
        if !slot.geom.present {
            return None;
        }
        match slot.status {
            PanelStatus::Detached => None,
            PanelStatus::Intact | PanelStatus::Unlatched => {
                let mut mat = if slot.angle.abs() > 1e-5 {
                    let p = slot.geom.hinge_pivot;
                    Mat4::from_translation(p)
                        * Mat4::from_quat(Quat::from_axis_angle(slot.geom.hinge_axis, slot.angle))
                        * Mat4::from_translation(-p)
                } else {
                    Mat4::IDENTITY
                };
                // Intact rear wing rides along with the tailgate; side mirrors ride with their doors!
                if pid == PanelId::RearWing {
                    if let Some(tail_mat) = self.local_matrix(PanelId::Tailgate) {
                        mat = tail_mat * mat;
                    }
                } else if pid == PanelId::MirrorL {
                    if let Some(door_mat) = self.local_matrix(PanelId::DoorL) {
                        mat = door_mat * mat;
                    }
                } else if pid == PanelId::MirrorR {
                    if let Some(door_mat) = self.local_matrix(PanelId::DoorR) {
                        mat = door_mat * mat;
                    }
                }
                Some(mat)
            }
            PanelStatus::LooseSide { surviving_left } => {
                let pivot = if pid.is_dual_mount() {
                    if surviving_left {
                        slot.geom.mount_left
                    } else {
                        slot.geom.mount_right
                    }
                } else {
                    slot.geom.hinge_pivot
                };
                let rot = Quat::from_axis_angle(Vec3::Z, slot.angle)
                    * Quat::from_axis_angle(Vec3::Y, slot.secondary_angle);
                let mut mat =
                    Mat4::from_translation(pivot) * Mat4::from_quat(rot) * Mat4::from_translation(-pivot);
                if pid == PanelId::RearWing {
                    if let Some(tail_mat) = self.local_matrix(PanelId::Tailgate) {
                        mat = tail_mat * mat;
                    }
                } else if pid == PanelId::MirrorL {
                    if let Some(door_mat) = self.local_matrix(PanelId::DoorL) {
                        mat = door_mat * mat;
                    }
                } else if pid == PanelId::MirrorR {
                    if let Some(door_mat) = self.local_matrix(PanelId::DoorR) {
                        mat = door_mat * mat;
                    }
                }
                Some(mat)
            }
        }
    }

    /// Transforms for the rigid chassis `CarCollider`: only intact closed panels stay
    /// welded to the rigid body collider. Unlatched, loose, open, or detached panels are
    /// simulated independently by `PanelSystem` so they can never trap the chassis in a
    /// wall or lift the car off the ground.
    pub fn collider_transforms(&self) -> [Option<Mat4>; PANEL_COUNT] {
        std::array::from_fn(|i| {
            let slot = &self.slots[i];
            if !slot.geom.present {
                return Some(Mat4::IDENTITY);
            }
            if slot.status == PanelStatus::Intact
                && !slot.open_requested
                && slot.angle.abs() < 0.03
            {
                Some(Mat4::IDENTITY)
            } else {
                None
            }
        })
    }

    /// Computes dynamic acoustic occlusion (0.0 = open, 1.0 = fully baffled) of the
    /// exhaust tailpipe by a broken/hanging or detached rear bumper.
    pub fn exhaust_occlusion(
        &self,
        exhaust_local: Vec3,
        listener_local: Vec3,
        car_pose: CarPose,
    ) -> f32 {
        let slot = &self.slots[PanelId::RearBumper.index()];
        if !slot.geom.present || slot.status == PanelStatus::Intact {
            return 0.0;
        }
        let corners = match slot.status {
            PanelStatus::LooseSide { .. } => {
                let Some((flex, _)) = self.panel_flex(PanelId::RearBumper) else {
                    return 0.0;
                };
                panel_box_corners(slot.geom.min, slot.geom.max, |c| flex.apply_to_point(c))
            }
            PanelStatus::Detached => {
                let Some(fly) = slot.flying else {
                    return 0.0;
                };
                let inv_rot = car_pose.rotation.inverse();
                let center_local = inv_rot * (fly.position - car_pose.position);
                if center_local.distance_squared(exhaust_local) > 2.5 * 2.5 {
                    return 0.0;
                }
                let half = (slot.geom.max - slot.geom.min) * 0.45;
                panel_box_corners(-half, half, |c| {
                    inv_rot * (fly.position + fly.rotation * c - car_pose.position)
                })
            }
            _ => return 0.0,
        };

        // 5-ray volumetric cone from the exhaust nozzle toward the listener/camera.
        let mut ray_hits = 0u32;
        for offset in [
            Vec3::ZERO,
            vec3(0.07, 0.0, 0.0),
            vec3(-0.07, 0.0, 0.0),
            vec3(0.0, 0.05, 0.0),
            vec3(0.0, -0.05, 0.0),
        ] {
            if segment_hits_box(exhaust_local + offset, listener_local, &corners) {
                ray_hits += 1;
            }
        }
        let ray_occ = ray_hits as f32 / 5.0;

        // 3 short rearward jet rays (-Z) to detect the bumper directly baffling the pipe exit.
        let mut jet_hits = 0u32;
        for offset in [Vec3::ZERO, vec3(0.06, 0.0, 0.0), vec3(-0.06, 0.0, 0.0)] {
            let start = exhaust_local + offset;
            if segment_hits_box(start, start + vec3(0.0, 0.0, -0.28), &corners) {
                jet_hits += 1;
            }
        }
        let jet_occ = jet_hits as f32 / 3.0;

        (ray_occ * 0.70 + jet_occ * 0.55).clamp(0.0, 1.0)
    }

    pub fn local_transforms(&self) -> [Option<Mat4>; PANEL_COUNT] {
        std::array::from_fn(|i| {
            if !self.slots[i].geom.present {
                return Some(Mat4::IDENTITY);
            }
            let pid = match i {
                0 => PanelId::Hood,
                1 => PanelId::Tailgate,
                2 => PanelId::RearWing,
                3 => PanelId::DoorL,
                4 => PanelId::DoorR,
                5 => PanelId::MirrorL,
                6 => PanelId::MirrorR,
                7 => PanelId::FrontBumper,
                _ => PanelId::RearBumper,
            };
            self.local_matrix(pid)
        })
    }

    pub fn rear_aero_scale(&self) -> f32 {
        let slot = &self.slots[PanelId::RearWing.index()];
        if !slot.geom.present {
            return 1.0;
        }
        match slot.status {
            PanelStatus::Intact | PanelStatus::Unlatched => 1.0,
            PanelStatus::LooseSide { .. } => 0.5,
            PanelStatus::Detached => 0.0,
        }
    }

    pub fn panel_transform(&self, pid: PanelId, _car_pose: CarPose) -> Option<PanelTransform> {
        let slot = &self.slots[pid.index()];
        if !slot.geom.present {
            return None;
        }
        if let Some(fly) = slot.flying {
            return Some(PanelTransform::World {
                position: fly.position,
                rotation: fly.rotation,
                pivot: slot.geom.center,
            });
        }
        self.local_matrix(pid).map(PanelTransform::Local)
    }

    /// Returns `(start_local, unit_dir_local, active_length_m)` for a telescoping gas strut,
    /// derived directly from the parent panel's bounds (automatically including `body_offset_m`).
    /// Returns `None` if the parent panel is missing, detached, or closed.
    pub fn strut_placement(&self, role: StrutRole) -> Option<(Vec3, Vec3, f32)> {
        let (pid, sgn, is_rod) = match role {
            StrutRole::HoodLeftBody => (PanelId::Hood, 1.0_f32, false),
            StrutRole::HoodLeftRod => (PanelId::Hood, 1.0_f32, true),
            StrutRole::HoodRightBody => (PanelId::Hood, -1.0_f32, false),
            StrutRole::HoodRightRod => (PanelId::Hood, -1.0_f32, true),
            StrutRole::TailgateLeftBody => (PanelId::Tailgate, 1.0_f32, false),
            StrutRole::TailgateLeftRod => (PanelId::Tailgate, 1.0_f32, true),
            StrutRole::TailgateRightBody => (PanelId::Tailgate, -1.0_f32, false),
            StrutRole::TailgateRightRod => (PanelId::Tailgate, -1.0_f32, true),
        };
        let slot = &self.slots[pid.index()];
        if !slot.geom.present || slot.status == PanelStatus::Detached || slot.angle.abs() < 0.015 {
            return None;
        }
        let mat = self.local_matrix(pid)?;
        let geom = slot.geom;
        let (body_anchor, panel_anchor, nominal_cyl) = match pid {
            PanelId::Hood => (
                vec3(sgn * 0.50, geom.min.y + 0.02, geom.min.z + 0.60),
                vec3(sgn * 0.50, geom.min.y + 0.19, geom.min.z + 0.34),
                0.30_f32,
            ),
            PanelId::Tailgate => (
                vec3(sgn * 0.56, geom.min.y + 0.28, geom.max.z - 0.42),
                vec3(sgn * 0.56, geom.min.y + 0.52, geom.max.z - 0.22),
                0.30_f32,
            ),
            _ => return None,
        };
        let live_panel = mat.transform_point3(panel_anchor);
        let delta = live_panel - body_anchor;
        let dist = delta.length();
        if dist < 0.05 {
            return None;
        }
        let dir = delta / dist;
        let cyl_len = nominal_cyl.min(dist * 0.94);
        let rod_len = (dist - cyl_len + 0.035).clamp(0.02, dist * 0.94);
        if is_rod {
            Some((live_panel, -dir, rod_len))
        } else {
            Some((body_anchor, dir, cyl_len))
        }
    }

    pub fn latch_triggers(&self, car_pose: CarPose) -> Vec<LatchTrigger> {
        let mut out = Vec::with_capacity(4);
        for (pid, label) in [
            (PanelId::Hood, "Capot"),
            (PanelId::Tailgate, "Hayon"),
            (PanelId::DoorL, "Porte G"),
            (PanelId::DoorR, "Porte D"),
        ] {
            let slot = &self.slots[pid.index()];
            if !slot.geom.present || slot.status == PanelStatus::Detached {
                continue;
            }
            let Some(mat) = self.local_matrix(pid) else {
                continue;
            };
            let local_pos = mat.transform_point3(slot.geom.latch_local);
            let local_norm = mat.transform_vector3(slot.geom.latch_normal).normalize_or_zero();
            out.push(LatchTrigger {
                id: pid,
                label,
                world_pos: car_pose.position + car_pose.rotation * local_pos,
                world_normal: (car_pose.rotation * local_norm).normalize_or_zero(),
                is_open: slot.open_requested || slot.angle.abs() > slot.geom.open_angle_rad.abs() * 0.4,
                is_unlatched: slot.status == PanelStatus::Unlatched,
            });
        }
        out
    }

    /// BeamNG-style interactive green latch triggers: hover highlights in bright green,
    /// left-click toggles that individual opening panel.
    pub fn interact_and_draw_latches(&mut self, camera: &Camera3D, car_pose: CarPose) {
        if camera.position.distance(car_pose.position) > 14.0 {
            return;
        }
        let matrix = camera.matrix();
        let (mx, my) = mouse_position();
        let mouse = vec2(mx, my);
        let sw = screen_width();
        let sh = screen_height();

        let triggers = self.latch_triggers(car_pose);
        let mut projected: Vec<(LatchTrigger, Vec2, f32)> = Vec::with_capacity(triggers.len());
        let mut hovered: Option<(usize, f32)> = None;

        for trig in triggers {
            let to_cam = (camera.position - trig.world_pos).normalize_or_zero();
            if to_cam.dot(trig.world_normal) < -0.25 {
                continue;
            }
            let clip = matrix * trig.world_pos.extend(1.0);
            if clip.w <= 0.0 || clip.z < 0.0 || clip.z > clip.w {
                continue;
            }
            let screen = vec2(
                (1.0 + clip.x / clip.w) * sw * 0.5,
                (1.0 - clip.y / clip.w) * sh * 0.5,
            );
            if screen.x < 8.0 || screen.x > sw - 8.0 || screen.y < 8.0 || screen.y > sh - 8.0 {
                continue;
            }
            let dist = screen.distance(mouse);
            let idx = projected.len();
            projected.push((trig, screen, dist));
            if dist <= 24.0 && hovered.is_none_or(|(_, best)| dist < best) {
                hovered = Some((idx, dist));
            }
        }

        let mut clicked = None;
        for (idx, (trig, screen, dist)) in projected.into_iter().enumerate() {
            let is_hovered = hovered.is_some_and(|(h, _)| h == idx);
            if is_hovered {
                let half = 10.0;
                draw_rectangle(
                    screen.x - half,
                    screen.y - half,
                    half * 2.0,
                    half * 2.0,
                    color_u8!(52, 224, 92, 220),
                );
                draw_rectangle_lines(
                    screen.x - half - 1.5,
                    screen.y - half - 1.5,
                    half * 2.0 + 3.0,
                    half * 2.0 + 3.0,
                    2.0,
                    color_u8!(230, 255, 236, 255),
                );
                let action = if trig.is_unlatched {
                    "DÃ©verrouillÃ©"
                } else if trig.is_open {
                    "Fermer"
                } else {
                    "Ouvrir"
                };
                let text = format!("{} ({})", trig.label, action);
                let dims = measure_text(&text, None, 17, 1.0);
                let bx = screen.x - dims.width * 0.5 - 6.0;
                let by = screen.y - half - dims.height - 12.0;
                draw_rectangle(
                    bx,
                    by,
                    dims.width + 12.0,
                    dims.height + 8.0,
                    color_u8!(12, 22, 16, 205),
                );
                draw_rectangle_lines(
                    bx,
                    by,
                    dims.width + 12.0,
                    dims.height + 8.0,
                    1.5,
                    color_u8!(52, 224, 92, 235),
                );
                draw_text(
                    &text,
                    bx + 6.0,
                    by + dims.offset_y + 4.0,
                    17.0,
                    color_u8!(236, 255, 240, 255),
                );
                if is_mouse_button_pressed(MouseButton::Left) {
                    clicked = Some(trig.id);
                }
            } else {
                let prox = (1.0 - (dist / 220.0).clamp(0.0, 1.0)) * 0.55 + 0.25;
                let half = 7.0;
                draw_rectangle(
                    screen.x - half,
                    screen.y - half,
                    half * 2.0,
                    half * 2.0,
                    Color::new(0.08, 0.12, 0.10, prox * 0.65),
                );
                draw_rectangle_lines(
                    screen.x - half,
                    screen.y - half,
                    half * 2.0,
                    half * 2.0,
                    1.5,
                    Color::new(0.85, 0.96, 0.88, prox),
                );
                draw_circle(screen.x, screen.y, 2.0, Color::new(0.45, 0.95, 0.55, prox));
            }
        }
        if let Some(id) = clicked {
            self.toggle_panel(id);
        }
    }
}

