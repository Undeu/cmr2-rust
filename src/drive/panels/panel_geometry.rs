use glam::*;
use serde::{Deserialize, Serialize};
use crate::drive::{damage::VolumeShape, obstacles::CarPose};
use super::{PanelId, PanelMaterial, PanelSystem};

#[derive(Clone, Copy, Debug)]
pub(super) struct PanelGeometry {
    pub(super) present: bool,
    pub(super) min: Vec3,
    pub(super) max: Vec3,
    pub(super) center: Vec3,
    pub(super) hinge_pivot: Vec3,
    pub(super) hinge_axis: Vec3,
    pub(super) open_angle_rad: f32,
    pub(super) mount_left: Vec3,
    pub(super) mount_right: Vec3,
    pub(super) mount_left_vol: VolumeShape,
    pub(super) mount_right_vol: VolumeShape,
    pub(super) latch_local: Vec3,
    pub(super) latch_normal: Vec3,
    pub(super) latch_radius: f32,
    pub(super) latch_vol: Option<VolumeShape>,
    pub(super) material_override: Option<PanelMaterial>,
}

impl Default for PanelGeometry {
    fn default() -> Self {
        let zero_box = VolumeShape::Box {
            min: Vec3::ZERO,
            max: Vec3::ZERO,
        };
        Self {
            present: false,
            min: Vec3::ZERO,
            max: Vec3::ZERO,
            center: Vec3::ZERO,
            hinge_pivot: Vec3::ZERO,
            hinge_axis: Vec3::X,
            open_angle_rad: 0.0,
            mount_left: Vec3::ZERO,
            mount_right: Vec3::ZERO,
            mount_left_vol: zero_box,
            mount_right_vol: zero_box,
            latch_local: Vec3::ZERO,
            latch_normal: Vec3::Y,
            latch_radius: 0.0,
            latch_vol: None,
            material_override: None,
        }
    }
}

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct PanelNodeMapping {
    pub node: String,
    pub panel: PanelId,
}

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct PanelAnchorOverride {
    pub panel: PanelId,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub material: Option<PanelMaterial>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hinge_pivot: Option<[f32; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hinge_axis: Option<[f32; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub open_angle_deg: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mount_left: Option<[f32; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mount_right: Option<[f32; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub latch_local: Option<[f32; 3]>,
}

#[derive(Clone, Debug, Default, Deserialize, Serialize)]
#[serde(default, deny_unknown_fields)]
pub(crate) struct PanelsSpec {
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub nodes: Vec<PanelNodeMapping>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub overrides: Vec<PanelAnchorOverride>,
}

impl PanelsSpec {
    pub(crate) fn validate(&self) -> crate::Result<()> {
        for m in &self.nodes {
            if m.node.trim().is_empty() {
                return Err("panels.nodes[].node ne peut pas être vide".into());
            }
        }
        for o in &self.overrides {
            if let Some(axis) = o.hinge_axis {
                let v = Vec3::from_array(axis);
                if !v.is_finite() || v.length_squared() < 1e-6 {
                    return Err("panels.overrides[].hinge_axis doit être un vecteur non nul".into());
                }
            }
            for opt in [o.hinge_pivot, o.mount_left, o.mount_right, o.latch_local] {
                if let Some(v) = opt
                    && v.iter().any(|c| !c.is_finite())
                {
                    return Err("panels.overrides[] contient une coordonnée non finie".into());
                }
            }
            if let Some(deg) = o.open_angle_deg
                && !deg.is_finite()
            {
                return Err("panels.overrides[].open_angle_deg doit être fini".into());
            }
        }
        Ok(())
    }

    pub(crate) fn resolve_model_name(&self, name: &str) -> Option<PanelId> {
        let lower = name.to_ascii_lowercase();
        self.nodes
            .iter()
            .find(|m| {
                let key = m.node.to_ascii_lowercase();
                lower == key || lower.starts_with(&key)
            })
            .map(|m| m.panel)
    }
}


impl PanelSystem {
    pub(super) fn panel_world_corners(&self, pid: PanelId, car_pose: CarPose) -> Option<[Vec3; 8]> {
        let geom = self.slots[pid.index()].geom;
        let mat = self.local_matrix(pid)?;
        // Trim slightly on the hinge side so the hinge seam doesn't self-trigger against body clearances
        let mut mn = geom.min;
        let mut mx = geom.max;
        match pid {
            PanelId::DoorL | PanelId::DoorR => {
                mx.z -= 0.08;
            }
            PanelId::Hood => {
                mn.z += 0.08;
            }
            PanelId::Tailgate => {
                mx.z -= 0.08;
            }
            _ => {}
        }
        Some(panel_box_corners(mn, mx, |c| {
            car_pose.position + car_pose.rotation * mat.transform_point3(c)
        }))
    }
}

pub(super) fn panel_box_corners(min: Vec3, max: Vec3, map: impl Fn(Vec3) -> Vec3) -> [Vec3; 8] {
    [
        map(vec3(min.x, min.y, min.z)),
        map(vec3(max.x, min.y, min.z)),
        map(vec3(max.x, max.y, min.z)),
        map(vec3(min.x, max.y, min.z)),
        map(vec3(min.x, min.y, max.z)),
        map(vec3(max.x, min.y, max.z)),
        map(vec3(max.x, max.y, max.z)),
        map(vec3(min.x, max.y, max.z)),
    ]
}

pub(super) fn segment_hits_box(start: Vec3, end: Vec3, corners: &[Vec3; 8]) -> bool {
    const BOX_TRIS: [[usize; 3]; 12] = [
        [0, 2, 1], [0, 3, 2], // min-z
        [4, 5, 6], [4, 6, 7], // max-z
        [0, 1, 5], [0, 5, 4], // min-y
        [3, 7, 6], [3, 6, 2], // max-y
        [0, 4, 7], [0, 7, 3], // min-x
        [1, 2, 6], [1, 6, 5], // max-x
    ];
    let dir = end - start;
    if dir.length_squared() < 1e-10 {
        return false;
    }
    for [ia, ib, ic] in BOX_TRIS {
        let a = corners[ia];
        let e1 = corners[ib] - a;
        let e2 = corners[ic] - a;
        let p = dir.cross(e2);
        let det = e1.dot(p);
        if det.abs() < 1e-8 {
            continue;
        }
        let inv_det = 1.0 / det;
        let s = start - a;
        let u = s.dot(p) * inv_det;
        if !(0.0..=1.0).contains(&u) {
            continue;
        }
        let q = s.cross(e1);
        let v = dir.dot(q) * inv_det;
        if v < 0.0 || u + v > 1.0 {
            continue;
        }
        let t = e2.dot(q) * inv_det;
        if (0.0..=1.0).contains(&t) {
            return true;
        }
    }
    false
}
