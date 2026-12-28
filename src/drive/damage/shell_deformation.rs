use std::collections::HashMap;
use glam::*;
use super::{
    DamageSpec, ImpactDeformation, PART_COUNT, REF_MASS_KG, ShellLayer,
    VehicleArchitecture, VirtualModule, VolumeShape,
    virtual_modules::{apply_module_overrides, build_virtual_modules, evaluate_modules},
};

#[derive(Clone, Copy, Debug)]
pub(super) struct ShellNode {
    pub(super) rest: Vec3,
    offset: Vec3,
    max_dent: f32,
    cell_proximity: f32,
    layer: ShellLayer,
    guard_node_x: Option<usize>,
    guard_node_y: Option<usize>,
    guard_node_z: Option<usize>,
}

fn build_survival_cell_volumes(
    nodes: &[ShellNode],
    min: Vec3,
    max: Vec3,
    center: Vec3,
    wheel_centers: [Vec3; 4],
) -> Vec<VolumeShape> {
    let mut cage_min = Vec3::splat(f32::INFINITY);
    let mut cage_max = Vec3::splat(f32::NEG_INFINITY);
    let mut cage_count = 0usize;
    for node in nodes {
        if node.layer == ShellLayer::Rollcage {
            cage_min = cage_min.min(node.rest);
            cage_max = cage_max.max(node.rest);
            cage_count += 1;
        }
    }
    if cage_count > 0 {
        let cage_mid_y = 0.5 * (cage_min.y + cage_max.y);
        let mut lower_min = Vec3::splat(f32::INFINITY);
        let mut lower_max = Vec3::splat(f32::NEG_INFINITY);
        let mut upper_min = Vec3::splat(f32::INFINITY);
        let mut upper_max = Vec3::splat(f32::NEG_INFINITY);
        for node in nodes {
            if node.layer != ShellLayer::Rollcage {
                continue;
            }
            if node.rest.y <= cage_mid_y + 0.05 {
                lower_min = lower_min.min(node.rest);
                lower_max = lower_max.max(node.rest);
            }
            if node.rest.y >= cage_mid_y - 0.05 {
                upper_min = upper_min.min(node.rest);
                upper_max = upper_max.max(node.rest);
            }
        }
        let mut volumes = Vec::with_capacity(2);
        if lower_min.is_finite() {
            volumes.push(VolumeShape::Box {
                min: vec3(lower_min.x, cage_min.y, lower_min.z),
                max: vec3(lower_max.x, cage_mid_y, lower_max.z),
            });
        } else {
            volumes.push(VolumeShape::Box {
                min: cage_min,
                max: cage_max,
            });
        }
        if upper_min.is_finite() {
            volumes.push(VolumeShape::Box {
                min: vec3(upper_min.x, cage_mid_y, upper_min.z),
                max: vec3(upper_max.x, cage_max.y, upper_max.z),
            });
        }
        return volumes;
    }

    // Fallback virtual FIA survival cell for cars without an explicit `arceau_*` mesh
    // (only when the shell represents a full 3D car body, leaving narrow 2D slices untouched).
    let size = max - min;
    if size.z < 1.5 || size.x < 0.8 || size.y < 0.6 {
        return Vec::new();
    }
    let half = size * 0.5;
    let (front_z, rear_z) = if wheel_centers.iter().all(|w| w.length_squared() < 1e-4) {
        (center.z + half.z * 0.58, center.z - half.z * 0.58)
    } else {
        (
            0.5 * (wheel_centers[0].z + wheel_centers[1].z),
            0.5 * (wheel_centers[2].z + wheel_centers[3].z),
        )
    };
    let wb = (front_z - rear_z).abs().max(1.2);
    let cabin_min_z = rear_z.min(front_z) + 0.12 * wb;
    let cabin_max_z = front_z.max(rear_z) - 0.16 * wb;
    if cabin_max_z <= cabin_min_z + 0.20 {
        return Vec::new();
    }
    vec![
        VolumeShape::Box {
            min: vec3(-half.x * 0.78, min.y + 0.08, cabin_min_z),
            max: vec3(half.x * 0.78, center.y + 0.06, cabin_max_z),
        },
        VolumeShape::Box {
            min: vec3(-half.x * 0.62, center.y, cabin_min_z + 0.05),
            max: vec3(half.x * 0.62, max.y - 0.04, cabin_max_z - 0.08),
        },
    ]
}

fn clamp_against_inner_guards(
    nodes: &[ShellNode],
    center_z: f32,
    idx: usize,
    offset: Vec3,
) -> Vec3 {
    let node = nodes[idx];
    let mut clamped = offset.clamp_length_max(node.max_dent);
    if node.layer != ShellLayer::Exterior {
        return clamped;
    }
    let mut candidate = node.rest + clamped;
    if let Some(gx) = node.guard_node_x {
        let g = nodes[gx];
        let min_abs_x = (g.rest.x + g.offset.x).abs() + 0.030;
        if node.rest.x.abs() > min_abs_x && candidate.x.abs() < min_abs_x {
            candidate.x = node.rest.x.signum() * min_abs_x;
        }
    }
    if let Some(gy) = node.guard_node_y {
        let g = nodes[gy];
        let min_y = g.rest.y + g.offset.y + 0.025;
        if node.rest.y > min_y && candidate.y < min_y {
            candidate.y = min_y;
        }
    }
    if let Some(gz) = node.guard_node_z {
        let g = nodes[gz];
        let rest_rel_z = node.rest.z - center_z;
        let g_rel_z = g.rest.z + g.offset.z - center_z;
        let min_abs_z = g_rel_z.abs() + 0.030;
        let cand_rel_z = candidate.z - center_z;
        if rest_rel_z.abs() > min_abs_z && cand_rel_z.abs() < min_abs_z {
            candidate.z = center_z + rest_rel_z.signum() * min_abs_z;
        }
    }
    clamped = (candidate - node.rest).clamp_length_max(node.max_dent);
    clamped
}


#[derive(Clone, Debug)]
pub(crate) struct ShellDeformation {
    pub(super) nodes: Vec<ShellNode>,
    seam_neighbors: Vec<Vec<(usize, f32)>>,
    modules: Vec<VirtualModule>,
    min: Vec3,
    max: Vec3,
    center: Vec3,
    version: u32,
    shell_yield_j: Option<f32>,
    survival_cell_stiffness: f32,
}

impl Default for ShellDeformation {
    fn default() -> Self {
        Self {
            nodes: Vec::new(),
            seam_neighbors: Vec::new(),
            modules: Vec::new(),
            min: Vec3::ZERO,
            max: Vec3::ZERO,
            center: Vec3::ZERO,
            version: 0,
            shell_yield_j: None,
            survival_cell_stiffness: 1.0,
        }
    }
}

impl ShellDeformation {
    pub fn from_body_positions(
        positions: impl IntoIterator<Item = (Vec3, ShellLayer)>,
        wheel_centers: [Vec3; 4],
        wheel_radii: [f32; 4],
    ) -> (Self, Vec<usize>) {
        Self::from_body_positions_with_architecture(
            positions,
            wheel_centers,
            wheel_radii,
            VehicleArchitecture::FrontEngineAwd,
        )
    }

    pub fn from_body_positions_with_architecture(
        positions: impl IntoIterator<Item = (Vec3, ShellLayer)>,
        wheel_centers: [Vec3; 4],
        wheel_radii: [f32; 4],
        arch: VehicleArchitecture,
    ) -> (Self, Vec<usize>) {
        Self::from_body_positions_with_config(positions, wheel_centers, wheel_radii, arch, None)
    }

    pub fn from_body_positions_with_config(
        positions: impl IntoIterator<Item = (Vec3, ShellLayer)>,
        wheel_centers: [Vec3; 4],
        wheel_radii: [f32; 4],
        arch: VehicleArchitecture,
        damage_spec: Option<&DamageSpec>,
    ) -> (Self, Vec<usize>) {
        let mut map: HashMap<(ShellLayer, [i32; 3]), usize> = HashMap::new();
        let mut nodes = Vec::new();
        let mut vertex_to_node = Vec::new();
        let mut min = Vec3::splat(f32::INFINITY);
        let mut max = Vec3::splat(f32::NEG_INFINITY);

        for (pos, layer) in positions {
            if layer == ShellLayer::Exterior {
                min = min.min(pos);
                max = max.max(pos);
            }
            let key = (
                layer,
                [
                    (pos.x * 1000.0).round() as i32,
                    (pos.y * 1000.0).round() as i32,
                    (pos.z * 1000.0).round() as i32,
                ],
            );
            let index = *map.entry(key).or_insert_with(|| {
                let id = nodes.len();
                nodes.push(ShellNode {
                    rest: pos,
                    offset: Vec3::ZERO,
                    max_dent: 0.22,
                    cell_proximity: 0.0,
                    layer,
                    guard_node_x: None,
                    guard_node_y: None,
                    guard_node_z: None,
                });
                id
            });
            vertex_to_node.push(index);
        }

        if nodes.is_empty() {
            return (Self::default(), vertex_to_node);
        }
        if !min.is_finite() {
            for node in &nodes {
                min = min.min(node.rest);
                max = max.max(node.rest);
            }
        }

        let center = (min + max) * 0.5;
        let cell_volumes = build_survival_cell_volumes(&nodes, min, max, center, wheel_centers);
        for node in &mut nodes {
            match node.layer {
                ShellLayer::Rollcage => {
                    node.cell_proximity = 1.0;
                    node.max_dent = 0.055;
                }
                ShellLayer::Interior => {
                    node.cell_proximity = 1.0;
                    node.max_dent = 0.045;
                }
                ShellLayer::Exterior => {
                    let d_cell = cell_volumes
                        .iter()
                        .map(|v| v.signed_distance(node.rest))
                        .fold(f32::INFINITY, f32::min);
                    let proximity = if d_cell.is_finite() {
                        let t = ((d_cell - 0.08) / 0.34).clamp(0.0, 1.0);
                        1.0 - t * t * (3.0 - 2.0 * t)
                    } else {
                        0.0
                    };
                    node.cell_proximity = proximity;
                    node.max_dent = 0.36 * (1.0 - proximity) + 0.09 * proximity;
                }
            }
        }
        let mut modules = build_virtual_modules(min, max, center, wheel_centers, wheel_radii, arch);
        if let Some(spec) = damage_spec {
            apply_module_overrides(&mut modules, spec);
        }
        let thresholds = damage_spec.and_then(|s| s.thresholds.as_ref());
        let shell_yield_j = thresholds.and_then(|t| t.shell_yield_j);
        let survival_cell_stiffness = thresholds
            .and_then(|t| t.survival_cell_stiffness)
            .unwrap_or(1.0);

        // Precompute proximity seam-coupling neighbors across ALL exterior nodes (within 18 cm)
        // so undertray, sills, wheel-arch liners, fenders, and bumpers deform cohesively
        // without opening gaps or poking through adjacent strips.
        let mut seam_neighbors: Vec<Vec<(usize, f32)>> = vec![Vec::new(); nodes.len()];
        let ext_indices: Vec<usize> = nodes
            .iter()
            .enumerate()
            .filter(|(_, n)| n.layer == ShellLayer::Exterior)
            .map(|(idx, _)| idx)
            .collect();
        for a in 0..ext_indices.len() {
            let i = ext_indices[a];
            let pi = nodes[i].rest;
            for &j in &ext_indices[a + 1..] {
                let d = pi.distance(nodes[j].rest);
                if d <= 0.18 {
                    let w = if d <= 0.04 {
                        1.0
                    } else {
                        let t = 1.0 - d / 0.18;
                        t * t * 0.75
                    };
                    seam_neighbors[i].push((j, w));
                    seam_neighbors[j].push((i, w));
                }
            }
        }

        // Precompute inner survival-cell guard nodes so crushed exterior panels
        // stop outside the rollcage and interior instead of clipping through them.
        let inner_nodes: Vec<(usize, Vec3)> = nodes
            .iter()
            .enumerate()
            .filter(|(_, n)| n.layer != ShellLayer::Exterior)
            .map(|(idx, n)| (idx, n.rest))
            .collect();
        if !inner_nodes.is_empty() {
            for node in &mut nodes {
                if node.layer != ShellLayer::Exterior {
                    continue;
                }
                let mut best_x: Option<(usize, f32)> = None;
                let mut best_y: Option<(usize, f32)> = None;
                let mut best_z: Option<(usize, f32)> = None;
                let rest_rel_z = node.rest.z - center.z;
                for &(j, inner) in &inner_nodes {
                    if (inner.z - node.rest.z).abs() < 0.28 {
                        if inner.x * node.rest.x > 0.0
                            && inner.x.abs() + 0.02 < node.rest.x.abs()
                            && (inner.y - node.rest.y).abs() < 0.22
                        {
                            if best_x.is_none_or(|(_, bx)| inner.x.abs() > bx) {
                                best_x = Some((j, inner.x.abs()));
                            }
                        }
                        if inner.y + 0.02 < node.rest.y && (inner.x - node.rest.x).abs() < 0.22 {
                            if best_y.is_none_or(|(_, by)| inner.y > by) {
                                best_y = Some((j, inner.y));
                            }
                        }
                    }
                    let inner_rel_z = inner.z - center.z;
                    if inner_rel_z * rest_rel_z > 0.0
                        && inner_rel_z.abs() + 0.02 < rest_rel_z.abs()
                        && (inner.z - node.rest.z).abs() < 0.35
                        && (inner.x - node.rest.x).abs() < 0.22
                        && (inner.y - node.rest.y).abs() < 0.22
                    {
                        if best_z.is_none_or(|(_, bz)| inner_rel_z.abs() > bz) {
                            best_z = Some((j, inner_rel_z.abs()));
                        }
                    }
                }
                node.guard_node_x = best_x.map(|(j, _)| j);
                node.guard_node_y = best_y.map(|(j, _)| j);
                node.guard_node_z = best_z.map(|(j, _)| j);
            }
        }

        (
            Self {
                nodes,
                seam_neighbors,
                modules,
                min,
                max,
                center,
                version: 0,
                shell_yield_j,
                survival_cell_stiffness,
            },
            vertex_to_node,
        )
    }

    pub fn version(&self) -> u32 {
        self.version
    }

    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    pub fn offset(&self, node: usize) -> Vec3 {
        self.nodes.get(node).map_or(Vec3::ZERO, |n| n.offset)
    }

    pub fn virtual_modules(&self) -> &[VirtualModule] {
        &self.modules
    }

    pub fn node_part_weights(&self, node: usize) -> [f32; PART_COUNT] {
        self.nodes.get(node).map_or([0.0; PART_COUNT], |n| {
            evaluate_modules(&self.modules, n.rest + n.offset).0
        })
    }

    pub fn node_corner_weights(&self, node: usize) -> [f32; 4] {
        self.nodes
            .get(node)
            .map_or([0.0; 4], |n| evaluate_modules(&self.modules, n.rest + n.offset).1)
    }

    pub fn node_mech_coupling(&self, node: usize) -> f32 {
        self.nodes
            .get(node)
            .map_or(0.0, |n| evaluate_modules(&self.modules, n.rest + n.offset).2)
    }

    /// Samples the 3D virtual-volume mechanical damage distribution at `local_point`
    /// (used as fallback when an impact transfers energy without moving exterior vertices).
    pub fn sample_distribution(&self, local_point: Vec3, _radius: f32) -> ImpactDeformation {
        let mut out = ImpactDeformation::default();
        let (pw, cw, mc) = evaluate_modules(&self.modules, local_point);
        out.part_shares = pw;
        out.corner_shares = cw;
        out.mech_coupling = mc;
        out.side_bias = if local_point.x >= 0.0 { 1.0 } else { -1.0 };
        out
    }

    pub fn dent_ratio(&self, node: usize) -> f32 {
        self.nodes.get(node).map_or(0.0, |n| {
            if n.max_dent > 0.0 {
                (n.offset.length() / n.max_dent).clamp(0.0, 1.0)
            } else {
                0.0
            }
        })
    }

    pub fn center(&self) -> Vec3 {
        self.center
    }

    pub fn half_extents(&self) -> Vec3 {
        ((self.max - self.min) * 0.5).max(Vec3::splat(0.1))
    }

    pub fn offsets(&self) -> Vec<Vec3> {
        self.nodes.iter().map(|n| n.offset).collect()
    }

    pub fn restore_offsets(&mut self, offsets: &[Vec3]) {
        let mut changed = false;
        for (node, &offset) in self.nodes.iter_mut().zip(offsets) {
            if node.offset != offset {
                node.offset = offset;
                changed = true;
            }
        }
        if changed {
            self.version = self.version.wrapping_add(1);
        }
    }

    pub fn reset(&mut self) {
        let mut changed = false;
        for node in &mut self.nodes {
            if node.offset != Vec3::ZERO {
                node.offset = Vec3::ZERO;
                changed = true;
            }
        }
        if changed {
            self.version = self.version.wrapping_add(1);
        }
    }

    /// Pure geometric body damage in `0.0..=1.0`, derived from exterior shell
    /// displacement (plus extra weight if the rollcage survival cell deformed),
    /// so adding detailed interior geometry never dilutes the percentage.
    pub fn body_damage_ratio(&self) -> f32 {
        let mut ext_total = 0.0_f32;
        let mut ext_count = 0usize;
        let mut cage_total = 0.0_f32;
        let mut cage_count = 0usize;
        for node in &self.nodes {
            match node.layer {
                ShellLayer::Exterior => {
                    ext_total += node.offset.length();
                    ext_count += 1;
                }
                ShellLayer::Rollcage => {
                    cage_total += node.offset.length();
                    cage_count += 1;
                }
                ShellLayer::Interior => {}
            }
        }
        if ext_count == 0 {
            return 0.0;
        }
        let ext_ratio = ext_total / (ext_count as f32 * 0.026);
        let cage_bonus = if cage_count > 0 {
            (cage_total / (cage_count as f32 * 0.030)) * 0.35
        } else {
            0.0
        };
        (ext_ratio + cage_bonus).clamp(0.0, 1.0)
    }

    #[cfg(test)]
    pub fn body_damage_percent(&self) -> f32 {
        self.body_damage_ratio() * 100.0
    }

    /// Front aerodynamic downforce scale in `0.0..=1.0` derived from front-nose
    /// exterior deformation. Calibrated so an ~84 km/h (~313 kJ) frontal tree
    /// impact reduces front downforce by 50%.
    pub fn front_aero_scale(&self) -> f32 {
        const FRONT_AERO_FULL_LOSS_DENT_M: f32 = 0.232;
        let half = self.half_extents();
        let mut total = 0.0_f32;
        let mut count = 0usize;
        for node in &self.nodes {
            if node.layer != ShellLayer::Exterior {
                continue;
            }
            let rel_z = (node.rest.z - self.center.z) / half.z;
            if rel_z > 0.45 {
                total += node.offset.length();
                count += 1;
            }
        }
        if count == 0 {
            return 1.0;
        }
        let mean_dent = total / count as f32;
        (1.0 - mean_dent / FRONT_AERO_FULL_LOSS_DENT_M).clamp(0.0, 1.0)
    }

    /// Maximum exterior vertex displacement within one of the four window zones
    /// (0: left, 1: right, 2: front, 3: rear).
    pub fn window_zone_max_dent(&self, zone: usize) -> f32 {
        let mut peak = 0.0_f32;
        for node in &self.nodes {
            if node.layer != ShellLayer::Exterior || node.rest.y < self.center.y - 0.05 {
                continue;
            }
            let z = super::super::effects::window_zone(node.rest);
            if z == zone {
                peak = peak.max(node.offset.length());
            }
        }
        peak
    }

    /// Peak exterior vertex displacement within `radius` meters of `local_point`.
    pub fn max_dent_near(&self, local_point: Vec3, radius: f32) -> f32 {
        let r2 = radius * radius;
        let mut peak = 0.0_f32;
        for node in &self.nodes {
            if node.layer == ShellLayer::Exterior && node.rest.distance_squared(local_point) <= r2 {
                peak = peak.max(node.offset.length());
            }
        }
        peak
    }

    /// Applies a localized plastic impact in car-local coordinates using a
    /// Campbell / NHTSA WinSMASH 2007 quadratic energy-crush law:
    /// `E(c) = 0.5 * (D0 + D1 * c)^2` with cumulative energy-conserving work-hardening.
    pub fn apply_impact(
        &mut self,
        local_point: Vec3,
        local_normal: Vec3,
        energy_j: f32,
        chassis_mass_kg: f32,
    ) -> ImpactDeformation {
        let mut out = ImpactDeformation::default();
        if self.nodes.is_empty()
            || !energy_j.is_finite()
            || energy_j <= 0.0
            || !local_point.is_finite()
            || !local_normal.is_finite()
        {
            return out;
        }
        let inward = (self.center - local_point).normalize_or_zero();
        let push_dir = if local_normal.length_squared() > 1e-4 {
            (local_normal.normalize() * 0.72 + inward * 0.28).normalize_or_zero()
        } else {
            inward
        };
        if push_dir == Vec3::ZERO {
            return out;
        }

        let half = self.half_extents();
        // Scale structural stiffness with vehicle mass so lighter cars (e.g. 690 kg Mini)
        // crush similarly to heavier cars against rigid walls, yet deform more from fixed-energy props.
        let mass_scale = (chassis_mass_kg / REF_MASS_KG).clamp(0.45, 2.0).powf(0.42);

        // Uniform exterior stiffness across front, sides, rear, roof, and wing.
        let base_d0 = self.shell_yield_j.map_or(52.0, |y| (2.0 * y).sqrt());
        let (ext_d0, ext_d1) = (base_d0 * mass_scale, 1700.0 * mass_scale);

        let ext_e0 = 0.5 * ext_d0 * ext_d0;
        if energy_j <= ext_e0 {
            return out;
        }

        // Survival-cell internal layers (FIA Appendix J multipoint rollcage & interior).
        let cell_k = self.survival_cell_stiffness;
        let cage_d0 = (2.0 * 55_000.0_f32).sqrt() * mass_scale * cell_k;
        let cage_d1 = 7500.0 * mass_scale * cell_k;
        let int_d0 = (2.0 * 42_000.0_f32).sqrt() * mass_scale * cell_k;
        let int_d1 = 8000.0 * mass_scale * cell_k;

        let e_sqrt = (2.0 * energy_j).sqrt();
        let c_peak = ((e_sqrt - ext_d0).max(0.0) / ext_d1).min(0.36);
        // Whole-chassis propagation radius (4.5 m) with a steep exponential local core
        // (crisp dent) + subtle long-range structural G-shock tail across the car.
        let ext_radius = 4.5_f32;
        let ext_lambda = (0.18 + (e_sqrt - ext_d0).max(0.0) * 0.00012).clamp(0.18, 0.28);
        let inner_radius = (0.45 + (e_sqrt - ext_d0).max(0.0) * 0.00040).clamp(0.45, 0.68);
        let inner_lambda = 0.24_f32;

        // Vertical obstacle footprint (tree trunk / utility pole / vertical wall edge):
        // extend vertically across the full car height (including inward-tapered window
        // frames, pillars, and roof rail) so the entire side/greenhouse crushes together.
        let is_vertical_obstacle = local_normal.length_squared() > 1e-4 && local_normal.y.abs() < 0.45;
        let trunk_half_h = (0.20 + c_peak * 4.5).clamp(0.20, 1.15);
        let trunk_y_min = local_point.y - trunk_half_h;
        let trunk_y_max = local_point.y + trunk_half_h;
        let tumblehome_allowance = c_peak * 1.35 + 0.12;

        // Anchor the exterior falloff to the closest struck vertex (up to 24 cm) so
        // impacts landing in the middle of a large low-poly triangle still punch cleanly.
        let mut min_ext_dist = f32::INFINITY;
        for node in &self.nodes {
            if node.layer == ShellLayer::Exterior {
                let d = (node.rest + node.offset).distance(local_point);
                min_ext_dist = min_ext_dist.min(d);
            }
        }
        let ext_anchor = if min_ext_dist < 0.60 {
            min_ext_dist.min(0.24)
        } else {
            0.0
        };

        let mut anatomy_weight_sum = 0.0_f32;

        // Pass 1: deform Rollcage & Interior first so Pass 2 (Exterior) clamps
        // cleanly against their updated positions.
        for exterior_pass in [false, true] {
            for idx in 0..self.nodes.len() {
                let node = self.nodes[idx];
                if (node.layer == ShellLayer::Exterior) != exterior_pass {
                    continue;
                }
                let (d0, d1) = match node.layer {
                    ShellLayer::Exterior => {
                        let p = node.cell_proximity;
                        (ext_d0 * (1.0 + 1.8 * p), ext_d1 * (1.0 + 1.6 * p))
                    }
                    ShellLayer::Rollcage => (cage_d0, cage_d1),
                    ShellLayer::Interior => (int_d0, int_d1),
                };
                let e0 = 0.5 * d0 * d0;
                if energy_j <= e0 {
                    continue;
                }
                let net_e = energy_j - e0;
                let current = node.rest + node.offset;
                let (dist, vert_mod) = if node.layer == ShellLayer::Exterior && is_vertical_obstacle {
                    let clamped_y = current.y.clamp(trunk_y_min, trunk_y_max);
                    let seg_pt = vec3(local_point.x, clamped_y, local_point.z);
                    let delta = current - seg_pt;
                    let along_push = delta.dot(push_dir);
                    let perp = (delta - push_dir * along_push).length();
                    let depth_excess = (along_push.max(0.0) - tumblehome_allowance).max(0.0);
                    let dy_ratio = ((clamped_y - local_point.y) / trunk_half_h.max(0.05))
                        .abs()
                        .min(1.0);
                    (perp.hypot(depth_excess), 1.0 - 0.12 * dy_ratio * dy_ratio)
                } else {
                    (current.distance(local_point), 1.0)
                };
                let spatial = if node.layer == ShellLayer::Exterior {
                    let d_eff = (dist - ext_anchor).max(0.0);
                    if d_eff >= ext_radius {
                        continue;
                    }
                    let local_core = (-d_eff / ext_lambda).exp() * vert_mod;
                    let chassis_tail = 0.032 * (-d_eff / 1.45).exp();
                    (local_core + chassis_tail).min(1.0) * (1.0 - d_eff / ext_radius)
                } else {
                    if dist >= inner_radius {
                        continue;
                    }
                    (-dist / inner_lambda).exp() * (1.0 - dist / inner_radius)
                };
                // Square spatial weight inside the quadratic energy integral so actual
                // vertex displacement decays steeply as `spatial` rather than `sqrt(spatial)`.
                let energy_weight = spatial * spatial;
                let c0 = node.offset.length();
                let e_prev = 0.5 * (d0 + d1 * c0).powi(2);
                let e_new = e_prev + net_e * energy_weight;
                let c_new = ((2.0 * e_new).sqrt() - d0) / d1;
                let delta_c = (c_new - c0).max(0.0);
                let next = clamp_against_inner_guards(
                    &self.nodes,
                    self.center.z,
                    idx,
                    node.offset + push_dir * delta_c,
                );

                let added = (next - node.offset).length();
                if added > 1e-6 {
                    self.nodes[idx].offset = next;
                    if node.layer != ShellLayer::Interior {
                        out.total_displacement_m += added;
                        anatomy_weight_sum += added;
                        let (pw, cw, mc) = evaluate_modules(&self.modules, node.rest + next);
                        for p in 0..PART_COUNT {
                            out.part_shares[p] += pw[p] * added;
                        }
                        for c in 0..4 {
                            out.corner_shares[c] += cw[c] * added;
                        }
                        out.mech_coupling += mc * added;
                        out.side_bias += node.rest.x.signum() * added;
                        let rel = (node.rest - self.center) / half;
                        if rel.z > 0.25 {
                            out.front += added;
                        } else if rel.z < -0.25 {
                            out.rear += added;
                        }
                        if rel.x > 0.35 {
                            out.left += added;
                        } else if rel.x < -0.35 {
                            out.right += added;
                        }
                        if rel.y > 0.35 {
                            out.top += added;
                        } else if rel.y < -0.35 {
                            out.under += added;
                        }
                    }
                }
            }
        }

        if anatomy_weight_sum > 1e-6 {
            for p in 0..PART_COUNT {
                out.part_shares[p] /= anatomy_weight_sum;
            }
            for c in 0..4 {
                out.corner_shares[c] /= anatomy_weight_sum;
            }
            out.mech_coupling /= anatomy_weight_sum;
            out.side_bias /= anatomy_weight_sum;
        }

        // Run 3 iterations of proximity seam-cohesion relaxation across ALL exterior
        // nodes so undertray, sills, wheel-arch liners, and bumpers stay seamlessly coupled.
        let mut next_offsets = vec![Vec3::ZERO; self.nodes.len()];
        for _ in 0..3 {
            for (idx, node) in self.nodes.iter().enumerate() {
                next_offsets[idx] = node.offset;
            }
            for idx in 0..self.nodes.len() {
                let nbs = &self.seam_neighbors[idx];
                if nbs.is_empty() {
                    continue;
                }
                let mut sum = Vec3::ZERO;
                let mut w_sum = 0.0_f32;
                let mut max_w = 0.0_f32;
                for &(j, w) in nbs {
                    sum += self.nodes[j].offset * w;
                    w_sum += w;
                    max_w = max_w.max(w);
                }
                if w_sum > 0.0 {
                    let avg = sum / w_sum;
                    let cur = self.nodes[idx].offset;
                    let blend = if max_w >= 0.99 { 0.75 } else { 0.45 * max_w };
                    next_offsets[idx] = clamp_against_inner_guards(
                        &self.nodes,
                        self.center.z,
                        idx,
                        cur.lerp(avg, blend),
                    );
                }
            }
            for (idx, &off) in next_offsets.iter().enumerate() {
                let added = (off - self.nodes[idx].offset).length();
                if added > 1e-6 {
                    self.nodes[idx].offset = off;
                    out.total_displacement_m += added;
                }
            }
        }

        if out.total_displacement_m > 0.0 {
            self.version = self.version.wrapping_add(1);
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn stratos_like_shell() -> ShellDeformation {
        let mut positions = Vec::new();
        for &x in &[-0.85_f32, 0.0, 0.85] {
            for &y in &[-0.2931942_f32, 0.25, 0.85] {
                for &z in &[-1.8_f32, 0.0, 1.8] {
                    positions.push((vec3(x, y, z), ShellLayer::Exterior));
                }
            }
        }
        let wheel_centers = [
            vec3(0.75, -0.05, 1.1),
            vec3(-0.75, -0.05, 1.1),
            vec3(0.75, -0.05, -1.1),
            vec3(-0.75, -0.05, -1.1),
        ];
        ShellDeformation::from_body_positions(positions, wheel_centers, [0.31; 4]).0
    }

    #[test]
    fn vertical_obstacle_impact_below_shell_min_y_does_not_panic() {
        let mut shell = stratos_like_shell();
        let _out = shell.apply_impact(
            vec3(0.75, -0.51447586, 1.0),
            vec3(-1.0, 0.0, 0.0),
            5_000.0,
            980.0,
        );
        assert!(shell.nodes.iter().all(|n| n.offset.is_finite()));
    }

    #[test]
    fn vertical_obstacle_impact_above_shell_max_y_does_not_panic() {
        let mut shell = stratos_like_shell();
        let _out = shell.apply_impact(
            vec3(0.75, 1.40, 1.0),
            vec3(-1.0, 0.0, 0.0),
            5_000.0,
            980.0,
        );
        assert!(shell.nodes.iter().all(|n| n.offset.is_finite()));
    }

    #[test]
    fn non_finite_impact_inputs_are_ignored() {
        let mut shell = stratos_like_shell();
        for (point, normal, energy) in [
            (vec3(f32::NAN, 0.0, 0.0), vec3(-1.0, 0.0, 0.0), 5_000.0),
            (vec3(0.0, 0.0, 0.0), vec3(f32::NAN, 0.0, 0.0), 5_000.0),
            (vec3(0.0, 0.0, 0.0), vec3(-1.0, 0.0, 0.0), f32::NAN),
        ] {
            let out = shell.apply_impact(point, normal, energy, 980.0);
            assert_eq!(out.total_displacement_m, 0.0);
        }
    }
}
