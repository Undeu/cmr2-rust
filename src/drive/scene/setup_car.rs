#[allow(unused_imports)]
use super::*;
pub(super) fn studio_lighting() -> LightingParams {
    LightingParams {
        sun_dir: vec3(-0.35, 0.55, 0.75).normalize(),
        sun_intensity: 0.65,
        sun_color: vec3(1.00, 0.99, 0.97),
        shadow_strength: 0.0,
        sky_ambient: vec3(0.42, 0.44, 0.47),
        ground_ambient: vec3(0.36, 0.37, 0.39),
        fog_color: Vec3::ZERO,
        sky_zenith: vec3(0.42, 0.44, 0.47),
        sky_horizon: vec3(0.36, 0.37, 0.39),
        sun_disc_alpha: 0.0,
        light_vp: [Mat4::IDENTITY; 2],
        csm_texel_size: [0.0; 2],
        terrain_wetness: 0.0,
        ..Default::default()
    }
}

pub(crate) struct SetupCar {
    pub(super) body: Vec<Part>,
    pub(super) wheels: [Vec<Part>; 3],
    pub(super) solid: Material,
    pub(super) transparent: Material,
    pub(super) shell: ShellDeformation,
    pub(super) applied_damage_offsets: Option<Vec<Vec3>>,
    pub(super) glass_faces: Vec<(usize, Vec<([u16; 3], Option<usize>)>)>,
    pub(super) broken_windows: [bool; 4],
    pub(super) wheel_centers: [Vec3; 4],
    pub(super) wheel_radii: [f32; 4],
    pub(super) exhaust_position: Vec3,
    pub(super) architecture: VehicleArchitecture,
    pub(super) body_bounds: (Vec3, Vec3),
    pub default_setup: crate::drive::CarSetup,
    pub adjustable_power_split: bool,
    pub sdk_description: Option<(String, f32, usize)>,
}

impl SetupCar {
    pub fn load(game: &Path, id: Option<&str>, stage: crate::drive::Stage) -> Result<Self> {
        use crate::drive::{DEFAULT_CAR, Tires};
        let package = Package::load(game, id.unwrap_or(DEFAULT_CAR))?;
        let (geometry, source) = package.model()?;
        let wheel_centers = std::array::from_fn(|i| geometry.axles.wheels[i].hub);
        let wheel_radii = std::array::from_fn(|i| geometry.axles.wheels[i].free_radius);
        let exhaust_position = geometry.exhaust_position;
        let architecture = geometry.architecture;
        let textures = source
            .textures
            .into_iter()
            .map(|(name, bytes)| {
                let img = car_image(bytes)?;
                let tex = Texture2D::from_image_3d(&img, false);
                Ok((name, tex))
            })
            .collect::<Result<HashMap<_, _>>>()?;
        let mut body = Vec::new();
        let mut wheels: [Vec<Part>; 3] = Default::default();
        for geometry in geometry.parts {
            if geometry.strut_role.is_some() {
                continue;
            }
            let part = Part::load(geometry, &textures)?;
            if part.mount.wheel.is_some() {
                wheels[0].push(part);
            } else {
                body.push(part);
            }
        }
        let (shell, node_map) = ShellDeformation::from_body_positions_with_architecture(
            body.iter().flat_map(|part| {
                let layer = part.layer;
                part.rest_positions.iter().copied().map(move |pos| (pos, layer))
            }),
            wheel_centers,
            wheel_radii,
            architecture,
        );
        let mut cursor = 0;
        for part in &mut body {
            let count = part.rest_positions.len();
            part.shell_nodes = node_map[cursor..cursor + count].to_vec();
            cursor += count;
        }
        let beltline_y = shell.center().y;
        let glass_faces: Vec<_> = body
            .iter()
            .enumerate()
            .filter(|(_, part)| part.alpha == Alpha::Glass)
            .map(|(index, part)| {
                let faces = part
                    .mesh
                    .indices
                    .chunks_exact(3)
                    .map(|tri| {
                        let tri = [tri[0], tri[1], tri[2]];
                        let [a, b, c] = tri.map(|i| part.local[usize::from(i)].position);
                        let center = (a + b + c) / 3.0;
                        let normal = (b - a).cross(c - a);
                        let zone = (center.y >= beltline_y)
                            .then(|| glass_triangle_zone(center, normal, part.panel_id));
                        (tri, zone)
                    })
                    .collect();
                (index, faces)
            })
            .collect();
        apply_broken_windows(&mut body, &glass_faces, [false; 4]);
        if package.has_alternate_wheels() {
            for (bank, tires) in wheels[1..].iter_mut().zip([Tires::DryTarmac, Tires::Snow]) {
                let (geometry, _) = package.model_for_tires(tires)?;
                for part in geometry
                    .parts
                    .into_iter()
                    .filter(|part| part.mount.wheel.is_some())
                {
                    bank.push(Part::load(part, &textures)?);
                }
            }
        }
        let mut bmin = Vec3::splat(f32::INFINITY);
        let mut bmax = Vec3::splat(f32::NEG_INFINITY);
        for part in &body {
            for &pos in &part.rest_positions {
                bmin = bmin.min(pos);
                bmax = bmax.max(pos);
            }
        }
        let body_bounds = if bmin.is_finite() && bmax.is_finite() {
            (bmin, bmax)
        } else {
            (vec3(-0.85, -0.35, -1.95), vec3(0.85, 0.95, 1.95))
        };
        Ok(Self {
            body,
            wheels,
            solid: Material::scene_solid(false),
            transparent: Material::scene_transparent(true),
            shell,
            applied_damage_offsets: None,
            glass_faces,
            broken_windows: [false; 4],
            wheel_centers,
            wheel_radii,
            exhaust_position: exhaust_position.unwrap_or_else(|| {
                vec3(-0.35, body_bounds.0.y + 0.08, body_bounds.0.z + 0.12)
            }),
            architecture,
            body_bounds,
            default_setup: stage.default_car_setup(id, package.vehicle.tires),
            adjustable_power_split: package.vehicle.adjustable_power_split(),
            sdk_description: id.map(|_| {
                (
                    package.vehicle.name.clone(),
                    package.vehicle.chassis.mass_kg,
                    package.vehicle.driven_axle_index(),
                )
            }),
        })
    }

    /// Real 3D anchor points in car-local coordinates for each Setup row
    /// `(local_pos, moves_with_body_ride_height)`.
    pub fn setup_anchor_points(&self, index: usize) -> Vec<(Vec3, bool)> {
        let wc = self.wheel_centers;
        let wr = self.wheel_radii;
        let (bmin, bmax) = self.body_bounds;
        let front_z = 0.5 * (wc[0].z + wc[1].z);
        let rear_z = 0.5 * (wc[2].z + wc[3].z);
        let hub_y = 0.25 * (wc[0].y + wc[1].y + wc[2].y + wc[3].y);
        match index {
            // Pneus: bottom contact of all 4 real tires.
            0 => (0..4)
                .map(|i| (wc[i] - Vec3::Y * wr[i], false))
                .collect(),
            // Vitesses: gearbox / bellhousing center (top view).
            1 => {
                let gz = match self.architecture {
                    VehicleArchitecture::MidRearRwd | VehicleArchitecture::MidRearAwd => {
                        rear_z - 0.05
                    }
                    _ => front_z - 0.50,
                };
                vec![(vec3(0.0, bmax.y * 0.72, gz), true)]
            }
            // Suspension: front & rear strut/wheel hubs (side view).
            2 => vec![
                (wc[0] + vec3(0.0, wr[0] * 0.65, 0.0), true),
                (wc[2] + vec3(0.0, wr[2] * 0.65, 0.0), true),
            ],
            // Taux puiss. (center diff / power split, underside view).
            3 => vec![(vec3(0.0, bmin.y + 0.06, 0.5 * (front_z + rear_z)), true)],
            // Distr freins & Puiss frein: front & rear brake discs (side view).
            4 | 5 => vec![(wc[0], false), (wc[2], false)],
            // Direction: front left & front right steering hubs (front 3/4 view).
            6 => vec![
                (wc[0] - Vec3::Y * wr[0] * 0.6, false),
                (vec3(0.0, hub_y, front_z + 0.15), true),
            ],
            _ => vec![(vec3(0.0, hub_y, 0.0), true)],
        }
    }

    /// Real 3D anchor points in car-local coordinates for each Repair part
    /// `(local_pos, moves_with_body_ride_height)`.
    pub fn repair_anchor_points(&self, part: crate::drive::damage::PartId) -> Vec<(Vec3, bool)> {
        use crate::drive::damage::PartId;
        let wc = self.wheel_centers;
        let wr = self.wheel_radii;
        let (bmin, bmax) = self.body_bounds;
        let front_z = 0.5 * (wc[0].z + wc[1].z);
        let rear_z = 0.5 * (wc[2].z + wc[3].z);
        let hub_y = 0.25 * (wc[0].y + wc[1].y + wc[2].y + wc[3].y);
        match part {
            PartId::Gear => self.setup_anchor_points(1),
            PartId::Turbo => {
                let tz = match self.architecture {
                    VehicleArchitecture::MidRearRwd | VehicleArchitecture::MidRearAwd => {
                        rear_z + 0.28
                    }
                    _ => front_z + 0.12,
                };
                vec![(vec3(0.0, hub_y + 0.25, tz), true)]
            }
            PartId::Susp => self.setup_anchor_points(2),
            PartId::Differ => vec![(vec3(0.0, bmin.y + 0.06, rear_z), true)],
            PartId::Brakes => vec![(wc[0], false), (wc[2], false)],
            PartId::Body => vec![(vec3(0.0, bmax.y * 0.85, 0.5 * (front_z + rear_z)), true)],
            PartId::Steer => vec![
                (wc[0] - Vec3::Y * wr[0] * 0.5, false),
                (vec3(0.0, hub_y, front_z + 0.20), true),
            ],
            PartId::Elec => vec![(vec3(0.0, hub_y + 0.25, front_z + 0.20), true)],
            PartId::Exhaust => vec![(self.exhaust_position, true)],
            PartId::Drive => vec![(vec3(0.0, bmin.y + 0.06, 0.5 * (front_z + rear_z)), true)],
            PartId::Axles => vec![
                (vec3(0.0, bmin.y + 0.06, rear_z), true),
                (vec3(0.0, bmin.y + 0.06, front_z), true),
            ],
            PartId::Tyres => self.setup_anchor_points(0),
        }
    }

    pub fn draw(
        &mut self,
        camera: &Camera3D,
        rotation: Quat,
        tires: crate::drive::Tires,
        height: f32,
        visual_damage: Option<&crate::drive::PersistentCarState>,
    ) {
        let broken = visual_damage.map_or([false; 4], |state| state.broken_windows);
        if self.broken_windows != broken {
            apply_broken_windows(&mut self.body, &self.glass_faces, broken);
            self.broken_windows = broken;
        }
        let offsets = visual_damage
            .filter(|state| state.shell_offsets.len() == self.shell.offsets().len())
            .map(|state| state.shell_offsets.as_slice());
        let damage_changed = match (&self.applied_damage_offsets, offsets) {
            (None, None) => false,
            (Some(prev), Some(curr)) => prev.as_slice() != curr,
            _ => true,
        };
        if damage_changed {
            if let Some(curr) = offsets {
                self.shell.restore_offsets(curr);
                self.applied_damage_offsets = Some(curr.to_vec());
            } else {
                self.shell.reset();
                self.applied_damage_offsets = None;
            }
            sync_parts_with_shell(&mut self.body, &self.shell);
        }
        let detached = visual_damage.map_or([false; PANEL_COUNT], |state| state.detached_panels);
        let variant = wheel_variant(tires);
        let wheels = if self.wheels[variant].is_empty() {
            0
        } else {
            variant
        };
        set_lighting(studio_lighting());
        set_camera(camera);
        let body_model = Mat4::from_quat(rotation) * Mat4::from_translation(Vec3::Y * height);
        let wheel_model = Mat4::from_quat(rotation);
        draw_setup_car_parts(
            &mut self.body,
            &self.wheels[wheels],
            detached,
            body_model,
            wheel_model,
            &self.solid,
            &self.transparent,
        );
        set_default_camera();
    }
}

pub(super) fn draw_setup_car_parts(
    body: &[Part],
    wheels: &[Part],
    detached: [bool; PANEL_COUNT],
    body_model: Mat4,
    wheel_model: Mat4,
    solid: &Material,
    transparent: &Material,
) {
    gl_use_material(solid);
    for alpha in [Alpha::Opaque, Alpha::Mask] {
        solid.set_alpha_mode(alpha as i32 as f32);
        for part in body.iter().filter(|part| {
            part.alpha == alpha && !part.panel_id.is_some_and(|pid| detached[pid.index()])
        }) {
            solid.set_spec_strength(part_spec_strength(part));
            draw_part_with_model(part, None, body_model);
        }
        solid.set_spec_strength(0.0_f32);
        for part in wheels.iter().filter(|part| part.alpha == alpha) {
            draw_part_with_model(part, None, wheel_model);
        }
    }
    // Render flat floor (underbody) and broken-window pillars/gaskets in the solid pass.
    solid.set_alpha_mode(Alpha::BrokenGlass as i32 as f32);
    solid.set_spec_strength(0.08_f32);
    for part in body {
        if part.panel_id.is_some_and(|pid| detached[pid.index()])
            || part.opaque_frame_indices.is_empty()
        {
            continue;
        }
        draw_part_with_model(part, Some(&part.opaque_frame_indices), body_model);
    }
    solid.set_spec_strength(0.0_f32);
    gl_use_material(transparent);
    transparent.set_alpha_mode(Alpha::Glass as i32 as f32);
    for part in body.iter().filter(|part| {
        part.alpha == Alpha::Glass
            && !part.mesh.indices.is_empty()
            && !part.panel_id.is_some_and(|pid| detached[pid.index()])
    }) {
        transparent.set_spec_strength(part_spec_strength(part));
        draw_part_with_model(part, None, body_model);
    }
    transparent.set_spec_strength(0.0_f32);
    for part in wheels
        .iter()
        .filter(|part| part.alpha == Alpha::Glass && !part.mesh.indices.is_empty())
    {
        draw_part_with_model(part, None, wheel_model);
    }
    gl_use_default_material();
}
