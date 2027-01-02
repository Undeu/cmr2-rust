use std::{collections::HashMap, path::Path};

use crate::color_u8;
use crate::gfx::{
    AlphaMode as Alpha, BLACK, Camera3D, Color, LensCameraProfile, LensFrameParams,
    LightingParams, Mat4, Material, Mesh, Quat, RtSceneBuilder, RtSceneHandle, SHADOW_MAP_SIZE,
    Texture2D, Vec2, Vec3, Vertex, WHITE, begin_shadow_pass, clear_background,
    draw_mesh, draw_plane, draw_static_mesh, draw_static_mesh_with_prev_model, end_shadow_pass,
    gl_use_default_material, gl_use_material, screen_phys_size, set_camera,
    set_celestial_uniforms, set_default_camera, set_lighting, update_sky_lut_gpu,
    upload_atmosphere_luts, vec2, vec3,
};
use glam::Vec3Swizzles;

use crate::frontend::ViewDistance;
use crate::{CarMaterials, Result, archive, decode, u16_at, u32_at};

use crate::drive::{
    STEP, Stage,
    astronomy::{
        CelestialState, CivilDateTime, HorizonProfile, compute_celestial_state,
    },
    atmosphere::{
        AtmosphereKey, ComputedAtmosphere, MediumLutKey, RallyAtmosphereProfile, TimeOfDay,
        compute_atmosphere, resolve_stage_datetime, time_scale_env,
    },
    damage::{ShellDeformation, ShellLayer, VehicleArchitecture},
    effects::{Effects, EffectsRenderer, Weather},
    obstacles::{BillboardBasis, CarCollider, CarPose, PartMount},
    panels::{PANEL_COUNT, PanelId, PanelSystem, PanelTransform},
    physics::Car,
    props::{Prop, PropTransform},
    stage_model::{GroundMaterial, StageModel},
    suspension::{Axles, STEERING_LOCK},
    terrain::Terrain,
    texture_mask::{TextureMask, TexturedVertex},
    vehicle::Package,
};
mod car_mesh;
mod cockpit;
mod exhaust_visuals;
mod scenery;
mod setup_car;
mod sky_render;
mod vehicle_lights;

pub(crate) use setup_car::SetupCar;
pub(in crate::drive) use car_mesh::{
    CarGeometry, alternate_wheels, alternate_wheels_from_parsed, car_geometry_for,
    car_geometry_from_parsed, validate_car_texture, wheel_variant,
};
#[cfg(test)]
pub(in crate::drive) use car_mesh::{car_geometry, load_race_206};

use car_mesh::*;
use cockpit::*;
use exhaust_visuals::*;
use scenery::*;
use sky_render::*;
use vehicle_lights::*;
pub(in crate::drive) const STAGE_HORIZON_COLOR: Color = Color::new(0.68, 0.75, 0.77, 1.0);

#[cfg(test)]
fn sun_dir() -> Vec3 {
    vec3(-0.38, 0.84, 0.36).normalize()
}

fn csm_cascade_vp(center: Vec3, half_extent: f32, sun: Vec3, map_size: u32) -> (Mat4, f32) {
    let sun = sun.normalize();
    let up = if sun.y.abs() > 0.98 { Vec3::Z } else { Vec3::Y };
    let light_view_origin = Mat4::look_at_rh(sun, Vec3::ZERO, up);
    let texel_size = (2.0 * half_extent) / (map_size.max(1) as f32);
    let center_ls = light_view_origin.transform_point3(center);
    let snapped_x = (center_ls.x / texel_size).floor() * texel_size;
    let snapped_y = (center_ls.y / texel_size).floor() * texel_size;
    let snapped_ls = vec3(snapped_x, snapped_y, center_ls.z);
    let snapped_world = light_view_origin.inverse().transform_point3(snapped_ls);
    let light_eye = snapped_world + sun * 260.0;
    let view = Mat4::look_at_rh(light_eye, snapped_world, up);
    let proj = Mat4::orthographic_rh(
        -half_extent,
        half_extent,
        -half_extent,
        half_extent,
        1.0,
        620.0,
    );
    (proj * view, texel_size)
}

fn aabb_casts_into_cascade(
    bmin: Vec3,
    bmax: Vec3,
    c_center: Vec3,
    half_extent: f32,
    sun: Vec3,
) -> bool {
    let r = half_extent * 1.42;
    let height = (bmax.y - c_center.y).max(bmax.y - bmin.y).clamp(0.0, 90.0);
    let shift = vec2(-sun.x, -sun.z) / sun.y.max(0.14) * height;
    let min_x = bmin.x.min(bmin.x + shift.x);
    let max_x = bmax.x.max(bmax.x + shift.x);
    let min_z = bmin.z.min(bmin.z + shift.y);
    let max_z = bmax.z.max(bmax.z + shift.y);
    max_x >= c_center.x - r
        && min_x <= c_center.x + r
        && max_z >= c_center.z - r
        && min_z <= c_center.z + r
}

struct ClothBannerDraw {
    texture: Texture2D,
    index_start: u32,
    index_count: u32,
}

pub(in crate::drive) struct Scene {
    pub axles: Axles,
    pub collider: CarCollider,
    pub exhaust_pan: f32,
    pub rain_surfaces: Vec<Vec3>,
    pub exhaust_position: Option<Vec3>,
    pub exhaust_direction: Vec3,
    terrain: Vec<TerrainChunk>,
    terrain_cutout: Vec<TerrainChunk>,
    sky: SkyRender,
    stage: Option<Stage>,
    backdrop_center: Vec3,
    backdrop_size: Vec2,
    backdrop_color: Color,
    base_altitude_y: f32,
    time_of_day: TimeOfDay,
    cloud_time: f32,
    stage_elapsed_s: f64,
    override_stage: Option<Stage>,
    override_datetime: Option<CivilDateTime>,
    cached_preset_dt: Option<((Option<Stage>, TimeOfDay, bool), (RallyAtmosphereProfile, CivilDateTime))>,
    atmosphere_cache: Option<(AtmosphereKey, ComputedAtmosphere)>,
    last_uploaded_medium_key: Option<MediumLutKey>,
    frame_lighting: LightingParams,
    frame_sun_dir: Vec3,
    frame_sun_angular_radius_rad: f32,
    frame_sun_vis: f32,
    frame_sun_disc_radiance: Vec3,
    frame_cloud_coverage: f32,
    frame_shadow_strength_scale: f32,
    frame_clear_color: Color,
    frame_prepared: bool,
    scenery_front: Vec<SceneryBatch>,
    scenery_double: Vec<SceneryBatch>,
    cloth_banners: Vec<ClothBannerDraw>,
    banner_sim: Option<crate::drive::cloth::BannerSim>,
    prop_transforms: Vec<Option<PropTransform>>,
    car: Vec<Part>,
    shadow: Mesh,
    solid: Material,
    scenery_front_faces: Material,
    transparent: Material,
    shadow_material: Material,
    exhaust: Option<ExhaustVisuals>,
    vehicle_lights: CarLightsVisuals,
    auto_lights: AutoHeadlightController,
    effects: EffectsRenderer,
    glass_faces: Vec<(usize, Vec<([u16; 3], Option<usize>)>)>,
    broken_windows: [bool; 4],
    shell: ShellDeformation,
    shell_version: u32,
    damage_spec: Option<crate::drive::damage::DamageSpec>,
    panels: PanelSystem,
    cockpit: Option<CockpitScene>,
    mirrors: crate::drive::mirrors::MirrorRig,
    hood_eye_local: Vec3,
    bumper_eye_local: Vec3,
    csm_vp: [Mat4; 2],
    csm_texel: [f32; 2],
    headlight_shadow_vp: Mat4,
    headlight_shadow_active: bool,
    last_car_velocity: Option<Vec3>,
    last_local_accel: Vec3,
    light_jolt_g: f32,
    prev_car_models: Vec<Option<Mat4>>,
    prev_car_model: Option<Mat4>,
    prev_cockpit_wheel_model: Option<Mat4>,
    _rt_scene: Option<RtSceneHandle>,
}

const SHADOW_SEGMENTS: u16 = 20;

fn shadow_mesh() -> Mesh {
    let indices = (0..SHADOW_SEGMENTS)
        .flat_map(|i| {
            let j = (i + 1) % SHADOW_SEGMENTS;
            let outer_i = i + SHADOW_SEGMENTS;
            let outer_j = j + SHADOW_SEGMENTS;
            [
                i,
                j,
                2 * SHADOW_SEGMENTS,
                i,
                outer_i,
                outer_j,
                i,
                outer_j,
                j,
            ]
        })
        .collect();
    Mesh {
        vertices: vec![
            Vertex::new2(Vec3::ZERO, Vec2::ZERO, WHITE);
            usize::from(2 * SHADOW_SEGMENTS + 1)
        ],
        indices,
        texture: None,
    }
}

const BRAKE_LIGHT_DEADZONE: f32 = 0.04;

fn brake_light_active(service_brake_pedal: f32) -> bool {
    service_brake_pedal >= BRAKE_LIGHT_DEADZONE
}

fn compute_car_light_intensities(
    headlight_level: f32,
    high_beam_level: f32,
    brake: f32,
    reversing: bool,
) -> (f32, f32, f32) {
    let headlight_base = headlight_level.clamp(0.0, 1.0) * (2.6 + high_beam_level.clamp(0.0, 1.0) * 1.9);
    let brake = brake.clamp(0.0, 1.0);
    // Subtle position glow at dusk/night, punchy brake light day & night when braking.
    let taillight_base = headlight_level.clamp(0.0, 1.0) * 0.22 + brake * (0.45 + headlight_level.clamp(0.0, 1.0) * 0.95);
    let reverse_base = if reversing { 1.15 } else { 0.0 };
    (headlight_base, taillight_base, reverse_base)
}

impl Scene {
    pub fn new(
        stage: StageModel,
        installed_stage: Option<Stage>,
        car: CarGeometry,
        materials: CarMaterials<'_>,
        game: &Path,
        cockpit_stem: Option<&str>,
        cockpit_filter: Option<&crate::drive::vehicle::CockpitFilterSpec>,
        steering_wheel_max_deg: Option<f32>,
        center_mirror_offset: Option<Vec3>,
        body_y_offset: f32,
        _terrain_ref: Option<&Terrain>,
    ) -> Result<Self> {
        let mut textures = HashMap::new();
        let mut texture_images = HashMap::new();
        for (name, bytes) in materials.textures {
            let img = car_image(bytes)?;
            let tex = Texture2D::from_image_3d(&img, false);
            textures.insert(name.clone(), tex);
            texture_images.insert(name, img);
        }
        let mut parts: Vec<_> = car
            .parts
            .into_iter()
            .map(|part| Part::load(part, &textures))
            .collect::<Result<_>>()?;
        let wheel_centers = std::array::from_fn(|i| car.axles.wheels[i].hub);
        let wheel_radii = std::array::from_fn(|i| car.axles.wheels[i].free_radius);
        let damage_spec = car.damage.clone();
        let (shell, node_map) = ShellDeformation::from_body_positions_with_config(
            parts
                .iter()
                .filter(|part| part.mount.wheel.is_none())
                .flat_map(|part| {
                    let layer = part.layer;
                    part.rest_positions.iter().copied().map(move |pos| (pos, layer))
                }),
            wheel_centers,
            wheel_radii,
            car.architecture,
            car.damage.as_ref(),
        );
        let mut cursor = 0;
        for part in &mut parts {
            if part.mount.wheel.is_none() {
                let count = part.rest_positions.len();
                part.shell_nodes = node_map[cursor..cursor + count].to_vec();
                cursor += count;
            }
        }
        let common = decode(&game.join("Game/Bigfiles/common.bfl"))?;
        let entries = archive(&common)?;
        let effects = EffectsRenderer::new(&entries)?;
        let exhaust = car
            .exhaust_position
            .map(|position| {
                ExhaustVisuals::load(game, &entries, position, car.installed_exhaust.as_deref())
            })
            .transpose()?;
        let light_rig = CarLightRig::load(
            game,
            car.cin_stem.as_deref(),
            body_y_offset,
            shell.center(),
            shell.half_extents(),
        );
        let vehicle_lights = CarLightsVisuals::new(light_rig, &parts, &texture_images);
        let rain_surfaces = body_rain_points(&parts);
        let beltline_y = shell.center().y;
        let glass_faces: Vec<_> = parts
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
                        // Underbody / flat-floor triangles mapped onto the glass atlas
                        // stay permanently in the opaque frame pass.
                        let zone = (center.y >= beltline_y)
                            .then(|| glass_triangle_zone(center, normal, part.panel_id));
                        (tri, zone)
                    })
                    .collect();
                (index, faces)
            })
            .collect();
        apply_broken_windows(&mut parts, &glass_faces, [false; 4]);
        // Car +X is left. Keep the pair nearly balanced even at the edge of the car.
        let exhaust_pan = car.exhaust_position.map_or(0.0, |position| {
            0.25 * (-position.x / car.axles.half_track).clamp(-1.0, 1.0)
        });
        let mut panel_bounds = [(false, Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY)); PANEL_COUNT];
        for part in &parts {
            if let Some(pid) = part.panel_id {
                let entry = &mut panel_bounds[pid.index()];
                entry.0 = true;
                for &p in &part.rest_positions {
                    entry.1 = entry.1.min(p);
                    entry.2 = entry.2.max(p);
                }
            }
        }
        let mut panels = PanelSystem::from_bounds_with_spec(panel_bounds, car.panels.as_ref());
        panels.set_axles(car.axles);
        let (hood_eye_local, bumper_eye_local) = compute_gopro_mounts(&parts);
        let mut cockpit = match cockpit_stem {
            Some(stem) => load_installed_cockpit(
                game,
                stem,
                body_y_offset,
                cockpit_filter,
                steering_wheel_max_deg,
            )?,
            None => None,
        };
        let cockpit_eye_local = cockpit
            .as_ref()
            .map_or(vec3(0.36, 0.56, -0.14), |c| c.eye_local);
        let lhd = cockpit_eye_local.x >= 0.0;
        let mirror_l =
            extract_mirror_glass_geometry(&mut parts, PanelId::MirrorL, &texture_images);
        let mirror_r =
            extract_mirror_glass_geometry(&mut parts, PanelId::MirrorR, &texture_images);
        let mirrors = crate::drive::mirrors::MirrorRig::new(
            mirror_l,
            mirror_r,
            cockpit_eye_local,
            center_mirror_offset,
        );
        if let Some(cockpit) = &mut cockpit {
            let (windshield, side_windows) =
                build_cockpit_glass_parts(&parts, &texture_images, beltline_y);
            cockpit.windshield = windshield;
            cockpit.side_windows = side_windows;
            let firewall_z = cockpit_filter
                .and_then(|f| f.firewall_z_m)
                .unwrap_or_else(|| (cockpit.wheel_pivot.z + 0.50).max(0.75));
            for part in &mut parts {
                part.cockpit_indices = filter_front_cockpit_indices(
                    &part.mesh.indices,
                    &part.rest_positions,
                    part.panel_id,
                    part.strut_role.is_some(),
                    part.mount.wheel,
                    part.cockpit_control.is_some(),
                    part.layer,
                    part.alpha,
                    firewall_z,
                    lhd,
                );
                part.cockpit_opaque_frame_indices.clear();
            }
        }
        let terrain_bounds = stage_terrain_bounds(&stage.ground);
        let (backdrop_center, backdrop_size) = backdrop_plane(&stage.ground);
        let base_altitude_y = backdrop_center.y + 1.0;
        let profile = RallyAtmosphereProfile::for_stage(installed_stage);
        let [br, bg, bb] = profile.backdrop_albedo_srgb;
        let backdrop_color = Color::from_rgba(br, bg, bb, 255);
        let mut rt_builder = crate::gfx::rt_supported().then(RtSceneBuilder::new);
        if let Some(rt) = rt_builder.as_mut() {
            let hx = backdrop_size.x * 0.5;
            let hz = backdrop_size.y * 0.5;
            let col = backdrop_color;
            let bv = [
                Vertex::lit(
                    vec3(backdrop_center.x - hx, backdrop_center.y, backdrop_center.z - hz),
                    vec2(0.0, 0.0),
                    col,
                    Vec3::Y,
                ),
                Vertex::lit(
                    vec3(backdrop_center.x + hx, backdrop_center.y, backdrop_center.z - hz),
                    vec2(1.0, 0.0),
                    col,
                    Vec3::Y,
                ),
                Vertex::lit(
                    vec3(backdrop_center.x + hx, backdrop_center.y, backdrop_center.z + hz),
                    vec2(1.0, 1.0),
                    col,
                    Vec3::Y,
                ),
                Vertex::lit(
                    vec3(backdrop_center.x - hx, backdrop_center.y, backdrop_center.z + hz),
                    vec2(0.0, 1.0),
                    col,
                    Vec3::Y,
                ),
            ];
            rt.push_mesh(&bv, &[0, 1, 2, 0, 2, 3], None, false, false, false, false);
        }
        let sky = SkyRender::new(stage.sky, terrain_bounds, installed_stage)?;
        let (terrain, terrain_cutout) = stage_meshes(stage.ground, rt_builder.as_mut())?;
        let scenery = scenery_meshes(stage.scenery, rt_builder.as_mut())?;
        let (scenery_double, scenery_front): (Vec<_>, Vec<_>) =
            scenery.into_iter().partition(|b| b.double_sided);
        let (cloth_banners, banner_sim) = if let Some(sim) =
            crate::drive::cloth::BannerSim::build(&stage.cloth_banners)
        {
            if std::env::var_os("CMR2_VERBOSE").is_some() {
                eprintln!(
                    "Banderoles CPU : {} banderoles ({} sommets, {} indices)",
                    sim.draw_ranges().len(),
                    sim.gpu_verts().len(),
                    sim.indices().len()
                );
            }
            let mut tex_cache: HashMap<Vec<u8>, Texture2D> = HashMap::new();
            let mut draws = Vec::with_capacity(sim.draw_ranges().len());
            for b in sim.draw_ranges() {
                let texture = if let Some(tex) = tex_cache.get(&b.texture) {
                    tex.clone()
                } else {
                    let img = car_image(&b.texture)?;
                    let tex = Texture2D::from_image_3d(&img, false);
                    tex_cache.insert(b.texture.clone(), tex.clone());
                    tex
                };
                draws.push(ClothBannerDraw {
                    texture,
                    index_start: b.index_start,
                    index_count: b.index_count,
                });
            }
            crate::gfx::init_cloth_buffers(sim.gpu_verts(), sim.indices());
            (draws, Some(sim))
        } else {
            crate::gfx::clear_cloth_buffers();
            (Vec::new(), None)
        };
        let rt_scene = rt_builder.and_then(crate::gfx::set_rt_scene);
        let exhaust_direction = exhaust.as_ref().map_or(Vec3::NEG_Z, |e| e.direction);
        Ok(Self {
            axles: car.axles,
            collider: car.collider,
            exhaust_pan,
            rain_surfaces,
            exhaust_position: car.exhaust_position,
            exhaust_direction,
            terrain,
            terrain_cutout,
            sky,
            stage: installed_stage,
            backdrop_center,
            backdrop_size,
            backdrop_color,
            base_altitude_y,
            time_of_day: TimeOfDay::Auto,
            cloud_time: 0.0,
            stage_elapsed_s: 0.0,
            override_stage: None,
            override_datetime: None,
            cached_preset_dt: None,
            atmosphere_cache: None,
            last_uploaded_medium_key: None,
            frame_lighting: LightingParams::default(),
            frame_sun_dir: Vec3::Y,
            frame_sun_angular_radius_rad: 0.00465,
            frame_sun_vis: 1.0,
            frame_sun_disc_radiance: Vec3::ZERO,
            frame_cloud_coverage: 0.0,
            frame_shadow_strength_scale: 1.0,
            frame_clear_color: BLACK,
            frame_prepared: false,
            scenery_front,
            scenery_double,
            cloth_banners,
            banner_sim,
            prop_transforms: Vec::new(),
            car: parts,
            shadow: shadow_mesh(),
            solid: Material::scene_solid(false),
            scenery_front_faces: Material::scene_solid(true),
            transparent: Material::scene_transparent(true),
            shadow_material: Material::scene_transparent(false),
            exhaust,
            vehicle_lights,
            auto_lights: AutoHeadlightController::default(),
            effects,
            glass_faces,
            broken_windows: [false; 4],
            shell,
            shell_version: 0,
            damage_spec,
            panels,
            cockpit,
            mirrors,
            hood_eye_local,
            bumper_eye_local,
            csm_vp: [Mat4::IDENTITY; 2],
            csm_texel: [0.0; 2],
            headlight_shadow_vp: Mat4::IDENTITY,
            headlight_shadow_active: false,
            last_car_velocity: None,
            last_local_accel: Vec3::ZERO,
            light_jolt_g: 0.0,
            prev_car_models: Vec::new(),
            prev_car_model: None,
            prev_cockpit_wheel_model: None,
            _rt_scene: rt_scene,
        })
    }

    pub fn damage_spec(&self) -> Option<&crate::drive::damage::DamageSpec> {
        self.damage_spec.as_ref()
    }

    pub fn update_mirrors(&mut self, dt: f32, car: &Car, impact_energy_j: f32) {
        let world_vel = car.velocity;
        self.mirrors
            .update_vibration(dt, car.pose(), world_vel, impact_energy_j);
    }

    pub fn reset_mirrors(&mut self) {
        self.mirrors.reset();
    }

    pub fn reset_motion_history(&mut self) {
        self.prev_car_models.clear();
        self.prev_car_model = None;
        self.prev_cockpit_wheel_model = None;
    }

    fn set_fog_range(&self, fog_range: [f32; 2]) {
        let range = Vec2::from(fog_range);
        self.solid.set_fog_range(range);
        self.scenery_front_faces.set_fog_range(range);
        self.transparent.set_fog_range(range);
        self.shadow_material.set_fog_range(range);
    }

    pub fn prepare_frame(&mut self, effects: &Effects) {
        self.sync_shell();
        let broken = effects.broken_windows();
        if self.broken_windows != broken {
            apply_broken_windows(&mut self.car, &self.glass_faces, broken);
            self.broken_windows = broken;
        }
    }

    pub fn set_time_of_day(&mut self, time: TimeOfDay) {
        if self.time_of_day != time {
            self.time_of_day = time;
            self.stage_elapsed_s = 0.0;
        }
    }

    #[cfg(not(feature = "demo"))]
    pub fn set_sky_review_override(
        &mut self,
        stage: Option<Stage>,
        datetime: Option<CivilDateTime>,
    ) {
        self.override_stage = stage;
        self.override_datetime = datetime;
        self.stage_elapsed_s = 0.0;
        self.cached_preset_dt = None;
        self.atmosphere_cache = None;
        self.frame_prepared = false;
    }

    fn active_horizon_profile(&self) -> Option<&HorizonProfile> {
        if self.override_stage.is_none() && !self.sky.horizon_meshes.is_empty() {
            Some(&self.sky.horizon_profile)
        } else {
            None
        }
    }

    fn resolve_datetime(&mut self) -> (RallyAtmosphereProfile, CivilDateTime) {
        let effective_stage = self.override_stage.or(self.stage);
        let has_horizon = self.active_horizon_profile().is_some();
        if self.override_datetime.is_none() && self.time_of_day != TimeOfDay::Auto {
            let key = (effective_stage, self.time_of_day, has_horizon);
            let (profile, base_dt) = match self.cached_preset_dt {
                Some((cached_key, cached)) if cached_key == key => cached,
                _ => {
                    let horizon = self.active_horizon_profile().cloned();
                    let resolved = resolve_stage_datetime(
                        effective_stage,
                        self.time_of_day,
                        0.0,
                        None,
                        horizon.as_ref(),
                    );
                    self.cached_preset_dt = Some((key, resolved));
                    resolved
                }
            };
            let dt = if self.stage_elapsed_s.abs() > 1e-4 {
                base_dt.add_seconds(self.stage_elapsed_s)
            } else {
                base_dt
            };
            (profile, dt)
        } else {
            let horizon = self.active_horizon_profile().cloned();
            resolve_stage_datetime(
                effective_stage,
                self.time_of_day,
                self.stage_elapsed_s,
                self.override_datetime,
                horizon.as_ref(),
            )
        }
    }

    #[cfg(not(feature = "demo"))]
    pub fn horizon_elevation_deg_at(&self, dir: Vec3) -> f32 {
        let az = dir.x.atan2(dir.z);
        self.active_horizon_profile()
            .map_or(0.0, |hp| hp.elevation_deg_at(az))
    }

    #[cfg(not(feature = "demo"))]
    pub fn current_celestial_state(&mut self, effects: &Effects) -> CelestialState {
        let (profile, dt) = self.resolve_datetime();
        let _ = self.ensure_atmosphere(effects);
        compute_celestial_state(dt, profile.location)
    }

    pub fn advance_atmosphere_clock(&mut self, dt: f32) {
        let clamped = dt.clamp(0.0, 0.1);
        self.cloud_time = (self.cloud_time + clamped) % 3600.0;
        self.stage_elapsed_s += f64::from(clamped) * f64::from(time_scale_env());
        self.auto_lights.queue_dt(clamped);
    }

    fn ensure_atmosphere(&mut self, effects: &Effects) -> &ComputedAtmosphere {
        let effective_stage = self.override_stage.or(self.stage);
        let (_, dt) = self.resolve_datetime();
        let horizon = self.active_horizon_profile().cloned();
        let key = AtmosphereKey::from(
            effective_stage,
            self.time_of_day,
            effects.weather(),
            true,
            true,
            dt.julian_day_utc(),
        );
        let needs_rebuild = self
            .atmosphere_cache
            .as_ref()
            .is_none_or(|(cached_key, _)| *cached_key != key);
        if needs_rebuild {
            let computed = compute_atmosphere(
                effective_stage,
                self.time_of_day,
                effects.weather(),
                key.clouds_enabled,
                key.volumetric_enabled,
                self.stage_elapsed_s,
                self.override_datetime,
                horizon.as_ref(),
            );
            if self.last_uploaded_medium_key != Some(computed.medium_luts.key) {
                upload_atmosphere_luts(
                    &computed.medium_luts.trans_rgba16f,
                    &computed.medium_luts.ms_rgba16f,
                );
                self.last_uploaded_medium_key = Some(computed.medium_luts.key);
            }
            update_sky_lut_gpu(computed.sky_lut_uniforms);
            self.sky.planet_mesh = build_planet_mesh(&computed.celestial.planets);
            self.atmosphere_cache = Some((key, computed));
        }
        &self.atmosphere_cache.as_ref().unwrap().1
    }

    pub fn begin_frame(&mut self, car: &Car, terrain: &Terrain, effects: &Effects) {
        self.prepare_frame(effects);
        let (profile, dt) = self.resolve_datetime();
        let live_celestial = compute_celestial_state(dt, profile.location);
        let sun_elevation_deg = live_celestial.sun_dir.y.clamp(-1.0, 1.0).asin().to_degrees();
        let (phys_w, phys_h) = screen_phys_size();
        let cloud_time = self.cloud_time;
        let atmo = self.ensure_atmosphere(effects);
        let celestial_uniforms =
            atmo.build_celestial_uniforms(&live_celestial, cloud_time, phys_w, phys_h);
        let shadow_strength_scale = atmo.shadow_strength_scale;
        let clear_color = atmo.clear_color;
        let sun_vis = atmo.sun_vis;
        let sun_disc_radiance = atmo.sun_disc_radiance;
        let cloud_coverage = atmo.cloud_coverage;
        let atmo_sun_dir = atmo.sun_dir;
        set_celestial_uniforms(celestial_uniforms);

        let lighting = self.build_frame_lighting(effects, car, Some(terrain), sun_elevation_deg);
        self.frame_lighting = lighting;
        self.frame_sun_dir = live_celestial.sun_dir;
        self.frame_sun_angular_radius_rad = live_celestial.sun_angular_radius_rad;
        self.frame_sun_vis = sun_vis;
        self.frame_sun_disc_radiance = sun_disc_radiance;
        self.frame_cloud_coverage = cloud_coverage;
        self.frame_shadow_strength_scale = shadow_strength_scale;
        self.frame_clear_color = clear_color;
        // Keep CSM light direction aligned with atmosphere's active light (Sun or Moon).
        let _ = atmo_sun_dir;
        self.frame_prepared = true;
    }

    pub fn horizon_clear_color(&mut self, effects: &Effects) -> Color {
        if self.frame_prepared {
            self.frame_clear_color
        } else {
            self.ensure_atmosphere(effects).clear_color
        }
    }

    fn build_base_lighting(&mut self, effects: &Effects) -> LightingParams {
        let base_altitude_y = self.base_altitude_y;
        let cloud_time = self.cloud_time;
        let csm_vp = self.csm_vp;
        let csm_texel = self.csm_texel;
        let wetness = effects.wetness();
        let atmo = self.ensure_atmosphere(effects);
        let shadow_strength = atmo.shadow_strength_scale;
        LightingParams {
            sun_dir: atmo.sun_dir,
            sun_intensity: atmo.sun_intensity,
            sun_color: atmo.sun_color,
            shadow_strength,
            sky_ambient: atmo.sky_ambient,
            ground_ambient: atmo.ground_ambient,
            fog_color: atmo.sky_horizon,
            sky_zenith: atmo.sky_zenith,
            sky_horizon: atmo.sky_horizon,
            sun_disc_alpha: atmo.sun_vis,
            light_vp: csm_vp,
            csm_texel_size: csm_texel,
            terrain_wetness: wetness,
            atmosphere_enabled: true,
            overcast: atmo.overcast,
            aerial_rayleigh: atmo.aerial_rayleigh,
            base_altitude_y,
            aerial_mie: atmo.aerial_mie,
            aerosol_falloff: atmo.aerosol_falloff,
            mie_g: atmo.mie_g,
            mie_sun_boost: atmo.mie_sun_boost,
            sun_disc_radiance: atmo.sun_disc_radiance,
            cloud_coverage: atmo.cloud_coverage,
            cloud_time,
            volumetric_strength: atmo.volumetric_strength,
            aerial_mie_high: atmo.aerial_mie_high,
            aerosol_falloff_high: atmo.aerosol_falloff_high,
            ..Default::default()
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn lens_frame_params(
        &mut self,
        profile: LensCameraProfile,
        effects: &Effects,
        focus_distance_m: f32,
        exhaust_world_pos: Option<Vec3>,
        exhaust_heat: f32,
        dt_sec: f32,
        camera_cut: bool,
    ) -> LensFrameParams {
        let rain_intensity = effects.lens_rain_intensity();
        let (sun_dir, sun_angular_radius, sun_radiance, sun_vis_raw, cloud_coverage) =
            if self.frame_prepared {
                (
                    self.frame_sun_dir,
                    self.frame_sun_angular_radius_rad,
                    self.frame_sun_disc_radiance,
                    self.frame_sun_vis,
                    self.frame_cloud_coverage,
                )
            } else {
                let (stage_profile, dt) = self.resolve_datetime();
                let live_celestial = compute_celestial_state(dt, stage_profile.location);
                let atmo = self.ensure_atmosphere(effects);
                (
                    live_celestial.sun_dir,
                    live_celestial.sun_angular_radius_rad,
                    atmo.sun_disc_radiance,
                    atmo.sun_vis,
                    atmo.cloud_coverage,
                )
            };
        let sun_vis = if sun_dir.y > -0.02 { sun_vis_raw } else { 0.0 };
        LensFrameParams {
            profile,
            sun_dir,
            sun_radiance,
            sun_visibility: sun_vis,
            cloud_coverage,
            dirt_intensity: (effects.wetness() * 0.7 + 0.25).clamp(0.0, 1.0),
            sun_angular_radius,
            rain_intensity,
            focus_distance_m,
            exhaust_world_pos,
            exhaust_heat,
            dt_sec,
            camera_cut,
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn render_shadows(
        &mut self,
        car: &Car,
        camera_target: Vec3,
        view_forward: Vec3,
        props: &[Prop],
        fraction: f32,
        effects: &Effects,
    ) {
        if !self.frame_prepared {
            self.prepare_frame(effects);
        }
        let (shadow_strength_scale, sun) = {
            let atmo = self.ensure_atmosphere(effects);
            (atmo.shadow_strength_scale, atmo.sun_dir)
        };
        let run_csm = shadow_strength_scale >= 0.01;
        let lights_on =
            self.vehicle_lights.last_state.headlight_level > 0.01 || self.auto_lights.is_on();
        let pose = car.pose();

        if run_csm || lights_on {
            let sun_horiz = vec3(sun.x, 0.0, sun.z)
                .try_normalize()
                .unwrap_or(Vec3::Z);
            let shadow_billboard = BillboardBasis::new(-sun_horiz);
            // Update dynamic scenery props once for shadow passes (stationary batches stay GPU-static).
            self.prop_transforms.clear();
            self.prop_transforms
                .extend(props.iter().map(|prop| prop.transform(shadow_billboard, fraction)));
            for batch in self.scenery_front.iter_mut().chain(&mut self.scenery_double) {
                if !batch.prop_vertices.is_empty() {
                    batch.update_props_for_shadows(&self.prop_transforms);
                }
            }
        }

        if run_csm {
            let c0_center = if car.position.distance(camera_target) > 25.0 {
                camera_target
            } else {
                car.position
            };
            let fwd_xz = vec3(view_forward.x, 0.0, view_forward.z)
                .try_normalize()
                .unwrap_or_else(|| {
                    let f = car.forward();
                    vec3(f.x, 0.0, f.y).normalize_or_zero()
                });
            let c1_center = c0_center + fwd_xz * 35.0;
            let cascades = [(c0_center, 18.0_f32), (c1_center, 120.0_f32)];
            let sun_horiz = vec3(sun.x, 0.0, sun.z)
                .try_normalize()
                .unwrap_or(Vec3::Z);
            let shadow_billboard = BillboardBasis::new(-sun_horiz);

            let models = self.compute_car_part_models(car, pose, false, fraction);

            for (cascade_idx, &(c_center, half_extent)) in cascades.iter().enumerate() {
                let (light_vp, texel_size) =
                    csm_cascade_vp(c_center, half_extent, sun, SHADOW_MAP_SIZE);
                self.csm_vp[cascade_idx] = light_vp;
                self.csm_texel[cascade_idx] = texel_size;

                begin_shadow_pass(
                    cascade_idx,
                    light_vp,
                    shadow_billboard.right(),
                    shadow_billboard.forward(),
                );
                gl_use_material(&self.solid);
                self.solid
                    .set_alpha_mode(Alpha::Opaque);
                for chunk in &self.terrain {
                    if aabb_casts_into_cascade(chunk.min, chunk.max, c_center, half_extent, sun) {
                        draw_static_mesh(&chunk.mesh);
                    }
                }

                self.solid
                    .set_alpha_mode(Alpha::Mask);
                for chunk in &self.terrain_cutout {
                    if aabb_casts_into_cascade(chunk.min, chunk.max, c_center, half_extent, sun) {
                        draw_static_mesh(&chunk.mesh);
                    }
                }
                for batch in self.scenery_front.iter().chain(&self.scenery_double) {
                    let moved = batch.has_moved_prop(&self.prop_transforms);
                    let (bmin, bmax) = if moved {
                        (batch.dynamic_min, batch.dynamic_max)
                    } else {
                        (batch.min, batch.max)
                    };
                    if aabb_casts_into_cascade(bmin, bmax, c_center, half_extent, sun) {
                        match &batch.mesh {
                            SceneryMesh::Static(mesh) => draw_static_mesh(mesh),
                            SceneryMesh::Dynamic { rest, mesh, .. } => {
                                if moved {
                                    draw_mesh(mesh);
                                } else {
                                    draw_static_mesh(rest);
                                }
                            }
                        }
                    }
                }

                // Car shadow casters: Opaque, Mask, BrokenGlass frame, and Glass (opaque pillars/sunstrip).
                for alpha in [Alpha::Opaque, Alpha::Mask] {
                    self.solid.set_alpha_mode(alpha);
                    for (part, model) in self.car.iter().zip(&models) {
                        if part.alpha == alpha
                            && let Some(model) = *model
                        {
                            draw_part_with_model(part, None, model);
                        }
                    }
                }
                self.solid
                    .set_alpha_mode(Alpha::BrokenGlass);
                for (part, model) in self.car.iter().zip(&models) {
                    if !part.opaque_frame_indices.is_empty()
                        && let Some(model) = *model
                    {
                        draw_part_with_model(part, Some(&part.opaque_frame_indices), model);
                    }
                }
                self.solid
                    .set_alpha_mode(Alpha::Glass);
                for (part, model) in self.car.iter().zip(&models) {
                    if part.alpha == Alpha::Glass
                        && !part.mesh.indices.is_empty()
                        && let Some(model) = *model
                    {
                        draw_part_with_model(part, None, model);
                    }
                }
                gl_use_default_material();
                end_shadow_pass();
            }
        } else {
            self.csm_vp = [Mat4::IDENTITY; 2];
            self.csm_texel = [0.0; 2];
        }

        // Layer 2: projective headlight shadow map used by volumetric beams (both RT and non-RT)
        // and by surface shadows when RT ray queries are inactive.
        let need_headlight_shadow_map = lights_on
            && (!crate::gfx::rt_active()
                || (crate::gfx::lens_effects_active() && self.frame_lighting.car_light_aux > 0.003));
        if need_headlight_shadow_map {
            let left_pos = pose.position + pose.rotation * self.vehicle_lights.rig.left_beam_pos;
            let right_pos = pose.position + pose.rotation * self.vehicle_lights.rig.right_beam_pos;
            let head_dir = (pose.rotation * vec3(0.0, -0.055, 1.0)).normalize_or_zero();
            let head_up = (pose.rotation * Vec3::Y).normalize_or_zero();
            let range = 65.0 + self.vehicle_lights.last_state.high_beam_level * 45.0;
            let hl_vp = compute_headlight_shadow_vp(left_pos, right_pos, head_dir, head_up, range);
            self.headlight_shadow_vp = hl_vp;
            self.headlight_shadow_active = true;

            let hl_frustum = Frustum::from_view_proj(hl_vp);
            let hl_billboard = BillboardBasis::new(head_dir);
            begin_shadow_pass(
                2,
                hl_vp,
                hl_billboard.right(),
                hl_billboard.forward(),
            );
            gl_use_material(&self.solid);
            self.solid.set_alpha_mode(Alpha::Opaque);
            for chunk in &self.terrain {
                if hl_frustum.intersects_aabb(chunk.min, chunk.max) {
                    draw_static_mesh(&chunk.mesh);
                }
            }
            self.solid.set_alpha_mode(Alpha::Mask);
            for chunk in &self.terrain_cutout {
                if hl_frustum.intersects_aabb(chunk.min, chunk.max) {
                    draw_static_mesh(&chunk.mesh);
                }
            }
            for batch in self.scenery_front.iter().chain(&self.scenery_double) {
                let moved = batch.has_moved_prop(&self.prop_transforms);
                let (bmin, bmax) = if moved {
                    (batch.dynamic_min, batch.dynamic_max)
                } else {
                    (batch.min, batch.max)
                };
                if hl_frustum.intersects_aabb(bmin, bmax) {
                    match &batch.mesh {
                        SceneryMesh::Static(mesh) => draw_static_mesh(mesh),
                        SceneryMesh::Dynamic { rest, mesh, .. } => {
                            if moved {
                                draw_mesh(mesh);
                            } else {
                                draw_static_mesh(rest);
                            }
                        }
                    }
                }
            }
            // Note: intentionally skip `self.car` so the bumper never self-shadows the road ahead.
            gl_use_default_material();
            end_shadow_pass();
        } else {
            self.headlight_shadow_active = false;
        }

        if self.frame_prepared {
            self.frame_lighting.light_vp = self.csm_vp;
            self.frame_lighting.csm_texel_size = self.csm_texel;
            self.frame_lighting.headlight_shadow_vp = self.headlight_shadow_vp;
            self.frame_lighting.headlight_shadow_active = self.headlight_shadow_active;
        }
    }

    fn build_frame_lighting(
        &mut self,
        effects: &Effects,
        car: &Car,
        terrain: Option<&Terrain>,
        sun_elevation_deg: f32,
    ) -> LightingParams {
        let mut lighting = self.build_base_lighting(effects);
        let dt = self.auto_lights.take_dt();
        let (headlight_level, high_beam_level) = self.auto_lights.update(
            sun_elevation_deg,
            lighting.sky_ambient,
            effects.weather(),
            lighting.overcast,
            self.time_of_day,
            dt,
        );
        let pose = car.pose();
        let brake = if brake_light_active(car.powertrain.service_brake_pedal()) {
            1.0
        } else {
            0.0
        };
        let reversing = car.powertrain.gear() < 0;
        let clock_s = self.cloud_time;
        if dt > 1e-4 {
            if let Some(prev_vel) = self.last_car_velocity {
                let dv = car.velocity - prev_vel;
                if dv.length() < 40.0 {
                    let local_accel = pose.rotation.inverse() * (dv / dt);
                    let jerk = (local_accel - self.last_local_accel).length();
                    let raw_g =
                        (local_accel.y.abs() + local_accel.x.hypot(local_accel.z) * 0.55 + jerk * 0.45)
                            / 9.81;
                    self.last_local_accel = local_accel;
                    let decay = (-dt / 0.08).exp();
                    self.light_jolt_g = raw_g.max(self.light_jolt_g * decay);
                } else {
                    self.last_local_accel = Vec3::ZERO;
                    self.light_jolt_g = 0.0;
                }
            }
            self.last_car_velocity = Some(car.velocity);
        }
        let elec_damage = car.damage.electrical_damage;
        let jolt_g = self.light_jolt_g;
        let left_health = self.vehicle_lights.left_beam_flicker.step(
            &self.shell,
            self.vehicle_lights.rig.left_beam_pos,
            elec_damage,
            jolt_g,
            dt,
            0x11,
        );
        let right_health = self.vehicle_lights.right_beam_flicker.step(
            &self.shell,
            self.vehicle_lights.rig.right_beam_pos,
            elec_damage,
            jolt_g,
            dt,
            0x22,
        );
        let left_tail_health = self.vehicle_lights.left_tail_flicker.step(
            &self.shell,
            self.vehicle_lights.rig.left_tail_pos,
            elec_damage,
            jolt_g,
            dt,
            0x33,
        );
        let right_tail_health = self.vehicle_lights.right_tail_flicker.step(
            &self.shell,
            self.vehicle_lights.rig.right_tail_pos,
            elec_damage,
            jolt_g,
            dt,
            0x44,
        );
        self.vehicle_lights
            .step_emitter_flickers(&self.shell, elec_damage, jolt_g, dt);

        let (headlight_base, taillight_base, reverse_base) =
            compute_car_light_intensities(headlight_level, high_beam_level, brake, reversing);

        let base_dir_local = vec3(0.0, -0.055, 1.0);
        let left_dir = (pose.rotation * (base_dir_local + left_health.aim_offset)).normalize_or_zero();
        let right_dir = (pose.rotation * (base_dir_local + right_health.aim_offset)).normalize_or_zero();
        // Engine coordinates: +X is left, +Y is up, +Z is forward.
        let light_right = -(pose.rotation * Vec3::X).normalize_or_zero();
        let light_up = (pose.rotation * Vec3::Y).normalize_or_zero();

        lighting.car_headlight_l_pos = pose.position + pose.rotation * self.vehicle_lights.rig.left_beam_pos;
        lighting.car_headlight_l_intensity = headlight_base * left_health.scale;
        lighting.car_headlight_l_dir = left_dir;
        lighting.car_headlight_range = 65.0 + high_beam_level * 45.0;
        lighting.car_headlight_r_pos = pose.position + pose.rotation * self.vehicle_lights.rig.right_beam_pos;
        lighting.car_headlight_r_intensity = headlight_base * right_health.scale;
        lighting.car_headlight_r_dir = right_dir;
        lighting.car_high_beam = high_beam_level;
        lighting.car_light_right = light_right;
        lighting.car_light_up = light_up;
        lighting.car_taillight_l_pos = pose.position + pose.rotation * self.vehicle_lights.rig.left_tail_pos;
        lighting.car_taillight_l_intensity = taillight_base * left_tail_health.scale;
        lighting.car_taillight_r_pos = pose.position + pose.rotation * self.vehicle_lights.rig.right_tail_pos;
        lighting.car_taillight_r_intensity = taillight_base * right_tail_health.scale;
        lighting.car_reverse_pos = pose.position + pose.rotation * self.vehicle_lights.rig.reverse_pos;
        lighting.car_reverse_intensity = reverse_base;
        lighting.headlight_shadow_vp = self.headlight_shadow_vp;
        lighting.headlight_shadow_active = self.headlight_shadow_active;
        let (bounce_pos, bounce_radius, bounce_color, bounce_strength) = compute_bounce_vpl(
            lighting.car_headlight_l_pos,
            lighting.car_headlight_r_pos,
            (left_dir + right_dir) * 0.5,
            lighting.car_headlight_l_intensity,
            lighting.car_headlight_r_intensity,
            high_beam_level,
            terrain,
            lighting.terrain_wetness,
        );
        lighting.car_bounce_pos = bounce_pos;
        lighting.car_bounce_radius = bounce_radius;
        lighting.car_bounce_color = bounce_color;
        lighting.car_bounce_strength = bounce_strength;
        let (flame_pos, flame_radius, flame_color, flame_intensity) = self
            .exhaust
            .as_ref()
            .map_or((Vec3::ZERO, 6.5, Vec3::ZERO, 0.0), |ex| ex.dynamic_light(pose));
        lighting.car_flame_light_pos = flame_pos;
        lighting.car_flame_light_radius = flame_radius;
        lighting.car_flame_light_color = flame_color;
        lighting.car_flame_light_intensity = flame_intensity;
        let (spark_pos, spark_radius, spark_color, spark_intensity) = effects.spark_dynamic_light();
        lighting.car_spark_light_pos = spark_pos;
        lighting.car_spark_light_radius = spark_radius;
        lighting.car_spark_light_color = spark_color;
        lighting.car_spark_light_intensity = spark_intensity;
        lighting.car_light_aux = compute_volumetric_scatter(
            effects.weather(),
            lighting.overcast,
            lighting.aerial_mie,
        );

        let rear_fog_level = match effects.weather() {
            Weather::Mist => 1.0,
            Weather::Rain(a) | Weather::Snow(a) => (0.45 + 0.55 * a).clamp(0.0, 1.0),
            Weather::Clear | Weather::Cloudy => 0.0,
        };
        self.vehicle_lights.last_state = VehicleLightFrameState {
            headlight_level,
            high_beam_level,
            brake,
            reversing,
            rear_fog_level,
            clock_s,
            left_health,
            right_health,
            taillight_intensity_l: lighting.car_taillight_l_intensity,
            taillight_intensity_r: lighting.car_taillight_r_intensity,
            left_tail_health,
            right_tail_health,
        };
        lighting
    }

    #[allow(clippy::too_many_arguments)]
    pub fn render_mirrors(
        &mut self,
        car: &Car,
        viewer_eye: Vec3,
        props: &[Prop],
        fraction: f32,
        effects: &Effects,
        view_distance: ViewDistance,
        include_center: bool,
        main_vp: Mat4,
        phys_size: (f32, f32),
    ) {
        set_lighting(self.frame_lighting);
        let plans = self.mirrors.prepare_plans(
            viewer_eye,
            car.pose(),
            &self.panels,
            view_distance,
            include_center,
            main_vp,
            phys_size,
        );
        let mirror_fog = view_distance.mirror_fog_range();
        let marks_distance = view_distance.marks_distance();
        if plans.iter().any(|(_, p)| p.viewport_w >= 96) {
            let rear_dir = -(car.pose().rotation * Vec3::Z);
            self.effects.prepare_mirror_smoke(
                effects,
                viewer_eye,
                rear_dir,
                fraction,
                view_distance.particles_distance().min(110.0),
            );
        }
        for (idx, plan) in plans {
            let mirror = &self.mirrors.mirrors[idx];
            let rt = mirror.render_target.clone();
            let sub_vp = plan.viewport_w < mirror.rt_width || plan.viewport_h < mirror.rt_height;
            let mirror_cam = Camera3D {
                position: plan.eye,
                target: plan.target,
                up: plan.up,
                fovy: plan.fovy,
                aspect: Some(plan.aspect),
                z_near: plan.z_near,
                z_far: plan.z_far,
                render_target: Some(rt),
                viewport: sub_vp.then_some((0, 0, plan.viewport_w as i32, plan.viewport_h as i32)),
                ..Default::default()
            };
            let mirror_billboard = crate::drive::billboard_basis(plan.target, plan.eye);
            let mirror_frustum = Frustum::from_view_proj(mirror_cam.matrix());
            set_camera(&mirror_cam);
            clear_background(self.horizon_clear_color(effects));
            let scenery_dist = plan.z_far.min(180.0 * plan.res_scale.clamp(0.45, 1.0));
            self.draw_world_pass(
                plan.eye,
                &mirror_frustum,
                mirror_billboard,
                props,
                fraction,
                effects,
                mirror_fog,
                Some(scenery_dist),
                marks_distance,
                Some(plan.res_scale),
            );
            if plan.viewport_w >= 96 {
                let mirror_forward = (plan.target - plan.eye).normalize_or_zero();
                crate::gfx::draw_gpu_particles_mirror();
                self.effects
                    .draw_mirror_prepared(effects, plan.eye, mirror_forward, fraction);
            }
        }
        set_default_camera();
    }

    pub fn cockpit_eye(&self) -> Vec3 {
        self.cockpit
            .as_ref()
            .map_or(vec3(0.36, 0.56, -0.14), |cockpit| cockpit.eye_local)
    }

    pub fn hood_eye(&self) -> Vec3 {
        self.hood_eye_local
    }

    pub fn bumper_eye(&self) -> Vec3 {
        self.bumper_eye_local
    }

    pub fn panels(&self) -> &PanelSystem {
        &self.panels
    }

    pub fn panels_mut(&mut self) -> &mut PanelSystem {
        &mut self.panels
    }

    pub fn sync_panel_collider(&mut self) {
        self.collider
            .set_panel_transforms(self.panels.collider_transforms());
    }

    pub fn check_panel_latch_deformation(&mut self) {
        self.panels.check_latch_deformation(&self.shell);
    }

    pub fn shell(&self) -> &ShellDeformation {
        &self.shell
    }

    pub fn shell_mut(&mut self) -> &mut ShellDeformation {
        &mut self.shell
    }

    pub fn sync_shell(&mut self) {
        if self.shell_version == self.shell.version() {
            return;
        }
        sync_parts_with_shell(&mut self.car, &self.shell);
        self.shell_version = self.shell.version();
    }

    pub fn advance_exhaust(&mut self, car: &Car, _elapsed: &mut f32) {
        if let Some(exhaust) = &mut self.exhaust {
            exhaust.tick(car);
        }
    }

    pub fn trigger_exhaust(&mut self, car: &Car, flash: u8) {
        if flash > 0
            && let Some(exhaust) = &mut self.exhaust
        {
            exhaust.trigger(car, flash);
        }
    }

    pub fn reset_exhaust(&mut self) {
        if let Some(exhaust) = &mut self.exhaust {
            exhaust.reset();
        }
        self.auto_lights.reset();
        self.vehicle_lights.reset_flicker();
        self.last_car_velocity = None;
        self.last_local_accel = Vec3::ZERO;
        self.light_jolt_g = 0.0;
    }

    #[cfg(not(feature = "demo"))]
    pub fn apply_left_headlight_damage_for_review(&mut self) {
        let pos = self.vehicle_lights.rig.left_beam_pos;
        let _ = self
            .shell
            .apply_impact(pos, vec3(0.0, 0.0, -1.0), 85_000.0, 1230.0);
        self.sync_shell();
    }

    #[cfg(not(feature = "demo"))]
    pub fn reset_shell_for_review(&mut self) {
        self.shell.reset();
        self.sync_shell();
        self.vehicle_lights.reset_flicker();
        self.last_car_velocity = None;
        self.last_local_accel = Vec3::ZERO;
        self.light_jolt_g = 0.0;
    }

    #[allow(clippy::too_many_arguments)]
    fn draw_world_pass(
        &mut self,
        eye: Vec3,
        frustum: &Frustum,
        billboard: BillboardBasis,
        props: &[Prop],
        fraction: f32,
        effects: &Effects,
        fog_range: [f32; 2],
        scenery_distance: Option<f32>,
        marks_distance: f32,
        mirror_lod_scale: Option<f32>,
    ) {
        let is_mirror = mirror_lod_scale.is_some();
        let headlights = (!is_mirror
            && self.frame_lighting.car_headlight_l_intensity
                + self.frame_lighting.car_headlight_r_intensity
                > 0.001)
            .then(|| {
                let origin = (self.frame_lighting.car_headlight_l_pos
                    + self.frame_lighting.car_headlight_r_pos)
                    * 0.5;
                let dir = (self.frame_lighting.car_headlight_l_dir
                    + self.frame_lighting.car_headlight_r_dir)
                    .normalize_or_zero();
                let base_range = self.frame_lighting.car_headlight_range.max(1.0);
                (origin, dir, base_range, base_range * 2.4)
            });
        let sun_elev = self
            .atmosphere_cache
            .as_ref()
            .map_or(0.5, |(_, a)| a.celestial.sun_dir.y);
        crate::gfx::set_gpu_profile_scope(crate::gfx::SceneGpuScope::Sky);
        self.sky.draw_physical(eye, sun_elev);

        crate::gfx::set_gpu_profile_scope(crate::gfx::SceneGpuScope::Terrain);
        self.set_fog_range(fog_range);
        self.solid.set_spec_strength(0.0_f32);
        self.scenery_front_faces.set_spec_strength(0.0_f32);
        self.transparent.set_spec_strength(0.0_f32);
        self.shadow_material.set_spec_strength(0.0_f32);
        self.solid
            .set_alpha_mode(Alpha::Opaque);
        self.solid.set_terrain_wetness(effects.wetness().clamp(0.0, 1.0));
        gl_use_material(&self.solid);
        let horizon_active = !self.sky.horizon_meshes.is_empty();
        if !horizon_active {
            crate::gfx::set_rt_headlights_allowed(true);
            draw_plane(
                self.backdrop_center,
                self.backdrop_size,
                None,
                self.backdrop_color,
            );
        }
        for chunk in &self.terrain {
            if !frustum.intersects_aabb(chunk.min, chunk.max) {
                continue;
            }
            if let Some((hl_origin, hl_dir, base_range, _)) = headlights {
                crate::gfx::set_rt_headlights_allowed(aabb_in_headlight_reach(
                    chunk.min, chunk.max, hl_origin, hl_dir, base_range,
                ));
            }
            draw_static_mesh(&chunk.mesh);
        }
        self.solid.set_terrain_wetness(0.0_f32);
        if !self.terrain_cutout.is_empty() {
            self.solid
                .set_alpha_mode(Alpha::Mask);
            for chunk in &self.terrain_cutout {
                if !frustum.intersects_aabb(chunk.min, chunk.max) {
                    continue;
                }
                if let Some((hl_origin, hl_dir, base_range, _)) = headlights {
                    crate::gfx::set_rt_headlights_allowed(aabb_in_headlight_reach(
                        chunk.min, chunk.max, hl_origin, hl_dir, base_range,
                    ));
                }
                draw_static_mesh(&chunk.mesh);
            }
            self.solid
                .set_alpha_mode(Alpha::Opaque);
        }
        if !is_mirror {
            crate::gfx::set_rt_headlights_allowed(true);
            self.effects.draw_marks(effects, eye, marks_distance);
        }

        self.prop_transforms.clear();
        self.prop_transforms
            .extend(props.iter().map(|prop| prop.transform(billboard, fraction)));

        crate::gfx::set_gpu_profile_scope(crate::gfx::SceneGpuScope::Scenery);
        gl_use_material(&self.scenery_front_faces);
        self.scenery_front_faces
            .set_billboard_right(billboard.right());
        self.scenery_front_faces
            .set_billboard_forward(billboard.forward());
        self.scenery_front_faces
            .set_alpha_mode(Alpha::Mask);
        for batch in &mut self.scenery_front {
            batch.draw_if_visible(
                &self.prop_transforms,
                eye.xz(),
                scenery_distance,
                frustum,
                mirror_lod_scale,
                headlights,
            );
        }

        gl_use_material(&self.solid);
        self.solid.set_billboard_right(billboard.right());
        self.solid
            .set_billboard_forward(billboard.forward());
        self.solid
            .set_alpha_mode(Alpha::Mask);
        for batch in &mut self.scenery_double {
            batch.draw_if_visible(
                &self.prop_transforms,
                eye.xz(),
                scenery_distance,
                frustum,
                mirror_lod_scale,
                headlights,
            );
        }
        crate::gfx::set_rt_headlights_allowed(true);
        if !self.cloth_banners.is_empty()
            && let Some(sim) = &self.banner_sim
        {
            for (idx, b) in self.cloth_banners.iter().enumerate() {
                let (min_p, max_p) = sim.banner_bounds(idx);
                let live_center = (min_p + max_p) * 0.5;
                let live_radius = (max_p - min_p).length() * 0.5;
                if let Some(limit) = scenery_distance
                    && eye.xz().distance(live_center.xz()) - live_radius >= limit
                {
                    continue;
                }
                if !frustum.intersects_aabb(min_p, max_p) {
                    continue;
                }
                crate::gfx::draw_cloth_banner(b.index_start, b.index_count, &b.texture);
            }
        }
    }

    pub fn step_cloth(&mut self, dt: f32, focus_pos: Vec3) {
        let Some(sim) = &mut self.banner_sim else {
            return;
        };
        if let Some((start, count)) = sim.step(dt, focus_pos) {
            let s = start as usize;
            let e = s + count as usize;
            crate::gfx::update_cloth_vertices(start, &sim.gpu_verts()[s..e]);
        }
    }

    pub fn reset_cloth(&mut self) {
        if let Some(sim) = &mut self.banner_sim {
            let (start, count) = sim.reset();
            let s = start as usize;
            let e = s + count as usize;
            crate::gfx::update_cloth_vertices(start, &sim.gpu_verts()[s..e]);
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn draw(
        &mut self,
        car: &Car,
        terrain: &Terrain,
        eye: Vec3,
        view_proj: Mat4,
        billboard: BillboardBasis,
        props: &[Prop],
        fraction: f32,
        exhaust_fraction: f32,
        effects: &Effects,
        view_forward: Vec3,
        cockpit_view: bool,
        view_distance: ViewDistance,
    ) -> usize {
        if !self.frame_prepared {
            self.begin_frame(car, terrain, effects);
        }
        set_lighting(self.frame_lighting);
        let frustum = Frustum::from_view_proj(view_proj);
        self.draw_world_pass(
            eye,
            &frustum,
            billboard,
            props,
            fraction,
            effects,
            view_distance.fog_range(),
            view_distance.scenery_distance(),
            view_distance.marks_distance(),
            None,
        );

        crate::gfx::set_gpu_profile_scope(crate::gfx::SceneGpuScope::Vehicle);
        let ground_height = car.position.y - self.axles.static_ride_height();
        let forward = car.forward();
        let left = -forward.perp();
        let center = car.position.xz();
        let center_ground_h = terrain
            .ground(center, ground_height)
            .map_or(ground_height, |hit| hit.height);
        let lift = (ground_height - center_ground_h).max(0.0);
        let ground_fade = (1.0 - lift / 0.85).clamp(0.0, 1.0);
        let ao_scale = 0.28 * ground_fade;
        for (i, vertex) in self.shadow.vertices.iter_mut().enumerate() {
            let segments = usize::from(SHADOW_SEGMENTS);
            let ring = i / segments;
            let angle = (i % segments) as f32 * std::f32::consts::TAU / f32::from(SHADOW_SEGMENTS);
            let (scale, base_alpha) = [(0.68, 84u8), (1.0, 0u8), (0.0, 115u8)][ring];
            let alpha = (f32::from(base_alpha) * ao_scale).round().clamp(0.0, 255.0) as u8;
            let offset = forward * angle.cos() * 2.12 + left * angle.sin() * 1.08;
            let point = center + offset * scale;
            let height = terrain
                .ground(point, ground_height)
                .map_or(ground_height, |hit| hit.height);
            *vertex = Vertex::new2(
                vec3(point.x, height + 0.025, point.y),
                Vec2::ZERO,
                color_u8!(28, 29, 24, alpha),
            );
        }
        gl_use_material(&self.shadow_material);
        self.shadow_material
            .set_alpha_mode(Alpha::Glass);
        self.shadow_material.set_spec_strength(0.0_f32);
        draw_mesh(&self.shadow);

        self.prepare_frame(effects);
        let pose = car.pose();
        let draw_pc_cockpit = cockpit_view && self.cockpit.is_some();
        let models = self.compute_car_part_models(car, pose, draw_pc_cockpit, fraction);
        let car_model = Mat4::from_rotation_translation(pose.rotation, pose.position);
        let prev_car_model = self.prev_car_model.unwrap_or(car_model);
        let car_world_to_prev = prev_car_model * car_model.inverse();
        let mut next_cockpit_wheel_model: Option<Mat4> = None;

        if draw_pc_cockpit {
            // 1. Draw opaque/mask front car parts (hood, mirror housings, engine bay, front fenders).
            for alpha in [Alpha::Opaque, Alpha::Mask] {
                gl_use_material(&self.solid);
                self.solid.set_alpha_mode(alpha);
                for (idx, (part, model)) in self.car.iter().zip(&models).enumerate() {
                    if part.alpha == alpha
                        && !part.cockpit_indices.is_empty()
                        && let Some(model) = *model
                    {
                        let prev_model = self
                            .prev_car_models
                            .get(idx)
                            .and_then(|m| *m)
                            .unwrap_or(model);
                        self.solid.set_spec_strength(part_spec_strength(part));
                        draw_part_with_prev_model(
                            part,
                            Some(&part.cockpit_indices),
                            model,
                            prev_model,
                        );
                    }
                }
            }
            self.solid.set_spec_strength(0.0_f32);
            // 2. Draw live wing mirrors (cut out cleanly inside the mirror housing bezel).
            self.mirrors.draw_wing_mirrors(&self.solid, car_world_to_prev);
            if let Some(cockpit) = &self.cockpit {
                // 3. Draw PC cockpit interior FIRST (dashboard, mirrored right side, A-pillars,
                //    rollcage tubes, silver door sills, steering wheel) + center rearview mirror
                //    so they write exact closer Z-depth before the glass pass.
                let axis = cockpit.wheel_axis;
                let angle = -(car.steering / STEERING_LOCK).clamp(-1.0, 1.0)
                    * cockpit.steering_wheel_lock_rad;
                let wheel_rot = Quat::from_axis_angle(axis, angle);
                let pivot = cockpit.wheel_pivot;
                let wheel_model = car_model
                    * Mat4::from_translation(pivot)
                    * Mat4::from_quat(wheel_rot)
                    * Mat4::from_translation(-pivot);
                let prev_wheel_model = self.prev_cockpit_wheel_model.unwrap_or(wheel_model);
                next_cockpit_wheel_model = Some(wheel_model);
                for alpha in [Alpha::Opaque, Alpha::Mask] {
                    gl_use_material(&self.solid);
                    self.solid.set_alpha_mode(alpha);
                    self.solid.set_spec_strength(0.0_f32);
                    for part in cockpit.parts.iter().filter(|part| part.alpha == alpha) {
                        let (model, prev_model) = if part.rotates_with_wheel {
                            (wheel_model, prev_wheel_model)
                        } else {
                            (car_model, prev_car_model)
                        };
                        draw_static_mesh_with_prev_model(&part.mesh, model, prev_model);
                    }
                }
                self.mirrors.draw_center_mirror(&self.solid, car_world_to_prev);
                // 4. Draw interior windshield (crisp non-mirrored exterior GEFCO sunstrip) &
                //    stretched side windows LAST: Z-tested cleanly behind the closer A-pillars,
                //    rollcage tubes, door sills, and center mirror, while blending over the
                //    exterior world and wing mirrors.
                if let Some(ws) = &cockpit.windshield {
                    if self.broken_windows[2] {
                        gl_use_material(&self.solid);
                        self.solid
                            .set_alpha_mode(Alpha::BrokenGlass);
                        self.solid.set_spec_strength(0.0_f32);
                    } else {
                        gl_use_material(&self.transparent);
                        self.transparent
                            .set_alpha_mode(Alpha::Glass);
                        self.transparent.set_spec_strength(0.0_f32);
                    }
                    draw_static_mesh_with_prev_model(&ws.mesh, car_model, prev_car_model);
                }
                if let Some(sw) = &cockpit.side_windows {
                    if self.broken_windows[0] || self.broken_windows[1] {
                        gl_use_material(&self.solid);
                        self.solid
                            .set_alpha_mode(Alpha::BrokenGlass);
                        self.solid.set_spec_strength(0.0_f32);
                    } else {
                        gl_use_material(&self.transparent);
                        self.transparent
                            .set_alpha_mode(Alpha::Glass);
                        self.transparent.set_spec_strength(0.0_f32);
                    }
                    draw_static_mesh_with_prev_model(&sw.mesh, car_model, prev_car_model);
                }
            }
            gl_use_default_material();
        } else {
            draw_scene_car_parts(
                &self.car,
                &models,
                &self.prev_car_models,
                &self.solid,
                &self.transparent,
            );
            self.mirrors.draw_wing_mirrors(&self.solid, car_world_to_prev);
            self.vehicle_lights.draw(pose, eye, &self.shell);
        }
        self.prev_car_models = models;
        self.prev_car_model = Some(car_model);
        self.prev_cockpit_wheel_model = next_cockpit_wheel_model;
        if let Some(exhaust) = &mut self.exhaust {
            exhaust.draw(pose, eye, exhaust_fraction, &self.shadow_material);
        }
        self.solid.set_terrain_wetness(0.0_f32);
        crate::gfx::set_gpu_profile_scope(crate::gfx::SceneGpuScope::Particles);
        crate::gfx::draw_gpu_particles_opaque();
        crate::gfx::set_gpu_profile_scope(crate::gfx::SceneGpuScope::Effects);
        let submitted = self.effects.draw(
            effects,
            pose,
            eye,
            view_forward,
            fraction,
            view_distance.particles_distance(),
        );
        crate::gfx::set_gpu_profile_scope(crate::gfx::SceneGpuScope::Particles);
        crate::gfx::draw_gpu_particles_translucent();
        crate::gfx::set_gpu_profile_scope(crate::gfx::SceneGpuScope::Other);
        submitted
    }

    /// Draws a translucent ghost car at `pose` (no shadows, no collision, no damage mutation).
    pub fn draw_ghost(&self, pose: CarPose) {
        crate::gfx::set_gpu_profile_scope(crate::gfx::SceneGpuScope::Vehicle);
        gl_use_material(&self.transparent);
        self.transparent
            .set_alpha_mode(Alpha::Glass);
        self.transparent.set_spec_strength(0.15_f32);
        for part in &self.car {
            if part.strut_role.is_some() {
                continue;
            }
            let (origin, rotation) = pose.part_transform(part.mount);
            let model = Mat4::from_rotation_translation(rotation, origin);
            draw_part_with_model(part, None, model);
        }
        gl_use_default_material();
        crate::gfx::set_gpu_profile_scope(crate::gfx::SceneGpuScope::Other);
    }

    fn compute_car_part_models(
        &mut self,
        car: &Car,
        pose: CarPose,
        cockpit_filter: bool,
        fraction: f32,
    ) -> Vec<Option<Mat4>> {
        let mut models = Vec::with_capacity(self.car.len());
        for part in &mut self.car {
            if cockpit_filter
                && part.cockpit_indices.is_empty()
                && part.cockpit_opaque_frame_indices.is_empty()
            {
                models.push(None);
                continue;
            }
            let (origin, rotation) = pose.part_transform(part.mount);
            let car_m = Mat4::from_rotation_translation(rotation, origin);
            if let Some(role) = part.strut_role {
                let Some((start, dir, len)) = self.panels.strut_placement(role) else {
                    models.push(None);
                    continue;
                };
                if !len.is_finite() || len <= 1e-5 {
                    models.push(None);
                    continue;
                }
                let strut_rot = if dir.dot(Vec3::Z) < -0.9999 {
                    Quat::from_axis_angle(Vec3::X, std::f32::consts::PI)
                } else if dir.length_squared() > 1e-6 {
                    Quat::from_rotation_arc(Vec3::Z, dir)
                } else {
                    Quat::IDENTITY
                };
                let local_m =
                    Mat4::from_scale_rotation_translation(vec3(1.0, 1.0, len), strut_rot, start);
                models.push(Some(car_m * local_m));
            } else if let Some(pid) = part.panel_id {
                if let Some((flex, parent_mat)) = self.panels.panel_flex(pid) {
                    for (vertex, local) in part.mesh.vertices.iter_mut().zip(&part.local) {
                        let (mut p, mut n) =
                            flex.apply_to_point_and_normal(local.position, local.normal);
                        if let Some(pmat) = parent_mat {
                            p = pmat.transform_point3(p);
                            n = pmat.transform_vector3(n).normalize_or_zero();
                        }
                        vertex.position = p;
                        vertex.normal = n;
                    }
                    part.flex_dirty = true;
                    models.push(Some(car_m));
                    continue;
                }
                if part.flex_dirty {
                    part.mesh.vertices.copy_from_slice(&part.local);
                    part.flex_dirty = false;
                }
                let m = match self.panels.panel_transform_interpolated(pid, pose, fraction) {
                    Some(PanelTransform::Local(mat)) => car_m * mat,
                    Some(PanelTransform::World {
                        position: wpos,
                        rotation: wrot,
                        pivot,
                    }) => Mat4::from_rotation_translation(wrot, wpos) * Mat4::from_translation(-pivot),
                    None => car_m,
                };
                models.push(Some(m));
            } else if let Some(ctrl) = part.cockpit_control {
                let pivot_offset = part
                    .shell_nodes
                    .first()
                    .map_or(Vec3::ZERO, |&n| self.shell.offset(n));
                let pivot = ctrl.pivot + pivot_offset;
                let local_rot = ctrl.rotation(car);
                let local_m = Mat4::from_translation(pivot)
                    * Mat4::from_quat(local_rot)
                    * Mat4::from_translation(-pivot);
                models.push(Some(car_m * local_m));
            } else {
                models.push(Some(car_m));
            }
        }
        models
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    #[ignore = "requiert les données de l’installation PC"]
    fn sdk_206_race_uses_rims_for_each_compound() -> Result<()> {
    use crate::drive::Tires;

    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let package = Package::load(&game, crate::drive::DEFAULT_CAR)?;
    let (gravel, _) = package.model_for_tires(Tires::DryGravel)?;
    let archive = decode(&game.join("Game/Cars/206a1.bfl"))?;
    for tires in [Tires::DryTarmac, Tires::WetTarmac, Tires::Snow] {
        let (asphalt, materials) = package.model_for_tires(tires)?;
        let (reference, _) = load_race_206(&game, &archive, tires)?;
        assert_eq!(
            asphalt.collider.body_points(),
            gravel.collider.body_points()
        );
        assert_eq!(asphalt.axles.ride_height, gravel.axles.ride_height);
        for (i, strut) in asphalt.axles.wheels.iter().enumerate() {
            let wheel_parts: Vec<_> = asphalt
                .parts
                .iter()
                .filter(|part| part.mount.wheel == Some(i))
                .collect();
            assert_eq!(
                wheel_parts
                    .iter()
                    .map(|part| &part.texture)
                    .collect::<Vec<_>>(),
                reference
                    .parts
                    .iter()
                    .filter(|part| part.mount.wheel == Some(i))
                    .map(|part| &part.texture)
                    .collect::<Vec<_>>(),
                "{tires:?}, roue {i}"
            );
            let mut bottom = f32::INFINITY;
            for part in wheel_parts {
                assert!(materials.textures.contains_key(&part.texture));
                assert_eq!(part.mount.pivot, gravel.axles.wheels[i].hub);
                for vertex in &part.vertices {
                    bottom = bottom.min(vertex.position.y);
                }
            }
            assert!((strut.hub.y - bottom - strut.static_radius()).abs() < 1e-6);
        }
    }
    Ok(())
}

#[test]
#[ignore = "requiert les données de l’installation PC"]
fn installed_sdk_exhaust_masks_remove_the_transparent_corners() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    for (id, texture, face_count) in [
        ("205", "ap5dbodf.dds", 1),
        ("escort", "aesdbodf.dds", 1),
        ("focus", "affdbodf.dds", 1),
        ("focus99", "affdbodf.dds", 1),
        ("metro", "a6rdbodf.dds", 2),
        ("mini", "amcdbodf.dds", 1),
        ("puma", "afpdbodf.dds", 1),
        ("stratos", "alsdbodf.dds", 2),
    ] {
        let package = Package::load(&game, id)?;
        let (geometry, source) = package.model()?;
        let mask = TextureMask::load(source.textures[texture])?;
        let mut masked_faces = 0;
        for part in geometry
            .parts
            .iter()
            .filter(|part| matches!(part.alpha, Alpha::Mask))
        {
            assert_eq!(part.texture, texture);
            assert!(part.mount.wheel.is_none());
            for face in part.indices.chunks_exact(3) {
                let triangle = std::array::from_fn(|i| {
                    let vertex = &part.vertices[usize::from(face[i])];
                    TexturedVertex {
                        position: vertex.position,
                        uv: vertex.uv,
                    }
                });
                let area = |[a, b, c]: [Vec3; 3]| (b - a).cross(c - a).length();
                let mut solid_area = 0.0;
                mask.clip(triangle, |clipped| solid_area += area(clipped));
                let solid_share = solid_area / area(triangle.map(|vertex| vertex.position));
                assert!((0.35..0.8).contains(&solid_share), "{id}: {solid_share}");
                masked_faces += 1;
            }
        }
        assert_eq!(masked_faces, face_count, "{id}");
    }
    Ok(())
}

#[test]
#[ignore = "requiert les données de l’installation PC"]
fn puma_exhaust_mask_removes_the_transparent_corners() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let package = Package::load(&game, "puma")?;
    let (geometry, source) = package.model()?;
    let mask = TextureMask::load(source.textures["afpdbodf.dds"])?;
    let mut masked_faces = 0;
    for part in geometry
        .parts
        .iter()
        .filter(|part| matches!(part.alpha, Alpha::Mask))
    {
        assert_eq!(part.texture, "afpdbodf.dds");
        assert!(part.mount.wheel.is_none());
        for face in part.indices.chunks_exact(3) {
            let triangle = std::array::from_fn(|i| {
                let vertex = &part.vertices[usize::from(face[i])];
                TexturedVertex {
                    position: vertex.position,
                    uv: vertex.uv,
                }
            });
            let area = |[a, b, c]: [Vec3; 3]| (b - a).cross(c - a).length();
            let mut solid_area = 0.0;
            mask.clip(triangle, |clipped| solid_area += area(clipped));
            let solid_share = solid_area / area(triangle.map(|vertex| vertex.position));
            assert!((0.35..0.8).contains(&solid_share), "puma: {solid_share}");
            masked_faces += 1;
        }
    }
    assert_eq!(masked_faces, 1, "puma");
    Ok(())
}

#[test]
#[ignore = "requiert les données de l’installation PC"]
fn stratos_body_lift_only_moves_visible_body_vertices() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let mut package = Package::load(&game, "stratos")?;
    let offset = package.vehicle.body_visual_offset_m;
    assert!(offset > 0.0);
    let fender_lift = package.vehicle.rear_fender_visual_lift_m;
    assert!(fender_lift > 0.0);
    let (shaped, _) = package.model()?;
    package.vehicle.rear_fender_visual_lift_m = 0.0;
    let (lifted, _) = package.model()?;
    package.vehicle.body_visual_offset_m = 0.0;
    let (original, _) = package.model()?;

    assert_eq!(lifted.axles.center_of_mass, original.axles.center_of_mass);
    assert_eq!(lifted.axles.underbody, original.axles.underbody);
    assert_eq!(lifted.axles.ride_height, original.axles.ride_height);
    assert_eq!(
        lifted.collider.body_points(),
        original.collider.body_points()
    );
    assert_eq!(
        shaped.collider.body_points(),
        original.collider.body_points()
    );
    assert_eq!(lifted.parts.len(), original.parts.len());
    let mut arches_moved = [false; 2];
    for ((after, before), shaped) in lifted.parts.iter().zip(&original.parts).zip(&shaped.parts) {
        assert_eq!(after.mount.pivot, before.mount.pivot);
        assert_eq!(shaped.mount.pivot, before.mount.pivot);
        assert_eq!(after.vertices.len(), before.vertices.len());
        let lift = if before.mount.wheel.is_none() {
            Vec3::Y * offset
        } else {
            Vec3::ZERO
        };
        for ((after, before), shaped_vertex) in after
            .vertices
            .iter()
            .zip(&before.vertices)
            .zip(&shaped.vertices)
        {
            assert!(after.position.abs_diff_eq(before.position + lift, 1e-6));
            let delta = shaped_vertex.position - after.position;
            assert_eq!(delta.xz(), Vec2::ZERO);
            assert!((0.0..=fender_lift + 1e-6).contains(&delta.y));
            if delta.y != 0.0 {
                assert!(shaped.mount.wheel.is_none() && before.position.z < -0.6);
                arches_moved[usize::from(before.position.x < 0.0)] = true;
            }
        }
    }
    assert_eq!(arches_moved, [true; 2]);
    Ok(())
}

#[test]
fn glass_triangle_zone_keeps_rear_quarter_windows_on_their_side() {
    // All three triangles of the 206 rear side window (custode) must map to the
    // same side zone so breaking the rear window never leaves a diagonal shard.
    let left_quarter = [
        (vec3(0.598, 0.443, -0.575), vec3(0.87, 0.49, 0.01)),
        (vec3(0.686, 0.302, -0.819), vec3(0.86, 0.51, 0.06)),
        (vec3(0.619, 0.416, -1.046), vec3(0.84, 0.53, -0.05)),
    ];
    for (center, normal) in left_quarter {
        assert_eq!(glass_triangle_zone(center, normal, None), 0);
        assert_eq!(
            glass_triangle_zone(vec3(-center.x, center.y, center.z), vec3(-normal.x, normal.y, normal.z), None),
            1
        );
    }
    // Windshield (+Z) -> zone 2.
    assert_eq!(
        glass_triangle_zone(vec3(0.355, 0.421, 0.407), vec3(0.16, 0.89, 0.42), None),
        2
    );
    // Rear window (-Z) and tailgate glass -> zone 3.
    assert_eq!(
        glass_triangle_zone(vec3(0.418, 0.402, -1.402), vec3(-0.13, -0.80, 0.58), None),
        3
    );
    assert_eq!(
        glass_triangle_zone(
            vec3(0.531, 0.523, -1.256),
            vec3(0.75, 0.64, -0.18),
            Some(PanelId::Tailgate),
        ),
        3
    );
}

#[test]
fn backdrop_plane_stays_below_negative_terrain_and_covers_stage_bounds() {
    use crate::drive::stage_model::StageVertex;

    let ground = vec![GroundMaterial {
        name: "test_ground".to_owned(),
        repeat: false,
        texture: Vec::new(),
        vertices: vec![
            StageVertex {
                position: vec3(-1914.3, -15.28, -32.0),
                normal: Vec3::Y,
                uv: Vec2::ZERO,
            },
            StageVertex {
                position: vec3(32.0, 37.81, 2701.0),
                normal: Vec3::Y,
                uv: Vec2::ZERO,
            },
        ],
    }];
    let (center, size) = backdrop_plane(&ground);
    assert!(center.y < -15.28, "backdrop y={} must sit below min terrain y", center.y);
    assert!(center.x - size.x * 0.5 < -1914.3);
    assert!(center.x + size.x * 0.5 > 32.0);
    assert!(center.z - size.y * 0.5 < -32.0);
    assert!(center.z + size.y * 0.5 > 2701.0);
}

#[test]
fn csm_cascade_vp_snaps_to_exact_texels() {
    let sun = sun_dir();
    let half_extent = 18.0_f32;
    let map_size = SHADOW_MAP_SIZE;
    let world_pt = vec3(12.34, 4.56, -7.89);

    let (vp_a, texel_size) = csm_cascade_vp(vec3(10.0, 2.0, -5.0), half_extent, sun, map_size);
    assert!((texel_size - (36.0 / 2048.0)).abs() < 1e-6);

    let to_uv = |vp: Mat4, p: Vec3| -> (Vec2, f32) {
        let clip = vp * p.extend(1.0);
        let ndc = clip.truncate() / clip.w;
        (vec2(ndc.x * 0.5 + 0.5, 0.5 - ndc.y * 0.5), ndc.z)
    };
    let (uv_a, z_a) = to_uv(vp_a, vec3(10.0, 2.0, -5.0));
    assert!(z_a > 0.1 && z_a < 0.9, "center depth z={z_a} must lie well inside (0,1)");
    let (pt_uv_a, _) = to_uv(vp_a, world_pt);

    for delta in [
        vec3(0.003, 0.0, 0.002),
        vec3(0.17, 0.05, -0.23),
        vec3(-1.42, 0.30, 0.89),
    ] {
        let (vp_b, _) = csm_cascade_vp(vec3(10.0, 2.0, -5.0) + delta, half_extent, sun, map_size);
        let (pt_uv_b, _) = to_uv(vp_b, world_pt);
        let du = (pt_uv_b.x - pt_uv_a.x) * (map_size as f32);
        let dv = (pt_uv_b.y - pt_uv_a.y) * (map_size as f32);
        assert!(
            (du - du.round()).abs() < 1e-3 && (dv - dv.round()).abs() < 1e-3,
            "UV shift must be integer texels: du={du}, dv={dv}"
        );
    }
    let _ = uv_a;
}

#[test]
fn sync_shell_preserves_rest_normals_on_undented_and_glass_parts() {
    let ext_positions = vec![
        vec3(-0.6, 0.2, 1.5),
        vec3(0.6, 0.2, 1.5),
        vec3(0.0, 0.2, 1.9),
        vec3(-0.6, 0.2, -1.5),
        vec3(0.6, 0.2, -1.5),
        vec3(0.0, 0.2, -1.9),
    ];
    let glass_positions = vec![
        vec3(-0.5, 0.6, 0.5),
        vec3(0.5, 0.6, 0.5),
        vec3(0.0, 0.8, 0.2),
    ];
    let wheel_centers = [
        vec3(0.75, -0.3, 1.2),
        vec3(-0.75, -0.3, 1.2),
        vec3(0.75, -0.3, -1.2),
        vec3(-0.75, -0.3, -1.2),
    ];
    let wheel_radii = [0.32; 4];

    let all_pts = ext_positions
        .iter()
        .copied()
        .map(|p| (p, ShellLayer::Exterior))
        .chain(glass_positions.iter().copied().map(|p| (p, ShellLayer::Exterior)))
        .chain(glass_positions.iter().copied().map(|p| (p, ShellLayer::Interior)));

    let (mut shell, node_map) = ShellDeformation::from_body_positions_with_architecture(
        all_pts,
        wheel_centers,
        wheel_radii,
        VehicleArchitecture::FrontEngineAwd,
    );

    let make_part = |positions: &[Vec3],
                     rest_n: Vec3,
                     indices: Vec<u16>,
                     nodes: Vec<usize>,
                     alpha: Alpha,
                     layer: ShellLayer|
     -> Part {
        let verts: Vec<Vertex> = positions
            .iter()
            .map(|&p| Vertex::lit(p, Vec2::ZERO, WHITE, rest_n))
            .collect();
        Part {
            local: verts.clone(),
            rest_positions: positions.to_vec(),
            rest_normals: vec![rest_n; positions.len()],
            shell_nodes: nodes,
            tint: WHITE,
            texture_name: String::new(),
            mesh: Mesh {
                vertices: verts,
                indices,
                texture: None,
            },
            static_mesh: None,
            flex_dirty: false,
            opaque_frame_indices: Vec::new(),
            cockpit_indices: Vec::new(),
            cockpit_opaque_frame_indices: Vec::new(),
            alpha,
            layer,
            cockpit_control: None,
            panel_id: None,
            strut_role: None,
            mount: PartMount {
                wheel: None,
                pivot: Vec3::ZERO,
                panel: None,
            },
        }
    };

    let n_ext = vec3(0.1, 0.99, 0.1).normalize();
    let n_glass_out = vec3(0.0, 0.6, 0.8).normalize();
    let n_glass_in = -n_glass_out;
    let mut parts = vec![
        make_part(
            &ext_positions,
            n_ext,
            vec![0, 1, 2, 3, 4, 5],
            node_map[0..6].to_vec(),
            Alpha::Opaque,
            ShellLayer::Exterior,
        ),
        // Back-to-back glass and interior parts sharing the exact same nodes
        make_part(
            &glass_positions,
            n_glass_out,
            vec![0, 1, 2],
            node_map[6..9].to_vec(),
            Alpha::Glass,
            ShellLayer::Exterior,
        ),
        make_part(
            &glass_positions,
            n_glass_in,
            vec![0, 2, 1],
            node_map[9..12].to_vec(),
            Alpha::Glass,
            ShellLayer::Interior,
        ),
    ];

    // Dent only the front exterior nose (vertices 0..3), leaving rear (3..6) undented.
    let mut offsets = shell.offsets();
    for &node in &parts[0].shell_nodes[0..3] {
        offsets[node] = vec3(0.0, -0.15, -0.20);
    }
    shell.restore_offsets(&offsets);
    sync_parts_with_shell(&mut parts, &shell);

    // Undented rear exterior vertices must preserve exact authored rest_normals.
    for v in &parts[0].mesh.vertices[3..6] {
        assert!(v.normal.abs_diff_eq(n_ext, 1e-5), "undented normal changed: {:?}", v.normal);
    }
    // Back-to-back glass and interior must NEVER cancel out to Vec3::ZERO.
    for v in &parts[1].mesh.vertices {
        assert!(v.normal.abs_diff_eq(n_glass_out, 1e-5), "glass normal corrupted: {:?}", v.normal);
    }
    for v in &parts[2].mesh.vertices {
        assert!(v.normal.abs_diff_eq(n_glass_in, 1e-5), "interior normal corrupted: {:?}", v.normal);
    }
}

#[test]
fn horizon_bowl_is_monotone_and_outside_stage_bounds() {
    assert!(
        horizon_bowl_top_elev_deg(Some(Stage::AUSTRALIA))
            < horizon_bowl_top_elev_deg(Some(Stage::FINLAND))
    );
    assert!(
        horizon_bowl_top_elev_deg(Some(Stage::FINLAND))
            < horizon_bowl_top_elev_deg(Some(Stage::GREECE))
    );
    let cases = [
        (
            "Australia",
            StageTerrainBounds {
                center_xz: vec2(100.0, -50.0),
                radius: 1097.0,
                min_y: -19.3,
                max_y: 18.4,
                mean_y: 0.0,
            },
            horizon_bowl_params(Some(Stage::AUSTRALIA)),
            true,
        ),
        (
            "Kenya",
            StageTerrainBounds {
                center_xz: vec2(0.0, 0.0),
                radius: 1150.0,
                min_y: -30.0,
                max_y: 40.0,
                mean_y: 5.0,
            },
            horizon_bowl_params(Some(Stage::KENYA)),
            true,
        ),
        (
            "Finland",
            StageTerrainBounds {
                center_xz: vec2(0.0, 0.0),
                radius: 1100.0,
                min_y: -15.0,
                max_y: 35.0,
                mean_y: 8.0,
            },
            horizon_bowl_params(Some(Stage::FINLAND)),
            true,
        ),
        (
            "Greece",
            StageTerrainBounds {
                center_xz: vec2(0.0, 0.0),
                radius: 1248.0,
                min_y: -8.2,
                max_y: 66.7,
                mean_y: 25.0,
            },
            horizon_bowl_params(Some(Stage::GREECE)),
            true,
        ),
        (
            "Italy",
            StageTerrainBounds {
                center_xz: vec2(0.0, 0.0),
                radius: 858.0,
                min_y: -24.0,
                max_y: 96.9,
                mean_y: 35.0,
            },
            horizon_bowl_params(Some(Stage::ITALY)),
            true,
        ),
        (
            "SteepSynthetic",
            StageTerrainBounds {
                center_xz: vec2(0.0, 0.0),
                radius: 1400.0,
                min_y: -80.0,
                max_y: 120.0,
                mean_y: 10.0,
            },
            horizon_bowl_params(Some(Stage::AUSTRALIA)),
            false,
        ),
    ];
    let crest_wave: Vec<f32> = (0..HORIZON_TOTAL_COLS)
        .map(|g| {
            let phase = (g as f32 / HORIZON_TOTAL_COLS as f32) * std::f32::consts::TAU * 4.0;
            0.055 - 0.045 * phase.cos()
        })
        .collect();
    for (name, bounds, (top_deg, r_span), check_far_range) in cases {
        let (r_in, _) = horizon_bowl_profile_ry(bounds, top_deg, r_span, 1.0);
        let (r_top, _) = horizon_bowl_profile_ry(bounds, top_deg, r_span, 0.0);
        assert!(
            r_in >= bounds.radius + 600.0,
            "{name}: r_in={r_in} must keep >= 600 m clearance beyond stage radius {}",
            bounds.radius
        );
        if check_far_range {
            assert!(
                (10_000.0..=14_000.0).contains(&r_top),
                "{name}: r_top={r_top} should reach 10..14 km far horizon"
            );
        }
        // Exact projective cylinder correspondence above the horizon line (v = HORIZON_TEX_V_ZERO).
        let (r_hor, y_hor) = horizon_bowl_profile_ry(bounds, top_deg, r_span, HORIZON_TEX_V_ZERO);
        assert!(
            (y_hor - bounds.mean_y).abs() < 1e-3 && r_hor > r_in,
            "{name}: v=HORIZON_TEX_V_ZERO must sit at 0 deg horizon"
        );
        let (r_mid, y_mid) =
            horizon_bowl_profile_ry(bounds, top_deg, r_span, HORIZON_TEX_V_ZERO * 0.5);
        let slope_mid = (y_mid - bounds.mean_y) / r_mid;
        let expected_mid = 0.5 * top_deg.to_radians().tan();
        assert!(
            (slope_mid - expected_mid).abs() < 1e-4,
            "{name}: projective cylinder slope mismatch at mid-mountain: {slope_mid} vs {expected_mid}"
        );
        for (cam_label, cam_r, cam_y) in [
            ("center", 0.0, bounds.mean_y),
            ("near_hi", bounds.radius, bounds.max_y),
            ("near_lo", bounds.radius, bounds.min_y),
            ("far_hi", -bounds.radius, bounds.max_y),
            ("far_lo", -bounds.radius, bounds.min_y),
        ] {
            let mut prev_elev = f32::NEG_INFINITY;
            for i in 0..=96 {
                let v = 1.0 - i as f32 / 96.0;
                let (r, y) = horizon_bowl_profile_ry(bounds, top_deg, r_span, v);
                let elev = (y - cam_y).atan2(r - cam_r);
                assert!(
                    elev > prev_elev,
                    "{name}/{cam_label}: non-monotone cone elevation at step {i} (v={v:.3}): {elev} <= {prev_elev}"
                );
                prev_elev = elev;
            }
        }
        let geoms = build_horizon_bowl_geometry(2, &crest_wave, bounds, top_deg, r_span);
        assert_eq!(geoms.len(), 2);
        let cols = HORIZON_SECTOR_COLS + 1;
        let stride = (HORIZON_RINGS + 1) * cols;
        for (verts, indices) in &geoms {
            assert_eq!(verts.len(), 4 * stride);
            assert_eq!(indices.len(), 4 * HORIZON_RINGS * HORIZON_SECTOR_COLS * 6);
        }
        // Verify wavy 3D outer rim deforms in both radius and elevation, and sector seams match.
        let mut rim_r_min = f32::INFINITY;
        let mut rim_r_max = f32::NEG_INFINITY;
        let mut rim_y_min = f32::INFINITY;
        let mut rim_y_max = f32::NEG_INFINITY;
        for (verts, _) in &geoms {
            for sector_local in 0..4 {
                let base = sector_local * stride + HORIZON_RINGS * cols;
                for s in 0..cols {
                    let p = verts[base + s].position;
                    let r = (p.xz() - bounds.center_xz).length();
                    rim_r_min = rim_r_min.min(r);
                    rim_r_max = rim_r_max.max(r);
                    rim_y_min = rim_y_min.min(p.y);
                    rim_y_max = rim_y_max.max(p.y);
                }
            }
        }
        assert!(
            rim_r_max > rim_r_min + 1500.0 && rim_y_max > rim_y_min + 100.0,
            "{name}: wavy outer rim must deform smoothly in r ({rim_r_min:.0}..{rim_r_max:.0}) and y ({rim_y_min:.0}..{rim_y_max:.0})"
        );
        // Seam between sector 0 (mat 1, local 0, col 24) and sector 1 (mat 0, local 0, col 0).
        let p_end_s0 = geoms[1].0[HORIZON_RINGS * cols + HORIZON_SECTOR_COLS].position;
        let p_start_s1 = geoms[0].0[HORIZON_RINGS * cols].position;
        assert!(
            (p_end_s0 - p_start_s1).length() < 1e-2,
            "{name}: sector seam mismatch: {p_end_s0:?} vs {p_start_s1:?}"
        );
    }
}

#[test]
fn compute_car_light_intensities_scales_with_headlights_brake_and_reverse() {
    let (head_day, tail_day, rev_day) = compute_car_light_intensities(0.0, 0.0, 0.0, false);
    assert_eq!(head_day, 0.0);
    assert_eq!(tail_day, 0.0);
    assert_eq!(rev_day, 0.0);

    // Braking during daytime turns on brake lamps without turning on headlights.
    let (head_day_brake, tail_day_brake, _) = compute_car_light_intensities(0.0, 0.0, 1.0, false);
    assert_eq!(head_day_brake, 0.0);
    assert!(tail_day_brake > 0.4);

    // Night high-beam + reverse.
    let (head_night, tail_night, rev_night) = compute_car_light_intensities(1.0, 1.0, 0.0, true);
    assert!(head_night > 4.0);
    assert!(tail_night > 0.2);
    assert!(rev_night > 1.0);
}

#[test]
fn brake_light_deadzone_is_binary_on_off() {
    assert!(!brake_light_active(0.0));
    assert!(!brake_light_active(0.02));
    assert!(!brake_light_active(BRAKE_LIGHT_DEADZONE - 0.001));
    assert!(brake_light_active(BRAKE_LIGHT_DEADZONE));
    assert!(brake_light_active(0.05));
    assert!(brake_light_active(1.0));
}

#[test]
fn exhaust_flame_dynamic_light_tracks_particles_and_glow() {
    let outlet = vec3(0.3, 0.25, -2.14);
    assert_eq!(
        exhaust_visuals::compute_exhaust_flame_light(outlet, &[], 0.0).3,
        0.0
    );

    let particles = [exhaust_visuals::ExhaustParticle {
        prev_position: vec3(0.3, 0.25, -2.1),
        position: vec3(0.3, 0.25, -2.1),
        velocity: Vec3::NEG_Z * 12.0,
        base_size: 0.15,
        intensity: 0.9,
        age_s: 0.0,
        lifetime_s: 0.12,
        roll: 0.0,
        seed: 0.0,
    }];
    let weak_particles = [exhaust_visuals::ExhaustParticle {
        intensity: 0.25,
        ..particles[0]
    }];
    let (pos, radius, color, intensity) =
        exhaust_visuals::compute_exhaust_flame_light(outlet, &particles, 0.8);
    let weak_intensity =
        exhaust_visuals::compute_exhaust_flame_light(outlet, &weak_particles, 0.2).3;
    assert!(intensity > 1.0 && intensity <= 2.8, "unexpected flame intensity {intensity}");
    assert!(intensity > weak_intensity * 2.5, "expected strong ({intensity}) >> weak ({weak_intensity})");
    assert_eq!(radius, 6.5);
    assert!(pos.z < -2.0, "flame light should sit just behind exhaust, got {pos:?}");
    assert!(color.x > color.y && color.y > color.z);
}

}
