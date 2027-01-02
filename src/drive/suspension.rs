use glam::*;

#[cfg(test)]
use std::sync::OnceLock;

use super::{
    CarSetup, Tires,
    suspension_profile::{AxleData, DamperData, Profile, TarmacAxle, point},
    tarmac_hard,
};

// 206 WRC period baseline: FIA A-5604, 02/01 WR art. 7 and 03/02 VO art. 7.
// https://historicdb.fia.com/sites/default/files/car_attachment/1766070001/a5604-99_206gt-to_18-24vo.pdf
// Both trains use a strut, lower arm and anti-roll bar. The rear has a toe link.
// FIA Appendix J (2000), art. 255 §4.1: 1230 kg in the 3000–3500 cm³ rally class.
// https://historicdb.fia.com/sites/default/files/regulations/1448547990/annexe_j_2000_low.pdf
pub(super) const MASS: f32 = 1230.0;
pub(super) const GRAVITY: f32 = 9.81;
const FRONT_WEIGHT_SHARE: f32 = 0.565;
pub(super) const UNDERBODY_POINTS_206: [f32; 3] = [-0.95, 0.0, 1.10];
pub(super) const UNDERBODY_CLEARANCE_206: f32 = 0.16;

// Preserve the steering coordinate used by earlier recordings.
pub(super) const STEERING_LOCK: f32 = 0.56;

const UNSPRUNG_MASSES: [f32; 2] = [43.0, 39.0];
#[cfg(test)]
pub(super) const SPRUNG_MASS: f32 = MASS - 2.0 * (UNSPRUNG_MASSES[0] + UNSPRUNG_MASSES[1]);

#[derive(Clone, Copy)]
pub(super) struct Setup {
    pub unsprung_mass: f32,
    pub bump: f32,
    pub droop: f32,
    pub spring: f32,
    pub bump_damping: f32,
    pub rebound_damping: f32,
    pub damper: DamperSetup,
    pub camber: f32,
}

#[derive(Clone, Copy)]
pub(super) struct DamperSetup {
    pub compression_knee: f32,
    pub rebound_knee: f32,
    pub hydraulic_window: f32,
    pub hydraulic_rate: f32,
    pub hydraulic_knee: f32,
    pub rubber_window: f32,
    pub rubber_rate: f32,
    pub top_out_window: f32,
    pub top_out_rate: f32,
}

impl From<DamperData> for DamperSetup {
    fn from(data: DamperData) -> Self {
        Self {
            compression_knee: data.compression_knee_mps,
            rebound_knee: data.rebound_knee_mps,
            hydraulic_window: data.hydraulic_window_mm * 0.001,
            hydraulic_rate: data.hydraulic_n_s_per_m,
            hydraulic_knee: data.hydraulic_knee_mps,
            rubber_window: data.bump_rubber_window_mm * 0.001,
            rubber_rate: data.bump_rubber_n_per_mm2 * 1e6,
            top_out_window: data.top_out_window_mm * 0.001,
            top_out_rate: data.top_out_n_per_mm2 * 1e6,
        }
    }
}

#[cfg(test)]
use super::suspension_profile::DEFAULT_PROFILE;

#[cfg(test)]
fn default_profile() -> Profile {
    static PROFILE: OnceLock<Profile> = OnceLock::new();
    *PROFILE.get_or_init(|| {
        serde_json::from_str(DEFAULT_PROFILE).expect("invalid built-in 206 profile")
    })
}

#[derive(Clone, Copy, serde::Deserialize, serde::Serialize)]
#[serde(untagged)]
pub(super) enum SprungCenterHeight {
    Shared(f32),
    PerAxle([f32; 2]),
}

impl SprungCenterHeight {
    pub fn axle_heights_m(self) -> [f32; 2] {
        match self {
            Self::Shared(height) => [height; 2],
            Self::PerAxle(heights) => heights,
        }
    }
}

#[derive(Clone, Copy, serde::Deserialize, serde::Serialize)]
#[serde(deny_unknown_fields)]
pub(super) struct ChassisSpec {
    pub mass_kg: f32,
    pub front_weight_share: f32,
    pub unsprung_kg: [f32; 2],
    pub center_height_m: SprungCenterHeight,
    pub inertia_kg_m2: [f32; 3],
    pub wheel_radius_m: [f32; 2],
    pub wheel_inertia_kg_m2: [f32; 2],
    #[serde(default, rename = "tire_grip_scale", skip_serializing)]
    _legacy_tire_grip_scale: Option<[f32; 2]>,
    pub aero_n_at_150_kmh: [f32; 2],
    /// Aerodynamic drag area Cd * A in m^2 (F_drag = -0.5 * rho * CdA * |v| * v).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub drag_area_m2: Option<f32>,
    // Relative rack deflection for the same road torque.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub steering_compliance_scale: Option<f32>,
    /// Optional nominal vertical reference load (N) per tire for carcass & SCTM scaling.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tire_reference_load_n: Option<f32>,
}

impl Default for ChassisSpec {
    fn default() -> Self {
        Self {
            mass_kg: MASS,
            front_weight_share: FRONT_WEIGHT_SHARE,
            unsprung_kg: UNSPRUNG_MASSES,
            // Front/rear above the original tire plane. Both use the same
            // estimate until we have evidence for a difference between axles.
            center_height_m: SprungCenterHeight::PerAxle([0.53, 0.53]),
            inertia_kg_m2: super::physics::CHASSIS_INERTIA.to_array(),
            wheel_radius_m: [tarmac_hard::RADIUS; 2],
            wheel_inertia_kg_m2: tarmac_hard::INERTIA,
            _legacy_tire_grip_scale: None,
            aero_n_at_150_kmh: [180.0, 340.0],
            drag_area_m2: Some(0.82),
            steering_compliance_scale: None,
            tire_reference_load_n: None,
        }
    }
}

impl ChassisSpec {
    pub fn sprung_mass(self) -> f32 {
        self.mass_kg - 2.0 * (self.unsprung_kg[0] + self.unsprung_kg[1])
    }

    pub fn drag_area_m2(self) -> f32 {
        self.drag_area_m2.unwrap_or(0.82)
    }

    pub fn tire_reference_load(self) -> f32 {
        self.tire_reference_load_n
            .unwrap_or(tarmac_hard::REFERENCE_LOAD * (self.mass_kg / MASS))
            .max(500.0)
    }

    pub fn inverse_mass_local(self) -> Vec3 {
        vec3(
            1.0 / self.mass_kg,
            1.0 / self.sprung_mass(),
            1.0 / self.mass_kg,
        )
    }

    pub fn inverse_mass(self, rotation: Quat, impulse: Vec3) -> Vec3 {
        rotation * ((rotation.conjugate() * impulse) * self.inverse_mass_local())
    }

    pub fn inverse_inertia(self, rotation: Quat, moment: Vec3) -> Vec3 {
        rotation * ((rotation.conjugate() * moment) / Vec3::from_array(self.inertia_kg_m2))
    }

    pub fn inverse_mass_at(self, rotation: Quat, arm: Vec3, direction: Vec3) -> f32 {
        let moment = arm.cross(direction);
        direction.dot(self.inverse_mass(rotation, direction))
            + moment.dot(self.inverse_inertia(rotation, moment))
    }
}

#[derive(Clone, Copy)]
pub(super) struct Axles {
    pub wheels: [Strut; 4],
    pub wheel_widths: [f32; 4],
    pub chassis: ChassisSpec,
    pub underbody: [Vec3; 3],
    base_setup: [Setup; 4],
    base_toe_in: [f32; 4],
    pub bar_stiffness: [f32; 2],
    base_bar_stiffness: [f32; 2],
    bar_stiffness_scale: [f32; 2],
    bar_material: [(f32, f32); 2],
    pub tarmac: Option<[TarmacAxle; 2]>,
    pub axle_z: [f32; 2],
    pub half_track: f32,
    pub ride_height: f32,
    pub original_ride_height: f32,
    pub ride_height_offset: f32,
    pub sprung_centers: [Vec3; 2],
    pub center_of_mass: Vec3,
}

impl Axles {
    #[cfg(test)]
    pub fn tune_suspension(&mut self, setup: CarSetup) {
        self.apply_suspension_setup(setup);
    }

    pub fn apply_suspension_setup(&mut self, setup: CarSetup) {
        if let Some(tarmac) = self.tarmac.filter(|_| setup.is_tarmac_suspension()) {
            self.apply_tarmac_setup(setup, &tarmac);
            return;
        }
        let tuning = setup.suspension_tuning();
        let rate = setup.spring_scale();
        self.ride_height_offset = setup.ride_height_mm() as f32 * 0.001;
        self.bar_stiffness = self.base_bar_stiffness;
        for (i, strut) in self.wheels.iter_mut().enumerate() {
            let mut s = self.base_setup[i];
            s.spring *= rate;
            s.bump_damping *= tuning.compression[i / 2];
            s.rebound_damping *= tuning.rebound[i / 2];
            s.damper.top_out_window *= tuning.top_out_window;
            s.damper.hydraulic_window += tuning.hydraulic_window_delta_mm[i / 2] * 0.001;
            if i >= 2 {
                s.damper.hydraulic_rate *= tuning.rear_hydraulic_rate;
            }
            strut.setup = s;
            strut.toe_in = self.base_toe_in[i];
            strut.set_static_height(self.ride_height_offset);
        }
    }

    fn apply_tarmac_setup(&mut self, setup: CarSetup, tarmac: &[TarmacAxle; 2]) {
        let tuning = setup.suspension_tuning();
        let spring_scale = setup.spring_scale();
        self.ride_height_offset = setup.ride_height_mm() as f32 * 0.001;
        for (axle, (wheels, spec)) in self.wheels.chunks_exact_mut(2).zip(tarmac).enumerate() {
            if let (Some(a), Some(b)) = (wheels[0].bar, wheels[1].bar) {
                let length = (a.axis.x - b.axis.x).abs();
                let (inner_mm, shear_gpa) = self.bar_material[axle];
                let inner_mm = if inner_mm < spec.bar_diameter_mm {
                    inner_mm
                } else {
                    0.0
                };
                self.bar_stiffness[axle] =
                    bar_stiffness(length, spec.bar_diameter_mm, inner_mm, shear_gpa)
                        * self.bar_stiffness_scale[axle];
            }
            for (j, strut) in wheels.iter_mut().enumerate() {
                let i = axle * 2 + j;
                let mut s = self.base_setup[i];
                s.bump = spec.bump_mm * 0.001;
                s.droop = spec.droop_mm * 0.001;
                s.spring = spec.spring_n_per_mm * 1000.0 * spring_scale;
                s.bump_damping = spec.compression_n_s_per_m * tuning.compression[axle];
                s.rebound_damping = spec.rebound_n_s_per_m * tuning.rebound[axle];
                s.damper = spec.damper.into();
                s.camber -= spec.camber_offset_deg.to_radians();
                strut.setup = s;
                strut.toe_in = self.base_toe_in[i] + spec.toe_in_offset_deg.to_radians();
                strut.set_static_height(self.ride_height_offset);
            }
        }
    }

    pub fn static_ride_height(self) -> f32 {
        self.ride_height + self.ride_height_offset
    }

    pub fn static_ride_height_for(self, tires: Tires) -> f32 {
        let ride_height = self
            .wheels
            .iter()
            .map(|wheel| wheel.static_radius_for(tires) - wheel.hub.y)
            .sum::<f32>()
            * 0.25;
        ride_height + self.ride_height_offset
    }

    pub fn has_anti_roll(&self, axle: usize) -> bool {
        let i = 2 * axle;
        self.wheels[i].bar.is_some() && self.wheels[i + 1].bar.is_some()
    }

    pub fn recompute_mass_and_equilibrium(&mut self) {
        let chassis = self.chassis;
        let [front_height, rear_height] = chassis.center_height_m.axle_heights_m();
        let front_center = vec3(0.0, front_height - self.original_ride_height, self.axle_z[0]);
        let rear_center = vec3(0.0, rear_height - self.original_ride_height, self.axle_z[1]);
        let sprung = chassis.sprung_mass().max(50.0);
        let front_sprung_share = ((chassis.mass_kg * chassis.front_weight_share
            - 2.0 * chassis.unsprung_kg[0])
            / sprung)
            .clamp(0.05, 0.95);
        self.sprung_centers = [front_center, rear_center];
        self.center_of_mass = rear_center + (front_center - rear_center) * front_sprung_share;
        let ref_load = chassis.tire_reference_load();
        for (i, strut) in self.wheels.iter_mut().enumerate() {
            let axle = i / 2;
            let share = if axle == 0 {
                chassis.front_weight_share
            } else {
                1.0 - chassis.front_weight_share
            };
            strut.setup.unsprung_mass = chassis.unsprung_kg[axle];
            strut.static_load = (chassis.mass_kg * GRAVITY * share * 0.5).max(200.0);
            strut.tire_reference_load = ref_load;
            strut.recompute_static_equilibrium(self.ride_height_offset);
        }
        let prev_rh = self.ride_height;
        self.ride_height = self
            .wheels
            .iter()
            .map(|wheel| wheel.static_radius() - wheel.hub.y)
            .sum::<f32>()
            * 0.25;
        let rh_delta = self.ride_height - prev_rh;
        for pt in &mut self.underbody {
            pt.y -= rh_delta;
        }
    }

    #[cfg(test)]
    pub fn new(centers: [Vec3; 4], model_radii: [f32; 4]) -> Self {
        let mut axles = Self::from_chassis(centers, model_radii, ChassisSpec::default());
        axles.tarmac = Some(super::suspension_profile::tarmac_206());
        axles.underbody = UNDERBODY_POINTS_206.map(|z| {
            vec3(
                0.0,
                UNDERBODY_CLEARANCE_206 - axles.ride_height + super::BODY_VERTICAL_OFFSET,
                z,
            )
        });
        axles
    }

    #[cfg(test)]
    pub fn from_chassis(centers: [Vec3; 4], model_radii: [f32; 4], chassis: ChassisSpec) -> Self {
        Self::from_profile(centers, model_radii, chassis, default_profile())
    }

    pub fn from_config(
        centers: [Vec3; 4],
        model_radii: [f32; 4],
        chassis: ChassisSpec,
        json: &str,
    ) -> Result<Self, String> {
        let profile: Profile = serde_json::from_str(json).map_err(|e| e.to_string())?;
        profile.validate()?;
        Self::from_profile(centers, model_radii, chassis, profile).validate_trains(profile)
    }

    fn from_profile(
        centers: [Vec3; 4],
        model_radii: [f32; 4],
        chassis: ChassisSpec,
        profile: Profile,
    ) -> Self {
        let front = (centers[0].z + centers[1].z) * 0.5;
        let rear = (centers[2].z + centers[3].z) * 0.5;
        let half_track = centers.iter().map(|center| center.x.abs()).sum::<f32>() * 0.25;
        let (wheels, bar_stiffness, bar_material, bar_stiffness_scale) =
            Self::build_trains(centers, profile, chassis);
        let base_setup = wheels.map(|wheel| wheel.setup);
        let base_toe_in = wheels.map(|wheel| wheel.toe_in);
        let original_ride_height =
            (0..4).map(|i| model_radii[i] - centers[i].y).sum::<f32>() * 0.25;
        let ride_height = wheels
            .iter()
            .map(|wheel| wheel.static_radius() - wheel.hub.y)
            .sum::<f32>()
            * 0.25;
        let [front_height, rear_height] = chassis.center_height_m.axle_heights_m();
        let front_center = vec3(0.0, front_height - original_ride_height, front);
        let rear_center = vec3(0.0, rear_height - original_ride_height, rear);
        let front_sprung_share = (chassis.mass_kg * chassis.front_weight_share
            - 2.0 * chassis.unsprung_kg[0])
            / chassis.sprung_mass();
        Self {
            wheels,
            wheel_widths: [super::tire::REFERENCE_TIRE_WIDTH; 4],
            base_setup,
            base_toe_in,
            bar_stiffness,
            base_bar_stiffness: bar_stiffness,
            bar_stiffness_scale,
            bar_material,
            tarmac: None,
            axle_z: [front, rear],
            half_track,
            ride_height,
            original_ride_height,
            ride_height_offset: 0.0,
            chassis,
            underbody: [Vec3::ZERO; 3],
            sprung_centers: [front_center, rear_center],
            center_of_mass: rear_center + (front_center - rear_center) * front_sprung_share,
        }
    }
    pub fn with_profile(self, json: &str) -> Result<Self, String> {
        let profile: Profile = serde_json::from_str(json).map_err(|e| e.to_string())?;
        profile.validate()?;
        let (wheels, bar_stiffness, bar_material, bar_stiffness_scale) =
            Self::build_trains(self.wheels.map(|wheel| wheel.hub), profile, self.chassis);
        let base_setup = wheels.map(|wheel| wheel.setup);
        let base_toe_in = wheels.map(|wheel| wheel.toe_in);
        Self {
            wheels,
            base_setup,
            base_toe_in,
            bar_stiffness,
            base_bar_stiffness: bar_stiffness,
            bar_stiffness_scale,
            bar_material,
            ride_height_offset: 0.0,
            ..self
        }
        .validate_trains(profile)
    }

    pub fn with_vehicle_and_profile(
        self,
        chassis: ChassisSpec,
        tarmac: Option<[TarmacAxle; 2]>,
        json: &str,
    ) -> Result<Self, String> {
        let profile: Profile = serde_json::from_str(json).map_err(|e| e.to_string())?;
        profile.validate()?;
        let (wheels, bar_stiffness, bar_material, bar_stiffness_scale) =
            Self::build_trains(self.wheels.map(|wheel| wheel.hub), profile, chassis);
        let base_setup = wheels.map(|wheel| wheel.setup);
        let base_toe_in = wheels.map(|wheel| wheel.toe_in);
        let ride_height = wheels
            .iter()
            .map(|wheel| wheel.static_radius() - wheel.hub.y)
            .sum::<f32>()
            * 0.25;
        let [front_height, rear_height] = chassis.center_height_m.axle_heights_m();
        let front_center = vec3(0.0, front_height - self.original_ride_height, self.axle_z[0]);
        let rear_center = vec3(0.0, rear_height - self.original_ride_height, self.axle_z[1]);
        let front_sprung_share = (chassis.mass_kg * chassis.front_weight_share
            - 2.0 * chassis.unsprung_kg[0])
            / chassis.sprung_mass();
        Self {
            wheels,
            base_setup,
            base_toe_in,
            bar_stiffness,
            base_bar_stiffness: bar_stiffness,
            bar_stiffness_scale,
            bar_material,
            tarmac,
            ride_height,
            ride_height_offset: 0.0,
            chassis,
            sprung_centers: [front_center, rear_center],
            center_of_mass: rear_center + (front_center - rear_center) * front_sprung_share,
            ..self
        }
        .validate_trains(profile)
    }

    fn validate_trains(self, profile: Profile) -> Result<Self, String> {
        for (i, wheel) in self.wheels.iter().enumerate() {
            let bad_closure = (0..=40).any(|sample| {
                let travel = (-wheel.setup.droop).lerp(wheel.setup.bump, sample as f32 / 40.0);
                let damper = wheel.damper_motion(Wheel {
                    travel,
                    ..Wheel::default()
                });
                let spring = wheel.spring_motion(travel, damper);
                let bad_bar = wheel.bar.is_some_and(|_| {
                    let bar = wheel.bar_motion(travel);
                    !(bar.closure_error.abs() < 0.00005
                        && bar.lever_arm.abs() > 0.01
                        && bar.ratio.is_finite())
                });
                let hub_moves_up = wheel.pose(travel + 0.0005, 0.0).offset.y
                    > wheel.pose(travel - 0.0005, 0.0).offset.y;
                bad_bar
                    || !hub_moves_up
                    || !(damper.ratio.is_finite() && damper.ratio > 0.0)
                    || !(spring.ratio.is_finite() && spring.ratio > 0.0)
                    || (wheel.trailing_damper.is_none()
                        && (0..=16).any(|step| {
                            let command = (-STEERING_LOCK).lerp(STEERING_LOCK, step as f32 / 16.0);
                            let joint = wheel.linkage(travel, command);
                            let length = joint.link_inner.distance(joint.link_outer);
                            let axis = (joint.upper - joint.ball).normalize();
                            let radius = joint.link_outer - joint.ball;
                            let moment_arm = (joint.link_inner - joint.link_outer)
                                .normalize()
                                .dot(axis.cross(radius));
                            let upper_closed = wheel.upper_arm.is_none_or(|arm| {
                                ((joint.upper - joint.ball).length_squared()
                                    - arm.upright_length_squared)
                                    .abs()
                                    < 0.00002
                                    && (joint.upper - arm.center)
                                        .cross(arm.center - joint.ball)
                                        .dot(arm.axis)
                                        .abs()
                                        > 0.001
                            });
                            !((length - wheel.link_length_squared.sqrt()).abs() < 0.00005
                                && moment_arm.abs() > 0.005
                                && upper_closed)
                        }))
            });
            let height_range = CarSetup::MAX_RIDE_HEIGHT_MM as f32 * 0.001;
            let free_droop = -wheel.setup.droop + wheel.setup.damper.top_out_window;
            let hydraulic_window = wheel.setup.damper.hydraulic_window
                + if i >= 2 {
                    CarSetup::REAR_HYDRAULIC_WINDOW_DELTA_MM * 0.001
                } else {
                    0.0
                };
            let free_bump =
                wheel.setup.bump - wheel.setup.damper.rubber_window.max(hydraulic_window);
            let fits_height_range = wheel.pose(free_droop, 0.0).offset.y <= -height_range
                && wheel.pose(free_bump, 0.0).offset.y >= height_range;
            if !fits_height_range {
                return Err(format!(
                    "course insuffisante pour la hauteur de caisse à la roue {}",
                    i + 1
                ));
            }
            if i < 2
                && wheel.setup.damper.hydraulic_window
                    <= CarSetup::FRONT_HYDRAULIC_WINDOW_REDUCTION_MM * 0.001
            {
                return Err("butée hydraulique avant trop courte pour le réglage bas".into());
            }
            if bad_closure || !(wheel.preload.is_finite() && wheel.preload > 0.0) {
                return Err(format!(
                    "liaison hors course ou singulière à la roue {}",
                    i + 1
                ));
            }
        }
        if [profile.front, profile.rear]
            .iter()
            .zip(self.bar_stiffness)
            .any(|(axle, rate)| axle.anti_roll.is_some() && !(rate.is_finite() && rate > 0.0))
        {
            return Err("raideur de barre invalide".into());
        }
        Ok(self)
    }

    pub fn rack_displacement(self, command: f32) -> f32 {
        -self.wheels[0].rack_travel * command
    }

    pub fn wheel_pose(self, i: usize, travel: [f32; 4], steering: f32) -> WheelPose {
        if i >= 2
            && let Some(rc_y_offset) = self.wheels[i].live_axle_rc_y
        {
            let y_l = self.wheels[2].pose(travel[2], 0.0).offset.y;
            let y_r = self.wheels[3].pose(travel[3], 0.0).offset.y;
            let track = (self.wheels[2].hub.x - self.wheels[3].hub.x)
                .abs()
                .max(0.2);
            let phi = (y_l - y_r).atan2(track);
            let rc_y_local = rc_y_offset - 0.5 * (y_l + y_r);
            let mut pose = self.wheels[i].pose(travel[i], 0.0);
            pose.rotation = Quat::from_rotation_z(phi) * pose.rotation;
            pose.offset.x += rc_y_local * phi.sin();
            return pose;
        }
        self.wheels[i].pose(travel[i], steering)
    }

    pub fn wheel_pose_and_jacobian(
        self,
        i: usize,
        travel: [f32; 4],
        steering: f32,
    ) -> (WheelPose, WheelJacobian) {
        if i >= 2
            && let Some(rc_y_offset) = self.wheels[i].live_axle_rc_y
        {
            let y_l = self.wheels[2].pose(travel[2], 0.0).offset.y;
            let y_r = self.wheels[3].pose(travel[3], 0.0).offset.y;
            let track = (self.wheels[2].hub.x - self.wheels[3].hub.x)
                .abs()
                .max(0.2);
            let phi = (y_l - y_r).atan2(track);
            let rc_y_local = rc_y_offset - 0.5 * (y_l + y_r);
            let mut pose = self.wheels[i].pose(travel[i], 0.0);
            pose.rotation = Quat::from_rotation_z(phi) * pose.rotation;
            pose.offset.x += rc_y_local * phi.sin();
            let mut jac = self.wheels[i].jacobian(travel[i], 0.0);
            let dphi_dq = self.wheels[i].side * jac.hub.y / track;
            jac.upright_omega.z += dphi_dq;
            jac.hub.x += rc_y_local * dphi_dq;
            return (pose, jac);
        }
        (
            self.wheels[i].pose(travel[i], steering),
            self.wheels[i].jacobian(travel[i], steering),
        )
    }

    /// Front-view projection above the line joining the two tyre contacts.
    pub fn roll_center_height(self, axle: usize, travel: [f32; 4]) -> Option<f32> {
        if axle == 1
            && let Some(rc_y_offset) = self.wheels[2].live_axle_rc_y
        {
            let y_l = self.wheels[2].pose(travel[2], 0.0).offset.y;
            let y_r = self.wheels[3].pose(travel[3], 0.0).offset.y;
            let height = self.wheels[2].static_radius() + rc_y_offset - 0.5 * (y_l + y_r);
            return height.is_finite().then_some(height);
        }
        let i = 2 * axle;
        let (left, left_swing) = self.wheels[i].front_view_swing(travel[i]);
        let (right, right_swing) = self.wheels[i + 1].front_view_swing(travel[i + 1]);
        let span = left - right;
        let intersection = left_swing.perp_dot(right_swing);
        if intersection.abs() <= 1e-5 * left_swing.length() * right_swing.length() {
            return None;
        }
        let center = right + right_swing * (span.perp_dot(left_swing) / -intersection);
        let baseline = right.y + (center.x - right.x) * span.y / span.x;
        let height = center.y - baseline;
        height.is_finite().then_some(height)
    }

    pub fn ackermann_percent(self, steering: [f32; 2]) -> Option<f32> {
        let [a, b] = steering.map(f32::to_radians);
        if a * b <= 0.0 || a.abs().min(b.abs()) < 2.0_f32.to_radians() {
            return None;
        }
        let difference = b.tan().recip() - a.tan().recip();
        let width = (self.wheels[0].hub.x - self.wheels[1].hub.x).abs();
        let percent = 100.0 * difference * (self.axle_z[0] - self.axle_z[1]) / width;
        percent.is_finite().then_some(percent)
    }

    fn build_trains(
        centers: [Vec3; 4],
        profile: Profile,
        chassis: ChassisSpec,
    ) -> ([Strut; 4], [f32; 2], [(f32, f32); 2], [f32; 2]) {
        let data = [profile.front, profile.rear];
        let wheels = std::array::from_fn(|i| {
            Strut::from_data(centers[i], i, data[i / 2], profile.damper, chassis)
        });
        let material = std::array::from_fn(|axle| {
            data[axle]
                .anti_roll
                .map_or((0.0, 79.0), |bar| (bar.inner_diameter_mm, bar.shear_modulus_gpa))
        });
        let stiffness_scale = std::array::from_fn(|axle| {
            data[axle]
                .anti_roll
                .and_then(|bar| bar.stiffness_scale)
                .unwrap_or(1.0)
        });
        let stiffness = std::array::from_fn(|axle| {
            let Some(bar) = data[axle].anti_roll else {
                return 0.0;
            };
            let [a, b] = [
                wheels[2 * axle].bar.unwrap(),
                wheels[2 * axle + 1].bar.unwrap(),
            ];
            let length = (a.axis.x - b.axis.x).abs();
            bar_stiffness(
                length,
                bar.outer_diameter_mm,
                bar.inner_diameter_mm,
                bar.shear_modulus_gpa,
            ) * stiffness_scale[axle]
        });
        (wheels, stiffness, material, stiffness_scale)
    }

    pub fn anti_roll(self, travel: [f32; 4]) -> [AntiRoll; 2] {
        self.anti_roll_with_play(travel, [0.0; 2])
    }

    pub fn anti_roll_with_play(self, travel: [f32; 4], link_play_rad: [f32; 2]) -> [AntiRoll; 2] {
        std::array::from_fn(|axle| {
            let stiffness = self.bar_stiffness[axle];
            if stiffness == 0.0 {
                return AntiRoll::default();
            }
            let i = 2 * axle;
            let joints = [
                self.wheels[i].bar_motion(travel[i]),
                self.wheels[i + 1].bar_motion(travel[i + 1]),
            ];
            let raw_twist = joints[0].angle - joints[1].angle;
            let play = link_play_rad[axle].max(0.0);
            let twist = if play > 0.0 {
                (raw_twist.abs() - play).max(0.0) * raw_twist.signum()
            } else {
                raw_twist
            };
            let torque = stiffness * twist;
            let end_torque = [torque, -torque];
            AntiRoll {
                joints,
                twist,
                torque,
                stiffness,
                wheel_force: std::array::from_fn(|j| end_torque[j] * joints[j].ratio),
                link_force: std::array::from_fn(|j| end_torque[j] / joints[j].lever_arm),
            }
        })
    }
}

fn bar_stiffness(length: f32, outer_mm: f32, inner_mm: f32, shear_modulus_gpa: f32) -> f32 {
    let outer = outer_mm * 0.001;
    let inner = inner_mm * 0.001;
    let polar_moment = std::f32::consts::PI / 32.0 * (outer.powi(4) - inner.powi(4));
    shear_modulus_gpa * 1e9 * polar_moment / length
}

#[derive(Clone, Copy)]
pub(super) struct Strut {
    pub setup: Setup,
    pub hub: Vec3,
    pub static_load: f32,
    pub tire_reference_load: f32,
    pub free_radius: f32,
    pub static_travel: f32,
    pub side: f32,
    pub rack_travel: f32,
    pub toe_in: f32,
    arm_pivots: [Vec3; 2],
    bar: Option<BarEnd>,
    arm_center: Vec3,
    arm_radial: Vec3,
    arm_tangent: Vec3,
    ball: Vec3,
    upper: Vec3,
    rest_axis: Vec3,
    rest_length: f32,
    preload: f32,
    link_outer: Vec3,
    link_inner: Vec3,
    link_length_squared: f32,
    link_branch: f32,
    upper_arm: Option<UpperArm>,
    inverted_arm: Option<InvertedArm>,
    trailing_damper: Option<Vec3>,
    live_axle_rc_y: Option<f32>,
    rubber_cone: Option<RubberCone>,
}

#[derive(Clone, Copy)]
struct UpperArm {
    pivots: [Vec3; 2],
    axis: Vec3,
    center: Vec3,
    radial: Vec3,
    upright_length_squared: f32,
    branch: f32,
    damper_attachment: Vec3,
    damper_on_upper_arm: bool,
}

#[derive(Clone, Copy)]
struct RubberCone {
    chassis: Vec3,
    attachment: Vec3,
    rest_length: f32,
    progression: f32,
}

#[derive(Clone, Copy)]
struct InvertedArm {
    frame: Quat,
    damper_attachment: Vec3,
    damper_axis: Vec3,
    damper_height: f32,
    damper_offset_squared: f32,
}

#[derive(Clone, Copy, Default)]
pub(super) struct Wheel {
    pub travel: f32,
    pub speed: f32,
    pub spin: f32,
    pub spin_rate: f32,
    pub relaxed_slip: Vec2,
    pub contact_deflection: Vec2,
    pub lateral_shear_m: f32,
    pub normalized_slip: f32,
    pub last_tire_force: Vec2,
}

pub(super) struct SuspensionForce {
    pub compression: f32,
    pub speed: f32,
    pub damper_shaft_force: f32,
    pub total: f32,
    pub spring: f32,
    pub damper: f32,
    pub anti_roll: f32,
    pub bump_stop: f32,
    pub top_out: f32,
}

#[derive(Clone, Copy, Default)]
pub(super) struct BarMotion {
    pub bearing: Vec3,
    pub axis: Vec3,
    pub tip: Vec3,
    pub attachment: Vec3,
    angle: f32,
    ratio: f32,
    lever_arm: f32,
    closure_error: f32,
}

#[derive(Default)]
pub(super) struct AntiRoll {
    pub joints: [BarMotion; 2],
    pub twist: f32,
    pub torque: f32,
    pub stiffness: f32,
    pub wheel_force: [f32; 2],
    pub link_force: [f32; 2],
}

#[derive(Clone, Copy)]
struct BarEnd {
    bearing: Vec3,
    axis: Vec3,
    radial: Vec3,
    attachment: Vec3,
    length: f32,
    branch: f32,
}

impl BarEnd {
    fn new(bearing: Vec3, axis: Vec3, tip: Vec3, attachment: Vec3) -> Self {
        let radial = tip - axis;
        let branch = (attachment - axis).dot(Vec3::X.cross(radial)).signum();
        Self {
            bearing,
            axis,
            radial,
            attachment,
            length: tip.distance(attachment),
            branch,
        }
    }

    fn motion(self, attachment: Vec3, attachment_derivative: Vec3) -> BarMotion {
        // One rigid drop link closes the lever circle against the moving arm.
        let (angle, rotation) = solve_link(
            Vec3::X,
            self.radial,
            attachment - self.axis,
            self.length.powi(2),
            self.branch,
        );
        let radial = rotation * self.radial;
        let tip = self.axis + radial;
        let link = attachment - tip;
        let lever_arm = link.normalize().dot(Vec3::X.cross(radial));
        // Differentiate the constant-length constraint. The energy gradient
        // then gives the restoring force along each suspension coordinate.
        let ratio = link.normalize().dot(attachment_derivative) / lever_arm;
        BarMotion {
            bearing: self.bearing,
            axis: self.axis,
            tip,
            attachment,
            angle,
            ratio,
            lever_arm,
            closure_error: link.length() - self.length,
        }
    }
}

fn solve_link(
    axis: Vec3,
    radial: Vec3,
    target: Vec3,
    length_squared: f32,
    branch: f32,
) -> (f32, Quat) {
    let along = target.dot(radial);
    let across = target.dot(axis.cross(radial));
    let closure = (target.length_squared() + radial.length_squared() - length_squared) * 0.5;
    let angle =
        across.atan2(along) - branch * (closure / along.hypot(across)).clamp(-1.0, 1.0).acos();
    (angle, Quat::from_axis_angle(axis, angle))
}

#[derive(Clone, Copy, Default)]
pub(super) struct Alignment {
    pub camber_deg: f32,
    pub hub_travel_mm: f32,
    pub steer_deg: f32,
    pub toe_in_deg: f32,
    pub caster_deg: f32,
    pub kpi_deg: f32,
    pub scrub_mm: f32,
    pub trail_mm: f32,
    pub motion_ratio: f32,
    pub cone_motion_ratio: Option<f32>,
    pub bump_steer_deg_per_mm: f32,
}

#[derive(Clone, Copy)]
pub(super) struct WheelPose {
    pub offset: Vec3,
    pub rotation: Quat,
}

#[derive(Clone, Copy)]
pub(super) struct WheelJacobian {
    pub hub: Vec3,
    pub upright_omega: Vec3,
}

pub(super) struct Linkage {
    pub arm_pivots: [Vec3; 2],
    pub ball: Vec3,
    pub upper: Vec3,
    pub link_inner: Vec3,
    pub link_outer: Vec3,
    pub upper_pivots: Option<[Vec3; 2]>,
    pub damper_ends: [Vec3; 2],
    pub inverted_arm: bool,
    pub trailing_arm: bool,
    pub cone_ends: Option<[Vec3; 2]>,
}

#[derive(Clone, Copy)]
pub(super) struct DamperMotion {
    pub compression: f32,
    pub speed: f32,
    pub ratio: f32,
}

impl Default for WheelPose {
    fn default() -> Self {
        Self {
            offset: Vec3::ZERO,
            rotation: Quat::IDENTITY,
        }
    }
}

impl Strut {
    #[cfg(test)]
    fn new(hub: Vec3, index: usize) -> Self {
        let profile = default_profile();
        let data = [profile.front, profile.rear][index / 2];
        Self::from_data(hub, index, data, profile.damper, ChassisSpec::default())
    }

    fn from_data(
        hub: Vec3,
        index: usize,
        data: AxleData,
        damper: DamperData,
        chassis: ChassisSpec,
    ) -> Self {
        let setup = Setup {
            unsprung_mass: chassis.unsprung_kg[index / 2],
            bump: data.bump_mm * 0.001,
            droop: data.droop_mm * 0.001,
            spring: data.spring_n_per_mm * 1000.0,
            bump_damping: data.compression_n_s_per_m,
            rebound_damping: data.rebound_n_s_per_m,
            damper: damper.into(),
            camber: -data.camber_deg.to_radians(),
        };
        let side = if index.is_multiple_of(2) { 1.0 } else { -1.0 };
        let anchor = |mm| {
            let offset = point(mm);
            hub + offset.with_x(offset.x * side)
        };
        let ball = anchor(data.ball_mm);
        let upper = anchor(data.top_mount_mm);
        let arm_pivots = data.arm_pivots_mm.map(anchor);
        let [hinge, other] = arm_pivots;
        let axis = (other - hinge).normalize();
        let arm_center = hinge + axis * (ball - hinge).dot(axis);
        let arm_radial = ball - arm_center;
        let arm_tangent = side * axis.cross(arm_radial);
        let upper_arm = data.upper_arm.map(|data| {
            let pivots = data.pivots_mm.map(anchor);
            let axis = (pivots[1] - pivots[0]).normalize();
            let joint = anchor(data.ball_mm);
            let center = pivots[0] + axis * (joint - pivots[0]).dot(axis);
            let radial = joint - center;
            UpperArm {
                pivots,
                axis,
                center,
                radial,
                upright_length_squared: joint.distance_squared(ball),
                branch: (ball - center).dot(axis.cross(radial)).signum(),
                damper_attachment: anchor(data.damper_arm_mm),
                damper_on_upper_arm: data.damper_on_upper_arm,
            }
        });
        let rest_axis = upper_arm
            .map_or(upper - ball, |arm| arm.center + arm.radial - ball)
            .normalize();
        let link_outer = data
            .link_upright_mm
            .map_or(Vec3::ZERO, |p| anchor(p) - ball);
        let link_inner = data.link_inboard_mm.map_or(ball, anchor);
        let inverted_arm = data.inverted_arm.map(|data| {
            let attachment = anchor(data.damper_upright_mm);
            let damper_axis = (upper - attachment).normalize();
            let damper_height = (upper - ball).dot(damper_axis);
            let perpendicular = upper - ball - damper_axis * damper_height;
            InvertedArm {
                frame: Self::inverted_arm_frame(link_outer, link_inner - ball),
                damper_attachment: attachment - ball,
                damper_axis,
                damper_height,
                damper_offset_squared: perpendicular.length_squared(),
            }
        });
        let share = if index < 2 {
            chassis.front_weight_share
        } else {
            1.0 - chassis.front_weight_share
        };
        let static_load = chassis.mass_kg * GRAVITY * share * 0.5;
        let bar = data.anti_roll.map(|bar| {
            BarEnd::new(
                anchor(bar.bearing_mm),
                anchor(bar.lever_axis_mm),
                anchor(bar.lever_tip_mm),
                anchor(bar.drop_link_arm_mm),
            )
        });
        let trailing_damper = data.trailing_arm.map(|arm| anchor(arm.damper_arm_mm));
        let live_axle_rc_y = data
            .trailing_arm
            .and_then(|arm| arm.live_axle_rc_y_mm)
            .map(|mm| mm * 0.001);
        let rubber_cone = data.rubber_cone.map(|cone| {
            let chassis = anchor(cone.chassis_mm);
            let attachment = anchor(cone.arm_mm);
            RubberCone {
                chassis,
                attachment,
                rest_length: chassis.distance(attachment),
                progression: cone.progression_per_mm * 1000.0,
            }
        });
        let mut wheel = Self {
            setup,
            hub,
            static_load,
            tire_reference_load: chassis.tire_reference_load(),
            free_radius: chassis.wheel_radius_m[index / 2],
            static_travel: 0.0,
            side,
            rack_travel: data.rack_half_stroke_mm * 0.001 / STEERING_LOCK,
            toe_in: data.toe_in_deg.to_radians(),
            arm_pivots,
            bar,
            arm_center,
            arm_radial,
            arm_tangent,
            ball,
            upper,
            rest_axis,
            rest_length: upper.distance(
                trailing_damper
                    .or(upper_arm.map(|arm| arm.damper_attachment))
                    .unwrap_or(ball),
            ),
            preload: 0.0,
            link_outer,
            link_inner,
            link_length_squared: (link_inner - ball - link_outer).length_squared(),
            link_branch: (link_inner - ball)
                .dot(rest_axis.cross(link_outer))
                .signum(),
            upper_arm,
            inverted_arm,
            trailing_damper,
            live_axle_rc_y,
            rubber_cone,
        };
        if let Some(arm) = inverted_arm {
            wheel.rest_length = upper.distance(ball + arm.damper_attachment);
        }
        let rest_ratio = wheel
            .spring_motion(0.0, wheel.damper_motion(Wheel::default()))
            .ratio;
        wheel.preload =
            (static_load - setup.unsprung_mass * GRAVITY) * wheel.hub_vertical_ratio(0.0)
                / rest_ratio;
        wheel
    }

    fn arm_angle(self, travel: f32) -> f32 {
        let amplitude = self.arm_radial.y.hypot(self.arm_tangent.y);
        let phase = self.arm_radial.y.atan2(self.arm_tangent.y);
        ((self.arm_radial.y + travel) / amplitude)
            .clamp(-1.0, 1.0)
            .asin()
            - phase
    }

    fn arm(self, travel: f32) -> (Vec3, Vec3) {
        let (sin, cos) = self.arm_angle(travel).sin_cos();
        let ball = self.arm_center + self.arm_radial * cos + self.arm_tangent * sin;
        let tangent = self.arm_tangent * cos - self.arm_radial * sin;
        (ball, tangent / tangent.y)
    }

    fn lower_arm_point(self, attachment: Vec3, travel: f32) -> (Vec3, Vec3) {
        let arm_rotation = self.lower_arm_rotation(travel);
        let axis = (self.arm_pivots[1] - self.arm_pivots[0]).normalize() * self.side;
        let attachment = self.arm_center + arm_rotation * (attachment - self.arm_center);
        let attachment_tangent = axis.cross(attachment - self.arm_center);
        let ball_tangent = axis.cross(arm_rotation * self.arm_radial);
        (attachment, attachment_tangent / ball_tangent.y)
    }

    fn lower_arm_rotation(self, travel: f32) -> Quat {
        let axis = (self.arm_pivots[1] - self.arm_pivots[0]).normalize() * self.side;
        Quat::from_axis_angle(axis, self.arm_angle(travel))
    }

    fn upper_arm_rotation(arm: UpperArm, ball: Vec3) -> Quat {
        solve_link(
            arm.axis,
            arm.radial,
            ball - arm.center,
            arm.upright_length_squared,
            arm.branch,
        )
        .1
    }

    fn upper_arm_point(self, arm: UpperArm, attachment: Vec3, travel: f32) -> (Vec3, Vec3) {
        let (ball, ball_motion) = self.arm(travel);
        let rotation = Self::upper_arm_rotation(arm, ball);
        let joint_radius = rotation * arm.radial;
        let upright = arm.center + joint_radius - ball;
        let angle_rate = upright.dot(ball_motion) / upright.dot(arm.axis.cross(joint_radius));
        let radius = rotation * (attachment - arm.center);
        (arm.center + radius, arm.axis.cross(radius) * angle_rate)
    }

    fn cone_attachment(self, cone: RubberCone, travel: f32) -> (Vec3, Vec3) {
        match self.upper_arm {
            Some(arm) => self.upper_arm_point(arm, cone.attachment, travel),
            None => self.lower_arm_point(cone.attachment, travel),
        }
    }

    fn inverted_arm_frame(outer_axis: Vec3, inner: Vec3) -> Quat {
        let x = outer_axis.normalize();
        let z = x.cross(inner).normalize();
        Quat::from_mat3(&Mat3::from_cols(x, z.cross(x), z))
    }

    fn bar_motion(self, travel: f32) -> BarMotion {
        let bar = self.bar.unwrap();
        let (attachment, derivative) = if let Some(arm) = self.inverted_arm {
            let attachment_at = |travel| {
                let (ball, upright, _, _) = self.solve_upright(travel, 0.0);
                let frame =
                    Self::inverted_arm_frame(upright * self.link_outer, self.link_inner - ball);
                ball + frame * (arm.frame.inverse() * (bar.attachment - self.ball))
            };
            const STEP: f32 = 0.0005;
            (
                attachment_at(travel),
                (attachment_at(travel + STEP) - attachment_at(travel - STEP)) / (2.0 * STEP),
            )
        } else {
            self.lower_arm_point(bar.attachment, travel)
        };
        bar.motion(attachment, derivative)
    }

    pub fn pose(self, travel: f32, steering: f32) -> WheelPose {
        let (ball, upright, _, _) = self.solve_upright(travel, steering);
        self.wheel_pose(ball, upright)
    }

    pub fn jacobian(self, travel: f32, steering: f32) -> WheelJacobian {
        const DELTA: f32 = 0.0005;
        let minus = self.pose(travel - DELTA, steering);
        let plus = self.pose(travel + DELTA, steering);
        let hub = (plus.offset - minus.offset) / (2.0 * DELTA);
        let mut d_rot = plus.rotation * minus.rotation.conjugate();
        if d_rot.w < 0.0 {
            d_rot = -d_rot;
        }
        WheelJacobian {
            hub,
            upright_omega: d_rot.to_scaled_axis() / (2.0 * DELTA),
        }
    }

    pub fn hub_vertical_ratio(self, travel: f32) -> f32 {
        self.jacobian(travel, 0.0).hub.y
    }

    pub fn steering_axis(self, travel: f32, steering: f32) -> (Vec3, Vec3) {
        let (ball, _, _, upper) = self.solve_upright(travel, steering);
        (ball, (upper - ball).normalize())
    }

    fn wheel_pose(self, ball: Vec3, upright: Quat) -> WheelPose {
        WheelPose {
            offset: ball + upright * (self.hub - self.ball) - self.hub,
            rotation: upright
                * Quat::from_rotation_y(-self.side * self.toe_in)
                * Quat::from_rotation_z(self.side * self.setup.camber),
        }
    }

    pub fn linkage(self, travel: f32, steering: f32) -> Linkage {
        let (ball, upright, link_inner, upper) = self.solve_upright(travel, steering);
        let damper_base = if let Some(arm) = self.inverted_arm {
            ball + upright * arm.damper_attachment
        } else {
            self.damper_attachment(travel).0
        };
        Linkage {
            arm_pivots: self.arm_pivots,
            ball,
            upper,
            link_inner,
            link_outer: ball + upright * self.link_outer,
            upper_pivots: self.upper_arm.map(|arm| arm.pivots),
            damper_ends: [self.upper, damper_base],
            inverted_arm: self.inverted_arm.is_some(),
            trailing_arm: self.trailing_damper.is_some(),
            cone_ends: self
                .rubber_cone
                .map(|cone| [cone.chassis, self.cone_attachment(cone, travel).0]),
        }
    }

    fn solve_upright(self, travel: f32, steering: f32) -> (Vec3, Quat, Vec3, Vec3) {
        let (ball, _) = self.arm(travel);
        if self.trailing_damper.is_some() {
            return (ball, self.lower_arm_rotation(travel), ball, ball + Vec3::Y);
        }
        let upper = self.upper_arm.map_or(self.upper, |arm| {
            arm.center + Self::upper_arm_rotation(arm, ball) * arm.radial
        });
        let axis = (upper - ball).normalize();
        // The rear strut is offset from the lower joint. Rebuild the vector to
        // its strut top in upright coordinates before closing the second joint.
        let reference = self.inverted_arm.map_or(self.rest_axis, |arm| {
            let height = ((upper - ball).length_squared() - arm.damper_offset_squared).sqrt();
            ((self.upper - self.ball) + arm.damper_axis * (height - arm.damper_height)).normalize()
        });
        let upright = if self.upper_arm.is_some() || self.inverted_arm.is_some() {
            // The two directions remain in the same hemisphere. Preserve
            // small rotations for the finite differences around neutral.
            Quat::from_vec4(reference.cross(axis).extend(1.0 + reference.dot(axis))).normalize()
        } else {
            Quat::from_rotation_arc(reference, axis)
        };
        let outer = upright * self.link_outer;
        let axial = axis * outer.dot(axis);
        let radial = outer - axial;
        let link_inner = self.link_inner - Vec3::X * self.rack_travel * steering;
        let (_, turn) = solve_link(
            axis,
            radial,
            link_inner - ball - axial,
            self.link_length_squared,
            self.link_branch,
        );
        let upright = turn * upright;
        (ball, upright, link_inner, upper)
    }

    fn front_view_swing(self, travel: f32) -> (Vec2, Vec2) {
        let pose = self.pose(travel, 0.0);
        let hub = (self.hub + pose.offset).xy();
        let axle = (pose.rotation * Vec3::X).xy().normalize();
        let contact = hub - vec2(-axle.y, axle.x) * self.static_radius();
        let low = self.pose(travel - 0.0005, 0.0);
        let high = self.pose(travel + 0.0005, 0.0);
        let hub_delta = high.offset.xy() - low.offset.xy();
        let camber = |pose: WheelPose| {
            let axle = pose.rotation * Vec3::X;
            axle.y.atan2(axle.x)
        };
        let angle_delta = camber(high) - camber(low);
        // Scale the contact-to-instant-centre vector by the angular change,
        // so the line remains usable with an instant centre at infinity.
        let swing = (hub - contact) * angle_delta + vec2(-hub_delta.y, hub_delta.x);
        (contact, swing)
    }

    pub fn alignment(self, wheel: Wheel, steering: f32) -> Alignment {
        let (ball, upright, _, upper) = self.solve_upright(wheel.travel, steering);
        let pose = self.wheel_pose(ball, upright);
        let axis = (upper - ball).normalize();
        let forward = pose.rotation * Vec3::Z;
        let outward = self.side * (pose.rotation * Vec3::X);
        let steer_deg = forward.x.atan2(forward.z).to_degrees();
        let hub = self.hub + pose.offset;
        let tire_contact = hub - (Vec3::Y - outward * outward.y).normalize() * self.static_radius();
        let axis_at_ground = ball + axis * ((tire_contact.y - ball.y) / axis.y);
        let heading = vec3(forward.x, 0.0, forward.z).normalize();
        let outward_horizontal = self.side * Vec3::Y.cross(heading);
        // Local derivative at fixed rack, using actual vertical hub motion.
        const SAMPLE: f32 = 0.0005;
        let pose_a = self.pose(wheel.travel - SAMPLE, steering);
        let pose_b = self.pose(wheel.travel + SAMPLE, steering);
        let hub_delta = pose_b.offset.y - pose_a.offset.y;
        let toe = |pose: WheelPose| {
            let direction = pose.rotation * Vec3::Z;
            -self.side * direction.x.atan2(direction.z).to_degrees()
        };
        let damper = self.damper_motion(wheel);
        let vertical_scale = 2.0 * SAMPLE / hub_delta;
        Alignment {
            camber_deg: -outward.y.asin().to_degrees(),
            hub_travel_mm: (pose.offset.y - self.pose(0.0, steering).offset.y) * 1000.0,
            steer_deg,
            toe_in_deg: -self.side * steer_deg,
            caster_deg: (-axis.z).atan2(axis.y).to_degrees(),
            kpi_deg: (-self.side * axis.x).atan2(axis.y).to_degrees(),
            scrub_mm: if self.trailing_damper.is_some() {
                0.0
            } else {
                (tire_contact - axis_at_ground).dot(outward_horizontal) * 1000.0
            },
            trail_mm: if self.trailing_damper.is_some() {
                0.0
            } else {
                (axis_at_ground - tire_contact).dot(heading) * 1000.0
            },
            motion_ratio: damper.ratio * vertical_scale,
            cone_motion_ratio: self
                .rubber_cone
                .map(|_| self.spring_motion(wheel.travel, damper).ratio * vertical_scale),
            bump_steer_deg_per_mm: (toe(pose_b) - toe(pose_a)) / (hub_delta * 1000.0),
        }
    }

    fn damper_attachment(self, travel: f32) -> (Vec3, Vec3) {
        if let Some(arm) = self.upper_arm {
            if arm.damper_on_upper_arm {
                self.upper_arm_point(arm, arm.damper_attachment, travel)
            } else {
                self.lower_arm_point(arm.damper_attachment, travel)
            }
        } else if let Some(attachment) = self.trailing_damper {
            self.lower_arm_point(attachment, travel)
        } else {
            self.arm(travel)
        }
    }

    pub fn damper_motion(self, wheel: Wheel) -> DamperMotion {
        let (attachment, motion) = self.damper_attachment(wheel.travel);
        let strut = self.upper - attachment;
        let (length, ratio) = if let Some(arm) = self.inverted_arm {
            let height = (strut.length_squared() - arm.damper_offset_squared).sqrt();
            (
                self.rest_length + height - arm.damper_height,
                strut.dot(motion) / height,
            )
        } else {
            let length = strut.length();
            (length, strut.dot(motion) / length)
        };
        DamperMotion {
            compression: self.rest_length - length,
            speed: wheel.speed * ratio,
            ratio,
        }
    }

    fn spring_motion(self, travel: f32, damper: DamperMotion) -> DamperMotion {
        let Some(cone) = self.rubber_cone else {
            return damper;
        };
        let (attachment, motion) = self.cone_attachment(cone, travel);
        let axis = cone.chassis - attachment;
        let length = axis.length();
        DamperMotion {
            compression: cone.rest_length - length,
            ratio: axis.dot(motion) / length,
            speed: 0.0,
        }
    }

    fn spring_increment(self, compression: f32) -> f32 {
        let curve = self
            .rubber_cone
            .map_or(1.0, |cone| 1.0 + cone.progression * compression.max(0.0));
        self.setup.spring * compression * curve
    }

    fn set_static_height(&mut self, height_offset: f32) {
        if height_offset == 0.0 {
            return;
        }
        self.recompute_static_equilibrium(height_offset);
    }

    pub fn recompute_static_equilibrium(&mut self, height_offset: f32) {
        // Moving the spring seat shifts the equilibrium on the existing
        // linkage. Keep the physical travel limits attached to the chassis.
        let mut low = -self.setup.droop;
        let mut high = self.setup.bump;
        if height_offset == 0.0 {
            self.static_travel = 0.0_f32.clamp(low, high);
        } else {
            for _ in 0..20 {
                let travel = (low + high) * 0.5;
                if self.pose(travel, 0.0).offset.y < -height_offset {
                    low = travel;
                } else {
                    high = travel;
                }
            }
            self.static_travel = ((low + high) * 0.5).clamp(-self.setup.droop, self.setup.bump);
        }
        let motion = self.damper_motion(Wheel {
            travel: self.static_travel,
            ..Wheel::default()
        });
        let sprung_load = (self.static_load - self.setup.unsprung_mass * GRAVITY).max(50.0);
        let spring = self.spring_motion(self.static_travel, motion);
        let ratio = spring.ratio.max(0.05);
        self.preload = sprung_load * self.hub_vertical_ratio(self.static_travel) / ratio
            - self.spring_increment(spring.compression);
    }

    pub fn suspension_force(self, wheel: Wheel, anti_roll: f32) -> SuspensionForce {
        let motion = self.damper_motion(wheel);
        let damper_speed = motion.speed;
        // Let the wheel move over sharp edges in compression. Keep more
        // damping in extension to dissipate the energy stored in the spring.
        let (damping, knee_speed) = if damper_speed >= 0.0 {
            (self.setup.bump_damping, self.setup.damper.compression_knee)
        } else {
            (self.setup.rebound_damping, self.setup.damper.rebound_knee)
        };
        let damper_force = damping * damper_speed / (1.0 + damper_speed.abs() / knee_speed);
        let spring = self.spring_motion(wheel.travel, motion);
        let spring_force = (self.preload + self.spring_increment(spring.compression)).max(0.0);
        let suspension = if self.rubber_cone.is_some() {
            spring_force * spring.ratio + damper_force * motion.ratio
        } else {
            (spring_force + damper_force) * motion.ratio
        };
        let damper = self.setup.damper;
        let rubber_travel = (wheel.travel - (self.setup.bump - damper.rubber_window)).max(0.0);
        let droop_travel = (-wheel.travel - (self.setup.droop - damper.top_out_window)).max(0.0);
        let bump_stop = damper.rubber_rate * rubber_travel.powi(2);
        let top_out = damper.top_out_rate * droop_travel * droop_travel;
        SuspensionForce {
            compression: motion.compression,
            speed: motion.speed,
            damper_shaft_force: damper_force,
            total: suspension + anti_roll + bump_stop - top_out,
            spring: spring_force * spring.ratio,
            damper: damper_force * motion.ratio,
            anti_roll,
            bump_stop,
            top_out,
        }
    }

    pub fn hydraulic_stop_speed(self, travel: f32, free_speed: f32, dt: f32) -> f32 {
        self.hydraulic_stop_speed_with_mass(travel, free_speed, self.setup.unsprung_mass, dt)
    }

    pub fn hydraulic_stop_speed_with_mass(
        self,
        travel: f32,
        free_speed: f32,
        mass: f32,
        dt: f32,
    ) -> f32 {
        let damper = self.setup.damper;
        let window = damper.hydraulic_window;
        let start = self.setup.bump - window;
        if free_speed <= 0.0 || travel + free_speed * dt <= start {
            return free_speed;
        }

        // Solve the damping impulse with the resulting wheel speed. The force
        // rises with depth and speed, so it cannot reverse compression in one tick.
        let mut low = 0.0;
        let mut high = free_speed;
        for _ in 0..12 {
            let speed = (low + high) * 0.5;
            let depth = ((travel + speed * dt - start) / window).clamp(0.0, 1.0);
            let force =
                damper.hydraulic_rate * depth * speed / (1.0 + speed / damper.hydraulic_knee);
            if speed + force * dt / mass > free_speed {
                high = speed;
            } else {
                low = speed;
            }
        }
        (low + high) * 0.5
    }

    pub fn static_radius(self) -> f32 {
        self.static_radius_for(Tires::DryTarmac)
    }

    pub fn static_radius_for(self, tires: Tires) -> f32 {
        let carcass = tarmac_hard::Carcass::for_tires(tires, self.tire_reference_load);
        self.free_radius - self.static_load / carcass.vertical_rate(tarmac_hard::IDEAL_PRESSURE)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn combines_axle_centers_using_sprung_mass() {
        let chassis = ChassisSpec {
            center_height_m: serde_json::from_str("[0.60, 0.50]").unwrap(),
            ..ChassisSpec::default()
        };
        let axles = Axles::from_chassis(
            [
                vec3(0.76, 0.0, 1.16),
                vec3(-0.76, 0.0, 1.16),
                vec3(0.76, 0.0, -1.29),
                vec3(-0.76, 0.0, -1.29),
            ],
            [0.33; 4],
            chassis,
        );
        let [front, rear] = axles.sprung_centers;
        assert!(front.abs_diff_eq(vec3(0.0, 0.27, 1.16), 1e-6));
        assert!(rear.abs_diff_eq(vec3(0.0, 0.17, -1.29), 1e-6));
        let expected = (front * 608.95 + rear * 457.05) / 1066.0;
        assert!(axles.center_of_mass.abs_diff_eq(expected, 1e-6));
    }

    #[test]
    fn validates_206_hardpoints_and_resolves_bar_through_full_wheel_travel() {
        let axles = Axles::new(
            [
                vec3(0.76, 0.0, 1.16),
                vec3(-0.76, 0.0, 1.16),
                vec3(0.76, 0.0, -1.29),
                vec3(-0.76, 0.0, -1.29),
            ],
            [0.327; 4],
        );
        let axles = axles.with_profile(DEFAULT_PROFILE).unwrap();
        let [left, right] = [axles.wheels[0], axles.wheels[1]];
        let left = left.alignment(Wheel::default(), 0.0);
        let right = right.alignment(Wheel::default(), 0.0);
        assert!((left.camber_deg + 1.65).abs() < 0.001);
        assert!((left.camber_deg - right.camber_deg).abs() < 0.001);
        assert!((left.caster_deg - right.caster_deg).abs() < 0.001);
        assert!((0.7..1.2).contains(&left.motion_ratio));
        for axle in 0..2 {
            let roll_center = axles.roll_center_height(axle, [0.0; 4]).unwrap();
            assert!(roll_center.abs() < 0.5, "{roll_center}");
        }
        let inner = 25.0_f32;
        let width = axles.wheels[0].hub.x - axles.wheels[1].hub.x;
        let wheelbase = axles.axle_z[0] - axles.axle_z[1];
        let outer = (inner.to_radians().tan().recip() + width / wheelbase)
            .recip()
            .atan()
            .to_degrees();
        for angles in [[inner, outer], [-outer, -inner]] {
            assert!((axles.ackermann_percent(angles).unwrap() - 100.0).abs() < 0.001);
        }
        for (i, bar) in axles.anti_roll([0.0; 4]).into_iter().enumerate() {
            for (j, joint) in bar.joints.into_iter().enumerate() {
                assert!(joint.axis.y > axles.wheels[i * 2 + j].hub.y);
                assert!(joint.tip.y > joint.attachment.y);
            }
        }
        for wheel in &axles.wheels[..2] {
            let neutral = wheel.alignment(Wheel::default(), 0.0).toe_in_deg;
            for travel in [-0.12, -0.09, -0.06, -0.03, 0.03, 0.06, 0.09, 0.12] {
                let pose = Wheel {
                    travel,
                    ..Default::default()
                };
                let toe = wheel.alignment(pose, 0.0).toe_in_deg;
                assert!((toe - neutral).abs() < 1.0, "travel {travel}: toe {toe}");
            }
        }
        let bad =
            DEFAULT_PROFILE.replace("\"outer_diameter_mm\": 15.0", "\"outer_diameter_mm\": 0");
        assert!(axles.with_profile(&bad).is_err());
        for travel in [-0.09, 0.0, 0.12] {
            for axle in axles.anti_roll([travel; 4]) {
                assert!(axle.torque.abs() < 0.001);
            }
        }
        let travel = [0.060, -0.035, 0.040, -0.070];
        let energy = |travel| {
            axles
                .anti_roll(travel)
                .map(|bar| 0.5 * bar.stiffness * bar.twist.powi(2))
        };
        for (i, bar) in axles.anti_roll(travel).into_iter().enumerate() {
            assert!(bar.wheel_force[0] > 0.0 && bar.wheel_force[1] < 0.0);
            for j in 0..2 {
                let mut a = travel;
                let mut b = travel;
                a[2 * i + j] -= 0.0001;
                b[2 * i + j] += 0.0001;
                let gradient = (energy(b)[i] - energy(a)[i]) / 0.0002;
                assert!((gradient - bar.wheel_force[j]).abs() < 1.0);
            }
        }
    }

    #[test]
    fn front_wheels_approach_parallel_at_full_lock_and_rear_toe_stays_neutral() {
        let wheels: [Strut; 4] = std::array::from_fn(|i| Strut::new(Vec3::ZERO, i));
        let toe = |i: usize, travel, steering| {
            let forward = wheels[i].pose(travel, steering).rotation * Vec3::Z;
            forward.x.atan2(forward.z).to_degrees()
        };
        for steering in [-STEERING_LOCK, STEERING_LOCK] {
            let left = toe(0, 0.0, steering);
            let right = toe(1, 0.0, steering);
            assert!((left - right).abs() < 0.15, "{left:.2}° / {right:.2}°");
            assert!((33.0..34.0).contains(&left.abs()));
            for left_travel in [-0.04, 0.0, 0.04] {
                for right_travel in [-0.04, 0.0, 0.04] {
                    let gap = toe(0, left_travel, steering) - toe(1, right_travel, steering);
                    assert!(gap.abs() < 1.7, "{left_travel} / {right_travel}: {gap:.2}°");
                }
            }
        }
        for travel in [-0.07, -0.035, 0.035, 0.07] {
            assert!(toe(2, travel, 0.0).abs() < 0.25);
            assert!(toe(3, travel, 0.0).abs() < 0.25);
        }
    }

    #[test]
    fn strut_and_toe_link_constrain_upright_over_the_gravel_travel() {
        for i in 0..4 {
            let strut = Strut::new(Vec3::ZERO, i);
            let setup = strut.setup;
            for travel in [-setup.droop, 0.0, setup.bump] {
                for steering in [-0.56, 0.0, 0.56] {
                    let (ball, _) = strut.arm(travel);
                    let pose = strut.pose(travel, steering);
                    let upright = pose.rotation * Quat::from_rotation_z(-strut.side * setup.camber);
                    let rack = -strut.rack_travel * steering;
                    let outer = ball + upright * strut.link_outer;
                    let inner = strut.link_inner + Vec3::X * rack;
                    assert!(
                        (outer.distance_squared(inner) - strut.link_length_squared).abs() < 1e-5,
                        "{i}: {travel} / {steering}"
                    );
                    assert!((ball.y - strut.ball.y - travel).abs() < 1e-6);
                    assert!(
                        (upright * strut.rest_axis)
                            .abs_diff_eq((strut.upper - ball).normalize(), 1e-5)
                    );
                }
            }
            let neutral = strut.pose(0.0, 0.0);
            let bumped = strut.pose(0.08, 0.0);
            assert!(bumped.offset.y > 0.065);
            assert!((bumped.rotation * Vec3::X).distance(neutral.rotation * Vec3::X) > 0.005);
        }
    }
    #[test]
    fn stratos_closes_both_trains_and_resolves_damper_motion() {
        let manifest: serde_json::Value =
            serde_json::from_str(include_str!("../../cars/stratos/car.json")).unwrap();
        let centers: [[f32; 3]; 4] =
            serde_json::from_value(manifest["wheel_centers_m"].clone()).unwrap();
        let axles = Axles::from_chassis(
            centers.map(Vec3::from_array),
            [0.275, 0.275, 0.285, 0.285],
            serde_json::from_value(manifest["chassis"].clone()).unwrap(),
        )
        .with_profile(include_str!("../../cars/stratos/suspension.json"))
        .unwrap();
        for a in 0..2 {
            let left = axles.wheels[2 * a];
            let right = axles.wheels[2 * a + 1];
            let rest = left.linkage(0.0, 0.0);
            assert_eq!(rest.upper_pivots.is_some(), a == 0);
            assert_eq!(rest.inverted_arm, a == 1);
            assert!(left.pose(0.0, 0.0).offset.length() < 0.00001);
            for sample in 0..=54 {
                let travel = (-left.setup.droop).lerp(left.setup.bump, sample as f32 / 54.0);
                let wheel = Wheel {
                    travel,
                    ..Wheel::default()
                };
                for steering in [-STEERING_LOCK, 0.0, STEERING_LOCK] {
                    let joint = left.linkage(travel, steering);
                    let pose = left.pose(travel, steering);
                    let mirrored = right.pose(travel, -steering);
                    assert!(
                        pose.offset
                            .abs_diff_eq(mirrored.offset.with_x(-mirrored.offset.x), 1e-5)
                    );
                    let damper = left.damper_motion(wheel);
                    assert!(
                        (left.rest_length
                            - joint.damper_ends[0].distance(joint.damper_ends[1])
                            - damper.compression)
                            .abs()
                            < 1e-5
                    );
                    if joint.inverted_arm {
                        let (ball, upright, _, _) = left.solve_upright(travel, steering);
                        let arm = left.inverted_arm.unwrap();
                        assert_eq!(ball, joint.ball);
                        assert!((upright * arm.damper_axis).abs_diff_eq(
                            (joint.damper_ends[0] - joint.damper_ends[1]).normalize(),
                            1e-5
                        ));
                        let [inner, radius_rod] = joint.arm_pivots;
                        assert!(
                            (joint.ball.distance(inner) - rest.ball.distance(inner)).abs() < 1e-5
                        );
                        assert!(
                            (joint.ball.distance(radius_rod) - rest.ball.distance(radius_rod))
                                .abs()
                                < 1e-5
                        );
                    }
                    if let Some(pivots) = joint.upper_pivots {
                        for pivot in pivots {
                            assert!(
                                (joint.upper.distance(pivot) - rest.upper.distance(pivot)).abs()
                                    < 1e-5
                            );
                        }
                    }
                }
                let bars = axles.anti_roll([travel; 4]);
                assert!(bars[a].twist.abs() < 1e-5);
                let alignment = left.alignment(wheel, 0.0);
                println!(
                    "STRATOS,{a},{:.5},{:.5},{:.5},{:.5},{:.5},{:.5}",
                    alignment.hub_travel_mm,
                    alignment.camber_deg,
                    alignment.toe_in_deg,
                    alignment.motion_ratio,
                    left.damper_motion(wheel).compression * 1000.0,
                    left.pose(travel, 0.0).offset.x * 1000.0
                );
            }
        }
        let front = [axles.wheels[0], axles.wheels[1]];
        let angles = front.map(|wheel| wheel.alignment(Wheel::default(), STEERING_LOCK).steer_deg);
        assert!(angles[0] > angles[1] && angles[1] > 0.0, "{angles:?}");
        let roll_centers = [0, 1].map(|axle| axles.roll_center_height(axle, [0.0; 4]).unwrap());
        println!("Stratos: full lock {angles:?} deg, roll centers {roll_centers:?} m");
    }

    #[test]
    fn mini_closes_both_trains_with_separate_progressive_cones() {
        let centers = [
            vec3(0.621, -0.39488, 1.0021),
            vec3(-0.621, -0.39488, 1.0021),
            vec3(0.6015, -0.39488, -1.0329),
            vec3(-0.6015, -0.39488, -1.0329),
        ];
        let mini: super::super::vehicle::Vehicle =
            serde_json::from_str(include_str!("../../cars/mini/car.json")).unwrap();
        let axles = Axles::from_chassis(centers, [0.248; 4], mini.chassis)
            .with_profile(include_str!("../../cars/mini/suspension.json"))
            .unwrap();
        for axle in 0..2 {
            let [left, right] = [axles.wheels[axle * 2], axles.wheels[axle * 2 + 1]];
            let rest = left.linkage(0.0, 0.0);
            let cone = left.rubber_cone.unwrap();
            assert_eq!(rest.upper_pivots.is_some(), axle == 0);
            assert_eq!(rest.trailing_arm, axle == 1);
            assert_eq!(
                axles.anti_roll([0.01, -0.01, 0.02, -0.02])[axle].torque,
                0.0
            );
            assert!(left.spring_increment(0.02) > 2.0 * left.spring_increment(0.01));
            for sample in 0..=180 {
                let travel = -0.075 + sample as f32 * 0.001;
                let joint = left.linkage(travel, 0.0);
                let wheel = Wheel {
                    travel,
                    ..Wheel::default()
                };
                let damper = left.damper_motion(wheel);
                let spring = left.spring_motion(travel, damper);
                let alignment = left.alignment(wheel, 0.0);
                let [top, base] = joint.damper_ends;
                let [seat, attachment] = joint.cone_ends.unwrap();
                assert!((left.rest_length - top.distance(base) - damper.compression).abs() < 1e-6);
                assert!(
                    (cone.rest_length - seat.distance(attachment) - spring.compression).abs()
                        < 1e-6
                );
                let spring_at = |travel| left.spring_motion(travel, damper).compression;
                let derivative = (spring_at(travel + 0.0005) - spring_at(travel - 0.0005)) / 0.001;
                assert!((derivative - spring.ratio).abs() < 0.001);
                for steering in [-STEERING_LOCK, 0.0, STEERING_LOCK] {
                    let a = left.pose(travel, steering);
                    let b = right.pose(travel, -steering);
                    assert!(a.offset.distance(b.offset.with_x(-b.offset.x)) < 1e-6);
                    if axle == 1 {
                        assert_eq!(a.rotation, left.pose(travel, 0.0).rotation);
                        assert!(
                            (joint.ball.distance(rest.arm_pivots[0])
                                - rest.ball.distance(rest.arm_pivots[0]))
                            .abs()
                                < 1e-6
                        );
                    }
                }
                assert!((alignment.toe_in_deg - left.toe_in.to_degrees()).abs() < 0.35);
                let lateral = left.pose(travel, 0.0).offset.x;
                println!(
                    "MINI,{axle},{:.3},{:.5},{:.5},{:.5},{:.5},{:.5},{:.5},{:.5}",
                    travel * 1000.0,
                    alignment.hub_travel_mm,
                    alignment.camber_deg,
                    alignment.toe_in_deg,
                    alignment.motion_ratio,
                    spring.ratio,
                    spring.compression * 1000.0,
                    lateral * 1000.0
                );
                if [0, 75, 180].contains(&sample) {
                    let a = left.alignment(wheel, 0.0);
                    println!(
                        "Mini {axle}: hub {:.2} mm, camber {:.2}°, toe {:.2}°, damper {:.3}, cone {:.3}, cone travel {:.2} mm",
                        a.hub_travel_mm,
                        a.camber_deg,
                        a.toe_in_deg,
                        a.motion_ratio,
                        spring.ratio,
                        spring.compression * 1000.0
                    );
                }
            }
        }
        let lock = [0, 1].map(|i| {
            axles.wheels[i]
                .alignment(Wheel::default(), STEERING_LOCK)
                .steer_deg
        });
        println!(
            "Mini: full lock {lock:?} deg, Ackermann {:?}",
            axles.ackermann_percent(lock)
        );
        assert!(lock[0].abs().min(lock[1].abs()) > 20.0);
        assert!(lock[0] > lock[1]);
        let mut setup = CarSetup::with_tires(mini.tires);
        setup.adjust(super::super::Adjustment::Suspension, -5);
        for _ in 0..=10 {
            let mut tuned = axles;
            tuned.apply_suspension_setup(setup);
            for strut in tuned.wheels {
                let spring = strut.suspension_force(
                    Wheel {
                        travel: strut.static_travel,
                        ..Default::default()
                    },
                    0.0,
                );
                let load = (strut.static_load - strut.setup.unsprung_mass * GRAVITY)
                    * strut.hub_vertical_ratio(strut.static_travel);
                assert!((spring.total - load).abs() < 0.1);
            }
            setup.adjust(super::super::Adjustment::Suspension, 1);
        }
    }

    #[test]
    fn peugeot_205_closes_both_trains_with_symmetry_and_ackermann() {
        let p205: super::super::vehicle::Vehicle =
            serde_json::from_str(include_str!("../../cars/205/car.json")).unwrap();
        let profile = include_str!("../../cars/205/suspension.json");
        let centers = p205.wheel_centers_m.unwrap().map(Vec3::from_array);
        let [front_radius, rear_radius] = p205.chassis.wheel_radius_m;
        let mut axles = Axles::new(centers, [front_radius, front_radius, rear_radius, rear_radius])
            .with_vehicle_and_profile(p205.chassis, p205.tarmac_suspension, profile)
            .unwrap();
        axles.apply_suspension_setup(CarSetup::with_tires(p205.tires));
        let [front, _, rear, _] = axles.wheels;
        let mut gravel_rc = [0.0_f32; 2];
        for (axle, strut) in [(0, front), (1, rear)] {
            let other = axles.wheels[axle * 2 + 1];
            let mut min_camber = f32::INFINITY;
            let mut max_camber = f32::NEG_INFINITY;
            let mut min_toe = f32::INFINITY;
            let mut max_toe = f32::NEG_INFINITY;
            for step in -20..=20 {
                let fraction = step as f32 / 20.0;
                let travel = if fraction < 0.0 {
                    fraction * strut.setup.droop
                } else {
                    fraction * strut.setup.bump
                };
                let left = strut.alignment(Wheel { travel, ..Default::default() }, 0.0);
                let right = other.alignment(Wheel { travel, ..Default::default() }, 0.0);
                assert!(left.camber_deg.is_finite() && left.steer_deg.is_finite());
                assert!(
                    (left.camber_deg - right.camber_deg).abs() < 1e-3,
                    "axle {axle} step {step}: asymmetric camber"
                );
                assert!(
                    (left.steer_deg + right.steer_deg).abs() < 1e-3,
                    "axle {axle} step {step}: asymmetric toe"
                );
                let bar = axles.anti_roll([travel; 4])[axle].twist;
                assert!(bar.abs() < 1e-5, "axle {axle} step {step}: non-zero bar {bar}");
                min_camber = min_camber.min(left.camber_deg);
                max_camber = max_camber.max(left.camber_deg);
                min_toe = min_toe.min(left.toe_in_deg);
                max_toe = max_toe.max(left.toe_in_deg);
            }
            let neutral = strut.alignment(Wheel::default(), 0.0);
            let bump = strut.alignment(Wheel { travel: strut.setup.bump, ..Default::default() }, 0.0);
            let rc_gravel_mm = axles.roll_center_height(axle, [0.0; 4]).unwrap() * 1000.0;
            let toe_span = max_toe - min_toe;
            gravel_rc[axle] = rc_gravel_mm;
            println!(
                "205 gravel axle {axle}: neutral camber={:.2}°, bump camber={:.2}°, range=[{min_camber:.2}, {max_camber:.2}]°, motion_ratio={:.3}, toe={:.2}° ([{min_toe:.2}, {max_toe:.2}]°, span={toe_span:.2}°), RC={rc_gravel_mm:.1}mm",
                neutral.camber_deg, bump.camber_deg, neutral.motion_ratio, neutral.toe_in_deg
            );
            assert!(bump.camber_deg < neutral.camber_deg, "axle {axle} should gain negative camber in bump");
            assert!(rc_gravel_mm > 50.0, "axle {axle} gravel RC should be positive: {rc_gravel_mm:.1}mm");
            assert!(toe_span < 0.25, "axle {axle} gravel toe span too high: {toe_span:.2}°");
        }
        assert!(
            gravel_rc[0] > gravel_rc[1],
            "205 gravel RC front ({:.1}mm) should be > rear ({:.1}mm)",
            gravel_rc[0],
            gravel_rc[1]
        );
        let lock = [0, 1].map(|i| {
            axles.wheels[i]
                .alignment(Wheel::default(), STEERING_LOCK)
                .steer_deg
        });
        println!(
            "205: full lock {lock:?} deg, Ackermann {:?}",
            axles.ackermann_percent(lock)
        );
        assert!(lock[0].abs().min(lock[1].abs()) > 20.0);
        assert!(lock[0] > lock[1]);

        let france_setup = super::super::Stage::FRANCE.default_car_setup(Some("205"), p205.tires);
        assert!(france_setup.is_tarmac_suspension());
        assert_eq!(france_setup.ride_height_mm(), -24);
        axles.apply_suspension_setup(france_setup);
        let static_travel = axles.wheels.map(|wheel| wheel.static_travel);
        let mut tarmac_rc = [0.0_f32; 2];
        let mut tarmac_camber = [0.0_f32; 2];
        for (axle, strut) in [(0, axles.wheels[0]), (1, axles.wheels[2])] {
            let other = axles.wheels[axle * 2 + 1];
            let mut min_toe = f32::INFINITY;
            let mut max_toe = f32::NEG_INFINITY;
            for step in -20..=20 {
                let fraction = step as f32 / 20.0;
                let travel = if fraction < 0.0 {
                    fraction * strut.setup.droop
                } else {
                    fraction * strut.setup.bump
                };
                let left = strut.alignment(Wheel { travel, ..Default::default() }, 0.0);
                let right = other.alignment(Wheel { travel, ..Default::default() }, 0.0);
                assert!(left.camber_deg.is_finite() && left.steer_deg.is_finite());
                assert!((left.camber_deg - right.camber_deg).abs() < 1e-3);
                assert!((left.steer_deg + right.steer_deg).abs() < 1e-3);
                min_toe = min_toe.min(left.toe_in_deg);
                max_toe = max_toe.max(left.toe_in_deg);
            }
            let tarmac_static = strut.alignment(
                Wheel { travel: strut.static_travel, ..Default::default() },
                0.0,
            );
            let rc_tarmac_mm = axles.roll_center_height(axle, static_travel).unwrap() * 1000.0;
            let droop_spring = strut.suspension_force(Wheel { travel: -0.020, ..Default::default() }, 0.0).spring;
            tarmac_rc[axle] = rc_tarmac_mm;
            tarmac_camber[axle] = tarmac_static.camber_deg;
            println!(
                "205 tarmac(-24mm) axle {axle}: static travel={:.1}mm, camber={:.2}°, toe={:.2}° ([{min_toe:.2}, {max_toe:.2}]°), motion_ratio={:.3}, RC={rc_tarmac_mm:.1}mm, spring@-20mm={droop_spring:.0}N",
                strut.static_travel * 1000.0,
                tarmac_static.camber_deg,
                tarmac_static.toe_in_deg,
                tarmac_static.motion_ratio
            );
            assert!(
                rc_tarmac_mm > 40.0,
                "axle {axle} tarmac(-24mm) RC should be > 40.0mm, got {rc_tarmac_mm:.1}mm"
            );
            assert!(
                (-3.3..=-1.7).contains(&tarmac_static.camber_deg),
                "axle {axle} tarmac static camber out of range: {:.2}°",
                tarmac_static.camber_deg
            );
            assert!(
                droop_spring > 100.0,
                "axle {axle} tarmac(-24mm) spring unseated at -20mm droop: {droop_spring:.1}N"
            );
        }
        assert!(
            tarmac_rc[0] > tarmac_rc[1],
            "205 tarmac(-24mm) RC front ({:.1}mm) should be > rear ({:.1}mm)",
            tarmac_rc[0],
            tarmac_rc[1]
        );
        assert!(
            tarmac_camber[1] < tarmac_camber[0],
            "205 tarmac(-24mm) rear camber ({:.2}°) should be more negative than front ({:.2}°)",
            tarmac_camber[1],
            tarmac_camber[0]
        );

        let low_setup = CarSetup::stock(Tires::DryTarmac, -20, 15, 15, -1, true);
        assert_eq!(low_setup.ride_height_mm(), -44);
        axles.apply_suspension_setup(low_setup);
        let low_travel = axles.wheels.map(|wheel| wheel.static_travel);
        let mut low_rc = [0.0_f32; 2];
        for (axle, strut) in [(0, axles.wheels[0]), (1, axles.wheels[2])] {
            let rc_low_mm = axles.roll_center_height(axle, low_travel).unwrap() * 1000.0;
            let zero_spring = strut.suspension_force(Wheel::default(), 0.0).spring;
            low_rc[axle] = rc_low_mm;
            println!(
                "205 tarmac(-44mm) axle {axle}: static travel={:.1}mm, RC={rc_low_mm:.1}mm, spring@0mm={zero_spring:.0}N",
                strut.static_travel * 1000.0
            );
            assert!(
                rc_low_mm > 15.0,
                "axle {axle} tarmac(-44mm) RC should be > 15.0mm, got {rc_low_mm:.1}mm"
            );
            assert!(
                zero_spring > 100.0,
                "axle {axle} tarmac(-44mm) spring unseated at 0mm travel: {zero_spring:.1}N"
            );
        }
        assert!(
            low_rc[0] > low_rc[1],
            "205 tarmac(-44mm) RC front ({:.1}mm) should be > rear ({:.1}mm)",
            low_rc[0],
            low_rc[1]
        );
    }

    #[test]
    fn impreza_closes_both_trains_with_symmetry_and_ackermann() {
        let impreza: super::super::vehicle::Vehicle =
            serde_json::from_str(include_str!("../../cars/impreza/car.json")).unwrap();
        let profile = include_str!("../../cars/impreza/suspension.json");
        let centers = impreza.wheel_centers_m.unwrap().map(Vec3::from_array);
        let [front_radius, rear_radius] = impreza.chassis.wheel_radius_m;
        let mut axles = Axles::new(centers, [front_radius, front_radius, rear_radius, rear_radius])
            .with_vehicle_and_profile(impreza.chassis, impreza.tarmac_suspension, profile)
            .unwrap();
        axles.apply_suspension_setup(CarSetup::with_tires(impreza.tires));
        let [front, _, rear, _] = axles.wheels;
        for (axle, strut) in [(0, front), (1, rear)] {
            let other = axles.wheels[axle * 2 + 1];
            for step in -20..=20 {
                let fraction = step as f32 / 20.0;
                let travel = if fraction < 0.0 {
                    fraction * strut.setup.droop
                } else {
                    fraction * strut.setup.bump
                };
                let left = strut.alignment(Wheel { travel, ..Default::default() }, 0.0);
                let right = other.alignment(Wheel { travel, ..Default::default() }, 0.0);
                assert!(left.camber_deg.is_finite() && left.steer_deg.is_finite());
                assert!(
                    (left.camber_deg - right.camber_deg).abs() < 1e-3,
                    "axle {axle} step {step}: asymmetric camber"
                );
                assert!(
                    (left.steer_deg + right.steer_deg).abs() < 1e-3,
                    "axle {axle} step {step}: asymmetric toe"
                );
                let bar = axles.anti_roll([travel; 4])[axle].twist;
                assert!(bar.abs() < 1e-5, "axle {axle} step {step}: non-zero bar {bar}");
            }
        }
        let lock = [0, 1].map(|i| {
            axles.wheels[i]
                .alignment(Wheel::default(), STEERING_LOCK)
                .steer_deg
        });
        println!(
            "Impreza: full lock {lock:?} deg, Ackermann {:?}",
            axles.ackermann_percent(lock)
        );
        assert!(lock[0].abs().min(lock[1].abs()) > 20.0);
        assert!(lock[0] > lock[1]);
    }

    #[test]
    fn focus_closes_both_trains_with_symmetry_and_ackermann() {
        let focus: super::super::vehicle::Vehicle =
            serde_json::from_str(include_str!("../../cars/focus/car.json")).unwrap();
        let profile = include_str!("../../cars/focus/suspension.json");
        let centers = focus.wheel_centers_m.unwrap().map(Vec3::from_array);
        let [front_radius, rear_radius] = focus.chassis.wheel_radius_m;
        let mut axles = Axles::new(centers, [front_radius, front_radius, rear_radius, rear_radius])
            .with_vehicle_and_profile(focus.chassis, focus.tarmac_suspension, profile)
            .unwrap();
        axles.apply_suspension_setup(CarSetup::with_tires(focus.tires));
        let [front, _, rear, _] = axles.wheels;
        for (axle, strut) in [(0, front), (1, rear)] {
            let other = axles.wheels[axle * 2 + 1];
            let mut min_camber = f32::INFINITY;
            let mut max_camber = f32::NEG_INFINITY;
            let mut min_toe = f32::INFINITY;
            let mut max_toe = f32::NEG_INFINITY;
            for step in -20..=20 {
                let fraction = step as f32 / 20.0;
                let travel = if fraction < 0.0 {
                    fraction * strut.setup.droop
                } else {
                    fraction * strut.setup.bump
                };
                let left = strut.alignment(Wheel { travel, ..Default::default() }, 0.0);
                let right = other.alignment(Wheel { travel, ..Default::default() }, 0.0);
                assert!(left.camber_deg.is_finite() && left.steer_deg.is_finite());
                assert!(
                    (left.camber_deg - right.camber_deg).abs() < 1e-3,
                    "axle {axle} step {step}: asymmetric camber"
                );
                assert!(
                    (left.steer_deg + right.steer_deg).abs() < 1e-3,
                    "axle {axle} step {step}: asymmetric toe"
                );
                let bar = axles.anti_roll([travel; 4])[axle].twist;
                assert!(bar.abs() < 1e-5, "axle {axle} step {step}: non-zero bar {bar}");
                min_camber = min_camber.min(left.camber_deg);
                max_camber = max_camber.max(left.camber_deg);
                min_toe = min_toe.min(left.toe_in_deg);
                max_toe = max_toe.max(left.toe_in_deg);
            }
            let neutral = strut.alignment(Wheel::default(), 0.0);
            let bump = strut.alignment(
                Wheel {
                    travel: strut.setup.bump,
                    ..Default::default()
                },
                0.0,
            );
            let rc_gravel = axles.roll_center_height(axle, [0.0; 4]);
            let toe_span = max_toe - min_toe;
            println!(
                "Focus gravel axle {axle}: neutral camber={:.2}°, bump camber={:.2}°, range=[{min_camber:.2}, {max_camber:.2}]°, motion_ratio={:.3}, toe={:.2}° ([{min_toe:.2}, {max_toe:.2}]°, span={toe_span:.2}°), RC={:?}",
                neutral.camber_deg,
                bump.camber_deg,
                neutral.motion_ratio,
                neutral.toe_in_deg,
                rc_gravel.map(|v| v * 1000.0)
            );
            let rc_gravel_mm = rc_gravel.unwrap() * 1000.0;
            assert!(
                bump.camber_deg < neutral.camber_deg,
                "axle {axle} should gain negative camber in bump ({:.2}° -> {:.2}°)",
                neutral.camber_deg,
                bump.camber_deg
            );
            assert!(
                rc_gravel_mm > 75.0,
                "axle {axle} gravel RC should be > 75.0mm, got {rc_gravel_mm:.1}mm"
            );
            let toe_limit = if axle == 0 { 0.25 } else { 0.10 };
            assert!(
                toe_span < toe_limit,
                "axle {axle} gravel toe span too high: {toe_span:.2}° (limit {toe_limit:.2}°)"
            );
        }
        let lock = [0, 1].map(|i| {
            axles.wheels[i]
                .alignment(Wheel::default(), STEERING_LOCK)
                .steer_deg
        });
        let ackermann = axles.ackermann_percent(lock).unwrap();
        println!("Focus: full lock {lock:?} deg, Ackermann {ackermann:.1}%");
        assert!(lock[0].abs().min(lock[1].abs()) > 28.0);
        assert!(lock[0] > lock[1]);
        assert!(
            (15.0..=25.0).contains(&ackermann),
            "Focus Ackermann out of 15..=25%: {ackermann:.1}%"
        );

        let france_setup = super::super::Stage::FRANCE.default_car_setup(Some("focus"), focus.tires);
        assert!(france_setup.is_tarmac_suspension());
        assert_eq!(france_setup.ride_height_mm(), -24);
        axles.apply_suspension_setup(france_setup);
        let static_travel = axles.wheels.map(|wheel| wheel.static_travel);
        for (axle, strut) in [(0, axles.wheels[0]), (1, axles.wheels[2])] {
            let other = axles.wheels[axle * 2 + 1];
            let mut min_toe = f32::INFINITY;
            let mut max_toe = f32::NEG_INFINITY;
            for step in -20..=20 {
                let fraction = step as f32 / 20.0;
                let travel = if fraction < 0.0 {
                    fraction * strut.setup.droop
                } else {
                    fraction * strut.setup.bump
                };
                let left = strut.alignment(Wheel { travel, ..Default::default() }, 0.0);
                let right = other.alignment(Wheel { travel, ..Default::default() }, 0.0);
                assert!(left.camber_deg.is_finite() && left.steer_deg.is_finite());
                assert!((left.camber_deg - right.camber_deg).abs() < 1e-3);
                assert!((left.steer_deg + right.steer_deg).abs() < 1e-3);
                min_toe = min_toe.min(left.toe_in_deg);
                max_toe = max_toe.max(left.toe_in_deg);
            }
            let tarmac_static = strut.alignment(
                Wheel {
                    travel: strut.static_travel,
                    ..Default::default()
                },
                0.0,
            );
            let rc_tarmac = axles.roll_center_height(axle, static_travel);
            let droop_spring = strut
                .suspension_force(
                    Wheel {
                        travel: -0.020,
                        ..Default::default()
                    },
                    0.0,
                )
                .spring;
            println!(
                "Focus tarmac(-24mm) axle {axle}: static travel={:.1}mm, camber={:.2}°, toe={:.2}° ([{min_toe:.2}, {max_toe:.2}]°), motion_ratio={:.3}, RC={:?}, spring@-20mm={droop_spring:.0}N",
                strut.static_travel * 1000.0,
                tarmac_static.camber_deg,
                tarmac_static.toe_in_deg,
                tarmac_static.motion_ratio,
                rc_tarmac.map(|v| v * 1000.0)
            );
            let rc_tarmac_mm = rc_tarmac.unwrap() * 1000.0;
            assert!(
                rc_tarmac_mm > 45.0,
                "axle {axle} tarmac(-24mm) RC should be > 45.0mm, got {rc_tarmac_mm:.1}mm"
            );
            assert!(
                droop_spring > 100.0,
                "axle {axle} tarmac(-24mm) spring unseated at -20mm droop: {droop_spring:.1}N"
            );
        }

        let low_setup = CarSetup::stock(Tires::DryTarmac, -20, 15, 15, -1, true);
        assert_eq!(low_setup.ride_height_mm(), -44);
        axles.apply_suspension_setup(low_setup);
        let low_travel = axles.wheels.map(|wheel| wheel.static_travel);
        for (axle, strut) in [(0, axles.wheels[0]), (1, axles.wheels[2])] {
            let rc_low = axles.roll_center_height(axle, low_travel);
            let zero_spring = strut.suspension_force(Wheel::default(), 0.0).spring;
            println!(
                "Focus tarmac(-44mm) axle {axle}: static travel={:.1}mm, RC={:?}, spring@0mm={zero_spring:.0}N",
                strut.static_travel * 1000.0,
                rc_low.map(|v| v * 1000.0)
            );
            let rc_low_mm = rc_low.unwrap() * 1000.0;
            assert!(
                rc_low_mm > 15.0,
                "axle {axle} tarmac(-44mm) RC should be > 15.0mm, got {rc_low_mm:.1}mm"
            );
            assert!(
                zero_spring > 100.0,
                "axle {axle} tarmac(-44mm) spring unseated at 0mm travel: {zero_spring:.1}N"
            );
        }
    }

    #[test]
    fn focus99_closes_both_trains_with_symmetry_and_ackermann() {
        let focus99: super::super::vehicle::Vehicle =
            serde_json::from_str(include_str!("../../cars/focus99/car.json")).unwrap();
        let profile = include_str!("../../cars/focus99/suspension.json");
        let centers = focus99.wheel_centers_m.unwrap().map(Vec3::from_array);
        let [front_radius, rear_radius] = focus99.chassis.wheel_radius_m;
        let mut axles = Axles::new(centers, [front_radius, front_radius, rear_radius, rear_radius])
            .with_vehicle_and_profile(focus99.chassis, focus99.tarmac_suspension, profile)
            .unwrap();
        axles.apply_suspension_setup(CarSetup::with_tires(focus99.tires));
        let [front, _, rear, _] = axles.wheels;
        for (axle, strut) in [(0, front), (1, rear)] {
            let other = axles.wheels[axle * 2 + 1];
            let mut min_camber = f32::INFINITY;
            let mut max_camber = f32::NEG_INFINITY;
            let mut min_toe = f32::INFINITY;
            let mut max_toe = f32::NEG_INFINITY;
            for step in -20..=20 {
                let fraction = step as f32 / 20.0;
                let travel = if fraction < 0.0 {
                    fraction * strut.setup.droop
                } else {
                    fraction * strut.setup.bump
                };
                let left = strut.alignment(Wheel { travel, ..Default::default() }, 0.0);
                let right = other.alignment(Wheel { travel, ..Default::default() }, 0.0);
                assert!(left.camber_deg.is_finite() && left.steer_deg.is_finite());
                assert!(
                    (left.camber_deg - right.camber_deg).abs() < 1e-3,
                    "axle {axle} step {step}: asymmetric camber"
                );
                assert!(
                    (left.steer_deg + right.steer_deg).abs() < 1e-3,
                    "axle {axle} step {step}: asymmetric toe"
                );
                let bar = axles.anti_roll([travel; 4])[axle].twist;
                assert!(bar.abs() < 1e-5, "axle {axle} step {step}: non-zero bar {bar}");
                min_camber = min_camber.min(left.camber_deg);
                max_camber = max_camber.max(left.camber_deg);
                min_toe = min_toe.min(left.toe_in_deg);
                max_toe = max_toe.max(left.toe_in_deg);
            }
            let neutral = strut.alignment(Wheel::default(), 0.0);
            let bump = strut.alignment(
                Wheel {
                    travel: strut.setup.bump,
                    ..Default::default()
                },
                0.0,
            );
            let rc_gravel = axles.roll_center_height(axle, [0.0; 4]);
            let toe_span = max_toe - min_toe;
            println!(
                "Focus99 gravel axle {axle}: neutral camber={:.2}°, bump camber={:.2}°, range=[{min_camber:.2}, {max_camber:.2}]°, motion_ratio={:.3}, toe={:.2}° ([{min_toe:.2}, {max_toe:.2}]°, span={toe_span:.2}°), RC={:?}",
                neutral.camber_deg,
                bump.camber_deg,
                neutral.motion_ratio,
                neutral.toe_in_deg,
                rc_gravel.map(|v| v * 1000.0)
            );
            let rc_gravel_mm = rc_gravel.unwrap() * 1000.0;
            assert!(
                bump.camber_deg < neutral.camber_deg,
                "axle {axle} should gain negative camber in bump ({:.2}° -> {:.2}°)",
                neutral.camber_deg,
                bump.camber_deg
            );
            assert!(
                rc_gravel_mm > 75.0,
                "axle {axle} gravel RC should be > 75.0mm, got {rc_gravel_mm:.1}mm"
            );
            let toe_limit = if axle == 0 { 0.25 } else { 0.10 };
            assert!(
                toe_span < toe_limit,
                "axle {axle} gravel toe span too high: {toe_span:.2}° (limit {toe_limit:.2}°)"
            );
        }
        let lock = [0, 1].map(|i| {
            axles.wheels[i]
                .alignment(Wheel::default(), STEERING_LOCK)
                .steer_deg
        });
        let ackermann = axles.ackermann_percent(lock).unwrap();
        println!("Focus99: full lock {lock:?} deg, Ackermann {ackermann:.1}%");
        assert!(lock[0].abs().min(lock[1].abs()) > 28.0);
        assert!(lock[0] > lock[1]);
        assert!(
            (15.0..=25.0).contains(&ackermann),
            "Focus99 Ackermann out of 15..=25%: {ackermann:.1}%"
        );

        let france_setup =
            super::super::Stage::FRANCE.default_car_setup(Some("focus99"), focus99.tires);
        assert!(france_setup.is_tarmac_suspension());
        assert_eq!(france_setup.ride_height_mm(), -24);
        axles.apply_suspension_setup(france_setup);
        let static_travel = axles.wheels.map(|wheel| wheel.static_travel);
        for (axle, strut) in [(0, axles.wheels[0]), (1, axles.wheels[2])] {
            let other = axles.wheels[axle * 2 + 1];
            let mut min_toe = f32::INFINITY;
            let mut max_toe = f32::NEG_INFINITY;
            for step in -20..=20 {
                let fraction = step as f32 / 20.0;
                let travel = if fraction < 0.0 {
                    fraction * strut.setup.droop
                } else {
                    fraction * strut.setup.bump
                };
                let left = strut.alignment(Wheel { travel, ..Default::default() }, 0.0);
                let right = other.alignment(Wheel { travel, ..Default::default() }, 0.0);
                assert!(left.camber_deg.is_finite() && left.steer_deg.is_finite());
                assert!((left.camber_deg - right.camber_deg).abs() < 1e-3);
                assert!((left.steer_deg + right.steer_deg).abs() < 1e-3);
                min_toe = min_toe.min(left.toe_in_deg);
                max_toe = max_toe.max(left.toe_in_deg);
            }
            let tarmac_static = strut.alignment(
                Wheel {
                    travel: strut.static_travel,
                    ..Default::default()
                },
                0.0,
            );
            let rc_tarmac = axles.roll_center_height(axle, static_travel);
            let droop_spring = strut
                .suspension_force(
                    Wheel {
                        travel: -0.020,
                        ..Default::default()
                    },
                    0.0,
                )
                .spring;
            println!(
                "Focus99 tarmac(-24mm) axle {axle}: static travel={:.1}mm, camber={:.2}°, toe={:.2}° ([{min_toe:.2}, {max_toe:.2}]°), motion_ratio={:.3}, RC={:?}, spring@-20mm={droop_spring:.0}N",
                strut.static_travel * 1000.0,
                tarmac_static.camber_deg,
                tarmac_static.toe_in_deg,
                tarmac_static.motion_ratio,
                rc_tarmac.map(|v| v * 1000.0)
            );
            let rc_tarmac_mm = rc_tarmac.unwrap() * 1000.0;
            assert!(
                rc_tarmac_mm > 45.0,
                "axle {axle} tarmac(-24mm) RC should be > 45.0mm, got {rc_tarmac_mm:.1}mm"
            );
            assert!(
                droop_spring > 100.0,
                "axle {axle} tarmac(-24mm) spring unseated at -20mm droop: {droop_spring:.1}N"
            );
        }

        let low_setup = CarSetup::stock(Tires::DryTarmac, -20, 15, 15, -1, true);
        assert_eq!(low_setup.ride_height_mm(), -44);
        axles.apply_suspension_setup(low_setup);
        let low_travel = axles.wheels.map(|wheel| wheel.static_travel);
        for (axle, strut) in [(0, axles.wheels[0]), (1, axles.wheels[2])] {
            let rc_low = axles.roll_center_height(axle, low_travel);
            let zero_spring = strut.suspension_force(Wheel::default(), 0.0).spring;
            println!(
                "Focus99 tarmac(-44mm) axle {axle}: static travel={:.1}mm, RC={:?}, spring@0mm={zero_spring:.0}N",
                strut.static_travel * 1000.0,
                rc_low.map(|v| v * 1000.0)
            );
            let rc_low_mm = rc_low.unwrap() * 1000.0;
            assert!(
                rc_low_mm > 15.0,
                "axle {axle} tarmac(-44mm) RC should be > 15.0mm, got {rc_low_mm:.1}mm"
            );
            assert!(
                zero_spring > 100.0,
                "axle {axle} tarmac(-44mm) spring unseated at 0mm travel: {zero_spring:.1}N"
            );
        }
    }

    #[test]
    fn lancer_closes_both_trains_with_symmetry_and_ackermann() {
        let lancer: super::super::vehicle::Vehicle =
            serde_json::from_str(include_str!("../../cars/lancer/car.json")).unwrap();
        let profile = include_str!("../../cars/lancer/suspension.json");
        let centers = lancer.wheel_centers_m.unwrap().map(Vec3::from_array);
        let [front_radius, rear_radius] = lancer.chassis.wheel_radius_m;
        let mut axles = Axles::new(centers, [front_radius, front_radius, rear_radius, rear_radius])
            .with_vehicle_and_profile(lancer.chassis, lancer.tarmac_suspension, profile)
            .unwrap();
        axles.apply_suspension_setup(CarSetup::with_tires(lancer.tires));
        let [front, _, rear, _] = axles.wheels;
        for (axle, strut) in [(0, front), (1, rear)] {
            let other = axles.wheels[axle * 2 + 1];
            let mut min_camber = f32::INFINITY;
            let mut max_camber = f32::NEG_INFINITY;
            let mut min_toe = f32::INFINITY;
            let mut max_toe = f32::NEG_INFINITY;
            for step in -20..=20 {
                let fraction = step as f32 / 20.0;
                let travel = if fraction < 0.0 {
                    fraction * strut.setup.droop
                } else {
                    fraction * strut.setup.bump
                };
                let left = strut.alignment(Wheel { travel, ..Default::default() }, 0.0);
                let right = other.alignment(Wheel { travel, ..Default::default() }, 0.0);
                assert!(left.camber_deg.is_finite() && left.steer_deg.is_finite());
                assert!(
                    (left.camber_deg - right.camber_deg).abs() < 1e-3,
                    "axle {axle} step {step}: asymmetric camber"
                );
                assert!(
                    (left.steer_deg + right.steer_deg).abs() < 1e-3,
                    "axle {axle} step {step}: asymmetric toe"
                );
                let bar = axles.anti_roll([travel; 4])[axle].twist;
                assert!(bar.abs() < 1e-5, "axle {axle} step {step}: non-zero bar {bar}");
                min_camber = min_camber.min(left.camber_deg);
                max_camber = max_camber.max(left.camber_deg);
                min_toe = min_toe.min(left.toe_in_deg);
                max_toe = max_toe.max(left.toe_in_deg);
            }
            let neutral = strut.alignment(Wheel::default(), 0.0);
            let bump = strut.alignment(
                Wheel {
                    travel: strut.setup.bump,
                    ..Default::default()
                },
                0.0,
            );
            let rc_gravel_mm = axles.roll_center_height(axle, [0.0; 4]).unwrap() * 1000.0;
            let toe_span = max_toe - min_toe;
            println!(
                "Lancer gravel axle {axle}: neutral camber={:.2}°, bump camber={:.2}°, range=[{min_camber:.2}, {max_camber:.2}]°, motion_ratio={:.3}, toe={:.2}° ([{min_toe:.2}, {max_toe:.2}]°, span={toe_span:.2}°), RC={rc_gravel_mm:.1}mm",
                neutral.camber_deg, bump.camber_deg, neutral.motion_ratio, neutral.toe_in_deg
            );
            assert!(
                bump.camber_deg < neutral.camber_deg,
                "axle {axle} should gain negative camber in bump"
            );
            assert!(
                rc_gravel_mm > 75.0,
                "axle {axle} gravel RC should be > 75.0mm, got {rc_gravel_mm:.1}mm"
            );
            assert!(
                toe_span < 0.20,
                "axle {axle} gravel toe span too high: {toe_span:.2}°"
            );
        }
        let lock = [0, 1].map(|i| {
            axles.wheels[i]
                .alignment(Wheel::default(), STEERING_LOCK)
                .steer_deg
        });
        let ackermann = axles.ackermann_percent(lock).unwrap();
        println!("Lancer: full lock {lock:?} deg, Ackermann {ackermann:.1}%");
        assert!(lock[0].abs().min(lock[1].abs()) > 28.0);
        assert!(lock[0] > lock[1]);
        assert!(
            (15.0..=25.0).contains(&ackermann),
            "Lancer Ackermann out of 15..=25%: {ackermann:.1}%"
        );

        let france_setup = super::super::Stage::FRANCE.default_car_setup(Some("lancer"), lancer.tires);
        assert!(france_setup.is_tarmac_suspension());
        assert_eq!(france_setup.ride_height_mm(), -24);
        axles.apply_suspension_setup(france_setup);
        let static_travel = axles.wheels.map(|wheel| wheel.static_travel);
        let mut tarmac_camber = [0.0_f32; 2];
        for (axle, strut) in [(0, axles.wheels[0]), (1, axles.wheels[2])] {
            let other = axles.wheels[axle * 2 + 1];
            let mut min_toe = f32::INFINITY;
            let mut max_toe = f32::NEG_INFINITY;
            for step in -20..=20 {
                let fraction = step as f32 / 20.0;
                let travel = if fraction < 0.0 {
                    fraction * strut.setup.droop
                } else {
                    fraction * strut.setup.bump
                };
                let left = strut.alignment(Wheel { travel, ..Default::default() }, 0.0);
                let right = other.alignment(Wheel { travel, ..Default::default() }, 0.0);
                assert!(left.camber_deg.is_finite() && left.steer_deg.is_finite());
                assert!((left.camber_deg - right.camber_deg).abs() < 1e-3);
                assert!((left.steer_deg + right.steer_deg).abs() < 1e-3);
                min_toe = min_toe.min(left.toe_in_deg);
                max_toe = max_toe.max(left.toe_in_deg);
            }
            let tarmac_static = strut.alignment(
                Wheel {
                    travel: strut.static_travel,
                    ..Default::default()
                },
                0.0,
            );
            let rc_tarmac_mm = axles.roll_center_height(axle, static_travel).unwrap() * 1000.0;
            let droop_spring = strut
                .suspension_force(
                    Wheel {
                        travel: -0.020,
                        ..Default::default()
                    },
                    0.0,
                )
                .spring;
            tarmac_camber[axle] = tarmac_static.camber_deg;
            println!(
                "Lancer tarmac(-24mm) axle {axle}: static travel={:.1}mm, camber={:.2}°, toe={:.2}° ([{min_toe:.2}, {max_toe:.2}]°), motion_ratio={:.3}, RC={rc_tarmac_mm:.1}mm, spring@-20mm={droop_spring:.0}N",
                strut.static_travel * 1000.0,
                tarmac_static.camber_deg,
                tarmac_static.toe_in_deg,
                tarmac_static.motion_ratio
            );
            assert!(
                rc_tarmac_mm > 45.0,
                "axle {axle} tarmac(-24mm) RC should be > 45.0mm, got {rc_tarmac_mm:.1}mm"
            );
            assert!(
                droop_spring > 100.0,
                "axle {axle} tarmac(-24mm) spring unseated at -20mm droop: {droop_spring:.1}N"
            );
        }
        assert!(
            (-2.4..=-1.9).contains(&tarmac_camber[0]),
            "Lancer front tarmac static camber out of [-2.4, -1.9]: {:.2}°",
            tarmac_camber[0]
        );
        assert!(
            (-2.7..=-2.2).contains(&tarmac_camber[1]),
            "Lancer rear tarmac static camber out of [-2.7, -2.2]: {:.2}°",
            tarmac_camber[1]
        );
        assert!(
            tarmac_camber[1] < tarmac_camber[0],
            "Lancer rear tarmac camber ({:.2}°) should be more negative than front ({:.2}°)",
            tarmac_camber[1],
            tarmac_camber[0]
        );

        let low_setup = CarSetup::stock(Tires::DryTarmac, -20, 15, 15, -1, true);
        assert_eq!(low_setup.ride_height_mm(), -44);
        axles.apply_suspension_setup(low_setup);
        let low_travel = axles.wheels.map(|wheel| wheel.static_travel);
        for (axle, strut) in [(0, axles.wheels[0]), (1, axles.wheels[2])] {
            let rc_low_mm = axles.roll_center_height(axle, low_travel).unwrap() * 1000.0;
            let zero_spring = strut.suspension_force(Wheel::default(), 0.0).spring;
            println!(
                "Lancer tarmac(-44mm) axle {axle}: static travel={:.1}mm, RC={rc_low_mm:.1}mm, spring@0mm={zero_spring:.0}N",
                strut.static_travel * 1000.0
            );
            assert!(
                rc_low_mm > 15.0,
                "axle {axle} tarmac(-44mm) RC should be > 15.0mm, got {rc_low_mm:.1}mm"
            );
            assert!(
                zero_spring > 100.0,
                "axle {axle} tarmac(-44mm) spring unseated at 0mm travel: {zero_spring:.1}N"
            );
        }
    }

    #[test]
    fn sierra_closes_both_trains_with_symmetry_and_ackermann() {
        let sierra: super::super::vehicle::Vehicle =
            serde_json::from_str(include_str!("../../cars/sierra/car.json")).unwrap();
        let profile = include_str!("../../cars/sierra/suspension.json");
        let centers = sierra.wheel_centers_m.unwrap().map(Vec3::from_array);
        let [front_radius, rear_radius] = sierra.chassis.wheel_radius_m;
        let mut axles = Axles::new(centers, [front_radius, front_radius, rear_radius, rear_radius])
            .with_vehicle_and_profile(sierra.chassis, sierra.tarmac_suspension, profile)
            .unwrap();
        axles.apply_suspension_setup(CarSetup::with_tires(sierra.tires));
        let [front, _, rear, _] = axles.wheels;
        assert!(!front.linkage(0.0, 0.0).trailing_arm);
        assert!(rear.linkage(0.0, 0.0).trailing_arm);
        for (axle, strut) in [(0, front), (1, rear)] {
            let other = axles.wheels[axle * 2 + 1];
            let mut min_camber = f32::INFINITY;
            let mut max_camber = f32::NEG_INFINITY;
            let mut min_toe = f32::INFINITY;
            let mut max_toe = f32::NEG_INFINITY;
            for step in -20..=20 {
                let fraction = step as f32 / 20.0;
                let travel = if fraction < 0.0 {
                    fraction * strut.setup.droop
                } else {
                    fraction * strut.setup.bump
                };
                let left = strut.alignment(Wheel { travel, ..Default::default() }, 0.0);
                let right = other.alignment(Wheel { travel, ..Default::default() }, 0.0);
                assert!(left.camber_deg.is_finite() && left.steer_deg.is_finite());
                assert!(
                    (left.camber_deg - right.camber_deg).abs() < 1e-3,
                    "axle {axle} step {step}: asymmetric camber"
                );
                assert!(
                    (left.steer_deg + right.steer_deg).abs() < 1e-3,
                    "axle {axle} step {step}: asymmetric toe"
                );
                let bar = axles.anti_roll([travel; 4])[axle].twist;
                assert!(bar.abs() < 1e-5, "axle {axle} step {step}: non-zero bar {bar}");
                min_camber = min_camber.min(left.camber_deg);
                max_camber = max_camber.max(left.camber_deg);
                min_toe = min_toe.min(left.toe_in_deg);
                max_toe = max_toe.max(left.toe_in_deg);
            }
            let neutral = strut.alignment(Wheel::default(), 0.0);
            let bump = strut.alignment(
                Wheel {
                    travel: strut.setup.bump,
                    ..Default::default()
                },
                0.0,
            );
            let rc_gravel_mm = axles.roll_center_height(axle, [0.0; 4]).unwrap() * 1000.0;
            let toe_span = max_toe - min_toe;
            println!(
                "Sierra gravel axle {axle}: neutral camber={:.2}°, bump camber={:.2}°, range=[{min_camber:.2}, {max_camber:.2}]°, motion_ratio={:.3}, toe={:.2}° ([{min_toe:.2}, {max_toe:.2}]°, span={toe_span:.2}°), RC={rc_gravel_mm:.1}mm",
                neutral.camber_deg, bump.camber_deg, neutral.motion_ratio, neutral.toe_in_deg
            );
            assert!(
                bump.camber_deg < neutral.camber_deg,
                "axle {axle} should gain negative camber in bump ({:.2}° -> {:.2}°)",
                neutral.camber_deg,
                bump.camber_deg
            );
            assert!(
                rc_gravel_mm > 75.0,
                "axle {axle} gravel RC should be > 75.0mm, got {rc_gravel_mm:.1}mm"
            );
            if axle == 0 {
                assert!(
                    toe_span < 0.20,
                    "axle {axle} gravel toe span too high: {toe_span:.2}°"
                );
            }
        }
        let lock = [0, 1].map(|i| {
            axles.wheels[i]
                .alignment(Wheel::default(), STEERING_LOCK)
                .steer_deg
        });
        let ackermann = axles.ackermann_percent(lock).unwrap();
        println!("Sierra: full lock {lock:?} deg, Ackermann {ackermann:.1}%");
        assert!(lock[0].abs().min(lock[1].abs()) > 28.0);
        assert!(lock[0] > lock[1]);
        assert!(
            (15.0..=25.0).contains(&ackermann),
            "Sierra Ackermann out of 15..=25%: {ackermann:.1}%"
        );

        let france_setup = super::super::Stage::FRANCE.default_car_setup(Some("sierra"), sierra.tires);
        assert!(france_setup.is_tarmac_suspension());
        assert_eq!(france_setup.ride_height_mm(), -24);
        axles.apply_suspension_setup(france_setup);
        let static_travel = axles.wheels.map(|wheel| wheel.static_travel);
        let mut tarmac_camber = [0.0_f32; 2];
        for (axle, strut) in [(0, axles.wheels[0]), (1, axles.wheels[2])] {
            let other = axles.wheels[axle * 2 + 1];
            let mut min_toe = f32::INFINITY;
            let mut max_toe = f32::NEG_INFINITY;
            for step in -20..=20 {
                let fraction = step as f32 / 20.0;
                let travel = if fraction < 0.0 {
                    fraction * strut.setup.droop
                } else {
                    fraction * strut.setup.bump
                };
                let left = strut.alignment(Wheel { travel, ..Default::default() }, 0.0);
                let right = other.alignment(Wheel { travel, ..Default::default() }, 0.0);
                assert!(left.camber_deg.is_finite() && left.steer_deg.is_finite());
                assert!((left.camber_deg - right.camber_deg).abs() < 1e-3);
                assert!((left.steer_deg + right.steer_deg).abs() < 1e-3);
                min_toe = min_toe.min(left.toe_in_deg);
                max_toe = max_toe.max(left.toe_in_deg);
            }
            let tarmac_static = strut.alignment(
                Wheel {
                    travel: strut.static_travel,
                    ..Default::default()
                },
                0.0,
            );
            let rc_tarmac_mm = axles.roll_center_height(axle, static_travel).unwrap() * 1000.0;
            let droop_spring = strut
                .suspension_force(
                    Wheel {
                        travel: -0.020,
                        ..Default::default()
                    },
                    0.0,
                )
                .spring;
            tarmac_camber[axle] = tarmac_static.camber_deg;
            println!(
                "Sierra tarmac(-24mm) axle {axle}: static travel={:.1}mm, camber={:.2}°, toe={:.2}° ([{min_toe:.2}, {max_toe:.2}]°), motion_ratio={:.3}, RC={rc_tarmac_mm:.1}mm, spring@-20mm={droop_spring:.0}N",
                strut.static_travel * 1000.0,
                tarmac_static.camber_deg,
                tarmac_static.toe_in_deg,
                tarmac_static.motion_ratio
            );
            assert!(
                rc_tarmac_mm > 45.0,
                "axle {axle} tarmac(-24mm) RC should be > 45.0mm, got {rc_tarmac_mm:.1}mm"
            );
            assert!(
                droop_spring > 100.0,
                "axle {axle} tarmac(-24mm) spring unseated at -20mm droop: {droop_spring:.1}N"
            );
        }
        assert!(
            (-2.3..=-1.7).contains(&tarmac_camber[0]),
            "Sierra front tarmac static camber out of [-2.3, -1.7]: {:.2}°",
            tarmac_camber[0]
        );
        assert!(
            (-2.6..=-1.9).contains(&tarmac_camber[1]),
            "Sierra rear tarmac static camber out of [-2.6, -1.9]: {:.2}°",
            tarmac_camber[1]
        );
        assert!(
            tarmac_camber[1] <= tarmac_camber[0],
            "Sierra rear tarmac camber ({:.2}°) should be <= front ({:.2}°)",
            tarmac_camber[1],
            tarmac_camber[0]
        );

        let low_setup = CarSetup::stock(Tires::DryTarmac, -20, 15, 15, -1, true);
        assert_eq!(low_setup.ride_height_mm(), -44);
        axles.apply_suspension_setup(low_setup);
        let low_travel = axles.wheels.map(|wheel| wheel.static_travel);
        for (axle, strut) in [(0, axles.wheels[0]), (1, axles.wheels[2])] {
            let rc_low_mm = axles.roll_center_height(axle, low_travel).unwrap() * 1000.0;
            let zero_spring = strut.suspension_force(Wheel::default(), 0.0).spring;
            println!(
                "Sierra tarmac(-44mm) axle {axle}: static travel={:.1}mm, RC={rc_low_mm:.1}mm, spring@0mm={zero_spring:.0}N",
                strut.static_travel * 1000.0
            );
            assert!(
                rc_low_mm > 15.0,
                "axle {axle} tarmac(-44mm) RC should be > 15.0mm, got {rc_low_mm:.1}mm"
            );
            assert!(
                zero_spring > 100.0,
                "axle {axle} tarmac(-44mm) spring unseated at 0mm travel: {zero_spring:.1}N"
            );
        }
    }

    #[test]
    fn escort_closes_both_trains_with_symmetry_and_ackermann() {
        let escort: super::super::vehicle::Vehicle =
            serde_json::from_str(include_str!("../../cars/escort/car.json")).unwrap();
        let profile = include_str!("../../cars/escort/suspension.json");
        let centers = escort.wheel_centers_m.unwrap().map(Vec3::from_array);
        let [front_radius, rear_radius] = escort.chassis.wheel_radius_m;
        let mut axles = Axles::new(centers, [front_radius, front_radius, rear_radius, rear_radius])
            .with_vehicle_and_profile(escort.chassis, escort.tarmac_suspension, profile)
            .unwrap();
        axles.apply_suspension_setup(CarSetup::with_tires(escort.tires));
        let [front, _, rear, _] = axles.wheels;
        assert!(!front.linkage(0.0, 0.0).trailing_arm);
        assert!(rear.linkage(0.0, 0.0).trailing_arm);
        for (axle, strut) in [(0, front), (1, rear)] {
            let other = axles.wheels[axle * 2 + 1];
            let mut min_camber = f32::INFINITY;
            let mut max_camber = f32::NEG_INFINITY;
            let mut min_toe = f32::INFINITY;
            let mut max_toe = f32::NEG_INFINITY;
            for step in -20..=20 {
                let fraction = step as f32 / 20.0;
                let travel = if fraction < 0.0 {
                    fraction * strut.setup.droop
                } else {
                    fraction * strut.setup.bump
                };
                let left = strut.alignment(Wheel { travel, ..Default::default() }, 0.0);
                let right = other.alignment(Wheel { travel, ..Default::default() }, 0.0);
                assert!(left.camber_deg.is_finite() && left.steer_deg.is_finite());
                assert!(
                    (left.camber_deg - right.camber_deg).abs() < 1e-3,
                    "axle {axle} step {step}: asymmetric camber"
                );
                assert!(
                    (left.steer_deg + right.steer_deg).abs() < 1e-3,
                    "axle {axle} step {step}: asymmetric toe"
                );
                let bar = axles.anti_roll([travel; 4])[axle].twist;
                assert!(bar.abs() < 1e-5, "axle {axle} step {step}: non-zero bar {bar}");
                min_camber = min_camber.min(left.camber_deg);
                max_camber = max_camber.max(left.camber_deg);
                min_toe = min_toe.min(left.toe_in_deg);
                max_toe = max_toe.max(left.toe_in_deg);
            }
            let neutral = strut.alignment(Wheel::default(), 0.0);
            let bump = strut.alignment(
                Wheel {
                    travel: strut.setup.bump,
                    ..Default::default()
                },
                0.0,
            );
            let rc_gravel = axles.roll_center_height(axle, [0.0; 4]);
            let camber_span = max_camber - min_camber;
            let toe_span = max_toe - min_toe;
            println!(
                "Escort gravel axle {axle}: neutral camber={:.2}°, bump camber={:.2}°, range=[{min_camber:.2}, {max_camber:.2}]° (span={camber_span:.2}°), motion_ratio={:.3}, toe={:.2}° ([{min_toe:.2}, {max_toe:.2}]°, span={toe_span:.2}°), RC={:?}",
                neutral.camber_deg,
                bump.camber_deg,
                neutral.motion_ratio,
                neutral.toe_in_deg,
                rc_gravel.map(|v| v * 1000.0)
            );
            if axle == 0 {
                let rc_gravel_mm = rc_gravel.unwrap() * 1000.0;
                assert!(
                    bump.camber_deg < neutral.camber_deg,
                    "front axle should gain negative camber in bump ({:.2}° -> {:.2}°)",
                    neutral.camber_deg,
                    bump.camber_deg
                );
                assert!(
                    rc_gravel_mm > 75.0,
                    "front gravel RC should be > 75.0mm, got {rc_gravel_mm:.1}mm"
                );
                assert!(
                    toe_span < 0.20,
                    "front gravel toe span too high: {toe_span:.2}°"
                );
            } else {
                assert!(
                    (130.0..=210.0).contains(&(rc_gravel.unwrap() * 1000.0)),
                    "rear live axle Watt RC gravel out of 130..=210mm, got {:?}",
                    rc_gravel.map(|v| v * 1000.0)
                );
                assert!(
                    camber_span < 0.12,
                    "rear live axle camber span too high: {camber_span:.3}°"
                );
                assert!(
                    toe_span < 0.05,
                    "rear live axle toe span too high: {toe_span:.3}°"
                );
                assert!(
                    neutral.motion_ratio > 0.85,
                    "rear damper motion ratio too low: {:.3}",
                    neutral.motion_ratio
                );
                assert!(
                    (-0.5..=0.1).contains(&neutral.camber_deg),
                    "rear live axle static camber out of [-0.5, 0.1]: {:.2}°",
                    neutral.camber_deg
                );
            }
        }
        let lock = [0, 1].map(|i| {
            axles.wheels[i]
                .alignment(Wheel::default(), STEERING_LOCK)
                .steer_deg
        });
        let ackermann = axles.ackermann_percent(lock).unwrap();
        println!("Escort: full lock {lock:?} deg, Ackermann {ackermann:.1}%");
        assert!(lock[0].abs().min(lock[1].abs()) > 28.0);
        assert!(lock[0] > lock[1]);
        assert!(
            (15.0..=25.0).contains(&ackermann),
            "Escort Ackermann out of 15..=25%: {ackermann:.1}%"
        );

        let france_setup = super::super::Stage::FRANCE.default_car_setup(Some("escort"), escort.tires);
        assert!(france_setup.is_tarmac_suspension());
        assert_eq!(france_setup.ride_height_mm(), -24);
        axles.apply_suspension_setup(france_setup);
        let static_travel = axles.wheels.map(|wheel| wheel.static_travel);
        let mut tarmac_camber = [0.0_f32; 2];
        for (axle, strut) in [(0, axles.wheels[0]), (1, axles.wheels[2])] {
            let other = axles.wheels[axle * 2 + 1];
            let mut min_toe = f32::INFINITY;
            let mut max_toe = f32::NEG_INFINITY;
            for step in -20..=20 {
                let fraction = step as f32 / 20.0;
                let travel = if fraction < 0.0 {
                    fraction * strut.setup.droop
                } else {
                    fraction * strut.setup.bump
                };
                let left = strut.alignment(Wheel { travel, ..Default::default() }, 0.0);
                let right = other.alignment(Wheel { travel, ..Default::default() }, 0.0);
                assert!(left.camber_deg.is_finite() && left.steer_deg.is_finite());
                assert!((left.camber_deg - right.camber_deg).abs() < 1e-3);
                assert!((left.steer_deg + right.steer_deg).abs() < 1e-3);
                min_toe = min_toe.min(left.toe_in_deg);
                max_toe = max_toe.max(left.toe_in_deg);
            }
            let tarmac_static = strut.alignment(
                Wheel {
                    travel: strut.static_travel,
                    ..Default::default()
                },
                0.0,
            );
            let rc_tarmac = axles.roll_center_height(axle, static_travel);
            let droop_spring = strut
                .suspension_force(
                    Wheel {
                        travel: -0.020,
                        ..Default::default()
                    },
                    0.0,
                )
                .spring;
            tarmac_camber[axle] = tarmac_static.camber_deg;
            println!(
                "Escort tarmac(-24mm) axle {axle}: static travel={:.1}mm, camber={:.2}°, toe={:.2}° ([{min_toe:.2}, {max_toe:.2}]°), motion_ratio={:.3}, RC={:?}, spring@-20mm={droop_spring:.0}N",
                strut.static_travel * 1000.0,
                tarmac_static.camber_deg,
                tarmac_static.toe_in_deg,
                tarmac_static.motion_ratio,
                rc_tarmac.map(|v| v * 1000.0)
            );
            if axle == 0 {
                let rc_tarmac_mm = rc_tarmac.unwrap() * 1000.0;
                assert!(
                    rc_tarmac_mm > 45.0,
                    "front tarmac(-24mm) RC should be > 45.0mm, got {rc_tarmac_mm:.1}mm"
                );
            } else {
                let rc_tarmac_mm = rc_tarmac.unwrap() * 1000.0;
                assert!(
                    (110.0..=180.0).contains(&rc_tarmac_mm),
                    "rear live axle tarmac(-24mm) RC out of 110..=180mm: {rc_tarmac_mm:.1}mm"
                );
            }
            assert!(
                droop_spring > 100.0,
                "axle {axle} tarmac(-24mm) spring unseated at -20mm droop: {droop_spring:.1}N"
            );
        }
        assert!(
            (-2.3..=-1.7).contains(&tarmac_camber[0]),
            "Escort front tarmac static camber out of [-2.3, -1.7]: {:.2}°",
            tarmac_camber[0]
        );
        assert!(
            (-0.5..=0.0).contains(&tarmac_camber[1]),
            "Escort rear tarmac static camber out of [-0.5, 0.0]: {:.2}°",
            tarmac_camber[1]
        );

        let low_setup = CarSetup::stock(Tires::DryTarmac, -20, 15, 15, -1, true);
        assert_eq!(low_setup.ride_height_mm(), -44);
        axles.apply_suspension_setup(low_setup);
        let low_travel = axles.wheels.map(|wheel| wheel.static_travel);
        for (axle, strut) in [(0, axles.wheels[0]), (1, axles.wheels[2])] {
            let rc_low = axles.roll_center_height(axle, low_travel);
            let zero_spring = strut.suspension_force(Wheel::default(), 0.0).spring;
            println!(
                "Escort tarmac(-44mm) axle {axle}: static travel={:.1}mm, RC={:?}, spring@0mm={zero_spring:.0}N",
                strut.static_travel * 1000.0,
                rc_low.map(|v| v * 1000.0)
            );
            if axle == 0 {
                let rc_low_mm = rc_low.unwrap() * 1000.0;
                assert!(
                    rc_low_mm > 15.0,
                    "front tarmac(-44mm) RC should be > 15.0mm, got {rc_low_mm:.1}mm"
                );
            } else {
                let rc_low_mm = rc_low.unwrap() * 1000.0;
                assert!(
                    (90.0..=160.0).contains(&rc_low_mm),
                    "rear live axle tarmac(-44mm) RC out of 90..=160mm: {rc_low_mm:.1}mm"
                );
            }
            assert!(
                zero_spring > 100.0,
                "axle {axle} tarmac(-44mm) spring unseated at 0mm travel: {zero_spring:.1}N"
            );
        }

        // Verify live-axle roll coupling keeps both rear wheels tilted with the solid beam.
        let roll_travel = [0.0, 0.0, 0.04, -0.04];
        let expected_phi_deg = (0.08_f32).atan2(1.430).to_degrees();
        for idx in [2, 3] {
            let uncoupled = axles.wheels[idx].pose(roll_travel[idx], 0.0).rotation;
            let coupled = axles.wheel_pose(idx, roll_travel, 0.0).rotation;
            let (_, _, delta_roll) = (coupled * uncoupled.conjugate()).to_euler(EulerRot::YXZ);
            assert!(
                (delta_roll.to_degrees() - expected_phi_deg).abs() < 0.15,
                "rear wheel {idx} live-axle roll angle {:.2}° != expected {expected_phi_deg:.2}°",
                delta_roll.to_degrees()
            );
        }
    }

    #[test]
    fn puma_closes_both_trains_with_symmetry_and_ackermann() {
        let puma: super::super::vehicle::Vehicle =
            serde_json::from_str(include_str!("../../cars/puma/car.json")).unwrap();
        let profile = include_str!("../../cars/puma/suspension.json");
        let centers = puma.wheel_centers_m.unwrap().map(Vec3::from_array);
        let [front_radius, rear_radius] = puma.chassis.wheel_radius_m;
        let mut axles = Axles::new(centers, [front_radius, front_radius, rear_radius, rear_radius])
            .with_vehicle_and_profile(puma.chassis, puma.tarmac_suspension, profile)
            .unwrap();
        axles.apply_suspension_setup(CarSetup::with_tires(puma.tires));
        let [front, _, rear, _] = axles.wheels;
        assert!(!front.linkage(0.0, 0.0).trailing_arm);
        assert!(rear.linkage(0.0, 0.0).trailing_arm);
        for (axle, strut) in [(0, front), (1, rear)] {
            let other = axles.wheels[axle * 2 + 1];
            let mut min_camber = f32::INFINITY;
            let mut max_camber = f32::NEG_INFINITY;
            let mut min_toe = f32::INFINITY;
            let mut max_toe = f32::NEG_INFINITY;
            for step in -20..=20 {
                let fraction = step as f32 / 20.0;
                let travel = if fraction < 0.0 {
                    fraction * strut.setup.droop
                } else {
                    fraction * strut.setup.bump
                };
                let left = strut.alignment(Wheel { travel, ..Default::default() }, 0.0);
                let right = other.alignment(Wheel { travel, ..Default::default() }, 0.0);
                assert!(left.camber_deg.is_finite() && left.steer_deg.is_finite());
                assert!(
                    (left.camber_deg - right.camber_deg).abs() < 1e-3,
                    "axle {axle} step {step}: asymmetric camber"
                );
                assert!(
                    (left.steer_deg + right.steer_deg).abs() < 1e-3,
                    "axle {axle} step {step}: asymmetric toe"
                );
                let bar = axles.anti_roll([travel; 4])[axle].twist;
                assert!(bar.abs() < 1e-5, "axle {axle} step {step}: non-zero bar {bar}");
                min_camber = min_camber.min(left.camber_deg);
                max_camber = max_camber.max(left.camber_deg);
                min_toe = min_toe.min(left.toe_in_deg);
                max_toe = max_toe.max(left.toe_in_deg);
            }
            let neutral = strut.alignment(Wheel::default(), 0.0);
            let bump = strut.alignment(
                Wheel {
                    travel: strut.setup.bump,
                    ..Default::default()
                },
                0.0,
            );
            let rc_gravel = axles.roll_center_height(axle, [0.0; 4]);
            let camber_span = max_camber - min_camber;
            let toe_span = max_toe - min_toe;
            println!(
                "Puma gravel axle {axle}: neutral camber={:.2}°, bump camber={:.2}°, range=[{min_camber:.2}, {max_camber:.2}]° (span={camber_span:.2}°), motion_ratio={:.3}, toe={:.2}° ([{min_toe:.2}, {max_toe:.2}]°, span={toe_span:.2}°), RC={:?}",
                neutral.camber_deg,
                bump.camber_deg,
                neutral.motion_ratio,
                neutral.toe_in_deg,
                rc_gravel.map(|v| v * 1000.0)
            );
            if axle == 0 {
                let rc_gravel_mm = rc_gravel.unwrap() * 1000.0;
                assert!(
                    bump.camber_deg < neutral.camber_deg,
                    "front axle should gain negative camber in bump ({:.2}° -> {:.2}°)",
                    neutral.camber_deg,
                    bump.camber_deg
                );
                assert!(
                    rc_gravel_mm > 75.0,
                    "front gravel RC should be > 75.0mm, got {rc_gravel_mm:.1}mm"
                );
                assert!(
                    toe_span < 0.25,
                    "front gravel toe span too high: {toe_span:.2}°"
                );
            } else {
                assert!(
                    (130.0..=210.0).contains(&(rc_gravel.unwrap() * 1000.0)),
                    "rear twist-beam RC gravel out of 130..=210mm, got {:?}",
                    rc_gravel.map(|v| v * 1000.0)
                );
                assert!(
                    camber_span < 0.25,
                    "rear twist-beam camber span too high: {camber_span:.3}°"
                );
                assert!(
                    toe_span < 0.05,
                    "rear twist-beam toe span too high: {toe_span:.3}°"
                );
                assert!(
                    neutral.motion_ratio > 0.85,
                    "rear damper motion ratio too low: {:.3}",
                    neutral.motion_ratio
                );
            }
        }
        let lock = [0, 1].map(|i| {
            axles.wheels[i]
                .alignment(Wheel::default(), STEERING_LOCK)
                .steer_deg
        });
        let ackermann = axles.ackermann_percent(lock).unwrap();
        println!("Puma: full lock {lock:?} deg, Ackermann {ackermann:.1}%");
        assert!(lock[0].abs().min(lock[1].abs()) > 28.0);
        assert!(lock[0] > lock[1]);
        assert!(
            (15.0..=25.0).contains(&ackermann),
            "Puma Ackermann out of 15..=25%: {ackermann:.1}%"
        );

        let france_setup = super::super::Stage::FRANCE.default_car_setup(Some("puma"), puma.tires);
        assert!(france_setup.is_tarmac_suspension());
        assert_eq!(france_setup.ride_height_mm(), -24);
        axles.apply_suspension_setup(france_setup);
        let static_travel = axles.wheels.map(|wheel| wheel.static_travel);
        for (axle, strut) in [(0, axles.wheels[0]), (1, axles.wheels[2])] {
            let other = axles.wheels[axle * 2 + 1];
            let mut min_toe = f32::INFINITY;
            let mut max_toe = f32::NEG_INFINITY;
            for step in -20..=20 {
                let fraction = step as f32 / 20.0;
                let travel = if fraction < 0.0 {
                    fraction * strut.setup.droop
                } else {
                    fraction * strut.setup.bump
                };
                let left = strut.alignment(Wheel { travel, ..Default::default() }, 0.0);
                let right = other.alignment(Wheel { travel, ..Default::default() }, 0.0);
                assert!(left.camber_deg.is_finite() && left.steer_deg.is_finite());
                assert!((left.camber_deg - right.camber_deg).abs() < 1e-3);
                assert!((left.steer_deg + right.steer_deg).abs() < 1e-3);
                min_toe = min_toe.min(left.toe_in_deg);
                max_toe = max_toe.max(left.toe_in_deg);
            }
            let tarmac_static = strut.alignment(
                Wheel {
                    travel: strut.static_travel,
                    ..Default::default()
                },
                0.0,
            );
            let rc_tarmac = axles.roll_center_height(axle, static_travel);
            let droop_spring = strut
                .suspension_force(
                    Wheel {
                        travel: -0.020,
                        ..Default::default()
                    },
                    0.0,
                )
                .spring;
            println!(
                "Puma tarmac(-24mm) axle {axle}: static travel={:.1}mm, camber={:.2}°, toe={:.2}° ([{min_toe:.2}, {max_toe:.2}]°), motion_ratio={:.3}, RC={:?}, spring@-20mm={droop_spring:.0}N",
                strut.static_travel * 1000.0,
                tarmac_static.camber_deg,
                tarmac_static.toe_in_deg,
                tarmac_static.motion_ratio,
                rc_tarmac.map(|v| v * 1000.0)
            );
            if axle == 0 {
                let rc_tarmac_mm = rc_tarmac.unwrap() * 1000.0;
                assert!(
                    rc_tarmac_mm > 45.0,
                    "front tarmac(-24mm) RC should be > 45.0mm, got {rc_tarmac_mm:.1}mm"
                );
            } else {
                let rc_tarmac_mm = rc_tarmac.unwrap() * 1000.0;
                assert!(
                    (110.0..=180.0).contains(&rc_tarmac_mm),
                    "rear twist-beam tarmac(-24mm) RC out of 110..=180mm: {rc_tarmac_mm:.1}mm"
                );
            }
            assert!(
                droop_spring > 100.0,
                "axle {axle} tarmac(-24mm) spring unseated at -20mm droop: {droop_spring:.1}N"
            );
        }

        let low_setup = CarSetup::stock(Tires::DryTarmac, -20, 15, 15, -1, true);
        assert_eq!(low_setup.ride_height_mm(), -44);
        axles.apply_suspension_setup(low_setup);
        let low_travel = axles.wheels.map(|wheel| wheel.static_travel);
        for (axle, strut) in [(0, axles.wheels[0]), (1, axles.wheels[2])] {
            let rc_low = axles.roll_center_height(axle, low_travel);
            let zero_spring = strut.suspension_force(Wheel::default(), 0.0).spring;
            println!(
                "Puma tarmac(-44mm) axle {axle}: static travel={:.1}mm, RC={:?}, spring@0mm={zero_spring:.0}N",
                strut.static_travel * 1000.0,
                rc_low.map(|v| v * 1000.0)
            );
            if axle == 0 {
                let rc_low_mm = rc_low.unwrap() * 1000.0;
                assert!(
                    rc_low_mm > 15.0,
                    "front tarmac(-44mm) RC should be > 15.0mm, got {rc_low_mm:.1}mm"
                );
            } else {
                let rc_low_mm = rc_low.unwrap() * 1000.0;
                assert!(
                    (90.0..=160.0).contains(&rc_low_mm),
                    "rear twist-beam tarmac(-44mm) RC out of 90..=160mm: {rc_low_mm:.1}mm"
                );
            }
            assert!(
                zero_spring > 100.0,
                "axle {axle} tarmac(-44mm) spring unseated at 0mm travel: {zero_spring:.1}N"
            );
        }

        // Verify twist-beam roll coupling keeps both rear wheels tilted with the beam.
        let roll_travel = [0.0, 0.0, 0.04, -0.04];
        let expected_phi_deg = (0.08_f32).atan2(1.436).to_degrees();
        for idx in [2, 3] {
            let uncoupled = axles.wheels[idx].pose(roll_travel[idx], 0.0).rotation;
            let coupled = axles.wheel_pose(idx, roll_travel, 0.0).rotation;
            let (_, _, delta_roll) = (coupled * uncoupled.conjugate()).to_euler(EulerRot::YXZ);
            assert!(
                (delta_roll.to_degrees() - expected_phi_deg).abs() < 0.15,
                "rear wheel {idx} twist-beam roll angle {:.2}° != expected {expected_phi_deg:.2}°",
                delta_roll.to_degrees()
            );
        }
    }

    #[test]
    fn metro_closes_both_trains_with_symmetry_and_ackermann() {
        let metro: super::super::vehicle::Vehicle =
            serde_json::from_str(include_str!("../../cars/metro/car.json")).unwrap();
        let profile = include_str!("../../cars/metro/suspension.json");
        let centers = metro.wheel_centers_m.unwrap().map(Vec3::from_array);
        let [front_radius, rear_radius] = metro.chassis.wheel_radius_m;
        let mut axles = Axles::new(centers, [front_radius, front_radius, rear_radius, rear_radius])
            .with_vehicle_and_profile(metro.chassis, metro.tarmac_suspension, profile)
            .unwrap();
        axles.apply_suspension_setup(CarSetup::with_tires(metro.tires));
        let [front, _, rear, _] = axles.wheels;
        assert!(!front.linkage(0.0, 0.0).trailing_arm);
        assert!(!rear.linkage(0.0, 0.0).trailing_arm);
        assert!(front.linkage(0.0, 0.0).upper_pivots.is_none());
        assert!(rear.linkage(0.0, 0.0).upper_pivots.is_none());
        for (axle, strut) in [(0, front), (1, rear)] {
            let other = axles.wheels[axle * 2 + 1];
            let mut min_camber = f32::INFINITY;
            let mut max_camber = f32::NEG_INFINITY;
            let mut min_toe = f32::INFINITY;
            let mut max_toe = f32::NEG_INFINITY;
            for step in -20..=20 {
                let fraction = step as f32 / 20.0;
                let travel = if fraction < 0.0 {
                    fraction * strut.setup.droop
                } else {
                    fraction * strut.setup.bump
                };
                let left = strut.alignment(Wheel { travel, ..Default::default() }, 0.0);
                let right = other.alignment(Wheel { travel, ..Default::default() }, 0.0);
                assert!(left.camber_deg.is_finite() && left.steer_deg.is_finite());
                assert!(
                    (left.camber_deg - right.camber_deg).abs() < 1e-3,
                    "axle {axle} step {step}: asymmetric camber"
                );
                assert!(
                    (left.steer_deg + right.steer_deg).abs() < 1e-3,
                    "axle {axle} step {step}: asymmetric toe"
                );
                let bar = axles.anti_roll([travel; 4])[axle].twist;
                assert!(bar.abs() < 1e-5, "axle {axle} step {step}: non-zero bar {bar}");
                min_camber = min_camber.min(left.camber_deg);
                max_camber = max_camber.max(left.camber_deg);
                min_toe = min_toe.min(left.toe_in_deg);
                max_toe = max_toe.max(left.toe_in_deg);
            }
            let neutral = strut.alignment(Wheel::default(), 0.0);
            let bump = strut.alignment(
                Wheel {
                    travel: strut.setup.bump,
                    ..Default::default()
                },
                0.0,
            );
            let rc_gravel = axles.roll_center_height(axle, [0.0; 4]);
            let camber_span = max_camber - min_camber;
            let toe_span = max_toe - min_toe;
            println!(
                "Metro gravel axle {axle}: neutral camber={:.2}°, bump camber={:.2}°, range=[{min_camber:.2}, {max_camber:.2}]° (span={camber_span:.2}°), motion_ratio={:.3}, toe={:.2}° ([{min_toe:.2}, {max_toe:.2}]°, span={toe_span:.2}°), RC={:?}",
                neutral.camber_deg,
                bump.camber_deg,
                neutral.motion_ratio,
                neutral.toe_in_deg,
                rc_gravel.map(|v| v * 1000.0)
            );
            let rc_gravel_mm = rc_gravel.unwrap() * 1000.0;
            assert!(
                bump.camber_deg < neutral.camber_deg,
                "axle {axle} should gain negative camber in bump ({:.2}° -> {:.2}°)",
                neutral.camber_deg,
                bump.camber_deg
            );
            assert!(
                rc_gravel_mm > 65.0,
                "axle {axle} gravel RC should be > 65.0mm, got {rc_gravel_mm:.1}mm"
            );
            assert!(
                toe_span < 0.25,
                "axle {axle} gravel toe span too high: {toe_span:.2}°"
            );
        }
        let lock = [0, 1].map(|i| {
            axles.wheels[i]
                .alignment(Wheel::default(), STEERING_LOCK)
                .steer_deg
        });
        let ackermann = axles.ackermann_percent(lock).unwrap();
        println!("Metro: full lock {lock:?} deg, Ackermann {ackermann:.1}%");
        assert!(lock[0].abs().min(lock[1].abs()) > 28.0);
        assert!(lock[0] > lock[1]);
        assert!(
            (15.0..=30.0).contains(&ackermann),
            "Metro Ackermann out of 15..=30%: {ackermann:.1}%"
        );

        let france_setup = super::super::Stage::FRANCE.default_car_setup(Some("metro"), metro.tires);
        assert!(france_setup.is_tarmac_suspension());
        assert_eq!(france_setup.ride_height_mm(), -24);
        axles.apply_suspension_setup(france_setup);
        let static_travel = axles.wheels.map(|wheel| wheel.static_travel);
        for (axle, strut) in [(0, axles.wheels[0]), (1, axles.wheels[2])] {
            let other = axles.wheels[axle * 2 + 1];
            let mut min_toe = f32::INFINITY;
            let mut max_toe = f32::NEG_INFINITY;
            for step in -20..=20 {
                let fraction = step as f32 / 20.0;
                let travel = if fraction < 0.0 {
                    fraction * strut.setup.droop
                } else {
                    fraction * strut.setup.bump
                };
                let left = strut.alignment(Wheel { travel, ..Default::default() }, 0.0);
                let right = other.alignment(Wheel { travel, ..Default::default() }, 0.0);
                assert!(left.camber_deg.is_finite() && left.steer_deg.is_finite());
                assert!((left.camber_deg - right.camber_deg).abs() < 1e-3);
                assert!((left.steer_deg + right.steer_deg).abs() < 1e-3);
                min_toe = min_toe.min(left.toe_in_deg);
                max_toe = max_toe.max(left.toe_in_deg);
            }
            let tarmac_static = strut.alignment(
                Wheel {
                    travel: strut.static_travel,
                    ..Default::default()
                },
                0.0,
            );
            let rc_tarmac = axles.roll_center_height(axle, static_travel);
            let droop_spring = strut
                .suspension_force(
                    Wheel {
                        travel: -0.020,
                        ..Default::default()
                    },
                    0.0,
                )
                .spring;
            println!(
                "Metro tarmac(-24mm) axle {axle}: static travel={:.1}mm, camber={:.2}°, toe={:.2}° ([{min_toe:.2}, {max_toe:.2}]°), motion_ratio={:.3}, RC={:?}, spring@-20mm={droop_spring:.0}N",
                strut.static_travel * 1000.0,
                tarmac_static.camber_deg,
                tarmac_static.toe_in_deg,
                tarmac_static.motion_ratio,
                rc_tarmac.map(|v| v * 1000.0)
            );
            let rc_tarmac_mm = rc_tarmac.unwrap() * 1000.0;
            assert!(
                rc_tarmac_mm > 35.0,
                "axle {axle} tarmac(-24mm) RC should be > 35.0mm, got {rc_tarmac_mm:.1}mm"
            );
            assert!(
                droop_spring > 100.0,
                "axle {axle} tarmac(-24mm) spring unseated at -20mm droop: {droop_spring:.1}N"
            );
        }

        let low_setup = CarSetup::stock(Tires::DryTarmac, -20, 15, 15, -1, true);
        assert_eq!(low_setup.ride_height_mm(), -44);
        axles.apply_suspension_setup(low_setup);
        let low_travel = axles.wheels.map(|wheel| wheel.static_travel);
        for (axle, strut) in [(0, axles.wheels[0]), (1, axles.wheels[2])] {
            let rc_low = axles.roll_center_height(axle, low_travel);
            let zero_spring = strut.suspension_force(Wheel::default(), 0.0).spring;
            println!(
                "Metro tarmac(-44mm) axle {axle}: static travel={:.1}mm, RC={:?}, spring@0mm={zero_spring:.0}N",
                strut.static_travel * 1000.0,
                rc_low.map(|v| v * 1000.0)
            );
            let rc_low_mm = rc_low.unwrap() * 1000.0;
            assert!(
                rc_low_mm > 10.0,
                "axle {axle} tarmac(-44mm) RC should be > 10.0mm, got {rc_low_mm:.1}mm"
            );
            assert!(
                zero_spring > 100.0,
                "axle {axle} tarmac(-44mm) spring unseated at 0mm travel: {zero_spring:.1}N"
            );
        }
    }

    #[test]
    fn tarmac_setup_preserves_bar_inner_diameter_and_shear_modulus() {
        let centers = [
            vec3(0.76, -0.32, 1.16),
            vec3(-0.76, -0.32, 1.16),
            vec3(0.76, -0.32, -1.28),
            vec3(-0.76, -0.32, -1.28),
        ];
        let radii = [0.32; 4];
        let solid = Axles::new(centers, radii);

        // Hollow front bar with custom shear modulus (e.g. titanium ~44 GPa).
        let hollow_json = DEFAULT_PROFILE
            .replacen("\"inner_diameter_mm\": 0", "\"inner_diameter_mm\": 10.0", 1)
            .replacen("\"shear_modulus_gpa\": 79", "\"shear_modulus_gpa\": 44.0", 1);
        let mut hollow = solid.with_profile(&hollow_json).unwrap();
        hollow.tarmac = solid.tarmac;

        let mut solid_tarmac = solid;
        solid_tarmac.apply_suspension_setup(CarSetup::france());
        hollow.apply_suspension_setup(CarSetup::france());

        assert!(hollow.bar_stiffness[0] > 0.0);
        assert!(hollow.bar_stiffness[0] < solid_tarmac.bar_stiffness[0]);
        // Expected ratio: (44 / 79) * (15.2^4 - 10^4) / 15.2^4
        let expected_ratio =
            (44.0 / 79.0) * (15.2_f32.powi(4) - 10.0_f32.powi(4)) / 15.2_f32.powi(4);
        let actual_ratio = hollow.bar_stiffness[0] / solid_tarmac.bar_stiffness[0];
        assert!((actual_ratio - expected_ratio).abs() < 1e-4);

        // Fallback when inner_diameter_mm >= tarmac bar_diameter_mm: stays finite and positive.
        let mut oversized = solid;
        oversized.bar_material[0] = (20.0, 79.0);
        oversized.apply_suspension_setup(CarSetup::france());
        assert!(oversized.bar_stiffness[0].is_finite() && oversized.bar_stiffness[0] > 0.0);
        assert!((oversized.bar_stiffness[0] - solid_tarmac.bar_stiffness[0]).abs() < 1e-4);
    }

    #[test]
    fn with_vehicle_and_profile_updates_chassis_mass_and_tarmac() {
        let centers = [
            vec3(0.76, -0.32, 1.16),
            vec3(-0.76, -0.32, 1.16),
            vec3(0.76, -0.32, -1.28),
            vec3(-0.76, -0.32, -1.28),
        ];
        let base = Axles::new(centers, [0.32; 4]);
        let mut heavier = base.chassis;
        heavier.mass_kg = 1350.0;
        heavier.front_weight_share = 0.60;
        let reloaded = base
            .with_vehicle_and_profile(heavier, None, DEFAULT_PROFILE)
            .unwrap();
        assert_eq!(reloaded.chassis.mass_kg, 1350.0);
        assert!(reloaded.tarmac.is_none());
        assert!(reloaded.center_of_mass.z > base.center_of_mass.z);
    }

    #[test]
    fn apply_suspension_setup_is_idempotent() {
        let centers = [
            vec3(0.76, -0.32, 1.16),
            vec3(-0.76, -0.32, 1.16),
            vec3(0.76, -0.32, -1.28),
            vec3(-0.76, -0.32, -1.28),
        ];
        let assert_same_axles = |a: &Axles, b: &Axles| {
            assert_eq!(a.bar_stiffness, b.bar_stiffness);
            assert_eq!(a.ride_height_offset, b.ride_height_offset);
            for (wa, wb) in a.wheels.iter().zip(&b.wheels) {
                assert_eq!(wa.setup.bump, wb.setup.bump);
                assert_eq!(wa.setup.droop, wb.setup.droop);
                assert_eq!(wa.setup.spring, wb.setup.spring);
                assert_eq!(wa.setup.bump_damping, wb.setup.bump_damping);
                assert_eq!(wa.setup.rebound_damping, wb.setup.rebound_damping);
                assert_eq!(wa.setup.camber, wb.setup.camber);
                assert_eq!(wa.setup.damper.top_out_window, wb.setup.damper.top_out_window);
                assert_eq!(wa.setup.damper.hydraulic_window, wb.setup.damper.hydraulic_window);
                assert_eq!(wa.setup.damper.hydraulic_rate, wb.setup.damper.hydraulic_rate);
                assert_eq!(wa.toe_in, wb.toe_in);
                assert_eq!(wa.static_travel, wb.static_travel);
            }
        };

        let mut gravel = CarSetup::default();
        gravel.set_position(crate::drive::Adjustment::Suspension, 3);
        let mut once_gravel = Axles::new(centers, [0.32; 4]);
        once_gravel.apply_suspension_setup(gravel);
        let mut twice_gravel = once_gravel;
        twice_gravel.apply_suspension_setup(gravel);
        assert_same_axles(&once_gravel, &twice_gravel);

        let tarmac = CarSetup::france();
        let mut once_tarmac = Axles::new(centers, [0.32; 4]);
        once_tarmac.bar_stiffness_scale = [1.25, 0.8];
        once_tarmac.apply_suspension_setup(tarmac);
        let mut twice_tarmac = once_tarmac;
        twice_tarmac.apply_suspension_setup(tarmac);
        assert_same_axles(&once_tarmac, &twice_tarmac);

        // Switching tarmac -> gravel -> tarmac restores the exact same state.
        let mut round_trip = once_tarmac;
        round_trip.apply_suspension_setup(gravel);
        round_trip.apply_suspension_setup(tarmac);
        assert_same_axles(&once_tarmac, &round_trip);
    }
}
