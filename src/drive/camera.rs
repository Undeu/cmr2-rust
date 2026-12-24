use glam::*;

use super::obstacles::CarPose;

pub(super) const DRIVING_FOVY: f32 = 57.0_f32.to_radians();
pub(super) const CHASE_FOVY: f32 = 70.0_f32.to_radians();
pub(super) const COCKPIT_FOVY: f32 = 64.0_f32.to_radians();
pub(super) const CAMERA_COUNT: usize = 5;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(super) enum CameraMode {
    ChaseFar,
    ChaseNear,
    Cockpit,
    Hood,
    Bumper,
}

impl CameraMode {
    pub(super) fn from_index(index: usize) -> Self {
        match index % CAMERA_COUNT {
            0 => Self::ChaseFar,
            1 => Self::ChaseNear,
            2 => Self::Cockpit,
            3 => Self::Hood,
            _ => Self::Bumper,
        }
    }

    pub(super) fn is_chase(self) -> bool {
        matches!(self, Self::ChaseFar | Self::ChaseNear)
    }
}

pub(super) fn closer_chase_eye(eye: Vec3, target: Vec3, car_center: Vec3) -> Vec3 {
    let axis = (target - eye).normalize_or_zero();
    // Preserve the projection on the plane through the car center by trading
    // depth along the optical axis for a wider vertical field of view.
    let depth_scale = (DRIVING_FOVY * 0.5).tan() / (CHASE_FOVY * 0.5).tan();
    let depth = (car_center - eye).dot(axis);
    eye + axis * depth * (1.0 - depth_scale)
}

pub(super) fn far_chase_eye(eye: Vec3, target: Vec3, car_center: Vec3) -> Vec3 {
    let far_eye = closer_chase_eye(eye, target, car_center);
    let axis = (target - far_eye).normalize_or_zero();
    let depth = (car_center - far_eye).dot(axis);
    far_eye + axis * (depth * 0.11)
}

pub(super) fn near_chase_eye(eye: Vec3, target: Vec3, car_center: Vec3) -> Vec3 {
    let far_eye = closer_chase_eye(eye, target, car_center);
    let axis = (target - far_eye).normalize_or_zero();
    let depth = (car_center - far_eye).dot(axis);
    far_eye + axis * (depth * 0.28)
}

#[derive(Default)]
pub(super) struct Orbit {
    yaw: f32,
    pitch: f32,
    rolling_idle: f32,
}

impl Orbit {
    pub(super) fn update(&mut self, look: Vec2, auto_center: bool, dt: f32) {
        if look != Vec2::ZERO {
            self.rolling_idle = 0.0;
            self.yaw = (self.yaw - look.x * 2.6 * dt + std::f32::consts::PI)
                .rem_euclid(std::f32::consts::TAU)
                - std::f32::consts::PI;
            self.pitch = (self.pitch - look.y * 1.4 * dt).clamp(-0.45, 0.65);
        } else if auto_center {
            self.rolling_idle += dt;
            if self.rolling_idle >= 2.0 {
                let decay = (-5.0 * dt).exp();
                self.yaw *= decay;
                self.pitch *= decay;
                if self.yaw.abs() + self.pitch.abs() < 0.001 {
                    self.yaw = 0.0;
                    self.pitch = 0.0;
                }
            }
        } else {
            self.rolling_idle = 0.0;
        }
    }

    pub(super) fn apply(
        &self,
        pivot: Vec3,
        eye: &mut Vec3,
        target: &mut Vec3,
        ground_at: impl Fn(Vec2) -> Option<f32>,
    ) -> bool {
        if self.yaw == 0.0 && self.pitch == 0.0 {
            return false;
        }
        let offset = *eye - pivot;
        let horizontal = offset.with_y(0.0);
        let elevation = (offset.y.atan2(horizontal.length()) + self.pitch).clamp(0.05, 1.35);
        let direction = Quat::from_rotation_y(self.yaw) * horizontal.normalize_or_zero();
        *eye = pivot + offset.length() * (direction * elevation.cos() + Vec3::Y * elevation.sin());
        if let Some(ground_h) = ground_at(eye.xz()) {
            eye.y = eye.y.max(ground_h + 0.75);
        }
        let blend = ((self.yaw.abs() + self.pitch.abs()) * 2.5).min(1.0);
        *target = target.lerp(pivot, blend);
        true
    }
}

#[derive(Clone, Copy, Debug)]
struct Spring1D {
    pos: f32,
    vel: f32,
    omega: f32,
    zeta: f32,
    min: f32,
    max: f32,
}

impl Spring1D {
    fn new(freq_hz: f32, zeta: f32, min: f32, max: f32) -> Self {
        Self {
            pos: 0.0,
            vel: 0.0,
            omega: std::f32::consts::TAU * freq_hz,
            zeta,
            min,
            max,
        }
    }

    fn reset(&mut self) {
        self.pos = 0.0;
        self.vel = 0.0;
    }

    fn impulse(&mut self, dv: f32) {
        self.vel += dv;
    }

    fn step(&mut self, dt: f32, target: f32) {
        let target = target.clamp(self.min, self.max);
        let substeps = 2;
        let h = dt / substeps as f32;
        let k = self.omega * self.omega;
        let c = 2.0 * self.zeta * self.omega;
        for _ in 0..substeps {
            let a = k * (target - self.pos) - c * self.vel;
            self.vel += a * h;
            self.pos += self.vel * h;
            if self.pos < self.min {
                self.pos = self.min;
                if self.vel < 0.0 {
                    self.vel *= -0.15;
                }
            } else if self.pos > self.max {
                self.pos = self.max;
                if self.vel > 0.0 {
                    self.vel *= -0.15;
                }
            }
        }
    }
}

/// Damped 6-DOF cockpit head/helmet physics driven by 3D chassis G-forces, bumps, and shocks:
/// - 3D head translation (lateral lean, longitudinal braking/accel shift, vertical compression)
/// - Subtle downward helmet nod on vertical bumps, landings, shocks, and hard braking
/// - Subtle damped left-right yaw and micro-roll on lateral G
pub(super) struct CockpitHeadMotion {
    last_velocity: Option<Vec3>,
    filtered_accel: Vec3,
    tx: Spring1D,
    ty: Spring1D,
    tz: Spring1D,
    pitch: Spring1D,
    yaw: Spring1D,
    roll: Spring1D,
}

impl Default for CockpitHeadMotion {
    fn default() -> Self {
        Self {
            last_velocity: None,
            filtered_accel: Vec3::ZERO,
            // 3D translation in car-local meters (subtle, never clips into roof or pillars)
            tx: Spring1D::new(2.8, 0.82, -0.030, 0.030),
            ty: Spring1D::new(3.8, 0.78, -0.030, 0.020),
            tz: Spring1D::new(3.0, 0.80, -0.034, 0.038),
            // Pitch (+ = helmet nods down on bumps/shocks/braking)
            pitch: Spring1D::new(3.4, 0.76, -2.0_f32.to_radians(), 3.8_f32.to_radians()),
            // Subtle lateral-G yaw (+ = turns gently left into a left turn)
            yaw: Spring1D::new(2.2, 0.88, -3.2_f32.to_radians(), 3.2_f32.to_radians()),
            // Very subtle outward head roll under lateral load
            roll: Spring1D::new(2.5, 0.85, -1.5_f32.to_radians(), 1.5_f32.to_radians()),
        }
    }
}

impl CockpitHeadMotion {
    pub(super) fn reset(&mut self) {
        self.last_velocity = None;
        self.filtered_accel = Vec3::ZERO;
        self.tx.reset();
        self.ty.reset();
        self.tz.reset();
        self.pitch.reset();
        self.yaw.reset();
        self.roll.reset();
    }

    pub(super) fn step(
        &mut self,
        dt: f32,
        pose: CarPose,
        world_velocity: Vec3,
        impact_energy_j: f32,
    ) {
        let dt = dt.clamp(1e-4, 0.04);
        let raw_local = if let Some(prev) = self.last_velocity {
            let world_accel = (world_velocity - prev) / dt;
            (pose.rotation.inverse() * world_accel).clamp(Vec3::splat(-35.0), Vec3::splat(35.0))
        } else {
            Vec3::ZERO
        };
        self.last_velocity = Some(world_velocity);

        // First-order low-pass (~35 ms) removes raw 1-frame numerical spikes before the neck springs.
        let alpha = 1.0 - (-dt / 0.035).exp();
        self.filtered_accel = self.filtered_accel.lerp(raw_local, alpha);
        let a = self.filtered_accel;

        // Vertical shock / bump helmet nod impulse (heavy helmet mass ahead of neck pivot).
        let bump_jerk = (raw_local.y - a.y).max(0.0);
        if bump_jerk > 4.0 {
            let bump_kick = ((bump_jerk - 4.0) * 0.012).min(0.42);
            self.pitch.impulse(bump_kick);
            self.ty.impulse(-bump_kick * 0.22);
        }
        let shock = (impact_energy_j / 14_000.0).clamp(0.0, 1.0);
        if shock > 0.01 {
            self.pitch.impulse(shock * 0.72);
            self.ty.impulse(-shock * 0.18);
            self.tz.impulse(shock * 0.16);
        }

        // Inertial 3D head translation (opposite to chassis acceleration).
        self.tx.step(dt, -a.x * 0.0020);
        self.ty.step(dt, -a.y * 0.0014);
        self.tz.step(dt, -a.z * 0.0022);

        // Helmet pitch nod: vertical compression G (+a.y) and braking (-a.z) gently bow the head.
        let vertical_nod = (a.y.max(0.0) * 0.0024) + (a.y.min(0.0) * 0.0010);
        let brake_nod = (-a.z * 0.0016).clamp(-0.020, 0.032);
        self.pitch.step(dt, vertical_nod + brake_nod);

        // Subtle damped lateral-G horizontal rotation and micro-roll.
        self.yaw.step(dt, a.x * 0.0032);
        self.roll.step(dt, a.x * 0.0015);
    }

    pub(super) fn apply_to_camera(
        &self,
        pose: CarPose,
        base_eye_local: Vec3,
        intensity: f32,
    ) -> (Vec3, Vec3, Vec3) {
        let scale = intensity.clamp(0.0, 1.0);
        let local_offset = vec3(self.tx.pos, self.ty.pos, self.tz.pos) * scale;
        let eye_world = pose.position + pose.rotation * (base_eye_local + local_offset);
        let head_rot = Quat::from_rotation_y(self.yaw.pos * scale)
            * Quat::from_rotation_x(self.pitch.pos * scale)
            * Quat::from_rotation_z(self.roll.pos * scale);
        let base_forward = (Vec3::Z * 10.0 - Vec3::Y * 0.45).normalize();
        let look_dir = pose.rotation * (head_rot * base_forward);
        let up_world = (pose.rotation * (head_rot * Vec3::Y)).normalize();
        (eye_world, eye_world + look_dir * 10.0, up_world)
    }
}

/// Free-flying photo-mode camera (6-DOF position, yaw/pitch/roll, adjustable FOV).
#[derive(Clone, Debug)]
pub(super) struct FreeCamera {
    active: bool,
    pub position: Vec3,
    pub yaw: f32,
    pub pitch: f32,
    pub fovy_deg: f32,
    pub roll_deg: f32,
}

impl Default for FreeCamera {
    fn default() -> Self {
        Self {
            active: false,
            position: Vec3::ZERO,
            yaw: 0.0,
            pitch: 0.0,
            fovy_deg: 55.0,
            roll_deg: 0.0,
        }
    }
}

impl FreeCamera {
    pub(super) fn is_active(&self) -> bool {
        self.active
    }

    pub(super) fn enter(&mut self, eye: Vec3, target: Vec3, fovy_rad: f32) {
        let dir = (target - eye).normalize_or_zero();
        self.active = true;
        self.position = eye;
        self.yaw = dir.x.atan2(dir.z);
        self.pitch = dir.y.clamp(-0.99, 0.99).asin();
        self.fovy_deg = fovy_rad.to_degrees().clamp(20.0, 95.0);
        self.roll_deg = 0.0;
    }

    pub(super) fn exit(&mut self) {
        self.active = false;
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn update(
        &mut self,
        dt: f32,
        move_local: Vec3,
        look_delta: Vec2,
        zoom_delta: f32,
        roll_delta: f32,
        speed_mult: f32,
        ground_at: impl Fn(Vec2) -> Option<f32>,
    ) {
        if !self.active {
            return;
        }
        let dt = dt.clamp(0.0, 0.1);
        self.yaw = (self.yaw - look_delta.x * 2.2 * dt + std::f32::consts::PI)
            .rem_euclid(std::f32::consts::TAU)
            - std::f32::consts::PI;
        self.pitch = (self.pitch - look_delta.y * 1.8 * dt).clamp(-1.45, 1.45);
        self.fovy_deg = (self.fovy_deg - zoom_delta * 4.0).clamp(20.0, 95.0);
        self.roll_deg = (self.roll_deg + roll_delta * 45.0 * dt).clamp(-35.0, 35.0);

        let forward = vec3(
            self.yaw.sin() * self.pitch.cos(),
            self.pitch.sin(),
            self.yaw.cos() * self.pitch.cos(),
        )
        .normalize_or_zero();
        let right = vec3(self.yaw.cos(), 0.0, -self.yaw.sin()).normalize_or_zero();
        let speed = 12.0 * speed_mult.clamp(0.1, 6.0);
        self.position +=
            (forward * move_local.z + right * move_local.x + Vec3::Y * move_local.y) * speed * dt;
        if let Some(ground_h) = ground_at(self.position.xz()) {
            self.position.y = self.position.y.max(ground_h + 0.35);
        }
    }

    pub(super) fn camera(&self) -> (Vec3, Vec3, Vec3, f32) {
        let forward = vec3(
            self.yaw.sin() * self.pitch.cos(),
            self.pitch.sin(),
            self.yaw.cos() * self.pitch.cos(),
        )
        .normalize_or_zero();
        let roll_rot = Quat::from_axis_angle(forward, self.roll_deg.to_radians());
        let up = (roll_rot * Vec3::Y).normalize_or_zero();
        (
            self.position,
            self.position + forward * 10.0,
            up,
            self.fovy_deg.to_radians(),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn closer_chase_camera_preserves_the_projection_at_car_depth() {
        let eye = vec3(0.0, 2.85, -6.9);
        let target = vec3(0.0, 0.95, 4.1);
        let center = Vec3::Y * 0.3;
        let axis = (target - eye).normalize();
        let closer = closer_chase_eye(eye, target, center);
        assert!(closer.distance(center) < eye.distance(center));

        let projection = |eye, fovy| {
            Mat4::perspective_rh_gl(fovy, 16.0 / 9.0, 0.12, 300.0)
                * Mat4::look_at_rh(eye, target, Vec3::Y)
        };
        let previous = projection(eye, DRIVING_FOVY);
        let current = projection(closer, CHASE_FOVY);
        let right = axis.cross(Vec3::Y).normalize();
        let up = right.cross(axis);
        for point in [center, center + right, center + up] {
            let before = previous.project_point3(point).xy();
            let after = current.project_point3(point).xy();
            assert!(before.abs_diff_eq(after, 1e-5), "{before:?} → {after:?}");
        }
    }

    #[test]
    fn holds_the_angle_at_rest_then_recenters_while_rolling() {
        let mut orbit = Orbit::default();
        orbit.update(vec2(0.8, -0.6), false, 0.1);
        let initial = (orbit.yaw, orbit.pitch);
        for _ in 0..50 {
            orbit.update(Vec2::ZERO, false, 0.1);
        }
        for _ in 0..19 {
            orbit.update(Vec2::ZERO, true, 0.1);
        }
        assert_eq!((orbit.yaw, orbit.pitch), initial);
        for _ in 0..30 {
            orbit.update(Vec2::ZERO, true, 0.1);
        }
        assert_eq!((orbit.yaw, orbit.pitch), (0.0, 0.0));
    }

    #[test]
    fn camera_modes_cycle_through_all_five_views() {
        assert_eq!(CameraMode::from_index(0), CameraMode::ChaseFar);
        assert_eq!(CameraMode::from_index(1), CameraMode::ChaseNear);
        assert_eq!(CameraMode::from_index(2), CameraMode::Cockpit);
        assert_eq!(CameraMode::from_index(3), CameraMode::Hood);
        assert_eq!(CameraMode::from_index(4), CameraMode::Bumper);
        assert_eq!(CameraMode::from_index(5), CameraMode::ChaseFar);
        assert!(CameraMode::ChaseFar.is_chase());
        assert!(CameraMode::ChaseNear.is_chase());
        assert!(!CameraMode::Cockpit.is_chase());
        assert!(!CameraMode::Hood.is_chase());
        assert!(!CameraMode::Bumper.is_chase());
    }

    #[test]
    fn near_chase_camera_is_strictly_closer_than_far_chase() {
        let eye = vec3(0.0, 2.85, -6.9);
        let target = vec3(0.0, 0.95, 4.1);
        let center = Vec3::Y * 0.3;
        let base_far = closer_chase_eye(eye, target, center);
        let far = far_chase_eye(eye, target, center);
        let near = near_chase_eye(eye, target, center);
        assert!(far.distance(center) < base_far.distance(center));
        assert!(near.distance(center) < far.distance(center));
        assert!(near.distance(center) > 2.0);
    }

    #[test]
    fn cockpit_head_motion_reacts_to_3d_g_forces_bumps_and_damps_cleanly() {
        let pose = CarPose {
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
            wheels: [super::super::suspension::WheelPose {
                offset: Vec3::ZERO,
                rotation: Quat::IDENTITY,
            }; 4],
        };
        let mut head = CockpitHeadMotion::default();
        let dt = 1.0 / 120.0;

        // 1. Hard braking (-Z accel): head should shift forward (+Z) and nod gently down (+pitch).
        let mut vel = vec3(0.0, 0.0, 30.0);
        head.step(dt, pose, vel, 0.0);
        for _ in 0..45 {
            vel.z -= 12.0 * dt;
            head.step(dt, pose, vel, 0.0);
        }
        assert!(head.tz.pos > 0.010, "braking should shift head forward: {}", head.tz.pos);
        assert!(head.pitch.pos > 0.005, "braking should nod helmet down: {}", head.pitch.pos);

        // 2. Vertical bump + shock: head should compress down (-Y) and nod down (+pitch).
        head.reset();
        head.step(dt, pose, Vec3::ZERO, 0.0);
        let mut peak_pitch = 0.0_f32;
        let mut min_y = 0.0_f32;
        for step in 0..50 {
            let vy = if step < 8 { (step + 1) as f32 * 0.16 } else { 1.28 };
            let shock = if step == 0 { 8_000.0 } else { 0.0 };
            head.step(dt, pose, vec3(0.0, vy, 0.0), shock);
            peak_pitch = peak_pitch.max(head.pitch.pos);
            min_y = min_y.min(head.ty.pos);
        }
        assert!(peak_pitch > 0.015, "bump/shock should cause helmet nod: {peak_pitch}");
        assert!(min_y < -0.005, "vertical bump should compress head downward: {min_y}");

        // 3. Sustained lateral G (left turn = +X accel): subtle outward X shift & damped left yaw.
        head.reset();
        let mut vx = 0.0_f32;
        head.step(dt, pose, Vec3::ZERO, 0.0);
        for _ in 0..80 {
            vx += 10.0 * dt;
            head.step(dt, pose, vec3(vx, 0.0, 20.0), 0.0);
        }
        assert!(head.tx.pos < -0.008, "left turn should lean head right (-X): {}", head.tx.pos);
        assert!(head.yaw.pos > 0.010 && head.yaw.pos <= 3.3_f32.to_radians(), "lateral G yaw should be subtle and left: {}", head.yaw.pos);

        // 4. Damps cleanly back to rest once velocity is constant.
        let steady = vec3(vx, 0.0, 20.0);
        for _ in 0..240 {
            head.step(dt, pose, steady, 0.0);
        }
        assert!(head.tx.pos.abs() < 0.001 && head.ty.pos.abs() < 0.001 && head.tz.pos.abs() < 0.001);
        assert!(head.pitch.pos.abs() < 0.001 && head.yaw.pos.abs() < 0.001);
    }

    #[test]
    fn orbit_apply_clamps_eye_above_ground_height_plus_0_75m() {
        let mut orbit = Orbit::default();
        orbit.update(vec2(0.5, 0.8), false, 0.5);
        let pivot = vec3(0.0, 0.5, 0.0);
        let mut eye = vec3(0.0, 1.5, -5.0);
        let mut target = vec3(0.0, 0.8, 3.0);
        let applied = orbit.apply(pivot, &mut eye, &mut target, |_| Some(3.0));
        assert!(applied);
        assert!(eye.y >= 3.75 - 1e-4, "eye.y={} should be >= 3.75", eye.y);
    }

    #[test]
    fn cockpit_head_motion_scales_cleanly_with_intensity() {
        let pose = CarPose {
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
            wheels: [super::super::suspension::WheelPose {
                offset: Vec3::ZERO,
                rotation: Quat::IDENTITY,
            }; 4],
        };
        let mut head = CockpitHeadMotion::default();
        let dt = 1.0 / 120.0;
        let mut vel = vec3(0.0, 0.0, 25.0);
        head.step(dt, pose, vel, 0.0);
        for _ in 0..40 {
            vel.z -= 12.0 * dt;
            head.step(dt, pose, vel, 0.0);
        }
        let base = vec3(0.3, 1.1, 0.1);
        let (eye0, _, _) = head.apply_to_camera(pose, base, 0.0);
        let (eye50, _, _) = head.apply_to_camera(pose, base, 0.5);
        let (eye100, _, _) = head.apply_to_camera(pose, base, 1.0);
        assert!(eye0.abs_diff_eq(base, 1e-5));
        assert!((eye50 - base).abs_diff_eq((eye100 - base) * 0.5, 1e-5));
        assert!((eye100 - base).length() > 0.005);
    }

    #[test]
    fn free_camera_moves_clamps_ground_and_bounds_fov() {
        let mut cam = FreeCamera::default();
        assert!(!cam.is_active());
        cam.enter(vec3(0.0, 2.0, -5.0), vec3(0.0, 2.0, 5.0), 60.0_f32.to_radians());
        assert!(cam.is_active());
        cam.update(
            0.1,
            vec3(0.0, -10.0, 1.0),
            vec2(0.0, 0.0),
            50.0,
            10.0,
            1.0,
            |_| Some(1.5),
        );
        let (eye, target, up, fovy) = cam.camera();
        assert!(eye.y >= 1.85 - 1e-4, "eye.y={} below ground+0.35", eye.y);
        assert!(eye.z > -5.0);
        assert!(fovy.to_degrees() >= 20.0 - 1e-4);
        assert!((target - eye).length() > 9.0);
        assert!((up.length() - 1.0).abs() < 1e-4);
        cam.exit();
        assert!(!cam.is_active());
    }
}
