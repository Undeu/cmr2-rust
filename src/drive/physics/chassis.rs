use glam::*;

use super::{
    Car, CockpitInputs, Controls, Impacts, STEP, SuspensionContact, TireContact,
    scenery_response::CONTACT_CLEARANCE,
};
use crate::drive::{
    CarSetup,
    body_contact::{BodyContact, solve_body_contact},
    damage::DamageEffects,
    footprint::{Footprint, Profile},
    obstacles::{CarCollider, CarPose, NearbyObstacles},
    powertrain::Powertrain,
    suspension::{Axles, GRAVITY, SuspensionForce, Wheel, WheelPose},
    tarmac_hard,
    terrain::{Ground, Terrain},
    tire::{self, TireForces},
};

// Initial test setting: 400 N total at 150 km/h in level travel.
pub(super) const DOWNFORCE_REFERENCE_SPEED: f32 = 150.0 / 3.6;

struct WheelStep {
    suspension: SuspensionForce,
    ground: Option<Ground>,
    compression: f32,
    normal_speed: f32,
    hub_arm: Vec3,
    arm: Vec3,
    forward: Vec3,
    left: Vec3,
    patch: Option<tire::Patch>,
    footprint: Footprint,
}

impl Car {
    #[cfg(test)]
    pub fn at_start(position: Vec3, heading: f32, ground: Ground, axles: Axles) -> Self {
        Self::at_start_with_setup(
            position,
            heading,
            ground,
            axles,
            CarSetup::default(),
            Powertrain::default(),
        )
    }

    pub fn at_start_with_setup(
        position: Vec3,
        heading: f32,
        ground: Ground,
        axles: Axles,
        setup: CarSetup,
        powertrain: Powertrain,
    ) -> Self {
        let normal = Quat::from_rotation_y(-heading) * ground.normal;
        let mut car = Self {
            position: vec3(
                position.x,
                ground.height + axles.static_ride_height(),
                position.z,
            ),
            heading,
            velocity: Vec3::ZERO,
            pitch: normal.z.atan2(normal.y),
            roll: -normal.x.asin(),
            angular_speed: Vec3::ZERO,
            steering: 0.0,
            steering_command: 0.0,
            steering_response_s: setup.steering_response_seconds(),
            wheels: axles.wheels.map(|strut| Wheel {
                travel: strut.static_travel,
                ..Wheel::default()
            }),
            powertrain,
            tires: setup.tires,
            footprint_profile: Profile::for_tires(setup.tires),
            steering_bias: 0.0,
            steering_road_torque: 0.0,
            wheel_poses: [WheelPose::default(); 4],
            suspension_contacts: [SuspensionContact::default(); 4],
            aero_loads: [0.0; 2],
            rack_mm: 0.0,
            roll_center_mm: [None; 2],
            ackermann_percent: None,
            bar_twist: [0.0; 2],
            bar_torque: [0.0; 2],
            underbody_loads: [0.0; 3],
            body_contact: BodyContact::default(),
            scenery_hits: 0,
            scenery_blocked_pose: false,
            surface: ground.surface,
            tire_contacts: [TireContact::default(); 4],
            impacts: Impacts::default(),
            damage: DamageEffects::NONE,
            tie_rod_slop: [0.0; 4],
            steering_rack_slop: 0.0,
            bearing_angle_slop: [Vec2::ZERO; 4],
            bearing_offset_slop: [Vec3::ZERO; 4],
            wishbone_offset_slop: [Vec3::ZERO; 4],
            wishbone_angle_slop: [Vec2::ZERO; 4],
            damper_mount_slop: [0.0; 4],
            last_tire_forces: [Vec3::ZERO; 4],
            last_aligning_moment: [0.0; 4],
            last_steering_road_torque: 0.0,
            last_ground_normal: [ground.normal; 4],
            cockpit: CockpitInputs::default(),
        };
        car.update_wheel_poses(axles);
        car
    }

    #[cfg(test)]
    pub fn with_setup(mut self, setup: CarSetup) -> Self {
        self.powertrain = Powertrain::new(setup);
        self.tires = setup.tires;
        self.footprint_profile = Profile::for_tires(setup.tires);
        self.steering_response_s = setup.steering_response_seconds();
        self
    }

    #[cfg(test)]
    pub fn with_sdk_setup(mut self, setup: CarSetup, powertrain: Powertrain) -> Self {
        self.powertrain = powertrain;
        self.tires = setup.tires;
        self.footprint_profile = Profile::for_tires(setup.tires);
        self.steering_response_s = setup.steering_response_seconds();
        self
    }

    pub fn update_spawn_suspension(&mut self, previous_axles: Axles, axles: Axles) {
        self.position.y += axles.static_ride_height() - previous_axles.static_ride_height();
        for (wheel, strut) in self.wheels.iter_mut().zip(axles.wheels) {
            wheel.travel = strut.static_travel;
        }
        self.update_wheel_poses(axles);
    }

    pub fn forward(&self) -> Vec2 {
        vec2(self.heading.sin(), self.heading.cos())
    }

    pub fn horizontal_velocity(&self) -> Vec2 {
        self.velocity.xz()
    }

    pub fn horizontal_speed(&self) -> f32 {
        self.velocity.xz().length()
    }

    #[cfg(test)]
    pub(in crate::drive) fn set_rolling_velocity(&mut self, velocity: Vec2, axles: Axles) {
        self.velocity = vec3(velocity.x, 0.0, velocity.y);
        let rotation = self.rotation();
        for (wheel, strut) in self.wheels.iter_mut().zip(axles.wheels) {
            let forward = rotation * strut.pose(wheel.travel, self.steering).rotation * Vec3::Z;
            wheel.spin_rate = velocity.dot(forward.xz()) / strut.free_radius;
        }
        self.powertrain
            .set_rolling(self.wheels.map(|wheel| wheel.spin_rate));
    }

    pub(super) fn rotation(&self) -> Quat {
        Quat::from_rotation_y(self.heading)
            * Quat::from_rotation_x(self.pitch)
            * Quat::from_rotation_z(self.roll)
    }

    pub(crate) fn set_rotation(&mut self, rotation: Quat) {
        let (heading, pitch, roll) = rotation.to_euler(EulerRot::YXZ);
        self.heading = heading.rem_euclid(std::f32::consts::TAU);
        self.pitch = pitch;
        self.roll = roll;
    }

    pub fn pose(&self) -> CarPose {
        CarPose {
            position: self.position,
            rotation: self.rotation(),
            wheels: self.wheel_poses,
        }
    }

    fn wheel_damage_rotation(&self, i: usize) -> Quat {
        // 1. Halved bent-rim periodic wobble ("voilage", periodic with wheel spin).
        let rim = self.damage.wheel_rim_wobble_rad[i];
        let (rim_camber, rim_toe) = if rim > 0.0 {
            let spin = self.wheels[i].spin;
            (rim * spin.sin() * 0.72, rim * spin.cos() * 0.65)
        } else {
            (0.0, 0.0)
        };
        // 2. Permanent wishbone camber bend + force-driven 3D wheel bearing & wishbone angular play.
        let camber = self.damage.wheel_camber_bend_rad[i]
            + rim_camber
            + self.bearing_angle_slop[i].x
            + self.wishbone_angle_slop[i].x;
        let toe = self.damage.wheel_toe_bend_rad[i]
            + self.tie_rod_slop[i]
            + rim_toe
            + self.bearing_angle_slop[i].y
            + self.wishbone_angle_slop[i].y;
        if toe == 0.0 && camber == 0.0 {
            Quat::IDENTITY
        } else {
            Quat::from_axis_angle(Vec3::Y, toe) * Quat::from_axis_angle(Vec3::Z, camber)
        }
    }

    fn wheel_damage_offset(&self, i: usize) -> Vec3 {
        // 1. Halved bent-rim radial runout ("voilage").
        let rim_runout = self.damage.wheel_rim_runout_m[i];
        let rim_off = if rim_runout > 0.0 {
            let spin = self.wheels[i].spin;
            vec3(
                rim_runout * spin.cos() * 0.55,
                rim_runout * spin.sin() * 0.65,
                rim_runout * (spin * 1.5).sin() * 0.35,
            )
        } else {
            Vec3::ZERO
        };
        // 2. Permanent wishbone hub collapse + force-driven 3D wheel bearing & wishbone play.
        self.damage.wheel_hub_bend_m[i]
            + rim_off
            + self.bearing_offset_slop[i]
            + self.wishbone_offset_slop[i]
    }

    fn wheel_damage_offset_physics(&self, i: usize) -> Vec3 {
        let off = self.wheel_damage_offset(i);
        // Exclude lagged dynamic vertical slop from tire contact height so worn hubs/wishbones
        // cannot form a self-excited vertical limit-cycle oscillation while parked at rest.
        let dyn_y = self.bearing_offset_slop[i].y + self.wishbone_offset_slop[i].y;
        vec3(off.x, off.y - dyn_y, off.z)
    }

    pub(super) fn update_wheel_poses(&mut self, axles: Axles) {
        self.wheel_poses = std::array::from_fn(|i| {
            let wheel = self.wheels[i];
            let mut pose = axles.wheels[i].pose(wheel.travel, self.steering);
            pose.offset += self.wheel_damage_offset(i);
            pose.rotation = self.wheel_damage_rotation(i) * pose.rotation;
            pose.rotation *= Quat::from_rotation_x(wheel.spin);
            pose
        });
    }

    pub fn interpolate_for_render(self, next: Self, fraction: f32) -> Self {
        let pose = self.pose().interpolate(next.pose(), fraction);
        let mut interpolated = Self {
            position: pose.position,
            steering: self.steering.lerp(next.steering, fraction),
            steering_command: self.steering_command.lerp(next.steering_command, fraction),
            steering_bias: self.steering_bias.lerp(next.steering_bias, fraction),
            cockpit: CockpitInputs {
                throttle: self.cockpit.throttle.lerp(next.cockpit.throttle, fraction),
                brake: self.cockpit.brake.lerp(next.cockpit.brake, fraction),
                clutch: self.cockpit.clutch.lerp(next.cockpit.clutch, fraction),
                handbrake: self.cockpit.handbrake.lerp(next.cockpit.handbrake, fraction),
                shifter: self.cockpit.shifter.lerp(next.cockpit.shifter, fraction),
            },
            wheel_poses: pose.wheels,
            ..next
        };
        interpolated.set_rotation(pose.rotation);
        interpolated
    }

    fn update_damage_slop(&mut self) -> [bool; 4] {
        let mut damper_in_play = [false; 4];
        let horiz_speed = self.horizontal_speed();
        for i in 0..4 {
            let side = if i % 2 == 0 { 1.0 } else { -1.0 };
            let f = self.last_tire_forces[i]; // x = Fx (long), y = Fy (lat), z = Fz (load)
            let mz = self.last_aligning_moment[i];
            let wheel_speed = self.wheels[i].speed;
            let spin_rate = self.wheels[i].spin_rate;

            let rolling = (horiz_speed / 1.0)
                .max(spin_rate.abs() / 3.0)
                .clamp(0.0, 1.0);
            // 1. Tie-rod play (driven by road torque, Mz, bumps & speed-induced shimmy).
            let tie_play = self.damage.wheel_tie_rod_play_rad[i];
            if tie_play > 0.0 {
                let shimmy = (self.wheels[i].spin * 2.3 + i as f32 * 1.7).sin()
                    * (spin_rate.abs() / 22.0).min(1.3)
                    * tie_play
                    * 16.0;
                let road_kick = (self.last_steering_road_torque
                    * 0.014
                    * if i < 2 { 1.0 } else { 0.35 }
                    + mz * 0.032
                    + wheel_speed * 0.45 * side
                    + shimmy)
                    * rolling;
                self.tie_rod_slop[i] =
                    (self.tie_rod_slop[i] * 0.94 + road_kick * STEP).clamp(-tie_play, tie_play);
            } else {
                self.tie_rod_slop[i] = 0.0;
            }

            // 2. Real force-driven 3D wheel bearing play (non-periodic clearance with metallic stops).
            let b_ang = self.damage.wheel_bearing_play_rad[i];
            if b_ang > 0.0 {
                let roll_chatter = (self.wheels[i].spin * 3.7 + i as f32 * 2.1).cos()
                    * (spin_rate.abs() / 25.0).min(1.2)
                    * 0.65;
                // Camber tilt driven by lateral tire force Fy + vertical load + bump knock + chatter.
                let camber_drive = ((f.y / 2_000.0) * 1.8
                    + side * (f.z / 5_500.0) * 0.65
                    + side * wheel_speed * 0.55
                    + side * roll_chatter)
                    * rolling;
                // Toe play driven by aligning moment Mz + braking/accel Fx scrub + bumps + chatter.
                let toe_drive = ((mz / 35.0) * 1.6
                    + side * (f.x / 2_600.0) * 1.2
                    + wheel_speed * 0.40
                    - roll_chatter)
                    * rolling;
                self.bearing_angle_slop[i].x =
                    (self.bearing_angle_slop[i].x * 0.91 + camber_drive * b_ang * 16.0 * STEP)
                        .clamp(-b_ang, b_ang);
                self.bearing_angle_slop[i].y =
                    (self.bearing_angle_slop[i].y * 0.91 + toe_drive * b_ang * 16.0 * STEP)
                        .clamp(-b_ang, b_ang);
            } else {
                self.bearing_angle_slop[i] = Vec2::ZERO;
            }

            let b_hub = self.damage.wheel_bearing_hub_play_m[i];
            if b_hub > 0.0 {
                // High-frequency ball-race chatter when rolling (incommensurate with wheel spin).
                let chatter = ((self.wheels[i].spin * 7.3 + i as f32 * 1.9).sin())
                    * (spin_rate.abs() / 40.0).min(1.0)
                    * 0.18;
                let target_x =
                    ((f.y / 2_800.0) + side * chatter).clamp(-1.0, 1.0) * b_hub * rolling;
                let target_y = (((f.z - 3_000.0) / 5_000.0) + wheel_speed * 0.45 + chatter)
                    .clamp(-1.0, 1.0)
                    * b_hub
                    * rolling;
                let target_z = ((f.x / 3_500.0) - chatter).clamp(-1.0, 1.0) * b_hub * rolling;
                let alpha = (14.0 * STEP).min(1.0);
                self.bearing_offset_slop[i] = self.bearing_offset_slop[i]
                    .lerp(vec3(target_x, target_y, target_z), alpha)
                    .clamp(Vec3::splat(-b_hub), Vec3::splat(b_hub));
            } else {
                self.bearing_offset_slop[i] = Vec3::ZERO;
            }

            // 3. Wishbone / control-arm bushing & ball-joint 3D play.
            let wb_m = self.damage.wheel_wishbone_play_m[i];
            if wb_m > 0.0 {
                let target = vec3(
                    (f.y / 3_400.0).clamp(-1.0, 1.0) * wb_m,
                    (wheel_speed * 0.30).clamp(-1.0, 1.0) * wb_m * 0.55,
                    (f.x / 3_200.0).clamp(-1.0, 1.0) * wb_m,
                ) * rolling;
                let alpha = (10.0 * STEP).min(1.0);
                self.wishbone_offset_slop[i] = self.wishbone_offset_slop[i]
                    .lerp(target, alpha)
                    .clamp(Vec3::splat(-wb_m), Vec3::splat(wb_m));
            } else {
                self.wishbone_offset_slop[i] = Vec3::ZERO;
            }
            let wb_ang = self.damage.wheel_wishbone_angle_play_rad[i];
            if wb_ang > 0.0 {
                // Braking induces dynamic toe-out; cornering induces camber collapse.
                let target_camber =
                    ((f.y / 2_200.0) + side * (f.z / 6_000.0) * 0.50).clamp(-1.0, 1.0)
                        * wb_ang
                        * rolling;
                let target_toe = (side * (f.x / 2_200.0)).clamp(-1.0, 1.0) * wb_ang * rolling;
                let alpha = (16.0 * STEP).min(1.0);
                self.wishbone_angle_slop[i] = self.wishbone_angle_slop[i]
                    .lerp(vec2(target_camber, target_toe), alpha)
                    .clamp(Vec2::splat(-wb_ang), Vec2::splat(wb_ang));
            } else {
                self.wishbone_angle_slop[i] = Vec2::ZERO;
            }

            // 4. Damper top-mount / clevis vertical free play.
            let dm_play = self.damage.wheel_damper_mount_play_m[i];
            if dm_play > 0.0 {
                let next_slop = self.damper_mount_slop[i] + wheel_speed * STEP;
                if next_slop.abs() < dm_play {
                    self.damper_mount_slop[i] = next_slop;
                    damper_in_play[i] = true;
                } else {
                    self.damper_mount_slop[i] = next_slop.clamp(-dm_play, dm_play);
                }
            } else {
                self.damper_mount_slop[i] = 0.0;
            }
        }
        damper_in_play
    }

    pub fn step(
        &mut self,
        controls: Controls,
        terrain: &Terrain,
        obstacles: NearbyObstacles<'_>,
        collider: &CarCollider,
        axles: Axles,
    ) -> bool {
        let previous = *self;
        if controls.lock_wheels {
            for wheel in &mut self.wheels {
                wheel.spin_rate = 0.0;
            }
        }
        self.impacts = Impacts::default();
        let body_rotation = self.rotation();
        let up = body_rotation * Vec3::Y;
        let ground_under_body = terrain.ground(
            self.position.xz(),
            self.position.y - axles.static_ride_height(),
        );
        let forward = self.forward();
        let speed = self.velocity.xz().dot(forward);
        let ground_speed = self.horizontal_speed();
        self.update_steering(
            controls,
            ground_speed,
            axles.chassis.steering_compliance_scale.unwrap_or(1.0),
        );
        let velocity = self.velocity;
        let omega = body_rotation * self.angular_speed;
        let center = self.position + body_rotation * axles.center_of_mass;
        self.rack_mm = axles.rack_displacement(self.steering) * 1000.0;
        let travel = self.wheels.map(|wheel| wheel.travel);
        let anti_roll = axles.anti_roll_with_play(travel, self.damage.arb_link_play_rad);
        self.roll_center_mm = std::array::from_fn(|i| {
            axles
                .roll_center_height(i, travel)
                .map(|height| height * 1000.0)
        });
        self.bar_twist = std::array::from_fn(|i| anti_roll[i].twist);
        self.bar_torque = std::array::from_fn(|i| anti_roll[i].torque);

        let chassis = axles.chassis;
        let mut force = -Vec3::Y * chassis.sprung_mass() * GRAVITY;
        let mut torque = Vec3::ZERO;
        // Project the chassis down axis perpendicular to the airflow in still air.
        // Multiplying by speed squared here keeps the projection defined at rest.
        let downforce = (velocity * velocity.dot(up) - up * velocity.length_squared())
            / DOWNFORCE_REFERENCE_SPEED.powi(2);
        let aero_scales = [self.damage.aero_front_scale, self.damage.aero_rear_scale];
        let aero_forces = [
            downforce * (chassis.aero_n_at_150_kmh[0] * aero_scales[0]),
            downforce * (chassis.aero_n_at_150_kmh[1] * aero_scales[1]),
        ];
        self.aero_loads = aero_forces.map(Vec3::length);
        for (z, aero_force) in axles.axle_z.into_iter().zip(aero_forces) {
            let arm = body_rotation * Vec3::Z * (z - axles.center_of_mass.z);
            force += aero_force;
            torque += arm.cross(aero_force);
        }

        if self.damage.aero_drag_extra > 0.0 {
            let speed_mag = velocity.length();
            force -= velocity * (speed_mag * 0.35 * self.damage.aero_drag_extra);
        }

        let damper_in_play = self.update_damage_slop();
        let slow_normal_filter = self.horizontal_speed() < 1.5;
        let mut next_ground_normals = self.last_ground_normal;
        let wheel_steps: [WheelStep; 4] = std::array::from_fn(|i| {
            let strut = axles.wheels[i];
            let wheel = self.wheels[i];
            let mut suspension = strut.suspension_force(wheel, anti_roll[i / 2].wheel_force[i % 2]);
            if damper_in_play[i] {
                // Inside worn damper mount free play: keep 35% residual damping until mount bottoms out.
                let delta = suspension.damper * 0.65;
                suspension.damper -= delta;
                suspension.total -= delta;
            } else if self.damage.damper_scale < 1.0 {
                let delta = suspension.damper * (1.0 - self.damage.damper_scale);
                suspension.damper -= delta;
                suspension.total -= delta;
            }
            let radius = strut.free_radius + tarmac_hard::RADIUS_GROWTH * wheel.spin_rate.abs();
            let pose = strut.pose(wheel.travel, self.steering);
            let hub = self.position
                + body_rotation * (strut.hub + pose.offset + self.wheel_damage_offset_physics(i));
            let rotation = body_rotation * (self.wheel_damage_rotation(i) * pose.rotation);
            let axle = rotation * Vec3::X;
            let hub_speed = velocity + omega.cross(hub - center) + up * wheel.speed;
            let ground = terrain.ground(hub.xz(), hub.y - radius);
            let mut step = WheelStep {
                suspension,
                ground,
                compression: 0.0,
                normal_speed: 0.0,
                hub_arm: hub - center,
                arm: hub - center,
                forward: Vec3::ZERO,
                left: Vec3::ZERO,
                patch: None,
                footprint: Footprint::default(),
            };
            if let Some(ground) = ground {
                // Average the terrain normal across the tire patch radius so straddling
                // a triangle slope seam never causes a discontinuous compression jump.
                let mut normal_sum = ground.normal;
                for offset in [
                    vec2(0.09, 0.0),
                    vec2(-0.09, 0.0),
                    vec2(0.0, 0.09),
                    vec2(0.0, -0.09),
                ] {
                    if let Some(sample) = terrain.ground(hub.xz() + offset, hub.y - radius)
                        && (sample.height - ground.height).abs() < 0.25
                    {
                        normal_sum += sample.normal;
                    }
                }
                let patch_normal = normal_sum.normalize_or_zero();
                let normal = if slow_normal_filter {
                    let prev = next_ground_normals[i];
                    prev.lerp(patch_normal, (10.0 * STEP).min(1.0))
                        .normalize_or_zero()
                } else {
                    patch_normal
                };
                next_ground_normals[i] = normal;
                let axial = normal.dot(axle).clamp(-1.0, 1.0);
                let radial = (normal - axle * axial).normalize_or_zero();
                let radial_alignment = radial.dot(normal);
                let distance = (hub.y - ground.height) * normal.y;
                step.normal_speed = hub_speed.dot(normal);
                let mut load = 0.0;
                let mut loaded_compression = 0.0;
                if distance > 0.0 && radial_alignment > f32::EPSILON {
                    step.compression = radius - distance / radial_alignment;
                    if step.compression > 0.0 {
                        let rate = tarmac_hard::vertical_rate(tarmac_hard::IDEAL_PRESSURE);
                        // Implicit midpoint normal reaction for the unsprung mass.
                        // Compression changes with the hub's travel along the road normal.
                        let suspension_alignment = up.dot(normal);
                        let wheel_mass = strut.setup.unsprung_mass;
                        let normal_acceleration = (-GRAVITY * up.y
                            - step.suspension.total / wheel_mass)
                            * suspension_alignment;
                        let inverse_normal_mass = suspension_alignment.powi(2) / wheel_mass;
                        (load, loaded_compression) = midpoint_tire_reaction(
                            step.compression,
                            step.normal_speed,
                            normal_acceleration,
                            inverse_normal_mass,
                            radial_alignment,
                            rate,
                        );
                    }
                }
                if load > 0.0 {
                    let loaded_radius = radius - step.compression;
                    step.arm -= radial * loaded_radius;
                    step.left = (axle - normal * axial).normalize_or_zero();
                    step.forward = step.left.cross(normal);
                    let camber = -axial.asin();
                    let mut wheel_profile = self.footprint_profile;
                    wheel_profile.tread_width_m = axles.wheel_widths[i];
                    if let Some((mut footprint, shape)) = Footprint::distributed(
                        wheel_profile,
                        radius,
                        loaded_compression,
                        camber,
                        load,
                    ) {
                        let patch_center =
                            center + step.arm + step.left * footprint.lateral_offset_m;
                        let half_length = 0.5 * footprint.length_m;
                        let half_width = 0.5 * footprint.width_m;
                        let along = step.forward * half_length;
                        let across = step.left * half_width;
                        // Uncovered load acts at the original point contact.
                        footprint.pressure_center_m = 0.0;
                        if let Some(projected) = terrain.pressure_projection(
                            patch_center,
                            along,
                            across,
                            normal,
                            &shape,
                            ground.surface,
                        ) {
                            footprint.surfaces = projected.shares;
                            footprint.projected_load_share = projected.supported;
                            footprint.projected = projected.full;
                            footprint.pressure_center_m = half_width * projected.moment.y
                                + projected.supported * footprint.lateral_offset_m;
                            footprint.pressure_center_long_m = half_length * projected.moment.x;
                            step.arm += step.left * footprint.pressure_center_m
                                + step.forward * footprint.pressure_center_long_m;
                        }
                        if footprint.surfaces.as_slice().is_empty() {
                            footprint.surfaces.add(ground.surface, 1.0);
                        }
                        step.footprint = footprint;
                    }
                    let patch_velocity = velocity + omega.cross(step.arm) + up * wheel.speed;
                    let speed = vec2(
                        patch_velocity.dot(step.forward),
                        patch_velocity.dot(step.left),
                    );
                    step.patch = Some(tire::Patch {
                        surface: tire::Surface::from_id(ground.surface, self.tires)
                            .scaled_grip(self.damage.tire_grip_scale),
                        speed,
                        chassis_response: vec2(
                            chassis.inverse_mass_at(body_rotation, step.arm, step.forward),
                            chassis.inverse_mass_at(body_rotation, step.arm, step.left),
                        ) * STEP
                            * (1.0 - speed.length().min(2.0) / 2.0),
                        load,
                        free_radius: radius,
                        loaded_radius,
                        camber,
                        tread_width_m: axles.wheel_widths[i],
                    });
                }
            }
            step
        });
        self.last_ground_normal = next_ground_normals;
        let mut wheels = self.wheels;
        for (i, wheel) in wheels.iter_mut().enumerate() {
            let previous = self.suspension_contacts[i];
            if let Some(ground) = previous.ground {
                let forward = previous.patch_forward;
                let left = ground.normal.cross(forward);
                wheel.lateral_shear_m *= left.dot(wheel_steps[i].left);
                let displacement =
                    forward * wheel.contact_deflection.x + left * wheel.contact_deflection.y;
                wheel.contact_deflection = vec2(
                    displacement.dot(wheel_steps[i].forward),
                    displacement.dot(wheel_steps[i].left),
                );
            }
        }
        self.powertrain.damage = self.damage;
        let prev_gear = self.powertrain.selected_gear;
        let rotation_steps = self.powertrain.step(
            controls,
            speed,
            ground_speed,
            wheels.map(|wheel| wheel.spin_rate),
            |i, rotation| {
                if let Some(patch) = wheel_steps[i].patch {
                    let mut wheel = wheels[i];
                    patch.solve_footprint(
                        &mut wheel,
                        rotation,
                        &wheel_steps[i].footprint,
                        self.tires,
                    );
                    wheel.spin_rate
                } else {
                    rotation.spin_rate(0.0, 0.0)
                }
            },
        );
        let pedal_alpha = 1.0 - (-STEP / 0.035).exp();
        self.cockpit.throttle +=
            (controls.accelerate.clamp(0.0, 1.0) - self.cockpit.throttle) * pedal_alpha;
        self.cockpit.brake += (controls.brake.clamp(0.0, 1.0) - self.cockpit.brake) * pedal_alpha;
        let clutch_target = (1.0 - self.powertrain.clutch).clamp(0.0, 1.0);
        self.cockpit.clutch += (clutch_target - self.cockpit.clutch) * pedal_alpha;
        let hb_alpha = 1.0 - (-STEP / 0.050).exp();
        self.cockpit.handbrake +=
            (f32::from(controls.handbrake) - self.cockpit.handbrake) * hb_alpha;
        let new_gear = self.powertrain.selected_gear;
        if new_gear != prev_gear {
            self.cockpit.shifter = if new_gear > prev_gear { -1.0 } else { 1.0 };
        } else {
            self.cockpit.shifter *= (-STEP / 0.13).exp();
            if self.cockpit.shifter.abs() < 1e-3 {
                self.cockpit.shifter = 0.0;
            }
        }

        let mut over_terrain = ground_under_body.is_some();
        let mut strongest_load = 0.0;
        for (i, (step, rotation_step)) in wheel_steps.into_iter().zip(rotation_steps).enumerate() {
            let strut = axles.wheels[i];
            let wheel = &mut self.wheels[i];
            let WheelStep {
                suspension,
                ground,
                compression,
                normal_speed,
                hub_arm,
                arm,
                forward,
                left,
                patch,
                footprint,
            } = step;
            over_terrain |= ground.is_some();
            let mut tire_force = Vec3::ZERO;
            let mut audio = TireContact::default();
            let mut tire = TireForces::default();
            let mut load = 0.0;
            if let (Some(patch), Some(ground)) = (patch, ground) {
                load = patch.load;
                if load > strongest_load {
                    strongest_load = load;
                    self.surface = ground.surface;
                }
                wheel.contact_deflection = wheels[i].contact_deflection;
                wheel.lateral_shear_m = wheels[i].lateral_shear_m;
                tire = patch.solve_footprint(wheel, &rotation_step, &footprint, self.tires);
                tire_force = ground.normal * load + forward * tire.force.x + left * tire.force.y;
                torque += ground.normal * tire.aligning_moment;
                if controls.steering_assist && i < 2 {
                    let (pivot, axis) = strut.steering_axis(wheel.travel, self.steering);
                    let lever = arm - body_rotation * (pivot - axles.center_of_mass);
                    self.steering_road_torque += (body_rotation * axis)
                        .dot(lever.cross(tire_force) + ground.normal * tire.aligning_moment);
                }
                audio = TireContact {
                    slip_speed: tire.slip_speed,
                    rolling_speed: patch.speed.x.abs() * (load / 1_800.0).min(1.0),
                    surface: ground.surface,
                };
            } else {
                wheel.spin_rate = rotation_step.spin_rate(0.0, 0.0);
                wheel.relaxed_slip = Vec2::ZERO;
                wheel.contact_deflection = Vec2::ZERO;
                wheel.lateral_shear_m = 0.0;
                wheel.normalized_slip = 0.0;
                wheel.last_tire_force = Vec2::ZERO;
            }
            self.tire_contacts[i] = audio;
            self.last_tire_forces[i] = vec3(tire.force.x, tire.force.y, load);
            self.last_aligning_moment[i] = tire.aligning_moment;

            let wheel_weight = -Vec3::Y * (strut.setup.unsprung_mass * GRAVITY);
            let unsprung_force = tire_force + wheel_weight;
            let wheel_before = *wheel;
            let free_speed = wheel.speed
                + (unsprung_force.dot(up) - suspension.total) / strut.setup.unsprung_mass * STEP;
            let damped_speed = strut.hydraulic_stop_speed(wheel.travel, free_speed, STEP);
            let hydraulic_force = strut.setup.unsprung_mass * (free_speed - damped_speed) / STEP;
            let next_travel =
                (wheel.travel + damped_speed * STEP).clamp(-strut.setup.droop, strut.setup.bump);
            wheel.speed = (next_travel - wheel.travel) / STEP;
            wheel.travel = next_travel;
            let stop_force = strut.setup.unsprung_mass * (damped_speed - wheel.speed) / STEP;
            let bump_stop_force = suspension.bump_stop + hydraulic_force;
            self.suspension_contacts[i] = SuspensionContact {
                ground,
                patch_position: center + arm,
                patch_velocity: velocity + omega.cross(arm) + up * wheel_before.speed,
                patch_forward: forward,
                tire_load: load,
                tire_compression: compression,
                tire_normal_speed: normal_speed,
                spring_force: suspension.spring,
                damper_force: suspension.damper,
                anti_roll_force: suspension.anti_roll,
                anti_roll_link_force: anti_roll[i / 2].link_force[i % 2],
                alignment: strut.alignment(wheel_before, self.steering),
                damper_compression: suspension.compression,
                damper_speed: suspension.speed,
                damper_shaft_force: suspension.damper_shaft_force,
                bump_stop_force,
                top_out_force: -suspension.top_out,
                hard_limit_force: stop_force,
                stop_force: bump_stop_force - suspension.top_out + stop_force,
                tire,
                footprint,
            };
            let suspension_reaction =
                up * (suspension.total + hydraulic_force + stop_force - unsprung_force.dot(up));
            let hub_force = wheel_weight + suspension_reaction;
            force += tire_force + hub_force;
            // Only the road force acts at the contact patch. Wheel weight
            // and the reaction to relative wheel acceleration act at the hub.
            torque += arm.cross(tire_force) + hub_arm.cross(hub_force);

            wheel.spin = (wheel.spin + wheel.spin_rate * STEP).rem_euclid(std::f32::consts::TAU);
        }
        self.ackermann_percent = axles.ackermann_percent([
            self.suspension_contacts[0].alignment.steer_deg,
            self.suspension_contacts[1].alignment.steer_deg,
        ]);
        self.powertrain
            .finish(self.wheels.map(|wheel| wheel.spin_rate));

        // Skid plate and underbody support when the car runs out of wheel travel.
        self.underbody_loads = [0.0; 3];
        for (index, local) in axles.underbody.into_iter().enumerate() {
            let point = self.position + body_rotation * local;
            if let Some(ground) = terrain.ground(point.xz(), point.y) {
                over_terrain = true;
                let depth = (ground.height - point.y) * ground.normal.y;
                if depth > 0.0 {
                    let arm = point - center;
                    let normal_speed = (velocity + omega.cross(arm)).dot(ground.normal);
                    let load = (130_000.0 * depth - 5500.0 * normal_speed).max(0.0);
                    self.underbody_loads[index] = load;
                    if previous.underbody_loads[index] == 0.0 && normal_speed < -1.6 {
                        let shock = load * STEP * (chassis.inverse_mass() * ground.normal).length();
                        self.impacts
                            .ground
                            .record(shock, local.x, point.with_y(ground.height));
                    }
                    let reaction = ground.normal * load;
                    force += reaction;
                    torque += arm.cross(reaction);
                }
            }
        }
        // The chassis carries the wheel masses perpendicular to its suspension travel axis (up),
        // while the sprung mass alone accelerates along `up`. On level ground (up == Vec3::Y),
        // this matches the planar/vertical split; on steep slopes and rollovers it stays 3D-consistent.
        let f_up = force.dot(up);
        let f_perp = force - up * f_up;
        let acceleration = f_perp / chassis.mass_kg + up * (f_up / chassis.sprung_mass());
        self.velocity += acceleration * STEP;
        let inertia = Vec3::from_array(chassis.inertia_kg_m2);
        let body_torque = body_rotation.conjugate() * torque;
        let angular_acceleration =
            |spin: Vec3| (body_torque - spin.cross(inertia * spin)) / inertia;
        let mid_spin = self.angular_speed + angular_acceleration(self.angular_speed) * (0.5 * STEP);
        self.angular_speed += angular_acceleration(mid_spin) * STEP;
        // Angular speed is expressed in the body frame. Compose the rotation
        // there so a contact torque still acts in the right direction upside down.
        let new_rotation = body_rotation * Quat::from_scaled_axis(mid_spin * STEP);
        self.set_rotation(new_rotation);

        self.update_wheel_poses(axles);
        let shift = body_rotation * axles.center_of_mass - new_rotation * axles.center_of_mass;
        self.scenery_hits = 0;
        self.move_against_obstacles(
            obstacles,
            collider,
            previous.pose(),
            self.velocity * STEP + shift,
            axles,
        );

        self.scenery_blocked_pose = obstacles.overlaps(collider, self.pose());
        let stuck = self.scenery_blocked_pose && obstacles.overlaps(collider, previous.pose());
        if self.scenery_blocked_pose && !self.depenetrate_from_obstacles(obstacles, collider, stuck)
        {
            // Advance as far as the obstacle allows. The collision impulse and
            // spring velocities remain available on the next physics tick.
            self.limit_pose_against_obstacles(previous, obstacles, collider, axles);
        } else {
            self.scenery_blocked_pose = false;
        }

        let (contact, lift) = solve_body_contact(self, terrain, collider, axles, previous.pose());
        self.body_contact = contact;
        if lift > 0.0 {
            let pose = self.pose();
            let travel = Vec3::Y * lift;
            let allowed = obstacles.cast(collider, pose, travel).map_or(1.0, |hit| {
                self.scenery_hits += 1;
                (hit.time - CONTACT_CLEARANCE / lift).max(0.0)
            });
            let lifted = self.position + travel * allowed;
            if !obstacles.overlaps(
                collider,
                CarPose {
                    position: lifted,
                    ..pose
                },
            ) {
                self.position = lifted;
            }
        }
        over_terrain || self.body_contact.penetration > 0.0
    }
}

pub(super) fn midpoint_tire_reaction(
    compression: f32,
    speed: f32,
    acceleration: f32,
    inverse_mass: f32,
    radial_alignment: f32,
    rate: f32,
) -> (f32, f32) {
    let half_step = 0.5 * STEP;
    let free_compression =
        compression - (speed + 0.5 * acceleration * half_step) * half_step / radial_alignment;
    let free_speed = speed + acceleration * half_step;
    let response = half_step * inverse_mass;
    let compression_response = 0.5 * half_step * response / radial_alignment;
    let damping = tarmac_hard::DAMPING;
    let feedback = response * (damping + 0.5 * rate * half_step / radial_alignment);
    let load = ((rate * free_compression - damping * free_speed) / (1.0 + feedback)).max(0.0);
    // Include the displacement caused by the solved reaction over the half step.
    (load, free_compression - compression_response * load)
}
