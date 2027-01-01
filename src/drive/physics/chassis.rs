use glam::*;

use super::{
    Car, CockpitInputs, Controls, Impacts, STEP, StagingAnchor, SuspensionContact, TireContact,
    scenery_response::CONTACT_CLEARANCE,
};
use crate::drive::{
    CarSetup,
    body_contact::{BodyContact, solve_body_contact},
    damage::DamageEffects,
    footprint::{Footprint, Profile},
    obstacles::{CarCollider, CarPose, NearbyObstacles},
    powertrain::Powertrain,
    surface_detail::SurfaceDetail,
    suspension::{Axles, GRAVITY, SuspensionForce, Wheel, WheelPose},
    tarmac_hard,
    terrain::{Ground, SurfaceKind, Terrain},
    tire::{self, TireForces},
};

// Standard sea-level air density (kg/m^3).
pub(super) const AIR_DENSITY_KG_M3: f32 = 1.225;
// Reference speed for aero_n_at_150_kmh (520 N total at 150 km/h on the 206 WRC).
pub(super) const DOWNFORCE_REFERENCE_SPEED: f32 = 150.0 / 3.6;

#[derive(Clone, Copy)]
enum StepMode {
    Driving,
    Staged {
        anchor: StagingAnchor,
        relax_tire_scrub: bool,
    },
}

fn constrain_world_yaw(body_rotation: Quat, inertia: Vec3, body_vec: Vec3) -> Vec3 {
    let u_body = body_rotation.conjugate() * Vec3::Y;
    let inv_i_u = u_body / inertia;
    let denom = u_body.dot(inv_i_u);
    if denom > 1e-12 {
        let lambda = -u_body.dot(body_vec) / denom;
        body_vec + inv_i_u * lambda
    } else {
        body_vec
    }
}

struct WheelStep {
    suspension: SuspensionForce,
    ground: Option<Ground>,
    normal: Vec3,
    axle: Vec3,
    j_hub: Vec3,
    omega_q: Vec3,
    m_eff: f32,
    loaded_radius: f32,
    compression: f32,
    normal_speed: f32,
    hub_arm: Vec3,
    arm: Vec3,
    forward: Vec3,
    left: Vec3,
    patch: Option<tire::Patch>,
    footprint: Footprint,
    surface_detail: SurfaceDetail,
}

struct WheelCoupling {
    wheel_before: Wheel,
    suspension: SuspensionForce,
    ground: Option<Ground>,
    j_hub: Vec3,
    omega_q: Vec3,
    m_eff: f32,
    hub_arm: Vec3,
    arm: Vec3,
    forward: Vec3,
    load: f32,
    compression: f32,
    normal_speed: f32,
    tire: TireForces,
    footprint: Footprint,
    surface_detail: SurfaceDetail,
    q_ext: f32,
    centripetal: Vec3,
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
                ground.height + axles.static_ride_height_for(setup.tires),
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
            surface_wetness: 0.0,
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
            last_tangential_q: [0.0; 4],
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
        self.position.y +=
            axles.static_ride_height_for(self.tires) - previous_axles.static_ride_height_for(self.tires);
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

    pub(in crate::drive) fn update_wheel_poses(&mut self, axles: Axles) {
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
        self.step_internal(StepMode::Driving, controls, terrain, obstacles, collider, axles)
    }

    pub fn step_staged(
        &mut self,
        anchor: StagingAnchor,
        controls: Controls,
        terrain: &Terrain,
        obstacles: NearbyObstacles<'_>,
        collider: &CarCollider,
        axles: Axles,
    ) -> bool {
        self.step_internal(
            StepMode::Staged {
                anchor,
                relax_tire_scrub: false,
            },
            controls,
            terrain,
            obstacles,
            collider,
            axles,
        )
    }

    pub fn settle_at_spawn(
        &mut self,
        terrain: &Terrain,
        obstacles: NearbyObstacles<'_>,
        collider: &CarCollider,
        axles: Axles,
    ) {
        const MAX_SETTLE_STEPS: usize = 240;
        const MIN_SETTLE_STEPS: usize = 24;
        const CALM_STEPS_REQUIRED: usize = 12;
        const FINISH_STAGED_STEPS: usize = 8;

        let backup = *self;
        let anchor = StagingAnchor {
            position_xz: self.position.xz(),
            heading: self.heading,
        };
        let reference_y = self.position.y - axles.static_ride_height_for(self.tires);
        let Some(center_ground) = terrain
            .ground(anchor.position_xz, reference_y)
            .or_else(|| terrain.ground(anchor.position_xz, self.position.y))
        else {
            return;
        };

        let yaw_rot = Quat::from_rotation_y(anchor.heading);
        let local_hubs: [Vec3; 4] = std::array::from_fn(|i| {
            let strut = axles.wheels[i];
            strut.hub
                + strut.pose(strut.static_travel, self.steering).offset
                + self.wheel_damage_offset_physics(i)
        });
        let wheel_grounds: [Option<Ground>; 4] = std::array::from_fn(|i| {
            let world_xz = anchor.position_xz + (yaw_rot * local_hubs[i]).xz();
            let g = terrain.ground(world_xz, center_ground.height);
            self.last_ground_normal[i] = g.map_or(center_ground.normal, |hit| hit.normal);
            g
        });

        let (pitch, roll) = if let [Some(g0), Some(g1), Some(g2), Some(g3)] = wheel_grounds {
            let y_front = 0.5 * (g0.height + g1.height);
            let y_rear = 0.5 * (g2.height + g3.height);
            let dz = 0.5 * ((local_hubs[0].z + local_hubs[1].z) - (local_hubs[2].z + local_hubs[3].z));
            let y_left = 0.5 * (g0.height + g2.height);
            let y_right = 0.5 * (g1.height + g3.height);
            let dx = 0.5 * ((local_hubs[0].x + local_hubs[2].x) - (local_hubs[1].x + local_hubs[3].x));
            let p = if dz.abs() > 0.2 {
                -(y_front - y_rear).atan2(dz).clamp(-0.6, 0.6)
            } else {
                let normal = yaw_rot.conjugate() * center_ground.normal;
                normal.z.atan2(normal.y)
            };
            let r = if dx.abs() > 0.2 {
                (y_left - y_right).atan2(dx).clamp(-0.6, 0.6)
            } else {
                let normal = yaw_rot.conjugate() * center_ground.normal;
                -normal.x.asin()
            };
            (p, r)
        } else {
            let normal = yaw_rot.conjugate() * center_ground.normal;
            (normal.z.atan2(normal.y), -normal.x.asin())
        };

        self.pitch = pitch;
        self.roll = roll;
        let rot = self.rotation();
        let mut start_y = f32::NEG_INFINITY;
        for i in 0..4 {
            if let Some(g) = wheel_grounds[i] {
                let radius = axles.wheels[i].static_radius_for(self.tires);
                let required = g.height + radius / g.normal.y.max(0.5) - (rot * local_hubs[i]).y;
                start_y = start_y.max(required);
            }
        }
        if !start_y.is_finite() {
            start_y = center_ground.height + axles.static_ride_height_for(self.tires);
        }
        for local_ub in axles.underbody {
            let world_ub_xz = anchor.position_xz + (rot * local_ub).xz();
            if let Some(g) = terrain.ground(world_ub_xz, center_ground.height) {
                let required = g.height + 0.02 - (rot * local_ub).y;
                start_y = start_y.max(required);
            }
        }

        self.position = vec3(anchor.position_xz.x, start_y, anchor.position_xz.y);
        self.heading = anchor.heading;
        self.velocity = Vec3::ZERO;
        self.angular_speed = Vec3::ZERO;
        for (wheel, strut) in self.wheels.iter_mut().zip(axles.wheels) {
            wheel.travel = strut.static_travel;
            wheel.speed = 0.0;
            wheel.spin_rate = 0.0;
            wheel.contact_deflection = Vec2::ZERO;
            wheel.lateral_shear_m = 0.0;
            wheel.relaxed_slip = Vec2::ZERO;
            wheel.normalized_slip = 0.0;
            wheel.last_tire_force = Vec2::ZERO;
        }
        self.last_tangential_q = [0.0; 4];
        self.surface = center_ground.surface;
        self.update_wheel_poses(axles);

        let mut calm_ticks = 0usize;
        for tick in 0..MAX_SETTLE_STEPS {
            self.step_internal(
                StepMode::Staged {
                    anchor,
                    relax_tire_scrub: true,
                },
                Controls::default(),
                terrain,
                obstacles,
                collider,
                axles,
            );
            let calm = self.velocity.y.abs() < 5e-4
                && self.angular_speed.length() < 5e-4
                && self.wheels.iter().all(|w| w.speed.abs() < 5e-4);
            if calm {
                calm_ticks += 1;
            } else {
                calm_ticks = 0;
            }
            if tick + 1 >= MIN_SETTLE_STEPS && calm_ticks >= CALM_STEPS_REQUIRED {
                break;
            }
        }

        for _ in 0..FINISH_STAGED_STEPS {
            self.step_internal(
                StepMode::Staged {
                    anchor,
                    relax_tire_scrub: false,
                },
                Controls::default(),
                terrain,
                obstacles,
                collider,
                axles,
            );
        }

        if !self.position.is_finite()
            || !self.pitch.is_finite()
            || !self.roll.is_finite()
            || self.wheels.iter().any(|w| !w.travel.is_finite())
        {
            *self = backup;
            return;
        }

        self.velocity = Vec3::ZERO;
        self.angular_speed = Vec3::ZERO;
        for wheel in &mut self.wheels {
            wheel.speed = 0.0;
            wheel.spin_rate = 0.0;
        }
        self.impacts = Impacts::default();
        self.tire_contacts = [TireContact::default(); 4];
        self.update_wheel_poses(axles);
    }

    fn step_internal(
        &mut self,
        mode: StepMode,
        controls: Controls,
        terrain: &Terrain,
        obstacles: NearbyObstacles<'_>,
        collider: &CarCollider,
        axles: Axles,
    ) -> bool {
        let inertia = Vec3::from_array(axles.chassis.inertia_kg_m2);
        let (staged_anchor, relax_tire_scrub) = match mode {
            StepMode::Driving => (None, false),
            StepMode::Staged {
                anchor,
                relax_tire_scrub,
            } => {
                self.position.x = anchor.position_xz.x;
                self.position.z = anchor.position_xz.y;
                self.heading = anchor.heading;
                self.velocity.x = 0.0;
                self.velocity.z = 0.0;
                self.angular_speed =
                    constrain_world_yaw(self.rotation(), inertia, self.angular_speed);
                for wheel in &mut self.wheels {
                    wheel.spin_rate = 0.0;
                }
                (Some(anchor), relax_tire_scrub)
            }
        };
        let previous = *self;
        if controls.lock_wheels && staged_anchor.is_none() {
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
        if !relax_tire_scrub {
            self.update_steering(
                controls,
                if staged_anchor.is_some() {
                    0.0
                } else {
                    ground_speed
                },
                axles.chassis.steering_compliance_scale.unwrap_or(1.0),
            );
        }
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
        if staged_anchor.is_none() {
            // Project the chassis down axis perpendicular to the airflow in still air,
            // scaled by the forward airflow component squared so downforce vanishes in
            // reverse and at 90° drift (and decays as cos²(beta) with sideslip angle).
            let body_forward = body_rotation * Vec3::Z;
            let v_fwd = velocity.dot(body_forward).max(0.0);
            let v_sq = velocity.length_squared();
            let downforce = if v_fwd > 0.0 && v_sq > 1e-8 {
                let perp_dir = (velocity * velocity.dot(up) - up * v_sq) / v_sq;
                perp_dir * (v_fwd * v_fwd / DOWNFORCE_REFERENCE_SPEED.powi(2))
            } else {
                Vec3::ZERO
            };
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

            // Quadratic aerodynamic drag applied at the center of mass (base Cd*A + damage extra).
            let speed_mag = velocity.length();
            let drag_coeff = 0.5 * AIR_DENSITY_KG_M3 * chassis.drag_area_m2()
                + 0.35 * self.damage.aero_drag_extra.max(0.0);
            if drag_coeff > 0.0 && speed_mag > 0.0 {
                force -= velocity * (speed_mag * drag_coeff);
            }
        } else {
            self.aero_loads = [0.0; 2];
        }

        let damper_in_play = self.update_damage_slop();
        let slow_normal_filter = !relax_tire_scrub && self.horizontal_speed() < 1.5;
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
            let damage_rot = self.wheel_damage_rotation(i);
            let jac = strut.jacobian(wheel.travel, self.steering);
            let j_hub = body_rotation * jac.hub;
            let omega_q = body_rotation * (damage_rot * jac.upright_omega);
            let m_eff = (strut.setup.unsprung_mass * j_hub.length_squared()).max(1e-3);
            let hub = self.position
                + body_rotation * (strut.hub + pose.offset + self.wheel_damage_offset_physics(i));
            let rotation = body_rotation * (damage_rot * pose.rotation);
            let axle = rotation * Vec3::X;
            let hub_speed = velocity + omega.cross(hub - center) + j_hub * wheel.speed;
            let ground = terrain.ground(hub.xz(), hub.y - radius);
            let mut step = WheelStep {
                suspension,
                ground,
                normal: Vec3::Y,
                axle,
                j_hub,
                omega_q,
                m_eff,
                loaded_radius: radius,
                compression: 0.0,
                normal_speed: 0.0,
                hub_arm: hub - center,
                arm: hub - center,
                forward: Vec3::ZERO,
                left: Vec3::ZERO,
                patch: None,
                footprint: Footprint::default(),
                surface_detail: SurfaceDetail::NEUTRAL,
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
                step.normal = normal;
                let axial = normal.dot(axle).clamp(-1.0, 1.0);
                let radial = (normal - axle * axial).normalize_or_zero();
                let radial_alignment = radial.dot(normal);
                let distance = (hub.y - ground.height) * normal.y;
                step.normal_speed = hub_speed.dot(normal);
                let mut load = 0.0;
                let mut loaded_compression = 0.0;
                if distance > 0.0 && radial_alignment > 0.1 {
                    let raw_compression = radius - distance / radial_alignment;
                    if raw_compression > 0.0 {
                        step.compression = raw_compression.min(radius);
                        let carcass =
                            tarmac_hard::Carcass::for_tires(self.tires, strut.tire_reference_load);
                        let rate = carcass.vertical_rate(tarmac_hard::IDEAL_PRESSURE);
                        let damping = carcass.vertical_damping();
                        // Implicit midpoint normal reaction coupled through the 3D suspension Jacobian.
                        let j_n = j_hub.dot(normal);
                        let loaded_r_est = (radius - step.compression).max(0.05 * radius);
                        let d_patch_est = -radial * loaded_r_est;
                        let alpha_load = (j_hub + omega_q.cross(d_patch_est)).dot(normal);
                        let f_hyd_est = if wheel.speed > 0.0 {
                            let damped = strut.hydraulic_stop_speed_with_mass(
                                wheel.travel,
                                wheel.speed,
                                m_eff,
                                STEP,
                            );
                            m_eff * (wheel.speed - damped) / STEP
                        } else {
                            0.0
                        };
                        let normal_acceleration = -GRAVITY * normal.y
                            + (self.last_tangential_q[i] - step.suspension.total - f_hyd_est) * j_n
                                / m_eff;
                        let inverse_normal_mass = (j_n * alpha_load).max(0.0) / m_eff;
                        (load, loaded_compression) = midpoint_tire_reaction_with_damping(
                            step.compression,
                            step.normal_speed,
                            normal_acceleration,
                            inverse_normal_mass,
                            radial_alignment,
                            rate,
                            damping,
                        );
                        // Smoothly attenuate normal load as the hub nears the ground so a deeply
                        // buried wheel cannot produce a discontinuous spike before hitting zero.
                        let fade_t = (distance / (0.20 * radius)).clamp(0.0, 1.0);
                        let hub_fade = fade_t * fade_t * (3.0 - 2.0 * fade_t);
                        load *= hub_fade;
                        loaded_compression = loaded_compression.clamp(0.0, radius);
                    }
                }
                if load > 0.0 {
                    let loaded_radius = (radius - step.compression).max(0.05 * radius);
                    step.loaded_radius = loaded_radius;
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
                    let patch_velocity = velocity
                        + omega.cross(step.arm)
                        + (j_hub + omega_q.cross(step.arm - step.hub_arm)) * wheel.speed;
                    let (detail_center, detail_along, detail_across) = if step.footprint.length_m > 0.0 {
                        (
                            center + step.arm,
                            step.forward * (0.5 * step.footprint.length_m),
                            step.left * (0.5 * step.footprint.width_m),
                        )
                    } else {
                        (center + step.arm, step.forward * 0.08, step.left * 0.08)
                    };
                    let surface_detail = terrain.sample_surface_detail(
                        detail_center,
                        detail_along,
                        detail_across,
                        patch_velocity,
                        SurfaceKind::from_id(ground.surface),
                        self.surface_wetness,
                        self.tires,
                    );
                    step.surface_detail = surface_detail;
                    let speed = vec2(
                        patch_velocity.dot(step.forward),
                        patch_velocity.dot(step.left),
                    );
                    step.patch = Some(tire::Patch {
                        surface: tire::Surface::from_id_wet(
                            ground.surface,
                            self.tires,
                            self.surface_wetness,
                        )
                        .with_modulation(surface_detail.modulation())
                        .scaled_grip(self.damage.tire_grip_scale),
                        speed,
                        chassis_response: vec2(
                            chassis.inverse_mass_at(body_rotation, step.arm, step.forward),
                            chassis.inverse_mass_at(body_rotation, step.arm, step.left),
                        ) * STEP
                            * (1.0 - speed.length().min(2.0) / 2.0),
                        load,
                        reference_load: strut.tire_reference_load,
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
            if relax_tire_scrub {
                wheel.contact_deflection = Vec2::ZERO;
                wheel.lateral_shear_m = 0.0;
                continue;
            }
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
        let rotation_steps = match mode {
            StepMode::Driving => {
                let prev_gear = self.powertrain.selected_gear;
                let rotation_steps = self.powertrain.step(
                    controls,
                    speed,
                    ground_speed,
                    wheels.map(|wheel| wheel.spin_rate),
                    &self.damage,
                    |i, rotation| {
                        if let Some(patch) = wheel_steps[i].patch {
                            let mut wheel = wheels[i];
                            patch.solve_footprint_wet(
                                &mut wheel,
                                rotation,
                                &wheel_steps[i].footprint,
                                self.tires,
                                self.surface_wetness,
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
                self.cockpit.brake +=
                    (controls.brake.clamp(0.0, 1.0) - self.cockpit.brake) * pedal_alpha;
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
                rotation_steps
            }
            StepMode::Staged {
                relax_tire_scrub, ..
            } => {
                if !relax_tire_scrub {
                    let pedal_alpha = 1.0 - (-STEP / 0.035).exp();
                    self.cockpit.throttle +=
                        (controls.accelerate.clamp(0.0, 1.0) - self.cockpit.throttle) * pedal_alpha;
                    self.cockpit.brake +=
                        (controls.brake.clamp(0.0, 1.0) - self.cockpit.brake) * pedal_alpha;
                    let clutch_target = (1.0 - self.powertrain.clutch).clamp(0.0, 1.0);
                    self.cockpit.clutch += (clutch_target - self.cockpit.clutch) * pedal_alpha;
                    let hb_alpha = 1.0 - (-STEP / 0.050).exp();
                    self.cockpit.handbrake +=
                        (f32::from(controls.handbrake) - self.cockpit.handbrake) * hb_alpha;
                    self.cockpit.shifter *= (-STEP / 0.13).exp();
                    if self.cockpit.shifter.abs() < 1e-3 {
                        self.cockpit.shifter = 0.0;
                    }
                    self.powertrain.set_service_brake_pedal(controls.brake);
                }
                std::array::from_fn(|_| tire::WheelRotation::locked())
            }
        };

        let mut over_terrain = ground_under_body.is_some();
        let mut strongest_load = 0.0;
        let mut couplings: [Option<WheelCoupling>; 4] = [const { None }; 4];
        for (i, (step, rotation_step)) in wheel_steps.into_iter().zip(rotation_steps).enumerate() {
            let strut = axles.wheels[i];
            let wheel = &mut self.wheels[i];
            let WheelStep {
                suspension,
                ground,
                normal,
                axle,
                j_hub,
                omega_q,
                m_eff,
                loaded_radius,
                compression,
                normal_speed,
                hub_arm,
                arm,
                forward,
                left,
                patch,
                footprint,
                surface_detail,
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
                tire = patch.solve_footprint_wet(
                    wheel,
                    &rotation_step,
                    &footprint,
                    self.tires,
                    self.surface_wetness,
                );
                tire_force = normal * load + forward * tire.force.x + left * tire.force.y;
                torque += normal * tire.aligning_moment;
                if i < 2 {
                    let (pivot, axis) = strut.steering_axis(wheel.travel, self.steering);
                    let lever = arm - body_rotation * (pivot - axles.center_of_mass);
                    let micro_speed_gain = (patch.speed.length() / 10.0).clamp(0.0, 1.0);
                    let micro_load_gain = (load / 3500.0).clamp(0.0, 1.5);
                    self.steering_road_torque += (body_rotation * axis)
                        .dot(lever.cross(tire_force) + normal * tire.aligning_moment)
                        + surface_detail.lateral_micro_bias
                            * 7.5
                            * micro_speed_gain
                            * micro_load_gain;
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
            let q_ext = if patch.is_some() {
                let d_patch = arm - hub_arm;
                let m_patch = d_patch.cross(tire_force) + normal * tire.aligning_moment;
                let m_upright = match rotation_step.caliper_reaction_torque(
                    tire.force.x * loaded_radius,
                    tire.rolling_torque,
                ) {
                    Some(tau) => m_patch - axle * m_patch.dot(axle) + axle * tau,
                    None => m_patch,
                };
                let q_total = (tire_force + wheel_weight).dot(j_hub) + m_upright.dot(omega_q);
                let m_norm = d_patch.cross(normal);
                let m_norm_perp = m_norm - axle * m_norm.dot(axle);
                let q_normal = load * (normal.dot(j_hub) + m_norm_perp.dot(omega_q));
                self.last_tangential_q[i] = q_total - q_normal - wheel_weight.dot(j_hub);
                q_total
            } else {
                self.last_tangential_q[i] = 0.0;
                wheel_weight.dot(j_hub)
            };
            let wheel_before = *wheel;
            // Only the road force acts at the contact patch. Wheel weight
            // and the reaction to relative wheel acceleration act at the hub.
            force += tire_force + wheel_weight;
            torque += arm.cross(tire_force) + hub_arm.cross(wheel_weight);
            wheel.spin = (wheel.spin + wheel.spin_rate * STEP).rem_euclid(std::f32::consts::TAU);
            couplings[i] = Some(WheelCoupling {
                wheel_before,
                suspension,
                ground,
                j_hub,
                omega_q,
                m_eff,
                hub_arm,
                arm,
                forward,
                load,
                compression,
                normal_speed,
                tire,
                footprint,
                surface_detail,
                q_ext,
                centripetal: omega.cross(omega.cross(hub_arm)),
            });
        }
        if staged_anchor.is_none() {
            self.powertrain
                .finish(self.wheels.map(|wheel| wheel.spin_rate), &self.damage);
        }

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
                        let shock =
                            load * STEP * chassis.inverse_mass(body_rotation, ground.normal).length();
                        let energy_j = 0.5 * chassis.mass_kg * shock * shock;
                        self.impacts.ground.record_with_energy(
                            shock,
                            energy_j,
                            local.x,
                            point.with_y(ground.height),
                            ground.normal,
                        );
                    }
                    let reaction = ground.normal * load;
                    force += reaction;
                    torque += arm.cross(reaction);
                }
            }
        }

        // Fixed-point coupling between the 6-DOF chassis (total mass_kg, total inertia_kg_m2)
        // and the 4 relative wheel coordinates, including anchor entrainment acceleration.
        let force_ext = force;
        let torque_ext = torque;
        let gyro_torque = self.angular_speed.cross(inertia * self.angular_speed);
        let mut acceleration = if staged_anchor.is_some() {
            vec3(0.0, force_ext.y / chassis.mass_kg, 0.0)
        } else {
            force_ext / chassis.mass_kg
        };
        let mut world_alpha = Vec3::ZERO;
        let mut wheel_results = [(0.0_f32, 0.0_f32, 0.0_f32, 0.0_f32); 4];
        for _ in 0..8 {
            let mut wheel_reaction_force = Vec3::ZERO;
            let mut wheel_reaction_torque = Vec3::ZERO;
            for (i, coupling) in couplings.iter().enumerate() {
                let c = coupling.as_ref().unwrap();
                let strut = axles.wheels[i];
                let a_anchor = acceleration + world_alpha.cross(c.hub_arm) + c.centripetal;
                let q_net = c.q_ext
                    - strut.setup.unsprung_mass * a_anchor.dot(c.j_hub)
                    - c.suspension.total;
                let free_speed = c.wheel_before.speed + q_net / c.m_eff * STEP;
                let damped_speed = strut.hydraulic_stop_speed_with_mass(
                    c.wheel_before.travel,
                    free_speed,
                    c.m_eff,
                    STEP,
                );
                let hydraulic_force = c.m_eff * (free_speed - damped_speed) / STEP;
                let next_travel = (c.wheel_before.travel + damped_speed * STEP)
                    .clamp(-strut.setup.droop, strut.setup.bump);
                let next_speed = (next_travel - c.wheel_before.travel) / STEP;
                let stop_force = c.m_eff * (damped_speed - next_speed) / STEP;
                let wheel_accel = (next_speed - c.wheel_before.speed) / STEP;
                wheel_reaction_force -= c.j_hub * (strut.setup.unsprung_mass * wheel_accel);
                wheel_reaction_torque -= c
                    .hub_arm
                    .cross((acceleration + c.j_hub * wheel_accel) * strut.setup.unsprung_mass);
                wheel_results[i] = (next_travel, next_speed, hydraulic_force, stop_force);
            }
            let mut next_acc = (force_ext + wheel_reaction_force) / chassis.mass_kg;
            let total_torque = torque_ext + wheel_reaction_torque;
            let body_torque = body_rotation.conjugate() * total_torque;
            let raw_body_alpha = (body_torque - gyro_torque) / inertia;
            let body_alpha = if staged_anchor.is_some() {
                next_acc.x = 0.0;
                next_acc.z = 0.0;
                constrain_world_yaw(body_rotation, inertia, raw_body_alpha)
            } else {
                raw_body_alpha
            };
            let next_alpha = body_rotation * body_alpha;
            let converged = (next_acc - acceleration).length_squared() < 1e-10
                && (next_alpha - world_alpha).length_squared() < 1e-10;
            acceleration = next_acc;
            world_alpha = next_alpha;
            torque = total_torque;
            if converged {
                break;
            }
        }
        for (i, coupling) in couplings.into_iter().enumerate() {
            let c = coupling.unwrap();
            let strut = axles.wheels[i];
            let (next_travel, next_speed, hydraulic_force, stop_force) = wheel_results[i];
            self.wheels[i].travel = next_travel;
            self.wheels[i].speed = next_speed;
            let bump_stop_force = c.suspension.bump_stop + hydraulic_force;
            self.suspension_contacts[i] = SuspensionContact {
                ground: c.ground,
                patch_position: center + c.arm,
                patch_velocity: velocity
                    + omega.cross(c.arm)
                    + (c.j_hub + c.omega_q.cross(c.arm - c.hub_arm)) * c.wheel_before.speed,
                patch_forward: c.forward,
                tire_load: c.load,
                tire_compression: c.compression,
                tire_normal_speed: c.normal_speed,
                spring_force: c.suspension.spring,
                damper_force: c.suspension.damper,
                anti_roll_force: c.suspension.anti_roll,
                anti_roll_link_force: anti_roll[i / 2].link_force[i % 2],
                alignment: strut.alignment(c.wheel_before, self.steering),
                damper_compression: c.suspension.compression,
                damper_speed: c.suspension.speed,
                damper_shaft_force: c.suspension.damper_shaft_force,
                bump_stop_force,
                top_out_force: -c.suspension.top_out,
                hard_limit_force: stop_force,
                stop_force: bump_stop_force - c.suspension.top_out + stop_force,
                tire: c.tire,
                footprint: c.footprint,
                surface_detail: c.surface_detail,
            };
        }
        self.ackermann_percent = axles.ackermann_percent([
            self.suspension_contacts[0].alignment.steer_deg,
            self.suspension_contacts[1].alignment.steer_deg,
        ]);
        self.velocity += acceleration * STEP;
        let body_torque = body_rotation.conjugate() * torque;
        let angular_acceleration = |spin: Vec3| {
            let raw = (body_torque - spin.cross(inertia * spin)) / inertia;
            if staged_anchor.is_some() {
                constrain_world_yaw(body_rotation, inertia, raw)
            } else {
                raw
            }
        };
        let mut mid_spin =
            self.angular_speed + angular_acceleration(self.angular_speed) * (0.5 * STEP);
        self.angular_speed += angular_acceleration(mid_spin) * STEP;
        if staged_anchor.is_some() {
            mid_spin = constrain_world_yaw(body_rotation, inertia, mid_spin);
            self.angular_speed = constrain_world_yaw(body_rotation, inertia, self.angular_speed);
        }
        // Angular speed is expressed in the body frame. Compose the rotation
        // there so a contact torque still acts in the right direction upside down.
        let pre_rotation = body_rotation * Quat::from_scaled_axis(mid_spin * STEP);
        let pre_shift = body_rotation * axles.center_of_mass - pre_rotation * axles.center_of_mass;
        self.scenery_hits = 0;
        let mut linear_travel = self.velocity * STEP + pre_shift;
        if staged_anchor.is_some() {
            linear_travel.x = 0.0;
            linear_travel.z = 0.0;
        }
        let first_hit_fraction = self.move_against_obstacles(
            obstacles,
            collider,
            previous.pose(),
            linear_travel,
            axles,
        );
        self.update_wheel_poses(axles);
        let new_rotation = if let Some(hit_frac) = first_hit_fraction {
            let post_rot = body_rotation
                * Quat::from_scaled_axis(
                    mid_spin * (hit_frac * STEP) + self.angular_speed * ((1.0 - hit_frac) * STEP),
                );
            let post_shift = (body_rotation * axles.center_of_mass
                - post_rot * axles.center_of_mass)
                - pre_shift;
            let candidate_pos = if post_shift.length_squared() > 1e-12
                && !obstacles.overlaps(
                    collider,
                    CarPose {
                        position: self.position + post_shift,
                        rotation: post_rot,
                        wheels: self.wheel_poses,
                    },
                ) {
                self.position + post_shift
            } else {
                self.position
            };
            let post_overlaps = obstacles.overlaps(
                collider,
                CarPose {
                    position: candidate_pos,
                    rotation: post_rot,
                    wheels: self.wheel_poses,
                },
            );
            if !post_overlaps {
                self.position = candidate_pos;
                post_rot
            } else {
                let impact_rot =
                    body_rotation * Quat::from_scaled_axis(mid_spin * (hit_frac * STEP));
                let impact_shift = (body_rotation * axles.center_of_mass
                    - impact_rot * axles.center_of_mass)
                    - pre_shift;
                if impact_shift.length_squared() > 1e-12
                    && !obstacles.overlaps(
                        collider,
                        CarPose {
                            position: self.position + impact_shift,
                            rotation: impact_rot,
                            wheels: self.wheel_poses,
                        },
                    )
                {
                    self.position += impact_shift;
                }
                impact_rot
            }
        } else {
            pre_rotation
        };
        self.set_rotation(new_rotation);

        self.scenery_blocked_pose = obstacles.overlaps(collider, self.pose());
        let stuck = self.scenery_blocked_pose && obstacles.overlaps(collider, previous.pose());
        if self.scenery_blocked_pose {
            if stuck {
                if !self.depenetrate_from_obstacles(obstacles, collider, true) {
                    // Advance as far as the obstacle allows. The collision impulse and
                    // spring velocities remain available on the next physics tick.
                    self.limit_pose_against_obstacles(previous, obstacles, collider, axles);
                } else {
                    self.scenery_blocked_pose = false;
                }
            } else {
                self.scenery_blocked_pose =
                    self.limit_pose_against_obstacles(previous, obstacles, collider, axles);
            }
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
        if let Some(anchor) = staged_anchor {
            self.position.x = anchor.position_xz.x;
            self.position.z = anchor.position_xz.y;
            self.heading = anchor.heading;
            self.velocity.x = 0.0;
            self.velocity.z = 0.0;
            self.angular_speed = constrain_world_yaw(self.rotation(), inertia, self.angular_speed);
            self.update_wheel_poses(axles);
            self.impacts = Impacts::default();
            self.tire_contacts = [TireContact::default(); 4];
        }
        over_terrain || self.body_contact.penetration > 0.0
    }

    pub(in crate::drive) fn populate_replay_contacts(
        &mut self,
        previous_pose: CarPose,
        terrain: &Terrain,
        axles: Axles,
    ) {
        let body_rot = self.rotation();
        let center = self.position + body_rot * axles.center_of_mass;
        let delta_rot = body_rot * previous_pose.rotation.conjugate();
        let (axis, raw_angle) = delta_rot.to_axis_angle();
        let angle = if raw_angle > std::f32::consts::PI {
            raw_angle - std::f32::consts::TAU
        } else {
            raw_angle
        };
        let omega = if angle.abs() > 1e-5 && axis.is_finite() {
            axis * (angle / STEP)
        } else {
            Vec3::ZERO
        };

        for i in 0..4 {
            self.suspension_contacts[i] = SuspensionContact::default();
            self.tire_contacts[i] = TireContact::default();
            let strut = axles.wheels[i];
            let wheel_pose = self.wheel_poses[i];
            let hub = self.position + body_rot * (strut.hub + wheel_pose.offset);
            let wheel_rot = body_rot * wheel_pose.rotation;
            let axle = wheel_rot * Vec3::X;
            let radius = strut.free_radius;
            let Some(ground) = terrain.ground(hub.xz(), hub.y - radius) else {
                continue;
            };
            let normal = ground.normal;
            let axial = normal.dot(axle).clamp(-1.0, 1.0);
            let radial = (normal - axle * axial).normalize_or_zero();
            let radial_alignment = radial.dot(normal);
            if radial_alignment <= 0.1 {
                continue;
            }
            let distance = (hub.y - ground.height) * normal.y;
            let raw_gap = distance / radial_alignment - radius;
            if raw_gap > 0.035 {
                continue;
            }
            let compression = (-raw_gap).clamp(0.0, radius);
            let loaded_radius = (radius - compression).max(0.05 * radius);
            let left = (axle - normal * axial).normalize_or_zero();
            let patch_forward = left.cross(normal).normalize_or_zero();
            let patch_position = (hub - radial * loaded_radius).with_y(ground.height);
            let patch_velocity = self.velocity + omega.cross(patch_position - center);
            let tread_speed = self.wheels[i].spin_rate * loaded_radius;
            let travel = patch_velocity.reject_from_normalized(normal);
            let v_long = travel.dot(patch_forward);
            let v_lat = travel.dot(left);
            let slip_speed = (tread_speed - v_long).hypot(v_lat);
            let static_share = if i < 2 {
                axles.chassis.front_weight_share * 0.5
            } else {
                (1.0 - axles.chassis.front_weight_share) * 0.5
            };
            let static_load = axles.chassis.mass_kg * GRAVITY * static_share;
            let load_scale = if compression > 0.0 {
                (0.65 + (compression / 0.025) * 0.55).clamp(0.65, 1.8)
            } else {
                (1.0 - raw_gap / 0.035).clamp(0.25, 0.65)
            };
            let tire_load = static_load * load_scale;
            let mut tire = TireForces::default();
            tire.tread_speed = tread_speed;
            let mut footprint = Footprint::default();
            footprint.width_m = axles.wheel_widths[i];
            self.suspension_contacts[i] = SuspensionContact {
                ground: Some(ground),
                patch_position,
                patch_velocity,
                patch_forward,
                tire_load,
                tire_compression: compression,
                tire,
                footprint,
                ..SuspensionContact::default()
            };
            self.tire_contacts[i] = TireContact {
                slip_speed,
                rolling_speed: v_long.abs() * (tire_load / 1_800.0).min(1.0),
                surface: ground.surface,
            };
        }
    }
}

#[cfg(test)]
pub(super) fn midpoint_tire_reaction(
    compression: f32,
    speed: f32,
    acceleration: f32,
    inverse_mass: f32,
    radial_alignment: f32,
    rate: f32,
) -> (f32, f32) {
    midpoint_tire_reaction_with_damping(
        compression,
        speed,
        acceleration,
        inverse_mass,
        radial_alignment,
        rate,
        tarmac_hard::DAMPING,
    )
}

pub(super) fn midpoint_tire_reaction_with_damping(
    compression: f32,
    speed: f32,
    acceleration: f32,
    inverse_mass: f32,
    radial_alignment: f32,
    rate: f32,
    damping: f32,
) -> (f32, f32) {
    let half_step = 0.5 * STEP;
    let free_compression =
        compression - (speed + 0.5 * acceleration * half_step) * half_step / radial_alignment;
    let free_speed = speed + acceleration * half_step;
    let response = half_step * inverse_mass;
    let compression_response = 0.5 * half_step * response / radial_alignment;
    let feedback = response * (damping + 0.5 * rate * half_step / radial_alignment);
    let load = ((rate * free_compression - damping * free_speed) / (1.0 + feedback)).max(0.0);
    // Include the displacement caused by the solved reaction over the half step.
    (load, free_compression - compression_response * load)
}
