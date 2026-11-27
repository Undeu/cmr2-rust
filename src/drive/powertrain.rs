use super::{
    CarSetup,
    engine::{Engine, EngineSpec, RPM_PER_RADIAN},
    physics::{Controls, STEP},
    tarmac_hard,
    tire::WheelRotation,
};

// FIA A-5604 03/02 VO, p. 2, first dog gearset. Reverse has an idler.
const GEARS: [f32; 6] = [
    36.0 / 12.0,
    30.0 / 14.0,
    29.0 / 18.0,
    25.0 / 19.0,
    19.0 / 17.0,
    24.0 / 25.0,
];
const REVERSE: f32 = -34.0 / 12.0;
// 03/02 VO p. 1 optional primary pair, 02/01 WR pp. 15, 20 bevel and final drives.
const PRIMARY: f32 = (21.0 / 24.0) * (18.0 / 19.0);
const FINAL_DRIVE: f32 = (46.0 / 14.0) * (26.0 / 16.0);

// Estimated gravel calibration. The four differential outputs are expressed
// at wheel speed and include the reflected inertia of the final drives/shafts.
const INPUT_INERTIA: f32 = 0.032;
const OUTPUT_INERTIA: [f32; 4] = [0.32, 0.32, 0.37, 0.37];
const SHAFT_RATE: f32 = 8_000.0; // N·m/rad
const SHAFT_DAMPING: f32 = 38.0; // N·m·s/rad
const CLUTCH_CAPACITY: f32 = 690.0;
const CLUTCH_AMBIENT: f32 = 26.0;
const CLUTCH_HEAT_CAPACITY: f32 = 1_800.0; // J/K, lumped plates and adjacent mass
const SHIFT_TIME: f32 = 14.0 * STEP;
const SHIFT_REENGAGE: f32 = 6.0 * STEP;
const LAUNCH_RPM: f32 = 4_200.0;
const LAUNCH_RELEASE_TICKS: u8 = 30;
const LAUNCH_IDLE_CLUTCH: f32 = 0.07;
// Pedal travel, upshift RPM in the current gear, downshift RPM in the lower gear.
const AUTO_SHIFT_POINTS: [(f32, f32, f32); 4] = [
    (0.0, 3_000.0, 2_300.0),
    (0.2, 3_500.0, 2_900.0),
    (0.5, 5_000.0, 3_800.0),
    (1.0, 7_100.0, 4_700.0),
];
const SERVICE_BRAKE_GAIN: f32 = 6.58; // Equivalent wheel torque per kg and meter of radius.
const HANDBRAKE_TORQUE: f32 = 1_200.0;

const AWD: [f32; 4] = [0.25; 4];
const FWD: [f32; 4] = [0.5, 0.5, 0.0, 0.0];
const RWD: [f32; 4] = [0.0, 0.0, 0.5, 0.5];
const CENTRE: [f32; 4] = [0.5, 0.5, -0.5, -0.5];
const FRONT: [f32; 4] = [1.0, -1.0, 0.0, 0.0];
const REAR: [f32; 4] = [0.0, 0.0, 1.0, -1.0];

#[derive(Clone, Copy, PartialEq, Eq, serde::Deserialize)]
#[serde(rename_all = "lowercase")]
pub(super) enum DriveLayout {
    Awd,
    Rwd,
    Fwd,
}

#[derive(Clone, Copy, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct TransmissionSpec {
    pub layout: DriveLayout,
    pub gears: [f32; 6],
    pub gear_count: i8,
    pub reverse_ratio: f32,
    pub primary_ratio: f32,
    pub final_drive: f32,
    pub clutch_capacity_nm: f32,
    // Differential preload, power ramp and coast ramp, for each axle.
    pub differential: [[f32; 3]; 2],
}

impl Default for TransmissionSpec {
    fn default() -> Self {
        Self {
            layout: DriveLayout::Awd,
            gears: GEARS,
            gear_count: 6,
            reverse_ratio: REVERSE,
            primary_ratio: PRIMARY,
            final_drive: FINAL_DRIVE,
            clutch_capacity_nm: CLUTCH_CAPACITY,
            // Gravel power ramps calibrated from the 206's split-load exits.
            differential: [[24.0, 0.22, 0.035], [41.0, 0.28, 0.06]],
        }
    }
}

impl TransmissionSpec {
    fn reduction(self, gear: i8) -> f32 {
        let ratio = match gear {
            -1 => self.reverse_ratio,
            0 => 0.0,
            _ => self.gears[gear as usize - 1],
        };
        ratio * self.primary_ratio * self.final_drive
    }
}

#[derive(Clone, Copy)]
pub(super) struct Powertrain {
    pub engine: Engine,
    pub input_spin: f32,
    pub output_spin: [f32; 4],
    pub shaft_twist: [f32; 4],
    pub shaft_torque: [f32; 4],
    pub diff_torque: [f32; 3],
    pub clutch: f32,
    pub clutch_torque: f32,
    pub clutch_temperature: f32,
    pub centre_pressure: f32,
    pub rear_connected: bool,
    pub selected_gear: i8,
    spec: TransmissionSpec,
    service_brake_torque_nm: f32,
    wheel_inertia: [f32; 2],
    final_drive_scale: f32,
    front_power_share: f32,
    brake_shares: [f32; 4],
    brake_scale: f32,
    shift_remaining: f32,
    reconnect_remaining: f32,
    neutral_until: f32,
    blip: bool,
    launch_release_ticks: u8,
}

impl Default for Powertrain {
    fn default() -> Self {
        Self::new(CarSetup::default())
    }
}

impl Powertrain {
    pub fn new(setup: CarSetup) -> Self {
        Self::with_specs(
            setup,
            EngineSpec::default(),
            TransmissionSpec::default(),
            SERVICE_BRAKE_GAIN * super::suspension::MASS * tarmac_hard::RADIUS,
            None,
            tarmac_hard::INERTIA,
        )
    }

    pub fn with_specs(
        setup: CarSetup,
        engine: EngineSpec,
        spec: TransmissionSpec,
        service_brake_torque_nm: f32,
        front_brake_share: Option<f32>,
        wheel_inertia: [f32; 2],
    ) -> Self {
        let front_brake_percent = setup.front_brake_percent();
        let front_brake = front_brake_percent as f32 / 200.0;
        let rear_brake = (100 - front_brake_percent) as f32 / 200.0;
        let (front_brake, rear_brake) =
            front_brake_share.map_or((front_brake, rear_brake), |share| {
                let share = setup.sdk_brake_share(share);
                (share * 0.5, (1.0 - share) * 0.5)
            });
        Self {
            engine: Engine::new(engine),
            input_spin: 0.0,
            output_spin: [0.0; 4],
            shaft_twist: [0.0; 4],
            shaft_torque: [0.0; 4],
            diff_torque: [0.0; 3],
            clutch: 0.0,
            clutch_torque: 0.0,
            clutch_temperature: CLUTCH_AMBIENT,
            centre_pressure: 0.0,
            rear_connected: true,
            selected_gear: 1,
            spec,
            service_brake_torque_nm,
            wheel_inertia,
            final_drive_scale: setup.final_drive_scale(front_brake_share.is_some()),
            front_power_share: setup.front_power_percent() as f32 / 100.0,
            brake_shares: [front_brake, front_brake, rear_brake, rear_brake],
            brake_scale: setup.brake_scale(front_brake_share.is_some()),
            shift_remaining: 0.0,
            reconnect_remaining: 0.0,
            neutral_until: 0.0,
            blip: false,
            launch_release_ticks: 0,
        }
    }
    fn reduction(&self, gear: i8) -> f32 {
        self.spec.reduction(gear) * self.final_drive_scale
    }

    pub fn front_setup_shares(&self) -> [f32; 2] {
        [self.carrier_weights()[0] * 2.0, self.brake_shares[0] * 2.0]
    }

    fn carrier_weights(&self) -> [f32; 4] {
        match self.spec.layout {
            DriveLayout::Rwd => return RWD,
            DriveLayout::Fwd => return FWD,
            DriveLayout::Awd => {}
        }
        if self.rear_connected {
            let front = self.front_power_share * 0.5;
            let rear = (1.0 - self.front_power_share) * 0.5;
            [front, front, rear, rear]
        } else {
            FWD
        }
    }

    pub fn gear(self) -> i8 {
        if self.shift_remaining > self.neutral_until {
            0
        } else {
            self.selected_gear
        }
    }

    pub fn is_shifting(self) -> bool {
        self.shift_remaining > 0.0
    }

    fn launch_rpm(&self) -> f32 {
        LAUNCH_RPM * self.engine.spec.redline_rpm / super::engine::REDLINE_RPM
    }

    pub fn stage_start(&mut self, throttle: f32) {
        self.engine.step(throttle, false, Some(self.launch_rpm()));
    }

    pub fn holding_launch_rpm(&self, throttle: f32) -> bool {
        throttle > 0.0
            && (self.engine.rpm() - self.launch_rpm()).abs() <= 1.0
            && self.engine.torque >= -0.01
    }

    pub fn release_start(&mut self) {
        self.launch_release_ticks = LAUNCH_RELEASE_TICKS;
    }

    #[cfg(test)]
    pub fn set_rolling(&mut self, wheel_spin: [f32; 4]) {
        self.output_spin = wheel_spin;
        let spin = dot(self.carrier_weights(), wheel_spin);
        let gear = (1..=self.spec.gear_count)
            .find(|&gear| spin * self.reduction(gear) * RPM_PER_RADIAN < 7_100.0)
            .unwrap_or(self.spec.gear_count);
        self.selected_gear = gear;
        self.input_spin = spin * self.reduction(gear);
        self.engine.spin = self
            .input_spin
            .max(self.engine.spec.idle_rpm / RPM_PER_RADIAN);
        self.clutch = engage_while_rolling(self.input_spin * RPM_PER_RADIAN);
    }

    pub fn step(
        &mut self,
        controls: Controls,
        forward_speed: f32,
        vehicle_speed: f32,
        wheel_spin: [f32; 4],
        mut wheel_response: impl FnMut(usize, &WheelRotation) -> f32,
    ) -> [WheelRotation; 4] {
        self.shift_remaining = (self.shift_remaining - STEP).max(0.0);
        let awd = self.spec.layout == DriveLayout::Awd;
        if awd && controls.handbrake {
            self.rear_connected = false;
            self.reconnect_remaining = 0.18;
        } else if !self.rear_connected {
            self.reconnect_remaining = (self.reconnect_remaining - STEP).max(0.0);
            let axle_slip = dot(CENTRE, self.output_spin).abs();
            // Let the unloaded hydraulic rear connection synchronize before
            // restoring four-wheel drive. A timeout still permits an exit
            // under power when the two axles are on very different surfaces.
            self.rear_connected = axle_slip < 5.0 || self.reconnect_remaining == 0.0;
            if self.rear_connected && axle_slip >= 5.0 {
                self.clutch = self.clutch.min(0.25);
            }
        }
        // The carrier speed and the torque distribution use the same weights.
        let carrier = self.carrier_weights();
        let carrier_spin = dot(carrier, self.output_spin);
        let slow = forward_speed.abs() <= 0.30
            && vehicle_speed < 0.8
            && dot(AWD, wheel_spin.map(f32::abs)) < 8.0;
        let wants_reverse =
            controls.brake > 0.0 && controls.accelerate <= 0.0 && !controls.handbrake;
        let wants_forward = controls.accelerate > 0.0;
        if slow && wants_reverse && self.selected_gear > 0 {
            self.shift_to(-1, false, 8.0 * STEP, 4.0 * STEP);
        } else if slow && wants_forward && self.selected_gear < 0 {
            self.shift_to(1, false, 8.0 * STEP, 4.0 * STEP);
        } else if !self.is_shifting() && self.selected_gear > 0 {
            self.select_forward_gear(controls, carrier_spin);
        }

        let reverse = self.selected_gear < 0;
        let throttle = if reverse {
            if wants_reverse && forward_speed < 0.30 {
                controls.brake
            } else {
                0.0
            }
        } else {
            controls.accelerate
        };
        let pedal = if reverse {
            if wants_reverse && forward_speed < 0.30 && self.gear() != 0 {
                0.0
            } else {
                controls.brake.max(controls.accelerate)
            }
        } else {
            controls.brake
        };
        // Give the first part of the pedal enough travel for braking in a bend.
        let brake_demand = pedal * (0.45 + 0.55 * pedal);
        let brakes = self
            .brake_shares
            .map(|share| share * brake_demand * self.service_brake_torque_nm * self.brake_scale);
        let brakes: [f32; 4] = std::array::from_fn(|i| {
            brakes[i]
                + if i >= 2 && controls.handbrake {
                    HANDBRAKE_TORQUE
                } else {
                    0.0
                }
        });

        let ratio = self.reduction(self.gear());
        let coupled_rpm = carrier_spin * ratio * RPM_PER_RADIAN;
        let slip_rpm = 1_450.0 + 1_650.0 * throttle;
        let takeoff = throttle * ((self.engine.rpm() - slip_rpm + 630.0) / 950.0).clamp(0.0, 1.0);
        let releasing_launch = self.launch_release_ticks > 0 && self.gear() == 1;
        // At green, let the clutch bite even if the engine has fallen back to idle.
        let launch_bite = if releasing_launch && pedal == 0.0 && !controls.handbrake {
            LAUNCH_IDLE_CLUTCH
        } else {
            0.0
        };
        let desired_clutch =
            if ratio == 0.0 || (self.spec.layout == DriveLayout::Rwd && controls.handbrake) {
                0.0
            } else {
                engage_while_rolling(coupled_rpm)
                    .max(takeoff)
                    .max(launch_bite)
            };
        let clutch_rate = if desired_clutch < self.clutch {
            36.0
        } else if releasing_launch {
            4.0
        } else {
            15.0
        };
        self.clutch +=
            (desired_clutch - self.clutch).clamp(-clutch_rate * STEP, clutch_rate * STEP);
        self.launch_release_ticks = self.launch_release_ticks.saturating_sub(1);
        let fade = 1.0 - 0.45 * ((self.clutch_temperature - 320.0) / 260.0).clamp(0.0, 1.0);
        let clutch_limit = if ratio == 0.0 {
            0.0
        } else {
            self.clutch * self.spec.clutch_capacity_nm * fade * STEP
        };
        let cut = self.is_shifting();
        let shift_throttle = if self.blip {
            let target = carrier_spin * self.reduction(self.selected_gear) * RPM_PER_RADIAN;
            ((target - self.engine.rpm()) / 500.0).clamp(0.0, 1.0)
        } else {
            0.0
        };
        self.engine.step(
            if cut { shift_throttle } else { throttle },
            cut && !self.blip,
            None,
        );

        // An estimated hydraulic schedule. Brake/handbrake release lock pressure
        // and the handbrake also opens the centre unit's rear drive connection.
        let pressure = if awd && self.rear_connected {
            (0.08 + 0.68 * throttle + (0.006 * dot(CENTRE, self.output_spin).abs()).min(0.16))
                * (1.0 - 0.82 * pedal)
        } else {
            0.0
        };
        self.centre_pressure += (pressure - self.centre_pressure) * (1.0 - (-STEP / 0.055).exp());

        let mut wheels = wheel_spin;
        let mut sampled_impulse = [0.0; 4];
        let mut sampled_spin = wheel_spin;
        let wheel_inertia = self.wheel_inertia;
        let wheel_inverse = |i: usize| 1.0 / wheel_inertia[i / 2];
        let mut wheel_response_slope = std::array::from_fn::<_, 4, _>(wheel_inverse);
        self.input_spin *= 1.0 / (1.0 + 0.010 * STEP / INPUT_INERTIA);
        for (spin, inertia) in self.output_spin.iter_mut().zip(OUTPUT_INERTIA) {
            *spin *= 1.0 / (1.0 + 0.07 * STEP / inertia);
        }
        let mut clutch_impulse = 0.0;
        let mut gear_impulse = 0.0;
        let mut centre_impulse = 0.0;
        let mut axle_impulse = [0.0; 2];
        let mut shaft_impulse = [0.0; 4];
        let shaft_damping = SHAFT_DAMPING + STEP * SHAFT_RATE;
        let shaft_softness = 1.0 / (STEP * shaft_damping);

        let engine_inverse = self.engine.inertia_inverse();
        for sweep in 0..32 {
            let slip = self.engine.spin - self.input_spin;
            let change = limit_impulse(
                &mut clutch_impulse,
                slip / (engine_inverse + 1.0 / INPUT_INERTIA),
                clutch_limit,
            );
            self.engine.spin -= change * engine_inverse;
            self.input_spin += change / INPUT_INERTIA;

            if ratio != 0.0 {
                let slip = self.input_spin - ratio * dot(carrier, self.output_spin);
                let change = slip / (1.0 / INPUT_INERTIA + ratio * ratio * inverse_mass(carrier));
                gear_impulse += change;
                self.input_spin -= change / INPUT_INERTIA;
                apply_impulse(&mut self.output_spin, carrier, change * ratio);
            }

            if awd && self.rear_connected {
                self.limit_differential(CENTRE, 165.0 * self.centre_pressure, &mut centre_impulse);
            }
            let carrier_torque = gear_impulse * ratio / STEP;
            let front_torque = 2.0 * carrier[0] * carrier_torque + centre_impulse / STEP;
            let rear_torque = carrier_torque - front_torque;
            for (axle, (weights, torque)) in [(FRONT, front_torque), (REAR, rear_torque)]
                .into_iter()
                .enumerate()
            {
                if self.driven(2 * axle) {
                    let [preload, power, coast] = self.spec.differential[axle];
                    let limit = plate_capacity(
                        torque * f32::from(self.selected_gear.signum()),
                        preload,
                        power,
                        coast,
                    );
                    self.limit_differential(weights, limit, &mut axle_impulse[axle]);
                }
            }

            for (i, wheel) in wheels.iter_mut().enumerate() {
                if !self.driven(i) {
                    continue;
                }
                let inverse_output = 1.0 / OUTPUT_INERTIA[i];
                let spring_bias = SHAFT_RATE * self.shaft_twist[i] / shaft_damping;
                let slip = self.output_spin[i] - *wheel;
                let change = (slip + spring_bias - shaft_softness * shaft_impulse[i])
                    / (inverse_output + wheel_response_slope[i] + shaft_softness);
                shaft_impulse[i] += change;
                self.output_spin[i] -= change * inverse_output;

                // Resample the current tyre/brake solution inside the mechanical
                // solve. Between samples use its local speed/impulse slope.
                if sweep % 4 == 0
                    && (sweep == 0 || (shaft_impulse[i] - sampled_impulse[i]).abs() > 0.001)
                {
                    let rotation = WheelRotation::with_inertia(
                        wheel_spin[i],
                        wheel_inertia[i / 2],
                        shaft_impulse[i] / STEP,
                        brakes[i],
                    );
                    *wheel = wheel_response(i, &rotation);
                    let impulse_change = shaft_impulse[i] - sampled_impulse[i];
                    if sweep > 0 && impulse_change.abs() > 0.02 {
                        let slope = (*wheel - sampled_spin[i]) / impulse_change;
                        wheel_response_slope[i] = slope.clamp(0.0, 2.0 * wheel_inverse(i));
                    }
                    sampled_impulse[i] = shaft_impulse[i];
                    sampled_spin[i] = *wheel;
                } else {
                    *wheel += change * wheel_response_slope[i];
                }
            }
        }

        self.shaft_torque = shaft_impulse.map(|impulse| impulse / STEP);
        self.diff_torque =
            [centre_impulse, axle_impulse[0], axle_impulse[1]].map(|impulse| impulse / STEP);
        self.clutch_torque = clutch_impulse / STEP;
        let slip_power = (self.clutch_torque * (self.engine.spin - self.input_spin)).abs();
        self.clutch_temperature += STEP
            * (slip_power / CLUTCH_HEAT_CAPACITY
                - (self.clutch_temperature - CLUTCH_AMBIENT) / 45.0);
        std::array::from_fn(|i| {
            WheelRotation::with_inertia(
                wheel_spin[i],
                wheel_inertia[i / 2],
                self.shaft_torque[i],
                brakes[i],
            )
        })
    }

    pub fn finish(&mut self, wheel_spin: [f32; 4]) {
        for (i, spin) in wheel_spin.into_iter().enumerate() {
            if self.driven(i) {
                self.shaft_twist[i] += STEP * (self.output_spin[i] - spin);
            } else {
                self.output_spin[i] = spin;
            }
        }
    }

    fn driven(&self, wheel: usize) -> bool {
        match self.spec.layout {
            DriveLayout::Awd => true,
            DriveLayout::Rwd => wheel >= 2,
            DriveLayout::Fwd => wheel < 2,
        }
    }

    fn limit_differential(&mut self, weights: [f32; 4], capacity: f32, impulse: &mut f32) {
        // A friction pack acts on differential speed, with equal/opposite
        // reaction torques. At zero slip it holds only up to its capacity.
        let slip = dot(weights, self.output_spin);
        let change = limit_impulse(impulse, -slip / inverse_mass(weights), capacity * STEP);
        apply_impulse(&mut self.output_spin, weights, change);
    }

    fn select_forward_gear(&mut self, controls: Controls, carrier_spin: f32) {
        let gear = self.selected_gear;
        let target = match controls.shift {
            Some(direction) => (i32::from(gear) + direction.signum())
                .clamp(1, i32::from(self.spec.gear_count)) as i8,
            None if controls.handbrake => gear,
            None => self.automatic_gear(controls.accelerate, carrier_spin),
        };
        if target != gear
            && carrier_spin * self.reduction(target) * RPM_PER_RADIAN
                < self.engine.spec.redline_rpm + 100.0
        {
            self.shift_to(target, target < gear, SHIFT_TIME, SHIFT_REENGAGE);
        }
    }

    fn automatic_gear(&self, throttle: f32, carrier_spin: f32) -> i8 {
        let gear = self.selected_gear;
        let (mut upshift_rpm, mut downshift_rpm) = automatic_shift_rpm(throttle);
        let rpm_scale = self.engine.spec.redline_rpm / super::engine::REDLINE_RPM;
        upshift_rpm *= rpm_scale;
        downshift_rpm *= rpm_scale;
        if gear < self.spec.gear_count
            && throttle > 0.0
            && self.engine.rpm() >= upshift_rpm
            && self.input_spin * RPM_PER_RADIAN >= upshift_rpm - 300.0
        {
            gear + 1
        } else if gear > 1
            && carrier_spin * self.reduction(gear - 1) * RPM_PER_RADIAN < downshift_rpm
        {
            gear - 1
        } else {
            gear
        }
    }

    fn shift_to(&mut self, target: i8, blip: bool, duration: f32, reengage: f32) {
        self.selected_gear = target;
        self.shift_remaining = duration;
        self.neutral_until = reengage;
        self.blip = blip;
        self.clutch = 0.0;
    }
}

fn automatic_shift_rpm(throttle: f32) -> (f32, f32) {
    let throttle = throttle.clamp(0.0, 1.0);
    let upper = AUTO_SHIFT_POINTS[1..].partition_point(|&(pedal, _, _)| pedal < throttle) + 1;
    let (low_pedal, low_upshift, low_downshift) = AUTO_SHIFT_POINTS[upper - 1];
    let (high_pedal, high_upshift, high_downshift) = AUTO_SHIFT_POINTS[upper];
    let fraction = (throttle - low_pedal) / (high_pedal - low_pedal);
    (
        low_upshift + fraction * (high_upshift - low_upshift),
        low_downshift + fraction * (high_downshift - low_downshift),
    )
}

#[cfg(test)]
fn reduction(gear: i8) -> f32 {
    TransmissionSpec::default().reduction(gear)
}

fn engage_while_rolling(rpm: f32) -> f32 {
    ((rpm - 1_200.0) / 1_050.0).clamp(0.0, 1.0)
}

fn plate_capacity(torque: f32, preload: f32, power: f32, coast: f32) -> f32 {
    preload + power * torque.max(0.0) + coast * (-torque).max(0.0)
}

fn limit_impulse(accumulated: &mut f32, change: f32, limit: f32) -> f32 {
    let next = (*accumulated + change).clamp(-limit, limit);
    let applied = next - *accumulated;
    *accumulated = next;
    applied
}

fn dot(weights: [f32; 4], spins: [f32; 4]) -> f32 {
    weights[0] * spins[0] + weights[1] * spins[1] + weights[2] * spins[2] + weights[3] * spins[3]
}

fn inverse_mass(weights: [f32; 4]) -> f32 {
    dot(
        weights,
        std::array::from_fn(|i| weights[i] / OUTPUT_INERTIA[i]),
    )
}

fn apply_impulse(spins: &mut [f32; 4], weights: [f32; 4], impulse: f32) {
    for (i, spin) in spins.iter_mut().enumerate() {
        *spin += weights[i] * impulse / OUTPUT_INERTIA[i];
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drive::Adjustment;

    const MANUAL_THROTTLE: Controls = Controls {
        accelerate: 1.0,
        brake: 0.0,
        handbrake: false,
        steer: 0.0,
        steering_assist: false,
        shift: Some(0),
    };

    // Independent drums hold each hub at a commanded speed while the
    // transmission reacts to the load. This isolates the rotating assembly.
    fn drums(drive: &mut Powertrain, controls: Controls, wheel_spin: [f32; 4]) {
        let speed = dot(AWD, wheel_spin) * tarmac_hard::RADIUS;
        drive.step(controls, speed, speed.abs(), wheel_spin, |i, _| {
            wheel_spin[i]
        });
        drive.finish(wheel_spin);
    }

    #[test]
    fn automatic_shift_window_follows_the_throttle_without_hunting() {
        let mut drive = Powertrain::new(CarSetup::default());
        for (throttle, upshift, downshift) in [
            (0.1, 3_250.0, 2_600.0),
            (0.2, 3_500.0, 2_900.0),
            (0.35, 4_250.0, 3_350.0),
            (0.5, 5_000.0, 3_800.0),
            (1.0, 7_100.0, 4_700.0),
        ] {
            for gear in 1..6 {
                let carrier_at = |rpm| rpm / (drive.reduction(gear) * RPM_PER_RADIAN);
                let before_upshift = carrier_at(upshift - 20.0);
                let after_upshift = carrier_at(upshift + 20.0);
                let before_downshift = carrier_at(downshift + 20.0);
                let after_downshift = carrier_at(downshift - 20.0);

                drive.selected_gear = gear;
                drive.engine.spin = (upshift - 20.0) / RPM_PER_RADIAN;
                drive.input_spin = drive.engine.spin;
                assert_eq!(drive.automatic_gear(throttle, before_upshift), gear);
                drive.engine.spin = (upshift + 20.0) / RPM_PER_RADIAN;
                drive.input_spin = drive.engine.spin;
                assert_eq!(drive.automatic_gear(throttle, after_upshift), gear + 1);

                drive.selected_gear = gear + 1;
                drive.engine.spin = after_upshift * drive.reduction(gear + 1);
                drive.input_spin = drive.engine.spin;
                assert_eq!(drive.automatic_gear(throttle, after_upshift), gear + 1);
                assert_eq!(drive.automatic_gear(throttle, before_downshift), gear + 1);
                assert_eq!(drive.automatic_gear(throttle, after_downshift), gear);
            }
        }
    }

    #[test]
    fn automatic_coasting_and_kickdown_respect_manual_and_handbrake_inputs() {
        let mut drive = Powertrain::new(CarSetup::default());
        let coast_at = 3_500.0 / (drive.reduction(2) * RPM_PER_RADIAN);
        drive.selected_gear = 3;
        drive.input_spin = coast_at * drive.reduction(3);
        drive.engine.spin = drive.input_spin;
        let throttle = Controls {
            shift: None,
            ..MANUAL_THROTTLE
        };
        let coast = Controls {
            accelerate: 0.0,
            ..throttle
        };
        drive.select_forward_gear(coast, coast_at);
        assert_eq!(drive.selected_gear, 3);
        drive.select_forward_gear(
            Controls {
                handbrake: true,
                ..throttle
            },
            coast_at,
        );
        assert_eq!(drive.selected_gear, 3);
        drive.select_forward_gear(MANUAL_THROTTLE, coast_at);
        assert_eq!(drive.selected_gear, 3);
        drive.select_forward_gear(throttle, coast_at);
        assert_eq!(drive.selected_gear, 2);
        assert!(drive.is_shifting());

        drive.engine.spin = 4_000.0 / RPM_PER_RADIAN;
        drive.input_spin = drive.engine.spin;
        let fast_coast = drive.input_spin / drive.reduction(2);
        drive.select_forward_gear(coast, fast_coast);
        assert_eq!(drive.selected_gear, 2);
    }

    #[test]
    fn setup_changes_gear_reduction_axle_torque_and_pedal_brakes() {
        let configured = |item, steps| {
            let mut setup = CarSetup::default();
            setup.adjust(item, steps);
            Powertrain::new(setup)
        };
        let wheel_spin = [34.0; 4];
        let mut short = configured(Adjustment::Gearing, -6);
        let mut long = configured(Adjustment::Gearing, 6);
        assert!((short.reduction(1) / reduction(1) - 1.525).abs() < 1e-6);
        assert!((long.reduction(1) / reduction(1) - 1.225).abs() < 1e-6);
        for drive in [&mut short, &mut long] {
            drive.set_rolling(wheel_spin);
            drums(drive, MANUAL_THROTTLE, wheel_spin);
            assert_eq!(drive.gear(), 1);
        }
        assert!((short.input_spin / long.input_spin - 1.525 / 1.225).abs() < 0.01);

        let axle_torque = |mut drive: Powertrain| {
            drive.set_rolling(wheel_spin);
            for _ in 0..100 {
                drums(&mut drive, MANUAL_THROTTLE, wheel_spin);
            }
            let [fl, fr, rl, rr] = drive.shaft_torque;
            (fl + fr) - (rl + rr)
        };
        let front = axle_torque(configured(Adjustment::PowerSplit, 5));
        let rear = axle_torque(configured(Adjustment::PowerSplit, -5));
        assert!(front > rear + 50.0, "front {front:.1}, rear {rear:.1} N·m");

        let free_braking_spin = |mut drive: Powertrain| {
            drive.set_rolling(wheel_spin);
            let brake = Controls {
                brake: 0.5,
                ..Controls::default()
            };
            drive
                .step(brake, 12.8, 12.8, wheel_spin, |i, _| wheel_spin[i])
                .map(|wheel| wheel.spin_rate(0.0, 0.0))
        };
        let base = free_braking_spin(Powertrain::default());
        let rear = free_braking_spin(configured(Adjustment::BrakeBias, -5));
        assert!(rear[0] > base[0] && rear[2] < base[2]);
        let strong = free_braking_spin(configured(Adjustment::BrakePower, 5));
        assert!(strong.iter().zip(base).all(|(tuned, base)| *tuned < base));
    }

    #[test]
    fn launch_slips_and_heats_then_engine_tracks_the_engaged_ratio() {
        let mut drive = Powertrain::default();
        for _ in 0..120 {
            drums(&mut drive, MANUAL_THROTTLE, [0.0; 4]);
        }
        assert!(drive.engine.rpm() > 2_000.0);
        assert!(drive.input_spin.abs() < 20.0);
        assert!(drive.clutch_torque > 100.0 && drive.clutch_temperature > CLUTCH_AMBIENT + 10.0);
        assert!(drive.shaft_torque.iter().all(|&torque| torque > 250.0));

        let wheel_spin = [40.0; 4];
        for _ in 0..120 {
            drums(&mut drive, MANUAL_THROTTLE, wheel_spin);
        }
        assert_eq!(drive.gear(), 1);
        assert!(
            (drive.engine.spin - drive.input_spin).abs() < 0.1,
            "crank {:.3}, input {:.3}, clutch {:.3}, torque {:.1} N·m",
            drive.engine.spin,
            drive.input_spin,
            drive.clutch,
            drive.clutch_torque
        );
        let first = drive.engine.rpm();
        let first_reduction = drive.shaft_torque.iter().sum::<f32>() / drive.clutch_torque;
        assert!((first_reduction / drive.reduction(1) - 1.0).abs() < 0.035);
        drums(
            &mut drive,
            Controls {
                shift: Some(1),
                ..MANUAL_THROTTLE
            },
            wheel_spin,
        );
        assert_eq!(drive.gear(), 0);
        assert_eq!(drive.clutch_torque, 0.0);
        assert_eq!(drive.engine.combustion, 0.0);
        for _ in 0..120 {
            drums(&mut drive, MANUAL_THROTTLE, wheel_spin);
        }
        assert_eq!(drive.gear(), 2);
        assert!((drive.engine.spin - drive.input_spin).abs() < 0.1);
        assert!((drive.engine.rpm() / first - GEARS[1] / GEARS[0]).abs() < 0.008);
        let second_reduction = drive.shaft_torque.iter().sum::<f32>() / drive.clutch_torque;
        assert!((second_reduction / drive.reduction(2) - 1.0).abs() < 0.035);
        assert!(second_reduction < first_reduction);
        for _ in 0..40 {
            drums(
                &mut drive,
                Controls {
                    accelerate: 0.0,
                    ..MANUAL_THROTTLE
                },
                wheel_spin,
            );
        }
        assert!(drive.clutch_torque < -15.0);
        assert!(drive.shaft_torque.iter().all(|&torque| torque < 0.0));

        let rpm_before_downshift = drive.engine.rpm();
        drums(
            &mut drive,
            Controls {
                accelerate: 0.0,
                shift: Some(-1),
                ..MANUAL_THROTTLE
            },
            wheel_spin,
        );
        assert_eq!(drive.gear(), 0);
        assert_eq!(drive.clutch_torque, 0.0);
        assert!(drive.engine.rpm() > rpm_before_downshift);
        assert!(drive.engine.combustion > 0.0);
    }

    #[test]
    fn staged_engine_holds_launch_rpm_without_firing_the_rev_limiter() {
        let mut drive = Powertrain::default();
        for tick in 0..360 {
            drive.stage_start(1.0);
            assert!(!drive.engine.limiter_cut);
            if tick >= 60 {
                assert!((drive.engine.rpm() - LAUNCH_RPM).abs() < 1.0);
                assert!(drive.holding_launch_rpm(1.0));
            }
        }
        assert_eq!(drive.engine.limiter_cuts, 0);
        assert_eq!(drive.clutch, 0.0);

        assert!(!drive.holding_launch_rpm(0.0));
        for _ in 0..120 {
            drive.stage_start(0.0);
        }
        assert!(drive.engine.rpm() < LAUNCH_RPM - 1_000.0);
        assert!(!drive.holding_launch_rpm(1.0));

        drive.release_start();
        drums(&mut drive, MANUAL_THROTTLE, [0.0; 4]);
        assert_eq!(drive.engine.combustion, 1.0);
    }

    #[test]
    fn both_pedals_at_a_stop_do_not_rearm_the_launch() {
        let mut drive = Powertrain::default();
        let held = Controls {
            brake: 1.0,
            ..MANUAL_THROTTLE
        };
        for _ in 0..120 {
            drums(&mut drive, held, [0.0; 4]);
        }
        assert_eq!(drive.launch_release_ticks, 0);
        assert!(drive.clutch_torque > 100.0);
        assert!(drive.engine.rpm() < LAUNCH_RPM - 500.0);
    }

    #[test]
    fn left_foot_braking_keeps_combustion_and_brake_torque_while_rolling() {
        let mut drive = Powertrain::default();
        let spins = [34.0; 4];
        drive.set_rolling(spins);
        let mut under_power = drive;
        let mut braking = drive;
        let step = |drive: &mut Powertrain, controls: Controls| {
            drive
                .step(controls, 10.0, 10.0, spins, |i, _| spins[i])
                .map(|wheel| wheel.spin_rate(0.0, 0.0))
        };
        let both = step(
            &mut drive,
            Controls {
                brake: 0.5,
                ..MANUAL_THROTTLE
            },
        );
        let only_power = step(&mut under_power, MANUAL_THROTTLE);
        let only_brake = step(
            &mut braking,
            Controls {
                brake: 0.5,
                ..Controls::default()
            },
        );
        assert_eq!(drive.engine.combustion, under_power.engine.combustion);
        assert!(drive.engine.combustion > 0.0);
        assert!(
            both.iter()
                .zip(only_power)
                .zip(only_brake)
                .all(|((&both, power), brake)| brake < both && both < power)
        );
    }

    #[test]
    fn differential_packs_bias_torque_to_slower_outputs() {
        let mut drive = Powertrain::default();
        let wheel_spin = [47.0, 39.0, 34.0, 29.0];
        drive.set_rolling(wheel_spin);
        for _ in 0..120 {
            drums(&mut drive, MANUAL_THROTTLE, wheel_spin);
        }
        let [fl, fr, rl, rr] = drive.shaft_torque;
        assert!(drive.diff_torque.iter().all(|&torque| torque < 0.0));
        assert!(fr > fl + 60.0 && rr > rl + 60.0);
        assert!(rl + rr > fl + fr + 50.0);
        for (weights, lock) in [CENTRE, FRONT, REAR].into_iter().zip(drive.diff_torque) {
            // All packs remove power while slipping.
            assert!(dot(weights, drive.output_spin) * lock < 0.0);
        }
    }

    #[test]
    fn handbrake_disconnects_rear_drive_and_reconnects_on_release() {
        let mut drive = Powertrain::default();
        drive.set_rolling([35.0; 4]);
        let rear_locked = [35.0, 35.0, 0.0, 0.0];
        for _ in 0..90 {
            drums(
                &mut drive,
                Controls {
                    handbrake: true,
                    ..MANUAL_THROTTLE
                },
                rear_locked,
            );
        }
        let [fl, fr, rl, rr] = drive.shaft_torque;
        assert!(!drive.rear_connected);
        assert_eq!(drive.diff_torque[0], 0.0);
        assert!(fl > 500.0 && fr > 500.0 && rl.abs() < 1.0 && rr.abs() < 1.0);

        for step in 0..60 {
            let rear = (step as f32 * 3.0).min(35.0);
            drums(&mut drive, MANUAL_THROTTLE, [35.0, 35.0, rear, rear]);
        }
        assert!(drive.rear_connected);
        assert!(drive.shaft_torque[2] > 300.0 && drive.shaft_torque[3] > 300.0);
    }
}
