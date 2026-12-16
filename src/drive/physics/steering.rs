use glam::FloatExt;

use super::{Car, Controls, STEP};
use crate::drive::suspension::STEERING_LOCK;

const STEERING_ASSIST_TRAVEL_SHARE: f32 = 0.25;
pub(super) const STEERING_ASSIST_LIMIT: f32 = STEERING_ASSIST_TRAVEL_SHARE * STEERING_LOCK;
pub(super) const STEERING_ASSIST_FULL_TORQUE_NM: f32 = 140.0;
const STEERING_ASSIST_RESPONSE_S: f32 = 0.075;

impl Car {
    pub(super) fn update_steering(
        &mut self,
        controls: Controls,
        ground_speed: f32,
        compliance_scale: f32,
    ) {
        let driver_target = STEERING_LOCK * controls.steer.clamp(-1.0, 1.0);
        self.steering_command = self
            .steering_command
            .lerp(driver_target, steering_response(self.steering_response_s));
        if (self.steering_command - driver_target).abs() < 1e-5 {
            self.steering_command = driver_target;
        }
        self.steering_bias = if controls.steering_assist {
            steering_alignment_bias(
                self.steering_command,
                ground_speed,
                self.steering_road_torque * compliance_scale,
                self.steering_bias,
            )
        } else {
            0.0
        };
        self.last_steering_road_torque = self.steering_road_torque;
        let target_steer = (self.steering_command + self.steering_bias + self.damage.steer_pull_rad)
            .clamp(-STEERING_LOCK, STEERING_LOCK);
        let rack_play = self.damage.steering_rack_play_rad;
        if rack_play > 0.0 {
            // Hysteresis deadband in the steering rack/column: driver must take up free play
            // before the rack moves, and road kickback can nudge the rack inside its slack.
            let nudged = self.steering_rack_slop + self.last_steering_road_torque * 0.0025 * STEP;
            self.steering_rack_slop =
                nudged.clamp(target_steer - rack_play, target_steer + rack_play);
            self.steering = self.steering_rack_slop.clamp(-STEERING_LOCK, STEERING_LOCK);
        } else {
            self.steering_rack_slop = target_steer;
            self.steering = target_steer;
        }
        self.steering_road_torque = 0.0;
    }
}

pub(super) fn steering_alignment_bias(
    driver_target: f32,
    speed_mps: f32,
    road_torque: f32,
    previous_bias: f32,
) -> f32 {
    let rolling = ((speed_mps * 3.6 - 4.0) / 11.0).clamp(0.0, 1.0);
    // Reserve the last few degrees of travel so full stick always reaches the stop.
    let limit = STEERING_ASSIST_LIMIT.min(STEERING_LOCK - driver_target.abs());
    let target = (STEERING_ASSIST_LIMIT * (road_torque / STEERING_ASSIST_FULL_TORQUE_NM))
        .clamp(-limit, limit)
        * rolling;
    // Road torque already reflects the previous correction. Approach the target
    // progressively so reversing that torque cannot throw the rack the other way.
    let limit = limit * rolling;
    previous_bias
        .lerp(target, steering_response(STEERING_ASSIST_RESPONSE_S))
        .clamp(-limit, limit)
}

pub(super) fn steering_response(response_s: f32) -> f32 {
    STEP / (response_s + STEP)
}
