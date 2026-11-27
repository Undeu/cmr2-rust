use macroquad::prelude::*;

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

    pub(super) fn apply(&self, pivot: Vec3, eye: &mut Vec3, target: &mut Vec3) -> bool {
        if self.yaw == 0.0 && self.pitch == 0.0 {
            return false;
        }
        let offset = *eye - pivot;
        let horizontal = offset.with_y(0.0);
        let elevation = (offset.y.atan2(horizontal.length()) + self.pitch).clamp(0.05, 1.35);
        let direction = Quat::from_rotation_y(self.yaw) * horizontal.normalize_or_zero();
        *eye = pivot + offset.length() * (direction * elevation.cos() + Vec3::Y * elevation.sin());
        let blend = ((self.yaw.abs() + self.pitch.abs()) * 2.5).min(1.0);
        *target = target.lerp(pivot, blend);
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
}
