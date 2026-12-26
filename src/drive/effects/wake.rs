#[allow(unused_imports)]
use super::*;

#[derive(Clone, Copy)]
pub(super) struct WakeNode {
    pub(super) position: Vec3,
    pub(super) forward: Vec3,
    pub(super) right: Vec3,
    pub(super) speed: f32,
    pub(super) age: f32,
}

#[derive(Default)]
pub(super) struct WakeTrail {
    pub(super) nodes: VecDeque<WakeNode>,
    pub(super) sample_timer: f32,
}

impl WakeTrail {
    pub(super) fn clear(&mut self) {
        self.nodes.clear();
        self.sample_timer = 0.0;
    }

    pub(super) fn to_gpu_nodes(&self) -> (u32, [crate::gfx::GpuWakeNode; crate::gfx::MAX_GPU_WAKE_NODES]) {
        let mut out = [crate::gfx::GpuWakeNode::default(); crate::gfx::MAX_GPU_WAKE_NODES];
        let count = self.nodes.len().min(crate::gfx::MAX_GPU_WAKE_NODES);
        let start = self.nodes.len().saturating_sub(count);
        for (i, node) in self.nodes.iter().skip(start).enumerate() {
            out[i] = crate::gfx::GpuWakeNode {
                pos_speed: [node.position.x, node.position.y, node.position.z, node.speed],
                fwd_age: [node.forward.x, node.forward.y, node.forward.z, node.age],
            };
        }
        (count as u32, out)
    }

    pub(super) fn update(&mut self, car: &Car) {
        for node in &mut self.nodes {
            node.age += STEP;
        }
        while self.nodes.front().is_some_and(|n| n.age > 6.0) {
            self.nodes.pop_front();
        }
        self.sample_timer += STEP;

        let speed_vec = car.velocity;
        let speed = speed_vec.xz().length();
        // Zero aerodynamic wake below ~18 km/h.
        if speed < 5.0 {
            return;
        }
        let pose = car.pose();
        let rear_center = pose.position + pose.rotation * vec3(0.0, 0.52, -1.85);
        let needs_node = match self.nodes.back() {
            None => true,
            Some(last) => {
                last.position.distance_squared(rear_center) >= 0.80 * 0.80
                    || self.sample_timer >= 0.08
            }
        };
        if !needs_node {
            return;
        }
        self.sample_timer = 0.0;
        let forward = vec3(car.velocity.x, 0.0, car.velocity.z)
            .try_normalize()
            .unwrap_or_else(|| {
                let f = car.forward();
                vec3(f.x, 0.0, f.y).normalize_or_zero()
            });
        // +X is left in CMR2, so left = Y × forward.
        let left = Vec3::Y.cross(forward).normalize_or_zero();
        if self.nodes.len() >= MAX_WAKE_NODES {
            self.nodes.pop_front();
        }
        self.nodes.push_back(WakeNode {
            position: rear_center,
            forward,
            right: -left,
            speed,
            age: 0.0,
        });
    }

    /// Computes aerodynamic wake acceleration (v² slipstream suction + twin counter-rotating vortices
    /// with a tailgate/spoiler height ceiling) and returns `(accel, wake_energy_boost, lateral_sign)`.
    pub(super) fn sample_force(&self, pos: Vec3, ground_y: f32) -> (Vec3, f32, f32) {
        let count = self.nodes.len();
        if count == 0 {
            return (Vec3::ZERO, 0.0, 0.0);
        }
        // Inspect up to the last 14 nodes (~11 m curved wake corridor behind the car).
        let start = count.saturating_sub(14);
        let mut best_idx = None;
        let mut best_d2 = f32::INFINITY;
        for i in start..count {
            let n = &self.nodes[i];
            if n.age > 2.2 {
                continue;
            }
            let d2 = pos.distance_squared(n.position);
            if d2 < best_d2 {
                best_d2 = d2;
                best_idx = Some(i);
            }
        }
        let Some(idx) = best_idx else {
            return (Vec3::ZERO, 0.0, 0.0);
        };
        let node = self.nodes[idx];
        // Strictly zero aerodynamic wake below ~20 km/h (5.5 m/s).
        if node.speed <= 5.5 {
            return (Vec3::ZERO, 0.0, 0.0);
        }
        let rel = pos - node.position;
        let x_lat = rel.dot(node.right);
        let y_up = rel.y;
        let z_along = rel.dot(node.forward);

        let max_r = 2.6 + node.age * 1.15;
        let radial = x_lat.hypot(y_up);
        if radial > max_r || z_along.abs() > 3.2 {
            return (Vec3::ZERO, 0.0, 0.0);
        }

        let v_excess = ((node.speed - 5.5) / 22.0).clamp(0.0, 1.8);
        let v2 = v_excess * v_excess;
        let age_decay = (-node.age * 1.35).exp();
        let radial_env = 1.0 - smootherstep(0.4, max_r, radial);
        let strength = v2 * age_decay * radial_env;
        if strength <= 1e-4 {
            return (Vec3::ZERO, 0.0, 0.0);
        }

        // Height ceiling around tailgate/spoiler (~1.15-1.85 m above ground) so wake never launches dust skyward.
        let height_above_ground = (pos.y - ground_y).max(0.0);
        let ceiling_fade = 1.0 - smootherstep(1.15, 1.85, height_above_ground);

        // 1. Low-pressure rear recirculation bubble: scaled strictly by v² and capped in height.
        let near_tail = (-node.age * 3.2).exp();
        let center_suction =
            (-((x_lat / 1.10).powi(2) + ((y_up - 0.12) / 0.85).powi(2))).exp();
        let suction_scale = v2 * near_tail * center_suction;
        let suction = node.forward * (node.speed * 0.28 * suction_scale * 2.2)
            + Vec3::Y * (1.85 * suction_scale * ceiling_fade);

        // 2. Twin counter-rotating trailing vortices (C-pillar / roof spoiler tips at x_lat = ±0.78 m).
        let core_r2 = 0.60 * 0.60;
        let gamma = (2.8 * strength).min(5.5);
        let mut vx_lat = 0.0_f32;
        let mut vy = 0.0_f32;
        for &(cx, sign) in &[(0.78_f32, 1.0_f32), (-0.78_f32, -1.0_f32)] {
            let dx = x_lat - cx;
            let dy = y_up - 0.28;
            let r2 = dx * dx + dy * dy + core_r2;
            let factor = sign * gamma / r2;
            vx_lat += dy * factor;
            vy += -dx * factor;
        }
        let vy_clamped = if vy > 0.0 {
            vy.min(2.6) * ceiling_fade
        } else {
            vy.max(-3.0)
        };
        let vortex = node.right * vx_lat.clamp(-4.5, 4.5) + Vec3::Y * vy_clamped;

        let accel = suction + vortex * 1.15;
        let boost = (strength * 1.15).clamp(0.0, 1.4);
        (accel, boost, x_lat.signum())
    }
}

/// Fast quasi-horizontal analytical curl turbulence for organic smoke eddies (minimal vertical lift).
pub(super) fn curl_turbulence(pos: Vec3, time: f32, seed: f32) -> Vec3 {
    let p = pos * 0.48 + Vec3::splat(seed * 1.7);
    let t = time * 1.15;
    let a = (p.y * 1.3 + t + seed).sin() * (p.z * 1.1 - t * 0.7).cos();
    let b = (p.z * 1.4 - t * 0.8 + seed * 1.3).sin() * (p.x * 1.2 + t * 0.6).cos();
    let c = (p.x * 1.2 + t * 0.9 - seed * 0.9).sin() * (p.y * 1.4 + t * 0.5).cos();
    let fine_x = (p.z * 2.9 - p.y * 2.3 + t * 1.8).cos();
    let fine_y = (p.x * 2.7 + p.z * 2.1 - t * 1.5).sin();
    let fine_z = (p.y * 2.5 - p.x * 2.8 + t * 1.6).cos();
    vec3(a + 0.35 * fine_x, (b + 0.35 * fine_y) * 0.14, c + 0.35 * fine_z)
}

