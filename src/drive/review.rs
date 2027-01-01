use std::path::PathBuf;
use std::time::Instant;

use crate::gfx::*;

use super::{
    Stage, atmosphere, camera, effects, grip_overlay, live_tuning, obstacles, physics,
    props::Prop, scene::Scene, suspension, terrain::Terrain,
};

#[cfg(not(feature = "demo"))]
use super::astronomy;

#[derive(Default)]
pub(super) struct ReviewFrameOverrides {
    #[cfg(not(feature = "demo"))]
    pub lens_profile: Option<LensCameraProfile>,
    #[cfg(not(feature = "demo"))]
    pub lens_heat: Option<f32>,
    #[cfg(not(feature = "demo"))]
    pub particles_dt: Option<f32>,
}

pub(super) struct ReviewFrameCamera<'a> {
    pub camera_eye: &'a mut Vec3,
    pub target: &'a mut Vec3,
    pub up: &'a mut Vec3,
    pub fovy: &'a mut f32,
    pub z_near: &'a mut f32,
    pub view_forward: &'a mut Vec3,
    pub cockpit_view: &'a mut bool,
    pub mirrors_enabled: &'a mut bool,
}

pub(super) struct ReviewHarnesses {
    #[cfg(not(feature = "demo"))]
    cockpit_dir: Option<PathBuf>,
    #[cfg(not(feature = "demo"))]
    cockpit_frame: u32,
    #[cfg(not(feature = "demo"))]
    sky_dir: Option<PathBuf>,
    #[cfg(not(feature = "demo"))]
    sky_step: u32,
    #[cfg(not(feature = "demo"))]
    smoke_dir: Option<PathBuf>,
    #[cfg(not(feature = "demo"))]
    smoke_step: u32,
    #[cfg(not(feature = "demo"))]
    smoke_start_car: Option<physics::Car>,
    #[cfg(not(feature = "demo"))]
    particles_dir: Option<PathBuf>,
    #[cfg(not(feature = "demo"))]
    particles_step: u32,
    #[cfg(not(feature = "demo"))]
    particles_start_car: Option<physics::Car>,
    #[cfg(not(feature = "demo"))]
    marks_dir: Option<PathBuf>,
    #[cfg(not(feature = "demo"))]
    marks_step: u32,
    #[cfg(not(feature = "demo"))]
    marks_start_car: Option<physics::Car>,
    #[cfg(not(feature = "demo"))]
    lens_dir: Option<PathBuf>,
    #[cfg(not(feature = "demo"))]
    lens_step: u32,
    #[cfg(not(feature = "demo"))]
    cloth_dir: Option<PathBuf>,
    #[cfg(not(feature = "demo"))]
    cloth_step: u32,
    #[cfg(not(feature = "demo"))]
    lights_dir: Option<PathBuf>,
    #[cfg(not(feature = "demo"))]
    lights_step: u32,
    #[cfg(not(feature = "demo"))]
    retro_dir: Option<PathBuf>,
    #[cfg(not(feature = "demo"))]
    retro_step: u32,
    #[cfg(not(feature = "demo"))]
    setup_dir: Option<PathBuf>,
    #[cfg(not(feature = "demo"))]
    setup_step: u32,
    #[cfg(not(feature = "demo"))]
    grip_dir: Option<PathBuf>,
    #[cfg(not(feature = "demo"))]
    grip_step: u32,
    perf_bench_frames: Option<u32>,
    perf_bench_idx: u32,
    perf_frame_ms: Vec<f64>,
    perf_sim_ms: Vec<f64>,
    perf_render_ms: Vec<f64>,
    perf_present_ms: Vec<f64>,
    perf_gpu_samples: Vec<GpuProfileStats>,
}

impl ReviewHarnesses {
    pub(super) fn from_env(race_camera: &mut usize) -> Self {
        let perf_bench_frames: Option<u32> = if cfg!(feature = "demo") {
            None
        } else {
            std::env::var("CMR2_PERF_BENCH")
                .ok()
                .and_then(|s| s.trim().parse::<u32>().ok())
                .filter(|&n| n > 0)
        };
        #[cfg(not(feature = "demo"))]
        let cockpit_dir = {
            let dir = std::env::var_os("CMR2_COCKPIT_REVIEW").map(PathBuf::from);
            if let Some(d) = &dir {
                let _ = std::fs::create_dir_all(d);
                request_new_screen_size(1280.0, 720.0);
            }
            dir
        };
        #[cfg(not(feature = "demo"))]
        let sky_dir = {
            let dir = std::env::var_os("CMR2_SKY_REVIEW").map(PathBuf::from);
            if let Some(d) = &dir {
                let _ = std::fs::create_dir_all(d);
                request_new_screen_size(1280.0, 720.0);
            }
            dir
        };
        #[cfg(not(feature = "demo"))]
        let smoke_dir = {
            let dir = std::env::var_os("CMR2_SMOKE_REVIEW").map(PathBuf::from);
            if let Some(d) = &dir {
                let _ = std::fs::create_dir_all(d);
                request_new_screen_size(1280.0, 720.0);
            }
            dir
        };
        #[cfg(not(feature = "demo"))]
        let particles_dir = {
            let dir = std::env::var_os("CMR2_PARTICLES_REVIEW").map(PathBuf::from);
            if let Some(d) = &dir {
                let _ = std::fs::create_dir_all(d);
                request_new_screen_size(1280.0, 720.0);
            }
            dir
        };
        #[cfg(not(feature = "demo"))]
        let marks_dir = {
            let dir = std::env::var_os("CMR2_MARKS_REVIEW").map(PathBuf::from);
            if let Some(d) = &dir {
                let _ = std::fs::create_dir_all(d);
                request_new_screen_size(1280.0, 720.0);
            }
            dir
        };
        #[cfg(not(feature = "demo"))]
        let lens_dir = {
            let dir = std::env::var_os("CMR2_LENS_REVIEW").map(PathBuf::from);
            if let Some(d) = &dir {
                let _ = std::fs::create_dir_all(d);
                request_new_screen_size(1280.0, 720.0);
            }
            dir
        };
        #[cfg(not(feature = "demo"))]
        let cloth_dir = {
            let dir = std::env::var_os("CMR2_CLOTH_REVIEW").map(PathBuf::from);
            if let Some(d) = &dir {
                let _ = std::fs::create_dir_all(d);
                request_new_screen_size(1280.0, 720.0);
            }
            dir
        };
        #[cfg(not(feature = "demo"))]
        let lights_dir = {
            let dir = std::env::var_os("CMR2_LIGHTS_REVIEW").map(PathBuf::from);
            if let Some(d) = &dir {
                let _ = std::fs::create_dir_all(d);
                request_new_screen_size(1280.0, 720.0);
            }
            dir
        };
        #[cfg(not(feature = "demo"))]
        let retro_dir = {
            let dir = std::env::var_os("CMR2_RETRO_REVIEW").map(PathBuf::from);
            if let Some(d) = &dir {
                let _ = std::fs::create_dir_all(d);
                request_new_screen_size(1280.0, 720.0);
            }
            dir
        };
        #[cfg(not(feature = "demo"))]
        let setup_dir = {
            let dir = std::env::var_os("CMR2_SETUP_REVIEW").map(PathBuf::from);
            if let Some(d) = &dir {
                let _ = std::fs::create_dir_all(d);
                request_new_screen_size(1280.0, 720.0);
            }
            dir
        };
        #[cfg(not(feature = "demo"))]
        let grip_dir = {
            let dir = std::env::var_os("CMR2_GRIP_REVIEW").map(PathBuf::from);
            if let Some(d) = &dir {
                let _ = std::fs::create_dir_all(d);
                request_new_screen_size(1280.0, 720.0);
            }
            dir
        };
        let perf_bench_cam = std::env::var("CMR2_BENCH_CAMERA")
            .ok()
            .map(|s| s.trim().to_ascii_lowercase());
        if perf_bench_frames.is_some() {
            if let Ok(sz) = std::env::var("CMR2_BENCH_SIZE")
                && let Some((w, h)) = sz.split_once('x')
                && let (Ok(w), Ok(h)) = (w.trim().parse::<f32>(), h.trim().parse::<f32>())
            {
                let scale = screen_dpi_scale().max(0.5);
                request_new_screen_size(w / scale, h / scale);
            } else {
                set_fullscreen(true);
            }
            if perf_bench_cam.as_deref() == Some("cockpit") {
                *race_camera = 2;
            } else if perf_bench_cam.as_deref() == Some("chase") {
                *race_camera = 1;
            }
        }
        Self {
            #[cfg(not(feature = "demo"))]
            cockpit_dir,
            #[cfg(not(feature = "demo"))]
            cockpit_frame: 0,
            #[cfg(not(feature = "demo"))]
            sky_dir,
            #[cfg(not(feature = "demo"))]
            sky_step: 0,
            #[cfg(not(feature = "demo"))]
            smoke_dir,
            #[cfg(not(feature = "demo"))]
            smoke_step: 0,
            #[cfg(not(feature = "demo"))]
            smoke_start_car: None,
            #[cfg(not(feature = "demo"))]
            particles_dir,
            #[cfg(not(feature = "demo"))]
            particles_step: 0,
            #[cfg(not(feature = "demo"))]
            particles_start_car: None,
            #[cfg(not(feature = "demo"))]
            marks_dir,
            #[cfg(not(feature = "demo"))]
            marks_step: 0,
            #[cfg(not(feature = "demo"))]
            marks_start_car: None,
            #[cfg(not(feature = "demo"))]
            lens_dir,
            #[cfg(not(feature = "demo"))]
            lens_step: 0,
            #[cfg(not(feature = "demo"))]
            cloth_dir,
            #[cfg(not(feature = "demo"))]
            cloth_step: 0,
            #[cfg(not(feature = "demo"))]
            lights_dir,
            #[cfg(not(feature = "demo"))]
            lights_step: 0,
            #[cfg(not(feature = "demo"))]
            retro_dir,
            #[cfg(not(feature = "demo"))]
            retro_step: 0,
            #[cfg(not(feature = "demo"))]
            setup_dir,
            #[cfg(not(feature = "demo"))]
            setup_step: 0,
            #[cfg(not(feature = "demo"))]
            grip_dir,
            #[cfg(not(feature = "demo"))]
            grip_step: 0,
            perf_bench_frames,
            perf_bench_idx: 0,
            perf_frame_ms: Vec::new(),
            perf_sim_ms: Vec::new(),
            perf_render_ms: Vec::new(),
            perf_present_ms: Vec::new(),
            perf_gpu_samples: Vec::new(),
        }
    }

    pub(super) fn is_active(&self) -> bool {
        let base = self.perf_bench_frames.is_some();
        #[cfg(not(feature = "demo"))]
        {
            base || self.cockpit_dir.is_some()
                || self.sky_dir.is_some()
                || self.smoke_dir.is_some()
                || self.particles_dir.is_some()
                || self.marks_dir.is_some()
                || self.lens_dir.is_some()
                || self.cloth_dir.is_some()
                || self.lights_dir.is_some()
                || self.retro_dir.is_some()
                || self.setup_dir.is_some()
                || self.grip_dir.is_some()
        }
        #[cfg(feature = "demo")]
        {
            base
        }
    }

    pub(super) fn perf_bench_active(&self) -> bool {
        self.perf_bench_frames.is_some()
    }

    pub(super) fn cloth_review_active(&self) -> bool {
        #[cfg(not(feature = "demo"))]
        {
            self.cloth_dir.is_some()
        }
        #[cfg(feature = "demo")]
        {
            false
        }
    }

    #[allow(unused_variables)]
    pub(super) fn apply_cockpit_pose(&self, race_camera: &mut usize, render_car: &mut physics::Car) {
        #[cfg(not(feature = "demo"))]
        {
            if self.cockpit_dir.is_none() {
                return;
            }
            match self.cockpit_frame {
                0..=2 => {
                    *race_camera = 2;
                    render_car.steering = 0.0;
                }
                3..=4 => {
                    *race_camera = 2;
                    render_car.steering = 0.6 * suspension::STEERING_LOCK;
                }
                5..=7 => {
                    if self.cockpit_frame == 5 {
                        request_new_screen_size(1720.0, 720.0);
                    }
                    *race_camera = 2;
                    render_car.steering = 0.0;
                }
                _ => {
                    if self.cockpit_frame == 8 {
                        request_new_screen_size(1280.0, 720.0);
                    }
                    *race_camera = 1;
                    render_car.steering = 0.0;
                }
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn apply_scene_and_camera(
        &mut self,
        installed_stage: Option<Stage>,
        terrain: &Terrain,
        obstacles: &obstacles::Obstacles,
        props: &[Prop],
        scene: &mut Scene,
        particles: &mut effects::Effects,
        car: &mut physics::Car,
        previous_car: &mut physics::Car,
        render_car: &mut physics::Car,
        live_tuning: &mut live_tuning::LiveTuningState,
        grip_overlay: &mut grip_overlay::GripOverlayState,
        cam: &mut ReviewFrameCamera<'_>,
    ) -> ReviewFrameOverrides {
        #[allow(unused_mut)]
        let mut overrides = ReviewFrameOverrides::default();
        let _ = (&live_tuning, &grip_overlay);
        #[cfg(not(feature = "demo"))]
        if self.grip_dir.is_some() {
            // Roll forward cleanly for a few ticks on the first shot so the micro sparklines
            // show genuine texture variation instead of flat 1.000 lines.
            if self.grip_step == 0 {
                let fwd_ctrl = physics::Controls {
                    accelerate: 0.55,
                    ..physics::Controls::default()
                };
                grip_overlay.mode = grip_overlay::GripOverlayMode::Total;
                for _ in 0..90 {
                    let _ = car.step(
                        fwd_ctrl,
                        terrain,
                        obstacles.at(obstacles::BillboardBasis::new(Vec3::Z)),
                        &scene.collider,
                        scene.axles,
                    );
                    grip_overlay.push_sample(car);
                }
                *previous_car = *car;
            }
            let shot = self.grip_step / 2;
            grip_overlay.mode = match shot {
                0 => grip_overlay::GripOverlayMode::Total,
                1 => grip_overlay::GripOverlayMode::Macro,
                _ => grip_overlay::GripOverlayMode::Micro,
            };
            *render_car = *car;
            let fwd = car.forward();
            let fwd3 = vec3(fwd.x, 0.0, fwd.y);
            let dist_back = if shot >= 2 { 5.4 } else { 7.6 };
            let height = if shot >= 2 { 4.2 } else { 5.1 };
            let look_ahead = if shot >= 2 { 3.8 } else { 6.5 };
            let mut eye = car.position - fwd3 * dist_back + Vec3::Y * height;
            if let Some(g) = terrain.ground(eye.xz(), car.position.y) {
                eye.y = eye.y.max(g.height + 1.5);
            }
            *cam.camera_eye = eye;
            *cam.target = car.position + fwd3 * look_ahead + Vec3::Y * 0.2;
            *cam.up = Vec3::Y;
            *cam.fovy = 52.0_f32.to_radians();
            *cam.z_near = 0.2;
            *cam.view_forward = (*cam.target - *cam.camera_eye).normalize_or_zero();
            *cam.cockpit_view = false;
            *cam.mirrors_enabled = false;
        }
        #[cfg(not(feature = "demo"))]
        if self.setup_dir.is_some() {
            let shot = self.setup_step / 2;
            if self.setup_step == 0 {
                live_tuning.apply_review_showcase();
                live_tuning.working.apply_to(car, previous_car, &mut scene.axles, Some(terrain), true);
                // Seed realistic active telemetry so curves & bargraphs are visibly alive.
                car.powertrain.engine.spin = 4650.0 / super::engine::RPM_PER_RADIAN;
                car.powertrain.engine.boost = 0.72;
                car.powertrain.selected_gear = 3;
                car.powertrain.centre_pressure = 0.58;
                car.powertrain.diff_torque = [95.0, 62.0, 84.0];
                car.velocity = vec3(0.0, 0.0, 26.5);
                car.aero_loads = [78.0, 142.0];
                car.wheels[0].travel = 0.052;
                car.wheels[1].travel = -0.028;
                car.wheels[2].travel = 0.036;
                car.wheels[3].travel = -0.018;
                car.suspension_contacts[0].damper_speed = 0.42;
                car.suspension_contacts[0].damper_shaft_force = 1180.0;
                car.suspension_contacts[1].damper_speed = -0.24;
                car.suspension_contacts[1].damper_shaft_force = -1020.0;
                car.suspension_contacts[2].damper_speed = 0.28;
                car.suspension_contacts[2].damper_shaft_force = 780.0;
                car.suspension_contacts[3].damper_speed = -0.18;
                car.suspension_contacts[3].damper_shaft_force = -640.0;
                car.steering = 0.16;
                car.update_wheel_poses(scene.axles);
                *previous_car = *car;
            }
            *render_car = *car;
            let cfg = match shot {
                0..=5 => live_tuning::ReviewSetupConfig {
                    tab: live_tuning::TuningTab::from_index(shot as usize),
                    expert_mode: false,
                    dock: live_tuning::DockMode::Left,
                    comparing_stock: false,
                    staged_pending: false,
                    preset_drawer_open: false,
                },
                6..=11 => live_tuning::ReviewSetupConfig {
                    tab: live_tuning::TuningTab::from_index((shot - 6) as usize),
                    expert_mode: true,
                    dock: live_tuning::DockMode::Left,
                    comparing_stock: false,
                    staged_pending: false,
                    preset_drawer_open: false,
                },
                12 => live_tuning::ReviewSetupConfig {
                    tab: live_tuning::TuningTab::EngineTurbo,
                    expert_mode: false,
                    dock: live_tuning::DockMode::Right,
                    comparing_stock: true,
                    staged_pending: false,
                    preset_drawer_open: false,
                },
                13 => live_tuning::ReviewSetupConfig {
                    tab: live_tuning::TuningTab::Suspensions,
                    expert_mode: false,
                    dock: live_tuning::DockMode::Compact,
                    comparing_stock: false,
                    staged_pending: true,
                    preset_drawer_open: false,
                },
                14 => {
                    if self.setup_step % 2 == 0 {
                        request_new_screen_size(1720.0, 720.0);
                    }
                    live_tuning::ReviewSetupConfig {
                        tab: live_tuning::TuningTab::TransmissionDiffs,
                        expert_mode: true,
                        dock: live_tuning::DockMode::Left,
                        comparing_stock: false,
                        staged_pending: false,
                        preset_drawer_open: false,
                    }
                }
                15 => {
                    if self.setup_step % 2 == 0 {
                        request_new_screen_size(480.0, 800.0);
                    }
                    live_tuning::ReviewSetupConfig {
                        tab: live_tuning::TuningTab::ChassisAero,
                        expert_mode: false,
                        dock: live_tuning::DockMode::Left,
                        comparing_stock: false,
                        staged_pending: false,
                        preset_drawer_open: false,
                    }
                }
                16 => {
                    if self.setup_step % 2 == 0 {
                        request_new_screen_size(1280.0, 720.0);
                    }
                    live_tuning::ReviewSetupConfig {
                        tab: live_tuning::TuningTab::Suspensions,
                        expert_mode: false,
                        dock: live_tuning::DockMode::Left,
                        comparing_stock: false,
                        staged_pending: false,
                        preset_drawer_open: true,
                    }
                }
                _ => {
                    if self.setup_step % 2 == 0 {
                        request_new_screen_size(1920.0, 1080.0);
                    }
                    live_tuning::ReviewSetupConfig {
                        tab: live_tuning::TuningTab::Suspensions,
                        expert_mode: false,
                        dock: live_tuning::DockMode::Left,
                        comparing_stock: false,
                        staged_pending: false,
                        preset_drawer_open: false,
                    }
                }
            };
            live_tuning.set_review_override(Some(cfg));
            if cfg.staged_pending {
                live_tuning.applied = live_tuning.stock;
            } else {
                live_tuning.applied = live_tuning.working;
            }
            // Frame the rally car nicely on the open side opposite the Pitwall panel!
            scene.set_time_of_day(atmosphere::TimeOfDay::Morning);
            particles.set_weather(effects::Weather::Clear);
            *cam.cockpit_view = false;
            *cam.mirrors_enabled = false;
            let pose = render_car.pose();
            let shift_x = if cfg.dock == live_tuning::DockMode::Right {
                1.4
            } else {
                -1.4
            };
            *cam.camera_eye = pose.position + pose.rotation * vec3(3.4, 1.45, 4.4);
            if let Some(g) = terrain.ground(cam.camera_eye.xz(), cam.camera_eye.y + 3.0) {
                cam.camera_eye.y = cam.camera_eye.y.max(g.height + 0.85);
            }
            *cam.target = pose.position + pose.rotation * vec3(shift_x, 0.55, 0.2);
            *cam.up = Vec3::Y;
            *cam.fovy = 48.0_f32.to_radians();
            *cam.z_near = 0.12;
            *cam.view_forward = (*cam.target - *cam.camera_eye).normalize_or_zero();
        }
        #[cfg(not(feature = "demo"))]
        if self.cloth_dir.is_some() {
            let f9_pos = vec3(-354.1291, 9.509617, 1017.35944);
            let f9_heading = 4.1926928_f32;

            render_car.position = f9_pos;
            render_car.heading = f9_heading;
            render_car.velocity = Vec3::ZERO;
            if let Some(g) = terrain.ground(f9_pos.xz(), f9_pos.y + 1.5) {
                render_car.position.y = g.height;
            }
            *car = render_car.clone();
            previous_car.position = render_car.position;
            previous_car.heading = f9_heading;

            scene.set_time_of_day(atmosphere::TimeOfDay::Midday);
            particles.set_weather(effects::Weather::Clear);
            *cam.cockpit_view = false;
            *cam.mirrors_enabled = false;
            *cam.up = Vec3::Y;
            *cam.z_near = 0.12;
            *cam.camera_eye = vec3(-349.89685, 11.882737, 1020.61285);
            *cam.target = vec3(-356.3925, 10.22303, 1016.0644);
            *cam.fovy = camera::CHASE_FOVY;
            *cam.view_forward = (*cam.target - *cam.camera_eye).normalize_or_zero();

            if self.cloth_step == 0 {
                scene.reset_cloth();
            } else {
                scene.step_cloth(1.0 / 60.0, render_car.position);
            }
        }
        #[cfg(not(feature = "demo"))]
        if self.sky_dir.is_some() {
            let shot = self.sky_step / 2;
            if shot <= 5 {
                let (st, iso, w_override) = match shot {
                    0 => (Stage::SWEDEN, "2000-02-12T14:30+01:00", effects::Weather::Clear),
                    1 => (Stage::FINLAND, "2000-08-18T08:30+03:00", effects::Weather::Clear),
                    2 => (Stage::FINLAND, "2000-08-18T21:15+03:00", effects::Weather::Clear),
                    3 => (Stage::AUSTRALIA, "2000-11-11T21:45+08:00", effects::Weather::Clear),
                    4 => (Stage::FRANCE, "2000-09-29T21:30+02:00", effects::Weather::Clear),
                    _ => (Stage::UK, "2000-11-25T19:30+00:00", effects::Weather::Mist),
                };
                let dt = astronomy::CivilDateTime::parse_iso(iso, 0);
                scene.set_sky_review_override(Some(st), dt);
                particles.set_weather(w_override);
                let cel = scene.current_celestial_state(particles);
                if self.sky_step % 2 == 1 {
                    eprintln!(
                        "SKY_REVIEW shot={shot} iso={iso} sun_elev={:.1}° moon_elev={:.1}° moon_phase={:.0}% sun_diam={:.3}° moon_diam={:.3}°",
                        cel.sun_dir.y.asin().to_degrees(),
                        cel.moon_dir.y.asin().to_degrees(),
                        cel.moon_phase_fraction * 100.0,
                        cel.sun_angular_radius_rad.to_degrees() * 2.0,
                        cel.moon_angular_radius_rad.to_degrees() * 2.0,
                    );
                }
                let aim = match shot {
                    0 => cel.moon_dir,
                    1 => cel.sun_dir,
                    2 => vec3(cel.sun_dir.x, 0.14, cel.sun_dir.z).normalize_or_zero(),
                    3 => cel.moon_dir,
                    4 => {
                        let gc = cel.world_to_galactic.transpose() * Vec3::X;
                        let cyg = cel.world_to_galactic.transpose() * Vec3::Y;
                        let pick = if gc.y > 0.22 { gc } else { cyg };
                        vec3(pick.x, pick.y.clamp(0.28, 0.72), pick.z).normalize_or_zero()
                    }
                    _ => vec3(0.25, 0.36, 0.90).normalize_or_zero(),
                };
                *cam.camera_eye = render_car.position + vec3(0.0, 28.0, 0.0);
                *cam.target = *cam.camera_eye + aim * 40.0;
                *cam.up = Vec3::Y;
                *cam.fovy = match shot {
                    0 | 3 => 32.0_f32.to_radians(),
                    _ => 57.0_f32.to_radians(),
                };
            } else if shot == 6 {
                scene.set_sky_review_override(None, None);
                scene.set_time_of_day(atmosphere::TimeOfDay::GoldenHour);
                particles.set_weather(effects::Weather::Clear);
                let cel = scene.current_celestial_state(particles);
                if self.sky_step % 2 == 1 {
                    let ridge_deg = scene.horizon_elevation_deg_at(cel.sun_dir);
                    let sun_az = cel.sun_dir.x.atan2(cel.sun_dir.z).to_degrees();
                    eprintln!(
                        "SKY_REVIEW shot=6 golden_hour_eye sun_elev={:.2}° ridge_elev={:.2}° sun_az={:.1}°",
                        cel.sun_dir.y.asin().to_degrees(),
                        ridge_deg,
                        sun_az,
                    );
                }
                let aim = vec3(cel.sun_dir.x, cel.sun_dir.y.max(0.06), cel.sun_dir.z)
                    .normalize_or_zero();
                *cam.camera_eye = render_car.position + vec3(0.0, 1.55, 0.0);
                *cam.target = *cam.camera_eye + aim * 40.0;
                *cam.up = Vec3::Y;
                *cam.fovy = 55.0_f32.to_radians();
            } else {
                scene.set_sky_review_override(None, None);
                scene.set_time_of_day(atmosphere::TimeOfDay::Night);
                particles.set_weather(effects::Weather::Clear);
                let _ = scene.current_celestial_state(particles);
                let pose = render_car.pose();
                *cam.camera_eye = pose.position + pose.rotation * vec3(4.2, 1.75, -5.8);
                *cam.target = pose.position + pose.rotation * vec3(0.0, 0.75, 1.5);
                *cam.up = Vec3::Y;
                *cam.fovy = 52.0_f32.to_radians();
            }
            *cam.view_forward = (*cam.target - *cam.camera_eye).normalize_or_zero();
        }
        #[cfg(not(feature = "demo"))]
        if self.lens_dir.is_some() {
            let shot = self.lens_step / 2;
            *cam.cockpit_view = false;
            *cam.mirrors_enabled = false;
            crate::gfx::lens_ui::set_review_force_open(shot == 9);
            match shot {
                0 | 1 | 9 => {
                    set_lens_effects_review_override(if shot == 1 {
                        Some(false)
                    } else {
                        Some(true)
                    });
                    scene.set_sky_review_override(None, None);
                    scene.set_time_of_day(atmosphere::TimeOfDay::GoldenHour);
                    particles.set_weather(effects::Weather::Clear);
                    let cel = scene.current_celestial_state(particles);
                    let sun_dir_w = cel.sun_dir.normalize_or_zero();
                    let aim = vec3(sun_dir_w.x, (sun_dir_w.y - 0.12).max(-0.08), sun_dir_w.z)
                        .normalize_or_zero();
                    let right = aim.cross(Vec3::Y).normalize_or_zero();
                    *cam.camera_eye =
                        render_car.position + Vec3::Y * 1.45 - aim * 4.8 + right * 0.55;
                    *cam.target = render_car.position + Vec3::Y * 1.55 + aim * 24.0 + right * 4.2;
                    *cam.up = Vec3::Y;
                    *cam.fovy = camera::CHASE_FOVY;
                    *cam.z_near = 0.12;
                }
                2 | 3 => {
                    set_lens_effects_review_override(Some(true));
                    scene.set_sky_review_override(None, None);
                    scene.set_time_of_day(atmosphere::TimeOfDay::GoldenHour);
                    particles.set_weather(effects::Weather::Clear);
                    let cel = scene.current_celestial_state(particles);
                    let sun_yaw = cel.sun_dir.x.atan2(cel.sun_dir.z);
                    render_car.heading = sun_yaw;
                    let pose = render_car.pose();
                    let eye_local = if shot == 2 {
                        scene.cockpit_eye() - Vec3::Y * 0.08
                    } else {
                        scene.cockpit_eye()
                    };
                    *cam.camera_eye = pose.position + pose.rotation * eye_local;
                    let fwd = pose.rotation * Vec3::Z;
                    let up_c = pose.rotation * Vec3::Y;
                    let pitch_off = if shot == 2 { 0.04 } else { -0.04 };
                    *cam.target = *cam.camera_eye + (fwd + up_c * pitch_off).normalize_or_zero() * 20.0;
                    *cam.up = up_c;
                    *cam.fovy = camera::COCKPIT_FOVY;
                    *cam.z_near = 0.05;
                    *cam.cockpit_view = true;
                }
                4 => {
                    set_lens_effects_review_override(Some(true));
                    scene.set_sky_review_override(None, None);
                    scene.set_time_of_day(atmosphere::TimeOfDay::Midday);
                    particles.set_weather(effects::Weather::Clear);
                }
                5 => {
                    set_lens_effects_review_override(Some(true));
                    scene.set_sky_review_override(None, None);
                    scene.set_time_of_day(atmosphere::TimeOfDay::Night);
                    particles.set_weather(effects::Weather::Clear);
                }
                6 => {
                    set_lens_effects_review_override(Some(true));
                    scene.set_sky_review_override(None, None);
                    scene.set_time_of_day(atmosphere::TimeOfDay::Afternoon);
                    particles.set_weather(effects::Weather::Rain(0.92));
                }
                7 => {
                    set_lens_effects_review_override(Some(true));
                    overrides.lens_profile = Some(LensCameraProfile::ReplayTv);
                    scene.set_sky_review_override(None, None);
                    scene.set_time_of_day(atmosphere::TimeOfDay::GoldenHour);
                    particles.set_weather(effects::Weather::Clear);
                    let cel = scene.current_celestial_state(particles);
                    let sun_horiz = vec3(cel.sun_dir.x, 0.0, cel.sun_dir.z).normalize_or_zero();
                    let right = sun_horiz.cross(Vec3::Y).normalize_or_zero();
                    *cam.camera_eye =
                        render_car.position - sun_horiz * 8.5 + right * 2.4 + Vec3::Y * 1.45;
                    if let Some(g) = terrain.ground(cam.camera_eye.xz(), render_car.position.y) {
                        cam.camera_eye.y = cam.camera_eye.y.max(g.height + 1.35);
                    }
                    *cam.target = render_car.position + Vec3::Y * 0.78;
                    *cam.up = Vec3::Y;
                    *cam.fovy = 30.0_f32.to_radians();
                    *cam.z_near = 0.15;
                }
                _ => {
                    set_lens_effects_review_override(Some(true));
                    overrides.lens_heat = Some(1.0);
                    scene.set_sky_review_override(None, None);
                    scene.set_time_of_day(atmosphere::TimeOfDay::GoldenHour);
                    particles.set_weather(effects::Weather::Clear);
                    let pose = render_car.pose();
                    *cam.camera_eye = pose.position + pose.rotation * vec3(-1.35, 0.55, -3.55);
                    *cam.target = pose.position + pose.rotation * vec3(-0.35, 0.30, -0.80);
                    *cam.up = Vec3::Y;
                    *cam.fovy = 48.0_f32.to_radians();
                    *cam.z_near = 0.10;
                }
            }
            *cam.view_forward = (*cam.target - *cam.camera_eye).normalize_or_zero();
        }
        #[cfg(not(feature = "demo"))]
        if self.smoke_dir.is_some() {
            let is_sweden = installed_stage == Some(Stage::SWEDEN);
            let shot = self.smoke_step / 2;
            if self.smoke_step == 0 {
                self.smoke_start_car = Some(*car);
                particles.reset();
                particles.set_weather(effects::Weather::Clear);
                for _ in 0..220 {
                    let speed_kmh = car.velocity.length() * 3.6;
                    let drive_ctrl = physics::Controls {
                        accelerate: if speed_kmh < 17.5 {
                            0.85
                        } else if speed_kmh < 19.0 {
                            0.35
                        } else {
                            0.0
                        },
                        ..Default::default()
                    };
                    let prev_pose = car.pose();
                    let fwd = car.forward();
                    let bb = obstacles::BillboardBasis::new(vec3(fwd.x, 0.0, fwd.y));
                    car.step(drive_ctrl, terrain, obstacles.at(bb), &scene.collider, scene.axles);
                    particles.tick(
                        car,
                        terrain,
                        car.position - vec3(fwd.x, 0.0, fwd.y) * 6.0,
                        true,
                        Some(effects::ParticleScene {
                            previous_car: prev_pose,
                            collider: &scene.collider,
                            scenery: obstacles.at(bb),
                            props,
                        }),
                    );
                }
            } else if self.smoke_step == 2 {
                if let Some(start) = self.smoke_start_car {
                    *car = start;
                }
                particles.reset();
                if is_sweden {
                    particles.set_weather(effects::Weather::Snow(0.65));
                } else {
                    particles.set_weather(effects::Weather::Clear);
                }
                let drive_ctrl = physics::Controls {
                    accelerate: 1.0,
                    ..Default::default()
                };
                let ticks = if is_sweden { 420 } else { 300 };
                for _ in 0..ticks {
                    let prev_pose = car.pose();
                    let fwd = car.forward();
                    let bb = obstacles::BillboardBasis::new(vec3(fwd.x, 0.0, fwd.y));
                    car.step(drive_ctrl, terrain, obstacles.at(bb), &scene.collider, scene.axles);
                    particles.tick(
                        car,
                        terrain,
                        car.position - vec3(fwd.x, 0.0, fwd.y) * 6.0,
                        true,
                        Some(effects::ParticleScene {
                            previous_car: prev_pose,
                            collider: &scene.collider,
                            scenery: obstacles.at(bb),
                            props,
                        }),
                    );
                }
            } else if !is_sweden && self.smoke_step == 4 {
                if let Some(start) = self.smoke_start_car {
                    *car = start;
                }
                particles.reset();
                particles.set_weather(effects::Weather::Clear);
                car.damage.radiator_steam_intensity = 0.88;
                car.damage.exhaust_smoke_intensity = 0.92;
                car.damage.electrical_smoke_intensity = 0.82;
                for _ in 0..240 {
                    let speed_kmh = car.velocity.length() * 3.6;
                    let drive_ctrl = physics::Controls {
                        accelerate: if speed_kmh < 48.0 {
                            0.85
                        } else if speed_kmh < 52.0 {
                            0.30
                        } else {
                            0.0
                        },
                        ..Default::default()
                    };
                    let prev_pose = car.pose();
                    let fwd = car.forward();
                    let bb = obstacles::BillboardBasis::new(vec3(fwd.x, 0.0, fwd.y));
                    car.step(drive_ctrl, terrain, obstacles.at(bb), &scene.collider, scene.axles);
                    particles.tick(
                        car,
                        terrain,
                        car.position - vec3(fwd.x, 0.0, fwd.y) * 6.0,
                        true,
                        Some(effects::ParticleScene {
                            previous_car: prev_pose,
                            collider: &scene.collider,
                            scenery: obstacles.at(bb),
                            props,
                        }),
                    );
                }
            }
            *previous_car = *car;
            *render_car = *car;
            if is_sweden {
                match shot {
                    0 => {
                        scene.set_time_of_day(atmosphere::TimeOfDay::Morning);
                        particles.set_weather(effects::Weather::Clear);
                    }
                    1 => {
                        scene.set_time_of_day(atmosphere::TimeOfDay::Night);
                        particles.set_weather(effects::Weather::Snow(0.65));
                    }
                    2 => {
                        scene.set_time_of_day(atmosphere::TimeOfDay::GoldenHour);
                        particles.set_weather(effects::Weather::Clear);
                    }
                    _ => {
                        scene.set_time_of_day(atmosphere::TimeOfDay::Morning);
                        particles.set_weather(effects::Weather::Clear);
                    }
                }
            } else {
                scene.set_time_of_day(atmosphere::TimeOfDay::Morning);
                particles.set_weather(effects::Weather::Clear);
            }
            let pose = render_car.pose();
            if shot == 3 {
                *cam.cockpit_view = true;
                *cam.mirrors_enabled = true;
                let eye_local = scene.cockpit_eye();
                *cam.camera_eye = pose.position + pose.rotation * eye_local;
                *cam.target = *cam.camera_eye + pose.rotation * vec3(0.0, -0.04, 12.0);
                *cam.up = pose.rotation * Vec3::Y;
                *cam.fovy = 58.0_f32.to_radians();
            } else {
                *cam.cockpit_view = false;
                *cam.mirrors_enabled = false;
                let (offset, look_offset) = if shot == 0 {
                    (vec3(4.5, 1.9, -6.2), vec3(0.0, 0.70, -1.6))
                } else if !is_sweden && shot == 2 {
                    (vec3(-4.6, 2.05, -2.8), vec3(0.0, 0.72, 0.1))
                } else {
                    (vec3(5.4, 2.0, -7.6), vec3(0.0, 0.75, -2.4))
                };
                *cam.camera_eye = pose.position + pose.rotation * offset;
                if let Some(g) = terrain.ground(cam.camera_eye.xz(), cam.camera_eye.y + 4.0) {
                    cam.camera_eye.y = cam.camera_eye.y.max(g.height + 1.15);
                }
                *cam.target = pose.position + pose.rotation * look_offset;
                *cam.up = Vec3::Y;
                *cam.fovy = 52.0_f32.to_radians();
            }
            *cam.view_forward = (*cam.target - *cam.camera_eye).normalize_or_zero();
        }
        #[cfg(not(feature = "demo"))]
        if self.particles_dir.is_some() {
            if self.particles_start_car.is_none() {
                self.particles_start_car = Some(*car);
            }
            let is_sweden = installed_stage == Some(Stage::SWEDEN);
            let is_uk = installed_stage == Some(Stage::UK);
            let step = self.particles_step;
            let (shot_idx, local_f) = if is_sweden || is_uk {
                (0u32, step)
            } else {
                (step / 52, step % 52)
            };
            let is_pause_frame = !is_sweden && !is_uk && shot_idx == 4 && local_f >= 45;

            if local_f == 0 {
                if let Some(start) = self.particles_start_car {
                    *car = start;
                }
                particles.reset();
                reset_gpu_particles();
                // Pre-accelerate car ~1.5s so each shot immediately starts at rally speed.
                let init_weather = if is_uk {
                    effects::Weather::Rain(0.90)
                } else if !is_sweden && matches!(shot_idx, 1 | 3) {
                    effects::Weather::Rain(if shot_idx == 1 { 0.85 } else { 0.75 })
                } else {
                    effects::Weather::Clear
                };
                particles.set_weather(init_weather);
                for t in 0..140 {
                    let ctrl = if !is_sweden && !is_uk && shot_idx == 0 && t > 110 {
                        physics::Controls {
                            accelerate: 1.0,
                            steer: 0.42,
                            handbrake: false,
                            ..Default::default()
                        }
                    } else {
                        physics::Controls {
                            accelerate: 1.0,
                            ..Default::default()
                        }
                    };
                    let prev_pose = car.pose();
                    let fwd = car.forward();
                    let bb = obstacles::BillboardBasis::new(vec3(fwd.x, 0.0, fwd.y));
                    car.step(ctrl, terrain, obstacles.at(bb), &scene.collider, scene.axles);
                    particles.tick(
                        car,
                        terrain,
                        car.position - vec3(fwd.x, 0.0, fwd.y) * 6.0,
                        true,
                        Some(effects::ParticleScene {
                            previous_car: prev_pose,
                            collider: &scene.collider,
                            scenery: obstacles.at(bb),
                            props,
                        }),
                    );
                }
            } else if !is_pause_frame {
                // Step 2 physics ticks per rendered frame so GPU simulation evolves smoothly.
                for _ in 0..2 {
                    let ctrl = if !is_sweden && !is_uk && shot_idx == 0 {
                        physics::Controls {
                            accelerate: 0.85,
                            steer: if local_f % 30 < 15 { 0.42 } else { -0.42 },
                            ..Default::default()
                        }
                    } else if is_sweden {
                        physics::Controls {
                            accelerate: 0.90,
                            steer: if local_f % 26 < 13 { 0.35 } else { -0.35 },
                            ..Default::default()
                        }
                    } else if !is_sweden && !is_uk && shot_idx == 2 {
                        physics::Controls {
                            brake: if local_f > 20 { 0.85 } else { 0.0 },
                            accelerate: if local_f <= 20 { 1.0 } else { 0.0 },
                            ..Default::default()
                        }
                    } else {
                        physics::Controls {
                            accelerate: 1.0,
                            ..Default::default()
                        }
                    };
                    let prev_pose = car.pose();
                    let fwd = car.forward();
                    let bb = obstacles::BillboardBasis::new(vec3(fwd.x, 0.0, fwd.y));
                    car.step(ctrl, terrain, obstacles.at(bb), &scene.collider, scene.axles);
                    particles.tick(
                        car,
                        terrain,
                        car.position - vec3(fwd.x, 0.0, fwd.y) * 6.0,
                        true,
                        Some(effects::ParticleScene {
                            previous_car: prev_pose,
                            collider: &scene.collider,
                            scenery: obstacles.at(bb),
                            props,
                        }),
                    );
                    if !is_sweden && !is_uk && shot_idx == 2 && local_f >= 24 && local_f % 2 == 0 {
                        let pose = car.pose();
                        let scrape_pos = pose.position + pose.rotation * vec3(0.75, 0.16, -1.0);
                        particles.emit_panel_sparks(
                            scrape_pos,
                            Vec3::Y,
                            car.velocity,
                            0.75,
                        );
                    }
                }
            }
            if is_uk {
                scene.set_time_of_day(atmosphere::TimeOfDay::Midday);
                particles.set_weather(effects::Weather::Rain(0.90));
            } else if is_sweden {
                scene.set_time_of_day(atmosphere::TimeOfDay::Morning);
                particles.set_weather(effects::Weather::Clear);
            } else {
                match shot_idx {
                    0 => {
                        scene.set_time_of_day(atmosphere::TimeOfDay::Morning);
                        particles.set_weather(effects::Weather::Clear);
                    }
                    1 => {
                        scene.set_time_of_day(atmosphere::TimeOfDay::Midday);
                        particles.set_weather(effects::Weather::Rain(0.85));
                    }
                    2 => {
                        scene.set_time_of_day(atmosphere::TimeOfDay::Night);
                        particles.set_weather(effects::Weather::Clear);
                        car.cockpit.brake = 1.0;
                        car.powertrain.set_service_brake_pedal(1.0);
                    }
                    3 => {
                        scene.set_time_of_day(atmosphere::TimeOfDay::Midday);
                        particles.set_weather(effects::Weather::Rain(0.75));
                    }
                    _ => {
                        scene.set_time_of_day(atmosphere::TimeOfDay::Morning);
                        particles.set_weather(effects::Weather::Clear);
                    }
                }
            }
            overrides.particles_dt = Some(if is_pause_frame { 0.0 } else { 2.0 * (1.0 / 120.0) });
            *previous_car = *car;
            *render_car = *car;
            let pose = render_car.pose();
            if !is_sweden && !is_uk && shot_idx == 3 {
                *cam.cockpit_view = true;
                *cam.mirrors_enabled = true;
                let eye_local = scene.cockpit_eye();
                *cam.camera_eye = pose.position + pose.rotation * eye_local;
                *cam.target = *cam.camera_eye + pose.rotation * vec3(0.0, -0.04, 14.0);
                *cam.up = pose.rotation * Vec3::Y;
                *cam.fovy = 58.0_f32.to_radians();
            } else {
                *cam.cockpit_view = false;
                *cam.mirrors_enabled = false;
                let (offset, look_offset) = if is_uk || (!is_sweden && shot_idx == 0) {
                    (vec3(4.2, 1.55, -5.8), vec3(0.0, 0.45, -1.2))
                } else if !is_sweden && shot_idx == 2 {
                    (vec3(3.6, 1.45, -5.4), vec3(0.2, 0.40, -0.6))
                } else {
                    (vec3(4.8, 1.95, -6.9), vec3(0.0, 0.55, -1.6))
                };
                *cam.camera_eye = pose.position + pose.rotation * offset;
                if let Some(g) = terrain.ground(cam.camera_eye.xz(), cam.camera_eye.y + 4.0) {
                    cam.camera_eye.y = cam.camera_eye.y.max(g.height + 0.95);
                }
                *cam.target = pose.position + pose.rotation * look_offset;
                *cam.up = Vec3::Y;
                *cam.fovy = 52.0_f32.to_radians();
            }
            *cam.view_forward = (*cam.target - *cam.camera_eye).normalize_or_zero();
        }
        #[cfg(not(feature = "demo"))]
        if self.marks_dir.is_some() {
            let shot = self.marks_step / 2;
            if self.marks_step == 0 || self.marks_step == 6 {
                if self.marks_start_car.is_none() {
                    self.marks_start_car = Some(*car);
                }
                if let Some(start) = self.marks_start_car {
                    *car = start;
                }
                particles.reset();
                scene.set_time_of_day(atmosphere::TimeOfDay::Morning);
                if self.marks_step == 6 {
                    particles.set_weather(effects::Weather::Rain(0.75));
                } else {
                    particles.set_weather(effects::Weather::Clear);
                }
                // Accelerate straight, do a brief handbrake flick + hard brake on-road so tracks are long and clear.
                let total_ticks = 300_u32;
                for tick in 0..total_ticks {
                    let drive_ctrl = if tick < 180 {
                        physics::Controls {
                            accelerate: 1.0,
                            ..Default::default()
                        }
                    } else if tick < 230 {
                        physics::Controls {
                            accelerate: 0.4,
                            steer: 0.28,
                            handbrake: true,
                            ..Default::default()
                        }
                    } else if tick < 285 {
                        physics::Controls {
                            brake: 1.0,
                            ..Default::default()
                        }
                    } else {
                        physics::Controls {
                            accelerate: 0.8,
                            ..Default::default()
                        }
                    };
                    let prev_pose = car.pose();
                    let fwd = car.forward();
                    let bb = obstacles::BillboardBasis::new(vec3(fwd.x, 0.0, fwd.y));
                    car.step(drive_ctrl, terrain, obstacles.at(bb), &scene.collider, scene.axles);
                    particles.tick(
                        car,
                        terrain,
                        car.position - vec3(fwd.x, 0.0, fwd.y) * 6.0,
                        true,
                        Some(effects::ParticleScene {
                            previous_car: prev_pose,
                            collider: &scene.collider,
                            scenery: obstacles.at(bb),
                            props,
                        }),
                    );
                }
                *previous_car = *car;
                *render_car = *car;
            }
            let pose = render_car.pose();
            *cam.cockpit_view = false;
            *cam.mirrors_enabled = false;
            let (offset, look_offset, fov_deg) = match shot {
                0 => (vec3(2.8, 3.2, -9.5), vec3(0.0, 0.15, -3.2), 54.0_f32),
                1 => (vec3(1.1, 1.45, -5.2), vec3(-0.2, 0.05, -2.5), 48.0_f32),
                2 => (vec3(-2.6, 5.8, -11.0), vec3(0.0, 0.0, -5.0), 56.0_f32),
                _ => (vec3(1.2, 1.55, -5.6), vec3(-0.2, 0.05, -2.6), 48.0_f32),
            };
            *cam.camera_eye = pose.position + pose.rotation * offset;
            if let Some(g) = terrain.ground(cam.camera_eye.xz(), cam.camera_eye.y + 4.0) {
                cam.camera_eye.y = cam.camera_eye.y.max(g.height + 0.9);
            }
            *cam.target = pose.position + pose.rotation * look_offset;
            *cam.up = Vec3::Y;
            *cam.fovy = fov_deg.to_radians();
            *cam.view_forward = (*cam.target - *cam.camera_eye).normalize_or_zero();
        }
        #[cfg(not(feature = "demo"))]
        if self.lights_dir.is_some() {
            let shot = self.lights_step / 2;
            render_car.cockpit.brake = 0.0;
            render_car.powertrain.set_service_brake_pedal(0.0);
            if shot == 5 && self.lights_step % 2 == 0 {
                scene.apply_left_headlight_damage_for_review();
            } else if shot != 5 {
                scene.reset_shell_for_review();
            }
            match shot {
                0 => {
                    scene.set_time_of_day(atmosphere::TimeOfDay::Night);
                    particles.set_weather(effects::Weather::Clear);
                }
                1 => {
                    scene.set_time_of_day(atmosphere::TimeOfDay::Night);
                    particles.set_weather(effects::Weather::Clear);
                    render_car.cockpit.brake = 1.0;
                    render_car.powertrain.set_service_brake_pedal(1.0);
                }
                2 => {
                    scene.set_time_of_day(atmosphere::TimeOfDay::Night);
                    particles.set_weather(effects::Weather::Clear);
                }
                3 => {
                    scene.set_time_of_day(atmosphere::TimeOfDay::Night);
                    particles.set_weather(effects::Weather::Clear);
                }
                4 => {
                    scene.set_time_of_day(atmosphere::TimeOfDay::Twilight);
                    particles.set_weather(effects::Weather::Rain(0.7));
                }
                6 => {
                    scene.set_time_of_day(atmosphere::TimeOfDay::Night);
                    particles.set_weather(effects::Weather::Rain(0.85));
                }
                _ => {
                    scene.set_time_of_day(atmosphere::TimeOfDay::Night);
                    particles.set_weather(effects::Weather::Clear);
                }
            }
            let pose = render_car.pose();
            if shot == 3 {
                *cam.cockpit_view = true;
                *cam.mirrors_enabled = true;
                let eye_local = scene.cockpit_eye();
                *cam.camera_eye = pose.position + pose.rotation * eye_local;
                *cam.target = *cam.camera_eye + pose.rotation * vec3(0.0, -0.06, 16.0);
                *cam.up = pose.rotation * Vec3::Y;
                *cam.fovy = 58.0_f32.to_radians();
            } else {
                *cam.cockpit_view = false;
                *cam.mirrors_enabled = false;
                let (offset, look_offset) = match shot {
                    0 => (vec3(-2.6, 2.1, -6.2), vec3(0.0, 0.35, 10.0)),
                    1 => (vec3(1.8, 1.45, -5.2), vec3(0.0, 0.55, 0.0)),
                    2 => (vec3(2.8, 0.95, 4.6), vec3(0.0, 0.45, 0.8)),
                    4 => (vec3(-2.8, 1.85, -5.8), vec3(0.0, 0.35, 8.0)),
                    6 => (vec3(3.4, 1.15, 6.2), vec3(0.0, 0.40, 1.6)),
                    _ => (vec3(2.6, 1.15, 5.2), vec3(0.0, 0.45, 1.2)),
                };
                *cam.camera_eye = pose.position + pose.rotation * offset;
                if let Some(g) = terrain.ground(cam.camera_eye.xz(), cam.camera_eye.y + 4.0) {
                    cam.camera_eye.y = cam.camera_eye.y.max(g.height + 0.55);
                }
                *cam.target = pose.position + pose.rotation * look_offset;
                *cam.up = Vec3::Y;
                *cam.fovy = 52.0_f32.to_radians();
            }
            *cam.view_forward = (*cam.target - *cam.camera_eye).normalize_or_zero();
        }
        #[cfg(not(feature = "demo"))]
        if self.retro_dir.is_some() {
            // Finland 1 big chevron obj#20: center=(-169.63, 2.55, 503.31), front face normal=(+1, 0, 0).
            let sign_pos = vec3(-169.63, 2.55, 503.31);
            let sign_n = vec3(1.0, 0.0, 0.0);
            let shot = self.retro_step / 2;

            // Place the car along the sign's front normal facing the chevron directly (heading = -PI/2 -> fwd = (-1, 0, 0)).
            let (dist_m, lateral_m, yaw_offset, tod, is_cockpit) = match shot {
                0 => (45.0_f32, 0.0_f32, 0.0_f32, atmosphere::TimeOfDay::Night, true),
                1 => (22.0, 0.0, 0.0, atmosphere::TimeOfDay::Night, true),
                2 => (9.0, 0.0, 0.0, atmosphere::TimeOfDay::Night, true),
                3 => (22.0, 0.0, 0.0, atmosphere::TimeOfDay::Night, false),
                4 => (22.0, 0.0, 0.0, atmosphere::TimeOfDay::Twilight, true),
                5 => (12.0, 0.0, 0.0, atmosphere::TimeOfDay::GoldenHour, true),
                6 => (-16.0, 6.0, 0.35, atmosphere::TimeOfDay::Night, false),
                _ => (14.0, 0.0, 0.0, atmosphere::TimeOfDay::Night, false),
            };
            let right_axis = Vec3::Y.cross(sign_n).normalize();
            let mut car_pos = sign_pos + sign_n * dist_m + right_axis * lateral_m;
            if let Some(g) = terrain.ground(car_pos.xz(), sign_pos.y + 8.0) {
                car_pos.y = g.height;
            } else {
                car_pos.y = sign_pos.y - 1.2;
            }
            let fwd_to_sign = (sign_pos - car_pos).xz().normalize_or_zero();
            let heading = fwd_to_sign.x.atan2(fwd_to_sign.y) + yaw_offset;
            render_car.position = car_pos;
            render_car.heading = heading;
            render_car.velocity = Vec3::ZERO;
            *car = render_car.clone();
            previous_car.position = car_pos;
            previous_car.heading = heading;

            scene.set_time_of_day(tod);
            particles.set_weather(effects::Weather::Clear);
            *cam.z_near = 0.12;
            if shot == 6 {
                // Backface / grazing angle verification: camera behind the chevron looking back toward it.
                *cam.cockpit_view = false;
                *cam.mirrors_enabled = false;
                *cam.camera_eye = sign_pos - sign_n * 7.5 + right_axis * 2.5 + Vec3::Y * 0.6;
                *cam.target = sign_pos;
                *cam.up = Vec3::Y;
                *cam.fovy = 48.0_f32.to_radians();
            } else if shot == 7 {
                // Close-up honeycomb check: camera 4.5 m in front of the chevron while the car illuminates it from 14 m behind.
                *cam.cockpit_view = false;
                *cam.mirrors_enabled = false;
                *cam.camera_eye = sign_pos + sign_n * 4.5 + right_axis * 0.35 - Vec3::Y * 0.05;
                *cam.target = sign_pos;
                *cam.up = Vec3::Y;
                *cam.fovy = 40.0_f32.to_radians();
            } else if is_cockpit {
                *cam.cockpit_view = true;
                *cam.mirrors_enabled = true;
                let eye_local = scene.cockpit_eye();
                *cam.camera_eye = car_pos + render_car.pose().rotation * eye_local;
                *cam.target = sign_pos - Vec3::Y * 0.15;
                *cam.up = render_car.pose().rotation * Vec3::Y;
                *cam.fovy = 48.0_f32.to_radians();
            } else {
                *cam.cockpit_view = false;
                *cam.mirrors_enabled = false;
                let pose = render_car.pose();
                *cam.camera_eye = pose.position + pose.rotation * vec3(0.0, 2.35, -6.5);
                if let Some(g) = terrain.ground(cam.camera_eye.xz(), cam.camera_eye.y + 4.0) {
                    cam.camera_eye.y = cam.camera_eye.y.max(g.height + 0.55);
                }
                *cam.target = sign_pos;
                *cam.up = Vec3::Y;
                *cam.fovy = 46.0_f32.to_radians();
            }
            *cam.view_forward = (*cam.target - *cam.camera_eye).normalize_or_zero();
        }
        overrides
    }

    pub(super) fn capture_before_present(&mut self, installed_stage: Option<Stage>) -> bool {
        #[cfg(not(feature = "demo"))]
        if let Some(dir) = &self.cockpit_dir {
            let capture_name = match self.cockpit_frame {
                2 => Some("cockpit_straight.png"),
                4 => Some("cockpit_turn_left.png"),
                7 => Some("cockpit_ultrawide.png"),
                10 => Some("chase_near.png"),
                _ => None,
            };
            if let Some(name) = capture_name {
                get_screen_data().export_png(&dir.join(name).to_string_lossy());
            }
            self.cockpit_frame += 1;
            if self.cockpit_frame > 10 {
                return true;
            }
        }
        #[cfg(not(feature = "demo"))]
        if let Some(dir) = &self.cloth_dir {
            let name = match self.cloth_step {
                0 => Some("01_t0_rest.png"),
                60 => Some("02_t10_calm_wind.png"),
                145 => Some("03_t24_calm_wind.png"),
                _ => None,
            };
            if let Some(name) = name {
                get_screen_data().export_png(&dir.join(name).to_string_lossy());
                eprintln!("[CLOTH_REVIEW] captured {name} (step={})", self.cloth_step);
            }
            self.cloth_step += 1;
            if self.cloth_step > 146 {
                return true;
            }
        }
        #[cfg(not(feature = "demo"))]
        if let Some(dir) = &self.lens_dir {
            if self.lens_step % 2 == 1 {
                let shot = self.lens_step / 2;
                let name = match shot {
                    0 => "01_exterior_golden_sun.png",
                    1 => "02_exterior_golden_sun_off.png",
                    2 => "03_cockpit_golden_sun.png",
                    3 => "04_cockpit_sun_occluded.png",
                    4 => "05_exterior_midday_clear.png",
                    5 => "06_night_clean.png",
                    6 => "07_exterior_rain_droplets.png",
                    7 => "08_replay_tv_dof_godrays.png",
                    8 => "09_exhaust_heat_haze.png",
                    _ => "10_reshade_ui_overlay.png",
                };
                get_screen_data().export_png(&dir.join(name).to_string_lossy());
            }
            self.lens_step += 1;
            if self.lens_step >= 20 {
                crate::gfx::lens_ui::set_review_force_open(false);
                set_lens_effects_review_override(None);
                return true;
            }
        }
        #[cfg(not(feature = "demo"))]
        if let Some(dir) = &self.sky_dir {
            if self.sky_step % 2 == 1 {
                let shot = self.sky_step / 2;
                let name = match shot {
                    0 => "01_day_moon_visible.png",
                    1 => "02_day_sun_exact.png",
                    2 => "03_twilight.png",
                    3 => "04_australia_full_moon.png",
                    4 => "05_milky_way_clear.png",
                    5 => "06_uk_humid_night.png",
                    6 => "07_finland_golden_hour_eye.png",
                    _ => "08_night_banners_check.png",
                };
                get_screen_data().export_png(&dir.join(name).to_string_lossy());
            }
            self.sky_step += 1;
            if self.sky_step >= 16 {
                return true;
            }
        }
        #[cfg(not(feature = "demo"))]
        if let Some(dir) = &self.smoke_dir {
            if self.smoke_step % 2 == 1 {
                let shot = self.smoke_step / 2;
                let is_sweden = installed_stage == Some(Stage::SWEDEN);
                let name = if is_sweden {
                    match shot {
                        0 => "00_sweden_low_speed.png",
                        1 => "01_sweden_night.png",
                        2 => "02_sweden_golden.png",
                        _ => "02b_sweden_cockpit_mirrors.png",
                    }
                } else {
                    match shot {
                        0 => "00_finland_low_speed.png",
                        1 => "03_finland_gravel_day.png",
                        2 => "04_damage_smokes.png",
                        _ => "05_cockpit_mirrors.png",
                    }
                };
                get_screen_data().export_png(&dir.join(name).to_string_lossy());
            }
            self.smoke_step += 1;
            if self.smoke_step >= 8 {
                return true;
            }
        }
        #[cfg(not(feature = "demo"))]
        if let Some(dir) = &self.particles_dir {
            let is_sweden = installed_stage == Some(Stage::SWEDEN);
            let is_uk = installed_stage == Some(Stage::UK);
            let step = self.particles_step;
            let name = if is_uk {
                (step == 48).then_some("uk_01_rain_mud.png")
            } else if is_sweden {
                (step == 48).then_some("swe_01_snow_wake.png")
            } else {
                let shot_idx = step / 52;
                let local_f = step % 52;
                match (shot_idx, local_f) {
                    (0, 48) => Some("fin_01_dry_gravel.png"),
                    (1, 48) => Some("fin_02_wet_gravel_rain.png"),
                    (2, 48) => Some("fin_03_night_headlights_sparks.png"),
                    (3, 48) => Some("fin_04_cockpit_mirrors.png"),
                    (4, 44) => Some("fin_05_chase_active.png"),
                    (4, 50) => Some("fin_06_chase_paused.png"),
                    _ => None,
                }
            };
            if let Some(n) = name {
                get_screen_data().export_png(&dir.join(n).to_string_lossy());
                eprintln!("[PARTICLES_REVIEW] captured {n} (step={step})");
            }
            self.particles_step += 1;
            let done = if is_uk || is_sweden {
                self.particles_step >= 50
            } else {
                self.particles_step >= 52 * 5
            };
            if done {
                return true;
            }
            return false;
        }
        #[cfg(not(feature = "demo"))]
        if let Some(dir) = &self.marks_dir {
            if self.marks_step % 2 == 1 {
                let shot = self.marks_step / 2;
                let name = match shot {
                    0 => "01_chase_tracks.png",
                    1 => "02_closeup_tracks.png",
                    2 => "03_top_angle_tracks.png",
                    _ => "04_wet_closeup_tracks.png",
                };
                get_screen_data().export_png(&dir.join(name).to_string_lossy());
            }
            self.marks_step += 1;
            if self.marks_step >= 8 {
                return true;
            }
        }
        #[cfg(not(feature = "demo"))]
        if let Some(dir) = &self.lights_dir {
            if self.lights_step % 2 == 1 {
                let shot = self.lights_step / 2;
                let name = match shot {
                    0 => "01_night_chase_road.png",
                    1 => "02_night_brake_dust.png",
                    2 => "03_night_front_optics.png",
                    3 => "04_night_cockpit.png",
                    4 => "05_twilight_rain_auto.png",
                    5 => "06_night_damaged_left.png",
                    _ => "07_night_rain_volumetric.png",
                };
                get_screen_data().export_png(&dir.join(name).to_string_lossy());
                if shot >= 6 {
                    return true;
                }
            }
            self.lights_step += 1;
            return false;
        }
        #[cfg(not(feature = "demo"))]
        if let Some(dir) = &self.retro_dir {
            if self.retro_step % 2 == 1 {
                let shot = self.retro_step / 2;
                let name = match shot {
                    0 => "01_night_far_cockpit.png",
                    1 => "02_night_mid_cockpit.png",
                    2 => "03_night_close_cockpit.png",
                    3 => "04_night_mid_chase.png",
                    4 => "05_twilight_low_beam.png",
                    5 => "06_golden_sun_behind.png",
                    6 => "07_night_backface_check.png",
                    _ => "08_closeup_honeycomb_check.png",
                };
                get_screen_data().export_png(&dir.join(name).to_string_lossy());
                eprintln!("[RETRO_REVIEW] captured {name} (shot={shot})");
                if shot >= 7 {
                    return true;
                }
            }
            self.retro_step += 1;
            return false;
        }
        #[cfg(not(feature = "demo"))]
        if let Some(dir) = &self.grip_dir {
            if self.grip_step % 2 == 1 {
                let shot = self.grip_step / 2;
                let name = match shot {
                    0 => "01-total.png",
                    1 => "02-macro.png",
                    _ => "03-micro.png",
                };
                get_screen_data().export_png(&dir.join(name).to_string_lossy());
                eprintln!("[GRIP_REVIEW] captured {name} (shot={shot})");
                if shot >= 2 {
                    return true;
                }
            }
            self.grip_step += 1;
            return false;
        }
        #[cfg(not(feature = "demo"))]
        if let Some(dir) = &self.setup_dir {
            if self.setup_step % 2 == 1 {
                let shot = self.setup_step / 2;
                let name = match shot {
                    0 => "01_suspensions_std.png",
                    1 => "02_geometry_tires_std.png",
                    2 => "03_transmission_diffs_std.png",
                    3 => "04_engine_turbo_std.png",
                    4 => "05_brakes_steering_std.png",
                    5 => "06_chassis_aero_std.png",
                    6 => "07_suspensions_exp.png",
                    7 => "08_geometry_tires_exp.png",
                    8 => "09_transmission_diffs_exp.png",
                    9 => "10_engine_turbo_exp.png",
                    10 => "11_brakes_steering_exp.png",
                    11 => "12_chassis_aero_exp.png",
                    12 => "13_right_dock_ab_stock.png",
                    13 => "14_compact_staged.png",
                    14 => "15_ultrawide.png",
                    15 => "16_portrait.png",
                    16 => "17_presets_drawer.png",
                    _ => "18_fullhd_1080p.png",
                };
                get_screen_data().export_png(&dir.join(name).to_string_lossy());
                eprintln!("[SETUP_REVIEW] captured {name} (shot={shot})");
                if shot >= 17 {
                    return true;
                }
            }
            self.setup_step += 1;
            return false;
        }
        let _ = installed_stage;
        false
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn record_perf_after_present(
        &mut self,
        stage_label: &str,
        cockpit_view: bool,
        frame_start: Instant,
        simulation_end: Instant,
        audio_parameters_end: Instant,
        camera_end: Instant,
        audio_end: Instant,
        render_end: Instant,
    ) -> bool {
        let Some(target_frames) = self.perf_bench_frames else {
            return false;
        };
        let now = Instant::now();
        const WARMUP: u32 = 20;
        const TS_FRAMES: u32 = 10;
        let total_ms = (now - frame_start).as_secs_f64() * 1000.0;
        let sim_ms = (simulation_end - frame_start).as_secs_f64() * 1000.0;
        let ren_ms = ((camera_end - audio_parameters_end) + (render_end - audio_end))
            .as_secs_f64()
            * 1000.0;
        let pres_ms = (now - render_end).as_secs_f64() * 1000.0;
        if self.perf_bench_idx >= WARMUP && self.perf_bench_idx < WARMUP + target_frames {
            self.perf_frame_ms.push(total_ms);
            self.perf_sim_ms.push(sim_ms);
            self.perf_render_ms.push(ren_ms);
            self.perf_present_ms.push(pres_ms);
        }
        if self.perf_bench_idx + 1 == WARMUP + target_frames {
            set_gpu_profile_consumer(ProfileConsumer::PerfBench, true);
        } else if self.perf_bench_idx >= WARMUP + target_frames {
            if let Some(st) = last_gpu_profile_stats() {
                self.perf_gpu_samples.push(st);
            }
        }
        self.perf_bench_idx += 1;
        if self.perf_bench_idx >= WARMUP + target_frames + TS_FRAMES {
            set_gpu_profile_consumer(ProfileConsumer::PerfBench, false);
            self.perf_frame_ms.sort_by(f64::total_cmp);
            let avg = |v: &[f64]| v.iter().sum::<f64>() / v.len().max(1) as f64;
            let p50 = self
                .perf_frame_ms
                .get(self.perf_frame_ms.len() / 2)
                .copied()
                .unwrap_or(0.0);
            let p95 = self
                .perf_frame_ms
                .get((self.perf_frame_ms.len() * 95) / 100)
                .copied()
                .unwrap_or(0.0);
            let mean_ms = avg(&self.perf_frame_ms);
            let fps = if mean_ms > 0.0 { 1000.0 / mean_ms } else { 0.0 };
            let cam_name = if cockpit_view { "cockpit" } else { "chase" };
            eprintln!(
                "[PERF_BENCH] stage={stage_label} cam={cam_name} view=Infinite frames={target_frames} | FPS={fps:.1} (mean={mean_ms:.3}ms p50={p50:.3}ms p95={p95:.3}ms) | cpu: sim={:.3}ms render={:.3}ms present={:.3}ms",
                avg(&self.perf_sim_ms),
                avg(&self.perf_render_ms),
                avg(&self.perf_present_ms),
            );
            if !self.perf_gpu_samples.is_empty() {
                let ts_samples: Vec<&GpuProfileStats> = self
                    .perf_gpu_samples
                    .iter()
                    .filter(|s| s.has_gpu_timestamps)
                    .collect();
                let s0 = ts_samples.first().copied().copied().unwrap_or(self.perf_gpu_samples[0]);
                let sample_slice: Vec<GpuProfileStats> = if ts_samples.is_empty() {
                    self.perf_gpu_samples.clone()
                } else {
                    ts_samples.into_iter().copied().collect()
                };
                let n = sample_slice.len() as f64;
                let sum = |f: fn(&GpuProfileStats) -> f64| -> f64 {
                    sample_slice.iter().map(f).sum::<f64>() / n
                };
                let sh0 = sum(|s| s.shadow_c0_ms);
                let sh1 = sum(|s| s.shadow_c1_ms);
                let mir = sum(|s| s.mirrors_ms);
                let main = sum(|s| s.main_3d_ms);
                let pcomp = sum(|s| s.particles_compute_ms);
                let post = sum(|s| s.post_process_ms);
                let p_taa = sum(|s| s.post_taa_ms);
                let p_ea = sum(|s| s.post_eye_adapt_ms);
                let p_bl = sum(|s| s.post_bloom_ms);
                let p_lf = sum(|s| s.post_lens_flare_ms);
                let p_sp = sum(|s| s.post_scene_spatial_ms);
                let tm = sum(|s| s.tonemap_ms);
                let ui = sum(|s| s.ui2d_ms);
                let bl = sum(|s| s.blit_ms);
                let gpu_tot = sh0 + sh1 + mir + main + pcomp + post + tm + ui + bl;
                eprintln!(
                    "[PERF_GPU] {}x{} msaa={}x taa={} rt={} hdr={} ts={} | draws: shadow={} ({} tris) mirror={} ({} tris) main={} ({} tris) ui={} dyn_verts={}",
                    s0.phys_width,
                    s0.phys_height,
                    s0.msaa_samples,
                    s0.taa_active,
                    s0.rt_active,
                    s0.hdr_active,
                    s0.has_gpu_timestamps,
                    s0.shadow_draws,
                    s0.shadow_tris,
                    s0.mirror_draws,
                    s0.mirror_tris,
                    s0.main_draws,
                    s0.main_tris,
                    s0.ui_draws,
                    s0.dyn_verts,
                );
                if s0.has_gpu_timestamps {
                    eprintln!(
                        "[PERF_TS] gpu_total={gpu_tot:.3}ms | shadow_c0={sh0:.3}ms shadow_c1={sh1:.3}ms mirrors={mir:.3}ms main_3d={main:.3}ms particles_compute={pcomp:.3}ms post={post:.3}ms (taa={p_taa:.3} ea={p_ea:.3} bloom={p_bl:.3} flare={p_lf:.3} spatial={p_sp:.3}) tonemap={tm:.3}ms ui2d={ui:.3}ms blit={bl:.3}ms"
                    );
                }
            }
            return true;
        }
        false
    }
}
