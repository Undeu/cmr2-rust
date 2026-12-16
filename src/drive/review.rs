use std::path::PathBuf;
use std::time::Instant;

use crate::gfx::*;

use super::{
    Stage, atmosphere, camera, effects, scene::Scene, obstacles, physics, props::Prop,
    suspension, terrain::Terrain,
};

#[cfg(not(feature = "demo"))]
use super::astronomy;

#[derive(Default)]
pub(super) struct ReviewFrameOverrides {
    #[cfg(not(feature = "demo"))]
    pub lens_profile: Option<LensCameraProfile>,
    #[cfg(not(feature = "demo"))]
    pub lens_heat: Option<f32>,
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
    cockpit_dir: Option<PathBuf>,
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
    lens_dir: Option<PathBuf>,
    #[cfg(not(feature = "demo"))]
    lens_step: u32,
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
        let cockpit_dir = std::env::var_os("CMR2_COCKPIT_REVIEW").map(PathBuf::from);
        if let Some(dir) = &cockpit_dir {
            let _ = std::fs::create_dir_all(dir);
            request_new_screen_size(1280.0, 720.0);
        }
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
        let lens_dir = {
            let dir = std::env::var_os("CMR2_LENS_REVIEW").map(PathBuf::from);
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
            cockpit_dir,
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
            lens_dir,
            #[cfg(not(feature = "demo"))]
            lens_step: 0,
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
        let base = self.cockpit_dir.is_some() || self.perf_bench_frames.is_some();
        #[cfg(not(feature = "demo"))]
        {
            base || self.sky_dir.is_some() || self.smoke_dir.is_some() || self.lens_dir.is_some()
        }
        #[cfg(feature = "demo")]
        {
            base
        }
    }

    pub(super) fn perf_bench_active(&self) -> bool {
        self.perf_bench_frames.is_some()
    }

    pub(super) fn apply_cockpit_pose(&self, race_camera: &mut usize, render_car: &mut physics::Car) {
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
        cam: &mut ReviewFrameCamera<'_>,
    ) -> ReviewFrameOverrides {
        #[allow(unused_mut)]
        let mut overrides = ReviewFrameOverrides::default();
        #[cfg(not(feature = "demo"))]
        if self.sky_dir.is_some() {
            let shot = self.sky_step / 2;
            if shot <= 5 {
                let (st, iso, w_override) = match shot {
                    0 => (Stage::Sweden, "2000-02-12T14:30+01:00", effects::Weather::Clear),
                    1 => (Stage::Finland, "2000-08-18T08:30+03:00", effects::Weather::Clear),
                    2 => (Stage::Finland, "2000-08-18T21:15+03:00", effects::Weather::Clear),
                    3 => (Stage::Australia, "2000-11-11T21:45+08:00", effects::Weather::Clear),
                    4 => (Stage::France, "2000-09-29T21:30+02:00", effects::Weather::Clear),
                    _ => (Stage::Uk, "2000-11-25T19:30+00:00", effects::Weather::Mist),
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
            let is_sweden = installed_stage == Some(Stage::Sweden);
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
        overrides
    }

    pub(super) fn capture_before_present(&mut self, installed_stage: Option<Stage>) -> bool {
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
                let is_sweden = installed_stage == Some(Stage::Sweden);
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
            set_gpu_timestamp_readback(true);
        } else if self.perf_bench_idx >= WARMUP + target_frames {
            if let Some(st) = last_gpu_profile_stats() {
                self.perf_gpu_samples.push(st);
            }
        }
        self.perf_bench_idx += 1;
        if self.perf_bench_idx >= WARMUP + target_frames + TS_FRAMES {
            set_gpu_timestamp_readback(false);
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
                let n = self.perf_gpu_samples.len() as f64;
                let s0 = self.perf_gpu_samples[0];
                let sum = |f: fn(&GpuProfileStats) -> f64| -> f64 {
                    self.perf_gpu_samples.iter().map(f).sum::<f64>() / n
                };
                let sh0 = sum(|s| s.shadow_c0_ms);
                let sh1 = sum(|s| s.shadow_c1_ms);
                let mir = sum(|s| s.mirrors_ms);
                let main = sum(|s| s.main_3d_ms);
                let tm = sum(|s| s.tonemap_ms);
                let ui = sum(|s| s.ui2d_ms);
                let bl = sum(|s| s.blit_ms);
                let gpu_tot = sh0 + sh1 + mir + main + tm + ui + bl;
                eprintln!(
                    "[PERF_GPU] {}x{} msaa={}x rt={} hdr={} ts={} | draws: shadow={} ({} tris) mirror={} ({} tris) main={} ({} tris) ui={} dyn_verts={}",
                    s0.phys_width,
                    s0.phys_height,
                    s0.msaa_samples,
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
                        "[PERF_TS] gpu_total={gpu_tot:.3}ms | shadow_c0={sh0:.3}ms shadow_c1={sh1:.3}ms mirrors={mir:.3}ms main_3d={main:.3}ms tonemap={tm:.3}ms ui2d={ui:.3}ms blit={bl:.3}ms"
                    );
                }
            }
            return true;
        }
        false
    }
}
