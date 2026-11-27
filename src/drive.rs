mod body_contact;
mod camera;
mod development;
mod effects;
mod engine;
mod engine_audio;
mod exhaust;
mod frame_log;
mod france;
mod graphics;
mod ground_color;
pub(crate) mod map_sdk;
mod obstacles;
mod physics;
mod poles;
mod powertrain;
mod props;
mod replay;
mod route;
mod setup;
mod stage_model;
mod suspension;
mod suspension_profile;
mod tarmac_hard;
mod terrain;
mod texture_mask;
mod tire;
mod vehicle;

const BODY_VERTICAL_OFFSET: f32 = 0.12;

use std::{
    path::{Path, PathBuf},
    time::Instant,
};

use macroquad::prelude::*;

use crate::frontend::{RaceInput, RaceOverlay, RaceResult, Telemetry};
use crate::gamepad::{Button, Gamepads};
use crate::{Result, archive, collision_mesh, decode};
#[cfg(test)]
use crate::{car, car_materials};
use engine_audio::{AudioSource, EngineAudio};
use exhaust::{EXHAUST_TICK, Exhaust};
use frame_log::{FrameLog, FrameTiming, SuspensionLog};
pub(crate) use graphics::SetupCar;
#[cfg(test)]
use graphics::car_geometry;
use graphics::{Scene, load_race_206};
use obstacles::{BillboardBasis, Obstacles};
use physics::{Car, Controls, STEP};
use props::{Prop, step_props};
use replay::Replay;
use route::Route;
pub(crate) use setup::{Adjustment, CarSetup, Tires};
use stage_model::StageModel;
use terrain::{Terrain, start_pose};

#[derive(Clone, Copy, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub(crate) enum Stage {
    #[default]
    Finland,
    France,
    Sweden,
}

impl Stage {
    pub fn is_finland(&self) -> bool {
        *self == Self::Finland
    }

    pub(crate) fn default_206_setup(self) -> CarSetup {
        match self {
            Self::Finland => CarSetup::default(),
            Self::France => CarSetup::france(),
            Self::Sweden => CarSetup::with_tires(Tires::Snow),
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Finland => "Finlande 1",
            Self::France => "France 1",
            Self::Sweden => "Suède 1",
        }
    }
}

// The PC track uses +X as screen right when looking along +Z.
fn track_to_world(point: Vec3) -> Vec3 {
    point.with_x(-point.x)
}

struct DriveData {
    stage: StageModel,
    installed_stage: Option<Stage>,
    obstacles: Obstacles,
    terrain: Terrain,
    position: Vec3,
    heading: f32,
    ground: terrain::Ground,
    route: Option<Route>,
}

impl DriveData {
    #[cfg(test)]
    fn load(game: &Path, timed: bool) -> Result<Self> {
        Self::load_installed(game, timed, Stage::Finland)
    }

    fn load_installed(game: &Path, timed: bool, selected: Stage) -> Result<Self> {
        let (country, prefix) = match selected {
            Stage::Finland => ("Finland", "fin"),
            Stage::France => ("France", "fra"),
            Stage::Sweden => ("Sweden", "swe"),
        };
        let root = game.join("Game/Tracks").join(country);
        let archive_name = format!("{prefix}01hi.bfl");
        let bytes = decode(&root.join(&archive_name))?;
        let entries = archive(&bytes)?;
        let entry = |extension: &str| -> Result<&[u8]> {
            let name = format!("{prefix}01.{extension}");
            entries
                .get(name.as_str())
                .copied()
                .ok_or_else(|| format!("{name} absent de {archive_name}").into())
        };
        let textures = decode(&root.join(format!("{prefix}hit.bfl")))?;
        let (stage, obstacles) = StageModel::load(&entries, &archive(&textures)?)?;
        let mut collision = collision_mesh(entry("hpc")?)?;
        // Keep PC identifiers scoped to the stage that supplied them.
        let surfaces: &[(u16, u16)] = match selected {
            Stage::Finland => &[],
            Stage::France => &[(0, terrain::ASPHALT)],
            Stage::Sweden => &[
                (45, terrain::ROCK),
                (62, terrain::GRAINY_SNOW),
                (63, terrain::PACKED_SNOW),
                (66, terrain::SNOW_BANK),
                (68, terrain::SNOW_FIELD),
                (82, terrain::SNOW_SCRUB),
            ],
        };
        for &(original, surface) in surfaces {
            if let Some(faces) = collision.surfaces.remove(&original) {
                collision.surfaces.entry(surface).or_default().extend(faces);
            }
        }
        let terrain = Terrain::new(collision);
        let (position, heading) = start_pose(entry("bsp")?)?;
        let ground = terrain
            .ground(position.xz(), position.y)
            .ok_or_else(|| format!("Sol absent au départ de {}", selected.name()))?;
        let route = if timed {
            let mut route = Route::read(entry("cat")?, position.xz())?;
            route.load_calls(entry("cod")?)?;
            Some(route)
        } else {
            None
        };
        Ok(Self {
            stage,
            installed_stage: Some(selected),
            obstacles,
            terrain,
            position,
            heading,
            ground,
            route,
        })
    }

    async fn play(
        self,
        game: &Path,
        overlay: RaceOverlay<'_>,
        saved_setup: Option<CarSetup>,
        pads: &mut Gamepads,
        id: Option<&str>,
    ) -> Result<Option<RaceResult>> {
        let package = id.map(|id| vehicle::Package::load(game, id)).transpose()?;
        let setup = saved_setup.unwrap_or_else(|| {
            package.as_ref().map_or_else(CarSetup::default, |package| {
                CarSetup::with_tires(package.vehicle.tires)
            })
        });
        let textures;
        let (mut geometry, materials) = if let Some(package) = &package {
            package.model()?
        } else {
            textures = decode(&game.join("Game/Cars/206a1.bfl"))?;
            load_race_206(game, &textures, setup.tires)?
        };
        let mut profile_path = None;
        if let Some(package) = &package {
            profile_path = Some(package.directory.join("suspension.json"));
        } else if !cfg!(feature = "demo") {
            profile_path = Some(PathBuf::from(suspension_profile::PROFILE_PATH));
            match std::fs::read_to_string(suspension_profile::PROFILE_PATH) {
                Ok(json) => match geometry.axles.with_profile(&json) {
                    Ok(axles) => geometry.axles = axles,
                    Err(error) => eprintln!("Profil 206 intégré utilisé : {error}"),
                },
                Err(error) if error.kind() == std::io::ErrorKind::NotFound => (),
                Err(error) => eprintln!("Profil 206 intégré utilisé : {error}"),
            }
        }
        geometry
            .axles
            .apply_suspension_setup(setup, package.is_some());
        let mut spawn = Car::at_start(self.position, self.heading, self.ground, geometry.axles);
        let sound = if let Some(package) = &package {
            spawn = spawn.with_sdk_setup(setup, package.vehicle.powertrain(setup));
            package.audio()
        } else {
            spawn = spawn.with_setup(setup);
            Some(AudioSource::Installed("206"))
        };
        let mut stage = self.stage;
        let mut terrain = self.terrain;
        terrain.ground_colors = ground_color::GroundColors::new(&stage.ground)?;
        let props = std::mem::take(&mut stage.props);
        let scene = Scene::new(stage, geometry, materials, game)?;
        Ok(drive(
            terrain,
            self.obstacles,
            props,
            scene,
            spawn,
            game,
            self.route,
            overlay,
            setup,
            pads,
            profile_path.as_deref(),
            id,
            sound,
            self.installed_stage,
        )
        .await)
    }
}

pub(super) async fn run_frontend(
    game: &Path,
    overlay: RaceOverlay<'_>,
    setup: Option<CarSetup>,
    pads: &mut Gamepads,
    timed: bool,
    id: Option<&str>,
    stage: Stage,
) -> Result<Option<RaceResult>> {
    let data = DriveData::load_installed(game, timed, stage);
    let result = match data {
        Ok(data) => {
            let setup = if id.is_none() {
                let stock = stage.default_206_setup();
                Some(setup.unwrap_or(stock).fit_range(stock))
            } else {
                setup
            };
            data.play(game, overlay, setup, pads, id).await
        }
        Err(error) => Err(error),
    };
    if let Err(error) = &result {
        frame_log::launch_failure(id, stage.name(), timed, error.as_ref());
    }
    result
}

pub(super) async fn run_map(
    game: &Path,
    overlay: RaceOverlay<'_>,
    setup: Option<CarSetup>,
    pads: &mut Gamepads,
    id: Option<&str>,
    folder: &Path,
    timed: bool,
    checkpoint: usize,
) -> Result<Option<RaceResult>> {
    let data = map_sdk::drive_data(folder, timed, checkpoint)?;
    let setup = setup.or_else(|| {
        if id.is_some() {
            return None;
        }
        match data.ground.surface {
            terrain::ASPHALT => Some(CarSetup::with_tires(Tires::DryTarmac)),
            terrain::PACKED_SNOW | terrain::GRAINY_SNOW | terrain::ICE => {
                Some(CarSetup::with_tires(Tires::Snow))
            }
            _ => None,
        }
    });
    data.play(game, overlay, setup, pads, id).await
}

pub(super) fn catalog() -> Result<Vec<(String, String)>> {
    vehicle::catalog()
}

pub(super) fn stock_setup(game: &Path, id: Option<&str>, stage: Stage) -> Result<CarSetup> {
    match id {
        Some(id) => Ok(CarSetup::with_tires(
            vehicle::Package::load(game, id)?.vehicle.tires,
        )),
        None => Ok(stage.default_206_setup()),
    }
}

pub(super) fn check_car(game: &Path, id: &str) -> Result<()> {
    if id == "206" {
        let textures = decode(&game.join("Game/Cars/206a1.bfl"))?;
        for tires in [Tires::DryGravel, Tires::DryTarmac, Tires::Snow] {
            let (_, materials) = load_race_206(game, &textures, tires)?;
            for (name, bytes) in materials.textures {
                graphics::validate_car_texture(bytes)
                    .map_err(|error| format!("Texture {name} : {error}"))?;
            }
        }
        graphics::validate_206_preview(game, &textures)?;
        AudioSource::Installed("206").validate(game)?;
        println!(
            "Peugeot 206 WRC (206) : trois variantes de roues valides en course et dans l’aperçu"
        );
        return Ok(());
    }
    let package = vehicle::Package::load(game, id)?;
    package.validate_assets(game)?;
    println!("{} ({id}) : dossier SDK valide", package.vehicle.name);
    Ok(())
}

#[test]
#[ignore = "requiert les données de l’installation PC"]
fn drives_installed_sdk_cars_on_finland() -> Result<()> {
    use powertrain::DriveLayout;

    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let data = DriveData::load(&game, true)?;
    let nearby = data.obstacles.at(BillboardBasis::new(Vec3::Z));
    for (id, layout) in [("stratos", DriveLayout::Rwd), ("mini", DriveLayout::Fwd)] {
        let package = vehicle::Package::load(&game, id)?;
        let (geometry, _) = package.model()?;
        let axles = geometry.axles;
        let [front_track, rear_track, wheelbase] = if id == "stratos" {
            [1.430, 1.460, 2.180]
        } else {
            [1.242, 1.203, 2.035]
        };
        let [fl, fr, rl, rr] = axles.wheels.map(|wheel| wheel.hub);
        assert!((fl.x - fr.x - front_track).abs() < 1e-6, "{id}");
        assert!((rl.x - rr.x - rear_track).abs() < 1e-6, "{id}");
        assert!((fl.z - rl.z - wheelbase).abs() < 1e-6, "{id}");
        let stock = CarSetup::with_tires(package.vehicle.tires);
        let mut neutral = axles;
        neutral.apply_suspension_setup(stock, true);
        assert_eq!(neutral.static_ride_height(), axles.static_ride_height());
        assert_eq!(stock.final_drive_scale(true), 1.0);
        assert_eq!(stock.brake_scale(true), 1.0);
        assert_eq!(stock.steering_scale(true), 1.0);
        let mut setup = stock;
        for item in [
            Adjustment::Gearing,
            Adjustment::Suspension,
            Adjustment::BrakeBias,
        ] {
            setup.adjust(item, 1);
        }
        let mut axles = axles;
        axles.apply_suspension_setup(setup, true);
        assert!((neutral.static_ride_height() - axles.static_ride_height() - 0.005).abs() < 1e-6);
        let powertrain = package.vehicle.powertrain(setup);
        let [power, brake] = powertrain.front_setup_shares();
        assert_eq!(power, if layout == DriveLayout::Rwd { 0.0 } else { 1.0 });
        assert!(
            (brake - package.vehicle.powertrain(stock).front_setup_shares()[1] - 0.03).abs() < 1e-6
        );
        let mut car = Car::at_start(data.position, data.heading, data.ground, axles)
            .with_sdk_setup(setup, powertrain);
        let [driven, free] = if layout == DriveLayout::Rwd {
            [2, 0]
        } else {
            [0, 2]
        };
        let mut peak_torque = 0.0_f32;
        for tick in 0..360 {
            let controls = Controls {
                accelerate: if tick < 120 { 0.0 } else { 0.75 },
                handbrake: tick < 120,
                ..Default::default()
            };
            assert!(
                car.step(controls, &data.terrain, nearby, &geometry.collider, axles),
                "{id}, pas {tick}"
            );
            let torques = car.powertrain.shaft_torque;
            assert_eq!(&torques[free..free + 2], &[0.0; 2], "{id}");
            assert_eq!(car.powertrain.diff_torque[0], 0.0, "{id}");
            peak_torque = peak_torque.max(torques[driven].abs());
            if tick == 119 {
                assert!(
                    car.suspension_contacts
                        .iter()
                        .all(|contact| contact.tire_load > 100.0),
                    "{id}"
                );
                assert!(car.velocity.length() < 0.8, "{id}");
            }
        }
        assert!(peak_torque > 80.0, "{id} : {peak_torque} N·m");
        assert!(
            car.velocity.length() > 4.0,
            "{id} : {} m/s",
            car.velocity.length()
        );
    }
    Ok(())
}

fn bound_controls(keys: [KeyCode; 10]) -> Controls {
    let active = |key| is_key_down(key) || is_key_pressed(key);
    Controls {
        accelerate: f32::from(active(keys[2])),
        brake: f32::from(active(keys[3])),
        handbrake: active(keys[4]),
        steer: f32::from(active(keys[0])) - f32::from(active(keys[1])),
        steering_assist: false,
        shift: None,
    }
}

fn chase_camera(car: &Car, terrain: &Terrain) -> Vec3 {
    let forward = car.forward();
    let offset = vec3(-forward.x * 6.9, 2.85, -forward.y * 6.9);
    let mut eye = car.position + offset;
    if let Some(ground) = terrain.ground(eye.xz(), car.position.y) {
        eye.y = eye.y.max(ground.height + 1.1);
    }
    eye
}

fn camera_target(car: &Car) -> Vec3 {
    let forward = car.forward();
    car.position + vec3(forward.x * 4.1, 0.95, forward.y * 4.1)
}

async fn drive(
    terrain: Terrain,
    obstacles: Obstacles,
    mut props: Vec<Prop>,
    mut scene: Scene,
    mut spawn: Car,
    game: &Path,
    mut route: Option<Route>,
    mut race: RaceOverlay<'_>,
    setup: CarSetup,
    pads: &mut Gamepads,
    profile_path: Option<&Path>,
    vehicle_id: Option<&str>,
    sound: Option<AudioSource<'_>>,
    installed_stage: Option<Stage>,
) -> Option<RaceResult> {
    prevent_quit();
    obstacles.prepare_particle_casts();
    let mut car = spawn;
    let mut previous_car = spawn;
    let weather = race
        .weather_choice
        .map_or(effects::Weather::Clear, |choice| {
            effects::Weather::from_menu(
                choice,
                matches!(
                    spawn.surface,
                    terrain::PACKED_SNOW | terrain::GRAINY_SNOW | terrain::ICE
                ),
            )
        });
    let mut particles = effects::Effects::new(
        weather,
        effects::Preview::from_env(),
        race.championship_finale,
        installed_stage,
    );
    particles.set_rain_surfaces(std::mem::take(&mut scene.rain_surfaces));
    let fireworks_audio = particles
        .fires_rockets()
        .then(|| {
            decode(&game.join("Game/Bigfiles/FireWork.bfl"))
                .inspect_err(|error| eprintln!("Sons des feux d’artifice indisponibles : {error}"))
                .ok()
        })
        .flatten();
    let firework_samples = fireworks_audio.as_deref().and_then(|data| {
        archive(data)
            .inspect_err(|error| eprintln!("Sons des feux d’artifice indisponibles : {error}"))
            .ok()
    });
    let mut firework_sinks = Vec::new();
    let volume = race.effects();
    let mut exhaust = Exhaust::new([0.0; 5]);
    let mut exhaust_elapsed = 0.0;
    let audio = EngineAudio::start_with_volume(
        game,
        sound,
        scene.exhaust_pan,
        volume,
        &mut exhaust,
        #[cfg(feature = "acoustics")]
        engine_audio::acoustics::Geometry::new(&terrain, &obstacles),
    )
    .inspect_err(|error| eprintln!("Sortie audio indisponible : {error}"))
    .ok();
    let (mut frame_log, mut suspension_log) = if cfg!(feature = "demo")
        && std::env::var("CMR2_DEMO_LOGS").as_deref() != Ok("1")
    {
        (None, None)
    } else {
        (
            FrameLog::start()
                .inspect_err(|error| eprintln!("Journal de roulage indisponible : {error}"))
                .ok(),
            SuspensionLog::start(setup, vehicle_id, &spawn.powertrain)
                .inspect_err(|error| eprintln!("Journal des suspensions indisponible : {error}"))
                .ok(),
        )
    };
    let mut eye = chase_camera(&car, &terrain);
    let mut weather_eye = eye;
    let mut billboard = billboard_basis(camera_target(&car), eye);
    let mut elapsed = 0.0;
    let mut development_mode = false;
    let mut orbit = camera::Orbit::default();
    #[cfg(feature = "acoustics")]
    let (mut acoustic_enabled, mut trackside, mut audio_cut, mut previous_view) =
        (true, false, 0_u32, None);
    #[cfg(feature = "acoustics")]
    let trackside_eye = {
        let direction = spawn.forward();
        let ahead = vec3(direction.x, 0.0, direction.y);
        let position = spawn.position + ahead * 12.0 + ahead.cross(Vec3::Y) * 8.0;
        let height = terrain
            .ground(position.xz(), spawn.position.y)
            .map_or(spawn.position.y, |ground| ground.height);
        vec3(position.x, height + 1.7, position.z)
    };
    race.reset();
    let mut replay = route.as_ref().map(|_| Replay::new(spawn));
    let mut finish: Option<RaceResult> = None;
    let mut fullscreen_replay = false;
    loop {
        let pad = pads.poll();
        if let Some(result) = &finish {
            let replay = replay.as_mut().expect("timed finish has a replay");
            match race.finish_input(&pad, fullscreen_replay) {
                crate::frontend::FinishInput::Continue => return finish,
                crate::frontend::FinishInput::ToggleOverlay => {
                    fullscreen_replay = !fullscreen_replay
                }
                crate::frontend::FinishInput::Rewind => {
                    replay.rewind();
                    particles.reset();
                    scene.reset_exhaust();
                    elapsed = 0.0;
                    exhaust_elapsed = 0.0;
                }
                crate::frontend::FinishInput::None => {}
            }
            let (recorded, eye, target, fovy, _cut) = replay.frame(&terrain, &obstacles);
            if let Some(audio) = &audio {
                audio.update(
                    &recorded.powertrain,
                    recorded.velocity.length() * 3.6,
                    recorded.tire_contacts,
                    &exhaust,
                    false,
                    false,
                );
                #[cfg(feature = "acoustics")]
                {
                    if _cut {
                        audio_cut = audio_cut.wrapping_add(1);
                    }
                    audio.acoustic_pose(acoustic_camera(
                        &recorded,
                        &scene,
                        eye,
                        target,
                        audio_cut,
                        acoustic_enabled,
                    ));
                }
            }
            clear_background(Color::new(0.68, 0.75, 0.77, 1.0));
            set_camera(&Camera3D {
                position: eye,
                target,
                up: Vec3::Y,
                fovy,
                z_near: 0.12,
                z_far: race.view_distance(),
                ..Default::default()
            });
            scene.draw(
                &recorded,
                &terrain,
                eye,
                billboard_basis(target, eye),
                &props,
                1.0,
                (exhaust_elapsed / EXHAUST_TICK).min(1.0),
                &particles,
                (target - eye).normalize_or_zero(),
            );
            set_default_camera();
            race.draw_finish(result, fullscreen_replay);
            next_frame().await;
            elapsed += get_frame_time().min(0.1);
            while elapsed >= STEP {
                elapsed -= STEP;
                if replay.advance(STEP) {
                    particles.reset();
                    scene.reset_exhaust();
                    exhaust_elapsed = 0.0;
                }
                let mut recorded = replay.current_car();
                recorded.impacts = physics::Impacts::default();
                particles.tick(&recorded, &terrain, eye, true, None);
                particles.sounds().for_each(drop);
                scene.advance_exhaust(&recorded, &mut exhaust_elapsed);
            }
            continue;
        }
        let signal = race.input(&pad);
        if matches!(signal, RaceInput::Return) {
            return None;
        }
        let frame_start = Instant::now();
        let real_frame_time = get_frame_time();
        let frame_time = real_frame_time.min(0.1);
        let mut reset = matches!(signal, RaceInput::Restart);
        let paused = matches!(signal, RaceInput::Pause);
        if is_key_pressed(KeyCode::F8) {
            development_mode = !development_mode;
        }
        if paused
            && is_key_pressed(KeyCode::F10)
            && let Some(path) = profile_path
        {
            let result = std::fs::read_to_string(path)
                .map_err(|error| error.to_string())
                .and_then(|json| scene.axles.with_profile(&json));
            match result {
                Ok(mut axles) => {
                    axles.apply_suspension_setup(setup, vehicle_id.is_some());
                    spawn.update_spawn_suspension(scene.axles, axles);
                    scene.axles = axles;
                    reset = true;
                    eprintln!("Profil de suspension rechargé.");
                }
                Err(error) => eprintln!("Profil de suspension refusé : {error}"),
            }
        }
        if is_key_pressed(KeyCode::F9)
            && let Some(log) = &mut suspension_log
        {
            log.mark();
        }
        let mut input = bound_controls(race.keys());
        input.accelerate = input.accelerate.max(pad.throttle);
        input.brake = input.brake.max(pad.brake);
        input.handbrake |= pad.held(Button::West);
        if input.steer == 0.0 {
            input.steer = pad.steer;
            input.steering_assist = pad.steering_assist;
        }
        let mut particle_time = std::time::Duration::ZERO;
        let mut staging_time = 0.0;
        if !paused && !reset {
            let countdown = race.countdown();
            if countdown != Some(0.0) {
                staging_time = frame_time.min(countdown.unwrap_or(frame_time));
                elapsed += staging_time;
                while elapsed >= STEP {
                    elapsed -= STEP;
                    let already_at_launch_rpm = car.powertrain.holding_launch_rpm(input.accelerate);
                    car.powertrain.stage_start(input.accelerate);
                    scene.advance_exhaust(&car, &mut exhaust_elapsed);
                    let particle_start = Instant::now();
                    particles.tick(&car, &terrain, weather_eye, false, None);
                    particle_time += particle_start.elapsed();
                    if countdown.is_none() {
                        race.stage_start(
                            already_at_launch_rpm
                                && car.powertrain.holding_launch_rpm(input.accelerate),
                            STEP,
                        );
                    }
                }
            }
            if let Some(remaining) = countdown {
                race.tick(real_frame_time);
                if remaining > 0.0 && race.countdown() == Some(0.0) {
                    elapsed = 0.0;
                    car.powertrain.release_start();
                }
            }
        }
        let driving = !paused && !reset && race.countdown() == Some(0.0);
        let mut physics_steps = 0;
        let mut impacts = physics::Impacts::default();
        if driving {
            elapsed += frame_time - staging_time;
        }
        while elapsed >= STEP && driving && !reset {
            elapsed -= STEP;
            physics_steps += 1;
            previous_car = car;
            input.shift = race.manual.then(|| race.take_shift());
            if !car.step(
                input,
                &terrain,
                obstacles.at(billboard),
                &scene.collider,
                scene.axles,
            ) {
                reset = true;
            } else {
                let engine = &car.powertrain.engine;
                scene.trigger_exhaust(exhaust.step(
                    engine.rpm() * engine::REDLINE_RPM / engine.spec.redline_rpm,
                    car.powertrain.selected_gear,
                    engine.combustion >= 0.05 || engine.limiter_cut,
                    car.powertrain.is_shifting(),
                    engine.spec.turbo,
                ));
                scene.advance_exhaust(&car, &mut exhaust_elapsed);
                step_props(
                    &mut props,
                    &obstacles,
                    &scene.collider,
                    &terrain,
                    billboard,
                    previous_car,
                    &mut car,
                    scene.axles,
                );
                impacts.accumulate(car.impacts);
                let particle_start = Instant::now();
                particles.tick(
                    &car,
                    &terrain,
                    weather_eye,
                    true,
                    Some(effects::ParticleScene {
                        previous_car: previous_car.pose(),
                        collider: &scene.collider,
                        scenery: obstacles.at(billboard),
                        props: &props,
                    }),
                );
                particle_time += particle_start.elapsed();
                if let Some(log) = &mut suspension_log {
                    log.record(input, billboard, previous_car, car);
                }
                if let Some(route) = &mut route {
                    let crossed_finish = route.update(
                        previous_car.position.xz(),
                        car.position.xz(),
                        race.elapsed(),
                    );
                    replay
                        .as_mut()
                        .expect("timed recording")
                        .record(car, crossed_finish);
                    if crossed_finish {
                        finish = Some(RaceResult {
                            time: race.elapsed(),
                            splits: route.split_times().to_vec(),
                        });
                        race.begin_replay();
                        props.iter_mut().for_each(Prop::reset);
                        particles.reset();
                        firework_sinks.clear();
                        scene.reset_exhaust();
                        exhaust.reset();
                        elapsed = 0.0;
                        exhaust_elapsed = 0.0;
                        if let Some(audio) = &audio {
                            audio.reset_impacts();
                        }
                        break;
                    }
                    if let Some(word) = route.next_call(car.position.xz(), car.velocity.length()) {
                        race.call(word);
                    }
                }
            }
        }
        if finish.is_some() {
            continue;
        }
        if reset {
            if let Some(log) = &mut suspension_log {
                log.reset();
            }
            car = spawn;
            previous_car = spawn;
            props.iter_mut().for_each(Prop::reset);
            eye = chase_camera(&car, &terrain);
            elapsed = 0.0;
            exhaust_elapsed = 0.0;
            exhaust.reset();
            if let Some(audio) = &audio {
                audio.reset_impacts();
            }
            scene.reset_exhaust();
            particles.reset();
            firework_sinks.clear();
            orbit = camera::Orbit::default();
            if let Some(route) = &mut route {
                route.reset();
                replay = Some(Replay::new(spawn));
            }
            race.reset();
        }
        firework_sinks.retain(|sink: &rodio::Sink| !sink.empty());
        for sink in &firework_sinks {
            if paused {
                sink.pause();
            } else {
                sink.set_volume(race.effects());
                sink.play();
            }
        }
        for sound in particles.sounds() {
            use effects::FireworkSound::{Burst, Falling, Launch};
            let (names, count) = match sound {
                Launch => ("launch", 3),
                Burst if rand::gen_range(0, 3) == 0 => ("loud_bang", 3),
                Burst => ("bang", 3),
                Falling => ("falling", 2),
            };
            let name = format!("{names}_{}.wav", rand::gen_range(1, count + 1));
            if let Some(sample) = firework_samples
                .as_ref()
                .and_then(|entries| entries.get(name.as_str()))
                && let Some(sink) = race.play_effect(sample)
            {
                firework_sinks.push(sink);
            }
        }
        let simulation_end = Instant::now();
        let speed_kmh = car.velocity.length() * 3.6;
        if let Some(audio) = &audio {
            if !reset {
                audio.impacts(impacts);
            }
            audio.volume(if paused { 0.0 } else { race.effects() });
            audio.update(
                &car.powertrain,
                speed_kmh,
                car.tire_contacts,
                &exhaust,
                paused,
                !reset
                    && race.countdown() != Some(0.0)
                    && car.powertrain.holding_launch_rpm(input.accelerate),
            );
        }
        let audio_parameters_end = Instant::now();
        // Advance the drawing pose between physics ticks, even on frames without a tick.
        let fraction = elapsed / STEP;
        let render_car = previous_car.interpolate_for_render(car, fraction);
        let target_eye = chase_camera(&render_car, &terrain);
        eye = eye.lerp(target_eye, 1.0 - (-14.0 * frame_time).exp());
        let mut camera_eye = eye;
        let mut target = camera_target(&render_car);
        let rear_view = race.rear_view() || pad.held(Button::RightStick);
        let forward = render_car.forward();
        let forward = vec3(forward.x, 0.0, forward.y);
        if rear_view {
            camera_eye = render_car.position + forward * 1.3 + Vec3::Y * 1.45;
            target = camera_eye - forward * 5.0;
        } else if race.camera != 0 {
            let (ahead, height) = if race.camera == 1 {
                (1.18, 1.40)
            } else {
                (2.18, 0.62)
            };
            camera_eye = render_car.position + forward * ahead + Vec3::Y * height;
            target = camera_eye + forward * 5.0 - Vec3::Y * 0.21;
        }
        let orbit_view = race.camera == 0 && !rear_view;
        if driving {
            let look = if orbit_view { pad.look } else { Vec2::ZERO };
            orbit.update(look, !development_mode && speed_kmh > 3.0, frame_time);
        }
        if orbit_view {
            let orbiting = orbit.apply(
                render_car.position + Vec3::Y * 0.3,
                &mut camera_eye,
                &mut target,
            );
            if orbiting && let Some(ground) = terrain.ground(camera_eye.xz(), render_car.position.y)
            {
                camera_eye.y = camera_eye.y.max(ground.height + 1.1);
            }
        }
        let camera_end = Instant::now();
        #[cfg(feature = "acoustics")]
        {
            if !paused && is_key_pressed(KeyCode::F6) {
                acoustic_enabled = !acoustic_enabled;
                eprintln!(
                    "Mixage de course : {}",
                    if acoustic_enabled {
                        "Steam Audio"
                    } else {
                        "historique"
                    }
                );
            }
            if !paused && is_key_pressed(KeyCode::F7) {
                trackside = !trackside;
            }
            if trackside {
                camera_eye = trackside_eye;
                target = camera_target(&render_car);
            }
            let view = (race.camera, rear_view, trackside, paused, acoustic_enabled);
            if reset || previous_view != Some(view) {
                audio_cut = audio_cut.wrapping_add(1);
                previous_view = Some(view);
            }
            if let Some(audio) = &audio {
                audio.acoustic_pose(acoustic_camera(
                    &render_car,
                    &scene,
                    camera_eye,
                    target,
                    audio_cut,
                    acoustic_enabled && !paused,
                ));
            }
        }
        let audio_end = Instant::now();
        billboard = billboard_basis(target, camera_eye);
        clear_background(Color::new(0.68, 0.75, 0.77, 1.0));
        let camera = Camera3D {
            position: camera_eye,
            target,
            up: Vec3::Y,
            fovy: 57.0_f32.to_radians(),
            z_near: 0.12,
            z_far: race.view_distance(),
            ..Default::default()
        };
        set_camera(&camera);
        weather_eye = camera_eye;
        let submitted_particles = scene.draw(
            &render_car,
            &terrain,
            camera_eye,
            billboard,
            &props,
            fraction,
            ((exhaust_elapsed + elapsed) / EXHAUST_TICK).min(1.0),
            &particles,
            (camera.target - camera.position).normalize_or_zero(),
        );
        set_default_camera();
        if development_mode {
            let mut linkage_car = render_car;
            for (i, wheel) in linkage_car.wheels.iter_mut().enumerate() {
                wheel.travel = previous_car.wheels[i].travel.lerp(wheel.travel, fraction);
            }
            development::draw_geometry(&camera, &linkage_car, scene.axles);
            if matches!(signal, RaceInput::Run) {
                development::draw_panel(&car, scene.axles);
            }
        }
        race.draw(Telemetry {
            speed: speed_kmh,
            rpm: car.powertrain.engine.rpm(),
            gear: car.powertrain.gear(),
            progress: route.as_ref().map_or(0.0, Route::progress),
            splits: route.as_ref().map_or(0, Route::splits),
            last_split: route
                .as_ref()
                .and_then(|route| route.split_times().last().copied()),
        });
        let size = (screen_width() as u32, screen_height() as u32);
        let render_end = Instant::now();
        next_frame().await;
        if let Some(log) = &mut frame_log {
            let now = Instant::now();
            log.record(
                now,
                FrameTiming {
                    simulation: simulation_end - frame_start,
                    particles: particle_time,
                    audio: (audio_parameters_end - simulation_end) + (audio_end - camera_end),
                    render: (camera_end - audio_parameters_end) + (render_end - audio_end),
                    // Includes Macroquad's final draw calls, swap and OS scheduling.
                    between_frames: now - render_end,
                    physics_steps,
                    position: car.position,
                    speed_kmh,
                    size,
                    submitted_particles,
                },
                || particles.particle_counts(),
            );
        }
    }
}

#[cfg(feature = "acoustics")]
fn acoustic_camera(
    car: &Car,
    scene: &Scene,
    eye: Vec3,
    target: Vec3,
    cut: u32,
    enabled: bool,
) -> engine_audio::acoustics::Pose {
    let pose = car.pose();
    let world = |local| pose.position + pose.rotation * local;
    let hubs = scene.axles.wheels.each_ref().map(|wheel| wheel.hub);
    let front_z = (hubs[0].z + hubs[1].z) * 0.5;
    let rear_z = (hubs[2].z + hubs[3].z) * 0.5;
    let engine = world(vec3(0.0, 0.45, front_z * 0.85));
    let exhaust = world(
        scene
            .exhaust_position
            .unwrap_or(vec3(0.0, 0.1, rear_z - 0.65)),
    );
    let [fl, fr, rl, rr] = std::array::from_fn(|i| {
        world(hubs[i] + pose.wheels[i].offset - Vec3::Y * scene.axles.wheels[i].free_radius * 0.65)
    });
    engine_audio::acoustics::Pose {
        listener: eye,
        ahead: target - eye,
        up: Vec3::Y,
        sources: [engine, exhaust, fl, fr, rl, rr],
        cut,
        enabled,
    }
}

fn billboard_basis(target: Vec3, eye: Vec3) -> BillboardBasis {
    BillboardBasis::new((target - eye).with_y(0.0).normalize_or_zero())
}

#[cfg(all(test, windows))]
fn assert_installed_sign_folds(
    props: &mut [Prop],
    obstacles: &Obstacles,
    terrain: &Terrain,
    collider: &obstacles::CarCollider,
    axles: suspension::Axles,
    sign: Vec3,
    direction: Vec2,
) {
    let approach = sign.xz() - direction * 3.5;
    let ground = terrain.ground(approach, sign.y).unwrap();
    let billboard = BillboardBasis::new(vec3(direction.x, 0.0, direction.y));
    let heading = direction.x.atan2(direction.y);
    let mut car = Car::at_start(
        vec3(approach.x, ground.height, approach.y),
        heading,
        ground,
        axles,
    );
    car.set_rolling_velocity(direction * 9.0, axles);
    for _ in 0..80 {
        let before = car;
        let travel = vec3(car.velocity.x, 0.0, car.velocity.y) * STEP;
        car.position += travel;
        step_props(
            props, obstacles, collider, terrain, billboard, before, &mut car, axles,
        );
    }
    let folded = props
        .iter()
        .filter_map(|prop| prop.transform(billboard, 1.0))
        .find(|pose| pose.origin.xz().distance(sign.xz()) < 0.35)
        .unwrap_or_else(|| panic!("Sign at {sign} did not fold"));
    assert_eq!(folded.position, folded.origin);
    assert!(folded.axes.y_axis.xz().dot(direction) > 0.85);
    props.iter_mut().for_each(Prop::reset);
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn collisions_on_installed_finland() -> Result<()> {
    let game = std::path::PathBuf::from(std::env::var_os("ProgramFiles(x86)").unwrap())
        .join("Codemasters/Colin McRae Rally 2");
    let stage = decode(&game.join("Game/Tracks/Finland/fin01hi.bfl"))?;
    let entries = archive(&stage)?;
    let stage_textures = decode(&game.join("Game/Tracks/Finland/finhit.bfl"))?;
    let (stage, obstacles) = StageModel::load(&entries, &archive(&stage_textures)?)?;
    let mut props = stage.props;
    let terrain = Terrain::new(collision_mesh(entries["fin01.hpc"])?);
    let (position, heading) = start_pose(entries["fin01.bsp"])?;
    let ground = terrain.ground(position.xz(), position.y).unwrap();
    let car = car::export_206(
        &decode(&game.join("Game/Cars/206a1N.c3d"))?,
        "peugeot-206.mtl",
    )?;
    let textures = decode(&game.join("Game/Cars/206a1.bfl"))?;
    let materials = car_materials(&car, &textures)?;
    let geometry = car_geometry(&car.obj, &materials)?;
    let axles = geometry
        .axles
        .with_profile(suspension_profile::DEFAULT_PROFILE)?;
    let sprung_cg_height = axles.center_of_mass.y + axles.static_ride_height();
    assert!(
        (0.51..=0.55).contains(&sprung_cg_height),
        "206 : centre de gravité suspendu à {sprung_cg_height:.3} m"
    );
    println!("206 : centre de gravité suspendu à {sprung_cg_height:.3} m");
    let collider = &geometry.collider;
    assert_installed_sign_folds(
        &mut props,
        &obstacles,
        &terrain,
        collider,
        axles,
        vec3(-842.17, 2.5, 357.57),
        vec2(0.259, 0.966),
    );

    let spawn = Car::at_start(position, heading, ground, axles);
    let nearby = obstacles.at(billboard_basis(
        camera_target(&spawn),
        chase_camera(&spawn, &terrain),
    ));
    assert!(!nearby.overlaps(collider, spawn.pose()));
    let mut parked = spawn;
    let parking = Controls {
        handbrake: true,
        ..Controls::default()
    };
    for _ in 0..240 {
        assert!(parked.step(parking, &terrain, nearby, collider, axles));
    }
    assert!(
        parked.position.xz().distance(spawn.position.xz()) < 0.08,
        "Repos au départ : {} / {} ({} m/s)",
        spawn.position,
        parked.position,
        parked.velocity.length()
    );
    let started = std::time::Instant::now();
    let mut straight = spawn;
    let throttle = Controls {
        accelerate: 1.0,
        ..Default::default()
    };
    for _ in 0..300 {
        assert!(straight.step(throttle, &terrain, nearby, collider, axles));
        assert!(!nearby.overlaps(collider, straight.pose()));
    }
    let distance = (straight.position.xz() - spawn.position.xz()).dot(spawn.forward());
    assert!(
        distance > 20.0,
        "Parcours {distance:.2} m, départ {}, fin {}, vitesse {}",
        spawn.position,
        straight.position,
        straight.velocity
    );
    println!("300 pas depuis le portique : {:?}", started.elapsed());

    let forward = spawn.forward();
    let left = -forward.perp();
    for direction in [left, -left] {
        let mut hit = spawn;
        hit.set_rolling_velocity(direction * 42.0, axles);
        for _ in 0..45 {
            assert!(hit.step(Controls::default(), &terrain, nearby, collider, axles));
            assert!(!nearby.overlaps(collider, hit.pose()));
            if hit.velocity.dot(direction) < 30.0 {
                break;
            }
        }
        assert!(hit.velocity.dot(direction) < 30.0);
    }

    // An imported tree on the slope near the start. The same pass with a
    // small sideways offset gives the fender clearance around the trunk.
    let trunk = track_to_world(vec3(989.4848, 7.24004, 212.78557));
    let heading = -7.0 * std::f32::consts::FRAC_PI_4;
    let (sin, cos) = heading.sin_cos();
    let direction = vec3(sin, 0.0, cos);
    let side = Vec3::Y.cross(direction);
    let tree_pose = obstacles::CarPose {
        position: trunk - 4.0 * direction + Vec3::Y * axles.ride_height,
        rotation: Quat::from_rotation_y(heading),
        ..spawn.pose()
    };
    assert!(!nearby.overlaps(collider, tree_pose));
    let hit = nearby.cast(collider, tree_pose, direction * 4.0).unwrap();
    assert!((0.4..0.52).contains(&hit.time));
    assert!(
        [-1.15, 1.15, -1.45, 1.45, -1.75, 1.75]
            .into_iter()
            .any(|offset| {
                let around_tree = obstacles::CarPose {
                    position: tree_pose.position + side * offset,
                    ..tree_pose
                };
                !nearby.overlaps(collider, around_tree)
                    && nearby
                        .cast(collider, around_tree, direction * 5.0)
                        .is_none()
            })
    );

    let mut grove = Obstacles::default();
    // Two alternating trunks with a 2 m opening for the 206's 1.97 m widest points.
    for (x, z) in [(-1.13, 4.0), (1.13, 5.0), (-1.13, 12.0), (1.13, 13.0)] {
        grove.insert_trunk(vec3(x, 0.0, z), 10.0, 0.13);
    }
    let nearby = grove.at(BillboardBasis::new(Vec3::Z));
    let pose = obstacles::CarPose {
        position: Vec3::Y * axles.ride_height,
        rotation: Quat::IDENTITY,
        ..spawn.pose()
    };
    assert!(nearby.cast(collider, pose, Vec3::Z * 20.0).is_none());
    let nose_into_trunk = obstacles::CarPose {
        position: pose.position + Vec3::X * 0.2,
        ..pose
    };
    assert!(
        nearby
            .cast(collider, nose_into_trunk, Vec3::Z * 20.0)
            .is_some()
    );
    println!("Passage vérifié avec 1,6 cm de jeu de chaque côté. Décalage de 20 cm : impact.");

    // The foliage at this position used to stop the car before it reached the stem.
    let approach = track_to_world(vec3(807.06, 15.42, 646.0));
    let ground = terrain
        .ground(approach.xz(), approach.y - axles.ride_height)
        .unwrap();
    let mut collision = Car::at_start(approach, 0.0, ground, axles);
    collision.set_rolling_velocity(collision.forward() * 21.0, axles);
    for _ in 0..140 {
        let eye = chase_camera(&collision, &terrain);
        let nearby = obstacles.at(billboard_basis(camera_target(&collision), eye));
        assert!(collision.step(throttle, &terrain, nearby, collider, axles));
    }
    assert!(collision.position.z > 651.0);

    // Start at the F9 marker, with shr_01 just ahead of the bumper.
    let marked = track_to_world(vec3(609.63745, 10.41479, 840.8418));
    let ground = terrain.ground(marked.xz(), marked.y).unwrap();
    let mut through_shrub = Car::at_start(marked, -1.643378, ground, axles);
    let mut speed_lost = 0.0;
    // Allow the clutch launch transient before checking passage past the shrub.
    for _ in 0..180 {
        let before = through_shrub;
        assert!(through_shrub.step(throttle, &terrain, nearby, collider, axles));
        let unhindered_speed = through_shrub.velocity.length();
        step_props(
            &mut props,
            &obstacles,
            collider,
            &terrain,
            BillboardBasis::new(-Vec3::X),
            before,
            &mut through_shrub,
            axles,
        );
        speed_lost += unhindered_speed - through_shrub.velocity.length();
    }
    let shrub = props
        .iter()
        .filter_map(|prop| prop.transform(BillboardBasis::new(-Vec3::X), 1.0))
        .find(|pose| {
            pose.origin
                .xz()
                .distance(track_to_world(vec3(612.139, 0.0, 840.760)).xz())
                < 0.03
        })
        .expect("Le buisson marqué doit se coucher");
    assert_eq!(shrub.position, shrub.origin);
    assert!(shrub.axes.y_axis.x < -0.8 && shrub.axes.y_axis.y.abs() < 0.45);
    assert!(
        speed_lost > 0.15,
        "Perte de vitesse au contact : {speed_lost} m/s"
    );
    assert!(
        through_shrub.position.x < -613.5 && through_shrub.velocity.x < -2.0,
        "Passage du buisson : {} / {}, perte de {speed_lost:.2} m/s",
        through_shrub.position,
        through_shrub.velocity
    );

    // Strike a timing board along an unobstructed approach.
    let board = track_to_world(vec3(804.173, 14.893, 640.773));
    let approach = board - Vec3::Z * 4.0;
    let ground = terrain.ground(approach.xz(), approach.y).unwrap();
    let mut through_sign = Car::at_start(approach, 0.0, ground, axles);
    through_sign.set_rolling_velocity(Vec2::Y * 8.0, axles);
    let basis = BillboardBasis::new(Vec3::Z);
    let mut flight = None;
    let mut sign_impact = 0.0_f32;
    for _ in 0..120 {
        let before = through_sign;
        assert!(through_sign.step(throttle, &terrain, obstacles.at(basis), collider, axles));
        step_props(
            &mut props,
            &obstacles,
            collider,
            &terrain,
            basis,
            before,
            &mut through_sign,
            axles,
        );
        sign_impact = sign_impact.max(through_sign.impacts.sign.strength);
        flight = props
            .iter()
            .filter_map(|prop| prop.transform(basis, 1.0))
            .find(|pose| pose.origin.xz().distance(board.xz()) < 0.05);
        if flight.is_some_and(|pose| pose.position.y > pose.origin.y + 0.15) {
            break;
        }
    }
    let sign = flight.unwrap_or_else(|| {
        panic!(
            "Le panneau doit être éjecté : voiture à {}, vitesse {}, chocs {}",
            through_sign.position, through_sign.velocity, through_sign.scenery_hits
        )
    });
    assert!(sign.position.z > sign.origin.z && sign.position.y > sign.origin.y + 0.15);
    assert!(sign_impact > 5.0);
    assert_ne!(sign.axes, Mat3::IDENTITY);
    assert!(through_sign.velocity.y > 5.0);
    for _ in 0..720 {
        let before = through_sign;
        step_props(
            &mut props,
            &obstacles,
            collider,
            &terrain,
            basis,
            before,
            &mut through_sign,
            axles,
        );
    }
    let landed = props
        .iter()
        .filter_map(|prop| prop.transform(basis, 1.0))
        .find(|pose| pose.origin == sign.origin)
        .unwrap();
    let ground = terrain
        .ground(landed.position.xz(), landed.position.y)
        .unwrap();
    assert!(
        (landed.position.y - ground.height).abs() < 0.65,
        "Panneau à {}, terrain à {}, pose après l'envol {}",
        landed.position,
        ground.height,
        sign.position
    );
    assert!(landed.position.z > sign.position.z + 1.0);
    props.iter_mut().for_each(Prop::reset);
    assert!(
        props
            .iter()
            .all(|prop| prop.transform(basis, 1.0).is_none())
    );

    // A pose that was locked at the position sampled in the user's session.
    let stuck = track_to_world(vec3(629.66, 11.66, 833.60));
    let ground = terrain
        .ground(stuck.xz(), stuck.y - axles.ride_height)
        .unwrap();
    let mut collision = Car::at_start(stuck, -35.0_f32.to_radians(), ground, axles);
    collision.position = stuck;
    let eye = chase_camera(&collision, &terrain);
    let nearby = obstacles.at(billboard_basis(camera_target(&collision), eye));
    assert!(!nearby.overlaps(collider, collision.pose()));
    let reverse = Controls {
        brake: 1.0,
        ..Default::default()
    };
    for _ in 0..120 {
        let eye = chase_camera(&collision, &terrain);
        let nearby = obstacles.at(billboard_basis(camera_target(&collision), eye));
        assert!(collision.step(reverse, &terrain, nearby, collider, axles));
    }
    assert!((collision.position.xz() - stuck.xz()).dot(collision.forward()) < -0.8);
    assert!(collision.velocity.dot(collision.forward()) < -0.5);
    Ok(())
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn installed_ground_textures_supply_particle_colors() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    for stage in [Stage::Finland, Stage::France, Stage::Sweden] {
        let data = DriveData::load_installed(&game, false, stage)?;
        let colors = ground_color::GroundColors::new(&data.stage.ground)?;
        assert!(
            colors
                .at(data.position.with_y(data.ground.height))
                .is_some(),
            "{} start",
            stage.name()
        );
        // Check across each installed map, using HPC contacts rather than visual centroids.
        let mut checked = 0;
        let mut matched = 0;
        for material in &data.stage.ground {
            for face in material.vertices.chunks_exact(3).step_by(20) {
                let center = face.iter().map(|v| v.position).sum::<Vec3>() / 3.0;
                if let Some(ground) = data.terrain.ground(center.xz(), center.y) {
                    checked += 1;
                    matched += usize::from(colors.at(center.with_y(ground.height)).is_some());
                }
            }
        }
        println!(
            "{}: {matched}/{checked} ground contacts with texture colour",
            stage.name()
        );
        assert!(checked > 100 && matched * 100 / checked >= 95);
    }
    Ok(())
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn loads_installed_france_and_follows_route_to_finish() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let data = DriveData::load_installed(&game, true, Stage::France)?;
    assert!(data.stage.ground.iter().any(|m| !m.vertices.is_empty()));
    assert!(!data.stage.scenery.is_empty());
    // Single sponsor sheets must show their reverse, and authored pairs must cull it.
    let faces_at = |point: Vec3| {
        data.stage.scenery.iter().flat_map(move |material| {
            material
                .cells
                .iter()
                .flat_map(move |(&(_, _, double_sided), vertices)| {
                    vertices.chunks_exact(3).filter_map(move |face| {
                        let center = face.iter().map(|v| v.vertex.position).sum::<Vec3>() / 3.0;
                        (center.distance(point) < 0.02).then_some(double_sided)
                    })
                })
        })
    };
    assert_eq!(
        faces_at(vec3(-1436.8734, 26.774872, 534.01044)).collect::<Vec<_>>(),
        [true]
    );
    assert_eq!(
        faces_at(vec3(-734.67706, 13.019028, 858.4135)).collect::<Vec<_>>(),
        [false, false]
    );
    assert_eq!(data.ground.surface, terrain::ASPHALT);
    let textures = decode(&game.join("Game/Cars/206a1.bfl"))?;
    let setup = Stage::France.default_206_setup();
    let (geometry, _) = load_race_206(&game, &textures, setup.tires)?;
    let mut axles = geometry
        .axles
        .with_profile(suspension_profile::DEFAULT_PROFILE)?;
    axles.apply_suspension_setup(setup, false);
    let spawn = Car::at_start(data.position, data.heading, data.ground, axles).with_setup(setup);
    let nearby = data.obstacles.at(billboard_basis(
        camera_target(&spawn),
        chase_camera(&spawn, &data.terrain),
    ));
    assert!(
        !nearby.overlaps(&geometry.collider, spawn.pose()),
        "Grille occupée par le décor"
    );
    // Start each controlled sweep just before the rigid hit preceding an F9 marker.
    let mut props = data.stage.props;
    let sites = [
        (
            vec3(-1424.4073, 15.906762, 948.24695),
            4.751742,
            0.012264207,
            0.045477286,
            vec2(-9.799708, 0.4880467),
            vec2(-1426.478, 946.93304),
        ),
        (
            vec3(-1600.0785, 37.492508, 433.09482),
            2.8379803,
            0.0067265476,
            -0.035593037,
            vec2(4.6077375, -9.191246),
            vec2(-1600.3229, 430.83606),
        ),
    ];
    for (position, heading, pitch, roll, velocity, shrub_center) in sites {
        let direction = velocity.normalize();
        let billboard = BillboardBasis::new(vec3(direction.x, 0.0, direction.y));
        let fixed = data.obstacles.at(billboard);
        let mut car = Car::at_start(position, heading, data.ground, axles);
        car.position = position;
        car.pitch = pitch;
        car.roll = roll;
        car.set_rolling_velocity(velocity, axles);
        for _ in 0..48 {
            let before = car;
            let travel = vec3(car.velocity.x, 0.0, car.velocity.y) * STEP;
            assert!(
                fixed.cast(&geometry.collider, car.pose(), travel).is_none(),
                "Rigid obstacle at {}",
                car.position
            );
            car.position += travel;
            step_props(
                &mut props,
                &data.obstacles,
                &geometry.collider,
                &data.terrain,
                billboard,
                before,
                &mut car,
                axles,
            );
        }
        let shrub = props
            .iter()
            .filter_map(|prop| prop.transform(billboard, 1.0))
            .find(|pose| pose.origin.xz().distance(shrub_center) < 0.05)
            .expect("The shrub at the F9 marker must bend");
        assert!(shrub.axes.y_axis.xz().dot(direction) > 0.8);
        let speed_lost = velocity.length() - car.velocity.length();
        println!("Shrub at {shrub_center}: speed loss {speed_lost:.2} m/s");
        assert!((0.85..1.6).contains(&speed_lost), "{speed_lost:.2} m/s");
        assert!((car.position - position).xz().dot(direction) > 3.0);
        props.iter_mut().for_each(Prop::reset);
    }

    // The red sign struck by the Stratos at the second session's F9 location.
    let package = vehicle::Package::load(&game, "stratos")?;
    let (stratos, _) = package.model()?;
    let stratos_axles = stratos.axles;
    let billboard = BillboardBasis::new(Vec3::Z);
    let position = vec3(-1601.747, 37.25214, 459.98007);
    let ground = data.terrain.ground(position.xz(), position.y).unwrap();
    let mut car = Car::at_start(position, 0.66596866, ground, stratos_axles);
    car.position = position;
    let velocity = vec2(2.2817788, 15.393917);
    car.set_rolling_velocity(velocity, stratos_axles);
    let mut peak_loss = 0.0_f32;
    for _ in 0..35 {
        let before = car;
        let travel = vec3(car.velocity.x, 0.0, car.velocity.y) * STEP;
        assert!(
            data.obstacles
                .at(billboard)
                .cast(&stratos.collider, car.pose(), travel)
                .is_none()
        );
        car.position += travel;
        step_props(
            &mut props,
            &data.obstacles,
            &stratos.collider,
            &data.terrain,
            billboard,
            before,
            &mut car,
            stratos_axles,
        );
        peak_loss = peak_loss.max(before.velocity.length() - car.velocity.length());
    }
    let sign = props
        .iter()
        .filter_map(|prop| prop.transform(billboard, 1.0))
        .find(|pose| pose.origin.xz().distance(vec2(-1600.9, 461.7)) < 0.1)
        .expect("The roadside sign at the F9 collision must fold");
    assert_eq!(sign.position, sign.origin);
    assert!(sign.axes.y_axis.z > 0.9);
    println!(
        "Red sign: initial hit {peak_loss:.2} m/s at {:.1} km/h",
        velocity.length() * 3.6
    );
    assert!(peak_loss > 3.2, "Initial hit: {peak_loss:.2} m/s");

    // A fresh pass presses the already flat sign on the chosen side of the car.
    let sign_tip = sign.origin.xz() + vec2(0.15, 1.2);
    for (offset, expected_yaw) in [(-0.55, 1.0), (0.55, -1.0), (2.0, 0.0)] {
        let point = sign_tip + vec2(offset, 0.0);
        let ground = data.terrain.ground(point, sign.origin.y).unwrap();
        let mut crossing = Car::at_start(
            vec3(point.x, ground.height, point.y),
            0.0,
            ground,
            stratos_axles,
        );
        crossing.set_rolling_velocity(Vec2::Y * 8.0, stratos_axles);
        let before = crossing;
        crossing.position.z += 8.0 * STEP;
        step_props(
            &mut props,
            &data.obstacles,
            &stratos.collider,
            &data.terrain,
            billboard,
            before,
            &mut crossing,
            stratos_axles,
        );
        let loss = 8.0 - crossing.velocity.length();
        if expected_yaw == 0.0 {
            assert_eq!(loss, 0.0);
        } else {
            assert!((0.03..0.034).contains(&loss), "Flat sign: {loss:.3} m/s");
            assert!(crossing.angular_speed.y * expected_yaw > 0.005);
        }
    }

    // Cross the foliage near the marker from the track side. It brakes only
    // while the masked mesh touches the car, without moving any scenery.
    let hedge = vec2(-713.2254, 865.3571);
    let direction = vec2(0.915, -0.395).normalize();
    let approach = hedge - direction * 2.5;
    let ground = data.terrain.ground(approach, 12.6).unwrap();
    let mut crossing = Car::at_start(
        vec3(approach.x, ground.height, approach.y),
        direction.x.atan2(direction.y),
        ground,
        axles,
    );
    crossing.set_rolling_velocity(direction * 8.0, axles);
    props.iter_mut().for_each(Prop::reset);
    let mut brushes = 0;
    for _ in 0..80 {
        let before = crossing;
        let travel = vec3(crossing.velocity.x, 0.0, crossing.velocity.y) * STEP;
        crossing.position += travel;
        let brushing = data
            .obstacles
            .brush_contact(&geometry.collider, before.pose(), crossing.pose())
            .is_some();
        step_props(
            &mut props,
            &data.obstacles,
            &geometry.collider,
            &data.terrain,
            billboard,
            before,
            &mut crossing,
            axles,
        );
        let loss = before.velocity.length() - crossing.velocity.length();
        if brushing {
            assert!(
                data.obstacles
                    .at(billboard)
                    .cast(&geometry.collider, before.pose(), travel)
                    .is_none()
            );
            assert!((0.01..0.06).contains(&loss), "Brushing loss: {loss}");
            brushes += 1;
        } else {
            assert_eq!(loss, 0.0);
        }
    }
    assert!(brushes > 5 && brushes < 75, "{brushes} brush contact steps");
    assert!(
        props
            .iter()
            .all(|prop| prop.transform(billboard, 1.0).is_none())
    );

    assert_installed_sign_folds(
        &mut props,
        &data.obstacles,
        &data.terrain,
        &geometry.collider,
        axles,
        vec3(-995.8, 19.5, 361.8),
        vec2(0.966, -0.259),
    );

    let mut parked = spawn;
    for _ in 0..240 {
        assert!(parked.step(
            Controls {
                handbrake: true,
                ..Controls::default()
            },
            &data.terrain,
            nearby,
            &geometry.collider,
            axles
        ));
    }
    assert!(parked.position.xz().distance(spawn.position.xz()) < 0.15);
    let mut driving = parked;
    for _ in 0..360 {
        assert!(driving.step(
            Controls {
                accelerate: 0.65,
                ..Controls::default()
            },
            &data.terrain,
            nearby,
            &geometry.collider,
            axles
        ));
    }
    assert!(
        driving.position.xz().distance(parked.position.xz()) > 5.0,
        "Départ bloqué"
    );
    let bytes = decode(&game.join("Game/Tracks/France/fra01hi.bfl"))?;
    let entries = archive(&bytes)?;
    let cat = entries["fra01.cat"];
    let mut route = data.route.unwrap();
    assert_eq!(route.splits(), 8);
    let mut previous = data.position.xz();
    let mut elapsed = 0.0;
    let mut calls = 0;
    let mut coverage = 0;
    let mut surfaces = std::collections::BTreeMap::<u16, usize>::new();
    for node in cat.chunks_exact(44).skip(2) {
        let fixed = |offset| -> Result<f32> {
            Ok(i32::from_le_bytes(crate::field(node, offset)?) as f32 / 65536.0)
        };
        let point = track_to_world(vec3(fixed(0)?, fixed(4)?, fixed(8)?));
        if let Some(hit) = data.terrain.ground(point.xz(), point.y) {
            coverage += 1;
            *surfaces.entry(hit.surface).or_default() += 1;
        }
        let from = previous;
        for step in 1..=10 {
            let current = from.lerp(point.xz(), step as f32 / 10.0);
            elapsed += 0.05;
            calls += usize::from(route.next_call(previous, 22.0).is_some());
            if route.update(previous, current, elapsed) {
                println!(
                    "France 1: sol sur {coverage} points, surfaces {surfaces:?}, {calls} annonces, départ {:?}",
                    data.ground.surface
                );
                assert_eq!(route.progress(), 1.0);
                assert_eq!(route.split_times().len(), 8);
                assert!(route.split_times().windows(2).all(|p| p[0] < p[1]));
                assert!(calls > 10);
                assert!(coverage > 490);
                assert!(surfaces.get(&terrain::ASPHALT).copied().unwrap_or(0) > 490);
                return Ok(());
            }
            previous = current;
        }
    }
    Err("Arrivée de France 1 non atteinte".into())
}
