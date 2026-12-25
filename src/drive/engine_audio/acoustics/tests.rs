use std::{
    sync::Arc,
    thread,
    time::{Duration, Instant},
};

use audionimbus as steam;
use glam::{Vec3, vec2, vec3};

use crate::Result;

use super::{
    BLOCK, DIFFUSE_SOURCES, Exchange, ImpactReflections, Layout, Pose, Renderer, SOURCES,
    SPEED_OF_SOUND,
    geometry::{Geometry, apply_exhaust_occlusion, diffuse_gain, distance_gain, point},
    reflections::{LateReflections, Voice},
    simulation::Simulation,
    steam_decimation,
    wet_bus::{AsyncWetBus, WetBus},
};

fn wall() -> Geometry {
    Geometry {
        vertices: Arc::from(
            [
                vec3(0.0, -20.0, -20.0),
                vec3(0.0, -20.0, 20.0),
                vec3(0.0, 20.0, 20.0),
                vec3(0.0, 20.0, -20.0),
            ]
            .map(point),
        ),
        triangles: Arc::from([steam::Triangle::new(0, 1, 2), steam::Triangle::new(0, 2, 3)]),
        materials: Arc::from([6; 2]),
    }
}

fn pose(listener: Vec3, source: Vec3) -> Pose {
    Pose {
        listener,
        ahead: Vec3::Z,
        up: Vec3::Y,
        sources: [source; SOURCES],
        exhaust_occlusion: 0.0,
        cut: 1,
        enabled: true,
    }
}

#[test]
fn exhaust_occlusion_muffles_highs_more_than_lows() {
    let base = [1.0, 1.0, 1.0];
    assert_eq!(apply_exhaust_occlusion(base, 0.0), base);
    let muffled = apply_exhaust_occlusion(base, 1.0);
    assert!(muffled[0] > muffled[1] && muffled[1] > muffled[2]);
    assert!(muffled[2] < 0.15);
}

#[test]
fn binaural_localizes_source_to_the_right_ear() -> Result<()> {
    const RATE: f32 = 48_000.0;
    let exchange = Arc::new(Exchange::default());
    let mut renderer = Renderer::new(wall(), exchange.clone(), &[1, 2], RATE, true)?;
    // Listener at origin facing +Z, up +Y => right is -X in this left-handed axis (ahead x up).
    let mut view = pose(vec3(-10.0, 0.0, 0.0), vec3(-12.0, 0.0, 0.0));
    view.cut = 1;
    renderer.update(&exchange, view);
    let mut left_energy = 0.0_f32;
    let mut right_energy = 0.0_f32;
    for frame in 0..(BLOCK * 6) {
        let phase = (frame as f32) * std::f32::consts::TAU * 880.0 / RATE;
        let mut out = [0.0; 8];
        renderer.frame(
            [phase.sin(), 0.0, 0.0, 0.0, 0.0, 0.0],
            ImpactReflections::default(),
            &mut out,
        );
        assert!(out.into_iter().all(f32::is_finite));
        if frame >= BLOCK * 2 {
            left_energy += out[0] * out[0];
            right_energy += out[1] * out[1];
        }
    }
    assert!(
        right_energy > left_energy * 1.5,
        "expected right ear louder: left={left_energy:.4}, right={right_energy:.4}"
    );
    Ok(())
}

#[test]
fn binaural_with_reflections_works_at_88200_hz() -> Result<()> {
    const RATE: f32 = 88_200.0;
    let exchange = Arc::new(Exchange::default());
    let mut renderer = Renderer::new(wall(), exchange.clone(), &[1, 2, 4, 8, 16, 32], RATE, true)?;
    assert_eq!(renderer.decimation, 2);
    assert!(renderer.direct_binaural.is_some());
    let listener = vec3(-3.0, 0.0, -4.0);
    let mut view = pose(listener, vec3(-3.0, 0.0, 4.485281));
    view.cut = 1;
    *exchange.pose.lock().unwrap() = Some(view);
    let deadline = Instant::now() + Duration::from_secs(5);
    while exchange.reflections.lock().unwrap().is_none() {
        assert!(Instant::now() < deadline, "timed out waiting for reflections");
        thread::sleep(Duration::from_millis(10));
    }
    renderer.update(&exchange, view);
    let mut wet_peak = 0.0_f32;
    for frame in 0..(RATE as usize / 2) {
        let mut out = [0.0; 8];
        let impulse = if frame < 16 { 1.0 } else { 0.0 };
        renderer.frame(
            [impulse, 0.0, 0.0, 0.0, 0.0, 0.0],
            ImpactReflections::default(),
            &mut out,
        );
        assert!(out.into_iter().all(f32::is_finite));
        if frame > (RATE * 0.04) as usize {
            wet_peak = wet_peak.max(out[0].abs().max(out[1].abs()));
        }
    }
    assert!(
        wet_peak > 1e-4,
        "expected audible binaural reflections at 88200 Hz, got peak={wet_peak}"
    );
    Ok(())
}

#[test]
fn wall_filters_direct_sound_and_returns_a_delayed_reflection() -> Result<()> {
    let context = steam::Context::try_new(&steam::ContextSettings::new())?;
    let settings = steam::AudioSettings {
        frame_size: BLOCK as u32,
        sampling_rate: 48_000,
    };
    let simulation = Simulation::new(&context, wall(), &settings)?;
    let listener = vec3(-3.0, 0.0, -4.0);
    let blocked = pose(listener, vec3(3.0, 0.0, 2.0));
    let clear = pose(listener, vec3(-3.0, 0.0, 4.485281));
    let (blocked, _) = simulation.step(blocked, false)?;
    let (gains, ir) = simulation.step(clear, true)?;
    for (blocked, clear) in blocked.into_iter().zip(gains) {
        assert!(blocked[0] < clear[0] * 0.32);
        assert!(blocked[2] < blocked[0]);
        assert!((clear[0] - distance_gain(8.485281)).abs() < 0.03);
    }

    let mut wet = WetBus::new(&context, &settings, &Layout::new(&[1, 2, 4, 8, 16, 32]), None)?;
    if let Some(paths) = ir {
        wet.set_params(paths);
    }
    let mut voice = Voice::new(settings.sampling_rate as f32);
    voice.target_delay =
        listener.distance(clear.sources[0]) * settings.sampling_rate as f32 / SPEED_OF_SOUND;
    voice.delay = voice.target_delay;
    let mut peak = (0.0_f32, 0);
    let mut onset = None;
    for frame in 0..(settings.sampling_rate as usize / 2) {
        let mut out = [0.0; 8];
        let arrived = voice.propagate(f32::from(frame == 0), 1.0);
        wet.sample(
            [arrived, 0.0, 0.0, 0.0, 0.0, 0.0],
            clear.listener_space(),
            &mut out,
        );
        assert!(out.into_iter().all(f32::is_finite));
        assert_eq!(out[3], 0.0);
        let level = out.into_iter().map(f32::abs).fold(0.0, f32::max);
        if level > 1e-5 {
            onset.get_or_insert(frame);
        }
        if level > peak.0 {
            peak = (level, frame);
        }
    }
    let direct = voice.target_delay as usize;
    assert!(peak.0 > 1e-4, "no reflected audio, peak {peak:?}");
    assert!(
        onset.is_some_and(|frame| frame >= direct + BLOCK - 1),
        "reflection onset {onset:?}"
    );
    assert!(
        ((direct + BLOCK + 8)..(direct + BLOCK + 960)).contains(&peak.1),
        "reflection peak {peak:?}, direct arrival at {direct}"
    );
    Ok(())
}

#[test]
fn diffuse_sound_survives_a_wall_and_matters_more_at_distance() -> Result<()> {
    const RATE: f32 = 48_000.0;
    let context = steam::Context::try_new(&steam::ContextSettings::new())?;
    let settings = steam::AudioSettings {
        frame_size: BLOCK as u32,
        sampling_rate: RATE as u32,
    };
    let simulation = Simulation::new(&context, wall(), &settings)?;
    let exchange = Arc::new(Exchange::default());
    let mut renderer = Renderer::new(wall(), exchange.clone(), &[1, 2, 4, 8, 16, 32], RATE, false)?;
    let listener = vec3(-3.0, 0.0, 0.0);
    let mut view = pose(listener, listener);
    let mut measure = |distance, blocked, diffuse: bool| -> Result<f32> {
        view.listener = if blocked {
            listener
        } else {
            listener + Vec3::Z * 40.0
        };
        view.sources = [view.listener + Vec3::X * distance; SOURCES];
        view.cut += 1;
        renderer.update(&exchange, view);
        renderer.bands = simulation.step(view, false)?.0;
        if !diffuse {
            renderer.diffuse[0].target_gain = 0.0;
        }
        let mut power = 0.0;
        for frame in 0..RATE as usize {
            let phase = frame as f32 * std::f32::consts::TAU / RATE;
            let signal = 0.35 * ((600.0 * phase).sin() + (917.0 * phase).sin());
            let mut out = [0.0; 8];
            renderer.frame(
                [signal, 0.0, 0.0, 0.0, 0.0, 0.0],
                ImpactReflections::default(),
                &mut out,
            );
            assert_eq!(out[3], 0.0);
            if frame >= RATE as usize * 3 / 4 {
                power += out.into_iter().map(|sample| sample * sample).sum::<f32>();
            }
        }
        Ok((power / (RATE / 4.0)).sqrt())
    };
    let near_clear = measure(8.0, false, true)?;
    let near_blocked = measure(8.0, true, true)?;
    let far_clear = measure(120.0, false, true)?;
    let far_blocked = measure(120.0, true, true)?;
    let far_direct = measure(120.0, true, false)?;
    eprintln!(
        "RMS: near clear {near_clear:.3}, near blocked {near_blocked:.3}, \
         far clear {far_clear:.3}, far blocked {far_blocked:.3}, far direct {far_direct:.3}"
    );
    assert!(far_blocked > 2.0 * far_direct);
    assert!(near_blocked < near_clear && far_blocked < far_clear);
    assert!(far_blocked < near_blocked);
    assert!(far_blocked / far_clear > near_blocked / near_clear);
    assert_eq!(diffuse_gain(1_400.0), 0.0);

    // Fill the diffuse history, then cut before its late taps can finish.
    view.cut += 1;
    view.listener = listener;
    view.sources = [listener + Vec3::Z * 8.0; SOURCES];
    renderer.update(&exchange, view);
    for _ in 0..(RATE as usize / 10) {
        renderer.frame(
            [1.0, 1.0, 0.0, 0.0, 0.0, 0.0],
            ImpactReflections::default(),
            &mut [0.0; 8],
        );
    }
    view.cut += 1;
    renderer.update(&exchange, view);
    for _ in 0..(RATE as usize / 4) {
        let mut out = [0.0; 8];
        renderer.frame([0.0; SOURCES], ImpactReflections::default(), &mut out);
        assert_eq!(out, [0.0; 8]);
    }
    Ok(())
}

#[test]
fn each_wheel_convolves_its_own_signal_and_the_nearest_wheel_reflects_impacts() -> Result<()> {
    const RATE: f32 = 48_000.0;
    let context = steam::Context::try_new(&steam::ContextSettings::new())?;
    let settings = steam::AudioSettings {
        frame_size: BLOCK as u32,
        sampling_rate: RATE as u32,
    };
    let simulation = Simulation::new(&context, wall(), &settings)?;
    let exchange = Arc::new(Exchange::default());
    let mut renderer = Renderer::new(wall(), exchange.clone(), &[1, 2, 4, 8, 16, 32], RATE, false)?;
    let mut view = pose(vec3(-3.0, 0.0, -4.0), vec3(-3.0, 0.0, 4.5));
    for (wheel, position) in view.sources[DIFFUSE_SOURCES..].iter_mut().enumerate() {
        position.z += wheel as f32;
    }
    let (_, paths) = simulation.step(view, true)?;
    *exchange.reflections.lock().unwrap_or_else(|e| e.into_inner()) = Some((view.cut, paths.unwrap()));
    renderer.update(&exchange, view);
    renderer.bands.fill([0.0; 3]);

    for wheel in DIFFUSE_SOURCES..SOURCES {
        let route = renderer.impact_route(view.sources[wheel] + Vec3::Y * 0.3);
        assert_eq!(route.tire, wheel);
        let mut peak = 0.0_f32;
        for frame in 0..12_000 {
            let mut direct = [0.0; SOURCES];
            direct[wheel] = f32::from(frame == 0);
            let mut out = [0.0; 8];
            renderer.frame(direct, ImpactReflections::default(), &mut out);
            peak = peak.max(out.into_iter().map(f32::abs).fold(0.0, f32::max));
        }
        assert!(peak > 1e-4, "wheel {wheel}: {peak}");

        let mut peak = 0.0_f32;
        for frame in 0..12_000 {
            let mut impact = ImpactReflections::default();
            impact.scene[route.tire] = f32::from(frame == 0) * route.reflection_gain;
            let mut out = [0.0; 8];
            renderer.frame([0.0; SOURCES], impact, &mut out);
            peak = peak.max(out.into_iter().map(f32::abs).fold(0.0, f32::max));
        }
        assert!(peak > 1e-4, "impact at wheel {wheel}: {peak}");
    }
    Ok(())
}

#[cfg(windows)]
#[test]
#[ignore = "requiert les sons de collision de l’installation PC"]
fn distant_collision_is_directional_and_leaves_a_tail_without_a_scene_response() -> Result<()> {
    use super::super::impact::{ImpactCommands, ImpactMixer};
    use crate::drive::physics::Impacts;

    const RATE: f32 = 48_000.0;
    let game = crate::frontend::default_game().ok_or("installation PC introuvable")?;
    let exchange = Arc::new(Exchange::default());
    let mut renderer = Renderer::new(wall(), exchange.clone(), &[1, 2], RATE, false)?;
    let mut mixer = ImpactMixer::load(&game)?;
    let commands = ImpactCommands::default();
    let contact = Vec3::NEG_X * 120.0;
    let mut view = pose(Vec3::ZERO, contact);
    renderer.update(&exchange, view);
    let mut hits = Impacts::default();
    hits.scenery.record(9.0, -0.8, contact);
    commands.send(hits);
    mixer.receive(&commands, |position| renderer.impact_time(position));
    let routes = mixer.routes(|position| renderer.impact_route(position));
    let flight = (120.0 / SPEED_OF_SOUND * RATE) as usize;
    let mut last_dry = flight;
    let mut dry_peak = 0.0_f32;
    let mut wet = Vec::new();
    for frame in 0..(2.0 * RATE) as usize {
        let mut direct = [0.0; 8];
        let reflections = mixer.mix_spatial(RATE, &routes, &mut direct);
        assert_eq!(direct[0], 0.0);
        if frame < flight - 8 {
            assert_eq!(
                direct[1], 0.0,
                "early arrival at frame {frame}, expected {flight}"
            );
        }
        if direct[1] != 0.0 {
            last_dry = frame;
            dry_peak = dry_peak.max(direct[1].abs());
        }

        let mut out = [0.0; 8];
        renderer.frame([0.0; SOURCES], reflections, &mut out);
        wet.push([out[0], out[1]]);
    }
    assert!(dry_peak > 0.01);
    let wet_peak = |start: usize, end: usize, side: usize| {
        wet[start..end]
            .iter()
            .map(|frame| frame[side].abs())
            .fold(0.0, f32::max)
    };
    let early_end = flight + (0.080 * RATE) as usize;
    let early_right = wet_peak(flight, early_end, 1);
    assert!(early_right > 3.0 * wet_peak(flight, early_end, 0));
    let late_start = last_dry + (0.28 * RATE) as usize;
    let late_end = last_dry + (0.55 * RATE) as usize;
    let late_left = wet_peak(late_start, late_end, 0);
    let late_right = wet_peak(late_start, late_end, 1);
    eprintln!(
        "Collision à 120 m, pics direct / premiers retours à droite / traîne G-D : \
         {dry_peak:.4} / {early_right:.4} / {late_left:.4}-{late_right:.4}"
    );
    assert!(early_right > dry_peak * 0.25);
    assert!(late_left.min(late_right) > dry_peak * 0.025);

    view.cut += 1;
    renderer.update(&exchange, view);
    let mut out = [0.0; 8];
    renderer.frame([0.0; SOURCES], ImpactReflections::default(), &mut out);
    assert_eq!(out, [0.0; 8]);
    Ok(())
}

#[test]
fn propagation_delay_shifts_pitch_in_both_directions() {
    const RATE: f32 = 48_000.0;
    for meters_per_second in [-45.0, 0.0, 45.0] {
        let mut voice = Voice::new(RATE);
        voice.delay = RATE * 0.15;
        let mut previous = 0.0;
        let mut cycles = 0;
        for index in 0..48_000 {
            voice.target_delay =
                RATE * 0.15 + index as f32 * meters_per_second / SPEED_OF_SOUND;
            let input = (std::f32::consts::TAU * 1000.0 * index as f32 / RATE).sin();
            let sample = voice.propagate(input, 1.0 - (-35.0 / RATE).exp());
            if index >= 24_000 && previous <= 0.0 && sample > 0.0 {
                cycles += 1;
            }
            previous = sample;
        }
        let frequency = 2.0 * cycles as f32;
        let expected = 1000.0 * (1.0 - meters_per_second / SPEED_OF_SOUND);
        assert!(
            (frequency - expected).abs() < 3.0,
            "{frequency} Hz, expected {expected} Hz"
        );
    }
}

#[test]
fn listener_pans_a_source_on_the_correct_side_of_each_layout() {
    let view = pose(Vec3::ZERO, Vec3::NEG_X);
    let (right, _, ahead) = view.axes();
    let direction = view.sources[0];
    let relative = vec2(direction.dot(right), direction.dot(ahead));
    for mask in [0x03_u32, 0x3f, 0x60f, 0x63f] {
        let speakers = super::super::spatial::speaker_order(mask.count_ones() as usize, mask);
        let gains = Layout::new(&speakers).pan(relative);
        assert!(gains[1] > gains[0]);
        if speakers.len() > 2 {
            assert_eq!(gains[3], 0.0);
            assert!(gains[5] > gains[4]);
        }
    }
}

#[test]
fn distance_curve_keeps_far_sources_audible() {
    let level = distance_gain;
    // Near-field smooth monotonicity and anchor points.
    assert!((level(0.0) - 1.0).abs() < 1e-5);
    assert!(level(1.0) > 0.80 && level(1.0) <= 1.0);
    assert!(level(2.0) < level(1.0) && level(5.0) < level(2.0));
    // Physical 1/d far-field levels.
    let db = |a: f32, b: f32| 20.0 * (level(a) / level(b)).log10();
    let octave_50_100 = db(100.0, 50.0);
    let octave_150_300 = db(300.0, 150.0);
    assert!(
        (-6.2..-5.8).contains(&octave_50_100),
        "50->100 m octave={octave_50_100:.3} dB"
    );
    assert!(
        (-6.2..-5.8).contains(&octave_150_300),
        "150->300 m octave={octave_150_300:.3} dB"
    );
    let contrast_2_80 = db(2.0, 80.0);
    assert!(
        contrast_2_80 >= 28.0,
        "2 m vs 80 m contrast={contrast_2_80:.2} dB (expected >= 28 dB)"
    );
    // Clean taper past 0.85 * MAX_DELAY * SPEED_OF_SOUND to exact zero.
    assert!(level(1_250.0) < level(1_100.0));
    assert_eq!(distance_gain(1_400.0), 0.0);
}

#[cfg(windows)]
#[test]
#[ignore = "requiert les données de Finlande 1"]
fn simulates_the_same_finland_pass_from_chase_and_trackside() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("installation PC introuvable")?;
    let stage = super::super::super::DriveData::load(&game, false)?;
    let geometry = Geometry::new(&stage.terrain, &stage.obstacles);
    assert!(geometry.materials.contains(&3));
    let triangle_count = geometry.triangles.len();
    let context = steam::Context::try_new(&steam::ContextSettings::new())?;
    let settings = steam::AudioSettings {
        frame_size: BLOCK as u32,
        sampling_rate: 88_200,
    };
    let start = Instant::now();
    let simulation = Simulation::new(&context, geometry, &settings)?;
    let build = start.elapsed();
    let ahead = vec3(stage.heading.sin(), 0.0, stage.heading.cos());
    let right = ahead.cross(Vec3::Y);
    let roadside = stage.position + ahead * 12.0 + right * 8.0 + Vec3::Y * 1.7;
    let mut min_chase = 1.0_f32;
    let mut track_levels = Vec::new();
    let start = Instant::now();
    for traveled in (0..65).step_by(4) {
        let car = stage.position + ahead * traveled as f32;
        let height = stage
            .terrain
            .ground(vec2(car.x, car.z), car.y)
            .map_or(car.y, |g| g.height);
        let source = vec3(car.x, height + 0.6, car.z);
        let chase = source - ahead * 5.0 + Vec3::Y * 2.0;
        let (chase_gains, _) = simulation.step(pose(chase, source), true)?;
        let (track_gains, _) = simulation.step(pose(roadside, source), true)?;
        min_chase = min_chase.min(chase_gains[1][0]);
        track_levels.push(track_gains[1][0]);
    }
    let elapsed = start.elapsed();
    let loudest = track_levels.iter().copied().fold(0.0, f32::max);
    eprintln!(
        "{triangle_count} triangles, construction {build:?}, 34 simulations {elapsed:?}, point fixe {track_levels:?}"
    );
    assert!(min_chase > 0.0);
    assert!(loudest > track_levels[0]);
    assert!(loudest > 2.0 * track_levels.last().unwrap());
    let source = stage.position + Vec3::Y * 0.7;
    let mut view = pose(roadside, source);
    view.ahead = source - roadside;
    view.sources[1] -= ahead * 1.7;
    let (_, paths) = simulation.step(view, true)?;
    let mut engine = super::super::AudioSource::Installed("206").load(&game)?;
    engine.under_load = true;
    let mut energies = [0.0; DIFFUSE_SOURCES];
    for (i, path) in paths.unwrap().into_iter().take(DIFFUSE_SOURCES).enumerate() {
        let mut wet = WetBus::new(&context, &settings, &Layout::new(&[1, 2]), None)?;
        wet.params[0] = Some(path);
        let mut signal_power = 0.0_f32;
        let mut wet_power = 0.0_f32;
        let mut tail_power = 0.0_f32;
        for index in 0..44_100 {
            let mut frame = [0.0; 8];
            let sound = engine.sample(6100.0, 70.0, 0.5, 88_200.0, 0.002, false);
            let signal = if index < 17_640 {
                [sound.engine, sound.exhaust][i]
            } else {
                0.0
            };
            wet.sample(
                [signal, 0.0, 0.0, 0.0, 0.0, 0.0],
                view.listener_space(),
                &mut frame,
            );
            signal_power += signal * signal;
            let power = frame[0] * frame[0] + frame[1] * frame[1];
            wet_power += power;
            if index > 20_727 {
                tail_power += power;
            }
        }
        energies[i] = 10.0 * (wet_power / signal_power).log10();
        assert!(
            tail_power / signal_power > 1e-7,
            "missing reflection tail for source {i}"
        );
    }
    eprintln!(
        "Retour réfléchi moteur / échappement au départ, relatif au signal émis : {energies:?} dB"
    );
    assert!(energies.into_iter().all(|db| (-4.0..2.0).contains(&db)));
    Ok(())
}

#[cfg(windows)]
#[test]
#[ignore = "requiert les données de Finlande 1 et les sons de la 206"]
fn distant_206_has_a_gradual_late_tail_at_the_trackside_camera() -> Result<()> {
    const RATE: f32 = 48_000.0;
    let game = crate::frontend::default_game().ok_or("installation PC introuvable")?;
    let stage = super::super::super::DriveData::load(&game, false)?;
    let ahead = vec3(stage.heading.sin(), 0.0, stage.heading.cos());
    let roadside = stage.position + ahead * 12.0 + ahead.cross(Vec3::Y) * 8.0 + Vec3::Y * 1.7;
    let mut car = stage.position + ahead * 132.0;
    car.y = stage
        .terrain
        .ground(vec2(car.x, car.z), car.y)
        .map_or(car.y, |g| g.height)
        + 0.7;
    let mut view = pose(roadside, car);
    view.ahead = car - roadside;
    view.sources[1] -= ahead * 1.7;
    let settings = steam::AudioSettings {
        frame_size: BLOCK as u32,
        sampling_rate: RATE as u32,
    };
    let context = steam::Context::try_new(&steam::ContextSettings::new())?;
    let geometry = || Geometry::new(&stage.terrain, &stage.obstacles);
    let simulation = Simulation::new(&context, geometry(), &settings)?;
    let exchange = Arc::new(Exchange::default());
    let mut renderer = Renderer::new(geometry(), exchange.clone(), &[1, 2], RATE, false)?;
    let measure = |renderer: &mut Renderer, view: Pose, late: bool| -> Result<[f32; 5]> {
        let (bands, paths) = simulation.step(view, true)?;
        *exchange.reflections.lock().unwrap_or_else(|e| e.into_inner()) =
            Some((view.cut, paths.unwrap()));
        renderer.update(&exchange, view);
        renderer.bands = bands;
        if !late {
            for diffuse in &mut renderer.diffuse {
                diffuse.late_send = 0.0;
            }
        }
        let mut engine = super::super::AudioSource::Installed("206").load(&game)?;
        engine.under_load = true;
        let stop = 1.0;
        let windows = [
            (-0.24, -0.04),
            (0.35, 0.55),
            (0.80, 1.0),
            (1.35, 1.55),
            (2.30, 2.50),
        ];
        let mut power = [0.0; 5];
        let last_arrival = stop + roadside.distance(car) / SPEED_OF_SOUND;
        for index in 0..(4.0 * RATE) as usize {
            let time = index as f32 / RATE;
            let mut signals = [0.0; SOURCES];
            if time < stop {
                let sound = engine.sample(6100.0, 70.0, 0.5, RATE, 0.002, false);
                signals[0] = sound.engine;
                signals[1] = sound.exhaust;
            }
            let mut out = [0.0; 8];
            renderer.frame(signals, ImpactReflections::default(), &mut out);
            for (sum, (start, end)) in power.iter_mut().zip(windows) {
                if (start..end).contains(&(time - last_arrival)) {
                    *sum += out[0] * out[0] + out[1] * out[1];
                }
            }
        }
        let reference = power[0];
        Ok(power.map(|energy| 10.0 * (energy / reference).max(1e-12).log10()))
    };
    let before = measure(&mut renderer, view, false)?;
    view.cut += 1;
    let after = measure(&mut renderer, view, true)?;
    eprintln!("Traîne 206 à 120 m, dB relatifs avant/après : {before:.1?} / {after:.1?}");
    assert!(after[2] > before[2] + 12.0 && after[2] > -32.0);
    assert!(after[3] > -47.0);
    assert!(after[1..].windows(2).all(|pair| pair[0] > pair[1]));
    assert!(after[4] < after[3] - 10.0);
    Ok(())
}

#[test]
fn late_reflections_sanitizes_nan_and_recovers() {
    let mut late = LateReflections::new(48_000.0);
    let out_nan = late.sample([f32::NAN, f32::INFINITY]);
    assert!(out_nan[0].is_finite() && out_nan[1].is_finite());
    let mut energy = 0.0_f32;
    for frame in 0..12_000 {
        let input = if frame == 0 { [1.0, -1.0] } else { [0.0, 0.0] };
        let out = late.sample(input);
        assert!(out[0].is_finite() && out[1].is_finite());
        energy += out[0] * out[0] + out[1] * out[1];
    }
    assert!(energy > 0.01, "FDN should recover and ring normally: {energy}");
}

#[test]
fn direct_binaural_staggers_initial_cursors() -> Result<()> {
    let exchange = Arc::new(Exchange::default());
    let renderer = Renderer::new(wall(), exchange, &[1, 2], 48_000.0, true)?;
    let direct = renderer.direct_binaural.as_ref().expect("binaural active");
    for (i, effect) in direct.iter().enumerate() {
        assert_eq!(effect.cursor, i * BLOCK / SOURCES);
        assert_eq!(effect.phase_offset, i * BLOCK / SOURCES);
    }
    Ok(())
}

#[test]
fn steam_decimation_handles_high_sample_rates() {
    assert_eq!(steam_decimation(44_100.0), (1, 44_100));
    assert_eq!(steam_decimation(48_000.0), (1, 48_000));
    assert_eq!(steam_decimation(88_200.0), (2, 44_100));
    assert_eq!(steam_decimation(96_000.0), (2, 48_000));
    assert_eq!(steam_decimation(192_000.0), (4, 48_000));
}

#[test]
fn async_wet_bus_renders_reflections_and_clears_on_reset() -> Result<()> {
    let context = steam::Context::try_new(&steam::ContextSettings::new())?;
    let settings = steam::AudioSettings {
        frame_size: BLOCK as u32,
        sampling_rate: 48_000,
    };
    let simulation = Simulation::new(&context, wall(), &settings)?;
    let clear = pose(vec3(-3.0, 0.0, -4.0), vec3(-3.0, 0.0, 4.485281));
    let (_, paths) = simulation.step(clear, true)?;
    let wet_bus = WetBus::new(&context, &settings, &Layout::new(&[1, 2]), None)?;
    let mut async_wet = AsyncWetBus::start(wet_bus)?;
    async_wet.set_params(paths.unwrap());
    let mut peak = 0.0_f32;
    for block in 0..48 {
        for sample in 0..BLOCK {
            let impulse = if block == 0 && sample < 16 { 1.0 } else { 0.0 };
            let mut out = [0.0; 8];
            async_wet.sample(
                [impulse, 0.0, 0.0, 0.0, 0.0, 0.0],
                clear.listener_space(),
                &mut out,
            );
            assert!(out.into_iter().all(f32::is_finite));
            peak = peak.max(out[0].abs().max(out[1].abs()));
        }
        // Wait for the worker thread to consume this block before submitting the next
        // so the impulse block is never overwritten under heavy parallel test load.
        async_wet.wait_idle(Duration::from_secs(2));
        thread::sleep(Duration::from_millis(2));
    }
    assert!(peak > 1e-4, "expected async wet reflections, got peak={peak}");
    async_wet.reset();
    let mut out = [0.0; 8];
    async_wet.sample([0.0; SOURCES], clear.listener_space(), &mut out);
    assert_eq!(out, [0.0; 8]);
    Ok(())
}

#[test]
#[ignore = "profilage budget CPU 96 kHz"]
fn profile_96khz_cpu_budget() -> Result<()> {
    const RATE: f32 = 96_000.0;
    let total_frames = RATE as usize;
    for (label, speakers, binaural) in [
        ("5.1 enceintes", &[1_u32, 2, 4, 8, 16, 32][..], false),
        ("HRTF binaural", &[1_u32, 2][..], true),
    ] {
        let exchange = Arc::new(Exchange::default());
        let mut renderer = Renderer::new(wall(), exchange.clone(), speakers, RATE, binaural)?;
        assert_eq!(renderer.decimation, 2);
        let mut view = pose(vec3(-3.0, 0.0, -4.0), vec3(-3.0, 0.0, 4.5));
        view.cut = 1;
        renderer.update(&exchange, view);

        let start = Instant::now();
        let mut max_block = Duration::ZERO;
        let blocks = total_frames / BLOCK;
        for b in 0..blocks {
            let block_start = Instant::now();
            for i in 0..BLOCK {
                let phase = ((b * BLOCK + i) as f32) * std::f32::consts::TAU * 440.0 / RATE;
                let sig = 0.25 * phase.sin();
                let mut out = [0.0; 8];
                renderer.frame(
                    [sig, sig * 0.8, sig * 0.2, sig * 0.2, sig * 0.2, sig * 0.2],
                    ImpactReflections::default(),
                    &mut out,
                );
            }
            max_block = max_block.max(block_start.elapsed());
        }
        let elapsed = start.elapsed();
        let cpu_pct = elapsed.as_secs_f64() * 100.0;
        eprintln!(
            "Profilage 96 kHz ({label}) : 1.0 s rendu en {:.2} ms ({cpu_pct:.2}% temps réel, pic bloc 256 frames = {:.3} ms)",
            elapsed.as_secs_f64() * 1000.0,
            max_block.as_secs_f64() * 1000.0,
        );
        assert!(cpu_pct < 50.0, "Budget CPU 96 kHz dépassé ({label}) : {cpu_pct:.2}%");
    }
    Ok(())
}
