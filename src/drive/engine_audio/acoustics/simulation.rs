use std::{
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
    thread::{self, JoinHandle},
    time::Instant,
};

use audionimbus as steam;
use glam::Vec3;

use crate::Result;

use super::{
    AMBISONICS_ORDER, DIFFUSE_SAMPLES, Exchange, IR_DURATION, Pose, REFLECTION_BOUNCES,
    REFLECTION_RAYS, ReflectionPaths, SOURCES, TICK,
    geometry::{Geometry, MATERIALS, apply_exhaust_occlusion, direct_gains, point},
};

pub(super) fn try_sources<T>(create: impl FnMut(usize) -> Result<T>) -> Result<[T; SOURCES]> {
    let items = (0..SOURCES).map(create).collect::<Result<Vec<_>>>()?;
    Ok(items
        .try_into()
        .ok()
        .expect("fixed-size array conversion must match SOURCE_COUNT"))
}

pub(super) fn simulation_threads() -> u32 {
    thread::available_parallelism().map_or(2, |n| (n.get() / 2).clamp(2, 6)) as u32
}

pub(super) struct Simulation {
    simulator: steam::Simulator<
        steam::DefaultRayTracer,
        steam::Direct,
        steam::Reflections,
        (),
        steam::Convolution,
    >,
    sources: [steam::Source<steam::Direct, steam::Reflections, (), steam::Convolution>; SOURCES],
}

impl Simulation {
    pub(super) fn new(
        context: &steam::Context,
        geometry: Geometry,
        settings: &steam::AudioSettings,
    ) -> Result<Self> {
        let mut scene = steam::Scene::try_new(context)?;
        let mesh = steam::StaticMesh::try_new(
            &scene,
            &steam::StaticMeshSettings {
                vertices: &geometry.vertices,
                triangles: &geometry.triangles,
                material_indices: &geometry.materials,
                materials: &MATERIALS,
            },
        )?;
        scene.add_static_mesh(mesh);
        scene.commit();
        let mut simulator = steam::Simulator::try_new(
            context,
            &steam::SimulationSettings::new(settings)
                .with_direct(steam::DirectSimulationSettings::default())
                .with_reflections(steam::ConvolutionSettings {
                    max_num_rays: REFLECTION_RAYS,
                    num_diffuse_samples: DIFFUSE_SAMPLES,
                    max_duration: IR_DURATION,
                    max_num_sources: SOURCES as u32,
                    num_threads: simulation_threads(),
                    max_order: AMBISONICS_ORDER,
                }),
        )?;
        simulator.set_scene(&scene);
        let sources = try_sources(|_| Ok(steam::Source::try_new(&simulator)?))?;
        for source in &sources {
            simulator.add_source(source);
        }
        simulator.commit();
        Ok(Self { simulator, sources })
    }

    pub(super) fn step(
        &self,
        pose: Pose,
        reflect: bool,
    ) -> Result<([[f32; 3]; SOURCES], Option<ReflectionPaths>)> {
        let shared = steam::SimulationSharedInputs::new(pose.listener_space())
            .with_direct()
            .with_reflections(steam::ReflectionsSharedInputs {
                num_rays: REFLECTION_RAYS,
                num_bounces: REFLECTION_BOUNCES,
                duration: IR_DURATION,
                order: AMBISONICS_ORDER,
                irradiance_min_distance: 1.0,
            });
        self.simulator.set_shared_inputs(&shared)?;
        let direct = steam::DirectSimulationParameters::new()
            .with_air_absorption(steam::AirAbsorptionModel::default())
            .with_occlusion(
                steam::Occlusion::new(steam::OcclusionAlgorithm::Volumetric {
                    radius: 0.65,
                    num_occlusion_samples: 16,
                })
                .with_transmission(steam::TransmissionParameters {
                    num_transmission_rays: 3,
                }),
            );
        for (emitter, position) in self.sources.iter().zip(pose.sources) {
            let source = steam::CoordinateSystem {
                origin: point(position),
                ahead: point(Vec3::NEG_Z),
                ..Default::default()
            };
            emitter.set_inputs(&steam::SimulationInputs {
                source,
                parameters: steam::SimulationParameters::new()
                    .with_direct(direct.clone())
                    .with_reflections(steam::ConvolutionParameters::default()),
            })?;
        }
        self.simulator.run_direct();
        let mut bands = [[1.0; 3]; SOURCES];
        for (index, gains) in bands.iter_mut().enumerate() {
            let output = self.sources[index].get_direct_outputs()?;
            *gains = direct_gains(output, pose.listener.distance(pose.sources[index]));
            if index == 1 && pose.exhaust_occlusion > 0.0 {
                *gains = apply_exhaust_occlusion(*gains, pose.exhaust_occlusion);
            }
        }
        let reflections = if reflect {
            self.simulator.run_reflections()?;
            Some(try_sources(|index| {
                Ok(self.sources[index].get_reflections_outputs()?)
            })?)
        } else {
            None
        };
        Ok((bands, reflections))
    }
}

pub(super) struct Worker {
    stop: Arc<AtomicBool>,
    task: Option<JoinHandle<()>>,
}

impl Worker {
    pub(super) fn start(simulation: Simulation, exchange: Arc<Exchange>) -> Result<Self> {
        let stop = Arc::new(AtomicBool::new(false));
        let stopped = stop.clone();
        let task = thread::Builder::new()
            .name("cmr2-acoustics".into())
            .spawn(move || {
                let mut last_reflection = None;
                let mut logged = false;
                while !stopped.load(Ordering::Relaxed) {
                    let start = Instant::now();
                    let pose = *exchange.pose.lock().unwrap_or_else(|e| e.into_inner());
                    if let Some(pose) = pose.filter(|pose| pose.enabled) {
                        let reflect = last_reflection.is_none_or(|(cut, time): (u32, Instant)| {
                            cut != pose.cut || start.duration_since(time) >= 2 * TICK
                        });
                        match simulation.step(pose, reflect) {
                            Ok((bands, reflections)) => {
                                *exchange.paths.lock().unwrap_or_else(|e| e.into_inner()) =
                                    Some((pose.cut, bands));
                                if let Some(reflections) = reflections {
                                    *exchange
                                        .reflections
                                        .lock()
                                        .unwrap_or_else(|e| e.into_inner()) =
                                        Some((pose.cut, reflections));
                                    last_reflection = Some((pose.cut, start));
                                }
                            }
                            Err(error) if !logged => {
                                eprintln!("Simulation Steam Audio : {error}");
                                logged = true;
                            }
                            Err(_) => {}
                        }
                    }
                    thread::park_timeout(TICK.saturating_sub(start.elapsed()));
                }
                exchange.clear_cached_outputs();
            })?;
        Ok(Self {
            stop,
            task: Some(task),
        })
    }
}

impl Drop for Worker {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(task) = self.task.take() {
            task.thread().unpark();
            let _ = task.join();
        }
    }
}
