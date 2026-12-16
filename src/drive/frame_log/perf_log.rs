use std::{
    fs::File,
    io::{self, Write},
    sync::{
        Arc,
        atomic::{AtomicU64, Ordering},
        mpsc::{self, SyncSender},
    },
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

use glam::Vec3;

use super::create_log;

const SLOW_FRAME: Duration = Duration::from_millis(12);
const REPORT_INTERVAL: Duration = Duration::from_secs(1);

pub(in crate::drive) struct FrameTiming {
    pub simulation: Duration,
    pub particles: Duration,
    pub audio: Duration,
    pub render: Duration,
    pub between_frames: Duration,
    pub physics_steps: u32,
    pub position: Vec3,
    pub speed_kmh: f32,
    pub size: (u32, u32),
    pub submitted_particles: usize,
}

impl FrameTiming {
    fn total(&self) -> Duration {
        self.simulation + self.audio + self.render + self.between_frames
    }
}

struct SlowFrames {
    first: Duration,
    worst_at: Duration,
    worst: FrameTiming,
    count: u32,
    particle_counts: (usize, usize),
}

pub(in crate::drive) struct FrameLog {
    started: Instant,
    pending: Option<SlowFrames>,
    dropped: Arc<AtomicU64>,
    writer: Option<(SyncSender<SlowFrames>, JoinHandle<()>)>,
}

impl FrameLog {
    pub fn start() -> io::Result<Self> {
        let (file, path) = create_log("drive")?;
        let log = Self::with_file(file, 8)?;
        eprintln!("Journal de roulage : {}", path.display());
        Ok(log)
    }

    fn with_file(mut file: File, capacity: usize) -> io::Result<Self> {
        writeln!(
            file,
            "elapsed_s,slow_frames,frame_ms,simulation_ms,audio_ms,render_cpu_ms,between_frames_ms,physics_steps,x,y,z,speed_kmh,width,height,particles_ms,particles_alive,chips_alive,particles_submitted"
        )?;
        let dropped = Arc::new(AtomicU64::new(0));
        let worker_dropped = Arc::clone(&dropped);
        let (sender, receiver) = mpsc::sync_channel::<SlowFrames>(capacity);
        let worker = thread::Builder::new()
            .name("cmr2-frame-log".into())
            .spawn(move || {
                for report in receiver {
                    let frame = report.worst;
                    let ms = |time: Duration| time.as_secs_f64() * 1000.0;
                    if let Err(error) = writeln!(
                        file,
                        "{:.3},{},{:.3},{:.3},{:.3},{:.3},{:.3},{},{:.2},{:.2},{:.2},{:.1},{},{},{:.3},{},{},{}",
                        report.worst_at.as_secs_f64(),
                        report.count,
                        ms(frame.total()),
                        ms(frame.simulation),
                        ms(frame.audio),
                        ms(frame.render),
                        ms(frame.between_frames),
                        frame.physics_steps,
                        frame.position.x,
                        frame.position.y,
                        frame.position.z,
                        frame.speed_kmh,
                        frame.size.0,
                        frame.size.1,
                        ms(frame.particles),
                        report.particle_counts.0,
                        report.particle_counts.1,
                        frame.submitted_particles,
                    ) {
                        eprintln!("Écriture du journal de roulage interrompue : {error}");
                        break;
                    }
                }
                let count = worker_dropped.load(Ordering::Relaxed);
                let _ = writeln!(file, "# dropped_samples={count}");
                let _ = file.flush();
                if count > 0 {
                    eprintln!("Journal de roulage : {count} échantillon(s) ignoré(s) (channel plein)");
                }
            })?;
        Ok(Self {
            started: Instant::now(),
            pending: None,
            dropped,
            writer: Some((sender, worker)),
        })
    }

    pub fn record(
        &mut self,
        now: Instant,
        frame: FrameTiming,
        particle_counts: impl FnOnce() -> (usize, usize),
    ) {
        let elapsed = now.duration_since(self.started);
        if self
            .pending
            .as_ref()
            .is_some_and(|pending| elapsed - pending.first >= REPORT_INTERVAL)
        {
            self.send_pending();
        }
        if frame.total() < SLOW_FRAME {
            return;
        }
        if let Some(pending) = &mut self.pending {
            pending.count += 1;
            if frame.total() > pending.worst.total() {
                pending.worst_at = elapsed;
                pending.worst = frame;
                pending.particle_counts = particle_counts();
            }
        } else {
            self.pending = Some(SlowFrames {
                first: elapsed,
                worst_at: elapsed,
                worst: frame,
                count: 1,
                particle_counts: particle_counts(),
            });
        }
    }

    fn send_pending(&mut self) {
        if let (Some((sender, _)), Some(report)) = (&self.writer, self.pending.take()) {
            // Slow storage must never block the rendering thread.
            if sender.try_send(report).is_err() {
                self.dropped.fetch_add(1, Ordering::Relaxed);
            }
        }
    }
}

impl Drop for FrameLog {
    fn drop(&mut self) {
        self.send_pending();
        if let Some((sender, worker)) = self.writer.take() {
            drop(sender);
            let _ = worker.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use std::{
        fs,
        time::{SystemTime, UNIX_EPOCH},
    };

    use super::*;

    #[test]
    fn frame_log_writes_slow_frame_and_dropped_samples_footer() -> io::Result<()> {
        let stamp = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_nanos();
        let path = std::env::temp_dir().join(format!(
            "cmr2-test-perf-log-{}-{stamp}.csv",
            std::process::id()
        ));
        {
            let file = File::create(&path)?;
            let mut log = FrameLog::with_file(file, 4)?;
            let now = Instant::now();
            log.record(
                now,
                FrameTiming {
                    simulation: Duration::from_millis(4),
                    particles: Duration::from_millis(1),
                    audio: Duration::from_millis(2),
                    render: Duration::from_millis(8),
                    between_frames: Duration::from_millis(2),
                    physics_steps: 2,
                    position: Vec3::new(1.0, 2.0, 3.0),
                    speed_kmh: 95.5,
                    size: (1280, 720),
                    submitted_particles: 42,
                },
                || (10, 5),
            );
        }
        let csv = fs::read_to_string(&path)?;
        let _ = fs::remove_file(&path);
        let lines: Vec<&str> = csv.lines().collect();
        assert_eq!(lines.len(), 3);
        assert!(lines[0].starts_with("elapsed_s,slow_frames,"));
        assert_eq!(lines[2], "# dropped_samples=0");
        Ok(())
    }
}
