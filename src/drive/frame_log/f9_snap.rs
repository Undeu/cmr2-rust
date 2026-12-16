use std::{
    collections::VecDeque,
    fs::{self, File},
    io::BufWriter,
    path::PathBuf,
    sync::mpsc::{self, SyncSender},
    thread::{self, JoinHandle},
    time::SystemTime,
};

use crate::gfx::Image;
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Serialize, Deserialize)]
pub(in crate::drive) struct F9PoseSample {
    pub sim_s: f32,
    pub position: [f32; 3],
    pub heading_rad: f32,
    pub speed_kmh: f32,
    pub surface: u16,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub station_m: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lateral_offset_m: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub side: Option<String>,
    pub camera_eye: [f32; 3],
    pub camera_target: [f32; 3],
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub(in crate::drive) struct F9SnapRecord {
    pub seq: u32,
    pub stage: String,
    pub run: u32,
    pub now_png: String,
    pub now: F9PoseSample,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub minus_1s: Option<F9PoseSample>,
}

struct F9SaveJob {
    dir: PathBuf,
    record: F9SnapRecord,
    image: Image,
}

pub(in crate::drive) struct F9SnapRecorder {
    stage: String,
    dir: PathBuf,
    run: u32,
    seq: u32,
    history: VecDeque<F9PoseSample>,
    writer: Option<(SyncSender<F9SaveJob>, JoinHandle<()>)>,
}

impl F9SnapRecorder {
    pub fn new(stage: &str) -> Self {
        #[cfg(feature = "demo")]
        let base = crate::demo::data_dir().join("drive-logs").join("f9-snaps");
        #[cfg(not(feature = "demo"))]
        let base = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("target/drive-logs/f9-snaps");
        let timestamp = SystemTime::now()
            .duration_since(SystemTime::UNIX_EPOCH)
            .map_or(0, |d| d.as_millis());
        let safe_stage: String = stage
            .chars()
            .map(|c| {
                if c.is_ascii_alphanumeric() || matches!(c, '-' | '_') {
                    c.to_ascii_lowercase()
                } else {
                    '-'
                }
            })
            .collect();
        let dir = base.join(format!("{safe_stage}-{timestamp}-{}", std::process::id()));
        Self {
            stage: stage.to_owned(),
            dir,
            run: 1,
            seq: 0,
            history: VecDeque::with_capacity(256),
            writer: None,
        }
    }

    pub fn reset(&mut self) {
        self.run += 1;
        self.history.clear();
    }

    pub fn push_pose(&mut self, sample: F9PoseSample) {
        let cutoff = sample.sim_s - 1.8;
        while self.history.front().is_some_and(|old| old.sim_s < cutoff) {
            self.history.pop_front();
        }
        self.history.push_back(sample);
    }

    fn select_minus_1s(&self, now_s: f32) -> Option<F9PoseSample> {
        let target_t = now_s - 1.0;
        self.history
            .iter()
            .min_by(|a, b| {
                (a.sim_s - target_t)
                    .abs()
                    .total_cmp(&(b.sim_s - target_t).abs())
            })
            .filter(|s| (now_s - s.sim_s) >= 0.25)
            .cloned()
    }

    pub fn capture(&mut self, now: F9PoseSample, image: Image) {
        self.seq += 1;
        let minus_1s = self.select_minus_1s(now.sim_s);
        let now_png = format!("f9-{:03}-now.png", self.seq);
        let station_desc = now.station_m.map_or_else(
            || {
                format!(
                    "pos=({:.1},{:.1},{:.1})",
                    now.position[0], now.position[1], now.position[2]
                )
            },
            |s| {
                let lat = now.lateral_offset_m.unwrap_or(0.0);
                let side = now.side.as_deref().unwrap_or("centre");
                format!(
                    "km {:.3} ({:.1} m, {side} {:.2} m)",
                    s / 1000.0,
                    s,
                    lat.abs()
                )
            },
        );
        eprintln!(
            "[F9 #{}] {} ({:.0} km/h, surf {}) -> {}",
            self.seq,
            station_desc,
            now.speed_kmh,
            now.surface,
            self.dir.display()
        );
        let record = F9SnapRecord {
            seq: self.seq,
            stage: self.stage.clone(),
            run: self.run,
            now_png,
            now,
            minus_1s,
        };
        if self.writer.is_none() {
            let (sender, receiver) = mpsc::sync_channel::<F9SaveJob>(16);
            if let Ok(worker) = thread::Builder::new()
                .name("cmr2-f9-snap".into())
                .spawn(move || {
                    for job in receiver {
                        if let Err(err) = fs::create_dir_all(&job.dir) {
                            eprintln!("Capture F9 impossible : {err}");
                            continue;
                        }
                        let png_path = job.dir.join(&job.record.now_png);
                        job.image.export_png(&png_path.to_string_lossy());
                        let json_path = job.dir.join(format!("f9-{:03}.json", job.record.seq));
                        match File::create(&json_path) {
                            Ok(file) => {
                                if let Err(err) =
                                    serde_json::to_writer_pretty(BufWriter::new(file), &job.record)
                                {
                                    eprintln!("JSON F9 impossible : {err}");
                                }
                            }
                            Err(err) => eprintln!("JSON F9 impossible : {err}"),
                        }
                    }
                })
            {
                self.writer = Some((sender, worker));
            }
        }
        if let Some((sender, _)) = &self.writer {
            let _ = sender.try_send(F9SaveJob {
                dir: self.dir.clone(),
                record,
                image,
            });
        }
    }
}

impl Drop for F9SnapRecorder {
    fn drop(&mut self) {
        if let Some((sender, worker)) = self.writer.take() {
            drop(sender);
            let _ = worker.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_at(sim_s: f32) -> F9PoseSample {
        F9PoseSample {
            sim_s,
            position: [0.0, 0.0, sim_s * 10.0],
            heading_rad: 0.0,
            speed_kmh: 36.0,
            surface: 13,
            station_m: Some(sim_s * 10.0),
            lateral_offset_m: Some(0.0),
            side: Some("center".to_owned()),
            camera_eye: [0.0, 2.0, sim_s * 10.0 - 5.0],
            camera_target: [0.0, 1.0, sim_s * 10.0 + 5.0],
        }
    }

    #[test]
    fn f9_history_trims_old_poses_and_selects_closest_minus_1s() {
        let mut rec = F9SnapRecorder::new("France 1");
        for i in 0..30 {
            rec.push_pose(sample_at(i as f32 * 0.1));
        }
        // Latest is 2.9 s; cutoff is 1.1 s, so oldest kept >= 1.1 s
        assert!(rec.history.front().unwrap().sim_s >= 1.09);
        let picked = rec.select_minus_1s(2.9).expect("minus_1s sample");
        assert!((picked.sim_s - 1.9).abs() < 0.05);

        rec.reset();
        assert!(rec.history.is_empty());
        assert_eq!(rec.run, 2);
    }
}
