use std::sync::OnceLock;

use serde::{Deserialize, Serialize};

use super::Stage;
use super::astronomy::CivilDateTime;

const EMBEDDED_CHAMPIONSHIP_2000_JSON: &str = include_str!("../../data/championship_2000.json");

#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct ChampionshipCalendar {
    pub season: i32,
    pub name: String,
    pub rallies: Vec<RallySchedule>,
}

#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct RallySchedule {
    pub championship_order: u8,
    pub wrc_2000_round: u8,
    pub code: String,
    pub name: String,
    pub region: String,
    pub timezone: String,
    pub utc_offset_min: i16,
    pub start_date: String,
    pub end_date: String,
    pub atmosphere: RallyAtmosphereData,
    pub stages: Vec<StageSchedule>,
}

#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
pub struct RallyAtmosphereData {
    pub turbidity: f32,
    pub humidity: f32,
    pub mie_g: f32,
    pub mie_tint: [f32; 3],
    pub aerosol_scale_height_m: f32,
    pub aerial_rayleigh_scale: f32,
    pub aerial_mie_base: f32,
    pub base_cloud_coverage: f32,
    pub backdrop_albedo_srgb: [u8; 3],
}

#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct StageSchedule {
    pub number: u8,
    pub code: String,
    pub day: u8,
    pub is_super_special: bool,
    pub locale: String,
    pub date: String,
    pub local_time: String,
    pub latitude_deg: f64,
    pub longitude_deg: f64,
    pub altitude_m: f64,
    pub north_yaw_deg: f32,
    pub humidity: f32,
    pub default_weather: String,
}

#[derive(Clone, Copy, Debug)]
pub struct ResolvedStageEntry<'a> {
    pub rally: &'a RallySchedule,
    pub stage: &'a StageSchedule,
}

impl<'a> ResolvedStageEntry<'a> {
    pub fn start_datetime(&self) -> CivilDateTime {
        parse_date_time(&self.stage.date, &self.stage.local_time, self.rally.utc_offset_min)
            .expect("valid WRC 2000 stage date/time in championship_2000.json")
    }
}

fn parse_date_time(date: &str, time: &str, utc_offset_min: i16) -> Option<CivilDateTime> {
    CivilDateTime::parse_iso(&format!("{date}T{time}"), utc_offset_min)
}

static WRC_2000: OnceLock<ChampionshipCalendar> = OnceLock::new();

impl ChampionshipCalendar {
    pub fn wrc_2000() -> &'static Self {
        WRC_2000.get_or_init(|| {
            #[cfg(not(feature = "demo"))]
            {
                match std::fs::read_to_string("data/championship_2000.json") {
                    Ok(raw) => match serde_json::from_str::<ChampionshipCalendar>(&raw) {
                        Ok(cal) => return cal,
                        Err(err) => {
                            eprintln!(
                                "warning: failed to parse data/championship_2000.json ({err}); falling back to embedded WRC 2000 calendar"
                            );
                        }
                    },
                    Err(err) if err.kind() != std::io::ErrorKind::NotFound => {
                        eprintln!(
                            "warning: failed to read data/championship_2000.json ({err}); falling back to embedded WRC 2000 calendar"
                        );
                    }
                    Err(_) => {}
                }
            }
            serde_json::from_str(EMBEDDED_CHAMPIONSHIP_2000_JSON)
                .expect("embedded data/championship_2000.json must be valid JSON")
        })
    }

    pub fn rallies(&self) -> &[RallySchedule] {
        &self.rallies
    }

    pub fn rally_by_code(&self, code: &str) -> Option<&RallySchedule> {
        self.rallies.iter().find(|r| r.code.eq_ignore_ascii_case(code))
    }

    pub fn stage_by_code(&self, rally_code: &str, stage_number: u8) -> Option<ResolvedStageEntry<'_>> {
        let rally = self.rally_by_code(rally_code)?;
        let stage = rally.stages.iter().find(|s| s.number == stage_number)?;
        Some(ResolvedStageEntry { rally, stage })
    }

    pub fn stage_for(&self, stage: Option<Stage>) -> ResolvedStageEntry<'_> {
        let (code, num) = stage.unwrap_or(Stage::Finland).calendar_id();
        self.stage_by_code(code, num)
            .expect("all playable Stage variants must exist in championship_2000.json")
    }

    /// Pick a stage deterministically from a rally (ready for Single Stage random mode).
    pub fn pick_random_stage(&self, rally_code: &str, seed: u64) -> Option<ResolvedStageEntry<'_>> {
        let rally = self.rally_by_code(rally_code)?;
        if rally.stages.is_empty() {
            return None;
        }
        let idx = (seed as usize) % rally.stages.len();
        Some(ResolvedStageEntry {
            rally,
            stage: &rally.stages[idx],
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wrc_2000_calendar_has_exact_chronological_order_and_84_stages() {
        let cal = ChampionshipCalendar::wrc_2000();
        assert_eq!(cal.season, 2000);
        let codes: Vec<&str> = cal.rallies.iter().map(|r| r.code.as_str()).collect();
        assert_eq!(
            codes,
            vec!["swe", "ken", "gre", "fin", "fra", "ita", "aus", "uk"]
        );

        let expected_counts = [
            ("swe", 11usize),
            ("ken", 11),
            ("gre", 11),
            ("fin", 10),
            ("fra", 10),
            ("ita", 10),
            ("aus", 10),
            ("uk", 11),
        ];
        let mut total = 0usize;
        let mut prev_rally_start = String::new();
        for (idx, (code, count)) in expected_counts.iter().enumerate() {
            let rally = &cal.rallies[idx];
            assert_eq!(rally.code, *code);
            assert_eq!(rally.championship_order as usize, idx + 1);
            assert_eq!(rally.stages.len(), *count);
            assert!(
                rally.start_date > prev_rally_start,
                "rallies must be strictly chronological: {} <= {}",
                rally.start_date,
                prev_rally_start
            );
            prev_rally_start = rally.start_date.clone();
            total += rally.stages.len();

            let mut prev_day = 0u8;
            for (s_idx, st) in rally.stages.iter().enumerate() {
                assert_eq!(st.number as usize, s_idx + 1);
                assert!(st.day >= prev_day && (1..=3).contains(&st.day));
                prev_day = st.day;
                let dt = parse_date_time(&st.date, &st.local_time, rally.utc_offset_min)
                    .expect("valid stage datetime");
                assert_eq!(dt.year, 2000);
                assert!((-90.0..=90.0).contains(&st.latitude_deg));
                assert!((-180.0..=180.0).contains(&st.longitude_deg));
                assert!((0.0..=1.0).contains(&st.humidity));
            }
        }
        assert_eq!(total, 84);
    }

    #[test]
    fn every_playable_stage_resolves_in_calendar() {
        let cal = ChampionshipCalendar::wrc_2000();
        for stage in [
            None,
            Some(Stage::Finland),
            Some(Stage::Finland2),
            Some(Stage::Finland3),
            Some(Stage::Finland4),
            Some(Stage::Finland5),
            Some(Stage::Finland6),
            Some(Stage::Finland7),
            Some(Stage::Finland8),
            Some(Stage::Finland9),
            Some(Stage::Finland10),
            Some(Stage::Greece),
            Some(Stage::Greece2),
            Some(Stage::Greece3),
            Some(Stage::Greece4),
            Some(Stage::Greece5),
            Some(Stage::Greece6),
            Some(Stage::Greece7),
            Some(Stage::Greece8),
            Some(Stage::Greece9),
            Some(Stage::Greece10),
            Some(Stage::Greece11),
            Some(Stage::France),
            Some(Stage::Sweden),
            Some(Stage::Australia),
            Some(Stage::Kenya),
            Some(Stage::Italy),
            Some(Stage::Uk),
        ] {
            let entry = cal.stage_for(stage);
            let _ = entry.start_datetime();
        }
    }

    #[test]
    fn parse_date_time_delegates_to_civil_datetime_parse_iso() {
        let dt = parse_date_time("2000-08-18", "08:30", 180).expect("valid date/time");
        assert_eq!(dt.year, 2000);
        assert_eq!(dt.month, 8);
        assert_eq!(dt.day, 18);
        assert_eq!(dt.hour, 8);
        assert_eq!(dt.minute, 30);
        assert_eq!(dt.second, 0.0);
        assert_eq!(dt.utc_offset_min, 180);

        let dt_sec = parse_date_time("2000-11-24", "17:05:15", 0).expect("valid with seconds");
        assert_eq!(dt_sec.second, 15.0);

        assert!(parse_date_time("2000-13-01", "08:00", 0).is_none());
        assert!(parse_date_time("2000-08-18", "24:00", 0).is_none());
    }
}
