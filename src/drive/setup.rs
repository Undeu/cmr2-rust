use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub(crate) enum Tires {
    DryTarmac,
    WetTarmac,
    #[default]
    DryGravel,
    WetGravel,
    DryMud,
    WetMud,
    Snow,
}

impl Tires {
    pub const ALL: [Self; 7] = [
        Self::DryTarmac,
        Self::WetTarmac,
        Self::DryMud,
        Self::WetMud,
        Self::DryGravel,
        Self::WetGravel,
        Self::Snow,
    ];
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Adjustment {
    Tires,
    Gearing,
    Suspension,
    PowerSplit,
    BrakeBias,
    BrakePower,
    Steering,
}

impl Adjustment {
    pub const ALL: [Self; 7] = [
        Self::Tires,
        Self::Gearing,
        Self::Suspension,
        Self::PowerSplit,
        Self::BrakeBias,
        Self::BrakePower,
        Self::Steering,
    ];

    pub fn last_position(self) -> i32 {
        match self {
            Self::Tires => Tires::ALL.len() as i32 - 1,
            Self::Gearing => GEARING_OFFSETS.len() as i32 - 1,
            _ => 2 * HALF_RANGE,
        }
    }

    pub fn index(self) -> usize {
        Self::ALL
            .iter()
            .position(|&item| item == self)
            .expect("CarSetup variant must exist in Self::ALL")
    }
}

const HALF_RANGE: i32 = 5;
// Half steps allow the five original detents to span the full range evenly.
// The JSON continues to use the previous release's full steps.
const DEFAULT_GEARING: i32 = -15;
const MIN_STOCK_GEARING: i32 = -40;
const MAX_STOCK_GEARING: i32 = DEFAULT_GEARING;
const RIDE_HEIGHT_STEP_MM: i32 = 5;
const PREVIOUS_SPRING_RATE_STEP_PERCENT: i32 = 4;
const DEFAULT_BRAKE_BIAS: i32 = 4;
const DEFAULT_STEERING: i32 = 4;
const STRATOS_FRANCE_STEERING: i32 = -1;
const DEFAULT_BRAKE_POWER: i32 = 15;
const MIN_STOCK_BRAKE_POWER: i32 = 10;
const MAX_STOCK_BRAKE_POWER: i32 = 20;
const GEARING_OFFSETS: [i32; 5] = [-10, -5, 0, 5, 10];
const FRANCE_GEARING: i32 = -35;
const FRANCE_SUSPENSION: i32 = 15;
const TARMAC_REFERENCE_SUSPENSION: i32 = 10;
const TARMAC_RIDE_HEIGHT_MM: i32 = -24;
const TARMAC_HEIGHT_STEP_MM: i32 = 4;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub(crate) struct CarSetup {
    pub tires: Tires,
    #[serde(
        serialize_with = "serialize_gearing",
        deserialize_with = "deserialize_gearing"
    )]
    gearing: i32,
    #[serde(
        serialize_with = "serialize_suspension",
        deserialize_with = "deserialize_suspension"
    )]
    suspension: i32,
    #[serde(deserialize_with = "deserialize_level::<HALF_RANGE, _>")]
    power_split: i32,
    #[serde(deserialize_with = "deserialize_level::<DEFAULT_BRAKE_BIAS, _>")]
    brake_bias: i32,
    #[serde(deserialize_with = "deserialize_brake_power")]
    brake_power: i32,
    #[serde(deserialize_with = "deserialize_steering")]
    steering: i32,
    #[serde(skip)]
    tarmac_suspension: bool,
}

pub(super) struct SuspensionTuning {
    pub compression: [f32; 2],
    pub rebound: [f32; 2],
    pub top_out_window: f32,
    pub hydraulic_window_delta_mm: [f32; 2],
    pub rear_hydraulic_rate: f32,
}

impl Default for CarSetup {
    fn default() -> Self {
        Self {
            tires: Tires::default(),
            gearing: DEFAULT_GEARING,
            suspension: HALF_RANGE,
            power_split: HALF_RANGE,
            brake_bias: DEFAULT_BRAKE_BIAS,
            brake_power: DEFAULT_BRAKE_POWER,
            steering: DEFAULT_STEERING,
            tarmac_suspension: false,
        }
    }
}

impl CarSetup {
    pub(super) const DEFAULT_SPRING_RATE_PERCENT: i32 = 130;
    pub(super) const MAX_RIDE_HEIGHT_MM: i32 = HALF_RANGE * RIDE_HEIGHT_STEP_MM;

    pub fn with_tires(tires: Tires) -> Self {
        Self {
            tires,
            ..Self::default()
        }
    }

    pub(super) const fn stock(
        tires: Tires,
        gearing: i32,
        suspension: i32,
        brake_power: i32,
        steering: i32,
        tarmac_suspension: bool,
    ) -> Self {
        Self {
            tires,
            gearing,
            suspension,
            power_split: HALF_RANGE,
            brake_bias: DEFAULT_BRAKE_BIAS,
            brake_power,
            steering,
            tarmac_suspension,
        }
    }

    pub(super) fn france() -> Self {
        Self::stock(
            Tires::DryTarmac,
            FRANCE_GEARING,
            FRANCE_SUSPENSION,
            DEFAULT_BRAKE_POWER,
            STRATOS_FRANCE_STEERING,
            true,
        )
    }

    pub(super) fn sweden() -> Self {
        Self::stock(Tires::Snow, -25, 0, 10, STRATOS_FRANCE_STEERING, false)
    }

    pub(super) fn stratos_france() -> Self {
        Self::stock(
            Tires::DryTarmac,
            -25,
            10,
            20,
            STRATOS_FRANCE_STEERING,
            true,
        )
    }

    pub(crate) fn is_tarmac_suspension(self) -> bool {
        self.tarmac_suspension
    }

    pub(crate) fn fit_range(mut self, stock: Self) -> Self {
        // The stage selects the hardware. Saves contain only the driver's detents.
        self.tarmac_suspension = stock.tarmac_suspension;
        self.gearing = self.gearing.clamp(
            stock.gearing + GEARING_OFFSETS[0],
            stock.gearing + GEARING_OFFSETS[4],
        );
        self.suspension = self
            .suspension
            .clamp(stock.suspension - HALF_RANGE, stock.suspension + HALF_RANGE);
        self.power_split = self
            .power_split
            .clamp(stock.power_split - HALF_RANGE, stock.power_split + HALF_RANGE);
        self.brake_bias = self
            .brake_bias
            .clamp(stock.brake_bias - HALF_RANGE, stock.brake_bias + HALF_RANGE);
        self.brake_power = self
            .brake_power
            .clamp(stock.brake_power - HALF_RANGE, stock.brake_power + HALF_RANGE);
        self.steering = self
            .steering
            .clamp(stock.steering - HALF_RANGE, stock.steering + HALF_RANGE);
        self
    }

    pub(super) fn power_share(self, base: f32) -> f32 {
        (base + (self.front_power_percent() - Self::default().front_power_percent()) as f32 / 100.0)
            .clamp(0.10, 0.90)
    }

    pub(super) fn brake_share(self, base: f32) -> f32 {
        (base + (self.front_brake_percent() - Self::default().front_brake_percent()) as f32 / 100.0)
            .clamp(0.0, 1.0)
    }

    pub(super) fn final_drive_scale(self) -> f32 {
        self.final_drive_percent() / Self::default().final_drive_percent()
    }

    pub(super) fn spring_scale(self) -> f32 {
        let base = if self.tarmac_suspension {
            100.0
        } else {
            Self::DEFAULT_SPRING_RATE_PERCENT as f32
        };
        self.spring_rate_percent() / base
    }

    pub(super) fn brake_scale(self) -> f32 {
        self.brake_power_percent() as f32 / Self::default().brake_power_percent() as f32
    }

    pub(super) fn steering_scale(self) -> f32 {
        self.steering_rate_percent() as f32 / Self::default().steering_rate_percent() as f32
    }

    pub(crate) fn steering_response_seconds(self) -> f32 {
        0.060 / self.steering_scale()
    }

    #[cfg(test)]
    pub(crate) const PHYSICS_REFERENCE: Self = Self {
        tires: Tires::DryGravel,
        gearing: 10,
        suspension: HALF_RANGE,
        power_split: HALF_RANGE,
        brake_bias: HALF_RANGE,
        brake_power: HALF_RANGE,
        steering: HALF_RANGE,
        tarmac_suspension: false,
    };

    #[cfg(test)]
    pub(crate) const SPEED_TEST_SETUP: Self = Self {
        gearing: 0,
        ..Self::PHYSICS_REFERENCE
    };

    #[cfg(test)]
    pub fn position(self, item: Adjustment) -> i32 {
        self.position_from(item, Self::default())
    }

    pub fn position_from(self, item: Adjustment, stock: Self) -> i32 {
        match item {
            Adjustment::Tires => Tires::ALL
                .iter()
                .position(|&tires| tires == self.tires)
                .unwrap() as i32,
            Adjustment::Gearing => {
                GEARING_OFFSETS
                    .iter()
                    .enumerate()
                    .min_by_key(|(_, gearing)| (stock.gearing + **gearing).abs_diff(self.gearing))
                    .unwrap()
                    .0 as i32
            }
            Adjustment::Suspension => position(self.suspension, stock.suspension),
            Adjustment::PowerSplit => position(self.power_split, stock.power_split),
            Adjustment::BrakeBias => position(self.brake_bias, stock.brake_bias),
            Adjustment::BrakePower => position(self.brake_power, stock.brake_power),
            Adjustment::Steering => position(self.steering, stock.steering),
        }
    }

    #[cfg(test)]
    pub fn adjust(&mut self, item: Adjustment, direction: i32) {
        self.set_position(item, self.position(item).saturating_add(direction));
    }

    #[cfg(test)]
    pub fn set_position(&mut self, item: Adjustment, position: i32) {
        self.set_position_from(item, position, Self::default());
    }

    pub fn set_position_from(&mut self, item: Adjustment, position: i32, stock: Self) {
        let position = position.clamp(0, item.last_position());
        match item {
            Adjustment::Tires => self.tires = Tires::ALL[position as usize],
            Adjustment::Gearing => {
                self.gearing = stock.gearing + GEARING_OFFSETS[position as usize]
            }
            Adjustment::Suspension => self.suspension = position + stock.suspension - HALF_RANGE,
            Adjustment::PowerSplit => self.power_split = position + stock.power_split - HALF_RANGE,
            Adjustment::BrakeBias => self.brake_bias = position + stock.brake_bias - HALF_RANGE,
            Adjustment::BrakePower => self.brake_power = position + stock.brake_power - HALF_RANGE,
            Adjustment::Steering => self.steering = position + stock.steering - HALF_RANGE,
        }
    }

    pub fn final_drive_percent(self) -> f32 {
        115.0 - 1.5 * self.gearing as f32
    }

    pub fn spring_rate_percent(self) -> f32 {
        if self.tarmac_suspension {
            return (100 + 5 * (self.suspension - TARMAC_REFERENCE_SUSPENSION)) as f32;
        }
        let step = self.suspension - HALF_RANGE;
        let delta = if step < 0 { 15 } else { 6 };
        (Self::DEFAULT_SPRING_RATE_PERCENT * HALF_RANGE + step * delta) as f32 / HALF_RANGE as f32
    }

    pub(super) fn suspension_tuning(self) -> SuspensionTuning {
        if self.tarmac_suspension {
            let damping = (self.spring_rate_percent() / 100.0).sqrt();
            return SuspensionTuning {
                compression: [damping; 2],
                rebound: [damping; 2],
                top_out_window: 1.0,
                hydraulic_window_delta_mm: [0.0; 2],
                rear_hydraulic_rate: 1.0,
            };
        }
        let step = self.suspension - HALF_RANGE;
        let fraction = step.unsigned_abs() as f32 / HALF_RANGE as f32;
        let scale = |endpoint: f32| 1.0 + (endpoint - 1.0) * fraction;
        if step < 0 {
            SuspensionTuning {
                compression: [scale(1.17), scale(1.14)],
                rebound: [scale(0.84), scale(0.77)],
                top_out_window: scale(0.55),
                hydraulic_window_delta_mm: [0.0; 2],
                rear_hydraulic_rate: 1.0,
            }
        } else {
            SuspensionTuning {
                compression: [scale(1.14), scale(1.10)],
                rebound: [scale(0.94), scale(0.83)],
                top_out_window: 1.0,
                hydraulic_window_delta_mm: [
                    -Self::FRONT_HYDRAULIC_WINDOW_REDUCTION_MM * fraction,
                    Self::REAR_HYDRAULIC_WINDOW_DELTA_MM * fraction,
                ],
                rear_hydraulic_rate: scale(0.90),
            }
        }
    }

    pub(super) const FRONT_HYDRAULIC_WINDOW_REDUCTION_MM: f32 = 3.0;
    pub(super) const REAR_HYDRAULIC_WINDOW_DELTA_MM: f32 = 12.0;

    pub fn ride_height_mm(self) -> i32 {
        if self.tarmac_suspension {
            // Past the previous lowest detent, use smaller height increments
            // to retain bump travel while allowing the full spring-rate range.
            let established_detent = self.suspension.min(FRANCE_SUSPENSION);
            let lower_detents = self.suspension - established_detent;
            return TARMAC_RIDE_HEIGHT_MM
                - (established_detent - TARMAC_REFERENCE_SUSPENSION) * TARMAC_HEIGHT_STEP_MM
                - lower_detents;
        }
        (HALF_RANGE - self.suspension) * RIDE_HEIGHT_STEP_MM
    }

    pub fn front_power_percent(self) -> i32 {
        percent(self.power_split, 50, 2)
    }

    pub fn front_brake_percent(self) -> i32 {
        percent(self.brake_bias, 67, 3)
    }

    pub fn brake_power_percent(self) -> i32 {
        percent(self.brake_power, 100, 6)
    }

    pub fn steering_rate_percent(self) -> i32 {
        percent(self.steering, 100, 9)
    }
}

fn serialize_gearing<S: serde::Serializer>(
    half_steps: &i32,
    serializer: S,
) -> Result<S::Ok, S::Error> {
    if half_steps % 2 == 0 {
        serializer.serialize_i32(half_steps / 2)
    } else {
        serializer.serialize_f64(f64::from(*half_steps) / 2.0)
    }
}

fn deserialize_gearing<'de, D: serde::Deserializer<'de>>(deserializer: D) -> Result<i32, D::Error> {
    f64::deserialize(deserializer).map(|steps| {
        ((2.0 * steps).round() as i32).clamp(
            MIN_STOCK_GEARING + GEARING_OFFSETS[0],
            MAX_STOCK_GEARING + GEARING_OFFSETS[4],
        )
    })
}

fn deserialize_brake_power<'de, D: serde::Deserializer<'de>>(
    deserializer: D,
) -> Result<i32, D::Error> {
    i32::deserialize(deserializer).map(|level| {
        level.clamp(
            MIN_STOCK_BRAKE_POWER - HALF_RANGE,
            MAX_STOCK_BRAKE_POWER + HALF_RANGE,
        )
    })
}

fn position(level: i32, centre: i32) -> i32 {
    level.clamp(centre - HALF_RANGE, centre + HALF_RANGE) - centre + HALF_RANGE
}

fn deserialize_level<'de, const CENTRE: i32, D: serde::Deserializer<'de>>(
    deserializer: D,
) -> Result<i32, D::Error> {
    i32::deserialize(deserializer)
        .map(|level| level.clamp(CENTRE - HALF_RANGE, CENTRE + HALF_RANGE))
}

#[derive(Serialize, Deserialize)]
struct SuspensionDetent {
    detent: i32,
}

fn serialize_suspension<S: serde::Serializer>(level: &i32, serializer: S) -> Result<S::Ok, S::Error> {
    if *level < 0 {
        SuspensionDetent { detent: *level }.serialize(serializer)
    } else {
        serializer.serialize_i32(*level)
    }
}

fn deserialize_suspension<'de, D: serde::Deserializer<'de>>(
    deserializer: D,
) -> Result<i32, D::Error> {
    #[derive(Deserialize)]
    #[serde(untagged)]
    enum SavedSuspension {
        Detent(SuspensionDetent),
        Number(i32),
    }
    SavedSuspension::deserialize(deserializer).map(|saved| {
        let level = match saved {
            SavedSuspension::Detent(value) => {
                return value.detent.clamp(-HALF_RANGE, FRANCE_SUSPENSION + HALF_RANGE);
            }
            SavedSuspension::Number(level) => level,
        };
        if level < 0 {
            // Legacy levels were -15..=-5, at 70..=130% of the same profile.
            // Keep the previous migration to a detent, including 130% at centre.
            let legacy_rate = 100 + (level.clamp(-15, -5) + 10) * 6;
            let relative_rate = legacy_rate - CarSetup::DEFAULT_SPRING_RATE_PERCENT;
            let step = (relative_rate - PREVIOUS_SPRING_RATE_STEP_PERCENT / 2)
                / PREVIOUS_SPRING_RATE_STEP_PERCENT;
            (HALF_RANGE + step).max(0)
        } else {
            level.min(FRANCE_SUSPENSION + HALF_RANGE)
        }
    })
}

fn deserialize_steering<'de, D: serde::Deserializer<'de>>(deserializer: D) -> Result<i32, D::Error> {
    i32::deserialize(deserializer).map(|level| {
        level.clamp(
            STRATOS_FRANCE_STEERING - HALF_RANGE,
            DEFAULT_STEERING + HALF_RANGE,
        )
    })
}

fn percent(level: i32, neutral: i32, step: i32) -> i32 {
    neutral + (level - HALF_RANGE) * step
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn json_roundtrip_preserves_detents_and_tires() {
        for stock in [
            CarSetup::default(),
            CarSetup::france(),
            CarSetup::sweden(),
            CarSetup::stratos_france(),
        ] {
            let json = serde_json::to_string(&stock).unwrap();
            let decoded: CarSetup = serde_json::from_str(&json).unwrap();
            assert!(!decoded.is_tarmac_suspension());
            let restored = decoded.fit_range(stock);
            assert_eq!(restored, stock);
        }

        for tires in Tires::ALL {
            let setup = CarSetup::with_tires(tires);
            let json = serde_json::to_string(&setup).unwrap();
            let decoded: CarSetup = serde_json::from_str(&json).unwrap();
            assert_eq!(decoded, setup);
        }
    }

    #[test]
    fn gearing_half_steps_serialize_and_clamp() {
        // Odd half-step values serialize as fractional numbers; even values as integers.
        let default_json: serde_json::Value = serde_json::to_value(CarSetup::default()).unwrap();
        assert_eq!(default_json["gearing"], serde_json::json!(-7.5));

        let france_json: serde_json::Value = serde_json::to_value(CarSetup::france()).unwrap();
        assert_eq!(france_json["gearing"], serde_json::json!(-17.5));

        let mut even = CarSetup::default();
        even.set_position_from(Adjustment::Gearing, 3, CarSetup::default()); // -15 + 5 = -10
        let even_json: serde_json::Value = serde_json::to_value(even).unwrap();
        assert_eq!(even_json["gearing"], serde_json::json!(-5));

        // Fractional rounding and range clamping on deserialize.
        let rounded: CarSetup = serde_json::from_str(r#"{"gearing": -7.49}"#).unwrap();
        assert_eq!(rounded.gearing, DEFAULT_GEARING);

        let too_low: CarSetup = serde_json::from_str(r#"{"gearing": -100.0}"#).unwrap();
        assert_eq!(too_low.gearing, MIN_STOCK_GEARING + GEARING_OFFSETS[0]);

        let too_high: CarSetup = serde_json::from_str(r#"{"gearing": 100.0}"#).unwrap();
        assert_eq!(too_high.gearing, MAX_STOCK_GEARING + GEARING_OFFSETS[4]);
    }

    #[test]
    fn suspension_legacy_migration_and_negative_detents() {
        // Legacy integer levels (-15..=-5) migrate to 0..=5 detents.
        for (legacy, expected) in [(-20, 0), (-15, 0), (-10, 0), (-7, 2), (-5, 5)] {
            let setup: CarSetup =
                serde_json::from_str(&format!(r#"{{"suspension": {legacy}}}"#)).unwrap();
            assert_eq!(setup.suspension, expected, "legacy {legacy}");
        }

        // New negative detents (e.g. Sweden lowest detent = -5) serialize as {"detent": -5}
        // and round-trip without triggering legacy migration.
        let mut sweden_soft = CarSetup::sweden();
        sweden_soft.set_position_from(Adjustment::Suspension, 0, CarSetup::sweden());
        assert_eq!(sweden_soft.suspension, -5);
        let value = serde_json::to_value(sweden_soft).unwrap();
        assert_eq!(value["suspension"], serde_json::json!({"detent": -5}));
        let decoded: CarSetup = serde_json::from_value(value).unwrap();
        assert_eq!(decoded.suspension, -5);

        // Upper clamp on non-negative integer and detent object.
        let high_int: CarSetup = serde_json::from_str(r#"{"suspension": 99}"#).unwrap();
        assert_eq!(high_int.suspension, FRANCE_SUSPENSION + HALF_RANGE);
        let low_detent: CarSetup =
            serde_json::from_str(r#"{"suspension": {"detent": -99}}"#).unwrap();
        assert_eq!(low_detent.suspension, -HALF_RANGE);
    }

    #[test]
    fn fit_range_clamps_detents_and_adopts_stock_hardware() {
        let mut custom = CarSetup::default();
        custom.tires = Tires::WetTarmac;
        custom.power_split = 8;
        custom.brake_bias = 6;
        custom.brake_power = 12;
        custom.gearing = -5; // above France range [-45, -25]
        custom.suspension = 0; // below France range [10, 20]
        custom.steering = 9; // above France range [-6, 4]

        let fitted = custom.fit_range(CarSetup::france());
        assert!(fitted.is_tarmac_suspension());
        assert_eq!(fitted.gearing, FRANCE_GEARING + GEARING_OFFSETS[4]);
        assert_eq!(fitted.suspension, FRANCE_SUSPENSION - HALF_RANGE);
        assert_eq!(fitted.steering, STRATOS_FRANCE_STEERING + HALF_RANGE);
        assert_eq!(fitted.tires, Tires::WetTarmac);
        assert_eq!(fitted.power_split, 8);
        assert_eq!(fitted.brake_bias, 6);
        assert_eq!(fitted.brake_power, 12);

        // Fitting a tarmac setup back to gravel clears tarmac_suspension and clamps down.
        let gravel = CarSetup::france().fit_range(CarSetup::default());
        assert!(!gravel.is_tarmac_suspension());
        assert_eq!(gravel.gearing, DEFAULT_GEARING + GEARING_OFFSETS[0]);
        assert_eq!(gravel.suspension, HALF_RANGE + HALF_RANGE);
    }

    #[test]
    fn scales_and_positions_match_center_reference() {
        let default = CarSetup::default();
        assert_eq!(default.final_drive_scale(), 1.0);
        assert_eq!(default.spring_scale(), 1.0);
        assert_eq!(default.brake_scale(), 1.0);
        assert_eq!(default.steering_scale(), 1.0);
        assert!((default.brake_share(0.64) - 0.64).abs() < 1e-6);

        assert!((CarSetup::france().spring_scale() - 1.25).abs() < 1e-6);
        assert!((CarSetup::stratos_france().spring_scale() - 1.0).abs() < 1e-6);

        for stock in [
            CarSetup::default(),
            CarSetup::france(),
            CarSetup::sweden(),
            CarSetup::stratos_france(),
        ] {
            for item in Adjustment::ALL {
                for pos in 0..=item.last_position() {
                    let mut setup = stock;
                    setup.set_position_from(item, pos, stock);
                    assert_eq!(setup.position_from(item, stock), pos);
                }
            }
        }
    }
}
