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
        Self::ALL.iter().position(|&item| item == self).unwrap()
    }
}

const HALF_RANGE: i32 = 5;
// Half steps allow the five original detents to span the full range evenly.
// The JSON continues to use the previous release's full steps.
const DEFAULT_GEARING: i32 = -15;
const RIDE_HEIGHT_STEP_MM: i32 = 5;
const PREVIOUS_SPRING_RATE_STEP_PERCENT: i32 = 4;
const DEFAULT_BRAKE_BIAS: i32 = 4;
const DEFAULT_STEERING: i32 = 4;
const DEFAULT_BRAKE_POWER: i32 = 15;
const GEARING_OFFSETS: [i32; 5] = [-10, -5, 0, 5, 10];
const FRANCE_GEARING: i32 = -25;
const FRANCE_SUSPENSION: i32 = 10;
const TARMAC_RIDE_HEIGHT_MM: i32 = -32;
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
    #[serde(deserialize_with = "deserialize_suspension")]
    suspension: i32,
    #[serde(deserialize_with = "deserialize_level::<HALF_RANGE, _>")]
    power_split: i32,
    #[serde(deserialize_with = "deserialize_level::<DEFAULT_BRAKE_BIAS, _>")]
    brake_bias: i32,
    #[serde(deserialize_with = "deserialize_level::<DEFAULT_BRAKE_POWER, _>")]
    brake_power: i32,
    #[serde(deserialize_with = "deserialize_level::<DEFAULT_STEERING, _>")]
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

    pub(super) fn france() -> Self {
        Self {
            tires: Tires::DryTarmac,
            gearing: FRANCE_GEARING,
            suspension: FRANCE_SUSPENSION,
            tarmac_suspension: true,
            ..Self::default()
        }
    }

    pub(super) fn is_tarmac_suspension(self) -> bool {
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
        self
    }

    pub(super) fn sdk_brake_share(self, base: f32) -> f32 {
        (base + (self.front_brake_percent() - Self::default().front_brake_percent()) as f32 / 100.0)
            .clamp(0.0, 1.0)
    }

    pub(super) fn final_drive_scale(self, sdk: bool) -> f32 {
        let base = if sdk {
            Self::default().final_drive_percent()
        } else {
            100.0
        };
        self.final_drive_percent() / base
    }

    pub(super) fn spring_scale(self, sdk: bool) -> f32 {
        let base = if sdk {
            Self::DEFAULT_SPRING_RATE_PERCENT as f32
        } else {
            100.0
        };
        self.spring_rate_percent() / base
    }

    pub(super) fn brake_scale(self, sdk: bool) -> f32 {
        let base = if sdk {
            Self::default().brake_power_percent()
        } else {
            100
        };
        self.brake_power_percent() as f32 / base as f32
    }

    pub(super) fn steering_scale(self, sdk: bool) -> f32 {
        let base = if sdk {
            Self::default().steering_rate_percent()
        } else {
            100
        };
        self.steering_rate_percent() as f32 / base as f32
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
            Adjustment::PowerSplit => position(self.power_split, HALF_RANGE),
            Adjustment::BrakeBias => position(self.brake_bias, DEFAULT_BRAKE_BIAS),
            Adjustment::BrakePower => position(self.brake_power, DEFAULT_BRAKE_POWER),
            Adjustment::Steering => position(self.steering, DEFAULT_STEERING),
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
            Adjustment::PowerSplit => self.power_split = position,
            Adjustment::BrakeBias => self.brake_bias = position + DEFAULT_BRAKE_BIAS - HALF_RANGE,
            Adjustment::BrakePower => {
                self.brake_power = position + DEFAULT_BRAKE_POWER - HALF_RANGE
            }
            Adjustment::Steering => self.steering = position + DEFAULT_STEERING - HALF_RANGE,
        }
    }

    pub fn final_drive_percent(self) -> f32 {
        115.0 - 1.5 * self.gearing as f32
    }

    pub fn spring_rate_percent(self) -> f32 {
        if self.tarmac_suspension {
            return (100 + 5 * (self.suspension - FRANCE_SUSPENSION)) as f32;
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
            return TARMAC_RIDE_HEIGHT_MM
                - (self.suspension - FRANCE_SUSPENSION) * TARMAC_HEIGHT_STEP_MM;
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
            FRANCE_GEARING + GEARING_OFFSETS[0],
            DEFAULT_GEARING + GEARING_OFFSETS[4],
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

fn deserialize_suspension<'de, D: serde::Deserializer<'de>>(
    deserializer: D,
) -> Result<i32, D::Error> {
    i32::deserialize(deserializer).map(|level| {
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

fn percent(level: i32, neutral: i32, step: i32) -> i32 {
    neutral + (level - HALF_RANGE) * step
}
