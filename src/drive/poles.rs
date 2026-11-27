use macroquad::prelude::*;

use super::{
    obstacles::Impact,
    physics::{Car, STEP},
    props::PropTransform,
    stage_model::StageVertex,
    suspension::{Axles, GRAVITY},
    terrain::Terrain,
};

const BREAK_HEIGHT: f32 = 0.34;
const BREAK_IMPULSE: f32 = 28_000.0;
pub(super) const MAX_LEAN: f32 = 81.0_f32.to_radians();
const LINEAR_FROM: f32 = 0.16;
const YIELD_RATIO: f32 = 0.12;
const SOFT_HIT_END: f32 = 0.30;
const PLASTIC_FRACTION: f32 = 0.75;
const BEND_TIME: f32 = 0.20;
const RECOVERY_TIME: f32 = 0.55;

pub(super) struct Pole {
    pub foot: Vec3,
    pub height: f32,
    support: Vec<Vec3>,
    lean: Vec3,
    previous_lean: Vec3,
    permanent_lean: Vec3,
    bend: Option<Bend>,
    fall: Option<Fall>,
}

struct Bend {
    start: Vec3,
    peak: Vec3,
    previous_rest: Vec3,
    rest: Vec3,
    elapsed: f32,
}

struct Fall {
    direction: Vec3,
    offset: Vec3,
    starting_angle: f32,
    angle: f32,
    speed: f32,
    stopped: bool,
}

impl Fall {
    fn shift(&self, angle: f32) -> Vec3 {
        // The fractured section slips off the stump as it tips over.
        let turn = (angle - self.starting_angle).max(0.0);
        self.offset * turn.cos() + self.direction * (0.30 * turn.sin())
    }
}

impl Pole {
    fn new(foot: Vec3, height: f32, support: Vec<Vec3>) -> Self {
        Self {
            foot,
            height,
            support,
            lean: Vec3::ZERO,
            previous_lean: Vec3::ZERO,
            permanent_lean: Vec3::ZERO,
            bend: None,
            fall: None,
        }
    }

    fn pivot(&self) -> Vec3 {
        self.foot + Vec3::Y * BREAK_HEIGHT
    }

    pub fn reset(&mut self) {
        self.lean = Vec3::ZERO;
        self.previous_lean = Vec3::ZERO;
        self.permanent_lean = Vec3::ZERO;
        self.bend = None;
        self.fall = None;
    }

    pub fn intact(&self) -> bool {
        self.fall.is_none()
    }

    pub fn collide(
        &mut self,
        car: &mut Car,
        axles: Axles,
        hit: Impact,
        travel: Vec3,
        terrain: &Terrain,
    ) {
        let point = hit.point;
        let time = hit.time;
        let normal = hit.response_normal;
        let direction = -normal.with_y(0.0).normalize_or_zero();
        let rotation = car.pose().rotation;
        let center = car.position - travel * (1.0 - time) + rotation * axles.center_of_mass;
        let arm = point - center;
        let velocity = vec3(car.velocity.x, car.vertical_speed, car.velocity.y);
        let approach = -(velocity + (rotation * car.angular_speed).cross(arm)).dot(normal);
        if approach <= 0.0 || direction == Vec3::ZERO {
            return;
        }

        let chassis = axles.chassis;
        let impulse = approach / chassis.inverse_mass_at(rotation, arm, normal);
        self.strike(direction, impulse, terrain);
        if self.intact() {
            // Keep the tangential displacement so a graze can slide around the pole.
            car.position -= normal * (travel.dot(normal) * (1.0 - time)).min(0.0);
        }
        let reaction = normal * impulse.min(BREAK_IMPULSE);
        let velocity_change = chassis.inverse_mass() * reaction;
        car.velocity += velocity_change.xz();
        car.vertical_speed += velocity_change.y;
        car.angular_speed +=
            rotation.conjugate() * chassis.inverse_inertia(rotation, arm.cross(reaction));
        car.scenery_hits = car.scenery_hits.saturating_add(1);
        car.impacts.scenery.record(
            velocity_change.length(),
            (rotation.conjugate() * arm).x,
            point,
        );
    }

    fn strike(&mut self, direction: Vec3, impulse: f32, terrain: &Terrain) {
        let ratio = impulse / BREAK_IMPULSE;
        if ratio >= 1.0 {
            // At large angles, the existing lean determines where the mast will land.
            let axis = if self.lean.length() > 8.0_f32.to_radians() {
                self.lean.normalize()
            } else {
                Vec3::Y.cross(direction)
            };
            let angle = self.lean.dot(axis).max(0.0);
            let shift = (Quat::from_scaled_axis(self.lean) * Vec3::Y - Vec3::Y) * BREAK_HEIGHT;
            let direction = axis.cross(Vec3::Y);
            self.fall = Some(Fall {
                direction,
                offset: shift,
                starting_angle: angle,
                angle,
                speed: (0.95 * ratio).min(2.2),
                stopped: false,
            });
            self.bend = None;
            return;
        }

        // Blend a soft response to taps into a constant angle-per-impulse slope.
        let severity = if ratio < LINEAR_FROM {
            0.5 * ratio * ratio / LINEAR_FROM
        } else {
            ratio - 0.5 * LINEAR_FROM
        } / (1.0 - 0.5 * LINEAR_FROM);
        let soft = (ratio / SOFT_HIT_END).min(1.0);
        let gain = 0.15 + 0.85 * soft * soft * (3.0 - 2.0 * soft);
        let deflection = MAX_LEAN * severity * gain;
        if deflection < 0.001_f32.to_radians() {
            return;
        }
        // Contact can span several physics steps. A weaker follow-up impulse
        // during the loading phase must not replace the unresolved main bend.
        if self.bend.as_ref().is_some_and(|bend| {
            bend.elapsed < BEND_TIME && deflection < bend.start.distance(bend.peak)
        }) {
            return;
        }
        let axis = Vec3::Y.cross(direction);
        let peak = self.lean + axis * deflection;
        let limit = self.clearance_limit(peak.normalize_or_zero(), terrain);
        let peak = peak.clamp_length_max(limit);
        let permanent = if ratio > YIELD_RATIO {
            PLASTIC_FRACTION
        } else {
            0.0
        };
        let rest = (self.permanent_lean + (peak - self.lean) * permanent).clamp_length_max(limit);
        self.bend = Some(Bend {
            start: self.lean,
            peak,
            previous_rest: self.permanent_lean,
            rest,
            elapsed: 0.0,
        });
    }

    fn clearance_limit(&self, axis: Vec3, terrain: &Terrain) -> f32 {
        if axis == Vec3::ZERO {
            return MAX_LEAN;
        }
        let touches = |angle| {
            let rotation = Quat::from_axis_angle(axis, angle);
            self.support
                .iter()
                .filter(|local| local.y > 0.4)
                .any(|&local| {
                    let point = self.foot + rotation * (local + Vec3::Y * BREAK_HEIGHT);
                    terrain
                        .ground(point.xz(), point.y)
                        .is_some_and(|ground| point.y <= ground.height)
                })
        };
        let increment = std::f32::consts::FRAC_PI_2 / 12.0;
        for index in 1..=12 {
            let mut contact = increment * index as f32;
            if touches(contact) {
                let mut clear = contact - increment;
                for _ in 0..7 {
                    let middle = (clear + contact) * 0.5;
                    if touches(middle) {
                        contact = middle
                    } else {
                        clear = middle
                    }
                }
                return 0.9 * clear;
            }
        }
        MAX_LEAN
    }

    pub fn step(&mut self, terrain: &Terrain) {
        self.previous_lean = self.lean;
        let pivot = self.pivot();
        if let Some(fall) = &mut self.fall {
            if fall.stopped {
                return;
            }
            let axis = Vec3::Y.cross(fall.direction);
            fall.speed += (1.5 * GRAVITY / (self.height - BREAK_HEIGHT)) * fall.angle.sin() * STEP;
            let next = (fall.angle + fall.speed * STEP).min(1.9);
            let touches_ground = |angle| {
                let pivot = pivot + fall.shift(angle);
                let rotation = Quat::from_axis_angle(axis, angle);
                self.support.iter().any(|&local| {
                    let point = pivot + rotation * local;
                    terrain
                        .ground(point.xz(), point.y)
                        .is_some_and(|ground| point.y < ground.height + 0.012)
                })
            };
            if touches_ground(next) {
                let (mut clear, mut contact) = (fall.angle, next);
                for _ in 0..8 {
                    let angle = (clear + contact) * 0.5;
                    if touches_ground(angle) {
                        contact = angle;
                    } else {
                        clear = angle;
                    }
                }
                fall.angle = clear;
                fall.stopped = true;
            } else {
                fall.angle = next;
                fall.stopped = next >= 1.9;
            }
            self.lean = axis * fall.angle;
        } else if let Some(bend) = &mut self.bend {
            bend.elapsed = (bend.elapsed + STEP).min(BEND_TIME + RECOVERY_TIME);
            let blend = |t: f32| t * t * (3.0 - 2.0 * t);
            if bend.elapsed <= BEND_TIME {
                let progress = blend(bend.elapsed / BEND_TIME);
                self.lean = bend.start.lerp(bend.peak, progress);
                self.permanent_lean = bend.previous_rest.lerp(bend.rest, progress);
            } else {
                let progress = blend((bend.elapsed - BEND_TIME) / RECOVERY_TIME);
                self.lean = bend.peak.lerp(bend.rest, progress);
                self.permanent_lean = bend.rest;
                if bend.elapsed >= BEND_TIME + RECOVERY_TIME {
                    self.lean = bend.rest;
                    self.bend = None;
                }
            }
        }
    }

    pub fn transform(&self, fraction: f32) -> Option<PropTransform> {
        let lean = self.previous_lean.lerp(self.lean, fraction);
        if let Some(fall) = &self.fall {
            let rotation = Quat::from_scaled_axis(lean);
            let angle = lean.dot(Vec3::Y.cross(fall.direction)).max(0.0);
            Some(PropTransform {
                origin: self.pivot(),
                position: self.pivot() + fall.shift(angle),
                axes: Mat3::from_quat(rotation),
                detached: true,
            })
        } else {
            (lean != Vec3::ZERO).then(|| PropTransform {
                origin: self.foot,
                position: self.foot,
                axes: Mat3::from_quat(Quat::from_scaled_axis(lean)),
                detached: false,
            })
        }
    }

    pub fn fallen_segment(&self) -> Option<(Vec3, Vec3)> {
        let fall = self.fall.as_ref().filter(|fall| fall.stopped)?;
        let axis = Vec3::Y.cross(fall.direction);
        let stem = Quat::from_axis_angle(axis, fall.angle) * Vec3::Y * (self.height - BREAK_HEIGHT);
        Some((self.pivot() + fall.shift(fall.angle), stem))
    }
}

pub(super) struct PoleFace<M> {
    pub material: M,
    pub triangle: [StageVertex; 3],
    pub stump: bool,
    pub cap: bool,
}

// Split the placed model at its shaft. The clipped triangles preserve the
// original position, UVs and normals in the upright pose.
pub(super) fn split_pole<M: Copy>(faces: &[(M, [StageVertex; 3])]) -> (Pole, Vec<PoleFace<M>>) {
    let vertices = faces.iter().flat_map(|(_, face)| face.iter());
    let bottom = vertices
        .clone()
        .map(|v| v.position.y)
        .fold(f32::INFINITY, f32::min);
    let top = vertices
        .clone()
        .map(|v| v.position.y)
        .fold(f32::NEG_INFINITY, f32::max);
    let (low, high) = vertices.filter(|v| v.position.y < bottom + 0.02).fold(
        (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY)),
        |(low, high), v| (low.min(v.position), high.max(v.position)),
    );
    let foot = ((low + high) * 0.5).with_y(bottom);
    let cut = foot + Vec3::Y * BREAK_HEIGHT;
    let cut_normal = vec3(-0.26, 1.0, 0.31).normalize();
    let mut split = Vec::new();
    let mut support = Vec::new();
    for &(material, triangle) in faces {
        let distances = triangle.map(|v| (v.position - cut).dot(cut_normal));
        let mut upper = Vec::with_capacity(4);
        let mut lower = Vec::with_capacity(4);
        let mut edge = Vec::with_capacity(2);
        for i in 0..3 {
            let j = (i + 1) % 3;
            let a = triangle[i];
            let da = distances[i];
            let db = distances[j];
            if da >= 0.0 {
                upper.push(a);
            } else {
                lower.push(a);
            }
            if (da >= 0.0) != (db >= 0.0) {
                let b = triangle[j];
                let t = da / (da - db);
                let seam = StageVertex {
                    position: a.position.lerp(b.position, t),
                    normal: a.normal.lerp(b.normal, t).normalize_or_zero(),
                    uv: a.uv.lerp(b.uv, t),
                };
                upper.push(seam);
                lower.push(seam);
                edge.push(seam);
            }
        }
        for &(stump, polygon) in &[(false, &upper), (true, &lower)] {
            for i in 1..polygon.len().saturating_sub(1) {
                split.push(PoleFace {
                    material,
                    triangle: [polygon[0], polygon[i], polygon[i + 1]],
                    stump,
                    cap: false,
                });
            }
        }
        for v in upper {
            let local = v.position - cut;
            if !support.contains(&local) {
                support.push(local);
            }
        }

        if let &[mut a, mut b] = edge.as_slice() {
            if (a.position - cut).cross(b.position - cut).dot(cut_normal) < 0.0 {
                std::mem::swap(&mut a, &mut b);
            }
            let center = StageVertex {
                position: cut,
                uv: (a.uv + b.uv) * 0.5,
                normal: cut_normal,
            };
            for (stump, triangle, normal) in [
                (true, [center, a, b], cut_normal),
                (false, [center, b, a], -cut_normal),
            ] {
                split.push(PoleFace {
                    material,
                    triangle: triangle.map(|v| StageVertex { normal, ..v }),
                    stump,
                    cap: true,
                });
            }
        }
    }
    (Pole::new(foot, top - bottom, support), split)
}

#[cfg(test)]
#[test]
fn utility_pole_recovers_elastically_and_keeps_a_plastic_set() {
    let terrain = Terrain::from_geometry(
        vec![
            vec3(-20., 0., -20.),
            vec3(20., 0., -20.),
            vec3(20., 0., 20.),
            vec3(-20., 0., 20.),
        ],
        [(0, vec![[0, 1, 2], [0, 2, 3]])],
    );
    let mut pole = Pole::new(Vec3::ZERO, 7.35, vec![Vec3::Y * (7.35 - BREAK_HEIGHT)]);
    let measure = |pole: &mut Pole, direction: Vec3, ratio| {
        pole.strike(direction, BREAK_IMPULSE * ratio, &terrain);
        let mut peak = 0.0_f32;
        for _ in 0..360 {
            pole.step(&terrain);
            peak = peak.max(pole.lean.length().to_degrees());
        }
        (peak, pole.lean.length().to_degrees())
    };

    let (tap, rest) = measure(&mut pole, Vec3::X, 0.03);
    assert!((0.01..0.09).contains(&tap) && rest == 0.0, "{tap}, {rest}");

    let ratio_for_ten = 0.215_765;
    let (medium, rest) = measure(&mut pole, Vec3::X, ratio_for_ten);
    assert!((medium - 10.0).abs() < 0.02 && (rest - 7.5).abs() < 0.02);
    let (next, next_rest) = measure(&mut pole, Vec3::X, ratio_for_ten);
    assert!((next - 17.5).abs() < 0.02 && (next_rest - 15.0).abs() < 0.02);

    let (_, straightened) = measure(&mut pole, -Vec3::X, ratio_for_ten);
    assert!(straightened < next_rest);
    // The driver's repeated pole hits included separated approach speeds up to
    // 48 km/h. Exercise repeated substantial pushes without resetting the mast.
    for ratio in [0.31, 0.25, 0.32, 0.41, 0.39, 0.35, 0.52] {
        let before = pole.lean.length().to_degrees();
        let (peak, rest) = measure(&mut pole, Vec3::X, ratio);
        assert!(pole.intact() && peak <= 81.01 && rest >= before);
        assert!((rest - (before + 0.75 * (peak - before))).abs() < 0.02);
    }
    pole.reset();
    let (heavier, permanent) = measure(&mut pole, Vec3::X, 0.99);
    assert!(pole.intact() && (79.0..81.0).contains(&heavier));
    assert!((0.75 * heavier - permanent).abs() < 0.02);

    let (fell, final_angle) = measure(&mut pole, Vec3::X, 1.01);
    let (start, delta) = pole.fallen_segment().unwrap();
    assert!(fell > 80.0 && final_angle == fell && delta.x > 6.0);
    assert!((start.y + delta.y).abs() < 0.02, "{start}, {delta}");
    assert!(pole.transform(1.0).unwrap().detached);
    pole.reset();
    assert!(pole.intact() && pole.transform(1.0).is_none());
    println!(
        "Poteau, pic / résiduel : {tap:.2}° / 0°, {medium:.2}° / {rest:.2}°, {heavier:.2}° / {permanent:.2}°"
    );
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn france_utility_poles_use_the_installed_placements_and_collider() -> crate::Result<()> {
    use super::{
        BillboardBasis, DriveData, Stage, car_geometry, car_materials,
        props::{Prop, step_props},
    };

    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let mut data = DriveData::load_installed(&game, false, Stage::France)?;
    let feet: Vec<_> = data
        .stage
        .props
        .iter()
        .filter_map(Prop::pole_foot)
        .collect();
    assert_eq!(feet.len(), 44);
    let foot = feet[0];
    assert!(
        foot.distance(vec3(-1899.062, 41.4915, 1181.568)) < 0.025,
        "{foot}"
    );
    let model = crate::decode(&game.join("Game/Cars/206a1N.c3d"))?;
    let textures = crate::decode(&game.join("Game/Cars/206a1.bfl"))?;
    let export = crate::car::export_206(&model, "peugeot-206.mtl")?;
    let geometry = car_geometry(&export.obj, &car_materials(&export, &textures)?)?;
    let axles = geometry.axles;
    let start = foot - 3.3 * Vec3::Z;
    let ground = data.terrain.ground(start.xz(), start.y).unwrap();
    let basis = BillboardBasis::new(Vec3::Z);
    let mut previous_peak = 0.0;
    for (speed, breaks) in [(1.0, false), (9.0, false), (22.0, false), (32.0, true)] {
        let mut car = Car::at_start(start, 0.0, ground, axles);
        car.set_rolling_velocity(vec2(0.0, speed), axles);
        let mut peak = 0.0_f32;
        let mut final_pose = None;
        for _ in 0..500 {
            let before = car;
            car.position += vec3(car.velocity.x, 0.0, car.velocity.y) * STEP;
            step_props(
                &mut data.stage.props,
                &data.obstacles,
                &geometry.collider,
                &data.terrain,
                basis,
                before,
                &mut car,
                axles,
            );
            final_pose = data
                .stage
                .props
                .iter()
                .find(|prop| prop.pole_foot() == Some(foot))
                .and_then(|prop| prop.transform(basis, 1.0));
            if let Some(pose) = final_pose {
                let up = pose.axes.y_axis;
                peak = peak.max(up.xz().length().atan2(up.y).to_degrees());
            }
        }
        assert!(car.scenery_hits > 0 && peak > 0.0);
        assert_eq!(
            final_pose.is_some_and(|pose| pose.detached),
            breaks,
            "{speed} m/s, {peak:.1}°"
        );
        let residual = final_pose.map_or(0.0, |pose| {
            pose.axes.y_axis.y.clamp(-1.0, 1.0).acos().to_degrees()
        });
        println!(
            "206 à {:.0} km/h sur le mât d'origine : {peak:.2}° / {residual:.2}°, cassé {breaks}",
            speed * 3.6
        );
        if speed == 9.0 {
            assert!(peak > 6.0 && (residual - 0.75 * peak).abs() < 0.15);
        }
        assert!(
            peak > previous_peak,
            "{speed} m/s: {peak:.2}° <= {previous_peak:.2}°"
        );
        previous_peak = peak;
        data.stage.props.iter_mut().for_each(Prop::reset);
    }
    Ok(())
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn utility_pole_families_load_across_installed_stages() -> crate::Result<()> {
    use super::{props::Prop, stage_model::StageModel};

    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    for (country, stage, textures, expected) in [
        ("Finland", "fin01hi", "finhit", 0),
        ("Finland", "fin03hi", "finhit", 12),
        ("Italy", "ita02hi", "itahit", 6),
        ("Kenya", "ken01hi", "kenhit", 6),
        ("Sweden", "swe01hi", "swehit", 55),
    ] {
        let folder = game.join("Game/Tracks").join(country);
        let scenery = crate::decode(&folder.join(format!("{stage}.bfl")))?;
        let textures = crate::decode(&folder.join(format!("{textures}.bfl")))?;
        let (model, _) = StageModel::load(&crate::archive(&scenery)?, &crate::archive(&textures)?)?;
        assert_eq!(
            model.props.iter().filter_map(Prop::pole_foot).count(),
            expected,
            "{stage}"
        );
    }
    Ok(())
}
