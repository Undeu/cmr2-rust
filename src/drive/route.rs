use macroquad::prelude::*;

use crate::{Result, field, u32_at};

use super::track_to_world;

pub(super) struct Route {
    gates: Vec<Gate>,
    next: usize,
    call_next: usize,
    calls: Vec<u32>,
    splits: usize,
    split_times: Vec<f32>,
}

struct Gate {
    point: Vec2,
    forward: Vec2,
    split: bool,
    finish: bool,
    call: u8,
}

fn route_point(record: &[u8]) -> Result<Vec2> {
    let fixed =
        |offset| -> Result<f32> { Ok(i32::from_le_bytes(field(record, offset)?) as f32 / 65536.0) };
    Ok(track_to_world(vec3(fixed(0)?, 0.0, fixed(8)?)).xz())
}

impl Route {
    pub fn authored(nodes: &[(Vec2, bool, Option<u32>)]) -> Result<Self> {
        let mut calls = Vec::new();
        let nodes = nodes
            .iter()
            .map(|&(point, split, word)| {
                let call = match word {
                    Some(word) => {
                        let index = u8::try_from(calls.len())?;
                        if index == u8::MAX {
                            return Err("Le tracé accepte au plus 255 annonces".into());
                        }
                        calls.push(word);
                        index
                    }
                    None => u8::MAX,
                };
                Ok((point, u8::from(split), call))
            })
            .collect::<Result<Vec<_>>>()?;
        let mut route = Self::from_nodes(&nodes, nodes.first().ok_or("Tracé vide")?.0)?;
        route.calls = calls;
        Ok(route)
    }

    pub fn read(data: &[u8], start: Vec2) -> Result<Self> {
        const NODE_SIZE: usize = 44;
        if data.len() < NODE_SIZE * 3 || !data.len().is_multiple_of(NODE_SIZE) {
            return Err("Table de route CAT invalide".into());
        }
        let nodes: Vec<_> = data
            .chunks_exact(NODE_SIZE)
            .map(|record| -> Result<_> { Ok((route_point(record)?, record[24], record[25])) })
            .collect::<Result<_>>()?;
        Self::from_nodes(&nodes, start)
    }

    fn from_nodes(nodes: &[(Vec2, u8, u8)], start: Vec2) -> Result<Self> {
        let finish = nodes
            .iter()
            .rposition(|(_, flags, _)| flags & 1 != 0)
            .filter(|&i| i > 0)
            .ok_or("Arrivée absente du tracé")?;
        let start = nodes[..finish]
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| {
                a.0.distance_squared(start)
                    .total_cmp(&b.0.distance_squared(start))
            })
            .map(|(index, _)| index)
            .ok_or("Départ absent du tracé")?;

        let gates = (start + 1..=finish)
            .filter_map(|i| {
                let (point, flags, call) = nodes[i];
                let forward = (nodes[i + usize::from(i + 1 < nodes.len())].0 - nodes[i - 1].0)
                    .normalize_or_zero();
                (forward != Vec2::ZERO).then_some(Gate {
                    point,
                    forward,
                    split: flags & 1 != 0,
                    finish: i == finish,
                    call,
                })
            })
            .collect::<Vec<_>>();
        if !gates.last().is_some_and(|gate| gate.finish) {
            return Err("Arrivée sans direction".into());
        }
        let splits = gates.iter().filter(|gate| gate.split).count();
        Ok(Self {
            gates,
            next: 0,
            call_next: 0,
            calls: Vec::new(),
            splits,
            split_times: Vec::with_capacity(splits),
        })
    }

    pub fn load_calls(&mut self, bytes: &[u8]) -> Result<()> {
        if !bytes.len().is_multiple_of(4) {
            return Err("Entrée de copilote COD tronquée".into());
        }
        self.calls = (0..bytes.len())
            .step_by(4)
            .map(|offset| u32_at(bytes, offset))
            .collect::<std::io::Result<_>>()?;
        Ok(())
    }

    pub fn next_call(&mut self, position: Vec2, speed: f32) -> Option<u32> {
        self.call_next = self.call_next.max(self.next);
        let lead = (speed * 2.6).clamp(25.0, 115.0);
        let mut distance = 0.0;
        let mut point = position;
        for gate in &self.gates[self.next..self.call_next] {
            distance += point.distance(gate.point);
            point = gate.point;
        }
        for gate in &self.gates[self.call_next..] {
            distance += point.distance(gate.point);
            if distance > lead {
                return None;
            }
            self.call_next += 1;
            point = gate.point;
            if let Some(&word) = self.calls.get(usize::from(gate.call))
                && word != 0
            {
                return Some(word);
            }
        }
        None
    }

    pub fn update(&mut self, previous: Vec2, current: Vec2, elapsed: f32) -> bool {
        while let Some(gate) = self.gates.get(self.next) {
            let before = (previous - gate.point).dot(gate.forward);
            let after = (current - gate.point).dot(gate.forward);
            if before > 0.0 || after < 0.0 || after <= before {
                break;
            }
            let crossing = previous.lerp(current, -before / (after - before));
            if (crossing - gate.point).length_squared() > 22.0_f32.powi(2) {
                break;
            }
            self.next += 1;
            if gate.split {
                self.split_times.push(elapsed);
            }
            if gate.finish {
                return true;
            }
        }
        false
    }

    pub fn progress(&self) -> f32 {
        self.next as f32 / self.gates.len() as f32
    }

    pub fn splits(&self) -> usize {
        self.splits
    }

    pub fn split_times(&self) -> &[f32] {
        &self.split_times
    }

    pub fn reset(&mut self) {
        self.next = 0;
        self.call_next = 0;
        self.split_times.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn requires_ordered_route_crossings() -> Result<()> {
        let mut bytes = vec![0; 44 * 4];
        for i in 0..4 {
            bytes[i * 44 + 8..i * 44 + 12].copy_from_slice(&(i as i32 * 10 * 65536).to_le_bytes());
            bytes[i * 44 + 24] = u8::from(i == 0 || i >= 2);
        }
        let mut route = Route::read(&bytes, Vec2::ZERO)?;
        assert_eq!(route.splits(), 2);
        assert!(!route.update(vec2(0.0, 24.0), vec2(0.0, 31.0), 1.0));
        assert!(!route.update(vec2(90.0, 8.0), vec2(90.0, 23.0), 1.0));
        assert_eq!(route.progress(), 0.0);
        assert!(!route.update(vec2(0.0, 8.0), vec2(0.0, 22.0), 2.0));
        assert_eq!(route.split_times(), &[2.0]);
        assert!(route.update(vec2(0.0, 26.0), vec2(0.0, 31.0), 3.0));
        assert_eq!(route.progress(), 1.0);
        route.reset();
        assert_eq!(route.progress(), 0.0);
        assert!(route.split_times().is_empty());
        Ok(())
    }

    #[cfg(windows)]
    #[test]
    #[ignore = "requiert les données de l’installation PC"]
    fn follows_installed_finland_route_to_finish() -> Result<()> {
        let game = crate::frontend::default_game().ok_or("Dossier du jeu absent")?;
        let data = crate::decode(&game.join("Game/Tracks/Finland/fin01hi.bfl"))?;
        let entries = crate::archive(&data)?;
        let (start, _) = super::super::terrain::start_pose(entries["fin01.bsp"])?;
        let path = entries["fin01.cat"];
        let mut route = Route::read(path, start.xz())?;
        route.load_calls(entries["fin01.cod"])?;
        assert_eq!(route.splits(), 8);
        let nodes: Vec<_> = path
            .chunks_exact(44)
            .map(route_point)
            .collect::<Result<_>>()?;
        // From the PC route, the bend marked by the first chevron turns left.
        // With world +X on screen left at heading zero, a left turn is negative.
        let approach = (nodes[21] - nodes[18]).normalize();
        let exit = (nodes[30] - nodes[25]).normalize();
        assert!(approach.perp_dot(exit) < -0.55, "Premier virage en miroir");

        let mut previous = start.xz();
        let mut elapsed = 0.0;
        let mut calls = 0;
        for &next in nodes.iter().skip(2) {
            let from = previous;
            for step in 1..=10 {
                let current = from.lerp(next, step as f32 / 10.0);
                elapsed += 0.05;
                calls += usize::from(route.next_call(previous, 22.0).is_some());
                if route.update(previous, current, elapsed) {
                    assert_eq!(route.progress(), 1.0);
                    assert_eq!(route.split_times().len(), 8);
                    assert!(route.split_times().windows(2).all(|p| p[0] < p[1]));
                    assert!(calls > 10);
                    return Ok(());
                }
                previous = current;
            }
        }
        Err(format!("L’arrivée n’a pas été atteinte après {} portes", route.next).into())
    }

    #[cfg(windows)]
    #[test]
    #[ignore = "requiert les données de l’installation PC"]
    fn loads_installed_sweden_and_follows_route_to_finish() -> Result<()> {
        use super::super::{
            DriveData, Stage, Tires,
            graphics::load_race_206,
            obstacles::BillboardBasis,
            physics::{Car, Controls},
            suspension_profile, terrain,
        };

        let game = crate::frontend::default_game().ok_or("Dossier du jeu absent")?;
        let data = DriveData::load_installed(&game, true, Stage::Sweden)?;
        assert_eq!(data.ground.surface, terrain::PACKED_SNOW);
        let setup = Stage::Sweden.default_206_setup();
        assert_eq!(setup.tires, Tires::Snow);
        assert!(
            data.stage
                .ground
                .iter()
                .any(|material| !material.vertices.is_empty())
        );
        assert!(!data.stage.scenery.is_empty());

        let car_archive = crate::decode(&game.join("Game/Cars/206a1.bfl"))?;
        let (geometry, _) = load_race_206(&game, &car_archive, setup.tires)?;
        let mut axles = geometry
            .axles
            .with_profile(suspension_profile::DEFAULT_PROFILE)?;
        axles.apply_suspension_setup(setup, false);
        let mut car =
            Car::at_start(data.position, data.heading, data.ground, axles).with_setup(setup);
        let forward = car.forward();
        let billboard = BillboardBasis::new(vec3(forward.x, 0.0, forward.y));
        let initial = car.position;
        for _ in 0..240 {
            car.step(
                Controls {
                    accelerate: 1.0,
                    ..Controls::default()
                },
                &data.terrain,
                data.obstacles.at(billboard),
                &geometry.collider,
                axles,
            );
        }
        assert!((car.position - initial).xz().dot(forward) > 2.0);
        assert!(
            car.tire_contacts
                .iter()
                .all(|contact| contact.surface == terrain::PACKED_SNOW)
        );

        let archive = crate::decode(&game.join("Game/Tracks/Sweden/swe01hi.bfl"))?;
        let entries = crate::archive(&archive)?;
        let mut route = data.route.ok_or("Tracé chronométré absent")?;
        assert_eq!(route.splits(), 8);
        let mut previous = data.position.xz();
        let mut height = data.ground.height;
        let mut length = 0.0;
        let mut calls = 0;
        let mut surfaces = std::collections::BTreeSet::new();
        for node in entries["swe01.cat"].chunks_exact(44) {
            let next = route_point(node)?;
            let from = previous;
            let steps = from.distance(next).ceil().max(1.0) as usize;
            for step in 1..=steps {
                let current = from.lerp(next, step as f32 / steps as f32);
                let hit = data
                    .terrain
                    .ground(current, height)
                    .ok_or_else(|| format!("Sol absent au point {current}"))?;
                height = hit.height;
                surfaces.insert(hit.surface);
                length += previous.distance(current);
                calls += usize::from(route.next_call(previous, 22.0).is_some());
                if route.update(previous, current, length / 22.0) {
                    assert_eq!(route.progress(), 1.0);
                    assert_eq!(route.split_times().len(), 8);
                    assert!(route.split_times().windows(2).all(|pair| pair[0] < pair[1]));
                    assert!(calls > 30);
                    assert!(surfaces.contains(&terrain::PACKED_SNOW));
                    assert!(surfaces.contains(&terrain::GRAINY_SNOW));
                    assert!(!surfaces.contains(&terrain::ICE));
                    println!(
                        "Suède 1 : {length:.0} m, {calls} annonces, surfaces sur le tracé : {surfaces:?}"
                    );
                    return Ok(());
                }
                previous = current;
            }
        }
        Err(format!("L’arrivée n’a pas été atteinte après {} portes", route.next).into())
    }
}
