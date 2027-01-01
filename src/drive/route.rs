use glam::*;
use std::ops::RangeInclusive;

use crate::{Result, field, u32_at};

use super::{terrain::Terrain, track_to_world};

pub(super) struct Route {
    start_point: Vec2,
    gates: Vec<Gate>,
    next: usize,
    call_next: usize,
    calls: Vec<u32>,
    splits: usize,
    split_times: Vec<f32>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct RecoveryPose {
    pub position: Vec2,
    pub heading: f32,
    pub gate_index: usize,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum TrackStatus {
    OnTrack,
    OffTrack { distance_m: f32 },
    MissedGate { expected: usize, ahead: usize },
}

struct Gate {
    point: Vec2,
    forward: Vec2,
    span: RangeInclusive<f32>,
    split: bool,
    finish: bool,
    call: Option<u16>,
}

const CORNER_LOOKAHEAD: usize = 4;
const CORNER_BEND_COS: f32 = 0.94;
const SHORT_GATE_STEP_M: f32 = 3.0;
const CORNER_PROXIMITY_M: f32 = 35.0;
const MISSED_GATE_LOOKAHEAD: usize = 12;
const MISSED_GATE_PAST_M: f32 = 15.0;
const MISSED_GATE_SPAN_MARGIN_M: f32 = 5.0;
const OFF_TRACK_MARGIN_M: f32 = 12.0;

const UPSIDE_DOWN_RECOVERY_S: f32 = 2.75;
const OFF_TRACK_RECOVERY_S: f32 = 5.0;
const RETURNING_SPEED_MPS: f32 = 1.2;
const CAUTIOUS_RETURN_SPEED_MPS: f32 = 0.45;
const RETURNING_DISTANCE_DROP_M: f32 = 1.5;

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct AutoRecoveryTracker {
    upside_down_timer: f32,
    off_track_timer: f32,
    best_off_track_distance_m: Option<f32>,
}

impl AutoRecoveryTracker {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    pub fn update(
        &mut self,
        route: &Route,
        position_xz: Vec2,
        velocity_xz: Vec2,
        up_y: f32,
        speed_3d: f32,
        dt: f32,
    ) -> bool {
        let upside_down = up_y < 0.25 && speed_3d < 1.0;
        if upside_down {
            self.upside_down_timer += dt;
            if self.upside_down_timer >= UPSIDE_DOWN_RECOVERY_S {
                return true;
            }
        } else {
            self.upside_down_timer = 0.0;
        }

        let TrackStatus::OffTrack { distance_m } = route.track_status(position_xz) else {
            self.off_track_timer = 0.0;
            self.best_off_track_distance_m = None;
            return false;
        };

        let closing_speed = route
            .recovery_pose(position_xz)
            .and_then(|pose| (pose.position - position_xz).try_normalize())
            .map_or(0.0, |dir| velocity_xz.dot(dir));

        if closing_speed >= RETURNING_SPEED_MPS {
            self.off_track_timer = 0.0;
            self.best_off_track_distance_m = Some(distance_m);
        } else if self
            .best_off_track_distance_m
            .is_some_and(|best| distance_m <= best - RETURNING_DISTANCE_DROP_M)
        {
            self.off_track_timer = 0.0;
            self.best_off_track_distance_m = Some(distance_m);
        } else if closing_speed >= CAUTIOUS_RETURN_SPEED_MPS
            && distance_m < self.best_off_track_distance_m.unwrap_or(f32::INFINITY)
        {
            // Active cautious maneuver back toward the road: pause the recovery timer.
        } else {
            self.best_off_track_distance_m.get_or_insert(distance_m);
            self.off_track_timer += dt;
        }

        self.off_track_timer >= OFF_TRACK_RECOVERY_S
    }
}

fn gate_crossed(gate: &Gate, previous: Vec2, current: Vec2) -> bool {
    let before = (previous - gate.point).dot(gate.forward);
    let after = (current - gate.point).dot(gate.forward);
    if before > 0.0 || after < 0.0 || after <= before {
        return false;
    }
    let crossing =
        (previous - gate.point).lerp(current - gate.point, -before / (after - before));
    gate.span.contains(&crossing.dot(gate.forward.perp()))
}

fn route_point(record: &[u8]) -> Result<Vec2> {
    let fixed =
        |offset| -> Result<f32> { Ok(i32::from_le_bytes(field(record, offset)?) as f32 / 65536.0) };
    Ok(track_to_world(vec3(fixed(0)?, 0.0, fixed(8)?)).xz())
}

pub(super) fn first_lane_pose(data: &[u8]) -> Result<(Vec2, f32)> {
    const NODE_SIZE: usize = 44;
    if data.len() < NODE_SIZE * 2 || !data.len().is_multiple_of(NODE_SIZE) {
        return Err("Table de route CAT invalide".into());
    }
    let p0 = route_point(&data[..NODE_SIZE])?;
    let p1 = route_point(&data[NODE_SIZE..NODE_SIZE * 2])?;
    let dir = p1 - p0;
    let heading = dir.x.atan2(dir.y);
    Ok((p0, heading))
}

impl Route {
    pub fn polyline_xz(&self) -> Vec<Vec2> {
        self.gates.iter().map(|gate| gate.point).collect()
    }
    #[cfg(not(feature = "demo"))]
    pub fn review_points(&self) -> Vec<Vec2> {
        self.polyline_xz()
    }
    pub fn authored(nodes: &[(Vec2, bool, Option<u32>)], terrain: &Terrain) -> Result<Self> {
        let mut calls = Vec::new();
        let nodes = nodes
            .iter()
            .map(|&(point, split, word)| {
                let call = match word {
                    Some(word) => {
                        let index = u16::try_from(calls.len())
                            .map_err(|_| "Le tracé accepte au plus 65535 annonces")?;
                        calls.push(word);
                        Some(index)
                    }
                    None => None,
                };
                Ok((point, u8::from(split), call))
            })
            .collect::<Result<Vec<_>>>()?;
        let mut route = Self::from_nodes(&nodes, nodes.first().ok_or("Tracé vide")?.0, terrain)?;
        route.calls = calls;
        Ok(route)
    }

    pub fn read(data: &[u8], start: Vec2, terrain: &Terrain) -> Result<Self> {
        const NODE_SIZE: usize = 44;
        if data.len() < NODE_SIZE * 3 || !data.len().is_multiple_of(NODE_SIZE) {
            return Err("Table de route CAT invalide".into());
        }
        let nodes: Vec<_> = data
            .chunks_exact(NODE_SIZE)
            .map(|record| -> Result<_> {
                let call = (record[25] != u8::MAX).then_some(u16::from(record[25]));
                Ok((route_point(record)?, record[24], call))
            })
            .collect::<Result<_>>()?;
        Self::from_nodes(&nodes, start, terrain)
    }

    fn from_nodes(
        nodes: &[(Vec2, u8, Option<u16>)],
        start: Vec2,
        terrain: &Terrain,
    ) -> Result<Self> {
        let finish = nodes
            .iter()
            .rposition(|(_, flags, _)| flags & 1 != 0)
            .filter(|&i| i > 0)
            .ok_or("Arrivée absente du tracé")?;
        let start_limit = (finish / 3).max(1).min(finish);
        let start = nodes[..start_limit]
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| {
                a.0.distance_squared(start)
                    .total_cmp(&b.0.distance_squared(start))
            })
            .map(|(index, _)| index)
            .ok_or("Départ absent du tracé")?;

        // Filter single-node outlier spikes present in original PC `.cat` archives
        // (e.g. ken04.cat node 14 jumps ~46 m sideways then ~64 m back onto the road).
        let is_outlier_spike = |i: usize| -> bool {
            if i == 0 || i >= finish || nodes[i].1 & 1 != 0 {
                return false;
            }
            let prev = nodes[i - 1].0;
            let curr = nodes[i].0;
            let next = nodes[i + 1].0;
            let a = curr - prev;
            let b = next - curr;
            let la = a.length();
            let lb = b.length();
            let lc = next.distance(prev);
            la > 25.0 && lb > 25.0 && lc < 0.6 * la.min(lb) && (a.dot(b) / (la * lb)) < -0.9
        };

        let mut clean_indices = Vec::with_capacity(finish - start);
        let mut carried_calls: Vec<Option<u16>> = Vec::with_capacity(finish - start);
        let mut pending_call: Option<u16> = None;
        for i in start + 1..=finish {
            if is_outlier_spike(i) {
                if pending_call.is_none() {
                    pending_call = nodes[i].2;
                }
                continue;
            }
            clean_indices.push(i);
            carried_calls.push(nodes[i].2.or_else(|| pending_call.take()));
        }

        let mut gates = Vec::with_capacity(clean_indices.len());
        for (pos, &i) in clean_indices.iter().enumerate() {
            let (point, flags, _) = nodes[i];
            let call = carried_calls[pos];
            let prev_pt = if pos > 0 {
                nodes[clean_indices[pos - 1]].0
            } else {
                nodes[start].0
            };
            let next_pt = if pos + 1 < clean_indices.len() {
                nodes[clean_indices[pos + 1]].0
            } else {
                nodes[(i + 1).min(nodes.len() - 1)].0
            };
            let forward = (next_pt - prev_pt).normalize_or_zero();
            if forward == Vec2::ZERO {
                continue;
            }
            let span = terrain
                .corridor_span(point, forward)
                .ok_or_else(|| format!("Sol absent au passage {i} du tracé"))?;
            gates.push(Gate {
                point,
                forward,
                span,
                split: flags & 1 != 0,
                finish: i == finish,
                call,
            });
        }
        if !gates.last().is_some_and(|gate| gate.finish) {
            return Err("Arrivée sans direction".into());
        }
        let splits = gates.iter().filter(|gate| gate.split).count();
        Ok(Self {
            start_point: nodes[start].0,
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
            if let Some(&word) = gate.call.and_then(|idx| self.calls.get(usize::from(idx)))
                && word != 0
            {
                return Some(word);
            }
        }
        None
    }

    pub fn update(&mut self, previous: Vec2, current: Vec2, elapsed: f32) -> bool {
        while self.next < self.gates.len() {
            if gate_crossed(&self.gates[self.next], previous, current) {
                let gate = &self.gates[self.next];
                self.next += 1;
                if gate.split {
                    self.split_times.push(elapsed);
                }
                if gate.finish {
                    return true;
                }
                continue;
            }
            let max_target = (self.next + CORNER_LOOKAHEAD).min(self.gates.len() - 1);
            let mut matched = None;
            for target in (self.next + 1)..=max_target {
                if !gate_crossed(&self.gates[target], previous, current) {
                    continue;
                }
                let window_start = self.next.saturating_sub(1);
                let has_bend = (window_start..target).any(|a| {
                    ((a + 1)..=target).any(|b| {
                        self.gates[a].forward.dot(self.gates[b].forward) < CORNER_BEND_COS
                    })
                });
                let has_short_step = (self.next.max(1)..=target).any(|m| {
                    self.gates[m].point.distance(self.gates[m - 1].point) < SHORT_GATE_STEP_M
                });
                let near_skipped = (self.next..target)
                    .all(|m| current.distance(self.gates[m].point) <= CORNER_PROXIMITY_M);
                if (has_bend || has_short_step) && near_skipped {
                    matched = Some(target);
                    break;
                }
            }
            let Some(target) = matched else {
                break;
            };
            for m in self.next..=target {
                let gate = &self.gates[m];
                self.next = m + 1;
                if gate.split {
                    self.split_times.push(elapsed);
                }
                if gate.finish {
                    return true;
                }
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

    pub fn track_status(&self, position: Vec2) -> TrackStatus {
        if self.next >= self.gates.len() {
            return TrackStatus::OnTrack;
        }
        let expected = &self.gates[self.next];
        let past_expected = (position - expected.point).dot(expected.forward);
        if past_expected > MISSED_GATE_PAST_M {
            let mut best: Option<(usize, f32)> = None;
            let expected_dist_sq = position.distance_squared(expected.point);
            let max_ahead = (self.next + MISSED_GATE_LOOKAHEAD).min(self.gates.len());
            for ahead in (self.next + 1)..max_ahead {
                let gate = &self.gates[ahead];
                let lateral = (position - gate.point).dot(gate.forward.perp());
                let in_corridor = lateral >= *gate.span.start() - MISSED_GATE_SPAN_MARGIN_M
                    && lateral <= *gate.span.end() + MISSED_GATE_SPAN_MARGIN_M;
                let dist_sq = position.distance_squared(gate.point);
                if in_corridor
                    && dist_sq < expected_dist_sq
                    && best.is_none_or(|(_, prev)| dist_sq < prev)
                {
                    best = Some((ahead, dist_sq));
                }
            }
            if let Some((ahead, _)) = best {
                return TrackStatus::MissedGate {
                    expected: self.next,
                    ahead,
                };
            }
        }
        let span_excess = |gate: &Gate| -> f32 {
            let lateral = (position - gate.point).dot(gate.forward.perp());
            if lateral < *gate.span.start() {
                *gate.span.start() - lateral
            } else if lateral > *gate.span.end() {
                lateral - *gate.span.end()
            } else {
                0.0
            }
        };
        let mut min_excess = span_excess(expected);
        if self.next > 0 {
            min_excess = min_excess.min(span_excess(&self.gates[self.next - 1]));
        }
        if min_excess > OFF_TRACK_MARGIN_M {
            TrackStatus::OffTrack {
                distance_m: min_excess,
            }
        } else {
            TrackStatus::OnTrack
        }
    }

    pub fn recovery_pose(&self, position: Vec2) -> Option<RecoveryPose> {
        if self.gates.is_empty() {
            return None;
        }
        const RECOVERY_LOOKBACK_GATES: usize = 12;
        const NEXT_GATE_MAX_T: f32 = 0.92;

        if self.next >= self.gates.len() {
            let gate_index = self.gates.len() - 1;
            let gate = &self.gates[gate_index];
            return Some(RecoveryPose {
                position: gate.point,
                heading: gate.forward.x.atan2(gate.forward.y),
                gate_index,
            });
        }

        let mut best: Option<(f32, Vec2, Vec2, usize)> = None;
        let mut consider = |a: Vec2, b: Vec2, max_t: f32, gate_index: usize| {
            let seg = b - a;
            let len_sq = seg.length_squared();
            let (proj, dir) = if len_sq > 1e-6 {
                let t = ((position - a).dot(seg) / len_sq).clamp(0.0, max_t);
                (a + seg * t, seg.normalize())
            } else {
                (a, self.gates[gate_index.min(self.gates.len() - 1)].forward)
            };
            let dist_sq = position.distance_squared(proj);
            if best.is_none_or(|(prev, _, _, _)| dist_sq < prev) {
                best = Some((dist_sq, proj, dir, gate_index));
            }
        };

        if self.next == 0 {
            consider(self.start_point, self.gates[0].point, NEXT_GATE_MAX_T, 0);
        } else {
            let min_idx = self.next.saturating_sub(RECOVERY_LOOKBACK_GATES);
            if min_idx == 0 {
                consider(self.start_point, self.gates[0].point, 1.0, 0);
            }
            let last_start = self.next.min(self.gates.len() - 1);
            for i in min_idx..last_start {
                let max_t = if i + 1 == self.next {
                    NEXT_GATE_MAX_T
                } else {
                    1.0
                };
                consider(
                    self.gates[i].point,
                    self.gates[i + 1].point,
                    max_t,
                    i + 1,
                );
            }
        }

        let (_, proj, dir, gate_index) = best?;
        let fallback_dir = self.gates[gate_index.min(self.gates.len() - 1)].forward;
        let heading_dir = if dir.length_squared() > 1e-6 {
            dir
        } else {
            fallback_dir
        };
        Some(RecoveryPose {
            position: proj,
            heading: heading_dir.x.atan2(heading_dir.y),
            gate_index,
        })
    }

    pub fn align_after_recovery(&mut self, gate_index: usize) {
        self.call_next = gate_index.min(self.gates.len());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn requires_ordered_route_crossings() -> Result<()> {
        let terrain = Terrain::from_geometry(
            vec![
                vec3(-47.0, 0.0, -5.0),
                vec3(55.0, 0.0, -5.0),
                vec3(-47.0, 0.0, 40.0),
                vec3(55.0, 0.0, 40.0),
                vec3(70.0, 0.0, -5.0),
                vec3(91.0, 0.0, -5.0),
                vec3(70.0, 0.0, 40.0),
                vec3(91.0, 0.0, 40.0),
            ],
            [(crate::drive::terrain::GRAVEL_ROAD_A, vec![[0, 1, 2], [1, 2, 3], [4, 5, 6], [5, 6, 7]])],
        );
        let mut bytes = vec![0; 44 * 4];
        for i in 0..4 {
            bytes[i * 44 + 8..i * 44 + 12].copy_from_slice(&(i as i32 * 10 * 65536).to_le_bytes());
            bytes[i * 44 + 24] = u8::from(i == 0 || i >= 2);
        }
        let mut route = Route::read(&bytes, Vec2::ZERO, &terrain)?;
        assert_eq!(route.splits(), 2);
        assert!(!route.update(vec2(0.0, 24.0), vec2(0.0, 31.0), 1.0));
        assert!(!route.update(vec2(90.0, 8.0), vec2(90.0, 23.0), 1.0));
        assert!(!route.update(vec2(56.0, 8.0), vec2(56.0, 23.0), 1.0));
        assert!(!route.update(vec2(54.0, 23.0), vec2(54.0, 8.0), 1.0));
        assert_eq!(route.progress(), 0.0);
        assert!(!route.update(vec2(55.0, 8.0), vec2(55.0, 22.0), 2.0));
        assert_eq!(route.split_times(), &[2.0]);
        assert!(route.update(vec2(-47.0, 26.0), vec2(-47.0, 31.0), 3.0));
        assert_eq!(route.progress(), 1.0);
        route.reset();
        assert_eq!(route.progress(), 0.0);
        assert!(route.split_times().is_empty());
        Ok(())
    }

    #[test]
    fn advances_through_sharp_corner_when_cutting_inside_apex() -> Result<()> {
        let terrain = Terrain::from_geometry(
            vec![
                vec3(-40.0, 0.0, -40.0),
                vec3(40.0, 0.0, -40.0),
                vec3(-40.0, 0.0, 40.0),
                vec3(40.0, 0.0, 40.0),
            ],
            [(crate::drive::terrain::GRAVEL_ROAD_A, vec![[0, 1, 2], [1, 2, 3]])],
        );
        // Mirror UK 1 node 52 -> 53 -> 54 (1 m apart, ~82 deg turn) -> 55 -> 56 (finish).
        let nodes = [
            (vec2(-20.0, 0.0), false, None),
            (vec2(-10.0, 0.0), false, None),
            (vec2(0.0, 0.0), false, None),
            (vec2(0.5, 1.0), false, None),
            (vec2(2.0, 10.0), true, None),
            (vec2(4.0, 20.0), true, None),
        ];
        let mut route = Route::authored(&nodes, &terrain)?;
        assert_eq!(route.splits(), 2);
        // Approach and turn inside the corner so the car crosses the post-apex gate
        // plane before the exact apex node, then drives cleanly through the split and finish.
        let path = [
            vec2(-18.0, 0.0),
            vec2(-8.0, 0.0),
            vec2(-2.0, 1.5),
            vec2(0.5, 4.0),
            vec2(2.0, 11.0),
            vec2(4.0, 22.0),
        ];
        let mut finished = false;
        for (idx, window) in path.windows(2).enumerate() {
            if route.update(window[0], window[1], (idx + 1) as f32) {
                finished = true;
            }
        }
        assert!(finished, "un virage serré coupé à la corde doit valider l’arrivée");
        assert_eq!(route.progress(), 1.0);
        assert_eq!(route.split_times().len(), 2);
        Ok(())
    }

    #[test]
    fn authored_route_supports_more_than_255_calls() -> Result<()> {
        let terrain = Terrain::from_geometry(
            vec![
                vec3(-20.0, 0.0, -10.0),
                vec3(20.0, 0.0, -10.0),
                vec3(-20.0, 0.0, 3000.0),
                vec3(20.0, 0.0, 3000.0),
            ],
            [(crate::drive::terrain::ASPHALT, vec![[0, 1, 2], [1, 2, 3]])],
        );
        let count = 265usize;
        let nodes: Vec<_> = (0..=count)
            .map(|i| {
                let z = i as f32 * 10.0;
                let split = i == count;
                let call = (i > 0).then_some(1000 + i as u32);
                (vec2(0.0, z), split, call)
            })
            .collect();
        let mut route = Route::authored(&nodes, &terrain)?;
        // Walk through the route and collect all triggered calls.
        let mut seen = Vec::new();
        for i in 0..count {
            let p0 = vec2(0.0, i as f32 * 10.0);
            let p1 = vec2(0.0, (i + 1) as f32 * 10.0);
            while let Some(word) = route.next_call(p0, 20.0) {
                seen.push(word);
            }
            route.update(p0, p1, i as f32);
        }
        assert!(seen.len() > 255, "expected >255 calls, got {}", seen.len());
        assert_eq!(*seen.last().unwrap(), 1000 + count as u32);
        Ok(())
    }

    #[test]
    fn track_status_detects_on_track_off_track_missed_gate_and_recovery() -> Result<()> {
        let terrain = Terrain::from_geometry(
            vec![
                vec3(-10.0, 0.0, -5.0),
                vec3(10.0, 0.0, -5.0),
                vec3(-10.0, 0.0, 120.0),
                vec3(10.0, 0.0, 120.0),
            ],
            [(crate::drive::terrain::ASPHALT, vec![[0, 1, 2], [1, 2, 3]])],
        );
        let nodes = [
            (vec2(0.0, 0.0), false, None),
            (vec2(0.0, 20.0), false, Some(10)),
            (vec2(0.0, 40.0), false, Some(20)),
            (vec2(0.0, 60.0), false, Some(30)),
            (vec2(0.0, 80.0), true, None),
        ];
        let mut route = Route::authored(&nodes, &terrain)?;
        assert_eq!(route.track_status(vec2(0.0, 15.0)), TrackStatus::OnTrack);
        assert!(matches!(
            route.track_status(vec2(30.0, 15.0)),
            TrackStatus::OffTrack { distance_m } if distance_m > 12.0
        ));
        // Bypass gate 0 (z = 20) and jump near gate 2 (z = 60).
        assert_eq!(
            route.track_status(vec2(0.0, 58.0)),
            TrackStatus::MissedGate {
                expected: 0,
                ahead: 2,
            }
        );
        // Before crossing gate 0, recovery projects onto start -> gate 0 without skipping ahead.
        let before_gate0 = route.recovery_pose(vec2(18.0, 10.0)).unwrap();
        assert_eq!(before_gate0.gate_index, 0);
        assert!((before_gate0.position - vec2(0.0, 10.0)).length() < 1e-4);
        assert!(before_gate0.heading.abs() < 1e-5);
        // Cross gate 0, then verify recovery projects near the car without jumping past gate 1.
        route.update(vec2(0.0, 15.0), vec2(0.0, 25.0), 1.0);
        let _ = route.next_call(vec2(0.0, 25.0), 30.0);
        let pose = route.recovery_pose(vec2(35.0, 30.0)).unwrap();
        assert_eq!(pose.gate_index, 1);
        assert!((pose.position - vec2(0.0, 30.0)).length() < 1e-4);
        assert!(pose.heading.abs() < 1e-5);
        route.align_after_recovery(pose.gate_index);
        assert_eq!(route.next_call(pose.position, 10.0), Some(20));
        // Even far ahead off-track, recovery never skips past the next uncrossed gate (z = 40).
        let clamped = route.recovery_pose(vec2(35.0, 75.0)).unwrap();
        assert_eq!(clamped.gate_index, 1);
        assert!(clamped.position.y < 40.0);
        assert!((clamped.position.y - 38.4).abs() < 1e-3);
        Ok(())
    }

    #[test]
    fn auto_recovery_respects_active_return_and_recovers_when_stuck_or_inverted() -> Result<()> {
        let terrain = Terrain::from_geometry(
            vec![
                vec3(-10.0, 0.0, -5.0),
                vec3(10.0, 0.0, -5.0),
                vec3(-10.0, 0.0, 120.0),
                vec3(10.0, 0.0, 120.0),
            ],
            [(crate::drive::terrain::ASPHALT, vec![[0, 1, 2], [1, 2, 3]])],
        );
        let nodes = [
            (vec2(0.0, 0.0), false, None),
            (vec2(0.0, 40.0), false, None),
            (vec2(0.0, 80.0), true, None),
        ];
        let route = Route::authored(&nodes, &terrain)?;
        let dt = 1.0 / 120.0;

        // 1. Stuck stationary off-track triggers recovery at ~5.0 s, not 2.5 s.
        let mut tracker = AutoRecoveryTracker::default();
        let off_pos = vec2(32.0, 20.0);
        for _ in 0..540 {
            assert!(!tracker.update(&route, off_pos, Vec2::ZERO, 1.0, 0.0, dt));
        }
        let mut triggered = false;
        for _ in 0..120 {
            if tracker.update(&route, off_pos, Vec2::ZERO, 1.0, 0.0, dt) {
                triggered = true;
                break;
            }
        }
        assert!(triggered, "voiture immobilisée hors-piste doit déclencher le re-TP vers 5 s");

        // 2. Actively returning toward road (>= 1.2 m/s) resets the timer after 4 s off-track.
        let mut tracker = AutoRecoveryTracker::default();
        for _ in 0..480 {
            assert!(!tracker.update(&route, off_pos, Vec2::ZERO, 1.0, 0.0, dt));
        }
        assert!(!tracker.update(&route, off_pos, vec2(-2.0, 0.0), 1.0, 2.0, dt));
        for _ in 0..480 {
            assert!(!tracker.update(&route, off_pos, Vec2::ZERO, 1.0, 0.0, dt));
        }

        // 3. Slow reverse maneuver that closes distance by >= 1.5 m resets the timer.
        let mut tracker = AutoRecoveryTracker::default();
        for _ in 0..480 {
            assert!(!tracker.update(&route, off_pos, Vec2::ZERO, 1.0, 0.0, dt));
        }
        assert!(!tracker.update(&route, vec2(30.4, 20.0), vec2(-0.5, 0.0), 1.0, 0.5, dt));
        for _ in 0..480 {
            assert!(!tracker.update(&route, vec2(30.4, 20.0), Vec2::ZERO, 1.0, 0.0, dt));
        }

        // 4. Driving further away from track still recovers after 5.0 s.
        let mut tracker = AutoRecoveryTracker::default();
        let mut away_triggered = false;
        for i in 0..660 {
            let p = vec2(30.0 + i as f32 * 0.02, 20.0);
            if tracker.update(&route, p, vec2(2.4, 0.0), 1.0, 2.4, dt) {
                away_triggered = true;
                break;
            }
        }
        assert!(away_triggered, "s'éloigner de la piste doit finir par déclencher le re-TP");

        // 5. Inverted stationary car recovers at ~2.75 s; inverted fast-sliding car waits.
        let mut tracker = AutoRecoveryTracker::default();
        for _ in 0..480 {
            assert!(!tracker.update(&route, vec2(0.0, 20.0), vec2(0.0, 8.0), -0.8, 8.0, dt));
        }
        let mut inv_triggered = false;
        for tick in 0..400 {
            if tracker.update(&route, vec2(0.0, 20.0), Vec2::ZERO, -0.8, 0.0, dt) {
                assert!(tick >= 300, "re-TP sur le toit trop tôt : tick {tick}");
                inv_triggered = true;
                break;
            }
        }
        assert!(inv_triggered, "voiture sur le toit immobile doit déclencher le re-TP");
        Ok(())
    }

    #[test]
    fn from_nodes_on_looped_super_special_picks_first_lap_start() -> Result<()> {
        let terrain = Terrain::from_geometry(
            vec![
                vec3(-20.0, 0.0, -20.0),
                vec3(40.0, 0.0, -20.0),
                vec3(-20.0, 0.0, 40.0),
                vec3(40.0, 0.0, 40.0),
            ],
            [(crate::drive::terrain::ASPHALT, vec![[0, 1, 2], [1, 2, 3]])],
        );
        // Two-lap loop: node 0 is at (0.5, 0.0), while lap-2 node 6 passes even closer
        // to spawn (0.0, 0.0) at (0.05, 0.0).
        let nodes = [
            (vec2(0.5, 0.0), 0u8, None),
            (vec2(10.0, 0.0), 0, None),
            (vec2(20.0, 10.0), 0, None),
            (vec2(10.0, 20.0), 0, None),
            (vec2(0.0, 10.0), 1, None), // split at end of lap 1
            (vec2(0.05, 0.0), 0, None), // lap 2 passes closer to start!
            (vec2(10.0, 0.0), 0, None),
            (vec2(20.0, 10.0), 0, None),
            (vec2(10.0, 20.0), 0, None),
            (vec2(0.0, 10.0), 1, None), // finish
        ];
        let route = Route::from_nodes(&nodes, vec2(0.0, 0.0), &terrain)?;
        assert_eq!(route.splits(), 2, "doit conserver les deux tours complets");
        assert_eq!(route.gates.len(), 9, "doit démarrer au nœud 0 du tour 1");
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
        let terrain = Terrain::new(crate::collision_mesh(entries["fin01.hpc"])?);
        let mut route = Route::read(path, start.xz(), &terrain)?;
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
            scene::load_race_206,
            obstacles::BillboardBasis,
            physics::{Car, Controls},
            suspension_profile, terrain,
        };

        let game = crate::frontend::default_game().ok_or("Dossier du jeu absent")?;
        let data = DriveData::load_installed(&game, true, Stage::SWEDEN)?;
        assert_eq!(data.ground.surface, terrain::PACKED_SNOW);
        let setup = Stage::SWEDEN.default_206_setup();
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
        axles.apply_suspension_setup(setup);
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

    #[test]
    fn filters_single_node_cat_outlier_spike() -> Result<()> {
        let mut terrain_surfaces = std::collections::BTreeMap::new();
        terrain_surfaces.insert(crate::drive::terrain::GRAVEL_ROAD_A, vec![[0, 1, 2], [0, 2, 3]]);
        let terrain = Terrain::new(crate::CollisionMesh {
            vertices: vec![
                [-60.0, 0.0, -20.0],
                [60.0, 0.0, -20.0],
                [60.0, 0.0, 120.0],
                [-60.0, 0.0, 120.0],
            ],
            surfaces: terrain_surfaces,
        });
        let nodes = vec![
            (vec2(0.0, 0.0), false, None),
            (vec2(0.0, 10.0), false, None),
            (vec2(46.0, 15.0), false, Some(77)), // ken04-style sideways spike
            (vec2(0.0, 20.0), false, None),
            (vec2(0.0, 30.0), true, None),
        ];
        let route = Route::authored(&nodes, &terrain)?;
        let pts = route.polyline_xz();
        assert_eq!(pts.len(), 3);
        assert!(pts.iter().all(|p| p.x.abs() < 1.0));
        assert_eq!(route.gates[1].call, Some(0));
        assert_eq!(route.calls, vec![77]);
        Ok(())
    }
}
