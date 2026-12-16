use crate::gfx::{Vec2, Vec3, Vec3Swizzles, vec2, vec3};

use super::super::terrain::Terrain;
use super::schema::Node;

#[derive(Clone, Debug)]
pub(crate) struct RouteTrack {
    points: Vec<Vec3>,
    stations: Vec<f32>,
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct RouteProjection {
    pub station_m: f32,
    pub lateral_offset_m: f32,
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct RouteSample {
    pub position: Vec3,
    pub forward: Vec2,
}

impl RouteTrack {
    pub fn from_nodes(nodes: &[Node]) -> Self {
        let mut points: Vec<Vec3> = Vec::with_capacity(nodes.len());
        let mut stations = Vec::with_capacity(nodes.len());
        let mut total = 0.0;
        for (i, node) in nodes.iter().enumerate() {
            let p = Vec3::from(node.position);
            if i > 0 {
                total += points[i - 1].xz().distance(p.xz());
            }
            points.push(p);
            stations.push(total);
        }
        Self { points, stations }
    }

    pub fn from_xz_points(points_xz: &[Vec2], terrain: &Terrain, start_height: f32) -> Option<Self> {
        if points_xz.len() < 2 {
            return None;
        }
        let mut points = Vec::with_capacity(points_xz.len());
        let mut stations = Vec::with_capacity(points_xz.len());
        let mut total = 0.0;
        let mut ref_y = start_height;
        for (i, &xz) in points_xz.iter().enumerate() {
            if i > 0 {
                total += points_xz[i - 1].distance(xz);
            }
            let y = terrain.ground(xz, ref_y).map_or(ref_y, |g| g.height);
            ref_y = y;
            points.push(vec3(xz.x, y, xz.y));
            stations.push(total);
        }
        Some(Self { points, stations })
    }

    pub fn length(&self) -> f32 {
        self.stations.last().copied().unwrap_or(0.0)
    }

    pub fn sample(&self, station_m: f32) -> RouteSample {
        let total = self.length();
        let s = station_m.clamp(0.0, total);
        if self.points.len() < 2 {
            let p = self.points.first().copied().unwrap_or(Vec3::ZERO);
            return RouteSample {
                position: p,
                forward: Vec2::Y,
            };
        }
        let idx = self
            .stations
            .partition_point(|&st| st <= s)
            .saturating_sub(1)
            .min(self.points.len() - 2);
        let s0 = self.stations[idx];
        let s1 = self.stations[idx + 1];
        let t = if s1 > s0 {
            ((s - s0) / (s1 - s0)).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let a = self.points[idx];
        let b = self.points[idx + 1];
        let forward = (b.xz() - a.xz()).normalize_or_zero();
        RouteSample {
            position: a.lerp(b, t),
            forward: if forward == Vec2::ZERO { Vec2::Y } else { forward },
        }
    }

    /// Projects a world XZ point onto the route centreline.
    /// `lateral_offset_m > 0` is left of centreline (+X when heading +Z).
    pub fn project(&self, point: Vec2) -> Option<RouteProjection> {
        if self.points.len() < 2 {
            return None;
        }
        let mut best_dist_sq = f32::INFINITY;
        let mut best = None;
        for i in 0..self.points.len() - 1 {
            let a = self.points[i].xz();
            let b = self.points[i + 1].xz();
            let seg = b - a;
            let len_sq = seg.length_squared();
            if len_sq < 1e-8 {
                continue;
            }
            let t = ((point - a).dot(seg) / len_sq).clamp(0.0, 1.0);
            let proj = a + seg * t;
            let diff = point - proj;
            let dist_sq = diff.length_squared();
            if dist_sq < best_dist_sq {
                best_dist_sq = dist_sq;
                let len = len_sq.sqrt();
                let forward = seg / len;
                // Engine convention: +X is left when heading +Z (forward = (0, 1)).
                let left = vec2(forward.y, -forward.x);
                best = Some(RouteProjection {
                    station_m: self.stations[i] + len * t,
                    lateral_offset_m: diff.dot(left),
                });
            }
        }
        best
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn straight_track() -> RouteTrack {
        RouteTrack::from_nodes(&[
            Node {
                position: [0.0, 0.0, 0.0],
                split: false,
                call: None,
            },
            Node {
                position: [0.0, 2.0, 50.0],
                split: false,
                call: None,
            },
            Node {
                position: [0.0, 4.0, 100.0],
                split: true,
                call: None,
            },
        ])
    }

    #[test]
    fn route_track_length_sample_and_project_follow_engine_convention() {
        let track = straight_track();
        assert!((track.length() - 100.0).abs() < 1e-4);

        let mid = track.sample(25.0);
        assert!((mid.position.z - 25.0).abs() < 1e-4);
        assert!((mid.position.y - 1.0).abs() < 1e-4);
        assert!((mid.forward - Vec2::Y).length() < 1e-4);

        // Clamping beyond endpoints
        assert!((track.sample(-10.0).position.z - 0.0).abs() < 1e-4);
        assert!((track.sample(150.0).position.z - 100.0).abs() < 1e-4);

        // +X is left when heading +Z
        let proj_left = track.project(vec2(3.5, 60.0)).unwrap();
        assert!((proj_left.station_m - 60.0).abs() < 1e-4);
        assert!((proj_left.lateral_offset_m - 3.5).abs() < 1e-4);

        let proj_right = track.project(vec2(-2.0, 40.0)).unwrap();
        assert!((proj_right.station_m - 40.0).abs() < 1e-4);
        assert!((proj_right.lateral_offset_m + 2.0).abs() < 1e-4);
    }
}
