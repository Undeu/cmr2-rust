use std::collections::{HashMap, HashSet};

use glam::{DVec3, FloatExt, Quat, Vec2, Vec3, Vec3Swizzles, vec2, vec3};

const AXIS_EPS_F32: f32 = 1e-12;
const HULL_MAX_INPUT_POINTS: usize = 48;
const HULL_DEDUP_EPS: f32 = 1e-4;
const HULL_SUPPORT_DEDUP_EPS: f32 = 0.015;
const HULL_DEGENERATE_EPS: f64 = 1e-4;
const COPLANAR_NORMAL_COS: f64 = 0.9995;
const COPLANAR_DIST_EPS: f64 = 1e-4;

#[derive(Clone, Copy, Debug)]
pub(super) struct SolidCylinder {
    pub base: Vec3,
    pub top_y: f32,
    pub radius: f32,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct ContactManifoldPoint {
    pub point: Vec3,
    pub normal: Vec3,
    pub depth: f32,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct SweepHit {
    pub time: f32,
    pub normal: Vec3,
    pub point: Vec3,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct TriangleSatHit {
    pub normal_local: Vec3,
    pub depth: f32,
    pub face_normal_local: Vec3,
    pub face_depth: f32,
}

#[derive(Clone, Debug)]
pub(super) struct ConvexFace {
    pub normal: Vec3,
    pub offset: f32,
    pub vertices: Vec<u16>,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct ConvexEdge {
    pub a: u16,
    pub b: u16,
    pub dir: Vec3,
}

#[derive(Clone, Debug)]
pub(super) struct ConvexHull {
    pub vertices: Vec<Vec3>,
    pub faces: Vec<ConvexFace>,
    pub unique_face_normals: Vec<Vec3>,
    pub edges: Vec<ConvexEdge>,
    pub unique_edge_dirs: Vec<Vec3>,
    pub centroid: Vec3,
    pub local_min: Vec3,
    pub local_max: Vec3,
    pub bounding_radius: f32,
}

impl ConvexHull {
    pub fn from_points(raw_points: &[Vec3]) -> Option<Self> {
        let mut points: Vec<Vec3> = Vec::with_capacity(raw_points.len().min(64));
        for &p in raw_points {
            if !p.is_finite() {
                continue;
            }
            if points
                .iter()
                .all(|&q| q.distance_squared(p) > HULL_DEDUP_EPS * HULL_DEDUP_EPS)
            {
                points.push(p);
            }
        }
        if points.len() < 3 {
            return None;
        }
        let reduced = if points.len() > HULL_MAX_INPUT_POINTS {
            reduce_by_support(&points)
        } else {
            points
        };
        if reduced.len() < 3 {
            return None;
        }
        build_hull_f64(&reduced)
    }

    pub fn world_bounds(&self, pos: Vec3, rot: Quat) -> (Vec3, Vec3) {
        let mut min_p = Vec3::splat(f32::INFINITY);
        let mut max_p = Vec3::splat(f32::NEG_INFINITY);
        for &v in &self.vertices {
            let w = pos + rot * v;
            min_p = min_p.min(w);
            max_p = max_p.max(w);
        }
        (min_p, max_p)
    }

    fn from_faces_and_vertices(
        vertices: Vec<Vec3>,
        faces: Vec<ConvexFace>,
    ) -> Option<Self> {
        if vertices.len() < 4 || faces.len() < 4 {
            return None;
        }
        let mut local_min = Vec3::splat(f32::INFINITY);
        let mut local_max = Vec3::splat(f32::NEG_INFINITY);
        let mut sum = Vec3::ZERO;
        let mut bounding_radius = 0.0_f32;
        for &v in &vertices {
            local_min = local_min.min(v);
            local_max = local_max.max(v);
            sum += v;
            bounding_radius = bounding_radius.max(v.length());
        }
        let centroid = sum / vertices.len() as f32;

        let mut unique_face_normals: Vec<Vec3> = Vec::new();
        let mut edge_set: HashSet<(u16, u16)> = HashSet::new();
        let mut edges: Vec<ConvexEdge> = Vec::new();
        let mut unique_edge_dirs: Vec<Vec3> = Vec::new();

        for face in &faces {
            if unique_face_normals
                .iter()
                .all(|&n| n.dot(face.normal).abs() < 0.9995)
            {
                unique_face_normals.push(face.normal);
            }
            let n = face.vertices.len();
            for i in 0..n {
                let a = face.vertices[i];
                let b = face.vertices[(i + 1) % n];
                let key = if a < b { (a, b) } else { (b, a) };
                if edge_set.insert(key) {
                    let dir = (vertices[key.1 as usize] - vertices[key.0 as usize])
                        .normalize_or_zero();
                    if dir != Vec3::ZERO {
                        edges.push(ConvexEdge {
                            a: key.0,
                            b: key.1,
                            dir,
                        });
                        if unique_edge_dirs
                            .iter()
                            .all(|&d| d.dot(dir).abs() < 0.9995)
                        {
                            unique_edge_dirs.push(dir);
                        }
                    }
                }
            }
        }

        Some(Self {
            vertices,
            faces,
            unique_face_normals,
            edges,
            unique_edge_dirs,
            centroid,
            local_min,
            local_max,
            bounding_radius,
        })
    }
}

/// Builds a watertight 1- or 2-hull compound for the rigid chassis body.
/// True vehicle shapes (wider/longer lower tub + narrower/shorter cabin roof)
/// split into `[lower_hull, upper_hull]`; simple rectangular boxes remain 1 hull.
pub(super) fn build_car_hulls(body_triangles: &[[Vec3; 3]]) -> Vec<ConvexHull> {
    if body_triangles.is_empty() {
        return Vec::new();
    }
    let mut all_points = Vec::with_capacity(body_triangles.len() * 3);
    let mut min_p = Vec3::splat(f32::INFINITY);
    let mut max_p = Vec3::splat(f32::NEG_INFINITY);
    for tri in body_triangles {
        for &p in tri {
            if p.is_finite() {
                all_points.push(p);
                min_p = min_p.min(p);
                max_p = max_p.max(p);
            }
        }
    }
    if all_points.len() < 3 {
        return Vec::new();
    }
    let height = max_p.y - min_p.y;
    let z_span = max_p.z - min_p.z;
    if height >= 0.45 && z_span >= 1.5 {
        let belt_y = min_p.y + 0.50 * height;
        let overlap = 0.04_f32;
        let upper_cut_y = belt_y - overlap;
        let mut lower_pts = Vec::new();
        let mut upper_pts = Vec::new();
        let mut lower_min = Vec3::splat(f32::INFINITY);
        let mut lower_max = Vec3::splat(f32::NEG_INFINITY);
        let mut upper_min = Vec3::splat(f32::INFINITY);
        let mut upper_max = Vec3::splat(f32::NEG_INFINITY);

        let push_lower = |p: Vec3, pts: &mut Vec<Vec3>, mn: &mut Vec3, mx: &mut Vec3| {
            pts.push(p);
            *mn = mn.min(p);
            *mx = mx.max(p);
        };
        let push_upper = |p: Vec3, pts: &mut Vec<Vec3>, mn: &mut Vec3, mx: &mut Vec3| {
            pts.push(p);
            *mn = mn.min(p);
            *mx = mx.max(p);
        };

        for tri in body_triangles {
            for &p in tri {
                if !p.is_finite() {
                    continue;
                }
                if p.y <= belt_y {
                    push_lower(p, &mut lower_pts, &mut lower_min, &mut lower_max);
                }
                if p.y >= upper_cut_y {
                    push_upper(p, &mut upper_pts, &mut upper_min, &mut upper_max);
                }
            }
            for [a, b] in [[tri[0], tri[1]], [tri[1], tri[2]], [tri[2], tri[0]]] {
                if !a.is_finite() || !b.is_finite() {
                    continue;
                }
                let dy = b.y - a.y;
                if dy.abs() > 1e-6 {
                    if (a.y < belt_y && b.y > belt_y) || (b.y < belt_y && a.y > belt_y) {
                        let t = ((belt_y - a.y) / dy).clamp(0.0, 1.0);
                        let p = a.lerp(b, t);
                        push_lower(p, &mut lower_pts, &mut lower_min, &mut lower_max);
                    }
                    if (a.y < upper_cut_y && b.y > upper_cut_y)
                        || (b.y < upper_cut_y && a.y > upper_cut_y)
                    {
                        let t = ((upper_cut_y - a.y) / dy).clamp(0.0, 1.0);
                        let p = a.lerp(b, t);
                        push_upper(p, &mut upper_pts, &mut upper_min, &mut upper_max);
                    }
                }
            }
        }

        let lower_z = (lower_max.z - lower_min.z).max(1e-4);
        let lower_x = (lower_max.x - lower_min.x).max(1e-4);
        let upper_z = (upper_max.z - upper_min.z).max(0.0);
        let upper_x = (upper_max.x - upper_min.x).max(0.0);
        let worth_splitting = upper_pts.len() >= 4
            && lower_pts.len() >= 4
            && (upper_z < 0.90 * lower_z || upper_x < 0.92 * lower_x);

        if worth_splitting
            && let (Some(lower), Some(upper)) = (
                ConvexHull::from_points(&lower_pts),
                ConvexHull::from_points(&upper_pts),
            )
        {
            return vec![lower, upper];
        }
    }
    ConvexHull::from_points(&all_points).into_iter().collect()
}

fn support_directions() -> Vec<Vec3> {
    let mut dirs = Vec::with_capacity(64);
    // 6 axial directions
    for s in [-1.0_f32, 1.0] {
        dirs.push(vec3(s, 0.0, 0.0));
        dirs.push(vec3(0.0, s, 0.0));
        dirs.push(vec3(0.0, 0.0, s));
    }
    // 12 edge diagonals
    for &a in &[-1.0_f32, 1.0] {
        for &b in &[-1.0_f32, 1.0] {
            dirs.push(vec3(a, b, 0.0).normalize());
            dirs.push(vec3(a, 0.0, b).normalize());
            dirs.push(vec3(0.0, a, b).normalize());
        }
    }
    // 8 octant corners
    for &x in &[-1.0_f32, 1.0] {
        for &y in &[-1.0_f32, 1.0] {
            for &z in &[-1.0_f32, 1.0] {
                dirs.push(vec3(x, y, z).normalize());
            }
        }
    }
    // 36 azimuth / elevation directions for smooth bumper, fender and roof curvature
    for &elev_deg in &[-32.0_f32, 0.0, 32.0] {
        let elev = elev_deg.to_radians();
        let (se, ce) = elev.sin_cos();
        for i in 0..12 {
            let az = (i as f32) * (std::f32::consts::TAU / 12.0) + 15.0_f32.to_radians();
            let (sa, ca) = az.sin_cos();
            dirs.push(vec3(ce * sa, se, ce * ca).normalize());
        }
    }
    dirs
}

fn reduce_by_support(points: &[Vec3]) -> Vec<Vec3> {
    let mut min_p = Vec3::splat(f32::INFINITY);
    let mut max_p = Vec3::splat(f32::NEG_INFINITY);
    let mut ext = [0usize; 6];
    for (i, &p) in points.iter().enumerate() {
        min_p = min_p.min(p);
        max_p = max_p.max(p);
        if p.x < points[ext[0]].x {
            ext[0] = i;
        }
        if p.x > points[ext[1]].x {
            ext[1] = i;
        }
        if p.y < points[ext[2]].y {
            ext[2] = i;
        }
        if p.y > points[ext[3]].y {
            ext[3] = i;
        }
        if p.z < points[ext[4]].z {
            ext[4] = i;
        }
        if p.z > points[ext[5]].z {
            ext[5] = i;
        }
    }
    let center = (min_p + max_p) * 0.5;
    let mut out: Vec<Vec3> = Vec::with_capacity(64);
    // Pin the 6 exact AABB extreme vertices first so width/length/height never shrink or swell.
    for &idx in &ext {
        let p = points[idx];
        if out.iter().all(|&q| q.distance_squared(p) > 1e-8) {
            out.push(p);
        }
    }
    let dedup_sq = HULL_SUPPORT_DEDUP_EPS * HULL_SUPPORT_DEDUP_EPS;
    for dir in support_directions() {
        let mut best_idx = 0usize;
        let mut best_dot = f32::NEG_INFINITY;
        for (i, &p) in points.iter().enumerate() {
            let d = (p - center).dot(dir);
            if d > best_dot {
                best_dot = d;
                best_idx = i;
            }
        }
        let p = points[best_idx];
        if out.iter().all(|&q| q.distance_squared(p) > dedup_sq) {
            out.push(p);
        }
    }
    out
}

fn build_hull_f64(points_f32: &[Vec3]) -> Option<ConvexHull> {
    let pts: Vec<DVec3> = points_f32.iter().map(|&p| p.as_dvec3()).collect();
    let n = pts.len();
    if n < 3 {
        return None;
    }

    // 1. Find most extreme pair (i0, i1)
    let mut i0 = 0usize;
    for i in 1..n {
        if pts[i].x < pts[i0].x
            || (pts[i].x == pts[i0].x && pts[i].y < pts[i0].y)
            || (pts[i].x == pts[i0].x && pts[i].y == pts[i0].y && pts[i].z < pts[i0].z)
        {
            i0 = i;
        }
    }
    let mut i1 = i0;
    let mut max_d2 = -1.0_f64;
    for (i, &p) in pts.iter().enumerate() {
        let d2 = (p - pts[i0]).length_squared();
        if d2 > max_d2 {
            max_d2 = d2;
            i1 = i;
        }
    }
    if max_d2 < HULL_DEGENERATE_EPS * HULL_DEGENERATE_EPS {
        return None;
    }

    // 2. Find i2 farthest from line (i0, i1)
    let line_dir = (pts[i1] - pts[i0]).normalize();
    let mut i2 = i0;
    let mut max_line_d2 = -1.0_f64;
    for (i, &p) in pts.iter().enumerate() {
        let v = p - pts[i0];
        let perp = v - line_dir * v.dot(line_dir);
        let d2 = perp.length_squared();
        if d2 > max_line_d2 {
            max_line_d2 = d2;
            i2 = i;
        }
    }
    if max_line_d2 < HULL_DEGENERATE_EPS * HULL_DEGENERATE_EPS {
        return None;
    }

    // 3. Find i3 farthest from plane (i0, i1, i2)
    let plane_normal = (pts[i1] - pts[i0]).cross(pts[i2] - pts[i0]).normalize();
    let mut i3 = i0;
    let mut max_plane_d = -1.0_f64;
    for (i, &p) in pts.iter().enumerate() {
        let d = (p - pts[i0]).dot(plane_normal).abs();
        if d > max_plane_d {
            max_plane_d = d;
            i3 = i;
        }
    }

    // Degenerate 2D planar hull: extrude 2 mm toward the origin to keep the outer face exact.
    if max_plane_d < HULL_DEGENERATE_EPS {
        return build_planar_prism(&pts, pts[i0], plane_normal);
    }

    let center = (pts[i0] + pts[i1] + pts[i2] + pts[i3]) * 0.25;
    let scale = max_d2.sqrt().max(1.0);
    let vis_eps = 1e-7 * scale;

    let make_face = |a: usize, b: usize, c: usize| -> Option<([usize; 3], DVec3, f64)> {
        let mut nrm = (pts[b] - pts[a]).cross(pts[c] - pts[a]);
        let len = nrm.length();
        if len < 1e-12 {
            return None;
        }
        nrm /= len;
        let (tri, nrm) = if nrm.dot(center - pts[a]) > 0.0 {
            ([a, c, b], -nrm)
        } else {
            ([a, b, c], nrm)
        };
        let off = nrm.dot(pts[tri[0]]);
        Some((tri, nrm, off))
    };

    let mut faces: Vec<([usize; 3], DVec3, f64)> = Vec::new();
    for (a, b, c) in [
        (i0, i1, i2),
        (i0, i2, i3),
        (i0, i3, i1),
        (i1, i3, i2),
    ] {
        faces.push(make_face(a, b, c)?);
    }

    for (pi, &p) in pts.iter().enumerate() {
        if pi == i0 || pi == i1 || pi == i2 || pi == i3 {
            continue;
        }
        let visible: Vec<bool> = faces
            .iter()
            .map(|&(_, nrm, off)| nrm.dot(p) - off > vis_eps)
            .collect();
        if !visible.iter().any(|&v| v) {
            continue;
        }
        let mut vis_edges: HashSet<(usize, usize)> = HashSet::new();
        for (fi, &is_vis) in visible.iter().enumerate() {
            if is_vis {
                let [a, b, c] = faces[fi].0;
                vis_edges.insert((a, b));
                vis_edges.insert((b, c));
                vis_edges.insert((c, a));
            }
        }
        let mut horizon: Vec<(usize, usize)> = Vec::new();
        for &(u, v) in &vis_edges {
            if !vis_edges.contains(&(v, u)) {
                horizon.push((u, v));
            }
        }
        if horizon.len() < 3 {
            continue;
        }
        // Validate closed manifold horizon loop before modifying faces.
        let mut out_deg: HashMap<usize, usize> = HashMap::new();
        let mut in_deg: HashMap<usize, usize> = HashMap::new();
        for &(u, v) in &horizon {
            *out_deg.entry(u).or_default() += 1;
            *in_deg.entry(v).or_default() += 1;
        }
        let valid_loop = out_deg.len() == horizon.len()
            && out_deg.values().all(|&c| c == 1)
            && in_deg.len() == horizon.len()
            && in_deg.values().all(|&c| c == 1);
        if !valid_loop {
            continue;
        }
        let mut new_faces = Vec::with_capacity(horizon.len());
        let mut ok = true;
        for &(u, v) in &horizon {
            if let Some(f) = make_face(u, v, pi) {
                new_faces.push(f);
            } else {
                ok = false;
                break;
            }
        }
        if !ok {
            continue;
        }
        let mut kept: Vec<([usize; 3], DVec3, f64)> = Vec::with_capacity(faces.len());
        for (fi, f) in faces.into_iter().enumerate() {
            if !visible[fi] {
                kept.push(f);
            }
        }
        kept.extend(new_faces);
        faces = kept;
    }

    merge_coplanar_and_compact(&pts, &faces)
}

fn build_planar_prism(pts: &[DVec3], p0: DVec3, raw_normal: DVec3) -> Option<ConvexHull> {
    let ref_axis = if raw_normal.x.abs() < 0.8 {
        DVec3::X
    } else {
        DVec3::Y
    };
    let u = raw_normal.cross(ref_axis).normalize();
    let v = raw_normal.cross(u).normalize();
    let proj: Vec<[f64; 2]> = pts
        .iter()
        .map(|&p| {
            let d = p - p0;
            [d.dot(u), d.dot(v)]
        })
        .collect();
    let hull_2d = convex_hull_2d_f64(&proj);
    if hull_2d.len() < 3 {
        return None;
    }
    let dist_origin = raw_normal.dot(p0);
    let thickness = 0.002_f64;
    let (front_off, back_off) = if dist_origin.abs() > 1e-4 {
        let inward = -raw_normal * dist_origin.signum();
        (DVec3::ZERO, inward * thickness)
    } else {
        (raw_normal * (0.5 * thickness), -raw_normal * (0.5 * thickness))
    };
    let m = hull_2d.len();
    let mut vertices = Vec::with_capacity(m * 2);
    for &[x, y] in &hull_2d {
        let p = p0 + u * x + v * y + front_off;
        vertices.push(p.as_vec3());
    }
    for &[x, y] in &hull_2d {
        let p = p0 + u * x + v * y + back_off;
        vertices.push(p.as_vec3());
    }
    let centroid = vertices.iter().copied().sum::<Vec3>() / vertices.len() as f32;
    let mut faces = Vec::with_capacity(m + 2);
    let make_poly = |mut idx: Vec<u16>| -> Option<ConvexFace> {
        let a = vertices[idx[0] as usize];
        let b = vertices[idx[1] as usize];
        let c = vertices[idx[2] as usize];
        let mut n = (b - a).cross(c - a).normalize_or_zero();
        if n == Vec3::ZERO {
            return None;
        }
        if n.dot(centroid - a) > 0.0 {
            n = -n;
            idx.reverse();
        }
        let off = n.dot(a);
        Some(ConvexFace {
            normal: n,
            offset: off,
            vertices: idx,
        })
    };
    faces.push(make_poly((0..m as u16).collect())?);
    faces.push(make_poly((m as u16..(2 * m) as u16).rev().collect())?);
    for i in 0..m {
        let j = (i + 1) % m;
        faces.push(make_poly(vec![
            i as u16,
            (m + i) as u16,
            (m + j) as u16,
            j as u16,
        ])?);
    }
    ConvexHull::from_faces_and_vertices(vertices, faces)
}

fn convex_hull_2d_f64(points: &[[f64; 2]]) -> Vec<[f64; 2]> {
    let mut pts = points.to_vec();
    pts.sort_unstable_by(|a, b| a[0].total_cmp(&b[0]).then_with(|| a[1].total_cmp(&b[1])));
    pts.dedup_by(|a, b| (a[0] - b[0]).abs() < 1e-7 && (a[1] - b[1]).abs() < 1e-7);
    if pts.len() <= 2 {
        return pts;
    }
    let cross = |o: [f64; 2], a: [f64; 2], b: [f64; 2]| {
        (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    };
    let mut lower = Vec::with_capacity(pts.len());
    for &p in &pts {
        while lower.len() >= 2 && cross(lower[lower.len() - 2], lower[lower.len() - 1], p) <= 1e-10
        {
            lower.pop();
        }
        lower.push(p);
    }
    let mut upper = Vec::with_capacity(pts.len());
    for &p in pts.iter().rev() {
        while upper.len() >= 2 && cross(upper[upper.len() - 2], upper[upper.len() - 1], p) <= 1e-10
        {
            upper.pop();
        }
        upper.push(p);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

fn merge_coplanar_and_compact(
    pts: &[DVec3],
    tri_faces: &[([usize; 3], DVec3, f64)],
) -> Option<ConvexHull> {
    let mut groups: Vec<(DVec3, f64, Vec<usize>)> = Vec::new();
    for &(tri, nrm, off) in tri_faces {
        if let Some(g) = groups
            .iter_mut()
            .find(|(gn, go, _)| gn.dot(nrm) > COPLANAR_NORMAL_COS && (*go - off).abs() < COPLANAR_DIST_EPS)
        {
            for v in tri {
                if !g.2.contains(&v) {
                    g.2.push(v);
                }
            }
        } else {
            groups.push((nrm, off, vec![tri[0], tri[1], tri[2]]));
        }
    }

    let mut remap: HashMap<usize, u16> = HashMap::new();
    let mut vertices: Vec<Vec3> = Vec::new();
    let mut out_faces: Vec<ConvexFace> = Vec::with_capacity(groups.len());

    for (nrm, off, group_verts) in groups {
        if group_verts.len() < 3 {
            continue;
        }
        let nrm = nrm.normalize();
        let ref_axis = if nrm.x.abs() < 0.8 {
            DVec3::X
        } else {
            DVec3::Y
        };
        let u = nrm.cross(ref_axis).normalize();
        let v = nrm.cross(u).normalize();
        let mut center = DVec3::ZERO;
        for &vi in &group_verts {
            center += pts[vi];
        }
        center /= group_verts.len() as f64;
        let mut ordered: Vec<(f64, usize)> = group_verts
            .iter()
            .map(|&vi| {
                let d = pts[vi] - center;
                (d.dot(v).atan2(d.dot(u)), vi)
            })
            .collect();
        ordered.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));

        // Remove collinear interior vertices on coplanar polygon edges.
        let mut ring: Vec<usize> = ordered.into_iter().map(|(_, vi)| vi).collect();
        let mut changed = true;
        while changed && ring.len() > 3 {
            changed = false;
            let len = ring.len();
            for i in 0..len {
                let prev = pts[ring[(i + len - 1) % len]];
                let curr = pts[ring[i]];
                let next = pts[ring[(i + 1) % len]];
                let d1 = curr - prev;
                let d2 = next - curr;
                let cross2d = (d1.dot(u) * d2.dot(v) - d1.dot(v) * d2.dot(u)).abs();
                if cross2d < 1e-6 * d1.length() * d2.length().max(1e-9) {
                    ring.remove(i);
                    changed = true;
                    break;
                }
            }
        }
        if ring.len() < 3 {
            continue;
        }
        // Check winding matches outward normal.
        let e0 = pts[ring[1]] - pts[ring[0]];
        let e1 = pts[ring[2]] - pts[ring[0]];
        if e0.cross(e1).dot(nrm) < 0.0 {
            ring.reverse();
        }
        let mut face_indices = Vec::with_capacity(ring.len());
        for vi in ring {
            let new_idx = *remap.entry(vi).or_insert_with(|| {
                let idx = vertices.len() as u16;
                vertices.push(pts[vi].as_vec3());
                idx
            });
            face_indices.push(new_idx);
        }
        out_faces.push(ConvexFace {
            normal: nrm.as_vec3(),
            offset: off as f32,
            vertices: face_indices,
        });
    }

    ConvexHull::from_faces_and_vertices(vertices, out_faces)
}

// ---------------------------------------------------------------------------
// 2D XZ convex hull helper with per-vertex [y_lo, y_hi] intervals
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug)]
struct XzVert {
    p: Vec2,
    y_lo: f32,
    y_hi: f32,
}

fn convex_hull_xz_with_y(raw: &[(Vec2, f32)]) -> Vec<XzVert> {
    if raw.is_empty() {
        return Vec::new();
    }
    let mut items: Vec<XzVert> = Vec::with_capacity(raw.len());
    for &(p, y) in raw {
        if let Some(existing) = items.iter_mut().find(|v| v.p.distance_squared(p) < 1e-8) {
            existing.y_lo = existing.y_lo.min(y);
            existing.y_hi = existing.y_hi.max(y);
        } else {
            items.push(XzVert {
                p,
                y_lo: y,
                y_hi: y,
            });
        }
    }
    if items.len() <= 2 {
        return items;
    }
    items.sort_unstable_by(|a, b| a.p.x.total_cmp(&b.p.x).then_with(|| a.p.y.total_cmp(&b.p.y)));
    let cross = |o: Vec2, a: Vec2, b: Vec2| (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
    // Standard Andrew monotone chain produces CCW order in (x, z) plane.
    let mut lower: Vec<XzVert> = Vec::with_capacity(items.len());
    for v in &items {
        while lower.len() >= 2
            && cross(lower[lower.len() - 2].p, lower[lower.len() - 1].p, v.p) <= 1e-6
        {
            lower.pop();
        }
        lower.push(*v);
    }
    let mut upper: Vec<XzVert> = Vec::with_capacity(items.len());
    for v in items.iter().rev() {
        while upper.len() >= 2
            && cross(upper[upper.len() - 2].p, upper[upper.len() - 1].p, v.p) <= 1e-6
        {
            upper.pop();
        }
        upper.push(*v);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

/// Outward 2D normal of a CCW polygon edge `a -> b` in the (x, z) plane.
fn ccw_edge_outward_normal(a: Vec2, b: Vec2) -> Vec2 {
    let e = b - a;
    vec2(e.y, -e.x).normalize_or_zero()
}

fn clipped_hull_xz(
    hull: &ConvexHull,
    rel_pos: Vec3,
    rot: Quat,
    y_min: f32,
    y_max: f32,
) -> Option<(Vec<XzVert>, f32, f32)> {
    let mut world_verts = Vec::with_capacity(hull.vertices.len());
    let mut h_min_y = f32::INFINITY;
    let mut h_max_y = f32::NEG_INFINITY;
    for &v in &hull.vertices {
        let w = rel_pos + rot * v;
        h_min_y = h_min_y.min(w.y);
        h_max_y = h_max_y.max(w.y);
        world_verts.push(w);
    }
    if h_max_y < y_min || h_min_y > y_max {
        return None;
    }
    let mut raw: Vec<(Vec2, f32)> = Vec::with_capacity(world_verts.len() + 8);
    if h_min_y >= y_min && h_max_y <= y_max {
        for &w in &world_verts {
            raw.push((vec2(w.x, w.z), w.y));
        }
    } else {
        for &w in &world_verts {
            if w.y >= y_min && w.y <= y_max {
                raw.push((vec2(w.x, w.z), w.y));
            }
        }
        for edge in &hull.edges {
            let a = world_verts[edge.a as usize];
            let b = world_verts[edge.b as usize];
            let dy = b.y - a.y;
            if dy.abs() <= 1e-6 {
                continue;
            }
            for &plane_y in &[y_min, y_max] {
                if (a.y < plane_y && b.y > plane_y) || (b.y < plane_y && a.y > plane_y) {
                    let t = ((plane_y - a.y) / dy).clamp(0.0, 1.0);
                    let p = a.lerp(b, t);
                    raw.push((vec2(p.x, p.z), plane_y));
                }
            }
        }
    }
    if raw.is_empty() {
        return None;
    }
    let poly = convex_hull_xz_with_y(&raw);
    (!poly.is_empty()).then_some((poly, h_min_y, h_max_y))
}

fn origin_vs_xz_polygon(poly: &[XzVert]) -> (bool, Vec2, Vec2, f32, f32, f32) {
    // Returns (inside, closest_point, outward_normal_pushing_poly_away_from_origin, dist_signed, y_lo, y_hi)
    let m = poly.len();
    if m == 1 {
        let p = poly[0].p;
        let dist = p.length();
        let n = if dist > 1e-6 { p / dist } else { Vec2::X };
        return (false, p, n, dist, poly[0].y_lo, poly[0].y_hi);
    }
    if m == 2 {
        let e = poly[1].p - poly[0].p;
        let len_sq = e.length_squared();
        let t = if len_sq > 1e-8 {
            (-poly[0].p.dot(e) / len_sq).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let cp = poly[0].p + e * t;
        let dist = cp.length();
        let n = if dist > 1e-6 {
            cp / dist
        } else {
            ccw_edge_outward_normal(poly[0].p, poly[1].p)
        };
        let y_lo = poly[0].y_lo.lerp(poly[1].y_lo, t);
        let y_hi = poly[0].y_hi.lerp(poly[1].y_hi, t);
        return (false, cp, n, dist, y_lo, y_hi);
    }

    // Check if origin (0,0) is strictly inside or on boundary of CCW polygon.
    let mut inside = true;
    let mut min_edge_dist = f32::INFINITY;
    let mut best_edge_normal = Vec2::X;
    let mut best_edge_point = Vec2::ZERO;
    let mut best_edge_y = (poly[0].y_lo, poly[0].y_hi);
    for i in 0..m {
        let a = poly[i];
        let b = poly[(i + 1) % m];
        let en = ccw_edge_outward_normal(a.p, b.p);
        let d = en.dot(a.p); // >= 0 when origin is inside
        if d < -1e-6 {
            inside = false;
        }
        if d < min_edge_dist {
            min_edge_dist = d;
            best_edge_normal = en;
            let ep = en * d;
            let seg = b.p - a.p;
            let t = if seg.length_squared() > 1e-8 {
                ((ep - a.p).dot(seg) / seg.length_squared()).clamp(0.0, 1.0)
            } else {
                0.0
            };
            best_edge_point = ep;
            best_edge_y = (a.y_lo.lerp(b.y_lo, t), a.y_hi.lerp(b.y_hi, t));
        }
    }
    if inside {
        // Push polygon OUT along -best_edge_normal so the nearest edge exits past the cylinder.
        return (
            true,
            best_edge_point,
            -best_edge_normal,
            -min_edge_dist.max(0.0),
            best_edge_y.0,
            best_edge_y.1,
        );
    }

    // Outside: find closest point on polygon boundary.
    let mut best_d2 = f32::INFINITY;
    let mut best_cp = poly[0].p;
    let mut best_y = (poly[0].y_lo, poly[0].y_hi);
    for i in 0..m {
        let a = poly[i];
        let b = poly[(i + 1) % m];
        let e = b.p - a.p;
        let len_sq = e.length_squared();
        let t = if len_sq > 1e-8 {
            (-a.p.dot(e) / len_sq).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let cp = a.p + e * t;
        let d2 = cp.length_squared();
        if d2 < best_d2 {
            best_d2 = d2;
            best_cp = cp;
            best_y = (a.y_lo.lerp(b.y_lo, t), a.y_hi.lerp(b.y_hi, t));
        }
    }
    let dist = best_d2.sqrt();
    let n = if dist > 1e-6 {
        best_cp / dist
    } else {
        -best_edge_normal
    };
    (false, best_cp, n, dist, best_y.0, best_y.1)
}

pub(super) fn convex_vs_cylinder_contacts(
    hull: &ConvexHull,
    pos: Vec3,
    rot: Quat,
    cyl: SolidCylinder,
    out: &mut Vec<ContactManifoldPoint>,
) {
    let origin = cyl.base;
    let rel_pos = pos - origin;
    let y_min = 0.0_f32;
    let y_max = cyl.top_y - origin.y;
    let r = cyl.radius;

    // Fast radial-sphere reject in XZ and Y.
    let br = hull.bounding_radius + r;
    if rel_pos.x * rel_pos.x + rel_pos.z * rel_pos.z > br * br
        || rel_pos.y + hull.bounding_radius < y_min
        || rel_pos.y - hull.bounding_radius > y_max
    {
        return;
    }
    let Some((poly, h_min_y, h_max_y)) = clipped_hull_xz(hull, rel_pos, rot, y_min, y_max) else {
        return;
    };
    let (inside, cp, radial_n2, signed_dist, y_lo, y_hi) = origin_vs_xz_polygon(&poly);
    let radial_depth = r - signed_dist;
    if !inside && radial_depth <= 0.0 {
        return;
    }
    let radial_normal = vec3(radial_n2.x, 0.0, radial_n2.y);
    let depth_up = y_max - h_min_y;
    let depth_down = h_max_y - y_min;
    if depth_up < radial_depth && depth_up < depth_down {
        out.push(ContactManifoldPoint {
            point: origin + vec3(cp.x, y_max, cp.y),
            normal: Vec3::Y,
            depth: depth_up.max(0.0),
        });
        return;
    }
    if depth_down < radial_depth {
        out.push(ContactManifoldPoint {
            point: origin + vec3(cp.x, y_min, cp.y),
            normal: Vec3::NEG_Y,
            depth: depth_down.max(0.0),
        });
        return;
    }

    let contact_xz = radial_n2 * r;
    let lo = y_lo.clamp(y_min, y_max);
    let hi = y_hi.clamp(lo, y_max);
    if hi - lo > 0.15 {
        let span = hi - lo;
        for f in [0.2_f32, 0.8_f32] {
            out.push(ContactManifoldPoint {
                point: origin + vec3(contact_xz.x, lo + span * f, contact_xz.y),
                normal: radial_normal,
                depth: radial_depth,
            });
        }
    } else {
        out.push(ContactManifoldPoint {
            point: origin + vec3(contact_xz.x, 0.5 * (lo + hi), contact_xz.y),
            normal: radial_normal,
            depth: radial_depth,
        });
    }
}

fn sweep_xz_polygon_vs_disk(
    poly: &[XzVert],
    travel_xz: Vec2,
    r: f32,
) -> Option<(f32, Vec2)> {
    // Equivalent to ray O(t) = -t * travel_xz entering Minkowski sum P_xz (+) Disk(r)
    let m = poly.len();
    if m == 0 {
        return None;
    }
    // Check if origin already inside P_xz (+) Disk(r).
    let (inside, _, rn, signed_dist, _, _) = origin_vs_xz_polygon(poly);
    if inside || signed_dist <= r {
        return Some((0.0, rn));
    }
    if travel_xz.length_squared() < 1e-12 {
        return None;
    }
    let dir = -travel_xz;
    let mut best_t = f32::INFINITY;
    let mut best_n = rn;

    // 1. Ray against each edge shifted outward by +r * outward_normal.
    for i in 0..m {
        let a = poly[i].p;
        let b = poly[(i + 1) % m].p;
        let e = b - a;
        let e_len = e.length();
        if e_len < 1e-6 {
            continue;
        }
        let en = if m >= 3 {
            ccw_edge_outward_normal(a, b)
        } else {
            let perp = vec2(e.y, -e.x) / e_len;
            if perp.dot(-a) >= 0.0 { perp } else { -perp }
        };
        let denom = dir.dot(en);
        if denom >= -1e-8 {
            continue;
        }
        let t = (en.dot(a) + r) / denom;
        if (0.0..=1.0).contains(&t) && t < best_t {
            let hit = dir * t;
            let along = (hit - a).dot(e) / (e_len * e_len);
            if (0.0..=1.0).contains(&along) {
                best_t = t;
                // Outward normal pushing poly away from cylinder is -en.
                best_n = -en;
            }
        }
    }

    // 2. Ray against disk of radius r centered at each vertex of P_xz.
    let a_q = dir.length_squared();
    for v in poly {
        let f = -v.p;
        let b_q = 2.0 * f.dot(dir);
        let c_q = f.length_squared() - r * r;
        let disc = b_q * b_q - 4.0 * a_q * c_q;
        if disc < 0.0 {
            continue;
        }
        let sqrt_d = disc.sqrt();
        let t = (-b_q - sqrt_d) / (2.0 * a_q);
        if (0.0..=1.0).contains(&t) && t < best_t {
            let hit = dir * t;
            let n = (v.p - hit).normalize_or_zero();
            if n != Vec2::ZERO {
                best_t = t;
                best_n = n;
            }
        }
    }

    (best_t <= 1.0).then_some((best_t, best_n))
}

pub(super) fn sweep_convex_vs_cylinder(
    hull: &ConvexHull,
    pos: Vec3,
    rot: Quat,
    travel: Vec3,
    cyl: SolidCylinder,
) -> Option<SweepHit> {
    let origin = cyl.base;
    let rel_pos = pos - origin;
    let y_min = 0.0_f32;
    let y_max = cyl.top_y - origin.y;
    let r = cyl.radius;

    // 1. Check immediate overlap at t = 0 (no micro-overlap blind spot).
    let mut initial = Vec::with_capacity(2);
    convex_vs_cylinder_contacts(hull, pos, rot, cyl, &mut initial);
    if let Some(deep) = initial
        .into_iter()
        .max_by(|a, b| a.depth.total_cmp(&b.depth))
    {
        if travel.dot(deep.normal) > 1e-6 {
            return None;
        }
        return Some(SweepHit {
            time: 0.0,
            normal: deep.normal,
            point: deep.point,
        });
    }

    if travel.length_squared() < 1e-12 {
        return None;
    }

    // 2. Compute Y overlap interval [t_y0, t_y1] within [0, 1].
    let mut h_min_y = f32::INFINITY;
    let mut h_max_y = f32::NEG_INFINITY;
    let mut full_raw = Vec::with_capacity(hull.vertices.len());
    for &v in &hull.vertices {
        let w = rel_pos + rot * v;
        h_min_y = h_min_y.min(w.y);
        h_max_y = h_max_y.max(w.y);
        full_raw.push((vec2(w.x, w.z), w.y));
    }
    let (t_y0, t_y1) = if travel.y.abs() < 1e-8 {
        if h_max_y < y_min || h_min_y > y_max {
            return None;
        }
        (0.0_f32, 1.0_f32)
    } else {
        let a0 = (y_min - h_max_y) / travel.y;
        let a1 = (y_max - h_min_y) / travel.y;
        let t0 = a0.min(a1).max(0.0);
        let t1 = a0.max(a1).min(1.0);
        if t0 > t1 {
            return None;
        }
        (t0, t1)
    };

    // Fast XZ sweep on full polygon.
    let poly_full = convex_hull_xz_with_y(&full_raw);
    let (t_xz, n_xz) = sweep_xz_polygon_vs_disk(&poly_full, travel.xz(), r)?;
    let t_start = t_xz.max(t_y0);
    if t_start > t_y1 {
        return None;
    }

    if travel.y.abs() <= 1e-4 && h_min_y >= y_min && h_max_y <= y_max {
        let normal = vec3(n_xz.x, 0.0, n_xz.y);
        let mid_y = (0.5 * (h_min_y + h_max_y)).clamp(y_min, y_max);
        return Some(SweepHit {
            time: t_start,
            normal,
            point: origin + vec3(n_xz.x * r, mid_y, n_xz.y * r),
        });
    }

    // Refine vertical overlap with exact clipped hull when moving vertically or straddling cap.
    let t_test = t_start;
    let p_test = pos + travel * t_test;
    let mut contacts = Vec::with_capacity(2);
    convex_vs_cylinder_contacts(hull, p_test, rot, cyl, &mut contacts);
    if let Some(deep) = contacts
        .into_iter()
        .max_by(|a, b| a.depth.total_cmp(&b.depth))
    {
        return Some(SweepHit {
            time: t_test,
            normal: deep.normal,
            point: deep.point,
        });
    }
    // Check slightly past t_start (within [t_start, t_y1]) using the clipped slice at t_start.
    if let Some((poly_slice, _, _)) =
        clipped_hull_xz(hull, p_test - origin, rot, y_min, y_max)
        && let Some((dt_rem, n2)) =
            sweep_xz_polygon_vs_disk(&poly_slice, travel.xz() * (t_y1 - t_start), r)
    {
        let t_hit = t_start + dt_rem * (t_y1 - t_start);
        if t_hit <= 1.0 {
            let p_hit = pos + travel * t_hit;
            let mid_y = (0.5 * (h_min_y + h_max_y) + travel.y * t_hit).clamp(y_min, y_max);
            let mut refined = Vec::with_capacity(2);
            convex_vs_cylinder_contacts(hull, p_hit, rot, cyl, &mut refined);
            if let Some(deep) = refined
                .into_iter()
                .max_by(|a, b| a.depth.total_cmp(&b.depth))
            {
                return Some(SweepHit {
                    time: t_hit,
                    normal: deep.normal,
                    point: deep.point,
                });
            }
            return Some(SweepHit {
                time: t_hit,
                normal: vec3(n2.x, 0.0, n2.y),
                point: origin + vec3(n2.x * r, mid_y, n2.y * r),
            });
        }
    }
    None
}

/// Analytical sweep of an arbitrary 8-corner oriented bounding box against a solid vertical cylinder.
pub(super) fn obb_corners_vs_cylinder_sweep(
    corners: &[Vec3; 8],
    sweep: Vec3,
    cyl: SolidCylinder,
) -> Option<SweepHit> {
    let origin = cyl.base;
    let y_min = 0.0_f32;
    let y_max = cyl.top_y - origin.y;
    let r = cyl.radius;

    let mut mn_y = f32::INFINITY;
    let mut mx_y = f32::NEG_INFINITY;
    let mut raw = Vec::with_capacity(8);
    for &c in corners {
        let w = c - origin;
        mn_y = mn_y.min(w.y);
        mx_y = mx_y.max(w.y);
        raw.push((vec2(w.x, w.z), w.y));
    }
    let (t_y0, t_y1) = if sweep.y.abs() < 1e-8 {
        if mx_y < y_min || mn_y > y_max {
            return None;
        }
        (0.0_f32, 1.0_f32)
    } else {
        let a0 = (y_min - mx_y) / sweep.y;
        let a1 = (y_max - mn_y) / sweep.y;
        let t0 = a0.min(a1).max(0.0);
        let t1 = a0.max(a1).min(1.0);
        if t0 > t1 {
            return None;
        }
        (t0, t1)
    };
    let poly = convex_hull_xz_with_y(&raw);
    let (t_xz, n2) = sweep_xz_polygon_vs_disk(&poly, sweep.xz(), r)?;
    if t_xz > t_y1 {
        return None;
    }
    let time = t_xz.max(t_y0);
    let normal = vec3(n2.x, 0.0, n2.y);
    let mid_y = (0.5 * (mn_y + mx_y) + sweep.y * time).clamp(y_min, y_max);
    Some(SweepHit {
        time,
        normal,
        point: origin + vec3(n2.x * r, mid_y, n2.y * r),
    })
}

// ---------------------------------------------------------------------------
// Convex Hull vs Fixed Triangle (SAT + Manifold Clipping + Sweep) in car local space
// ---------------------------------------------------------------------------

pub(super) fn convex_vs_triangle_sat(
    hull: &ConvexHull,
    tri_local: [Vec3; 3],
    tri_normal_local: Vec3,
) -> Option<TriangleSatHit> {
    let t_min = tri_local[0].min(tri_local[1]).min(tri_local[2]);
    let t_max = tri_local[0].max(tri_local[1]).max(tri_local[2]);
    if t_max.x < hull.local_min.x
        || t_min.x > hull.local_max.x
        || t_max.y < hull.local_min.y
        || t_min.y > hull.local_max.y
        || t_max.z < hull.local_min.z
        || t_min.z > hull.local_max.z
    {
        return None;
    }

    let origin = tri_local[0];
    let tri_edges = [
        tri_local[1] - tri_local[0],
        tri_local[2] - tri_local[1],
        tri_local[0] - tri_local[2],
    ];
    let q = tri_local[1] - origin;
    let r = tri_local[2] - origin;

    let mut best_score = f32::INFINITY;
    let mut best_depth = f32::INFINITY;
    let mut best_normal = Vec3::ZERO;
    let mut face_depth = 0.0_f32;
    let mut face_normal_local = tri_normal_local;

    let mut test_axis = |axis: Vec3, is_tri_face: bool, is_edge_cross: bool| -> bool {
        let len_sq = axis.length_squared();
        if len_sq <= AXIS_EPS_F32 {
            return true;
        }
        let axis = axis / len_sq.sqrt();
        let mut h_min = f32::INFINITY;
        let mut h_max = f32::NEG_INFINITY;
        for &v in &hull.vertices {
            let p = axis.dot(v - origin);
            h_min = h_min.min(p);
            h_max = h_max.max(p);
        }
        let pq = axis.dot(q);
        let pr = axis.dot(r);
        let f_min = 0.0_f32.min(pq).min(pr);
        let f_max = 0.0_f32.max(pq).max(pr);
        let push_pos = f_max - h_min;
        let push_neg = h_max - f_min;
        if push_pos <= 0.0 || push_neg <= 0.0 {
            return false;
        }
        let (dir, depth) = if push_pos <= push_neg {
            (axis, push_pos)
        } else {
            (-axis, push_neg)
        };
        if is_tri_face {
            face_depth = depth;
            face_normal_local = dir;
        }
        // Slight bias prefers stable face normals over grazing edge cross axes.
        let score = if is_edge_cross {
            depth * 1.005 + 1e-4
        } else {
            depth
        };
        if score < best_score {
            best_score = score;
            best_depth = depth;
            best_normal = dir;
        }
        true
    };

    if !test_axis(tri_normal_local, true, false) {
        return None;
    }
    for &n in &hull.unique_face_normals {
        if !test_axis(n, false, false) {
            return None;
        }
    }
    for &eh in &hull.unique_edge_dirs {
        for &et in &tri_edges {
            if !test_axis(eh.cross(et), false, true) {
                return None;
            }
        }
    }
    if best_depth.is_finite() {
        Some(TriangleSatHit {
            normal_local: best_normal,
            depth: best_depth,
            face_normal_local,
            face_depth,
        })
    } else {
        None
    }
}

fn clip_polygon_against_plane(poly: &[Vec3], plane_pt: Vec3, inward_normal: Vec3) -> Vec<Vec3> {
    if poly.is_empty() {
        return Vec::new();
    }
    let mut out = Vec::with_capacity(poly.len() + 1);
    let mut prev = poly[poly.len() - 1];
    let mut prev_d = (prev - plane_pt).dot(inward_normal);
    for &curr in poly {
        let curr_d = (curr - plane_pt).dot(inward_normal);
        let prev_in = prev_d >= -1e-5;
        let curr_in = curr_d >= -1e-5;
        if curr_in != prev_in {
            let denom = prev_d - curr_d;
            if denom.abs() > 1e-8 {
                let t = (prev_d / denom).clamp(0.0, 1.0);
                out.push(prev.lerp(curr, t));
            }
        }
        if curr_in {
            out.push(curr);
        }
        prev = curr;
        prev_d = curr_d;
    }
    out
}

fn closest_point_on_segment(p: Vec3, a: Vec3, b: Vec3) -> Vec3 {
    let ab = b - a;
    let len_sq = ab.length_squared();
    if len_sq <= 1e-10 {
        return a;
    }
    let t = ((p - a).dot(ab) / len_sq).clamp(0.0, 1.0);
    a + ab * t
}

fn closest_segment_pair(a0: Vec3, a1: Vec3, b0: Vec3, b1: Vec3) -> (Vec3, Vec3) {
    let d1 = a1 - a0;
    let d2 = b1 - b0;
    let r = a0 - b0;
    let a = d1.dot(d1);
    let e = d2.dot(d2);
    let f = d2.dot(r);
    if a <= 1e-10 && e <= 1e-10 {
        return (a0, b0);
    }
    let (s, t) = if a <= 1e-10 {
        (0.0, (f / e).clamp(0.0, 1.0))
    } else {
        let c = d1.dot(r);
        if e <= 1e-10 {
            ((-c / a).clamp(0.0, 1.0), 0.0)
        } else {
            let b = d1.dot(d2);
            let denom = a * e - b * b;
            let mut s = if denom.abs() > 1e-10 {
                ((b * f - c * e) / denom).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let mut t = (b * s + f) / e;
            if t < 0.0 {
                t = 0.0;
                s = (-c / a).clamp(0.0, 1.0);
            } else if t > 1.0 {
                t = 1.0;
                s = ((b - c) / a).clamp(0.0, 1.0);
            }
            (s, t)
        }
    };
    (a0 + d1 * s, b0 + d2 * t)
}

pub(super) fn convex_vs_triangle_manifold(
    hull: &ConvexHull,
    tri_local: [Vec3; 3],
    tri_normal_local: Vec3,
    normal_local: Vec3,
    depth: f32,
    out_local: &mut Vec<ContactManifoldPoint>,
) {
    // Select hull face most opposing the separating normal pushing the hull out.
    let Some(hull_face) = hull
        .faces
        .iter()
        .min_by(|a, b| a.normal.dot(normal_local).total_cmp(&b.normal.dot(normal_local)))
    else {
        return;
    };
    let tri_align = tri_normal_local.dot(normal_local).abs();
    let hull_align = hull_face.normal.dot(normal_local).abs();

    let mut candidates: Vec<ContactManifoldPoint> = Vec::with_capacity(8);

    if tri_align >= hull_align {
        // Reference = triangle, incident = hull face.
        let mut poly: Vec<Vec3> = hull_face
            .vertices
            .iter()
            .map(|&i| hull.vertices[i as usize])
            .collect();
        let tri_n = if tri_normal_local.dot(normal_local) >= 0.0 {
            tri_normal_local
        } else {
            -tri_normal_local
        };
        let tri_center = (tri_local[0] + tri_local[1] + tri_local[2]) / 3.0;
        for i in 0..3 {
            let a = tri_local[i];
            let b = tri_local[(i + 1) % 3];
            let edge = b - a;
            let mut inward = tri_n.cross(edge).normalize_or_zero();
            if inward == Vec3::ZERO {
                continue;
            }
            if inward.dot(tri_center - a) < 0.0 {
                inward = -inward;
            }
            poly = clip_polygon_against_plane(&poly, a, inward);
            if poly.is_empty() {
                break;
            }
        }
        for p in poly {
            let signed_dist = (p - tri_local[0]).dot(normal_local);
            let d = -signed_dist;
            if d > -0.005 {
                let contact_pt = p - normal_local * signed_dist;
                candidates.push(ContactManifoldPoint {
                    point: contact_pt,
                    normal: normal_local,
                    depth: d.max(0.0).min(depth + 0.02),
                });
            }
        }
    } else {
        // Reference = hull face, incident = triangle (naturally handles belly-on-guardrail top!).
        let mut poly = vec![tri_local[0], tri_local[1], tri_local[2]];
        let face_verts: Vec<Vec3> = hull_face
            .vertices
            .iter()
            .map(|&i| hull.vertices[i as usize])
            .collect();
        let m = face_verts.len();
        let face_center = face_verts.iter().copied().sum::<Vec3>() / m as f32;
        for i in 0..m {
            let a = face_verts[i];
            let b = face_verts[(i + 1) % m];
            let edge = b - a;
            let mut inward = hull_face.normal.cross(edge).normalize_or_zero();
            if inward == Vec3::ZERO {
                continue;
            }
            if inward.dot(face_center - a) < 0.0 {
                inward = -inward;
            }
            poly = clip_polygon_against_plane(&poly, a, inward);
            if poly.is_empty() {
                break;
            }
        }
        for p in poly {
            let signed_dist = (p - face_verts[0]).dot(hull_face.normal);
            let d = -signed_dist;
            if d > -0.005 {
                candidates.push(ContactManifoldPoint {
                    point: p,
                    normal: normal_local,
                    depth: d.max(0.0).min(depth + 0.02),
                });
            }
        }
    }

    if candidates.is_empty() {
        // Fallback: closest edge-edge or vertex-edge pair between hull face and triangle.
        let mut best_d2 = f32::INFINITY;
        let mut best_pt = tri_local[0];
        let fv: Vec<Vec3> = hull_face
            .vertices
            .iter()
            .map(|&i| hull.vertices[i as usize])
            .collect();
        let fm = fv.len();
        for i in 0..fm {
            let a0 = fv[i];
            let a1 = fv[(i + 1) % fm];
            for j in 0..3 {
                let b0 = tri_local[j];
                let b1 = tri_local[(j + 1) % 3];
                let (pa, pb) = closest_segment_pair(a0, a1, b0, b1);
                let d2 = pa.distance_squared(pb);
                if d2 < best_d2 {
                    best_d2 = d2;
                    best_pt = pb;
                }
            }
        }
        for &p in &tri_local {
            for i in 0..fm {
                let q = closest_point_on_segment(p, fv[i], fv[(i + 1) % fm]);
                let d2 = p.distance_squared(q);
                if d2 < best_d2 {
                    best_d2 = d2;
                    best_pt = p;
                }
            }
        }
        candidates.push(ContactManifoldPoint {
            point: best_pt,
            normal: normal_local,
            depth,
        });
    }

    // Reduce to at most 4 well-spread points per triangle.
    if candidates.len() <= 4 {
        out_local.extend(candidates);
        return;
    }
    candidates.sort_unstable_by(|a, b| b.depth.total_cmp(&a.depth));
    let mut picked: Vec<ContactManifoldPoint> = Vec::with_capacity(4);
    picked.push(candidates[0]);
    while picked.len() < 4 {
        let next = candidates
            .iter()
            .copied()
            .max_by(|a, b| {
                let da = picked
                    .iter()
                    .map(|p| p.point.distance_squared(a.point))
                    .fold(f32::INFINITY, f32::min);
                let db = picked
                    .iter()
                    .map(|p| p.point.distance_squared(b.point))
                    .fold(f32::INFINITY, f32::min);
                da.total_cmp(&db)
            });
        if let Some(pt) = next {
            picked.push(pt);
        } else {
            break;
        }
    }
    out_local.extend(picked);
}

pub(super) fn sweep_convex_vs_triangle(
    hull: &ConvexHull,
    tri_local: [Vec3; 3],
    tri_normal_local: Vec3,
    travel_local: Vec3,
) -> Option<SweepHit> {
    let origin = tri_local[0];
    let q = tri_local[1] - origin;
    let r = tri_local[2] - origin;
    let tri_edges = [
        tri_local[1] - tri_local[0],
        tri_local[2] - tri_local[1],
        tri_local[0] - tri_local[2],
    ];

    let mut entry = f32::NEG_INFINITY;
    let mut exit = 1.0_f32;
    let mut normal = Vec3::ZERO;

    let mut limit = |axis: Vec3| -> bool {
        let len_sq = axis.length_squared();
        if len_sq <= AXIS_EPS_F32 {
            return true;
        }
        let axis = axis / len_sq.sqrt();
        let mut h_min = f32::INFINITY;
        let mut h_max = f32::NEG_INFINITY;
        for &v in &hull.vertices {
            let p = axis.dot(v - origin);
            h_min = h_min.min(p);
            h_max = h_max.max(p);
        }
        let pq = axis.dot(q);
        let pr = axis.dot(r);
        let f_min = 0.0_f32.min(pq).min(pr);
        let f_max = 0.0_f32.max(pq).max(pr);
        let near = f_min - h_max;
        let far = f_max - h_min;
        let speed = axis.dot(travel_local);
        if speed.abs() < 1e-8 {
            return near <= 1e-6 && far >= -1e-6;
        }
        let t0 = near / speed;
        let t1 = far / speed;
        let enter = t0.min(t1);
        if enter > entry {
            entry = enter;
            normal = -axis * speed.signum();
        }
        exit = exit.min(t0.max(t1));
        entry <= exit + 1e-6 && exit >= 0.0
    };

    if !limit(tri_normal_local) {
        return None;
    }
    for &n in &hull.unique_face_normals {
        if !limit(n) {
            return None;
        }
    }
    for &eh in &hull.unique_edge_dirs {
        for &et in &tri_edges {
            if !limit(eh.cross(et)) {
                return None;
            }
        }
    }

    // No micro-overlap blind spot: if already overlapping at t = 0, use exact SAT MTV.
    if entry < 0.0 {
        let sat = convex_vs_triangle_sat(hull, tri_local, tri_normal_local)?;
        if travel_local.dot(sat.normal_local) > 1e-6 {
            return None;
        }
        let mut pts = Vec::with_capacity(4);
        convex_vs_triangle_manifold(
            hull,
            tri_local,
            tri_normal_local,
            sat.normal_local,
            sat.depth,
            &mut pts,
        );
        let point = pts.first().map_or(origin, |c| c.point);
        return Some(SweepHit {
            time: 0.0,
            normal: sat.normal_local,
            point,
        });
    }

    if entry > 1.0 {
        return None;
    }
    let shifted_tri = tri_local.map(|v| v - travel_local * entry);
    let mut pts = Vec::with_capacity(4);
    convex_vs_triangle_manifold(hull, shifted_tri, tri_normal_local, normal, 0.0, &mut pts);
    let point = pts
        .first()
        .map_or(origin, |c| c.point + travel_local * entry);
    Some(SweepHit {
        time: entry.max(0.0),
        normal,
        point,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn box_tris(half: Vec3, y_min: f32, y_max: f32) -> Vec<[Vec3; 3]> {
        let c = [
            vec3(-half.x, y_min, -half.z),
            vec3(half.x, y_min, -half.z),
            vec3(half.x, y_min, half.z),
            vec3(-half.x, y_min, half.z),
            vec3(-half.x, y_max, -half.z),
            vec3(half.x, y_max, -half.z),
            vec3(half.x, y_max, half.z),
            vec3(-half.x, y_max, half.z),
        ];
        vec![
            [c[0], c[2], c[1]], [c[0], c[3], c[2]], // bottom
            [c[4], c[5], c[6]], [c[4], c[6], c[7]], // top
            [c[1], c[2], c[6]], [c[1], c[6], c[5]], // +X
            [c[0], c[4], c[7]], [c[0], c[7], c[3]], // -X
            [c[2], c[3], c[7]], [c[2], c[7], c[6]], // +Z
            [c[0], c[1], c[5]], [c[0], c[5], c[4]], // -Z
        ]
    }

    #[test]
    fn quickhull_box_satisfies_euler_and_exact_bounds() {
        let tris = box_tris(vec3(0.85, 0.0, 1.9), -0.35, 0.85);
        let hulls = build_car_hulls(&tris);
        assert_eq!(hulls.len(), 1, "rectangular box should stay 1 hull");
        let h = &hulls[0];
        let v = h.vertices.len();
        let e = h.edges.len();
        let f = h.faces.len();
        assert_eq!(v as i32 - e as i32 + f as i32, 2, "Euler formula V-E+F=2 failed: V={v} E={e} F={f}");
        assert_eq!(f, 6, "coplanar triangles should merge into 6 faces");
        assert!((h.local_min - vec3(-0.85, -0.35, -1.9)).length() < 1e-4);
        assert!((h.local_max - vec3(0.85, 0.85, 1.9)).length() < 1e-4);
        for face in &h.faces {
            for &pt in &h.vertices {
                assert!(face.normal.dot(pt) <= face.offset + 1e-4);
            }
        }
    }

    #[test]
    fn vehicle_shaped_mesh_splits_into_two_hulls_without_swelling() {
        let mut tris = box_tris(vec3(0.85, 0.0, 1.95), -0.35, 0.35);
        tris.extend(box_tris(vec3(0.68, 0.0, 0.95), 0.30, 1.05));
        let hulls = build_car_hulls(&tris);
        assert_eq!(hulls.len(), 2, "car shape with narrower cabin should yield 2 convex hulls");
        let global_max_x = hulls.iter().map(|h| h.local_max.x).fold(f32::NEG_INFINITY, f32::max);
        let global_max_y = hulls.iter().map(|h| h.local_max.y).fold(f32::NEG_INFINITY, f32::max);
        assert!((global_max_x - 0.85).abs() < 1e-4);
        assert!((global_max_y - 1.05).abs() < 1e-4);
    }

    #[test]
    fn cylinder_deep_inside_hull_exits_nearest_side_without_inversion() {
        let tris = box_tris(vec3(0.85, 0.0, 1.9), -0.35, 0.85);
        let hull = &build_car_hulls(&tris)[0];

        // Trunk deeply inside +X side (axis 30 cm inside the +0.85 face -> trunk at x = 0.55)
        let cyl_left = SolidCylinder {
            base: vec3(0.55, -1.0, 0.0),
            top_y: 4.0,
            radius: 0.08,
        };
        let mut contacts = Vec::new();
        convex_vs_cylinder_contacts(hull, Vec3::ZERO, Quat::IDENTITY, cyl_left, &mut contacts);
        assert!(!contacts.is_empty());
        for c in &contacts {
            assert!(c.normal.x < -0.99, "trunk inside +X must push hull toward -X: {:?}", c.normal);
            assert!((c.depth - 0.38).abs() < 1e-3, "expected depth 0.30 + 0.08 = 0.38, got {}", c.depth);
        }

        // Continuity across boundary: trunk just outside (+0.90) vs just inside (+0.80)
        for tx in [0.90_f32, 0.85, 0.80, 0.70] {
            let mut cs = Vec::new();
            convex_vs_cylinder_contacts(
                hull,
                Vec3::ZERO,
                Quat::IDENTITY,
                SolidCylinder {
                    base: vec3(tx, -1.0, 0.0),
                    top_y: 4.0,
                    radius: 0.08,
                },
                &mut cs,
            );
            assert!(!cs.is_empty(), "expected contact at tx={tx}");
            assert!(cs[0].normal.x < -0.99, "normal inverted at tx={tx}: {:?}", cs[0].normal);
            let expected_depth = (0.85 - tx) + 0.08;
            assert!((cs[0].depth - expected_depth).abs() < 1e-3);
        }

        // Mirror on -X side (trunk at x = -0.55)
        contacts.clear();
        convex_vs_cylinder_contacts(
            hull,
            Vec3::ZERO,
            Quat::IDENTITY,
            SolidCylinder {
                base: vec3(-0.55, -1.0, 0.0),
                top_y: 4.0,
                radius: 0.08,
            },
            &mut contacts,
        );
        assert!(!contacts.is_empty());
        assert!(contacts[0].normal.x > 0.99, "trunk inside -X must push hull toward +X");
    }
}
