use crate::math::{closest_point_on_segment, Vec2};
use crate::model::{Body, ConvexPart, Shape};

/// A single rigid-body contact point.
/// `normal` points from `body_a` toward `body_b`.
/// `local_a` and `local_b` are contact anchor points in each body's local frame
/// such that at detection time `world(local_a) - world(local_b) == penetration * normal`.
#[derive(Debug, Clone)]
pub struct Contact {
    pub body_a: usize,
    pub body_b: usize,
    pub local_a: Vec2,
    pub local_b: Vec2,
    pub normal: Vec2,
    pub penetration: f64,
    pub slop: f64,
    pub lambda_n: f64,
    pub lambda_t: f64,
    pub static_locked: bool,
}

pub fn detect_contacts(bodies: &[Body]) -> Vec<Contact> {
    let mut contacts = Vec::new();
    let n = bodies.len();
    for i in 0..n {
        if !bodies[i].collidable {
            continue;
        }
        let r_i = bodies[i].shape.bounding_radius();
        for j in (i + 1)..n {
            if !bodies[j].collidable {
                continue;
            }
            if bodies[i].is_static && bodies[j].is_static {
                continue;
            }
            let r_sum = r_i + bodies[j].shape.bounding_radius();
            if (bodies[i].pos - bodies[j].pos).length_sq() > r_sum * r_sum {
                continue;
            }
            collide_pair(i, &bodies[i], j, &bodies[j], &mut contacts);
        }
    }
    contacts
}

fn collide_pair(idx_a: usize, a: &Body, idx_b: usize, b: &Body, out: &mut Vec<Contact>) {
    let start_idx = out.len();
    match (&a.shape, &b.shape) {
        (
            Shape::Circle { radius: ra } | Shape::Pulley { radius: ra } | Shape::Wheel { radius: ra, .. },
            Shape::Circle { radius: rb } | Shape::Pulley { radius: rb } | Shape::Wheel { radius: rb, .. },
        ) => {
            circle_vs_circle(idx_a, a, *ra, idx_b, b, *rb, out);
        }
        (
            Shape::Circle { radius: ra } | Shape::Pulley { radius: ra } | Shape::Wheel { radius: ra, .. },
            _,
        ) => {
            for part_b in b.world_convex_parts() {
                circle_vs_poly(idx_a, a, *ra, idx_b, b, &part_b, out);
            }
        }
        (
            _,
            Shape::Circle { radius: rb } | Shape::Pulley { radius: rb } | Shape::Wheel { radius: rb, .. },
        ) => {
            for part_a in a.world_convex_parts() {
                let start = out.len();
                circle_vs_poly(idx_b, b, *rb, idx_a, a, &part_a, out);
                for c in &mut out[start..] {
                    std::mem::swap(&mut c.body_a, &mut c.body_b);
                    std::mem::swap(&mut c.local_a, &mut c.local_b);
                    c.normal = -c.normal;
                }
            }
        }
        _ => {
            let parts_a = a.world_convex_parts();
            let parts_b = b.world_convex_parts();
            for pa in &parts_a {
                let (min_a, max_a) = poly_aabb(&pa.vertices);
                for pb in &parts_b {
                    if parts_a.len() > 1 || parts_b.len() > 1 {
                        let (min_b, max_b) = poly_aabb(&pb.vertices);
                        if max_a.x < min_b.x - 1e-4
                            || min_a.x > max_b.x + 1e-4
                            || max_a.y < min_b.y - 1e-4
                            || min_a.y > max_b.y + 1e-4
                        {
                            continue;
                        }
                    }
                    poly_vs_poly(idx_a, a, pa, idx_b, b, pb, out);
                }
            }
        }
    }

    // Deduplicate near-identical seam contacts from convex sub-parts on the same body pair.
    if out.len() > start_idx + 1 {
        let mut keep = start_idx;
        for idx in start_idx..out.len() {
            let cand_pt_a = a.local_to_world(out[idx].local_a);
            let cand_n = out[idx].normal;
            let dup = out[start_idx..keep].iter().any(|existing| {
                a.local_to_world(existing.local_a).distance(cand_pt_a) < 1e-3
                    && existing.normal.dot(cand_n) > 0.995
            });
            if !dup {
                out.swap(keep, idx);
                keep += 1;
            }
        }
        out.truncate(keep);
    }
}

fn poly_aabb(verts: &[Vec2]) -> (Vec2, Vec2) {
    let mut min_p = Vec2::new(f64::INFINITY, f64::INFINITY);
    let mut max_p = Vec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
    for &v in verts {
        min_p.x = min_p.x.min(v.x);
        min_p.y = min_p.y.min(v.y);
        max_p.x = max_p.x.max(v.x);
        max_p.y = max_p.y.max(v.y);
    }
    (min_p, max_p)
}

#[allow(clippy::too_many_arguments)]
fn make_contact(
    idx_a: usize,
    a: &Body,
    idx_b: usize,
    b: &Body,
    point_on_a: Vec2,
    point_on_b: Vec2,
    normal: Vec2,
    penetration: f64,
) -> Contact {
    Contact {
        body_a: idx_a,
        body_b: idx_b,
        local_a: a.world_to_local(point_on_a),
        local_b: b.world_to_local(point_on_b),
        normal,
        penetration,
        slop: 0.0,
        lambda_n: 0.0,
        lambda_t: 0.0,
        static_locked: false,
    }
}

fn circle_vs_circle(
    idx_a: usize,
    a: &Body,
    ra: f64,
    idx_b: usize,
    b: &Body,
    rb: f64,
    out: &mut Vec<Contact>,
) {
    let diff = b.pos - a.pos;
    let dist_sq = diff.length_sq();
    let r_sum = ra + rb;
    if dist_sq >= r_sum * r_sum {
        return;
    }
    let dist = dist_sq.sqrt();
    let normal = if dist > 1e-12 {
        diff / dist
    } else {
        Vec2::X
    };
    let pen = r_sum - dist;
    let point_a = a.pos + normal * ra;
    let point_b = b.pos - normal * rb;
    out.push(make_contact(idx_a, a, idx_b, b, point_a, point_b, normal, pen));
}

fn circle_vs_poly(
    idx_c: usize,
    circle: &Body,
    radius: f64,
    idx_p: usize,
    poly_body: &Body,
    part: &ConvexPart,
    out: &mut Vec<Contact>,
) {
    let verts = &part.vertices;
    let n = verts.len();
    let c = circle.pos;

    // Check separation across all edges (so internal seams still cull non-overlapping shapes).
    let mut max_sep_all = f64::NEG_INFINITY;
    let mut best_sep_outer = f64::NEG_INFINITY;
    let mut best_normal = Vec2::Y;
    let mut any_outer = false;
    let mut fallback_normal = Vec2::Y;
    for i in 0..n {
        let v1 = verts[i];
        let v2 = verts[(i + 1) % n];
        let edge = v2 - v1;
        let outward = Vec2::new(edge.y, -edge.x).normalized_or_zero();
        let sep = (c - v1).dot(outward);
        if sep > max_sep_all {
            max_sep_all = sep;
            fallback_normal = outward;
        }
        if part.is_outer[i] {
            any_outer = true;
            if sep > best_sep_outer {
                best_sep_outer = sep;
                best_normal = outward;
            }
        }
    }

    if max_sep_all >= radius {
        return;
    }

    if max_sep_all <= 0.0 {
        let (use_sep, use_norm) = if any_outer {
            (best_sep_outer, best_normal)
        } else {
            (max_sep_all, fallback_normal)
        };
        let normal = -use_norm;
        let pen = radius - use_sep;
        let point_c = c + normal * radius;
        let point_p = c - use_norm * use_sep;
        out.push(make_contact(
            idx_c, circle, idx_p, poly_body, point_c, point_p, normal, pen,
        ));
        return;
    }

    // Circle center is outside convex part: closest point on outer boundary edges.
    let mut closest = verts[0];
    let mut min_dist_sq = f64::INFINITY;
    for i in 0..n {
        if any_outer && !part.is_outer[i] {
            continue;
        }
        let q = closest_point_on_segment(c, verts[i], verts[(i + 1) % n]);
        let d_sq = (q - c).length_sq();
        if d_sq < min_dist_sq {
            min_dist_sq = d_sq;
            closest = q;
        }
    }

    if min_dist_sq >= radius * radius {
        return;
    }

    let dist = min_dist_sq.sqrt();
    let normal = if dist > 1e-12 {
        (closest - c) / dist
    } else {
        -best_normal
    };
    let pen = radius - dist;
    let point_c = c + normal * radius;
    out.push(make_contact(
        idx_c, circle, idx_p, poly_body, point_c, closest, normal, pen,
    ));
}

struct SatAxis {
    separated: bool,
    has_outer: bool,
    separation: f64,
    edge_idx: usize,
    normal: Vec2,
}

fn find_axis_least_penetration(part_a: &ConvexPart, poly_b: &[Vec2]) -> SatAxis {
    let mut best_outer = SatAxis {
        separated: false,
        has_outer: false,
        separation: f64::NEG_INFINITY,
        edge_idx: 0,
        normal: Vec2::X,
    };
    let mut best_any = SatAxis {
        separated: false,
        has_outer: true,
        separation: f64::NEG_INFINITY,
        edge_idx: 0,
        normal: Vec2::X,
    };
    let poly_a = &part_a.vertices;
    let na = poly_a.len();
    for i in 0..na {
        let v1 = poly_a[i];
        let v2 = poly_a[(i + 1) % na];
        let edge = v2 - v1;
        let normal = Vec2::new(edge.y, -edge.x).normalized_or_zero();

        let mut min_proj = f64::INFINITY;
        for &vb in poly_b {
            let proj = (vb - v1).dot(normal);
            if proj < min_proj {
                min_proj = proj;
            }
        }
        if min_proj >= 0.0 {
            return SatAxis {
                separated: true,
                has_outer: false,
                separation: min_proj,
                edge_idx: i,
                normal,
            };
        }
        if min_proj > best_any.separation {
            best_any = SatAxis {
                separated: false,
                has_outer: true,
                separation: min_proj,
                edge_idx: i,
                normal,
            };
        }
        if part_a.is_outer[i] && min_proj > best_outer.separation {
            best_outer = SatAxis {
                separated: false,
                has_outer: true,
                separation: min_proj,
                edge_idx: i,
                normal,
            };
        }
    }
    if best_outer.has_outer {
        best_outer
    } else {
        best_any
    }
}

fn find_incident_edge(poly: &[Vec2], ref_normal: Vec2) -> (Vec2, Vec2) {
    let n = poly.len();
    let mut min_dot = f64::INFINITY;
    let mut best_idx = 0;
    for i in 0..n {
        let edge = poly[(i + 1) % n] - poly[i];
        let normal = Vec2::new(edge.y, -edge.x).normalized_or_zero();
        let d = normal.dot(ref_normal);
        if d < min_dot {
            min_dot = d;
            best_idx = i;
        }
    }
    (poly[best_idx], poly[(best_idx + 1) % n])
}

/// Clips segment `(v0, v1)` against half-plane `p.dot(n) <= offset`.
fn clip_segment_to_line(seg: [Vec2; 2], n: Vec2, offset: f64) -> Vec<Vec2> {
    let mut out = Vec::with_capacity(2);
    let d0 = seg[0].dot(n) - offset;
    let d1 = seg[1].dot(n) - offset;
    if d0 <= 0.0 {
        out.push(seg[0]);
    }
    if d1 <= 0.0 {
        out.push(seg[1]);
    }
    if d0 * d1 < 0.0 {
        let alpha = d0 / (d0 - d1);
        out.push(seg[0] + (seg[1] - seg[0]) * alpha);
    }
    out
}

fn poly_vs_poly(
    idx_a: usize,
    a: &Body,
    part_a: &ConvexPart,
    idx_b: usize,
    b: &Body,
    part_b: &ConvexPart,
    out: &mut Vec<Contact>,
) {
    let poly_a = &part_a.vertices;
    let poly_b = &part_b.vertices;
    let axis_a = find_axis_least_penetration(part_a, poly_b);
    if axis_a.separated {
        return;
    }
    let axis_b = find_axis_least_penetration(part_b, poly_a);
    if axis_b.separated {
        return;
    }

    let ref_is_a = if axis_a.has_outer && !axis_b.has_outer {
        true
    } else if !axis_a.has_outer && axis_b.has_outer {
        false
    } else {
        axis_a.separation >= axis_b.separation - 1e-6
    };
    let (ref_poly, inc_poly, ref_edge_idx, ref_normal) = if ref_is_a {
        (poly_a, poly_b, axis_a.edge_idx, axis_a.normal)
    } else {
        (poly_b, poly_a, axis_b.edge_idx, axis_b.normal)
    };

    let v1 = ref_poly[ref_edge_idx];
    let v2 = ref_poly[(ref_edge_idx + 1) % ref_poly.len()];
    let side_dir = (v2 - v1).normalized_or_zero();

    let (inc0, inc1) = find_incident_edge(inc_poly, ref_normal);

    // Clip incident edge against both side planes of the reference edge.
    let clipped1 = clip_segment_to_line([inc0, inc1], -side_dir, -v1.dot(side_dir));
    if clipped1.len() < 2 {
        return;
    }
    let clipped2 = clip_segment_to_line([clipped1[0], clipped1[1]], side_dir, v2.dot(side_dir));

    let ref_offset = v1.dot(ref_normal);
    for p_inc in clipped2 {
        let sep = p_inc.dot(ref_normal) - ref_offset;
        if sep <= 1e-9 {
            let pen = (-sep).max(0.0);
            let p_ref = p_inc - ref_normal * sep;
            if ref_is_a {
                // ref_normal points from A -> B.
                // p_ref is on A's face, p_inc is inside A on B's face.
                // Check: p_ref - p_inc = -sep * ref_normal = pen * normal!
                out.push(make_contact(
                    idx_a, a, idx_b, b, p_ref, p_inc, ref_normal, pen,
                ));
            } else {
                // ref_normal points from B -> A, so normal A -> B is -ref_normal.
                // p_inc is on A (deep inside B), p_ref is on B's face.
                // Check: p_inc - p_ref = sep * ref_normal = -pen * ref_normal = pen * (-ref_normal)!
                out.push(make_contact(
                    idx_a, a, idx_b, b, p_inc, p_ref, -ref_normal, pen,
                ));
            }
        }
    }
}
