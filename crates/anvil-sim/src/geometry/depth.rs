//! How far two overlapping surfaces reach into each other.

use super::{Separation, Solid};
use rapier3d::math::{Pose as RPose, Vector};
use rapier3d::parry::bounding_volume::{Aabb, BoundingVolume};
use rapier3d::parry::partitioning::{BvhNodeIndex, TraversalAction};
use rapier3d::parry::query::{PointQuery, PointQueryWithLocation, Ray, RayCast};
use rapier3d::parry::shape::Triangle;
use std::cmp::Ordering;
use std::collections::BinaryHeap;

/// The search stops when no point can be deeper than the best one by more than this, or by more
/// than [`RELATIVE_TOLERANCE`] of its depth.
const TOLERANCE_MM: f32 = 0.01;
const RELATIVE_TOLERANCE: f32 = 0.01;
/// Points examined before the best one so far is accepted. Only large areas at nearly the same
/// depth take this many, such as a ball in its socket. By then they have been searched evenly, with
/// a climb from every point that was the best at its time.
const MAX_SAMPLES: usize = 6000;

/// The deepest surface point of either solid inside the other, in the frame of `a`, with minus its
/// depth as the distance. `None` when no surface point of one is inside the other.
///
/// A point at depth `d` has no point deeper than `d + r` within a distance `r`. The search follows
/// the bounding volume hierarchies of both surfaces and then subdivides their triangles, always
/// continuing where this bound is highest, so that its effort goes to the places where the solids
/// overlap no matter how small these are compared to the parts. Whenever it finds a deeper point, it
/// climbs from there to the local maximum, which rules out most of the other places at once.
pub(super) fn deepest_overlap(
    a: &Solid,
    a_in_b: &RPose,
    b: &Solid,
    b_in_a: &RPose,
) -> Option<Separation> {
    let mut search = DepthSearch {
        sides: [
            Side {
                inner: a,
                outer: b,
                to_outer: *a_in_b,
            },
            Side {
                inner: b,
                outer: a,
                to_outer: *b_in_a,
            },
        ],
        deepest: 0.0,
        deepest_at: None,
        samples: 0,
        queue: BinaryHeap::new(),
    };
    search.probe_crossings();
    search.run();
    let (side, point) = search.deepest_at?;
    let way_out = search.sides[side].outer.project(point);
    let (on_a, on_b) = if side == 0 {
        (
            b_in_a.transform_point(point),
            b_in_a.transform_point(way_out),
        )
    } else {
        (way_out, point)
    };
    Some(Separation {
        distance: -search.deepest,
        on_a,
        on_b,
    })
}

/// The surface of `inner`, examined in the frame of `outer`.
struct Side<'a> {
    inner: &'a Solid,
    outer: &'a Solid,
    to_outer: RPose,
}

struct DepthSearch<'a> {
    sides: [Side<'a>; 2],
    deepest: f32,
    /// Side and place of the deepest point, in the frame of the outer solid.
    deepest_at: Option<(usize, Vector)>,
    samples: usize,
    queue: BinaryHeap<Region>,
}

/// Part of a surface that may hold the deepest point.
struct Region {
    /// No point of the region is deeper than this.
    bound: f32,
    side: usize,
    extent: Extent,
}

enum Extent {
    /// The triangles below a node of the inner solid's hierarchy.
    Node(BvhNodeIndex),
    /// A triangle, or a piece of one, in the frame of the outer solid.
    Piece(Triangle),
}

impl PartialEq for Region {
    fn eq(&self, other: &Self) -> bool {
        self.cmp(other).is_eq()
    }
}

impl Eq for Region {}

impl PartialOrd for Region {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for Region {
    fn cmp(&self, other: &Self) -> Ordering {
        self.bound.total_cmp(&other.bound)
    }
}

impl DepthSearch<'_> {
    fn run(&mut self) {
        for side in 0..self.sides.len() {
            self.open_node(side, None);
        }
        while let Some(region) = self.queue.pop() {
            if !self.is_promising(region.bound) || self.samples >= MAX_SAMPLES {
                break;
            }
            match region.extent {
                Extent::Node(node) => self.open_node(region.side, Some(node)),
                Extent::Piece(triangle) => {
                    for half in halves(&triangle) {
                        self.add_piece(region.side, half, false);
                    }
                }
            }
        }
    }

    fn is_promising(&self, bound: f32) -> bool {
        bound > self.deepest + TOLERANCE_MM.max(RELATIVE_TOLERANCE * self.deepest)
    }

    /// Signed depth of a point of the frame of the outer solid, with the triangle closest to it.
    fn sample(&mut self, side: usize, point: Vector) -> (Triangle, f32) {
        self.samples += 1;
        self.sides[side].outer.depth_below_surface(point)
    }

    /// Like [`Self::sample`] for a point that lies on the inner surface.
    fn sample_surface(&mut self, side: usize, point: Vector) -> (Triangle, f32) {
        let (closest, depth) = self.sample(side, point);
        if self.is_promising(depth) {
            let (summit, depth) = self.climb(side, point, depth);
            self.deepest = depth;
            self.deepest_at = Some((side, summit));
        } else if depth > self.deepest {
            self.deepest = depth;
            self.deepest_at = Some((side, point));
        }
        (closest, depth)
    }

    /// Follows the inner surface to ever deeper points and returns the last one with its depth.
    fn climb(&mut self, side: usize, start: Vector, mut depth: f32) -> (Vector, f32) {
        /// Turn of the directions tried after every round, so that they never line up with a ridge
        /// for long.
        const TURN_RAD: f32 = 1.0;

        let Side {
            inner, to_outer, ..
        } = self.sides[side];
        let onto_surface = |point: Vector| {
            let (projection, (triangle, _)) = inner
                .mesh
                .project_local_point_and_get_location(point, false);
            (projection.point, inner.mesh.triangle(triangle).normal())
        };
        let (mut position, mut normal) = onto_surface(to_outer.inverse_transform_point(start));
        let mut step = 0.25 * inner.mesh.local_aabb().extents().max_element();
        let mut turn = 0.0_f32;
        while step > TOLERANCE_MM {
            let Some(up) = normal else { break };
            let along = up.any_orthonormal_vector();
            let across = up.cross(along);
            let (sin, cos) = turn.sin_cos();
            let ahead = along * cos + across * sin;
            let aside = across * cos - along * sin;
            let deeper = [ahead, aside, -ahead, -aside]
                .map(|direction| {
                    let (point, normal) = onto_surface(position + direction * step);
                    let (_, depth) = self.sample(side, to_outer.transform_point(point));
                    (point, normal, depth)
                })
                .into_iter()
                .max_by(|a, b| a.2.total_cmp(&b.2))
                .filter(|best| best.2 > depth);
            match deeper {
                Some(best) => (position, normal, depth) = best,
                None => step *= 0.5,
            }
            turn += TURN_RAD;
        }
        (to_outer.transform_point(position), depth)
    }

    /// Queues the children of a node, or of the root.
    fn open_node(&mut self, side: usize, node: Option<BvhNodeIndex>) {
        let Side {
            inner, to_outer, ..
        } = self.sides[side];
        let mut children = Vec::with_capacity(2);
        inner.mesh.bvh().traverse_indexed(node, |child, index| {
            if Some(index) == node {
                return TraversalAction::Continue;
            }
            children.push((index, child.leaf_data(), child.aabb()));
            TraversalAction::Prune
        });
        for (index, triangle, bounds) in children {
            if let Some(triangle) = triangle {
                let triangle = inner.mesh.triangle(triangle).transformed(&to_outer);
                self.add_piece(side, triangle, true);
            } else if self.is_promising(self.depth_in_box(side, &bounds.transform_by(&to_outer))) {
                let point = inner.project(bounds.center());
                let (_, depth) = self.sample_surface(side, to_outer.transform_point(point));
                let farthest = (bounds.maxs - point).max(point - bounds.mins).length();
                self.add(side, depth + farthest, Extent::Node(index));
            }
        }
    }

    fn add_piece(&mut self, side: usize, triangle: Triangle, whole: bool) {
        let bounds = Aabb::from_points(triangle.vertices().iter().copied());
        if !self.is_promising(self.depth_in_box(side, &bounds)) {
            return;
        }
        let center = triangle.center();
        let (closest, depth) = self.sample_surface(side, center);
        let farthest = |distance: &dyn Fn(Vector) -> f32| {
            triangle
                .vertices()
                .iter()
                .map(|&v| distance(v))
                .fold(0.0, f32::max)
        };
        // The distance to a triangle of the outer surface grows toward one of the corners. This
        // settles faces that run along each other.
        let bound = (depth + farthest(&|v| (v - center).length()))
            .min(farthest(&|v| closest.distance_to_local_point(v, true)));
        if whole && self.is_promising(bound) {
            for &corner in triangle.vertices() {
                self.sample_surface(side, corner);
            }
        }
        self.add(side, bound, Extent::Piece(triangle));
    }

    fn add(&mut self, side: usize, bound: f32, extent: Extent) {
        if self.is_promising(bound) {
            self.queue.push(Region {
                bound,
                side,
                extent,
            });
        }
    }

    /// Largest depth that any point of a box can have, given the bounds of the outer solid.
    fn depth_in_box(&self, side: usize, region: &Aabb) -> f32 {
        let outer = self.sides[side].outer.mesh.local_aabb();
        (region.maxs - outer.mins)
            .min(outer.maxs - region.mins)
            .min_element()
    }

    /// Examines the points next to where the surfaces cross. One of them is inside the other solid
    /// whenever there is an overlap, however thin the walls involved are.
    fn probe_crossings(&mut self) {
        /// Triangle pairs and crossings examined; the search itself covers the rest.
        const MAX_PAIRS: usize = 20_000;
        const MAX_CROSSINGS: usize = 64;
        /// Distance from a surface at which a ray no longer hits it.
        const CLEAR_MM: f32 = 1.0e-3;

        let [first, second] = &self.sides;
        let (a, b) = (first.inner, second.inner);
        let (a_in_b, b_in_a) = (first.to_outer, second.to_outer);
        let crossings: Vec<(Triangle, Triangle, Vector)> = a
            .mesh
            .bvh()
            .leaf_pairs(b.mesh.bvh(), |na, nb| {
                na.aabb().intersects(&nb.aabb().transform_by(&b_in_a))
            })
            .take(MAX_PAIRS)
            .filter_map(|(ia, ib)| {
                let on_a = a.mesh.triangle(ia);
                let on_b = b.mesh.triangle(ib).transformed(&b_in_a);
                let point = crossing_point(&on_a, &on_b)?;
                Some((on_a, on_b, point))
            })
            .take(MAX_CROSSINGS)
            .collect();
        for (on_a, on_b, point) in crossings {
            let in_b = |t: &Triangle| t.transformed(&a_in_b);
            let sides = [
                (in_b(&on_a), in_b(&on_b), a_in_b.transform_point(point)),
                (on_b, on_a, point),
            ];
            for (side, (inner, outer, point)) in sides.into_iter().enumerate() {
                let (Some(along), Some(outward)) = (inner.normal(), outer.normal()) else {
                    continue;
                };
                // From the crossing into the outer solid, along the inner surface.
                let inward = (along * along.dot(outward) - outward).normalize_or_zero();
                let ray = Ray::new(point + inward * CLEAR_MM, inward);
                let outer_mesh = &self.sides[side].outer.mesh;
                if let Some(length) = outer_mesh.cast_local_ray(&ray, f32::MAX, true) {
                    let middle = inner
                        .project_local_point(ray.point_at(0.5 * length), true)
                        .point;
                    self.sample_surface(side, middle);
                }
            }
        }
    }
}

/// The two parts of a triangle on either side of the middle of its longest edge.
fn halves(triangle: &Triangle) -> [Triangle; 2] {
    let v = triangle.vertices();
    let length = |i: usize| (v[(i + 1) % 3] - v[i]).length_squared();
    let start = (0..3)
        .max_by(|&i, &j| length(i).total_cmp(&length(j)))
        .unwrap_or(0);
    let (a, b, c) = (v[start], v[(start + 1) % 3], v[(start + 2) % 3]);
    let middle = a.midpoint(b);
    [Triangle::new(a, middle, c), Triangle::new(middle, b, c)]
}

/// A point on the line along which two triangles cross; `None` when they do not.
pub(super) fn crossing_point(a: &Triangle, b: &Triangle) -> Option<Vector> {
    let mut sum = Vector::ZERO;
    let mut count = 0.0;
    for (edges, face) in [(a, b), (b, a)] {
        for edge in edges.edges() {
            let ray = Ray::new(edge.a, edge.b - edge.a);
            if let Some(t) = face.cast_local_ray(&ray, 1.0, true) {
                sum += ray.point_at(t);
                count += 1.0;
            }
        }
    }
    (count > 0.0).then(|| sum / count)
}
