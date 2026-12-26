//! Contact generation for parts with sub-millimeter features.
//!
//! The physics world is in meters, but Parry's contact clipping compares squared edge lengths with
//! absolute tolerances around 1e-7, which discards every edge of a gear tooth at that scale. Contact
//! points are therefore generated from millimeter copies of the shapes and scaled back. Faces are
//! clipped with all of their vertices (Parry keeps four), so round and chamfered footprints support
//! a part over their full outline.

use crate::colliders::PartShape;
use crate::convert::SCALE;
use rapier3d::geometry::{ContactData, ContactManifoldData};
use rapier3d::math::{Pose, Vector};
use rapier3d::parry::query::details::{
    NormalConstraints, NormalConstraintsPair, contact_manifolds_composite_shape_composite_shape,
    contact_manifolds_composite_shape_shape, contact_manifolds_trimesh_shape_shapes,
    contact_support_map_support_map_with_params,
};
use rapier3d::parry::query::gjk::{GJKResult, VoronoiSimplex};
use rapier3d::parry::query::{
    ClosestPoints, Contact, ContactManifold, ContactManifoldsWorkspace, DefaultQueryDispatcher,
    NonlinearRigidMotion, PersistentQueryDispatcher, QueryDispatcher, ShapeCastHit,
    ShapeCastOptions, ShapeDistance, ShapeIntersection, TrackedContact, Unsupported,
};
use rapier3d::parry::shape::{
    ConvexPolyhedron, Cylinder, HalfSpace, PackedFeatureId, PolygonalFeature, Shape, ShapeType,
};
use std::collections::{BTreeSet, HashMap};

/// Millimeters a contact point may move in one step and still inherit its solver impulse.
const MATCH_DISTANCE_MM: f32 = 0.5;
/// Depth differences below this are noise within a flat contact.
const FACE_TOLERANCE_MM: f32 = 0.002;
/// Most points kept in one manifold. The solver stores their indices in a byte, with 255 reserved.
const MAX_POINTS: usize = 64;

type Manifold = ContactManifold<ContactManifoldData, ContactData>;

/// Generates contacts between the shapes it was created with.
pub(super) struct MillimeterContacts {
    /// Keyed by the address of the shape in meters, which the map keeps alive.
    shapes: HashMap<usize, PartShape>,
}

impl MillimeterContacts {
    pub fn new<'a>(shapes: impl Iterator<Item = &'a PartShape>) -> Self {
        Self {
            shapes: shapes
                .map(|shape| (address(&*shape.meters), shape.clone()))
                .collect(),
        }
    }

    fn in_millimeters<'a>(&'a self, shape: &'a dyn Shape) -> Option<&'a dyn Shape> {
        if shape.shape_type() == ShapeType::HalfSpace {
            return Some(shape);
        }
        let known = self.shapes.get(&address(shape))?;
        Some(&*known.millimeters)
    }

    fn dispatch(
        &self,
        pos12: &Pose,
        g1: &dyn Shape,
        g2: &dyn Shape,
        prediction: f32,
        manifolds: &mut Vec<Manifold>,
        workspace: &mut Option<ContactManifoldsWorkspace>,
    ) -> Result<(), Unsupported> {
        match (g1.as_composite_shape(), g2.as_composite_shape()) {
            (Some(c1), Some(c2)) => contact_manifolds_composite_shape_composite_shape(
                self, pos12, c1, c2, prediction, manifolds, workspace,
            ),
            _ if g1.as_trimesh().is_some() || g2.as_trimesh().is_some() => {
                contact_manifolds_trimesh_shape_shapes(
                    self, pos12, g1, g2, prediction, manifolds, workspace,
                );
            }
            (Some(c1), None) => contact_manifolds_composite_shape_shape(
                self, pos12, c1, g2, prediction, manifolds, workspace, false,
            ),
            (None, Some(c2)) => contact_manifolds_composite_shape_shape(
                self,
                &pos12.inverse(),
                c2,
                g1,
                prediction,
                manifolds,
                workspace,
                true,
            ),
            (None, None) => {
                if manifolds.is_empty() {
                    manifolds.push(Manifold::new());
                }
                let manifold = &mut manifolds[0];
                self.contact_manifold_convex_convex(
                    pos12, g1, g2, None, None, prediction, manifold,
                )?;
            }
        }
        Ok(())
    }
}

fn address(shape: &dyn Shape) -> usize {
    (shape as *const dyn Shape).cast::<()>() as usize
}

fn rescale(manifolds: &mut [Manifold], factor: f32) {
    for contact in manifolds.iter_mut().flat_map(|m| &mut m.points) {
        contact.local_p1 *= factor;
        contact.local_p2 *= factor;
        contact.dist *= factor;
    }
}

impl PersistentQueryDispatcher<ContactManifoldData, ContactData> for MillimeterContacts {
    /// Contacts between two shapes of the physics world, in meters.
    fn contact_manifolds(
        &self,
        pos12: &Pose,
        g1: &dyn Shape,
        g2: &dyn Shape,
        prediction: f32,
        manifolds: &mut Vec<Manifold>,
        workspace: &mut Option<ContactManifoldsWorkspace>,
    ) -> Result<(), Unsupported> {
        let (Some(mm1), Some(mm2)) = (self.in_millimeters(g1), self.in_millimeters(g2)) else {
            return DefaultQueryDispatcher
                .contact_manifolds(pos12, g1, g2, prediction, manifolds, workspace);
        };
        let pos12_mm = Pose::from_parts(pos12.translation / SCALE, pos12.rotation);
        rescale(manifolds, 1.0 / SCALE);
        let result = self.dispatch(
            &pos12_mm,
            mm1,
            mm2,
            prediction / SCALE,
            manifolds,
            workspace,
        );
        rescale(manifolds, SCALE);

        let piece_pose = |shape: &dyn Shape, piece: u32| {
            let pieces = shape.as_compound()?.shapes();
            pieces.get(piece as usize).map(|(pose, _)| *pose)
        };
        for manifold in manifolds {
            let pose1 = piece_pose(g1, manifold.subshape1);
            if pose1.is_some() && manifold.subshape_pos1() != pose1.as_ref() {
                manifold.set_subshape_pos1(pose1);
            }
            let pose2 = piece_pose(g2, manifold.subshape2);
            if pose2.is_some() && manifold.subshape_pos2() != pose2.as_ref() {
                manifold.set_subshape_pos2(pose2);
            }
        }
        result
    }

    /// Contacts between two convex pieces, in millimeters.
    fn contact_manifold_convex_convex(
        &self,
        pos12: &Pose,
        g1: &dyn Shape,
        g2: &dyn Shape,
        constraints1: Option<&dyn NormalConstraints>,
        constraints2: Option<&dyn NormalConstraints>,
        prediction: f32,
        manifold: &mut Manifold,
    ) -> Result<(), Unsupported> {
        let previous = manifold.points.clone();
        let is_polyhedral = |g: &dyn Shape| {
            let pieces = [ShapeType::ConvexPolyhedron, ShapeType::Triangle];
            pieces.contains(&g.shape_type())
        };
        if let Some(footprint) = g1.as_halfspace().and_then(|_| Footprint::of(g2)) {
            let plane = g1.as_halfspace().ok_or(Unsupported)?;
            footprint.touch_plane(pos12, plane, prediction, manifold, false);
        } else if let Some(footprint) = g2.as_halfspace().and_then(|_| Footprint::of(g1)) {
            let plane = g2.as_halfspace().ok_or(Unsupported)?;
            footprint.touch_plane(&pos12.inverse(), plane, prediction, manifold, true);
        } else if is_polyhedral(g1) || is_polyhedral(g2) {
            touch_faces(
                pos12,
                g1,
                g2,
                (constraints1, constraints2),
                prediction,
                manifold,
            );
        } else {
            return DefaultQueryDispatcher.contact_manifold_convex_convex(
                pos12,
                g1,
                g2,
                constraints1,
                constraints2,
                prediction,
                manifold,
            );
        }
        manifold.match_contacts_using_positions(&previous, MATCH_DISTANCE_MM);
        Ok(())
    }
}

/// The points of a convex shape that can rest on a plane.
enum Footprint<'a> {
    Polyhedron(&'a ConvexPolyhedron),
    Cylinder(&'a Cylinder),
}

impl<'a> Footprint<'a> {
    fn of(shape: &'a dyn Shape) -> Option<Self> {
        shape
            .as_convex_polyhedron()
            .map(Self::Polyhedron)
            .or_else(|| shape.as_cylinder().map(Self::Cylinder))
    }

    fn points(&self, down: Vector) -> Vec<Vector> {
        match self {
            Self::Polyhedron(polyhedron) => polyhedron.points().to_vec(),
            Self::Cylinder(cylinder) => {
                // The lowest point of each rim and the quarter points around it: exact for
                // tipping over an edge as well as for lying on the side.
                let lowest = Vector::new(down.x, 0.0, down.z).normalize_or(Vector::X);
                let side = lowest.cross(Vector::Y);
                let rim = [lowest, -lowest, side, -side];
                [-cylinder.half_height, cylinder.half_height]
                    .iter()
                    .flat_map(|&y| rim.map(|dir| dir * cylinder.radius + Vector::Y * y))
                    .collect()
            }
        }
    }

    /// Replaces the contacts of `manifold` by those with a half-space. `pose` places the shape in
    /// the frame of the plane; `flipped` tells that the plane is the manifold's second shape.
    fn touch_plane(
        &self,
        pose: &Pose,
        plane: &HalfSpace,
        prediction: f32,
        manifold: &mut Manifold,
        flipped: bool,
    ) {
        let down = pose.rotation.inverse() * -plane.normal;
        manifold.clear();
        for point in self.points(down) {
            let placed = pose.transform_point(point);
            let height = placed.dot(plane.normal);
            if height <= prediction {
                manifold.points.push(TrackedContact::flipped(
                    placed - plane.normal * height,
                    point,
                    PackedFeatureId::UNKNOWN,
                    PackedFeatureId::UNKNOWN,
                    height,
                    flipped,
                ));
            }
        }
        // Directions fixed to the shape keep selecting the same points while it turns.
        keep_outline(&mut manifold.points, down, |contact| {
            if flipped {
                contact.local_p1
            } else {
                contact.local_p2
            }
        });
        (manifold.local_n1, manifold.local_n2) = if flipped {
            (down, plane.normal)
        } else {
            (plane.normal, down)
        };
    }
}

/// Replaces the contacts of `manifold` by those between the facing faces of two convex shapes.
fn touch_faces(
    pos12: &Pose,
    g1: &dyn Shape,
    g2: &dyn Shape,
    constraints: (
        Option<&dyn NormalConstraints>,
        Option<&dyn NormalConstraints>,
    ),
    prediction: f32,
    manifold: &mut Manifold,
) {
    manifold.clear();
    let (Some(support1), Some(support2)) = (g1.as_support_map(), g2.as_support_map()) else {
        return;
    };
    let nearest = contact_support_map_support_map_with_params(
        pos12,
        support1,
        support2,
        prediction,
        &mut VoronoiSimplex::new(),
        manifold.local_n1.try_normalize(),
    );
    let (p1, p2, direction) = match nearest {
        GJKResult::ClosestPoints(p1, p2, direction) => (p1, p2, direction),
        GJKResult::NoIntersection(direction) => {
            // Seeds the next search.
            manifold.local_n1 = direction;
            return;
        }
        _ => {
            manifold.local_n1 = Vector::ZERO;
            return;
        }
    };
    let mut n1 = direction;
    let mut n2 = pos12.rotation.inverse() * -direction;
    if !constraints.project_local_normals(pos12, &mut n1, &mut n2) {
        return;
    }
    (manifold.local_n1, manifold.local_n2) = (n1, n2);

    let contact = |p1: Vector, p2: Vector, distance: f32| {
        let unknown = PackedFeatureId::UNKNOWN;
        let local_p2 = pos12.inverse_transform_point(p2);
        TrackedContact::new(p1, local_p2, unknown, unknown, distance)
    };
    let face1 = facing_polygon(g1, n1);
    let face2: Vec<Vector> = facing_polygon(g2, n2)
        .into_iter()
        .map(|p| pos12.transform_point(p))
        .collect();
    let (area1, area2) = (area_vector(&face1), area_vector(&face2));
    let alignment = |area: Vector| area.normalize_or_zero().dot(n1).abs();
    let overlap: Vec<(Vector, Vector)> = if alignment(area1) >= alignment(area2) {
        project_overlap(&face1, area1, &face2, n1)
    } else {
        project_overlap(&face2, area2, &face1, n1)
            .into_iter()
            .map(|(on_face2, on_face1)| (on_face1, on_face2))
            .collect()
    };
    for (on_face1, on_face2) in overlap {
        let distance = (on_face2 - on_face1).dot(n1);
        if distance <= prediction {
            manifold.points.push(contact(on_face1, on_face2, distance));
        }
    }
    // The nearest points complete edge and corner contacts. In a face contact they are an arbitrary
    // spot of the overlap, which would only unsettle the solver's choice of points. Along a normal
    // other than their own they only count when the faces do not overlap at all.
    let deepest = manifold
        .points
        .iter()
        .map(|p| p.dist)
        .fold(f32::INFINITY, f32::min);
    let nearest_distance = (p2 - p1).dot(n1);
    let completes_faces = n1 == direction && nearest_distance < deepest - FACE_TOLERANCE_MM;
    let is_only_contact = manifold.points.is_empty() && nearest_distance <= prediction;
    if completes_faces || is_only_contact {
        manifold.points.push(contact(p1, p2, nearest_distance));
    }
    keep_outline(&mut manifold.points, n1, |contact| contact.local_p1);
}

/// Reduces a large set of contacts to at most [`MAX_POINTS`]: the deepest one and those farthest
/// out in evenly spaced directions around `normal`, which preserves the outline of the contact.
fn keep_outline(
    points: &mut Vec<TrackedContact<ContactData>>,
    normal: Vector,
    position: impl Fn(&TrackedContact<ContactData>) -> Vector,
) {
    if points.len() <= MAX_POINTS {
        return;
    }
    let u = normal.any_orthonormal_vector();
    let v = normal.cross(u);
    let deepest = (0..points.len()).min_by(|&i, &j| points[i].dist.total_cmp(&points[j].dist));
    let directions = MAX_POINTS - 1;
    let outermost = (0..directions).filter_map(|k| {
        let (sin, cos) = (k as f32 / directions as f32 * std::f32::consts::TAU).sin_cos();
        let direction = u * cos + v * sin;
        let reach = |i: usize| position(&points[i]).dot(direction);
        // Of points above each other, the lower one touches first.
        (0..points.len()).max_by(|&i, &j| {
            reach(i)
                .total_cmp(&reach(j))
                .then(points[j].dist.total_cmp(&points[i].dist))
        })
    });
    let kept: BTreeSet<usize> = outermost.chain(deepest).collect();
    *points = kept.into_iter().map(|i| points[i]).collect();
}

/// Outline of the face of a convex shape that looks most toward `direction`.
fn facing_polygon(shape: &dyn Shape, direction: Vector) -> Vec<Vector> {
    if let Some(polyhedron) = shape.as_convex_polyhedron() {
        let facing = polyhedron
            .faces()
            .iter()
            .max_by(|a, b| a.normal.dot(direction).total_cmp(&b.normal.dot(direction)));
        return facing.map_or_else(Vec::new, |face| {
            let first = face.first_vertex_or_edge as usize;
            let corners = first..first + face.num_vertices_or_edges as usize;
            polyhedron.vertices_adj_to_face()[corners]
                .iter()
                .map(|&v| polyhedron.points()[v as usize])
                .collect()
        });
    }
    shape
        .as_polygonal_feature_map()
        .map_or_else(Vec::new, |(map, _)| {
            let mut feature = PolygonalFeature::default();
            map.local_support_feature(direction, &mut feature);
            feature.vertices[..feature.num_vertices].to_vec()
        })
}

/// Normal of a planar polygon, scaled by twice its area.
fn area_vector(polygon: &[Vector]) -> Vector {
    let Some(&origin) = polygon.first() else {
        return Vector::ZERO;
    };
    polygon
        .windows(2)
        .map(|edge| (edge[0] - origin).cross(edge[1] - origin))
        .fold(Vector::ZERO, |sum, part| sum + part)
}

/// Clips `subject` to the prism over the polygon `base` along `axis`. Every corner of the overlap
/// is returned as its projection onto the plane of `base` and its position on `subject`.
fn project_overlap(
    base: &[Vector],
    base_area: Vector,
    subject: &[Vector],
    axis: Vector,
) -> Vec<(Vector, Vector)> {
    let slope = base_area.dot(axis);
    if slope.abs() < 0.05 * base_area.length() || slope == 0.0 {
        return Vec::new();
    }
    let mut overlap = subject.to_vec();
    for (i, &start) in base.iter().enumerate() {
        let edge = base[(i + 1) % base.len()] - start;
        let inward = axis.cross(edge) * slope.signum();
        let side = |p: Vector| inward.dot(p - start);
        let mut kept = Vec::with_capacity(overlap.len() + 1);
        for (k, &current) in overlap.iter().enumerate() {
            let next = overlap[(k + 1) % overlap.len()];
            let (a, b) = (side(current), side(next));
            if a >= 0.0 {
                kept.push(current);
            }
            if (a > 0.0 && b < 0.0) || (a < 0.0 && b > 0.0) {
                kept.push(current + (next - current) * (a / (a - b)));
            }
        }
        overlap = kept;
    }
    overlap
        .into_iter()
        .map(|p| {
            let height = base_area.dot(base[0] - p) / slope;
            (p + axis * height, p)
        })
        .collect()
}

impl QueryDispatcher for MillimeterContacts {
    fn intersection_test(
        &self,
        pos12: &Pose,
        g1: &dyn Shape,
        g2: &dyn Shape,
    ) -> Result<ShapeIntersection, Unsupported> {
        DefaultQueryDispatcher.intersection_test(pos12, g1, g2)
    }

    fn distance(
        &self,
        pos12: &Pose,
        g1: &dyn Shape,
        g2: &dyn Shape,
    ) -> Result<ShapeDistance, Unsupported> {
        DefaultQueryDispatcher.distance(pos12, g1, g2)
    }

    fn contact(
        &self,
        pos12: &Pose,
        g1: &dyn Shape,
        g2: &dyn Shape,
        prediction: f32,
    ) -> Result<Option<Contact>, Unsupported> {
        DefaultQueryDispatcher.contact(pos12, g1, g2, prediction)
    }

    fn closest_points(
        &self,
        pos12: &Pose,
        g1: &dyn Shape,
        g2: &dyn Shape,
        max_dist: f32,
    ) -> Result<ClosestPoints, Unsupported> {
        DefaultQueryDispatcher.closest_points(pos12, g1, g2, max_dist)
    }

    fn cast_shapes(
        &self,
        pos12: &Pose,
        local_vel12: Vector,
        g1: &dyn Shape,
        g2: &dyn Shape,
        options: ShapeCastOptions,
    ) -> Result<Option<ShapeCastHit>, Unsupported> {
        DefaultQueryDispatcher.cast_shapes(pos12, local_vel12, g1, g2, options)
    }

    fn cast_shapes_nonlinear(
        &self,
        motion1: &NonlinearRigidMotion,
        g1: &dyn Shape,
        motion2: &NonlinearRigidMotion,
        g2: &dyn Shape,
        start_time: f32,
        end_time: f32,
        stop_at_penetration: bool,
    ) -> Result<Option<ShapeCastHit>, Unsupported> {
        DefaultQueryDispatcher.cast_shapes_nonlinear(
            motion1,
            g1,
            motion2,
            g2,
            start_time,
            end_time,
            stop_at_penetration,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::convert::vector;
    use crate::test_meshes::{box_mesh, cylinder_mesh, gear, part};
    use anvil_core::Part;
    use rapier3d::geometry::SharedShape;
    use rapier3d::math::Rotation;

    /// Contacts in mm with part `b` moved by `offset` mm and turned by `angle` rad about Z.
    fn contacts(a: &Part, b: &Part, offset: [f32; 3], angle: f32) -> Vec<Manifold> {
        let shapes = [a, b].map(|p| PartShape::of(p).unwrap());
        let dispatcher = MillimeterContacts::new(shapes.iter());
        let pose = Pose::from_parts(vector(offset) * SCALE, Rotation::from_rotation_z(angle));
        let mut manifolds = Vec::new();
        dispatcher
            .contact_manifolds(
                &pose,
                &*shapes[0].meters,
                &*shapes[1].meters,
                0.1 * SCALE,
                &mut manifolds,
                &mut None,
            )
            .unwrap();
        rescale(&mut manifolds, 1.0 / SCALE);
        manifolds
    }

    fn extent(points: &[Vector], axis: Vector) -> f32 {
        let along = points.iter().map(|p| p.dot(axis));
        along.clone().fold(f32::MIN, f32::max) - along.fold(f32::MAX, f32::min)
    }

    #[test]
    fn stacked_discs_touch_over_their_whole_outline() {
        let bottom = part("bottom", cylinder_mesh(20.0, 0.0, 5.0, 48));
        let top = part("top", cylinder_mesh(15.0, 0.0, 5.0, 40));
        let manifolds = contacts(&bottom, &top, [2.0, 0.0, 5.0], 0.3);
        let manifold = &manifolds[0];
        assert!((manifold.local_n1 - Vector::Z).length() < 1e-4);
        assert!(manifold.points.iter().all(|c| c.dist.abs() < 1e-3));
        let points: Vec<Vector> = manifold.points.iter().map(|c| c.local_p1).collect();
        for axis in [Vector::X, Vector::Y] {
            let size = extent(&points, axis);
            assert!((size - 30.0).abs() < 0.2, "{size} along {axis:?}");
        }
    }

    #[test]
    fn small_boxes_overlap_in_the_clipped_rectangle() {
        let cube = part("cube", box_mesh([0.0; 3], [0.5; 3]));
        let manifolds = contacts(&cube, &cube, [0.2, 0.1, 0.48], 0.0);
        let points = &manifolds[0].points;
        assert_eq!(points.len(), 4, "{points:?}");
        assert!(
            points.iter().all(|c| (c.dist + 0.02).abs() < 1e-3),
            "{points:?}"
        );
        let corners: Vec<Vector> = points.iter().map(|c| c.local_p1).collect();
        assert!((extent(&corners, Vector::X) - 0.3).abs() < 1e-3);
        assert!((extent(&corners, Vector::Y) - 0.4).abs() < 1e-3);
    }

    #[test]
    fn meshing_teeth_touch_in_the_plane_of_the_gears() {
        let a = gear("a", 16, 2.0, 8.0, 0.0, 0.0);
        let b = gear("b", 24, 2.0, 8.0, 180.0 + 180.0 / 24.0, 0.0);
        let manifolds = contacts(&a, &b, [40.0, 0.0, 0.0], 0.0);
        let touching = manifolds.iter().filter(|m| !m.points.is_empty());
        let mut count = 0;
        for manifold in touching {
            count += 1;
            assert!(manifold.local_n1.z.abs() < 1e-3, "{:?}", manifold.local_n1);
            assert!(
                manifold.points.iter().all(|c| c.dist > -0.1),
                "{manifold:?}"
            );
        }
        assert!(count > 0);
    }

    #[test]
    fn lying_cylinder_touches_the_ground_along_a_line() {
        let cylinder = Cylinder::new(20.0, 5.0);
        let lying = Pose::from_parts(Vector::new(0.0, 0.0, 5.0), Rotation::from_rotation_z(0.4));
        let ground = SharedShape::halfspace(Vector::Z);
        let mut manifold = Manifold::new();
        Footprint::Cylinder(&cylinder).touch_plane(
            &lying,
            ground.as_halfspace().unwrap(),
            0.1,
            &mut manifold,
            false,
        );
        let points: Vec<Vector> = manifold.points.iter().map(|c| c.local_p1).collect();
        assert_eq!(points.len(), 2, "{points:?}");
        assert!(((points[0] - points[1]).length() - 40.0).abs() < 1e-3);
    }

    /// Contacts in mm between the ground and a shape standing on it at the given tilt about Y.
    fn on_ground(part: &Part, tilt: f32) -> Manifold {
        let shape = PartShape::of(part).unwrap().millimeters;
        let rotation = Rotation::from_rotation_y(tilt);
        let footprint = Footprint::of(&*shape).unwrap();
        let lowest = footprint
            .points(Vector::NEG_Z)
            .iter()
            .map(|&p| (rotation * p).z)
            .fold(f32::MAX, f32::min);
        let mut manifold = Manifold::new();
        footprint.touch_plane(
            &Pose::from_parts(Vector::new(0.0, 0.0, -lowest), rotation),
            SharedShape::halfspace(Vector::Z).as_halfspace().unwrap(),
            0.1,
            &mut manifold,
            false,
        );
        manifold
    }

    #[test]
    fn detailed_round_footprint_fits_the_solver_and_keeps_its_outline() {
        let post = part("post", cylinder_mesh(20.0, 0.0, 30.0, 600));
        let manifold = on_ground(&post, 0.0);
        assert!(
            manifold.points.len() <= MAX_POINTS,
            "{}",
            manifold.points.len()
        );
        let points: Vec<Vector> = manifold.points.iter().map(|c| c.local_p1).collect();
        for k in 0..36 {
            let (y, x) = (k as f32 * 0.1).sin_cos();
            let size = extent(&points, Vector::new(x, y, 0.0));
            assert!((size - 40.0).abs() < 0.1, "{size} at {k}");
        }

        // Tilted by half the prediction distance over the diameter, all of the rim is a candidate.
        let manifold = on_ground(&post, 0.05 / 40.0);
        assert!(manifold.points.len() <= MAX_POINTS);
        let deepest = manifold
            .points
            .iter()
            .map(|c| c.dist)
            .fold(f32::MAX, f32::min);
        assert!(deepest.abs() < 1e-5, "{deepest}");
    }

    #[test]
    fn detailed_discs_touch_in_few_points_over_their_outline() {
        let bottom = part("bottom", cylinder_mesh(20.0, 0.0, 5.0, 400));
        let top = part("top", cylinder_mesh(15.0, 0.0, 5.0, 360));
        let manifold = &contacts(&bottom, &top, [2.0, 0.0, 5.0], 0.3)[0];
        assert!(
            manifold.points.len() <= MAX_POINTS,
            "{}",
            manifold.points.len()
        );
        let points: Vec<Vector> = manifold.points.iter().map(|c| c.local_p1).collect();
        for axis in [Vector::X, Vector::Y] {
            let size = extent(&points, axis);
            assert!((size - 30.0).abs() < 0.1, "{size} along {axis:?}");
        }
    }

    /// Restricts every contact normal to the Z axis, like a triangle inside a flat floor.
    struct Upward;

    impl NormalConstraints for Upward {
        fn project_local_normal_mut(&self, dir: &mut Vector) -> bool {
            *dir = Vector::Z;
            true
        }
    }

    #[test]
    fn nearest_point_supports_faces_that_do_not_overlap() {
        // The box hangs over the edge of the triangle, 0.05 mm beside and 0.02 mm above it.
        let triangle = SharedShape::triangle(
            Vector::new(0.0, -10.0, 0.0),
            Vector::new(0.0, 10.0, 0.0),
            Vector::new(-20.0, 0.0, 0.0),
        );
        let corners = box_mesh([0.0; 3], [5.0; 3]).positions.into_iter();
        let cube = SharedShape::convex_hull(&corners.map(vector).collect::<Vec<_>>()).unwrap();
        let pose = Pose::translation(0.05, -2.5, 0.02);
        let mut manifold = Manifold::new();
        let constraints: (Option<&dyn NormalConstraints>, _) = (Some(&Upward), None);
        touch_faces(&pose, &*triangle, &*cube, constraints, 0.1, &mut manifold);
        assert_eq!(manifold.local_n1, Vector::Z);
        assert_eq!(manifold.points.len(), 1, "{:?}", manifold.points);
        let contact = &manifold.points[0];
        assert!((contact.dist - 0.02).abs() < 1e-3, "{contact:?}");
        assert!(contact.local_p1.x.abs() < 1e-3, "{contact:?}");
    }
}
