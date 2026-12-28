//! Collision shapes and mass properties for parts.

use crate::convert::{SCALE, from_dvec, vector};
use crate::geometry::WeldedMesh;
use anvil_core::{ColliderHint, Part};
use glam::{DMat3, DVec3};
use rapier3d::geometry::SharedShape;
use rapier3d::math::{Matrix, Pose as RPose, Rotation, Vector};
use rapier3d::parry::bounding_volume::Aabb;
use rapier3d::parry::mass_properties::MassProperties;
use rapier3d::parry::shape::{ConvexPolyhedron, TriMesh, TriMeshFlags};
use rapier3d::parry::transformation::vhacd::{VHACD, VHACDParameters};
use rapier3d::parry::transformation::voxelization::VoxelSet;

/// Lightest dynamic body handed to the solver.
const MIN_MASS_KG: f64 = 0.001;
/// A mesh filling at least this fraction of its convex hull is simulated as that hull.
const CONVEX_FILL: f64 = 0.985;

/// Collision shape of a part in its local frame.
#[derive(Clone)]
pub(crate) struct PartShape {
    /// For the physics world.
    pub meters: SharedShape,
    /// For geometric queries: Parry's tolerances suit features of this scale.
    pub millimeters: SharedShape,
    /// Tight local-frame bounding box of `millimeters`, used for fast triangle-vs-OBB culling.
    pub local_aabb_mm: Aabb,
    /// Farthest distance (mm) from the local origin/COM bounding box corner, for angular reach.
    pub bounding_radius_mm: f32,
}

/// Result of building a part's collision shape, including the actual shape kind and any fallback warning.
pub(crate) struct BuiltCollider {
    pub shape: Option<PartShape>,
    pub actual_kind: &'static str,
    pub warning: Option<String>,
}

impl PartShape {
    /// Builds the collision shape for `part`, recording the actual collider kind produced and any
    /// fallback or unbuildable-geometry warning.
    pub fn build(part: &Part) -> BuiltCollider {
        let (millimeters, actual_kind, mut warning) = build_shape_with_kind(part);
        let Some(millimeters) = millimeters else {
            return BuiltCollider {
                shape: None,
                actual_kind: "none",
                warning: Some(format!(
                    "part '{}' has no usable collision geometry and will pass through other parts",
                    part.name
                )),
            };
        };
        let local_aabb_mm = millimeters.compute_local_aabb();
        let bounding_radius_mm = local_aabb_mm.half_extents().length();
        let Some(meters) = millimeters.scale_dyn(Vector::splat(SCALE), 32) else {
            return BuiltCollider {
                shape: None,
                actual_kind: "none",
                warning: Some(format!(
                    "part '{}' collider could not be scaled to solver units and will pass through other parts",
                    part.name
                )),
            };
        };
        if !part.fixed && matches!(part.collider_hint, ColliderHint::TriMesh) {
            warning = Some(format!(
                "part '{}' requested collider \"trimesh\" on a dynamic body; dynamic bodies require volumetric colliders, so it fell back to \"{actual_kind}\"",
                part.name
            ));
        }
        BuiltCollider {
            shape: Some(Self {
                meters: SharedShape(meters.into()),
                millimeters,
                local_aabb_mm,
                bounding_radius_mm,
            }),
            actual_kind,
            warning,
        }
    }

    /// Returns `None` when the part has no geometry to collide with.
    #[cfg(test)]
    pub fn of(part: &Part) -> Option<Self> {
        Self::build(part).shape
    }
}

#[cfg(test)]
fn build_shape(part: &Part) -> Option<SharedShape> {
    build_shape_with_kind(part).0
}

fn build_shape_with_kind(part: &Part) -> (Option<SharedShape>, &'static str, Option<String>) {
    let mesh = WeldedMesh::new(&part.mesh);
    let primary: Option<(SharedShape, &'static str)> = match &part.collider_hint {
        ColliderHint::CompoundConvex(hulls) => compound(
            hulls
                .iter()
                .filter_map(|points| hull_shape(points.iter().map(|&p| vector(p)))),
        )
        .map(|s| (s, "compound_convex")),
        ColliderHint::ConvexHull => None,
        ColliderHint::Box { half_extents } => {
            let half = vector(*half_extents).abs();
            Some((
                placed(
                    &mesh,
                    Rotation::IDENTITY,
                    SharedShape::cuboid(half.x, half.y, half.z),
                ),
                "box",
            ))
        }
        ColliderHint::Cylinder {
            half_height,
            radius,
        } => {
            let rotation = cylinder_axis_rotation(&mesh, *half_height, *radius);
            let shape = SharedShape::cylinder(half_height.abs(), radius.abs());
            Some((placed(&mesh, rotation, shape), "cylinder"))
        }
        // A triangle mesh is a hollow surface: exact for immovable parts, down to the smallest bore
        // or slot, while moving parts need a volumetric shape to be pushed out of an overlap.
        ColliderHint::AutoVhacd | ColliderHint::TriMesh => {
            if part.fixed {
                triangle_shape(&mesh).map(|s| (s, "trimesh"))
            } else if is_nearly_convex(&mesh) {
                None
            } else {
                decomposed_shape(&mesh).map(|s| (s, "vhacd"))
            }
        }
    };
    if let Some((shape, kind)) = primary {
        return (Some(shape), kind, None);
    }
    let fallback_warning = match &part.collider_hint {
        ColliderHint::CompoundConvex(_) => Some(format!(
            "part '{}' compound_convex collider had no valid convex pieces; fell back to \"convex_hull\"",
            part.name
        )),
        ColliderHint::TriMesh if part.fixed => Some(format!(
            "part '{}' trimesh collider could not be built; fell back to \"convex_hull\"",
            part.name
        )),
        _ => None,
    };
    match hull_shape(mesh.positions.iter().copied()) {
        Some(shape) => (Some(shape), "convex_hull", fallback_warning),
        None => (None, "none", None),
    }
}

fn hull_shape(points: impl Iterator<Item = Vector>) -> Option<SharedShape> {
    let points: Vec<Vector> = points.collect();
    ConvexPolyhedron::from_convex_hull(&points).map(SharedShape::new)
}

fn compound(shapes: impl Iterator<Item = SharedShape>) -> Option<SharedShape> {
    let mut parts: Vec<_> = shapes.map(|shape| (RPose::IDENTITY, shape)).collect();
    match parts.len() {
        0 => None,
        1 => parts.pop().map(|(_, shape)| shape),
        _ => Some(SharedShape::compound(parts)),
    }
}

fn triangle_shape(mesh: &WeldedMesh) -> Option<SharedShape> {
    let flags = TriMeshFlags::ORIENTED | TriMeshFlags::FIX_INTERNAL_EDGES;
    TriMesh::with_flags(mesh.positions.clone(), mesh.indices.clone(), flags)
        .ok()
        .map(SharedShape::new)
}

/// Approximate convex decomposition of a concave mesh.
fn decomposed_shape(mesh: &WeldedMesh) -> Option<SharedShape> {
    let params = VHACDParameters {
        concavity: 0.004,
        resolution: 72,
        max_convex_hulls: 64,
        ..Default::default()
    };
    let decomposition = VHACD::decompose(&params, &mesh.positions, &mesh.indices, false);
    let faces = axis_aligned_faces(mesh);
    compound(
        decomposition
            .voxel_parts()
            .iter()
            .filter_map(|piece| hull_shape(mesh_inside(mesh, &piece_bounds(piece, &faces)?))),
    )
}

/// Coordinates along each axis at which the mesh has faces perpendicular to that axis.
fn axis_aligned_faces(mesh: &WeldedMesh) -> [Vec<f32>; 3] {
    std::array::from_fn(|axis| {
        mesh.indices
            .iter()
            .filter_map(|triangle| {
                let [a, b, c] = triangle.map(|i| mesh.positions[i as usize][axis]);
                ((a - b).abs() < 1e-3 && (a - c).abs() < 1e-3).then_some(a)
            })
            .collect()
    })
}

/// Box that cuts a piece out of the mesh.
///
/// V-HACD only cuts along voxel boundaries perpendicular to an axis, so a cut meant to separate a
/// wall from a floor misses the floor's surface by up to a voxel. Moving each side of the box to
/// the nearest face of the mesh within that distance keeps such surfaces exact.
fn piece_bounds(piece: &VoxelSet, faces: &[Vec<f32>; 3]) -> Option<Aabb> {
    let centers = piece.voxels().iter().map(|v| piece.get_voxel_point(v));
    let (low, high) = centers.fold(
        (Vector::INFINITY, Vector::NEG_INFINITY),
        |(low, high), center| (low.min(center), high.max(center)),
    );
    let snapped = |corner: Vector| {
        Vector::from_array(std::array::from_fn(|axis| {
            let side = corner[axis];
            faces[axis]
                .iter()
                .copied()
                .min_by(|a, b| (a - side).abs().total_cmp(&(b - side).abs()))
                .filter(|face| (face - side).abs() <= piece.scale)
                .unwrap_or(side)
        }))
    };
    let half = Vector::splat(0.5 * piece.scale);
    let bounds = Aabb::new(snapped(low - half), snapped(high + half));
    let is_solid = low.is_finite() && bounds.extents().min_element() > 0.0;
    is_solid.then_some(bounds)
}

/// Corners of all mesh triangles after clipping them to a box.
fn mesh_inside<'a>(mesh: &'a WeldedMesh, bounds: &'a Aabb) -> impl Iterator<Item = Vector> + 'a {
    let mut workspace = Vec::new();
    mesh.indices.iter().flat_map(move |triangle| {
        let mut polygon = triangle.map(|i| mesh.positions[i as usize]).to_vec();
        bounds.clip_polygon_with_workspace(&mut polygon, &mut workspace);
        polygon
    })
}

fn is_nearly_convex(mesh: &WeldedMesh) -> bool {
    if mesh.indices.len() <= 4 {
        return true;
    }
    let Ok((positions, indices)) =
        rapier3d::parry::transformation::try_convex_hull(&mesh.positions)
    else {
        return true;
    };
    let hull = WeldedMesh { positions, indices }.volume_moments().volume;
    mesh.volume_moments().volume >= CONVEX_FILL * hull.abs()
}

/// Centers a primitive on the part's local bounding box.
fn placed(mesh: &WeldedMesh, rotation: Rotation, shape: SharedShape) -> SharedShape {
    let center = if mesh.is_empty() {
        Vector::ZERO
    } else {
        mesh.bounds().center()
    };
    SharedShape::compound(vec![(RPose::from_parts(center, rotation), shape)])
}

/// Rotation taking Parry's Y-aligned cylinder onto the bounding-box axis that best matches the
/// hinted dimensions, preferring Z.
fn cylinder_axis_rotation(mesh: &WeldedMesh, half_height: f32, radius: f32) -> Rotation {
    use std::f32::consts::FRAC_PI_2;
    if mesh.is_empty() {
        return Rotation::from_rotation_x(FRAC_PI_2);
    }
    let size = mesh.bounds().extents().to_array();
    let mismatch = |axis: usize| -> f32 {
        (0..3)
            .map(|k| {
                let expected = if k == axis { half_height } else { radius };
                (size[k] - 2.0 * expected).abs()
            })
            .sum()
    };
    let mut best = 2;
    for axis in [0, 1] {
        if mismatch(axis) < mismatch(best) - 1e-3 {
            best = axis;
        }
    }
    match best {
        0 => Rotation::from_rotation_z(FRAC_PI_2),
        1 => Rotation::IDENTITY,
        _ => Rotation::from_rotation_x(FRAC_PI_2),
    }
}

/// Mass, center of mass and inertia tensor about it, in the part's local frame (kg, m).
#[derive(Clone, Copy, Debug)]
pub(crate) struct BodyMass {
    pub mass: f64,
    pub com: DVec3,
    pub inertia: DMat3,
}

impl BodyMass {
    /// Distributes the part's mass uniformly over its exact mesh volume, or over its collision
    /// shape (in meters) when the mesh does not enclose one.
    pub fn of(part: &Part, shape: &SharedShape) -> Self {
        let grams = part.stats.mass_g as f64;
        let mass = if grams.is_finite() {
            (grams / 1000.0).max(MIN_MASS_KG)
        } else {
            MIN_MASS_KG
        };
        let moments = WeldedMesh::new(&part.mesh).volume_moments();
        if moments.volume > 1e-6 {
            let scale = SCALE as f64;
            return Self {
                mass,
                com: moments.centroid * scale,
                inertia: moments.inertia * (mass / moments.volume * scale * scale),
            };
        }
        let mut props = shape.mass_properties(1.0);
        props.set_mass(mass as f32, true);
        let inertia = props.reconstruct_inertia_matrix();
        Self {
            mass,
            com: crate::convert::dvec(props.local_com),
            inertia: DMat3::from_cols(
                crate::convert::dvec(inertia.x_axis),
                crate::convert::dvec(inertia.y_axis),
                crate::convert::dvec(inertia.z_axis),
            ),
        }
    }

    pub fn to_rapier(self) -> MassProperties {
        // Diagonalizing a tensor of order one keeps the single-precision eigen solver accurate for
        // gram-scale parts whose inertia is around 1e-8 kg·m².
        let trace = self.inertia.x_axis.x + self.inertia.y_axis.y + self.inertia.z_axis.z;
        if trace <= 0.0 {
            return MassProperties::new(from_dvec(self.com), self.mass as f32, Vector::ZERO);
        }
        let unit = self.inertia * (1.0 / trace);
        let unit = Matrix::from_cols(
            from_dvec(unit.x_axis),
            from_dvec(unit.y_axis),
            from_dvec(unit.z_axis),
        );
        let props =
            MassProperties::with_inertia_matrix(from_dvec(self.com), self.mass as f32, unit);
        MassProperties::with_principal_inertia_frame(
            props.local_com,
            self.mass as f32,
            props.principal_inertia() * trace as f32,
            props.principal_inertia_local_frame,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_meshes::{box_mesh, gear, grid_solid, part, u_channel_mesh};

    fn contains(shape: &SharedShape, mm: [f32; 3]) -> bool {
        shape.contains_local_point(vector(mm))
    }

    #[test]
    fn concave_part_keeps_its_cutout_open() {
        let mut channel = part("channel", u_channel_mesh());
        for fixed in [false, true] {
            channel.fixed = fixed;
            let shape = build_shape(&channel).unwrap();
            assert!(!contains(&shape, [0.0, 0.0, 20.0]), "fixed={fixed}");
        }
        channel.fixed = false;
        let shape = build_shape(&channel).unwrap();
        assert!(contains(&shape, [-17.5, 0.0, 20.0]));
        for x in [-14.9, -7.0, 0.0, 7.0, 14.9] {
            assert!(contains(&shape, [x, 0.0, 4.99]), "floor at {x}");
            assert!(!contains(&shape, [x, 0.0, 5.01]), "floor at {x}");
        }
    }

    #[test]
    fn convex_mesh_uses_a_single_hull() {
        let shape = build_shape(&part("box", box_mesh([0.0; 3], [10.0, 20.0, 5.0]))).unwrap();
        assert!(shape.as_convex_polyhedron().is_some());
    }

    #[test]
    fn gear_hint_builds_one_hull_per_tooth_plus_hub() {
        let shape = build_shape(&gear("g", 16, 2.0, 8.0, 0.0, 0.1)).unwrap();
        assert_eq!(shape.as_compound().unwrap().shapes().len(), 17);
    }

    #[test]
    fn cylinder_hint_follows_the_mesh_axis_and_center() {
        let mut p = part("rod", box_mesh([0.0, -2.0, 8.0], [40.0, 2.0, 12.0]));
        p.collider_hint = ColliderHint::Cylinder {
            half_height: 20.0,
            radius: 2.0,
        };
        let shape = build_shape(&p).unwrap();
        assert!(contains(&shape, [39.0, 0.0, 10.0]));
        assert!(!contains(&shape, [20.0, 0.0, 15.0]));
    }

    #[test]
    fn meter_shape_is_the_scaled_millimeter_shape() {
        let mut boxed = part("box", box_mesh([10.0, 0.0, 0.0], [30.0, 8.0, 6.0]));
        boxed.collider_hint = ColliderHint::Box {
            half_extents: [10.0, 4.0, 3.0],
        };
        let mut channel = part("channel", u_channel_mesh());
        channel.fixed = true;
        for part in [boxed, channel, gear("g", 16, 2.0, 8.0, 0.0, 0.1)] {
            let shape = PartShape::of(&part).unwrap();
            let (m, mm) = (
                shape.meters.compute_local_aabb(),
                shape.millimeters.compute_local_aabb(),
            );
            assert!((m.mins / SCALE - mm.mins).length() < 1e-3, "{m:?} {mm:?}");
            assert!((m.maxs / SCALE - mm.maxs).length() < 1e-3, "{m:?} {mm:?}");
        }
    }

    #[test]
    fn mass_properties_match_a_solid_box() {
        let mut p = part("box", box_mesh([0.0; 3], [20.0, 30.0, 40.0]));
        p.stats.mass_g = 60.0;
        let shape = PartShape::of(&p).unwrap();
        let props = BodyMass::of(&p, &shape.meters).to_rapier();
        assert!((props.mass() - 0.06).abs() < 1e-6);
        assert!((props.local_com - Vector::new(0.01, 0.015, 0.02)).length() < 1e-6);
        let ixx = props.reconstruct_inertia_matrix().x_axis.x;
        let expected = 0.06 / 12.0 * (0.03_f32.powi(2) + 0.04_f32.powi(2));
        assert!((ixx / expected - 1.0).abs() < 1e-3, "{ixx} vs {expected}");
    }

    #[test]
    fn small_bore_stays_open_in_a_fixed_plate() {
        // The bore takes away 0.2 % of the plate.
        let bored = grid_solid(
            &[-50.0, -2.0, 2.0, 50.0],
            &[-50.0, -2.0, 2.0, 50.0],
            &[0.0, 5.0],
            |i, j, _| (i, j) != (1, 1),
        );
        let mut plate = part("plate", bored);
        plate.fixed = true;
        for hint in [ColliderHint::AutoVhacd, ColliderHint::TriMesh] {
            plate.collider_hint = hint;
            let shape = build_shape(&plate).unwrap();
            assert!(!contains(&shape, [0.0, 0.0, 2.5]));
            assert!(contains(&shape, [10.0, 0.0, 2.5]));
        }
    }
}
