//! Conversions between `anvil-core` values (mm, plain arrays) and Rapier/Parry math types.

use anvil_core::Pose;
use rapier3d::math::{Pose as RPose, Rotation, Vector};

/// Meters per millimeter.
pub(crate) const SCALE: f32 = 0.001;

pub(crate) fn vector(v: [f32; 3]) -> Vector {
    Vector::from_array(v)
}

pub(crate) fn dvec(v: Vector) -> glam::DVec3 {
    glam::DVec3::new(v.x as f64, v.y as f64, v.z as f64)
}

pub(crate) fn from_dvec(v: glam::DVec3) -> Vector {
    Vector::new(v.x as f32, v.y as f32, v.z as f32)
}

/// Rigid transform with its translation still in millimeters, for geometric queries.
pub(crate) fn pose_mm(pose: &Pose) -> RPose {
    let q = Rotation::from_array(pose.rotation);
    let rotation = if q.is_finite() && q.length_squared() > 1e-12 {
        q.normalize()
    } else {
        Rotation::IDENTITY
    };
    RPose::from_parts(vector(pose.position), rotation)
}

/// Rigid transform in meters, for the physics world.
pub(crate) fn pose_to_meters(pose: &Pose) -> RPose {
    let p = pose_mm(pose);
    RPose::from_parts(p.translation * SCALE, p.rotation)
}

pub(crate) fn pose_from_meters(pose: &RPose) -> Pose {
    Pose {
        position: (pose.translation / SCALE).to_array(),
        rotation: pose.rotation.to_array(),
    }
}
