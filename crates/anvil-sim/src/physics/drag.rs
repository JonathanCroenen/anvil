//! A damped spring that pulls a point of a part towards a target, for dragging parts by hand.

use super::GRAVITY;
use crate::colliders::BodyMass;
use crate::convert::dvec;
use crate::drivetrain::Load;
use glam::{DMat3, DVec3};
use rapier3d::dynamics::RigidBody;

/// Strongest pull on parts that weigh less than a third of it.
const MAX_FORCE_N: f64 = 25.0;
/// Strongest pull on heavier parts, as a multiple of their weight, so that all can be lifted.
const MAX_LIFT_G: f64 = 3.0;
/// Bounds the pull on light parts, which 25 N would throw rather than drag.
const MAX_ACCELERATION_M_S2: f64 = 1000.0;

#[derive(Clone, Debug)]
pub(super) struct SpringDrag {
    pub body: usize,
    /// The point that is pulled, in the part's frame (m).
    pub anchor: DVec3,
    /// Where it is pulled to, in world space (m).
    pub target: DVec3,
    /// N/m.
    pub stiffness: f64,
    pub damping_ratio: f64,
}

impl SpringDrag {
    /// Pull on the part during the next `dt` seconds.
    ///
    /// The spring and its damper act on the position and velocity that the anchor has at the end of
    /// the step. An explicit spring would throw light parts around, because it can reverse their
    /// velocity several times over within a single step.
    pub fn load(&self, body: &RigidBody, mass: &BodyMass, gravity: bool, dt: f64) -> Load {
        let rotation = body.position().rotation;
        let rotation = DMat3::from_quat(glam::DQuat::from_xyzw(
            f64::from(rotation.x),
            f64::from(rotation.y),
            f64::from(rotation.z),
            f64::from(rotation.w),
        ));
        let lever = rotation * (self.anchor - mass.com);
        let anchor = dvec(body.center_of_mass()) + lever;
        let spin = dvec(body.angvel());
        let weight = if gravity { dvec(GRAVITY) } else { DVec3::ZERO };
        let velocity = dvec(body.linvel()) + spin.cross(lever) + weight * dt;

        let inertia = rotation * mass.inertia * rotation.transpose();
        let compliance = compliance(mass.mass, &inertia, lever);
        let damping = 2.0 * self.damping_ratio * (self.stiffness * mass.mass).sqrt();
        let stretch = self.target - anchor - velocity * dt;
        let response = (damping + self.stiffness * dt) * dt;
        let force = (DMat3::IDENTITY + compliance * response).inverse()
            * (stretch * self.stiffness - velocity * damping);
        let strongest = MAX_FORCE_N
            .max(MAX_LIFT_G * mass.mass * dvec(GRAVITY).length())
            .min(MAX_ACCELERATION_M_S2 * mass.mass);
        let force = force.clamp_length_max(strongest);

        // The spring alone would leave the part swinging around its anchor.
        let rate = self.damping_ratio * (self.stiffness / mass.mass).sqrt();
        Load {
            force,
            torque: lever.cross(force) - inertia * spin * (rate / (1.0 + rate * dt)),
        }
    }
}

/// Acceleration of a point of a free body per unit of force on that point.
fn compliance(mass: f64, inertia: &DMat3, lever: DVec3) -> DMat3 {
    let trace = inertia.x_axis.x + inertia.y_axis.y + inertia.z_axis.z;
    // Gram-scale parts have an inertia of some 1e-8 kg·m², whose determinant means nothing.
    let unit = *inertia * (1.0 / trace.max(f64::MIN_POSITIVE));
    let turning = if unit.determinant() > 1.0e-9 {
        unit.inverse() * (1.0 / trace)
    } else {
        // Rapier does not turn a body without inertia either.
        DMat3::ZERO
    };
    let column = |axis: DVec3| axis / mass + (turning * lever.cross(axis)).cross(lever);
    DMat3::from_cols(column(DVec3::X), column(DVec3::Y), column(DVec3::Z))
}
