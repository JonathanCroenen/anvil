//! A damped spring that pulls a point of a part towards a target, for dragging parts by hand.
//!
//! Each active drag is solved as a temporary force-based linear spring joint inside Rapier's
//! constraint solver so it couples accurately with revolute/prismatic joints, friction detents,
//! and contacts without free-body compliance under-predicting pull forces on light hinged parts.

use super::GRAVITY;
use crate::colliders::BodyMass;
use crate::convert::{dvec, from_dvec};
use glam::{DMat3, DVec3};
use rapier3d::dynamics::{
    GenericJoint, GenericJointBuilder, JointAxesMask, JointAxis, MotorModel, RigidBody,
    RigidBodyBuilder,
};
use rapier3d::math::{Pose as RPose, Vector};

/// Strongest pull on parts that weigh less than a third of it.
const MAX_FORCE_N: f64 = 25.0;
/// Strongest pull on heavier parts, as a multiple of their weight, so that all can be lifted.
const MAX_LIFT_G: f64 = 3.0;
/// Bounds the pull on free light parts, which 25 N would throw rather than drag.
const MAX_ACCELERATION_M_S2: f64 = 1000.0;
/// Upper bound on anchor distance (m) to keep Rapier's f32 solver strictly finite.
const MAX_STRETCH_M: f64 = 10.0;
/// Upper bound on spring stiffness (N/m) passed to Rapier's f32 joint motor.
const MAX_STIFFNESS_N_PER_M: f64 = 1.0e6;
/// Upper bound on spring damping (N*s/m) passed to Rapier's f32 joint motor.
const MAX_DAMPING_N_S_PER_M: f64 = 1.0e5;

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
    /// Builds a temporary fixed anchor body and a 3-axis force-based spring joint pulling
    /// `self.anchor` on `body` toward `self.target`.
    pub fn build_constraint(
        &self,
        body: &RigidBody,
        mass: &BodyMass,
        jointed: bool,
    ) -> (RigidBody, GenericJoint) {
        let mut strongest = MAX_FORCE_N.max(MAX_LIFT_G * mass.mass * dvec(GRAVITY).length());
        if !jointed {
            strongest = strongest.min(MAX_ACCELERATION_M_S2 * mass.mass);
        }
        // Keep the effective stiffness within a range whose critically damped brake matches
        // `strongest`, so huge stiffness inputs do not either overshoot or crawl at tiny speed.
        let stiffness = if !jointed && self.damping_ratio > 0.0 {
            self.stiffness.min(strongest / 0.002)
        } else {
            self.stiffness
        }
        .min(MAX_STIFFNESS_N_PER_M);
        let damping = (2.0 * self.damping_ratio * (stiffness * mass.mass).sqrt())
            .min(MAX_DAMPING_N_S_PER_M);

        let world_anchor = dvec(body.position().transform_point(from_dvec(self.anchor)));
        // Cap the virtual target distance so a saturated spring never swamps velocity damping.
        let max_stretch = if stiffness > 0.0 && damping > 0.0 {
            (strongest / stiffness).min(MAX_STRETCH_M)
        } else {
            MAX_STRETCH_M
        };
        let delta = (self.target - world_anchor).clamp_length_max(max_stretch);
        let clamped_target = world_anchor + delta;

        let anchor_body = RigidBodyBuilder::fixed()
            .translation(from_dvec(clamped_target))
            .build();
        let mut joint = GenericJointBuilder::new(JointAxesMask::empty())
            .local_frame1(RPose::IDENTITY)
            .local_frame2(RPose::from_translation(from_dvec(self.anchor)))
            .contacts_enabled(false);
        for axis in [JointAxis::LinX, JointAxis::LinY, JointAxis::LinZ] {
            joint = joint
                .motor_model(axis, MotorModel::ForceBased)
                .motor_position(axis, 0.0, stiffness as f32, damping as f32)
                .motor_max_force(axis, strongest as f32);
        }
        (anchor_body, joint.build())
    }

    /// Angular velocity damping torque so a free part held by a corner hangs still without swinging.
    pub fn angular_damping(&self, body: &RigidBody, mass: &BodyMass, dt: f64) -> Vector {
        if self.damping_ratio <= 0.0 || self.stiffness <= 0.0 || mass.mass <= 0.0 {
            return Vector::ZERO;
        }
        let rotation = body.position().rotation;
        let rotation = DMat3::from_quat(glam::DQuat::from_xyzw(
            f64::from(rotation.x),
            f64::from(rotation.y),
            f64::from(rotation.z),
            f64::from(rotation.w),
        ));
        let inertia = rotation * mass.inertia * rotation.transpose();
        let spin = dvec(body.angvel());
        let stiffness = self.stiffness.min(MAX_STIFFNESS_N_PER_M);
        let rate = self.damping_ratio * (stiffness / mass.mass).sqrt();
        let torque = -inertia * spin * (rate / (1.0 + rate * dt));
        from_dvec(torque)
    }
}
