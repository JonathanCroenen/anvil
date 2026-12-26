//! Forces that contacts exerted on the parts during the last step.

use crate::convert::dvec;
use crate::drivetrain::Load;
use rapier3d::prelude::{ColliderHandle, PhysicsWorld};

/// Contact load on each of `count` parts, averaged over the last step of `dt` seconds.
/// `part_of` maps a collider to its part, or `None` for the ground.
pub(super) fn contact_loads(
    world: &PhysicsWorld,
    count: usize,
    part_of: impl Fn(ColliderHandle) -> Option<usize>,
    dt: f64,
) -> Vec<Load> {
    let mut loads = vec![Load::default(); count];
    for pair in world.narrow_phase.contact_pairs() {
        let parts = [part_of(pair.collider1), part_of(pair.collider2)];
        for manifold in pair.solver_manifolds() {
            let normal = dvec(manifold.data.normal);
            for contact in &manifold.points {
                let data = &contact.data;
                // The friction direction is only stored with the impulse of the last substep.
                let last_friction = dvec(data.warmstart_tangent_world);
                let friction =
                    last_friction.normalize_or_zero() * f64::from(data.tangent_impulse.norm());
                let force = (friction - normal * f64::from(data.impulse)) / dt;
                let arms = [data.solver_dp1, data.solver_dp2];
                for ((part, arm), side) in parts.iter().zip(arms).zip([1.0, -1.0]) {
                    if let Some(part) = *part {
                        loads[part].force += force * side;
                        loads[part].torque += dvec(arm).cross(force * side);
                    }
                }
            }
        }
    }
    loads
}
