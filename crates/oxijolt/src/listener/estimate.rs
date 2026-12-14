//! Jolt's estimate of a new contact's impulses (`EstimateCollisionResponse`), for impact sounds
//! and damage.

use oxijolt_sys::*;

use crate::Vec3;

/// What Jolt estimates a new contact does to its two bodies, before the solver runs (Jolt
/// `EstimateCollisionResponse`), from [`ContactEvent::Added`](crate::ContactEvent::Added) when
/// [`EventSettings::collision_estimates`](crate::EventSettings::collision_estimates) is on.
///
/// Jolt solves the contact of the two bodies alone, with the contact's friction, restitution,
/// mass and inertia scales and surface velocities, and the world's restitution threshold and
/// velocity iterations. It leaves out other contacts and constraints, locked axes and speed
/// limits. It bounces the velocity that the step's gravity and forces
/// have already changed, while the solver takes that change out of the bounce, so under gravity
/// the estimated rebound is faster by `restitution · g · dt` along the normal. A speculative
/// contact (negative penetration depth) is estimated as if the bodies touched. A contact found
/// in the continuous collision stage is estimated from the velocities after the step's solve,
/// at the time-of-impact points, which makes its angular part approximate.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub struct CollisionEstimate {
    /// Linear velocity of body 1 after the impact, m/s.
    pub linear_velocity1: Vec3,
    /// Angular velocity of body 1 after the impact, rad/s.
    pub angular_velocity1: Vec3,
    /// Linear velocity of body 2 after the impact, m/s.
    pub linear_velocity2: Vec3,
    /// Angular velocity of body 2 after the impact, rad/s.
    pub angular_velocity2: Vec3,
    /// Impulse along the contact normal at each point of the manifold, in the order of
    /// [`ContactManifold::points`](crate::ContactManifold::points), N·s. Their sum is the
    /// impact's total normal impulse.
    pub contact_impulses: Vec<f32>,
    /// First friction direction, a unit vector perpendicular to the normal.
    pub tangent1: Vec3,
    /// Second friction direction, `normal × tangent1`.
    pub tangent2: Vec3,
    /// Friction impulse on body 2 along `tangent1`, N·s.
    pub friction_impulse1: f32,
    /// Friction impulse on body 2 along `tangent2`, N·s.
    pub friction_impulse2: f32,
    /// Friction impulse about the normal, N·m·s.
    pub angular_friction_impulse: f32,
}

/// The world's solver settings the estimate uses (Jolt `PhysicsSettings`).
#[derive(Clone, Copy, Debug)]
pub(super) struct SolverSettings {
    pub(super) min_velocity_for_restitution: f32,
    pub(super) num_velocity_steps: u32,
}

/// joltc's estimation result, zeroed when created; dropping it frees the impulse array joltc
/// allocated, exactly once, also while unwinding.
struct EstimationResult(JPH_CollisionEstimationResult);

impl EstimationResult {
    fn new() -> Self {
        // SAFETY: an all-zero `JPH_CollisionEstimationResult` is valid: floats, a count of 0 and
        // a null pointer, which `JPH_CollisionEstimationResult_FreeMembers` leaves alone.
        Self(unsafe { std::mem::zeroed() })
    }

    /// The contact impulses joltc wrote.
    fn contact_impulses(&self) -> Vec<f32> {
        let result = &self.0;
        if result.contactImpulseCount == 0 || result.contactImpulses.is_null() {
            return Vec::new();
        }
        // SAFETY: joltc allocated `contactImpulseCount` floats at `contactImpulses` and copied
        // Jolt's impulses into them (`JPH_EstimateCollisionResponse`); they live until `drop`.
        unsafe {
            std::slice::from_raw_parts(result.contactImpulses, result.contactImpulseCount as usize)
        }
        .to_vec()
    }
}

impl Drop for EstimationResult {
    fn drop(&mut self) {
        #[cfg(test)]
        tests::FREED.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
        // SAFETY: the result is zeroed or filled by one `JPH_EstimateCollisionResponse`, so its
        // impulse array is null with count 0 or joltc's own `malloc`; it is freed only here.
        unsafe { JPH_CollisionEstimationResult_FreeMembers(&mut self.0) };
    }
}

/// Jolt 5.6's `GetNormalizedPerpendicular` and `normal × tangent1` for a unit normal.
fn tangents(n: Vec3) -> (Vec3, Vec3) {
    let xx = n.x * n.x;
    let yy = n.y * n.y;
    let length = (xx.max(yy) + n.z * n.z).sqrt();
    let t = if xx > yy {
        Vec3::new(n.z / length, 0.0, (0.0 - n.x) / length)
    } else {
        Vec3::new(0.0, n.z / length, (0.0 - n.y) / length)
    };
    let second = Vec3::new(
        n.y * t.z - n.z * t.y,
        n.z * t.x - n.x * t.z,
        n.x * t.y - n.y * t.x,
    );
    (t, second)
}

/// Jolt's estimate for the new contact `manifold` between `body1` and `body2`, resolved with
/// `settings`; `None` for a sensor contact or a manifold without points.
///
/// # Safety
/// The arguments are the live bodies and native manifold of a joltc `OnContactAdded` callback.
/// Jolt calls it from one of two jobs, both with body access `Read, Read`, and no job writes
/// velocities while either runs, so the bodies' velocities, masses and inertias stay as Jolt
/// reads them:
/// - discrete: `JobFindCollisions` (`PhysicsSystem.cpp:897`) runs after gravity is applied and
///   before the velocity solve;
/// - continuous: `JobFindCCDContacts` (`:1786`) runs after the solve and the velocity
///   integration, and `JobResolveCCDContacts`, which writes the bodies, depends on every such job
///   (`:1727`).
pub(super) unsafe fn estimate(
    body1: *const JPH_Body,
    body2: *const JPH_Body,
    manifold: *const JPH_ContactManifold,
    normal: Vec3,
    settings: &JPH_ContactSettings,
    solver: SolverSettings,
) -> Option<CollisionEstimate> {
    if settings.isSensor != 0 {
        return None;
    }
    // SAFETY: the manifold is live (contract); the getter only reads it.
    if unsafe { JPH_ContactManifold_GetPointCount(manifold) } == 0 {
        return None;
    }
    let mut result = EstimationResult::new();
    #[cfg(test)]
    tests::CREATED.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
    // SAFETY: the bodies and the manifold are Jolt's own, live for the callback (contract), and
    // Jolt's manifold has as many points on body 2 as on body 1, which Jolt asserts. `result` is
    // a live, zeroed result, which the guard frees. joltc only reads the borrowed settings.
    unsafe {
        JPH_EstimateCollisionResponse(
            body1,
            body2,
            manifold,
            settings,
            solver.min_velocity_for_restitution,
            solver.num_velocity_steps,
            &mut result.0,
        );
    }
    #[cfg(test)]
    tests::panic_if_asked();
    let r = &result.0;
    let (tangent1, tangent2) = tangents(normal);
    let friction = Vec3::from_jph(r.frictionImpulse);
    Some(CollisionEstimate {
        linear_velocity1: Vec3::from_jph(r.linearVelocity1),
        angular_velocity1: Vec3::from_jph(r.angularVelocity1),
        linear_velocity2: Vec3::from_jph(r.linearVelocity2),
        angular_velocity2: Vec3::from_jph(r.angularVelocity2),
        contact_impulses: result.contact_impulses(),
        tangent1,
        tangent2,
        friction_impulse1: friction.dot(tangent1),
        friction_impulse2: friction.dot(tangent2),
        angular_friction_impulse: r.angularFrictionImpulse,
    })
}

#[cfg(test)]
pub(super) mod tests {
    use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

    /// Estimation results created and freed, for the unwinding test.
    pub(crate) static CREATED: AtomicUsize = AtomicUsize::new(0);
    pub(crate) static FREED: AtomicUsize = AtomicUsize::new(0);
    /// Makes the copy of an estimate panic, for the unwinding test.
    pub(crate) static PANIC_WHILE_COPYING: AtomicBool = AtomicBool::new(false);

    pub(super) fn panic_if_asked() {
        if PANIC_WHILE_COPYING.load(Ordering::SeqCst) {
            panic!("injected estimate copy panic");
        }
    }
}
