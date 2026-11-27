use macroquad::prelude::*;

use super::{
    obstacles::{CarCollider, CarPose},
    physics::{Car, STEP},
    suspension::Axles,
    terrain::Terrain,
};

const CONTACT_MARGIN: f32 = 0.002;
const FRICTION: f32 = 0.45;
const SOLVER_PASSES: usize = 6;
#[derive(Clone, Copy, Default)]
pub(super) struct BodyContact {
    pub load: f32,
    pub penetration: f32,
}

#[derive(Clone, Copy)]
struct Contact {
    arm: Vec3,
    normal: Vec3,
    depth: f32,
    normal_impulse: f32,
    friction_impulse: Vec3,
}

pub(super) fn solve_body_contact(
    car: &mut Car,
    terrain: &Terrain,
    collider: &CarCollider,
    axles: Axles,
    previous: CarPose,
) -> (BodyContact, f32) {
    let pose = car.pose();
    let chassis = axles.chassis;
    let inverse_mass = chassis.inverse_mass();
    let rotation = pose.rotation;
    let center = pose.position + rotation * axles.center_of_mass;
    let mut contacts = [None::<Contact>; 4];
    let mut lift = 0.0_f32;
    let mut penetration = 0.0_f32;
    for &local in collider.body_points() {
        let point = pose.position + rotation * local;
        let prior_height = previous.position.y + (previous.rotation * local).y;
        let Some(ground) = terrain.ground(point.xz(), prior_height) else {
            continue;
        };
        let vertical_depth = ground.height - point.y;
        let depth = vertical_depth * ground.normal.y;
        if depth < -CONTACT_MARGIN {
            continue;
        }
        lift = lift.max(vertical_depth);
        penetration = penetration.max(depth);
        // One contact per quarter of the shell keeps rows of nearby vertices
        // from multiplying the stiffness and supports a resting roof at both ends.
        let region = usize::from(local.x < axles.center_of_mass.x)
            + 2 * usize::from(local.z < axles.center_of_mass.z);
        if contacts[region].is_none_or(|contact| depth > contact.depth) {
            contacts[region] = Some(Contact {
                arm: point - center,
                normal: ground.normal,
                depth,
                normal_impulse: 0.0,
                friction_impulse: Vec3::ZERO,
            });
        }
    }

    if contacts.iter().all(Option::is_none) {
        return (BodyContact::default(), 0.0);
    }

    let mut velocity = vec3(car.velocity.x, car.vertical_speed, car.velocity.y);
    let mut omega = rotation * car.angular_speed;
    for _ in 0..SOLVER_PASSES {
        for contact in contacts.iter_mut().flatten() {
            let Contact { arm, normal, .. } = *contact;
            let normal_speed = (velocity + omega.cross(arm)).dot(normal);
            let next = (contact.normal_impulse
                - normal_speed / chassis.inverse_mass_at(rotation, arm, normal))
            .max(0.0);
            let impulse = normal * (next - contact.normal_impulse);
            contact.normal_impulse = next;
            velocity += inverse_mass * impulse;
            omega += chassis.inverse_inertia(rotation, arm.cross(impulse));

            let speed = velocity + omega.cross(arm);
            let tangent = speed - normal * speed.dot(normal);
            let direction = tangent.normalize_or_zero();
            let mut friction = contact.friction_impulse;
            if direction != Vec3::ZERO {
                friction -= tangent / chassis.inverse_mass_at(rotation, arm, direction);
            }
            friction = friction.clamp_length_max(FRICTION * contact.normal_impulse);
            let impulse = friction - contact.friction_impulse;
            contact.friction_impulse = friction;
            velocity += inverse_mass * impulse;
            omega += chassis.inverse_inertia(rotation, arm.cross(impulse));
        }
    }
    car.velocity = velocity.xz();
    car.vertical_speed = velocity.y;
    car.angular_speed = rotation.conjugate() * omega;
    let sum = contacts
        .iter()
        .flatten()
        .map(|contact| contact.normal_impulse)
        .sum::<f32>();
    if let Some(contact) = contacts
        .iter()
        .flatten()
        .max_by(|a, b| a.normal_impulse.total_cmp(&b.normal_impulse))
    {
        car.impacts.ground.record(
            sum * (inverse_mass * contact.normal).length(),
            (rotation.conjugate() * contact.arm).x,
            center + contact.arm,
        );
    }
    let load = sum / STEP;
    // Remove the remaining overlap separately so it cannot add rebound energy.
    (
        BodyContact { load, penetration },
        (lift - CONTACT_MARGIN).max(0.0),
    )
}
