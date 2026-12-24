use glam::*;

use super::{
    obstacles::{CarCollider, CarPose},
    physics::{Car, STEP},
    suspension::Axles,
    terrain::{SurfaceKind, Terrain},
};

const CONTACT_MARGIN: f32 = 0.002;
const SOLVER_PASSES: usize = 6;
const MAX_OVERHANG_STEP_M: f32 = 0.75;
const MIN_GROUND_NORMAL_Y: f32 = 0.35;

fn body_friction_for_surface(surface: u16) -> f32 {
    match SurfaceKind::from_id(surface) {
        SurfaceKind::Ice => 0.12,
        SurfaceKind::PackedSnow
        | SurfaceKind::GrainySnow
        | SurfaceKind::SnowBank
        | SurfaceKind::SnowField
        | SurfaceKind::SnowScrub => 0.22,
        SurfaceKind::ShallowWater | SurfaceKind::DeepWater | SurfaceKind::Mud => 0.30,
        SurfaceKind::Gravel
        | SurfaceKind::Soil
        | SurfaceKind::SoilGrassEdge
        | SurfaceKind::Grass => 0.42,
        SurfaceKind::Asphalt | SurfaceKind::Rock | SurfaceKind::Road | SurfaceKind::Default => 0.48,
    }
}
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
    friction: f32,
    initial_approach: f32,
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
    let rotation = pose.rotation;
    let center = pose.position + rotation * axles.center_of_mass;
    let mut contacts = [None::<Contact>; 4];
    let mut lift = 0.0_f32;
    let mut penetration = 0.0_f32;
    let margin = if car.horizontal_velocity().length_squared() < 1.0 && car.velocity.y.abs() < 0.5 {
        CONTACT_MARGIN
    } else {
        0.0
    };
    for &local in collider.body_points() {
        let point = pose.position + rotation * local;
        let prior_height = previous.position.y + (previous.rotation * local).y;
        let Some(ground) = terrain.ground(point.xz(), prior_height) else {
            continue;
        };
        if ground.normal.y < MIN_GROUND_NORMAL_Y
            || ground.height - prior_height > MAX_OVERHANG_STEP_M
        {
            continue;
        }
        let vertical_depth = ground.height - point.y;
        let depth = vertical_depth * ground.normal.y;
        if depth < -margin {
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
                friction: body_friction_for_surface(ground.surface),
                initial_approach: 0.0,
                normal_impulse: 0.0,
                friction_impulse: Vec3::ZERO,
            });
        }
    }

    if contacts.iter().all(Option::is_none) {
        return (BodyContact::default(), 0.0);
    }

    let mut velocity = car.velocity;
    let mut omega = rotation * car.angular_speed;
    for contact in contacts.iter_mut().flatten() {
        contact.initial_approach =
            (-(velocity + omega.cross(contact.arm)).dot(contact.normal)).max(0.0);
    }
    for _ in 0..SOLVER_PASSES {
        for contact in contacts.iter_mut().flatten() {
            let Contact { arm, normal, .. } = *contact;
            let normal_speed = (velocity + omega.cross(arm)).dot(normal);
            let next = (contact.normal_impulse
                - normal_speed / chassis.inverse_mass_at(rotation, arm, normal))
            .max(0.0);
            let impulse = normal * (next - contact.normal_impulse);
            contact.normal_impulse = next;
            velocity += chassis.inverse_mass(rotation, impulse);
            omega += chassis.inverse_inertia(rotation, arm.cross(impulse));

            let speed = velocity + omega.cross(arm);
            let tangent = speed - normal * speed.dot(normal);
            let direction = tangent.normalize_or_zero();
            let mut friction = contact.friction_impulse;
            if direction != Vec3::ZERO {
                friction -= tangent / chassis.inverse_mass_at(rotation, arm, direction);
            }
            friction = friction.clamp_length_max(contact.friction * contact.normal_impulse);
            let impulse = friction - contact.friction_impulse;
            contact.friction_impulse = friction;
            velocity += chassis.inverse_mass(rotation, impulse);
            omega += chassis.inverse_inertia(rotation, arm.cross(impulse));
        }
    }
    car.velocity = velocity;
    car.angular_speed = rotation.conjugate() * omega;
    let sum = contacts
        .iter()
        .flatten()
        .map(|contact| contact.normal_impulse)
        .sum::<f32>();
    let normal_energy_j: f32 = contacts
        .iter()
        .flatten()
        .map(|contact| 0.5 * contact.normal_impulse * contact.initial_approach)
        .sum();
    if let Some(contact) = contacts
        .iter()
        .flatten()
        .max_by(|a, b| a.normal_impulse.total_cmp(&b.normal_impulse))
    {
        car.impacts.ground.record_with_energy(
            sum * chassis.inverse_mass(rotation, contact.normal).length(),
            normal_energy_j,
            (rotation.conjugate() * contact.arm).x,
            center + contact.arm,
            contact.normal,
        );
    }
    let load = sum / STEP;
    // Remove the remaining overlap separately so it cannot add rebound energy.
    (
        BodyContact { load, penetration },
        (lift - margin).max(0.0),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drive::terrain::{ASPHALT, ICE, PACKED_SNOW, ROCK};
    use crate::drive::{
        obstacles::PartMount,
        terrain::Ground,
    };

    fn flat_terrain(height: f32, surface: u16) -> Terrain {
        let vertices = vec![
            vec3(-50.0, height, -50.0),
            vec3(50.0, height, -50.0),
            vec3(50.0, height, 50.0),
            vec3(-50.0, height, 50.0),
        ];
        Terrain::from_geometry(vertices, vec![(surface, vec![[0, 1, 2], [0, 2, 3]])])
    }

    fn box_collider() -> CarCollider {
        let corners = [
            vec3(-0.8, 0.0, -1.6),
            vec3(0.8, 0.0, -1.6),
            vec3(0.8, 0.0, 1.6),
            vec3(-0.8, 0.0, 1.6),
            vec3(-0.8, 1.2, -1.6),
            vec3(0.8, 1.2, -1.6),
            vec3(0.8, 1.2, 1.6),
            vec3(-0.8, 1.2, 1.6),
        ];
        let tris = vec![
            [corners[0], corners[1], corners[2]],
            [corners[0], corners[2], corners[3]],
            [corners[4], corners[6], corners[5]],
            [corners[4], corners[7], corners[6]],
        ];
        CarCollider::new([(
            PartMount {
                wheel: None,
                pivot: Vec3::ZERO,
                panel: None,
            },
            tris,
        )])
    }

    fn test_axles() -> Axles {
        Axles::new(
            [
                vec3(0.75, 0.31, 1.2),
                vec3(-0.75, 0.31, 1.2),
                vec3(0.75, 0.31, -1.2),
                vec3(-0.75, 0.31, -1.2),
            ],
            [0.31; 4],
        )
    }

    fn flat_ground(height: f32, surface: u16) -> Ground {
        Ground {
            height,
            normal: Vec3::Y,
            surface,
        }
    }

    #[test]
    fn roof_rollover_contact_supports_car_and_dissipates_energy() {
        let terrain = flat_terrain(0.0, ASPHALT);
        let collider = box_collider();
        let axles = test_axles();
        let mut car = Car::at_start(vec3(0.0, 1.15, 0.0), 0.0, flat_ground(0.0, ASPHALT), axles);
        car.position = vec3(0.0, 1.15, 0.0);
        car.set_rotation(Quat::from_rotation_z(std::f32::consts::PI));
        car.velocity = vec3(0.0, -3.0, 0.0);
        let prev = CarPose {
            position: vec3(0.0, 1.25, 0.0),
            ..car.pose()
        };

        let (contact, lift) = solve_body_contact(&mut car, &terrain, &collider, axles, prev);
        assert!(contact.load > 0.0, "expected positive load");
        assert!(contact.penetration > 0.0, "expected positive penetration");
        assert!(lift > 0.0, "expected positive lift");
        assert!(car.velocity.y > -3.0, "expected upward velocity change");
        assert!(
            car.impacts.ground.energy_j > 0.0,
            "expected dissipated energy recorded on ground impact"
        );
    }

    #[test]
    fn overhang_step_is_rejected() {
        // Roof points are at y = 0.5 + 1.2 = 1.7; ground at 2.6 is > MAX_OVERHANG_STEP_M (0.75) above.
        let terrain = flat_terrain(2.6, ASPHALT);
        let collider = box_collider();
        let axles = test_axles();
        let mut car = Car::at_start(vec3(0.0, 0.5, 0.0), 0.0, flat_ground(0.0, ASPHALT), axles);
        car.position = vec3(0.0, 0.5, 0.0);
        car.velocity = vec3(0.0, -1.0, 0.0);
        let prev = car.pose();

        let (contact, lift) = solve_body_contact(&mut car, &terrain, &collider, axles, prev);
        assert_eq!(contact.load, 0.0);
        assert_eq!(lift, 0.0);
    }

    #[test]
    fn steep_wall_normal_is_rejected() {
        // Near-vertical triangle (normal.y < MIN_GROUND_NORMAL_Y = 0.35).
        let vertices = vec![
            vec3(-5.0, -2.0, -5.0),
            vec3(5.0, -2.0, -5.0),
            vec3(5.0, 8.0, -3.5),
            vec3(-5.0, 8.0, -3.5),
        ];
        let terrain = Terrain::from_geometry(
            vertices,
            vec![(ROCK, vec![[0, 1, 2], [0, 2, 3]])],
        );
        let collider = box_collider();
        let axles = test_axles();
        let mut car = Car::at_start(vec3(0.0, 1.0, -4.2), 0.0, flat_ground(0.0, ROCK), axles);
        car.position = vec3(0.0, 1.0, -4.2);
        car.velocity = vec3(0.0, -2.0, 0.0);
        let prev = car.pose();

        let (contact, lift) = solve_body_contact(&mut car, &terrain, &collider, axles, prev);
        assert_eq!(contact.load, 0.0);
        assert_eq!(lift, 0.0);
    }

    #[test]
    fn surface_friction_modulates_slide_on_snow_and_ice() {
        let collider = box_collider();
        let axles = test_axles();
        let slide_loss = |surface: u16| -> f32 {
            let terrain = flat_terrain(0.0, surface);
            let mut car =
                Car::at_start(vec3(0.0, 1.15, 0.0), 0.0, flat_ground(0.0, surface), axles);
            car.position = vec3(0.0, 1.15, 0.0);
            car.set_rotation(Quat::from_rotation_z(std::f32::consts::PI));
            car.velocity = vec3(0.0, -2.0, 12.0);
            let prev = CarPose {
                position: vec3(0.0, 1.22, -0.1),
                ..car.pose()
            };
            solve_body_contact(&mut car, &terrain, &collider, axles, prev);
            12.0 - car.velocity.z
        };

        let dv_asphalt = slide_loss(ASPHALT);
        let dv_snow = slide_loss(PACKED_SNOW);
        let dv_ice = slide_loss(ICE);
        assert!(
            dv_asphalt > dv_snow && dv_snow > dv_ice && dv_ice > 0.0,
            "expected asphalt ({dv_asphalt:.4}) > snow ({dv_snow:.4}) > ice ({dv_ice:.4}) > 0"
        );
    }
}
