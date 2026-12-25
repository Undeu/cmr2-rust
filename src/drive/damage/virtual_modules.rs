use std::borrow::Cow;
use glam::*;
use super::{PART_COUNT, PartId, VehicleArchitecture, VolumeShape};

#[allow(dead_code)]
#[derive(Clone, Debug)]
pub(crate) struct VirtualModule {
    pub name: Cow<'static, str>,
    pub part: PartId,
    pub corner: Option<usize>,
    pub shape: VolumeShape,
    pub falloff_m: f32,
    pub weight: f32,
}


pub(super) fn build_virtual_modules(
    min: Vec3,
    max: Vec3,
    center: Vec3,
    wheel_centers: [Vec3; 4],
    wheel_radii: [f32; 4],
    arch: VehicleArchitecture,
) -> Vec<VirtualModule> {
    let half = ((max - min) * 0.5).max(Vec3::splat(0.15));
    let wc = if wheel_centers.iter().all(|w| w.length_squared() < 1e-4) {
        let hub_y = min.y + half.y * 0.35;
        let wx = half.x * 0.85;
        let fz = center.z + half.z * 0.58;
        let rz = center.z - half.z * 0.58;
        [
            vec3(wx, hub_y, fz),
            vec3(-wx, hub_y, fz),
            vec3(wx, hub_y, rz),
            vec3(-wx, hub_y, rz),
        ]
    } else {
        wheel_centers
    };
    let wr: [f32; 4] = std::array::from_fn(|i| {
        if wheel_radii[i] > 0.05 {
            wheel_radii[i]
        } else {
            0.31
        }
    });

    let front_z = 0.5 * (wc[0].z + wc[1].z);
    let rear_z = 0.5 * (wc[2].z + wc[3].z);
    let hub_y = 0.25 * (wc[0].y + wc[1].y + wc[2].y + wc[3].y);
    let floor_y = min.y + 0.06;
    let bay_top_y = (hub_y + 0.52).min(max.y - 0.10);
    let mut modules = Vec::with_capacity(40);

    // 1. Common 4-corner wheel, brake, suspension, and hub/halfshaft volumes.
    let corner_names_tyre = ["tyre_fl", "tyre_fr", "tyre_rl", "tyre_rr"];
    let corner_names_brake = ["brake_fl", "brake_fr", "brake_rl", "brake_rr"];
    let corner_names_strut = ["strut_fl", "strut_fr", "strut_rl", "strut_rr"];
    let corner_names_wishbone = ["wishbone_fl", "wishbone_fr", "wishbone_rl", "wishbone_rr"];
    let corner_names_hub = ["hub_fl", "hub_fr", "hub_rl", "hub_rr"];
    let corner_names_shaft = ["halfshaft_fl", "halfshaft_fr", "halfshaft_rl", "halfshaft_rr"];

    for i in 0..4 {
        let c = wc[i];
        let r = wr[i];
        let side = if i % 2 == 0 { 1.0 } else { -1.0 };
        let inward = -side;

        modules.push(VirtualModule {
            name: Cow::Borrowed(corner_names_tyre[i]),
            part: PartId::Axles,
            corner: Some(i),
            shape: VolumeShape::CylinderX {
                center: c,
                radius: r,
                half_width: 0.12,
            },
            falloff_m: 0.24,
            weight: 0.90,
        });
        modules.push(VirtualModule {
            name: Cow::Borrowed(corner_names_brake[i]),
            part: PartId::Brakes,
            corner: Some(i),
            shape: VolumeShape::CylinderX {
                center: c + vec3(inward * 0.05, 0.0, 0.0),
                radius: r * 0.56,
                half_width: 0.06,
            },
            falloff_m: 0.22,
            weight: 0.80,
        });
        modules.push(VirtualModule {
            name: Cow::Borrowed(corner_names_strut[i]),
            part: PartId::Susp,
            corner: Some(i),
            shape: VolumeShape::Capsule {
                a: c + vec3(inward * 0.12, 0.0, 0.0),
                b: c + vec3(inward * 0.20, 0.48, 0.0),
                radius: 0.08,
            },
            falloff_m: 0.30,
            weight: 0.85,
        });
        let wb_inner_x = c.x * 0.38;
        let wb_outer_x = c.x + inward * 0.08;
        modules.push(VirtualModule {
            name: Cow::Borrowed(corner_names_wishbone[i]),
            part: PartId::Susp,
            corner: Some(i),
            shape: VolumeShape::Box {
                min: vec3(wb_inner_x.min(wb_outer_x), c.y - 0.10, c.z - 0.18),
                max: vec3(wb_inner_x.max(wb_outer_x), c.y + 0.06, c.z + 0.18),
            },
            falloff_m: 0.28,
            weight: 0.65,
        });
        modules.push(VirtualModule {
            name: Cow::Borrowed(corner_names_hub[i]),
            part: PartId::Axles,
            corner: Some(i),
            shape: VolumeShape::Box {
                min: c - vec3(0.11, 0.12, 0.12),
                max: c + vec3(0.11, 0.12, 0.12),
            },
            falloff_m: 0.24,
            weight: 0.85,
        });
        let is_driven = match arch {
            VehicleArchitecture::FrontEngineAwd | VehicleArchitecture::MidRearAwd => true,
            VehicleArchitecture::FrontEngineFwd => i < 2,
            VehicleArchitecture::MidRearRwd | VehicleArchitecture::FrontEngineRwd => i >= 2,
        };
        if is_driven {
            modules.push(VirtualModule {
                name: Cow::Borrowed(corner_names_shaft[i]),
                part: PartId::Axles,
                corner: Some(i),
                shape: VolumeShape::Capsule {
                    a: vec3(0.0, c.y, c.z),
                    b: c + vec3(inward * 0.10, 0.0, 0.0),
                    radius: 0.055,
                },
                falloff_m: 0.25,
                weight: 0.55,
            });
        }
    }

    // Front & rear anti-roll bars.
    modules.push(VirtualModule {
        name: Cow::Borrowed("arb_front"),
        part: PartId::Susp,
        corner: None,
        shape: VolumeShape::Capsule {
            a: vec3(wc[0].x * 0.72, hub_y - 0.04, front_z - 0.12),
            b: vec3(wc[1].x * 0.72, hub_y - 0.04, front_z - 0.12),
            radius: 0.04,
        },
        falloff_m: 0.24,
        weight: 0.35,
    });
    modules.push(VirtualModule {
        name: Cow::Borrowed("arb_rear"),
        part: PartId::Susp,
        corner: None,
        shape: VolumeShape::Capsule {
            a: vec3(wc[2].x * 0.72, hub_y - 0.04, rear_z + 0.12),
            b: vec3(wc[3].x * 0.72, hub_y - 0.04, rear_z + 0.12),
            radius: 0.04,
        },
        falloff_m: 0.24,
        weight: 0.35,
    });

    // Steering rack, tie rods & column (always at front axle).
    modules.push(VirtualModule {
        name: Cow::Borrowed("steering_rack"),
        part: PartId::Steer,
        corner: None,
        shape: VolumeShape::Capsule {
            a: vec3(wc[0].x * 0.55, hub_y + 0.04, front_z - 0.10),
            b: vec3(wc[1].x * 0.55, hub_y + 0.04, front_z - 0.10),
            radius: 0.07,
        },
        falloff_m: 0.34,
        weight: 1.05,
    });
    for i in 0..2 {
        modules.push(VirtualModule {
            name: Cow::Borrowed(if i == 0 { "tie_rod_fl" } else { "tie_rod_fr" }),
            part: PartId::Steer,
            corner: Some(i),
            shape: VolumeShape::Capsule {
                a: vec3(wc[i].x * 0.50, hub_y + 0.04, front_z - 0.10),
                b: wc[i] + vec3(0.0, 0.0, -0.06),
                radius: 0.045,
            },
            falloff_m: 0.26,
            weight: 0.65,
        });
    }
    modules.push(VirtualModule {
        name: Cow::Borrowed("steering_column"),
        part: PartId::Steer,
        corner: None,
        shape: VolumeShape::Capsule {
            a: vec3(half.x * 0.34, hub_y + 0.06, front_z - 0.12),
            b: vec3(half.x * 0.34, center.y + 0.12, front_z - 0.78),
            radius: 0.06,
        },
        falloff_m: 0.26,
        weight: 0.45,
    });

    // 2. Architecture-specific engine, turbo, gearbox, drivetrain, diff, exhaust & electrical volumes.
    match arch {
        VehicleArchitecture::FrontEngineAwd => {
            // Front intercooler / radiator right behind the front grille.
            modules.push(VirtualModule {
                name: Cow::Borrowed("intercooler_radiator"),
                part: PartId::Turbo,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-half.x * 0.52, floor_y + 0.06, (max.z - 0.30).max(front_z + 0.12)),
                    max: vec3(half.x * 0.52, bay_top_y - 0.04, max.z - 0.08),
                },
                falloff_m: 0.30,
                weight: 1.35,
            });
            // Transverse front engine block & turbocharger.
            modules.push(VirtualModule {
                name: Cow::Borrowed("engine_turbo_bay"),
                part: PartId::Turbo,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-half.x * 0.42, floor_y + 0.08, front_z - 0.18),
                    max: vec3(half.x * 0.42, bay_top_y, front_z + 0.32),
                },
                falloff_m: 0.30,
                weight: 1.15,
            });
            // Gearbox / bellhousing tucked beside/behind the front engine.
            modules.push(VirtualModule {
                name: Cow::Borrowed("gearbox"),
                part: PartId::Gear,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-half.x * 0.36, floor_y + 0.04, front_z - 0.42),
                    max: vec3(half.x * 0.36, hub_y + 0.24, front_z + 0.08),
                },
                falloff_m: 0.34,
                weight: 1.05,
            });
            // Central propshaft & transfer case along the floor tunnel.
            modules.push(VirtualModule {
                name: Cow::Borrowed("propshaft_tunnel"),
                part: PartId::Drive,
                corner: None,
                shape: VolumeShape::Capsule {
                    a: vec3(0.0, floor_y + 0.08, front_z - 0.20),
                    b: vec3(0.0, floor_y + 0.08, rear_z + 0.10),
                    radius: 0.11,
                },
                falloff_m: 0.32,
                weight: 1.00,
            });
            // Front, center & rear differentials.
            modules.push(VirtualModule {
                name: Cow::Borrowed("front_diff"),
                part: PartId::Differ,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-0.20, floor_y + 0.04, front_z - 0.16),
                    max: vec3(0.20, hub_y + 0.14, front_z + 0.16),
                },
                falloff_m: 0.30,
                weight: 0.65,
            });
            modules.push(VirtualModule {
                name: Cow::Borrowed("center_diff"),
                part: PartId::Differ,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-0.18, floor_y + 0.04, center.z - 0.20),
                    max: vec3(0.18, floor_y + 0.24, center.z + 0.20),
                },
                falloff_m: 0.30,
                weight: 0.70,
            });
            modules.push(VirtualModule {
                name: Cow::Borrowed("rear_diff"),
                part: PartId::Differ,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-0.24, floor_y + 0.04, rear_z - 0.18),
                    max: vec3(0.24, hub_y + 0.16, rear_z + 0.18),
                },
                falloff_m: 0.34,
                weight: 1.15,
            });
            // Underbody exhaust line + rear muffler box.
            modules.push(VirtualModule {
                name: Cow::Borrowed("exhaust_pipe"),
                part: PartId::Exhaust,
                corner: None,
                shape: VolumeShape::Capsule {
                    a: vec3(-0.10, floor_y + 0.03, front_z - 0.10),
                    b: vec3(-0.14, floor_y + 0.03, min.z + 0.24),
                    radius: 0.075,
                },
                falloff_m: 0.28,
                weight: 0.70,
            });
            modules.push(VirtualModule {
                name: Cow::Borrowed("rear_muffler"),
                part: PartId::Exhaust,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-half.x * 0.55, floor_y, min.z + 0.06),
                    max: vec3(half.x * 0.55, hub_y + 0.10, rear_z - 0.08),
                },
                falloff_m: 0.34,
                weight: 1.30,
            });
            // Front headlights, alternator/battery & firewall ECU.
            for side in [1.0_f32, -1.0_f32] {
                modules.push(VirtualModule {
                    name: Cow::Borrowed(if side > 0.0 { "headlight_l" } else { "headlight_r" }),
                    part: PartId::Elec,
                    corner: None,
                    shape: VolumeShape::Box {
                        min: vec3(
                            (side * half.x * 0.42).min(side * half.x * 0.85),
                            hub_y + 0.16,
                            max.z - 0.32,
                        ),
                        max: vec3(
                            (side * half.x * 0.42).max(side * half.x * 0.85),
                            bay_top_y,
                            max.z - 0.04,
                        ),
                    },
                    falloff_m: 0.32,
                    weight: 0.85,
                });
            }
            modules.push(VirtualModule {
                name: Cow::Borrowed("ecu_battery_firewall"),
                part: PartId::Elec,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-half.x * 0.55, hub_y + 0.18, front_z - 0.52),
                    max: vec3(half.x * 0.55, bay_top_y + 0.08, front_z - 0.05),
                },
                falloff_m: 0.36,
                weight: 0.90,
            });
        }
        VehicleArchitecture::MidRearAwd => {
            // Mid-rear turbo engine & induction bay (e.g. Group B AWD silhouettes).
            modules.push(VirtualModule {
                name: Cow::Borrowed("mid_rear_engine"),
                part: PartId::Turbo,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-half.x * 0.44, floor_y + 0.08, rear_z + 0.02),
                    max: vec3(half.x * 0.44, bay_top_y + 0.06, rear_z + 0.62),
                },
                falloff_m: 0.36,
                weight: 1.45,
            });
            modules.push(VirtualModule {
                name: Cow::Borrowed("rear_transaxle_gearbox"),
                part: PartId::Gear,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-half.x * 0.34, floor_y + 0.04, (min.z + 0.16).min(rear_z - 0.24)),
                    max: vec3(half.x * 0.34, hub_y + 0.24, rear_z + 0.16),
                },
                falloff_m: 0.34,
                weight: 1.15,
            });
            modules.push(VirtualModule {
                name: Cow::Borrowed("propshaft_tunnel"),
                part: PartId::Drive,
                corner: None,
                shape: VolumeShape::Capsule {
                    a: vec3(0.0, floor_y + 0.08, front_z - 0.20),
                    b: vec3(0.0, floor_y + 0.08, rear_z + 0.10),
                    radius: 0.11,
                },
                falloff_m: 0.32,
                weight: 1.00,
            });
            modules.push(VirtualModule {
                name: Cow::Borrowed("front_diff"),
                part: PartId::Differ,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-0.20, floor_y + 0.04, front_z - 0.16),
                    max: vec3(0.20, hub_y + 0.14, front_z + 0.16),
                },
                falloff_m: 0.30,
                weight: 0.65,
            });
            modules.push(VirtualModule {
                name: Cow::Borrowed("center_diff"),
                part: PartId::Differ,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-0.18, floor_y + 0.04, center.z - 0.20),
                    max: vec3(0.18, floor_y + 0.24, center.z + 0.20),
                },
                falloff_m: 0.30,
                weight: 0.70,
            });
            modules.push(VirtualModule {
                name: Cow::Borrowed("rear_diff"),
                part: PartId::Differ,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-0.24, floor_y + 0.04, rear_z - 0.18),
                    max: vec3(0.24, hub_y + 0.16, rear_z + 0.18),
                },
                falloff_m: 0.34,
                weight: 1.15,
            });
            modules.push(VirtualModule {
                name: Cow::Borrowed("rear_twin_exhaust"),
                part: PartId::Exhaust,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-half.x * 0.56, floor_y, min.z + 0.05),
                    max: vec3(half.x * 0.56, hub_y + 0.16, rear_z - 0.04),
                },
                falloff_m: 0.34,
                weight: 1.35,
            });
            modules.push(VirtualModule {
                name: Cow::Borrowed("front_radiator_elec"),
                part: PartId::Elec,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-half.x * 0.62, floor_y + 0.08, max.z - 0.42),
                    max: vec3(half.x * 0.62, bay_top_y, max.z - 0.05),
                },
                falloff_m: 0.36,
                weight: 1.10,
            });
            modules.push(VirtualModule {
                name: Cow::Borrowed("rear_ignition_alternator"),
                part: PartId::Elec,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-half.x * 0.40, hub_y + 0.18, rear_z - 0.06),
                    max: vec3(half.x * 0.40, bay_top_y + 0.08, rear_z + 0.45),
                },
                falloff_m: 0.34,
                weight: 0.85,
            });
        }
        VehicleArchitecture::MidRearRwd => {
            // Mid-rear V6 engine & induction bay (e.g. Lancia Stratos HF).
            modules.push(VirtualModule {
                name: Cow::Borrowed("mid_rear_engine"),
                part: PartId::Turbo,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-half.x * 0.44, floor_y + 0.08, rear_z + 0.02),
                    max: vec3(half.x * 0.44, bay_top_y + 0.06, rear_z + 0.62),
                },
                falloff_m: 0.36,
                weight: 1.45,
            });
            // Rear transaxle gearbox & differential directly at/behind rear axle.
            modules.push(VirtualModule {
                name: Cow::Borrowed("rear_transaxle_gearbox"),
                part: PartId::Gear,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-half.x * 0.34, floor_y + 0.04, (min.z + 0.16).min(rear_z - 0.24)),
                    max: vec3(half.x * 0.34, hub_y + 0.24, rear_z + 0.16),
                },
                falloff_m: 0.34,
                weight: 1.20,
            });
            modules.push(VirtualModule {
                name: Cow::Borrowed("rear_transaxle_diff"),
                part: PartId::Differ,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-0.24, floor_y + 0.04, rear_z - 0.18),
                    max: vec3(0.24, hub_y + 0.18, rear_z + 0.18),
                },
                falloff_m: 0.34,
                weight: 1.15,
            });
            modules.push(VirtualModule {
                name: Cow::Borrowed("rear_drive_coupling"),
                part: PartId::Drive,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-0.22, floor_y + 0.04, rear_z - 0.14),
                    max: vec3(0.22, hub_y + 0.18, rear_z + 0.26),
                },
                falloff_m: 0.32,
                weight: 0.90,
            });
            // Compact rear manifold & twin muffler directly behind rear axle.
            modules.push(VirtualModule {
                name: Cow::Borrowed("rear_twin_exhaust"),
                part: PartId::Exhaust,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-half.x * 0.56, floor_y, min.z + 0.05),
                    max: vec3(half.x * 0.56, hub_y + 0.16, rear_z - 0.04),
                },
                falloff_m: 0.34,
                weight: 1.35,
            });
            // Front nose radiator/battery/headlights + rear engine ignition/alternator.
            modules.push(VirtualModule {
                name: Cow::Borrowed("front_radiator_elec"),
                part: PartId::Elec,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-half.x * 0.62, floor_y + 0.08, max.z - 0.42),
                    max: vec3(half.x * 0.62, bay_top_y, max.z - 0.05),
                },
                falloff_m: 0.36,
                weight: 1.15,
            });
            modules.push(VirtualModule {
                name: Cow::Borrowed("rear_ignition_alternator"),
                part: PartId::Elec,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-half.x * 0.40, hub_y + 0.18, rear_z - 0.06),
                    max: vec3(half.x * 0.40, bay_top_y + 0.08, rear_z + 0.45),
                },
                falloff_m: 0.34,
                weight: 0.85,
            });
        }
        VehicleArchitecture::FrontEngineFwd => {
            // Compact transverse front engine & radiator (e.g. Mini Cooper S 1275).
            modules.push(VirtualModule {
                name: Cow::Borrowed("front_transverse_engine"),
                part: PartId::Turbo,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-half.x * 0.48, floor_y + 0.08, front_z - 0.16),
                    max: vec3(half.x * 0.48, bay_top_y, max.z - 0.08),
                },
                falloff_m: 0.36,
                weight: 1.40,
            });
            // In-sump gearbox, diff & drive unit directly beneath the front engine.
            modules.push(VirtualModule {
                name: Cow::Borrowed("in_sump_gearbox"),
                part: PartId::Gear,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-half.x * 0.38, floor_y + 0.02, front_z - 0.24),
                    max: vec3(half.x * 0.38, hub_y + 0.16, front_z + 0.20),
                },
                falloff_m: 0.34,
                weight: 1.15,
            });
            modules.push(VirtualModule {
                name: Cow::Borrowed("front_diff_fwd"),
                part: PartId::Differ,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-0.22, floor_y + 0.02, front_z - 0.18),
                    max: vec3(0.22, hub_y + 0.14, front_z + 0.14),
                },
                falloff_m: 0.32,
                weight: 1.05,
            });
            modules.push(VirtualModule {
                name: Cow::Borrowed("front_drive_fwd"),
                part: PartId::Drive,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-0.24, floor_y + 0.02, front_z - 0.20),
                    max: vec3(0.24, hub_y + 0.14, front_z + 0.16),
                },
                falloff_m: 0.32,
                weight: 0.90,
            });
            modules.push(VirtualModule {
                name: Cow::Borrowed("exhaust_pipe_fwd"),
                part: PartId::Exhaust,
                corner: None,
                shape: VolumeShape::Capsule {
                    a: vec3(0.0, floor_y + 0.03, front_z - 0.12),
                    b: vec3(0.0, floor_y + 0.03, min.z + 0.22),
                    radius: 0.07,
                },
                falloff_m: 0.28,
                weight: 0.70,
            });
            modules.push(VirtualModule {
                name: Cow::Borrowed("rear_muffler_fwd"),
                part: PartId::Exhaust,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-half.x * 0.48, floor_y, min.z + 0.05),
                    max: vec3(half.x * 0.48, hub_y + 0.10, rear_z - 0.06),
                },
                falloff_m: 0.34,
                weight: 1.30,
            });
            modules.push(VirtualModule {
                name: Cow::Borrowed("front_elec_fwd"),
                part: PartId::Elec,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-half.x * 0.65, hub_y + 0.12, front_z - 0.32),
                    max: vec3(half.x * 0.65, bay_top_y + 0.04, max.z - 0.05),
                },
                falloff_m: 0.34,
                weight: 1.15,
            });
        }
        VehicleArchitecture::FrontEngineRwd => {
            modules.push(VirtualModule {
                name: Cow::Borrowed("front_engine_rwd"),
                part: PartId::Turbo,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-half.x * 0.44, floor_y + 0.08, front_z - 0.20),
                    max: vec3(half.x * 0.44, bay_top_y, max.z - 0.08),
                },
                falloff_m: 0.36,
                weight: 1.40,
            });
            modules.push(VirtualModule {
                name: Cow::Borrowed("gearbox_rwd"),
                part: PartId::Gear,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-0.24, floor_y + 0.04, front_z - 0.55),
                    max: vec3(0.24, hub_y + 0.24, front_z - 0.05),
                },
                falloff_m: 0.34,
                weight: 1.10,
            });
            modules.push(VirtualModule {
                name: Cow::Borrowed("propshaft_rwd"),
                part: PartId::Drive,
                corner: None,
                shape: VolumeShape::Capsule {
                    a: vec3(0.0, floor_y + 0.08, front_z - 0.40),
                    b: vec3(0.0, floor_y + 0.08, rear_z + 0.10),
                    radius: 0.10,
                },
                falloff_m: 0.32,
                weight: 1.05,
            });
            modules.push(VirtualModule {
                name: Cow::Borrowed("rear_diff_rwd"),
                part: PartId::Differ,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-0.24, floor_y + 0.04, rear_z - 0.18),
                    max: vec3(0.24, hub_y + 0.16, rear_z + 0.18),
                },
                falloff_m: 0.34,
                weight: 1.25,
            });
            modules.push(VirtualModule {
                name: Cow::Borrowed("exhaust_rwd"),
                part: PartId::Exhaust,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-half.x * 0.52, floor_y, min.z + 0.05),
                    max: vec3(half.x * 0.52, hub_y + 0.10, rear_z - 0.06),
                },
                falloff_m: 0.34,
                weight: 1.30,
            });
            modules.push(VirtualModule {
                name: Cow::Borrowed("front_elec_rwd"),
                part: PartId::Elec,
                corner: None,
                shape: VolumeShape::Box {
                    min: vec3(-half.x * 0.65, hub_y + 0.14, front_z - 0.45),
                    max: vec3(half.x * 0.65, bay_top_y + 0.04, max.z - 0.05),
                },
                falloff_m: 0.34,
                weight: 1.15,
            });
        }
    }

    modules
}

pub(super) fn evaluate_modules(modules: &[VirtualModule], p: Vec3) -> ([f32; PART_COUNT], [f32; 4], f32) {
    let mut raw = [0.0_f32; PART_COUNT];
    let mut corner_raw = [0.0_f32; 4];
    for m in modules {
        let d = m.shape.signed_distance(p);
        let exposure = if d <= 0.0 {
            // Direct crush intrusion into the virtual component volume!
            m.weight * (1.0 + (-d * 4.0).min(0.60))
        } else {
            m.weight * (-d / m.falloff_m.max(0.05)).exp()
        };
        raw[m.part.index()] += exposure;
        if let Some(c) = m.corner {
            corner_raw[c] = corner_raw[c].max(exposure);
        }
    }
    let raw_sum: f32 = raw.iter().sum();
    let mut part_weights = [0.0_f32; PART_COUNT];
    if raw_sum > 1e-6 {
        for idx in 0..PART_COUNT {
            part_weights[idx] = raw[idx] / raw_sum;
        }
    } else {
        part_weights[PartId::Elec.index()] = 1.0;
    }
    let corner_weights = corner_raw.map(|v| v.clamp(0.0, 1.0));
    let mech_coupling = (raw_sum / (raw_sum + 0.45)).clamp(0.18, 1.0);
    (part_weights, corner_weights, mech_coupling)
}

/// Welded body-shell vertex deformation model, independent of difficulty.

pub(super) fn apply_module_overrides(
    modules: &mut Vec<VirtualModule>,
    spec: &super::DamageSpec,
) {
    if spec.replace_default_modules {
        modules.clear();
    }
    for m in &spec.virtual_modules {
        let built = VirtualModule {
            name: Cow::Owned(m.name.clone()),
            part: m.part,
            corner: m.corner,
            shape: m.shape.to_volume_shape(),
            falloff_m: m.falloff_m,
            weight: m.weight,
        };
        if let Some(existing) = modules.iter_mut().find(|v| v.name.as_ref() == m.name) {
            *existing = built;
        } else {
            modules.push(built);
        }
    }
}