use std::{
    fs::File,
    io::{self, BufWriter, Write},
    sync::{
        Arc,
        atomic::{AtomicU64, Ordering},
        mpsc::{self, SyncSender},
    },
    thread::{self, JoinHandle},
};

use glam::Vec3;

use super::super::{
    CarSetup,
    obstacles::BillboardBasis,
    physics::{Car, Controls, STEP},
    powertrain::Powertrain,
    tarmac_hard,
};
use super::create_log;

struct SuspensionSample {
    tick: u64,
    run: u32,
    marked: bool,
    input: Controls,
    scenery_forward: Vec3,
    before: Car,
    after: Car,
}

pub(in crate::drive) struct SuspensionLog {
    tick: u64,
    run: u32,
    marked: bool,
    dropped: Arc<AtomicU64>,
    writer: Option<(SyncSender<SuspensionSample>, JoinHandle<()>)>,
}

impl SuspensionLog {
    pub fn start(
        setup: CarSetup,
        vehicle_id: &str,
        powertrain: &Powertrain,
    ) -> io::Result<Self> {
        let prefix = format!("sdk-{vehicle_id}-suspension");
        let (file, path) = create_log(&prefix)?;
        let writer = Self::with_file(file, setup, powertrain.front_setup_shares())?;
        eprintln!("Journal des suspensions : {}", path.display());
        Ok(writer)
    }

    fn with_file(file: File, setup: CarSetup, front_shares: [f32; 2]) -> io::Result<Self> {
        Self::with_file_capacity(file, setup, front_shares, 1024)
    }

    fn with_file_capacity(
        file: File,
        setup: CarSetup,
        front_shares: [f32; 2],
        capacity: usize,
    ) -> io::Result<Self> {
        let dropped = Arc::new(AtomicU64::new(0));
        let worker_dropped = Arc::clone(&dropped);
        let (sender, receiver) = mpsc::sync_channel(capacity);
        let worker = thread::Builder::new()
            .name("cmr2-suspension-log".into())
            .spawn(move || {
                if let Err(error) = Self::write_csv(
                    BufWriter::new(file),
                    receiver,
                    setup,
                    front_shares,
                    &worker_dropped,
                ) {
                    eprintln!("Écriture du journal des suspensions interrompue : {error}");
                }
            })?;
        Ok(Self {
            tick: 0,
            run: 1,
            marked: false,
            dropped,
            writer: Some((sender, worker)),
        })
    }

    pub fn reset(&mut self) {
        self.run += 1;
        self.marked = false;
    }

    pub fn mark(&mut self) {
        self.marked = true;
    }

    pub fn record(&mut self, input: Controls, billboard: BillboardBasis, before: Car, after: Car) {
        if let Some((sender, _)) = &self.writer {
            let sent = sender.try_send(SuspensionSample {
                tick: self.tick,
                run: self.run,
                marked: self.marked,
                input,
                scenery_forward: billboard.forward(),
                before,
                after,
            });
            if sent.is_ok() {
                self.marked = false;
            } else {
                self.dropped.fetch_add(1, Ordering::Relaxed);
            }
            // A gap in ticks identifies samples dropped while the writer was busy.
            self.tick += 1;
        }
    }

    fn write_csv(
        mut file: impl Write,
        samples: impl IntoIterator<Item = SuspensionSample>,
        setup: CarSetup,
        front_shares: [f32; 2],
        dropped: &AtomicU64,
    ) -> io::Result<()> {
        write!(
            file,
            "tick,sim_s,run,x_m,y_m,z_m,speed_kmh,vertical_mps,pitch_deg,roll_deg,throttle,brake,handbrake,steer,underbody_n,\
             marked,vx_mps,vz_mps,heading_rad,pitch_rad,roll_rad,pitch_rate_radps,yaw_rate_radps,roll_rate_radps,steering_rad,\
             scenery_forward_x,scenery_forward_z,next_vertical_mps,underbody_rear_n,underbody_mid_n,underbody_front_n,scenery_hits,scenery_blocked_pose"
        )?;
        for corner in ["fl", "fr", "rl", "rr"] {
            write!(
                file,
                ",{corner}_ground_m,{corner}_travel_m,{corner}_travel_mps,{corner}_tire_n,{corner}_damper_n,{corner}_stop_n,\
                 {corner}_spin_rad,{corner}_spin_rate_radps,{corner}_surface,{corner}_normal_x,{corner}_normal_y,{corner}_normal_z,\
                 {corner}_tire_compression_m,{corner}_tire_normal_mps,{corner}_spring_n,{corner}_anti_roll_n,\
                 {corner}_bump_stop_n,{corner}_top_out_n,{corner}_hard_limit_n"
            )?;
        }
        write!(file, ",body_contact_n,body_penetration_m")?;
        for corner in ["fl", "fr", "rl", "rr"] {
            write!(
                file,
                ",{corner}_relaxed_slip_rad,{corner}_next_spin_rate_radps,{corner}_slip_ratio,\
                 {corner}_slip_angle_rad,{corner}_tire_fx_n,{corner}_tire_fy_n,{corner}_aligning_nm,\
                 {corner}_rolling_nm,{corner}_relaxed_slip_ratio,{corner}_prev_normalized_slip,{corner}_normalized_slip,\
                 {corner}_temperature_c,{corner}_pressure_psi,{corner}_virtual_km,{corner}_grain,{corner}_blister"
            )?;
        }
        write!(
            file,
            ",aero_front_n,aero_rear_n,manual_shift,gear,engine_rpm,engine_torque_nm,turbo_load,\
             gearbox_input_radps,clutch,clutch_torque_nm,clutch_temp_c,rear_connected,\
             centre_pressure,centre_lock_nm,front_lock_nm,rear_lock_nm"
        )?;
        for corner in ["fl", "fr", "rl", "rr"] {
            write!(
                file,
                ",{corner}_shaft_radps,{corner}_shaft_twist_rad,{corner}_shaft_nm"
            )?;
        }
        let setup_fields = {
            write!(
                file,
                ",setup_tires,setup_final_drive_pct,setup_spring_rate_pct,setup_front_power_pct,\
             setup_front_brake_pct,setup_brake_power_pct,setup_steering_rate_pct,setup_ride_height_mm,\
             setup_front_compression_relative_pct,setup_rear_compression_relative_pct,\
             setup_front_rebound_relative_pct,setup_rear_rebound_relative_pct,\
             setup_top_out_window_relative_pct,setup_front_hydraulic_window_delta_mm,\
             setup_rear_hydraulic_window_delta_mm,setup_rear_hydraulic_rate_relative_pct,setup_suspension_profile"
            )?;
            let tuning = setup.suspension_tuning();
            let [power, brake] = front_shares.map(|share| (share * 100.0).round());
            format!(
                ",{:?},{},{},{},{},{},{},{},{:.1},{:.1},{:.1},{:.1},{:.1},{:.1},{:.1},{:.1},{}",
                setup.tires,
                setup.final_drive_scale() * 100.0,
                setup.spring_scale() * 100.0,
                power,
                brake,
                setup.brake_scale() * 100.0,
                setup.steering_scale() * 100.0,
                setup.ride_height_mm(),
                tuning.compression[0] * 100.0,
                tuning.compression[1] * 100.0,
                tuning.rebound[0] * 100.0,
                tuning.rebound[1] * 100.0,
                tuning.top_out_window * 100.0,
                tuning.hydraulic_window_delta_mm[0],
                tuning.hydraulic_window_delta_mm[1],
                tuning.rear_hydraulic_rate * 100.0,
                if setup.is_tarmac_suspension() {
                    "sdk_tarmac"
                } else {
                    "sdk"
                },
            )
        };
        file.flush()?;

        write!(
            file,
            ",rack_mm,front_bar_twist_rad,front_bar_torque_nm,rear_bar_twist_rad,rear_bar_torque_nm,front_kinematic_rc_mm,rear_kinematic_rc_mm,ackermann_pct"
        )?;
        for corner in ["fl", "fr", "rl", "rr"] {
            write!(
                file,
                ",{corner}_camber_deg,{corner}_steer_deg,{corner}_toe_in_deg,{corner}_caster_deg,{corner}_kpi_deg,\
                 {corner}_scrub_mm,{corner}_trail_mm,{corner}_damper_ratio,{corner}_bump_steer_deg_per_mm,\
                 {corner}_damper_travel_mm,{corner}_damper_velocity_mps,{corner}_drop_link_n,{corner}_hub_travel_mm,{corner}_damper_shaft_n",
            )?;
        }
        write!(
            file,
            ",steering_assist,steering_bias_rad,steering_road_nm,tire_footprint_grip"
        )?;
        for corner in ["fl", "fr", "rl", "rr"] {
            write!(
                file,
                ",{corner}_patch_length_m,{corner}_patch_width_m,{corner}_patch_area_m2,\
                 {corner}_patch_rubber_m2,{corner}_patch_pressure_pa,{corner}_patch_offset_m,\
                 {corner}_patch_pressure_bias,{corner}_patch_grip_gain,{corner}_patch_projected,{corner}_patch_materials"
            )?;
        }
        write!(file, ",tire_footprint_mode,tire_footprint_instrumented")?;
        for corner in ["fl", "fr", "rl", "rr"] {
            write!(file, ",{corner}_patch_pressure_center_m")?;
        }
        for corner in ["fl", "fr", "rl", "rr"] {
            write!(
                file,
                ",{corner}_patch_compression_m,{corner}_patch_supported_share,{corner}_patch_pressure_center_long_m"
            )?;
        }
        for corner in ["fl", "fr", "rl", "rr"] {
            write!(
                file,
                ",{corner}_tread_deflection_long_m,{corner}_tread_deflection_lat_m"
            )?;
        }
        for corner in ["fl", "fr", "rl", "rr"] {
            write!(file, ",{corner}_lateral_shear_m")?;
        }
        writeln!(file)?;
        for sample in samples {
            let SuspensionSample {
                tick,
                run,
                marked,
                input,
                scenery_forward,
                before,
                after,
            } = sample;
            let [rear, middle, front] = after.underbody_loads;
            write!(
                file,
                "{tick},{:.4},{run},{},{},{},{:.2},{},{:.2},{:.2},{},{},{},{},{:.1},\
                 {},{},{},{},{},{},{},{},{},{},{},{},{},{rear:.1},{middle:.1},{front:.1},{},{}",
                tick as f64 * f64::from(STEP),
                before.position.x,
                before.position.y,
                before.position.z,
                before.horizontal_speed() * 3.6,
                before.velocity.y,
                before.pitch.to_degrees(),
                before.roll.to_degrees(),
                input.accelerate,
                input.brake,
                u8::from(input.handbrake),
                input.steer,
                rear + middle + front,
                u8::from(marked),
                before.velocity.x,
                before.velocity.z,
                before.heading,
                before.pitch,
                before.roll,
                before.angular_speed.x,
                before.angular_speed.y,
                before.angular_speed.z,
                before.steering,
                scenery_forward.x,
                scenery_forward.z,
                after.velocity.y,
                after.scenery_hits,
                u8::from(after.scenery_blocked_pose),
            )?;
            // Pair the incoming wheel state with the forces calculated during the step.
            for (wheel, forces) in before.wheels.iter().zip(after.suspension_contacts) {
                write!(file, ",")?;
                if let Some(ground) = forces.ground {
                    write!(file, "{:.4}", ground.height)?;
                }
                write!(
                    file,
                    ",{},{},{:.1},{:.1},{:.1},{},{}",
                    wheel.travel,
                    wheel.speed,
                    forces.tire_load,
                    forces.damper_force,
                    forces.stop_force,
                    wheel.spin,
                    wheel.spin_rate,
                )?;
                if let Some(ground) = forces.ground {
                    write!(
                        file,
                        ",{},{},{},{}",
                        ground.surface, ground.normal.x, ground.normal.y, ground.normal.z,
                    )?;
                } else {
                    write!(file, ",,,,")?;
                }
                write!(
                    file,
                    ",{:.5},{:.4},{:.1},{:.1},{:.1},{:.1},{:.1}",
                    forces.tire_compression,
                    forces.tire_normal_speed,
                    forces.spring_force,
                    forces.anti_roll_force,
                    forces.bump_stop_force,
                    forces.top_out_force,
                    forces.hard_limit_force,
                )?;
            }
            write!(
                file,
                ",{:.1},{:.5}",
                after.body_contact.load, after.body_contact.penetration,
            )?;
            for i in 0..4 {
                let tire = after.suspension_contacts[i].tire;
                write!(
                    file,
                    ",{},{},{:.5},{:.5},{:.1},{:.1},{:.3},{:.3},{},{},{},{},{},{},{},{}",
                    before.wheels[i].relaxed_slip.y,
                    after.wheels[i].spin_rate,
                    tire.slip_ratio,
                    tire.slip_angle,
                    tire.force.x,
                    tire.force.y,
                    tire.aligning_moment,
                    tire.rolling_torque,
                    before.wheels[i].relaxed_slip.x,
                    before.wheels[i].normalized_slip,
                    tire.normalized_slip,
                    tarmac_hard::IDEAL_TEMPERATURE,
                    tarmac_hard::IDEAL_PRESSURE,
                    0.0,
                    0.0,
                    0.0,
                )?;
            }
            let [aero_front, aero_rear] = after.aero_loads;
            let drive = after.powertrain;
            let [centre, front, rear] = drive.diff_torque;
            write!(file, ",{aero_front:.1},{aero_rear:.1},")?;
            if let Some(direction) = input.shift {
                write!(file, "{direction}")?;
            }
            write!(
                file,
                ",{},{:.1},{:.2},{:.4},{:.3},{:.4},{:.2},{:.2},{},{:.4},{centre:.2},{front:.2},{rear:.2}",
                drive.gear(),
                drive.engine.rpm(),
                drive.engine.torque,
                drive.engine.boost,
                drive.input_spin,
                drive.clutch,
                drive.clutch_torque,
                drive.clutch_temperature,
                u8::from(drive.rear_connected),
                drive.centre_pressure,
            )?;
            for i in 0..4 {
                write!(
                    file,
                    ",{:.3},{:.6},{:.2}",
                    drive.output_spin[i], drive.shaft_twist[i], drive.shaft_torque[i],
                )?;
            }
            write!(file, "{setup_fields}")?;
            write!(
                file,
                ",{:.4},{:.6},{:.3},{:.6},{:.3}",
                after.rack_mm,
                after.bar_twist[0],
                after.bar_torque[0],
                after.bar_twist[1],
                after.bar_torque[1],
            )?;
            for value in [
                after.roll_center_mm[0],
                after.roll_center_mm[1],
                after.ackermann_percent,
            ] {
                write!(file, ",")?;
                if let Some(value) = value {
                    write!(file, "{value:.4}")?;
                }
            }
            for forces in after.suspension_contacts {
                let a = forces.alignment;
                write!(
                    file,
                    ",{:.5},{:.5},{:.5},{:.5},{:.5},{:.4},{:.4},{:.5},{:.6},{:.4},{:.5},{:.2},{:.4},{:.2}",
                    a.camber_deg,
                    a.steer_deg,
                    a.toe_in_deg,
                    a.caster_deg,
                    a.kpi_deg,
                    a.scrub_mm,
                    a.trail_mm,
                    a.motion_ratio,
                    a.bump_steer_deg_per_mm,
                    forces.damper_compression * 1000.0,
                    forces.damper_speed,
                    forces.anti_roll_link_force,
                    a.hub_travel_mm,
                    forces.damper_shaft_force,
                )?;
            }
            write!(
                file,
                ",{},{},{},{}",
                u8::from(input.steering_assist),
                after.steering_bias,
                after.steering_road_torque,
                1, // Distributed pressure is always active.
            )?;
            for forces in after.suspension_contacts {
                let p = forces.footprint;
                write!(
                    file,
                    ",{:.6},{:.6},{:.7},{:.7},{:.1},{:.6},{:.5},{:.5},{},",
                    p.length_m,
                    p.width_m,
                    p.area_m2,
                    p.rubber_area_m2,
                    p.pressure_pa,
                    p.lateral_offset_m,
                    0.0,                                     // Legacy pressure-bias column.
                    if p.area_m2 > 0.0 { 1.0 } else { 0.0 }, // Legacy pressure-grip column.
                    u8::from(p.projected),
                )?;
                for (i, &(id, share)) in p.surfaces.as_slice().iter().enumerate() {
                    if i != 0 {
                        write!(file, "|")?;
                    }
                    write!(file, "{id}:{share:.6}")?;
                }
            }
            write!(
                file,
                ",{},{}",
                2, // Preserve the distributed-pressure mode ID for existing readers.
                1
            )?;
            for forces in after.suspension_contacts {
                write!(file, ",{:.6}", forces.footprint.pressure_center_m)?;
            }
            for forces in after.suspension_contacts {
                let patch = forces.footprint;
                write!(
                    file,
                    ",{:.6},{:.6},{:.6}",
                    patch.compression_m, patch.projected_load_share, patch.pressure_center_long_m,
                )?;
            }
            for wheel in before.wheels {
                let deflection = wheel.contact_deflection;
                write!(file, ",{},{}", deflection.x, deflection.y)?;
            }
            for wheel in before.wheels {
                write!(file, ",{}", wheel.lateral_shear_m)?;
            }
            writeln!(file)?;
        }
        let dropped_count = dropped.load(Ordering::Relaxed);
        writeln!(file, "# dropped_samples={dropped_count}")?;
        if dropped_count > 0 {
            eprintln!(
                "Journal des suspensions : {dropped_count} échantillon(s) ignoré(s) (channel plein)"
            );
        }
        file.flush()
    }
}

impl Drop for SuspensionLog {
    fn drop(&mut self) {
        if let Some((sender, worker)) = self.writer.take() {
            drop(sender);
            let _ = worker.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use std::{
        fs,
        time::{SystemTime, UNIX_EPOCH},
    };

    use super::super::super::{
        footprint::Footprint, physics::SuspensionContact, suspension::Axles, terrain::Ground,
        tire::TireForces,
    };
    use super::*;

    fn temp_csv(tag: &str) -> io::Result<(File, std::path::PathBuf)> {
        let stamp = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_nanos();
        let path = std::env::temp_dir().join(format!(
            "cmr2-{tag}-{}-{stamp}.csv",
            std::process::id()
        ));
        Ok((File::create_new(&path)?, path))
    }

    #[test]
    fn suspension_log_aligns_wheel_states_and_forces_and_flushes_on_close() -> io::Result<()> {
        let (file, path) = temp_csv("test-suspension")?;
        let mut log = SuspensionLog::with_file(file, CarSetup::france(), [0.5, 0.64])?;
        let axles = Axles::new([Vec3::Z, Vec3::Z, Vec3::NEG_Z, Vec3::NEG_Z], [0.33; 4]);
        let ground = Ground {
            height: 0.0,
            normal: Vec3::Y,
            surface: 13,
        };
        let mut before = Car::at_start(Vec3::ZERO, 0.0, ground, axles);
        before.wheels[0].travel = -0.025;
        before.wheels[0].spin_rate = 20.0;
        before.wheels[0].relaxed_slip = glam::vec2(0.1, 0.2);
        let mut after = before;
        let mut footprint = Footprint {
            length_m: 0.2,
            width_m: 0.15,
            area_m2: 0.03,
            pressure_pa: 200000.0,
            projected: true,
            ..Default::default()
        };
        footprint.surfaces.add(13, 0.7);
        footprint.surfaces.add(21, 0.3);
        after.steering_bias = 0.05;
        after.steering_road_torque = -30.0;
        after.aero_loads = [200.0, 200.0];
        after.wheels[0].travel = 0.01;
        after.wheels[0].spin_rate = 24.0;
        after.body_contact.load = 9000.0;
        after.body_contact.penetration = 0.027;
        after.suspension_contacts[0] = SuspensionContact {
            ground: Some(Ground {
                height: -0.15,
                ..ground
            }),
            tire_load: 6500.0,
            damper_force: -800.0,
            hard_limit_force: 900.0,
            bump_stop_force: 200.0,
            stop_force: 1100.0,
            tire: TireForces {
                slip_ratio: 0.15,
                slip_angle: 0.4,
                force: glam::vec2(800.0, -1000.0),
                aligning_moment: -5.0,
                ..TireForces::default()
            },
            footprint,
            ..SuspensionContact::default()
        };
        let billboard = BillboardBasis::new(Vec3::Z);
        log.mark();
        log.record(
            Controls {
                steering_assist: true,
                ..Controls::default()
            },
            billboard,
            before,
            after,
        );
        log.reset();
        log.record(Controls::default(), billboard, before, before);
        drop(log);

        let csv = fs::read_to_string(&path)?;
        fs::remove_file(&path)?;
        let all_lines: Vec<&str> = csv.lines().collect();
        assert_eq!(all_lines.last().copied(), Some("# dropped_samples=0"));
        let header: Vec<_> = all_lines[0].split(',').collect();
        let rows: Vec<Vec<_>> = all_lines[1..all_lines.len() - 1]
            .iter()
            .map(|line| line.split(',').collect())
            .collect();
        assert_eq!(rows.len(), 2);
        assert!(rows.iter().all(|row| row.len() == header.len()));
        let value = |row: usize, name: &str| {
            rows[row][header.iter().position(|&field| field == name).unwrap()]
        };
        for row in 0..rows.len() {
            for wheel in ["fl", "fr", "rl", "rr"] {
                assert_eq!(value(row, &format!("{wheel}_temperature_c")), "85");
                assert_eq!(value(row, &format!("{wheel}_pressure_psi")), "29");
                assert_eq!(value(row, &format!("{wheel}_virtual_km")), "0");
            }
        }
        assert_eq!(value(0, "setup_suspension_profile"), "sdk_tarmac");
        assert_eq!(value(0, "setup_tires"), "DryTarmac");
        assert_eq!(value(0, "setup_spring_rate_pct"), "125");
        assert_eq!(value(0, "setup_ride_height_mm"), "-44");
        assert_eq!(value(0, "fl_travel_m"), "-0.025");
        assert_eq!(value(0, "fl_ground_m"), "-0.1500");
        assert_eq!(value(0, "fl_surface"), "13");
        assert_eq!(value(0, "fl_normal_y"), "1");
        assert_eq!(value(0, "fl_tire_n"), "6500.0");
        assert_eq!(value(0, "fl_damper_n"), "-800.0");
        assert_eq!(value(0, "fl_stop_n"), "1100.0");
        assert_eq!(value(0, "fl_bump_stop_n"), "200.0");
        assert_eq!(value(0, "fl_hard_limit_n"), "900.0");
        assert_eq!(value(0, "body_contact_n"), "9000.0");
        assert_eq!(value(0, "body_penetration_m"), "0.02700");
        assert_eq!(value(0, "aero_front_n"), "200.0");
        assert_eq!(value(0, "aero_rear_n"), "200.0");
        assert_eq!(value(1, "aero_front_n"), "0.0");
        assert_eq!(value(0, "marked"), "1");
        assert_eq!(value(1, "marked"), "0");
        assert_eq!(value(0, "run"), "1");
        assert_eq!(value(1, "run"), "2");
        assert_eq!(value(0, "steering_assist"), "1");
        assert_eq!(value(1, "steering_assist"), "0");
        Ok(())
    }

    #[test]
    fn suspension_log_counts_dropped_samples_in_csv_footer() -> io::Result<()> {
        let (file, path) = temp_csv("test-suspension-drop")?;
        let mut log = SuspensionLog::with_file_capacity(file, CarSetup::france(), [0.5, 0.64], 0)?;
        let axles = Axles::new([Vec3::Z, Vec3::Z, Vec3::NEG_Z, Vec3::NEG_Z], [0.33; 4]);
        let ground = Ground {
            height: 0.0,
            normal: Vec3::Y,
            surface: 13,
        };
        let car = Car::at_start(Vec3::ZERO, 0.0, ground, axles);
        let billboard = BillboardBasis::new(Vec3::Z);
        for _ in 0..32 {
            log.record(Controls::default(), billboard, car, car);
        }
        drop(log);

        let csv = fs::read_to_string(&path)?;
        fs::remove_file(&path)?;
        let footer = csv.lines().last().unwrap_or("");
        let dropped: u64 = footer
            .strip_prefix("# dropped_samples=")
            .and_then(|s| s.parse().ok())
            .expect("expected # dropped_samples=N footer");
        assert!(dropped > 0, "expected dropped samples with 0-capacity channel");
        Ok(())
    }
}
