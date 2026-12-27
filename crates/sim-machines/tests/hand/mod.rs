//! The config the hand calculations of the belt machines and the overhead crane are written for: the shipped one names real parts since
//! 26 December 2026, these tests prove the equations with the motor, gearbox and drive it had before.

use sim_core::{Config, MachineEntry};

/// The entry's shipped config, the single axis's and the T-gantry's with `testkit::HAND_DRIVE_TRAIN`, the crane's with its
/// own `HAND_VALUES`.
pub fn config(entry: &MachineEntry) -> Config {
    if entry.id == "overhead-crane" {
        return machine_overhead_crane::hand_config();
    }
    let mut cfg = entry.config();
    if ["single-axis", "t-gantry"].contains(&entry.id) {
        sim_core::testkit::HAND_DRIVE_TRAIN.iter().for_each(|v| cfg.set_text(v).unwrap());
    }
    if entry.id == "single-axis" {
        cfg.set_text("drive.velocity_kp_nm_s_rad = 0.025").unwrap();
        cfg.set_text("drive.friction_feedforward_torque_nm = [0.084, 0.192]").unwrap();
    }
    cfg
}
