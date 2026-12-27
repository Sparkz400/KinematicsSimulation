//! Core: fixed-step integrator, state vector, signals, config loading, test harness. Knows no physics.

pub mod balance;
pub mod config;
pub mod draw;
pub mod files;
pub mod i18n;
pub mod integrate;
pub mod machine;
pub mod model;
pub mod scene;
pub mod testkit;
pub mod upgrade;
pub mod zip;

pub use config::{Bound, Config, ConfigError, ConfigHint};
pub use i18n::Translations;
pub use integrate::{MOST_CUTS, MOST_RUN_STEPS, Relaxing, Rk4, advance, advance_refined};
pub use machine::{
    AxisDrive, AxisInfo, BASE_AXES, BeltSection, CamCurve, CamMaster, ENERGY_PARTS, FRICTION_SIGNALS, FaultPart,
    FrameMomentum, FrictionContact, LOSS_PREFIX, Leg, Loose, LooseEnd, Machine, MachineEntry, Mode, MotorInfo,
    RatingCheck, SignalInfo, TEMPERATURE_PREFIX, THERMAL_KINDS, TORQUE_PARTS, ThermalPart, Train, place_on_axes,
    shift_on_axes, tool_force_on_rates,
};
pub use scene::{Aabb, Arrow, Capsule, Frame, Label, Obstacle, OwnBodies, OwnParts, Part, Scene, Shape};
