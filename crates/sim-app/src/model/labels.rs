//! The keys of what the panels show (`Model::keys_in_use`, for the test that every language has them), the names of
//! signals, settings and configs, and the parameter panel.

use super::*;
use sim_components::motor_fit::QUANTITIES;
use sim_core::SignalInfo;

/// One group of the parameter panel: a config table and its scalar values.
pub struct ParamGroup {
    pub key: String,
    /// (config path, label key, value)
    pub params: Vec<(String, String, Value)>,
}

/// The table headers of the analysis panel, as translation keys.
pub(super) const CYCLE_KEYS: [&str; 15] = [
    "ui-analysis-cycle-time",
    "ui-analysis-duration",
    "ui-analysis-path-deviation",
    "ui-analysis-path-error",
    "ui-analysis-tracking-error",
    "ui-analysis-dwell-error",
    "ui-analysis-path-angle-error",
    "ui-analysis-tracking-angle-error",
    "ui-analysis-dwell-angle-error",
    "ui-analysis-belt-min",
    "ui-analysis-slack-time",
    "ui-analysis-radial-load",
    "ui-analysis-guide-load",
    "ui-analysis-guide-life",
    "ui-analysis-guide-life-h",
];

/// One row per figure, one column per motor.
pub(super) const MOTOR_KEYS: [&str; 12] = [
    "ui-analysis-peak-torque",
    "ui-analysis-rms-torque",
    "ui-analysis-cubic-torque",
    "ui-analysis-winding-rise",
    "ui-analysis-energy-in",
    "ui-analysis-energy-back",
    "ui-analysis-resistor-energy",
    "ui-analysis-resistor-power",
    "ui-analysis-dc-link-peak",
    "ui-analysis-mains-energy",
    "ui-analysis-housing-rise",
    "ui-analysis-drive-overload",
];

/// Rows of the motor table that a machine or a config may lack: the lives in hours and the belt's tooth load.
pub(super) const LIFE_KEYS: [&str; 5] = [
    "ui-analysis-pulley-bearing-life",
    "ui-analysis-gearbox-life",
    "ui-analysis-gearbox-gearing-life",
    "ui-analysis-motor-bearing-life",
    "ui-analysis-belt-tooth",
];

pub(super) const VERDICT_KEYS: [&str; 7] = [
    "ui-analysis-check",
    "ui-analysis-motor",
    "ui-analysis-value",
    "ui-analysis-limit",
    "ui-analysis-result",
    "ui-analysis-source",
    "ui-analysis-note",
];

pub(super) const BAND_KEYS: [&str; 7] = [
    "ui-analysis-check",
    "ui-analysis-motor",
    "ui-analysis-band-low",
    "ui-analysis-band-high",
    "ui-analysis-band-worst",
    "ui-analysis-band-share",
    "ui-analysis-band-limit",
];

pub(super) const NUMERICS_KEYS: [&str; 6] = [
    "ui-analysis-figure",
    "ui-analysis-motor",
    "ui-analysis-value",
    "report-numerical-error",
    "report-order",
    "report-result",
];

pub(super) const WORST_KEYS: [&str; 7] = [
    "ui-analysis-check",
    "ui-analysis-motor",
    "ui-analysis-worst-value",
    "ui-analysis-limit",
    "ui-analysis-result",
    "ui-analysis-worst-high",
    "ui-analysis-worst-low",
];

pub(super) const SEARCH_KEYS: [&str; 9] = [
    "ui-analysis-motor",
    "ui-search-gearbox",
    "ui-search-axis",
    "ui-search-mass",
    "ui-search-cost",
    "ui-analysis-result",
    "ui-search-tightest",
    "ui-search-share",
    "ui-search-estimated",
];

pub(super) const TRACE_KEYS: [&str; 4] =
    ["ui-trace-torque-rms", "ui-trace-torque-peak", "ui-trace-error-rms", "ui-trace-error-peak"];

pub(super) const FIT_KEYS: [&str; 4] = ["ui-trace-quantity", "ui-trace-config", "ui-trace-fitted", "ui-trace-error"];

/// The labels of `identify::FRICTION_DETAILS`: `ui-trace-` and the quantity with dashes.
pub(super) const FIT_DETAIL_KEYS: [&str; 3] =
    ["ui-trace-held-force-n", "ui-trace-breakaway-force-n", "ui-trace-presliding-stiffness-n-m"];
/// Both of an axis that turns, in N m and kg m² (`identify::fit_units`).
pub(super) const FIT_QUANTITIES_TURNING: [&str; 4] = [
    "ui-trace-moved-inertia",
    "ui-trace-viscous-friction-nm-s-rad",
    "ui-trace-coulomb-friction-nm",
    "ui-trace-constant-torque-nm",
];
pub(super) const FIT_DETAIL_KEYS_TURNING: [&str; 3] =
    ["ui-trace-held-torque-nm", "ui-trace-breakaway-torque-nm", "ui-trace-presliding-stiffness-nm-rad"];

/// The table of what the trace says per motor by itself.
pub(super) const IDENTIFY_KEYS: [&str; 5] =
    ["ui-analysis-motor", "ui-trace-quantity", "ui-identify-value", "ui-trace-error", "ui-identify-interval"];

/// Rows of the frequency response's table and of its fit.
pub(super) const SWEEP_KEYS: [&str; 2] = ["ui-sweep-resonance", "ui-sweep-damping"];

/// The operating points: motor, speed, torque.
pub(super) const POINTS_KEYS: [&str; 3] = ["ui-analysis-motor", "ui-points-speed", "ui-points-torque"];

/// The overlay's quantities, in the order of `Model::overlay`.
pub(super) const OVERLAY_KEYS: [&str; 3] = ["ui-overlay-torque", "ui-overlay-speed", "ui-overlay-error"];

/// The labels of the run store and its comparison, the kinds of run and the quantities compared among them.
const RUN_KEYS: [&str; 27] = [
    "ui-run-motor-side",
    "ui-run-live",
    "ui-run-ghost",
    "ui-run-cycle",
    "ui-run-path",
    "ui-run-trace",
    "ui-run-tool-error",
    "ui-run-default",
    "ui-run-measured",
    "ui-run-replayed",
    "ui-run-reference",
    "ui-run-verdicts",
    "ui-run-peak-speed",
    "ui-run-peak-error",
    "ui-run-rms-error",
    "ui-run-thermal-use",
    "ui-run-peak-use",
    "ui-run-energy",
    "ui-run-tool-error-peak",
    "ui-run-tool-error-rms",
    "ui-plot-saved",
    "quantity-torque",
    "quantity-speed",
    "quantity-following-error",
    "ui-exported",
    "ui-points-speed-rpm",
    "ui-overlay-speed-rpm",
];

/// A short label for a config: the values it has other than the machine's default config, the first three of them
/// as `path=value` and how many more; "default" where none.
pub fn config_label(entry: &MachineEntry, config: &Config, tr: &Translations) -> String {
    let default = entry.config();
    let changed: Vec<String> = config
        .leaves()
        .into_iter()
        .filter(|(path, value)| default.get(path).ok() != Some(value))
        .map(|(path, value)| format!("{path}={value}"))
        .collect();
    match changed.len() {
        0 => tr.tr("ui-run-default").to_string(),
        1..=3 => changed.join(", "),
        n => format!("{} +{}", changed[..3].join(", "), n - 3),
    }
}

/// Messages of the analysis panel, and the reasons a search gives for a motor it did not run.
const NOTES: [&str; 33] = [
    "ui-overlay-exported",
    "ui-report-written",
    "cad-written",
    "ui-cad-failed",
    "ui-report-failed",
    "ui-config-opened",
    "ui-config-saved",
    "ui-config-save-failed",
    "ui-simulation-ended",
    "ui-job-ended",
    "ui-analysis-stale",
    "ui-analysis-tripped",
    "ui-drive-tripped",
    "ui-drive-fault",
    "ui-drive-stopped",
    "ui-search-bad-supply",
    "ui-search-none",
    "ui-search-no-gearbox",
    "ui-search-refused",
    "ui-search-limit-motor-speed",
    "ui-search-limit-motor-torque",
    "ui-search-axis-stroke",
    "ui-search-axis-payload",
    "ui-search-axis-speed",
    "ui-search-bad-duty",
    "ui-search-bad-rank",
    "ui-search-motor-axes",
    "ui-search-unknown-machine",
    "ui-map-move-too-long",
    "ui-map-bad-plane",
    "ui-file-unreadable",
    "ui-file-line",
    "ui-analysis-figure",
];

/// The names of `[parts]`; a motor of the search goes into the first three, its drive and axis into two more.
pub const PARTS: [&str; 24] = sim_components::catalog::PART_KEYS;

pub(super) const SENSITIVITY_KEYS: [&str; 6] = [
    "ui-analysis-parameter",
    "ui-analysis-low",
    "ui-analysis-high",
    "ui-analysis-peak-change",
    "ui-analysis-rms-change",
    "ui-analysis-time-change",
];

pub(super) const OPTIMISED_KEYS: [&str; 3] = ["ui-analysis-setting", "ui-analysis-before", "ui-analysis-after"];

/// Every check a cycle can be judged by (`verdicts`); each has a label "check-<name>".
pub const CHECKS: [&str; 108] = [
    "attachment-damage",
    "attachment-wear",
    "balancer-stroke",
    "balancer-rope",
    "brake-holds-alone",
    "brake-reserve",
    "buffer-energy",
    "buffer-mass",
    "beam-deflection",
    "beam-stress",
    "stand-first-mode",
    "strut-buckling",
    "strut-tension",
    "weld-static",
    "weld-fatigue",
    "bolt-stress",
    "bolt-opening",
    "bolt-slip",
    "bolt-fatigue",
    "stand-buckling",
    "stand-lateral-buckling",
    "stand-fatigue",
    "stand-stress",
    "motor-peak",
    "motor-thermal",
    "stepper-synchronism",
    "stepper-torque-reserve",
    "motor-s1",
    "motor-speed",
    "pulley-torque",
    "gearbox-continuous",
    "gearbox-peak",
    "dc-link-energy",
    "braking-resistor-continuous",
    "braking-resistor-peak",
    "settling",
    "settling-angle",
    "tracking",
    "tracking-angle",
    "belt-tension",
    "belt-least-tension",
    "gearbox-input-speed",
    "gearbox-thermal-speed",
    "gearbox-radial-load",
    "guide-load",
    "dc-link-overvoltage",
    "drive-trip",
    "gearbox-thermal",
    "guide-thermal",
    "line-module-continuous",
    "line-module-peak",
    "pulley-bearing-life",
    "gearbox-life",
    "gearbox-gearing-life",
    "motor-bearing-life",
    "guide-life",
    "belt-tooth-load",
    "belt-tooth-jump",
    "belt-span-resonance",
    "drive-current",
    "drive-peak-current",
    "drive-overload",
    "singularity",
    "screw-speed",
    "screw-dn",
    "screw-buckling",
    "screw-static",
    "screw-life",
    "screw-bearing-static",
    "screw-bearing-speed",
    "screw-bearing-life",
    "rack-feed-force",
    "strain-wave-life",
    "gantry-sync",
    "cam-speed",
    "cam-acceleration",
    "cam-jerk",
    "collision",
    "self-collision",
    "fits-space",
    "supply-power",
    "gripper-hold",
    "tool-coupling-force",
    "tool-coupling-moment",
    "part-slip",
    "part-placed",
    "product-tip",
    "product-slip",
    "liquid-spill",
    "press-force",
    "press-overshoot",
    "press-travel",
    "press-margin",
    "thermal-warm-start",
    "thermal-cycle-repeat",
    "pick-tracking",
    "parts-missed",
    "cushion-energy",
    "load-factor",
    "cylinder-following",
    "cylinder-accuracy",
    "cylinder-valve",
    "cylinder-stability",
    "cylinder-pressure",
    "cylinder-speed",
    "cylinder-supply",
    "cylinder-suction",
    "cylinder-buckling",
];

/// The parts of a motor's torque in the effect view, in the order of `TORQUE_PARTS`, and the torque itself.
pub(super) const BREAKDOWN_KEYS: [&str; 5] = [
    "quantity-torque-inertia",
    "quantity-torque-gravity",
    "quantity-torque-friction",
    "quantity-torque-rest",
    "quantity-torque",
];

/// The parts of a friction force, in the order of `Machine::friction_curve`.
pub(super) const FRICTION_KEYS: [&str; 3] =
    ["quantity-friction-coulomb", "quantity-friction-viscous", "quantity-friction-stiction"];

/// The labels of the effect view's tables and of the rows of an energy budget that the machine does not name.
const EFFECT_KEYS: [&str; 23] = [
    "ui-effects-part",
    "ui-effects-peak",
    "ui-effects-rms",
    "ui-effects-item",
    "ui-effects-energy",
    "ui-effects-share",
    "ui-effects-now",
    "ui-effects-total",
    "quantity-friction-speed",
    "quantity-friction-load-scale",
    "budget-supply",
    "budget-unaccounted",
    "budget-copper",
    "budget-emf",
    "budget-resistor",
    "budget-windings",
    "budget-capacitors",
    "budget-mains",
    "budget-line-module",
    "budget-payload",
    "budget-crash",
    "budget-fault",
    "budget-discharge",
];

/// The labels of the thermal, belt and comparison views.
const VIEW_KEYS: [&str; 30] = [
    "ui-effects-component",
    "ui-effects-signal",
    "ui-effects-thermal",
    "ui-effects-thermal-hint",
    "ui-effects-thermal-off",
    "ui-effects-rise",
    "ui-effects-settles",
    "ui-effects-rated",
    "ui-effects-of-rated",
    "ui-effects-over-rating",
    "ui-effects-settled-of-rated",
    "ui-effects-cold",
    "ui-effects-above",
    "ui-effects-belt",
    "ui-effects-belt-hint",
    "ui-effects-section",
    "ui-effects-tension",
    "ui-effects-pretension",
    "ui-effects-rating",
    "ui-effects-stretch",
    "ui-effects-slack",
    "ui-effects-double",
    "ui-effects-compare",
    "ui-effects-compare-hint",
    "ui-effects-effect",
    "ui-effects-quantity",
    "ui-effects-run-compare",
    "ui-effects-difference-peak",
    "ui-effects-difference-rms",
    "ui-effects-off",
];

impl Model {
    /// "X axis · Highest velocity [m/s]" for `axis.x.max_velocity_m_s`, as the parameter panel names it.
    pub(super) fn param_label(&self, path: &str) -> String {
        match path.rsplit_once('.') {
            Some(("effects", leaf)) => self.tr.tr(&format!("effect-{leaf}")).to_string(),
            Some((table, leaf)) => format!(
                "{} · {}",
                self.tr.tr(&format!("group-{}", table.replace('.', "-"))),
                self.tr.tr(&format!("param-{leaf}"))
            ),
            None => path.to_string(),
        }
    }

    /// "X axis · Following error [m]"
    pub fn signal_label(&self, signal: &SignalInfo) -> String {
        format!("{} · {} [{}]", self.tr.tr(&signal.owner_key), self.tr.tr(&signal.quantity_key), signal.unit)
    }

    /// The effect switches: (config path, label key, on).
    pub fn effects(&self) -> Vec<(String, String, bool)> {
        let leaves = self.config.leaves().into_iter();
        leaves
            .filter_map(|(path, value)| {
                Some((path.clone(), format!("effect-{}", path.strip_prefix("effects.")?), value.as_bool()?))
            })
            .collect()
    }

    /// The parameter panel: every numeric config value, grouped by its table.
    pub fn param_groups(&self) -> Vec<ParamGroup> {
        let mut groups: Vec<ParamGroup> = Vec::new();
        for (path, value) in self.config.leaves() {
            let Some((table, leaf)) = path.rsplit_once('.') else { continue };
            if table == "effects" || !(value.is_float() || value.is_integer()) {
                continue;
            }
            let key = format!("group-{}", table.replace('.', "-"));
            let param = (path.clone(), format!("param-{leaf}"), value);
            match groups.iter_mut().find(|g| g.key == key) {
                Some(group) => group.params.push(param),
                None => groups.push(ParamGroup { key, params: vec![param] }),
            }
        }
        groups
    }

    /// Whether the parameter `path` is listed under `filter`: its label (in the language shown) or its dotted path
    /// holds the filter, in any case. An empty filter lists all.
    pub fn param_matches(&self, path: &str, filter: &str) -> bool {
        let wanted = filter.trim().to_lowercase();
        wanted.is_empty()
            || path.to_lowercase().contains(&wanted)
            || self.param_label(path).to_lowercase().contains(&wanted)
    }

    /// The values of the config that differ from the machine's default: the dotted path, its label, the default
    /// and the value now, in the config's order. Values the default does not have (a machine file's extra keys) are
    /// listed with the default as `None`.
    pub fn changed_params(&self) -> Vec<(String, String, Option<Value>, Value)> {
        self.config
            .leaves()
            .into_iter()
            .filter_map(|(path, value)| {
                let default = self.default.get(&path).ok().cloned();
                (default.as_ref() != Some(&value)).then(|| (path.clone(), self.param_label(&path), default, value))
            })
            .collect()
    }

    /// Every translation key the panels and the 3D view can show for the current machine.
    pub fn keys_in_use(&self) -> Vec<String> {
        let mut keys = vec![self.entry.key.to_string()];
        keys.extend(MACHINES.iter().map(|m| m.key.to_string()));
        keys.extend(self.session.signals.iter().flat_map(|s| [s.owner_key.clone(), s.quantity_key.clone()]));
        keys.extend(self.scopes.iter().map(|s| s.quantity_key.clone()));
        keys.extend(self.scene.labels.iter().flat_map(|l| [l.owner_key.to_string(), l.unit_key.to_string()]));
        keys.extend(self.effects().into_iter().map(|(_, key, _)| key));
        for group in self.param_groups() {
            keys.push(group.key);
            keys.extend(group.params.into_iter().map(|(_, key, _)| key));
        }
        let headers = [
            &CYCLE_KEYS[..],
            &MOTOR_KEYS,
            &LIFE_KEYS,
            &VERDICT_KEYS,
            &BAND_KEYS,
            &WORST_KEYS,
            &NUMERICS_KEYS,
            &SENSITIVITY_KEYS,
            &OPTIMISED_KEYS,
            &SEARCH_KEYS,
            &TRACE_KEYS,
            &FIT_KEYS,
            &FIT_QUANTITIES,
            &FIT_DETAIL_KEYS,
            &FIT_QUANTITIES_TURNING,
            &FIT_DETAIL_KEYS_TURNING,
            &IDENTIFY_KEYS,
            &NOTES,
            &SWEEP_KEYS,
            &POINTS_KEYS,
            &OVERLAY_KEYS,
            &BREAKDOWN_KEYS,
            &FRICTION_KEYS,
            &EFFECT_KEYS,
            &VIEW_KEYS,
            &RUN_KEYS,
            &crate::insight::KEYS,
        ];
        keys.extend(headers.concat().into_iter().map(String::from));
        keys.extend(
            [
                "ui-analysis-ok",
                "ui-analysis-fail",
                "fit-axis-skipped",
                "fit-mass",
                "fit-viscous",
                "fit-coulomb",
                "fit-constant",
                "fit-stiffness",
                "fit-no-resonance",
            ]
            .map(String::from),
        );
        keys.extend(
            [
                "fit-joints-skipped",
                "fit-payload",
                "fit-joint-inertia",
                "fit-joint-viscous",
                "fit-joint-coulomb",
                "fit-joint-constant",
                "fit-alike",
                "fit-payload-step",
                "fit-axis-payload-step",
                "fit-link-mass",
                "fit-link-moment",
                "fit-combined",
                "fit-no-effect",
                "ui-trace-payload-step",
            ]
            .map(String::from),
        );
        keys.extend(
            [
                "fit-move-not-excited",
                "fit-move-no-key",
                "fit-move-stiffness",
                "ui-trace-payload",
                "ui-trace-stiffness-factor",
                "ui-trace-stiffness",
                "ui-trace-stiffness-hint",
            ]
            .map(String::from),
        );
        keys.extend(
            ["payload_factor"]
                .iter()
                .chain(&sim_components::identify::PAYLOAD_STEP_QUANTITIES)
                .chain(&sim_components::identify::JOINT_QUANTITIES)
                .chain(&sim_components::identify::LINK_QUANTITIES)
                .map(|q| joint_label(q)),
        );
        keys.extend(CHECKS.iter().map(|check| format!("check-{check}")));
        keys.extend(QUANTITIES.iter().map(|name| format!("identify-{name}")));
        keys.extend(["error-import-map", "error-import-signal", "error-import-unit"].map(String::from));
        let budget = self.cycle_report.as_ref().and_then(|(load, ..)| load.budget.as_ref());
        keys.extend(
            budget.into_iter().flat_map(|b| b.rows.iter().flat_map(|r| [r.owner_key.clone(), r.quantity_key.clone()])),
        );
        keys
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A machine file's motors that have no name of their own read "Motor X" by the axis each drives, in either
    /// language, not "motor-mx" or "Motor mx"; a name the file gives (`key`) or a registered machine has for the default
    /// stays.
    #[test]
    fn a_machine_files_motor_without_a_name_is_called_by_its_axis() {
        let file = |name: &str| {
            let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines").join(name);
            sim_machines::load_file(&path).unwrap()
        };
        let names = |model: &Model| -> Vec<String> {
            model.session.motors.iter().map(|m| model.tr.tr(m.key).to_string()).collect()
        };
        let mut model = Model::new(file("five-axis-table.toml"), "en");
        assert_eq!(names(&model), ["Motor X", "Motor Y", "Motor Z", "Motor A", "Motor C"]);
        model.set_language("de");
        assert_eq!(names(&model), ["Motor X", "Motor Y", "Motor Z", "Motor A", "Motor C"]);
        assert_eq!(names(&Model::new(file("corexy.toml"), "en")), ["Motor A", "Motor B"]);
        assert_eq!(names(&Model::new(file("delta-d3.toml"), "de")), ["Motor Arm 1", "Motor Arm 2", "Motor Arm 3"]);
    }
}
