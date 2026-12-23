//! A URDF file as a machine file: its chain as `[[machine.joint]]` nodes, and the tables an arm has besides (motors,
//! drives, gears, the profile's limits) from the registered arms, ready to run and to be changed.

use sim_components::rigid::Chain;
use sim_core::{Config, ConfigError};
use toml::{Table, Value};

/// The machine file of a URDF file's serial chain. The six-axis arm's motors, gears and limits stand in it as a start,
/// the last joint's again for a seventh; a sliding joint has the SCARA's screw. Its cycle turns every joint a tenth of
/// its range each way about the middle. All of that is for the user to replace: a URDF names no drives.
pub fn machine_file(urdf: &str, id: &str) -> Result<String, ConfigError> {
    chain_as_machine_file(&Chain::from_urdf(urdf)?, id)
}

/// `machine_file` of a chain, wherever it comes from (`cad_machine`: a CAD file whose joints were picked).
pub fn chain_as_machine_file(chain: &Chain, id: &str) -> Result<String, ConfigError> {
    let n = chain.bodies.len();
    if n > sim_components::chain::MOTOR_IDS.len() {
        return Err(ConfigError::Invalid(format!(
            "{n} moving joints, at most {}",
            sim_components::chain::MOTOR_IDS.len()
        )));
    }
    let of = |entry: &sim_core::MachineEntry| -> Table {
        entry.config().to_text().ok().and_then(|t| t.parse().ok()).unwrap_or_default()
    };
    let (mut cfg, scara) = (of(&machine_joint_kit::URDF_ARM), of(&machine_joint_kit::SCARA));
    let floats = |v: Vec<f64>| Value::Array(v.into_iter().map(Value::Float).collect());
    if chain.bodies.iter().any(|b| b.prismatic) {
        for table in ["screw", "slide"] {
            cfg.insert(table.into(), scara[table].clone());
        }
    }
    // The middle of each joint's range and a tenth of it, at most a radian or a fifth of a metre.
    let poses: Vec<[f64; 2]> = chain
        .bodies
        .iter()
        .map(|b| {
            let most = if b.prismatic { 0.2 } else { 1.0 };
            let (low, high) = b.limits.unwrap_or((-most, most));
            let step = (0.1 * (high - low)).min(most);
            [0.5 * (low + high) - step, 0.5 * (low + high) + step]
        })
        .collect();
    let pose = |end: usize| floats(poses.iter().map(|p| p[end]).collect());
    let mut table = |name: &str, change: &dyn Fn(&mut Table)| {
        if let Some(t) = cfg.get_mut(name).and_then(Value::as_table_mut) {
            change(t);
        }
    };
    table("arm", &|arm| {
        arm.remove("urdf_file");
        arm.remove("gear_ratios");
    });
    table("kinematics", &|k| {
        k.insert("tool_space".into(), Value::Boolean(false));
        k.insert("home_joints".into(), floats(poses.iter().map(|p| 0.5 * (p[0] + p[1])).collect()));
    });
    table("link_bending", &|l| {
        for key in ["outer_diameter_m", "wall_m"] {
            let known: Vec<f64> = l[key].as_array().into_iter().flatten().filter_map(Value::as_float).collect();
            l.insert(key.into(), floats((0..n).map(|k| known.get(k).copied().unwrap_or(0.0)).collect()));
        }
    });
    table("start", &|s| {
        s.insert("pose".into(), pose(0));
    });
    let segment = |end: usize, payload: bool| {
        Value::Table(Table::from_iter([
            ("target".to_string(), pose(end)),
            ("dwell_s".to_string(), Value::Float(0.1)),
            ("payload".to_string(), Value::Boolean(payload)),
        ]))
    };
    table("cycle", &|c| {
        c.insert("segment".into(), Value::Array(vec![segment(1, false), segment(0, true)]));
    });
    let quill = scara["axis"]["j3"].clone();
    table("axis", &|axes| {
        for k in 1..=9 {
            let key = format!("j{k}");
            match chain.bodies.get(k - 1) {
                None => {
                    axes.remove(&key);
                }
                Some(b) if b.prismatic => {
                    axes.insert(key, quill.clone());
                }
                Some(_) => {}
            }
        }
    });
    // Each joint's gearbox names its own ratio; a screw's motor sits on it (ratio 1).
    let shared = cfg.get("gearbox").and_then(|g| g.get("ratio")).and_then(Value::as_float).unwrap_or(1.0);
    for name in sim_components::catalog::PER_MOTOR_TABLES {
        if let Some(t) = cfg.get_mut(name).and_then(Value::as_table_mut) {
            t.retain(|k, v| !v.is_table() || k.parse::<usize>().is_ok_and(|k| k <= n));
        }
    }
    if let Some(gearbox) = cfg.get_mut("gearbox").and_then(Value::as_table_mut) {
        for (k, b) in chain.bodies.iter().enumerate() {
            let own = gearbox.entry((k + 1).to_string()).or_insert_with(|| Value::Table(Table::new()));
            if let Some(own) = own.as_table_mut() {
                if b.prismatic {
                    own.clear();
                    own.insert("ratio".into(), Value::Float(1.0));
                } else {
                    own.entry("ratio").or_insert(Value::Float(shared));
                }
            }
        }
    }
    // Estimates of values that are gone would name nothing.
    let known = Config::parse(&toml::to_string(&cfg).unwrap_or_default())?;
    if let Some(bounds) = cfg.get_mut("bounds").and_then(Value::as_table_mut) {
        bounds.retain(|table, _| known.get(table).is_ok());
    }
    let id: String = id.chars().map(|c| if c.is_ascii_alphanumeric() || "_-".contains(c) { c } else { '-' }).collect();
    let machine = [("version", Value::Integer(sim_netlist::VERSION)), ("id", id.clone().into()), ("name", id.into())];
    cfg.insert("machine".into(), Value::Table(machine.map(|(k, v)| (k.to_string(), v)).into_iter().collect()));
    let text = toml::to_string(&cfg).map_err(|e| ConfigError::Parse(e.to_string()))?;
    let nodes = sim_netlist::joint::nodes_of(chain, |k| format!("\"gearbox.{}.ratio\"", k + 1));
    Ok(format!("{}\n{nodes}", text.trim_end()))
}
