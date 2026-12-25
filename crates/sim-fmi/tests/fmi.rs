//! The FMU's C functions, called as an importing tool calls them, on every registered machine and the machine files
//! of machines/: a move commanded through the setpoint inputs gives bit for bit the signals of a plain `Sim` given the
//! same setpoints, and what the standard forbids is refused.

use sim_components::{Command, Sim, load_config};
use sim_core::MachineEntry;
use sim_fmi::api::*;
use sim_fmi::{Kind, Model};
use sim_machines::MACHINES;
use std::ffi::{CString, c_char};
use std::path::PathBuf;
use std::ptr::null;

/// The FMU's model files unpacked into a folder of their own, as a tool unpacks them; its resources as a URI.
fn unpack(entry: &'static MachineEntry, name: &str) -> (Model, CString) {
    let text = entry.config().to_text().unwrap();
    let model = Model::new(entry, &text, "en").unwrap();
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(format!("fmi-{name}-{}", entry.id));
    for (path, bytes) in model.files() {
        let file = dir.join(path);
        std::fs::create_dir_all(file.parent().unwrap()).unwrap();
        std::fs::write(file, bytes).unwrap();
    }
    // A space in the folder name would come percent-encoded; the URI keeps it plain where it can.
    let uri =
        format!("file:///{}", dir.join("resources").display().to_string().replace('\\', "/").trim_start_matches('/'));
    (model, CString::new(uri).unwrap())
}

/// The machine files of machines/ that the FMU builds from its resources (`resources/machine.toml`).
fn machine_files() -> Vec<&'static MachineEntry> {
    ["h-bot.toml", "corexy.toml", "xyz-portal.toml"]
        .iter()
        .map(|name| {
            sim_machines::load_file(&PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../machines").join(name))
                .unwrap_or_else(|e| panic!("{e}"))
        })
        .collect()
}

fn instantiate(guid: &str, resources: &CString, kind: i32) -> fmi2Component {
    let (name, guid) = (CString::new("test").unwrap(), CString::new(guid).unwrap());
    unsafe { fmi2Instantiate(name.as_ptr(), kind, guid.as_ptr(), resources.as_ptr(), null(), 0, 0) }
}

fn vr(model: &Model, kind: &Kind) -> u32 {
    model.variables.iter().position(|v| &v.kind == kind).unwrap() as u32
}

fn get_reals(c: fmi2Component, refs: &[u32]) -> Vec<f64> {
    let mut out = vec![0.0; refs.len()];
    assert_eq!(unsafe { fmi2GetReal(c, refs.as_ptr(), refs.len(), out.as_mut_ptr()) }, fmi2OK);
    out
}

fn start(c: fmi2Component) {
    unsafe {
        assert_eq!(fmi2SetupExperiment(c, 0, 0.0, 0.0, 0, 0.0), fmi2OK);
        assert_eq!(fmi2EnterInitializationMode(c), fmi2OK);
        assert_eq!(fmi2ExitInitializationMode(c), fmi2OK);
    }
}

#[test]
fn a_move_through_the_fmu_matches_a_plain_simulation_bit_for_bit() {
    for entry in MACHINES.iter().copied().chain(machine_files()) {
        let (model, resources) = unpack(entry, "move");
        // A machine file goes along with the FMU, a registered machine is found by its id.
        assert_eq!(
            model.files().iter().any(|(path, _)| path == "resources/machine.toml"),
            !sim_fmi::is_registered(entry),
            "{}",
            entry.id
        );
        let cfg = load_config(entry, &model.config_text).unwrap();
        let mut sim = Sim::new(entry, &cfg).unwrap();
        let signals: Vec<u32> = model
            .variables
            .iter()
            .enumerate()
            .filter(|(_, v)| matches!(v.kind, Kind::Signal(_)))
            .map(|(i, _)| i as u32)
            .collect();
        assert_eq!(signals.len(), sim.signal_infos().len(), "{}: every signal is a variable", entry.id);
        let c = instantiate(&model.guid, &resources, fmi2CoSimulation);
        assert!(!c.is_null(), "{}", entry.id);
        start(c);
        // Before the first step: the machine at rest at its start pose.
        let (mut expected, mut found) = (Vec::new(), get_reals(c, &signals));
        sim.sample(&mut expected);
        assert_eq!(found, expected, "{}: at the start", entry.id);
        let position = sim.signal_index(&format!("axis.{}.position", sim.machine.axes()[0].id)).unwrap();
        let (start_position, start_setpoint) = (found[position], sim.control.set_pos[0]);

        // A ramp on the first axis at a fifth of its speed limit, one setpoint per setpoint interval, then a hold.
        let interval = cfg.positive("profile.setpoint_interval_s").unwrap();
        let axis = sim.machine.axes()[0].clone();
        let setpoint = vr(&model, &Kind::Setpoint(0));
        let mut target = sim.control.set_pos.clone();
        let (step, direction) =
            (0.2 * axis.max_vel * interval, if target[0] < 0.5 * (axis.min + axis.max) { 1.0 } else { -1.0 });
        let steps = (interval / sim.dt).round() as u64;
        // Held as long as an input shaper gives the last setpoint out, too: up to one and a half periods of its mode (a stacker
        // crane's mast, 2.8 Hz, was 10 mm short of its ramp).
        let shaped = cfg.bool("effects.input_shaping").unwrap_or(false);
        let held = if shaped { 1.5 / cfg.f64("profile.shaper_frequency_hz").unwrap() } else { 0.0 };
        for k in 0..40 + (held / interval).ceil() as usize {
            if k < 20 {
                target[0] += direction * step;
            }
            unsafe { assert_eq!(fmi2SetReal(c, &setpoint, 1, &target[0]), fmi2OK) };
            let time = k as f64 * interval;
            assert_eq!(unsafe { fmi2DoStep(c, time, interval, 1) }, fmi2OK, "{} at {time}", entry.id);
            if target != sim.control.external_setpoint() {
                sim.command(Command::Setpoint(target.clone())).unwrap();
            }
            for _ in 0..steps {
                sim.step();
            }
            sim.sample(&mut expected);
            found = get_reals(c, &signals);
            assert_eq!(found, expected, "{} at {time}", entry.id);
        }
        // It moved by the ramp, to 1 mm, and the setpoint input reads back as set. The tool by what its setpoint moved: it
        // stands off its setpoint by what the gears give under the load, at the start as at the end (the palletiser's
        // arm some 1 mm below it with its 20 kg). Where the machine's settling tolerance is wider, to that: a geared arm's
        // mesh friction (effects.gearbox_mesh_friction) sticks within its band, so the gears give by another amount after
        // a move than at rest before it (the palletiser 1.3 mm short of its 48 mm ramp, within its 4 mm).
        let (moved, ramp) = (found[position] - start_position, target[0] - start_setpoint);
        let tolerance = f64::max(1e-3, cfg.f64("ratings.settling_tolerance_m").unwrap_or(0.0));
        assert!((moved - ramp).abs() < tolerance, "{}: moved {moved} for a ramp of {ramp}", entry.id);
        assert_eq!(get_reals(c, &[setpoint])[0], target[0]);
        unsafe {
            assert_eq!(fmi2Terminate(c), fmi2OK);
            fmi2FreeInstance(c);
        }
    }
}

#[test]
fn what_the_standard_forbids_is_refused() {
    let entry = MACHINES[0];
    let (model, resources) = unpack(entry, "errors");
    // Another GUID, another FMU type, resources that are not there.
    assert!(instantiate("{00000000-0000-0000-0000-000000000000}", &resources, fmi2CoSimulation).is_null());
    assert!(instantiate(&model.guid, &resources, 0).is_null());
    assert!(instantiate(&model.guid, &CString::new("file:///nowhere/at/all").unwrap(), fmi2CoSimulation).is_null());

    // A config file that is not one: refused on leaving initialisation, and accepted once the parameter is back to empty.
    let c = instantiate(&model.guid, &resources, fmi2CoSimulation);
    assert!(!c.is_null());
    let bad = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("fmi-bad.toml");
    std::fs::write(&bad, "this is = not [a config").unwrap();
    let config_file = vr(&model, &Kind::ConfigFile);
    let (bad, empty) = (CString::new(bad.display().to_string()).unwrap(), CString::new("").unwrap());
    unsafe {
        assert_eq!(fmi2SetString(c, &config_file, 1, &bad.as_ptr()), fmi2OK);
        assert_eq!(fmi2EnterInitializationMode(c), fmi2OK);
        assert_eq!(fmi2ExitInitializationMode(c), fmi2Error);
        assert_eq!(fmi2SetString(c, &config_file, 1, &empty.as_ptr()), fmi2OK);
        assert_eq!(fmi2ExitInitializationMode(c), fmi2OK);
    }
    let dt = model.config_text.lines().find_map(|l| l.trim().strip_prefix("dt_s = ")).unwrap().parse::<f64>().unwrap();
    unsafe {
        // A step that is not a whole number of base steps, one from elsewhere than where the simulation stands.
        assert_eq!(fmi2DoStep(c, 0.0, 1.5 * dt, 1), fmi2Error);
        assert_eq!(fmi2DoStep(c, 1.0, dt, 1), fmi2Error);
        assert_eq!(fmi2DoStep(c, 0.0, 16.0 * dt, 1), fmi2OK);
        assert_eq!(fmi2DoStep(c, 16.0 * dt, dt, 1), fmi2OK);
        // Parameters are fixed once initialised; outputs are never set; unknown value references.
        assert_eq!(fmi2SetString(c, &config_file, 1, &empty.as_ptr()), fmi2Error);
        let output = vr(&model, &Kind::Signal(1));
        assert_eq!(fmi2SetReal(c, &output, 1, &0.0), fmi2Error);
        let mut value = 0.0;
        assert_eq!(fmi2GetReal(c, &1_000_000, 1, &mut value), fmi2Error);
        assert_eq!(fmi2GetReal(c, &config_file, 1, &mut value), fmi2Error);
        let mut integer = 0;
        assert_eq!(fmi2GetInteger(c, &0, 1, &mut integer), fmi2Error);
        assert_eq!(fmi2GetInteger(c, null(), 0, &mut integer), fmi2OK);
        // What this FMU does not support; a state that is not one.
        assert_eq!(fmi2CancelStep(c), fmi2Error);
        assert_eq!(fmi2SetFMUstate(c, std::ptr::null_mut()), fmi2Error);
        let mut state = std::ptr::null_mut();
        assert_eq!(fmi2DeSerializeFMUstate(c, c"sim-fmi state 2".as_ptr(), 16, &mut state), fmi2Error);
        assert!(state.is_null());
        // The parameters read back; the machine is the one of the FMU.
        let machine = vr(&model, &Kind::Machine);
        let mut text: *const c_char = null();
        assert_eq!(fmi2GetString(c, &machine, 1, &mut text), fmi2OK);
        assert_eq!(std::ffi::CStr::from_ptr(text).to_str().unwrap(), entry.id);
        // A reset starts over: initialisation again, from time 0.
        assert_eq!(fmi2Reset(c), fmi2OK);
        assert_eq!(fmi2DoStep(c, 0.0, dt, 1), fmi2Error);
        start(c);
        assert_eq!(fmi2DoStep(c, 0.0, dt, 1), fmi2OK);
        assert_eq!(std::ffi::CStr::from_ptr(fmi2GetVersion()).to_str().unwrap(), "2.0");
        assert_eq!(std::ffi::CStr::from_ptr(fmi2GetTypesPlatform()).to_str().unwrap(), "default");
        fmi2FreeInstance(c);
    }
}

/// Values are read from initialisation mode on, as FMI 2.0 has it: read before, the time output stayed at 0 after a
/// start time of 5 s was set up. A step of infinite size (which looped for ever) or at a time that is not a number
/// (which passed every comparison) is refused.
#[test]
fn early_reads_and_steps_that_are_not_finite_are_refused() {
    let entry = MACHINES[0];
    let (model, resources) = unpack(entry, "finite");
    let c = instantiate(&model.guid, &resources, fmi2CoSimulation);
    let time = vr(&model, &Kind::Signal(0));
    assert_eq!(model.variables[time as usize].name, "time");
    let dt = model.config_text.lines().find_map(|l| l.trim().strip_prefix("dt_s = ")).unwrap().parse::<f64>().unwrap();
    let mut value = 0.0;
    unsafe {
        assert_eq!(fmi2GetReal(c, &time, 1, &mut value), fmi2Error);
        assert_eq!(fmi2SetupExperiment(c, 0, 0.0, 5.0, 0, 0.0), fmi2OK);
        assert_eq!(fmi2EnterInitializationMode(c), fmi2OK);
        assert_eq!(fmi2ExitInitializationMode(c), fmi2OK);
        assert_eq!(get_reals(c, &[time]), [5.0]);
        assert_eq!(fmi2DoStep(c, f64::NAN, dt, 1), fmi2Error);
        assert_eq!(fmi2DoStep(c, 5.0, f64::NAN, 1), fmi2Error);
        assert_eq!(fmi2DoStep(c, 5.0, f64::INFINITY, 1), fmi2Error);
        assert_eq!(fmi2DoStep(c, f64::INFINITY, dt, 1), fmi2Error);
        assert_eq!(fmi2DoStep(c, 5.0, dt, 1), fmi2OK);
        assert_eq!(get_reals(c, &[time]), [5.0 + dt]);
        fmi2FreeInstance(c);
    }
}

/// A start time that is not a number was accepted, and then every communication point passed; a stop time or a
/// tolerance that is defined but not finite is refused too, one that is not defined is not read.
#[test]
fn an_experiment_that_is_not_finite_is_refused() {
    let entry = MACHINES[0];
    let (model, resources) = unpack(entry, "experiment");
    let c = instantiate(&model.guid, &resources, fmi2CoSimulation);
    let dt = model.config_text.lines().find_map(|l| l.trim().strip_prefix("dt_s = ")).unwrap().parse::<f64>().unwrap();
    unsafe {
        assert_eq!(fmi2SetupExperiment(c, 0, 0.0, f64::NAN, 0, 0.0), fmi2Error);
        assert_eq!(fmi2SetupExperiment(c, 0, 0.0, 0.0, 1, f64::INFINITY), fmi2Error);
        assert_eq!(fmi2SetupExperiment(c, 1, f64::NAN, 0.0, 0, 0.0), fmi2Error);
        assert_eq!(fmi2SetupExperiment(c, 0, f64::NAN, 2.0, 0, f64::NAN), fmi2OK);
        assert_eq!(fmi2EnterInitializationMode(c), fmi2OK);
        assert_eq!(fmi2ExitInitializationMode(c), fmi2OK);
        assert_eq!(fmi2DoStep(c, 7.0, dt, 1), fmi2Error);
        assert_eq!(fmi2DoStep(c, 2.0, dt, 1), fmi2OK);
        fmi2FreeInstance(c);
    }
}

/// A finite step of 1e20 s ran u64::MAX base steps (the conversion saturates): the importer hung. More base steps
/// than a u32 holds are refused.
#[test]
fn a_step_too_long_to_run_is_refused() {
    let entry = MACHINES[0];
    let (model, resources) = unpack(entry, "long");
    let c = instantiate(&model.guid, &resources, fmi2CoSimulation);
    let dt = model.config_text.lines().find_map(|l| l.trim().strip_prefix("dt_s = ")).unwrap().parse::<f64>().unwrap();
    start(c);
    unsafe {
        assert_eq!(fmi2DoStep(c, 0.0, 1e20, 1), fmi2Error);
        assert_eq!(fmi2DoStep(c, 0.0, (u32::MAX as f64 + 1.0) * dt, 1), fmi2Error);
        assert_eq!(fmi2DoStep(c, 0.0, dt, 1), fmi2OK);
        fmi2FreeInstance(c);
    }
}

#[test]
fn effect_switches_and_the_drive_enable_act_on_the_simulation() {
    let entry = MACHINES[0];
    let (model, resources) = unpack(entry, "switches");
    let cfg = load_config(entry, &model.config_text).unwrap();
    // Every effect of the config is a parameter, with the config's value as its start.
    for (path, value) in cfg.leaves() {
        if let (Some(name), Some(on)) = (path.strip_prefix("effects."), value.as_bool()) {
            let v = &model.variables[vr(&model, &Kind::Effect(name.into())) as usize];
            assert_eq!(v.start.as_deref(), Some(on.to_string().as_str()), "{path}");
        }
    }
    // The first effect switched over through its parameter gives the simulation of the config switched over.
    let (name, on) = cfg
        .leaves()
        .into_iter()
        .find_map(|(p, v)| Some((p.strip_prefix("effects.")?.to_string(), v.as_bool()?)))
        .unwrap();
    let mut switched = cfg.clone();
    switched.set_text(&format!("effects.{name} = {}", !on)).unwrap();
    let mut sim = Sim::new(entry, &switched).unwrap();
    let c = instantiate(&model.guid, &resources, fmi2CoSimulation);
    let (effect, enable) = (vr(&model, &Kind::Effect(name.clone())), vr(&model, &Kind::Enable));
    unsafe { assert_eq!(fmi2SetBoolean(c, &effect, 1, &(!on as i32)), fmi2OK) };
    start(c);
    let signals: Vec<u32> = model
        .variables
        .iter()
        .enumerate()
        .filter(|(_, v)| matches!(v.kind, Kind::Signal(_)))
        .map(|(i, _)| i as u32)
        .collect();
    let mut expected = Vec::new();
    // Drives off after the first step: the controller disables them as the command would.
    for k in 0..4 {
        if k == 1 {
            unsafe { assert_eq!(fmi2SetBoolean(c, &enable, 1, &0), fmi2OK) };
            sim.command(Command::Disable).unwrap();
        }
        let size = 16.0 * sim.dt;
        assert_eq!(unsafe { fmi2DoStep(c, k as f64 * size, size, 1) }, fmi2OK);
        for _ in 0..16 {
            sim.step();
        }
        sim.sample(&mut expected);
        assert_eq!(get_reals(c, &signals), expected, "step {k}");
    }
    let mut read = 1;
    unsafe {
        assert_eq!(fmi2GetBoolean(c, &effect, 1, &mut read), fmi2OK);
        assert_eq!(read != 0, !on);
        fmi2FreeInstance(c);
    }
}

/// Saved after a few steps, the state brings the simulation back bit for bit: set on the same instance after it ran
/// on, and serialized and set on a second instance, the steps after it give the same signals as the first time.
#[test]
fn a_saved_fmu_state_restores_the_simulation_bit_for_bit() {
    let entry = MACHINES[0];
    let (model, resources) = unpack(entry, "state");
    let signals: Vec<u32> = model
        .variables
        .iter()
        .enumerate()
        .filter(|(_, v)| matches!(v.kind, Kind::Signal(_)))
        .map(|(i, _)| i as u32)
        .collect();
    let (setpoint, enable) = (vr(&model, &Kind::Setpoint(0)), vr(&model, &Kind::Enable));
    let interval: f64 = model
        .config_text
        .lines()
        .find_map(|l| l.trim().strip_prefix("setpoint_interval_s = "))
        .unwrap()
        .parse()
        .unwrap();
    let first: f64 = model.variables[setpoint as usize].start.as_ref().unwrap().parse().unwrap();
    // One communication step: a setpoint 1 mm on, the drives off at step 6.
    let step = |c: fmi2Component, k: usize| {
        let target = first + 0.001 * k.min(8) as f64;
        unsafe {
            assert_eq!(fmi2SetReal(c, &setpoint, 1, &target), fmi2OK);
            assert_eq!(fmi2SetBoolean(c, &enable, 1, &((k != 6) as i32)), fmi2OK);
            assert_eq!(fmi2DoStep(c, k as f64 * interval, interval, 1), fmi2OK, "step {k}");
        }
        get_reals(c, &signals)
    };
    let c = instantiate_started(&model, &resources);
    for k in 0..4 {
        step(c, k);
    }
    let mut state = std::ptr::null_mut();
    unsafe { assert_eq!(fmi2GetFMUstate(c, &mut state), fmi2OK) };
    let after: Vec<Vec<f64>> = (4..10).map(|k| step(c, k)).collect();
    // Back on the same instance; the state may be taken again into the same handle.
    unsafe {
        assert_eq!(fmi2SetFMUstate(c, state), fmi2OK);
        assert_eq!(fmi2GetFMUstate(c, &mut state), fmi2OK);
    }
    let again: Vec<Vec<f64>> = (4..10).map(|k| step(c, k)).collect();
    assert_eq!(again, after);
    // Serialized, and set on another instance of the FMU.
    let mut size = 0;
    let mut bytes = Vec::new();
    unsafe {
        assert_eq!(fmi2SerializedFMUstateSize(c, state, &mut size), fmi2OK);
        bytes.resize(size, 0);
        assert_eq!(fmi2SerializeFMUstate(c, state, bytes.as_mut_ptr() as *mut c_char, size), fmi2OK);
        assert_eq!(fmi2SerializeFMUstate(c, state, bytes.as_mut_ptr() as *mut c_char, size - 1), fmi2Error);
        assert!(bytes.starts_with(b"sim-fmi state 12\0"));
        assert_eq!(fmi2FreeFMUstate(c, &mut state), fmi2OK);
        assert!(state.is_null());
        fmi2FreeInstance(c);
    }
    let other = instantiate(&model.guid, &resources, fmi2CoSimulation);
    let mut restored = std::ptr::null_mut();
    unsafe {
        assert_eq!(fmi2DeSerializeFMUstate(other, bytes.as_ptr() as *const c_char, size, &mut restored), fmi2OK);
        assert_eq!(fmi2SetFMUstate(other, restored), fmi2OK);
        assert_eq!(fmi2FreeFMUstate(other, &mut restored), fmi2OK);
    }
    let elsewhere: Vec<Vec<f64>> = (4..10).map(|k| step(other, k)).collect();
    assert_eq!(elsewhere, after);
    // A cut-off state is refused.
    unsafe {
        assert_eq!(fmi2DeSerializeFMUstate(other, bytes.as_ptr() as *const c_char, size - 1, &mut restored), fmi2Error);
        fmi2FreeInstance(other);
    }
}

/// The outputs depend on no input directly: a setpoint changed at a communication point changes no output there (the
/// finite difference by hand is zero), and the directional derivative is zero. Only outputs by inputs are accepted.
#[test]
fn the_directional_derivative_is_the_finite_difference_zero() {
    let entry = MACHINES[0];
    let (model, resources) = unpack(entry, "derivative");
    let c = instantiate_started(&model, &resources);
    let outputs: Vec<u32> =
        model.variables.iter().enumerate().filter(|(_, v)| v.causality() == "output").map(|(i, _)| i as u32).collect();
    let setpoint = vr(&model, &Kind::Setpoint(0));
    let interval: f64 = model
        .config_text
        .lines()
        .find_map(|l| l.trim().strip_prefix("setpoint_interval_s = "))
        .unwrap()
        .parse()
        .unwrap();
    unsafe { assert_eq!(fmi2DoStep(c, 0.0, interval, 1), fmi2OK) };
    let base = get_reals(c, &outputs);
    let u = get_reals(c, &[setpoint])[0];
    let h = 1e-4;
    unsafe { assert_eq!(fmi2SetReal(c, &setpoint, 1, &(u + h)), fmi2OK) };
    let by_hand: Vec<f64> = get_reals(c, &outputs).iter().zip(&base).map(|(a, b)| (a - b) / h).collect();
    let mut derivative = vec![f64::NAN; outputs.len()];
    unsafe {
        assert_eq!(
            fmi2GetDirectionalDerivative(
                c,
                outputs.as_ptr(),
                outputs.len(),
                &setpoint,
                1,
                &1.0,
                derivative.as_mut_ptr()
            ),
            fmi2OK
        );
        assert_eq!(derivative, by_hand);
        assert!(derivative.iter().all(|d| *d == 0.0));
        // An input as unknown, an output as known.
        assert_eq!(
            fmi2GetDirectionalDerivative(c, &setpoint, 1, &setpoint, 1, &1.0, derivative.as_mut_ptr()),
            fmi2Error
        );
        assert_eq!(
            fmi2GetDirectionalDerivative(c, &outputs[0], 1, &outputs[1], 1, &1.0, derivative.as_mut_ptr()),
            fmi2Error
        );
        fmi2FreeInstance(c);
    }
}

/// Where the serialized state's start time, each set value (its tag) and its sample (the length in front of it) are:
/// the layout of `FmuState::to_bytes` up to there, with `sim_fmi::crc32` over everything before the last four bytes.
fn state_offsets(bytes: &[u8]) -> (usize, Vec<usize>, usize) {
    let u64_at = |at: usize| u64::from_le_bytes(bytes[at..at + 8].try_into().unwrap()) as usize;
    let mut at = b"sim-fmi state 12\0".len();
    for _ in 0..2 {
        at += 8 + u64_at(at);
    }
    let start_time = at + 1;
    at = start_time + 8 + 3;
    // The fault text taken up (`fault_applied`).
    at += 8 + u64_at(at);
    let count = u64_at(at);
    at += 8;
    let mut values = Vec::new();
    for _ in 0..count {
        values.push(at);
        at += match bytes[at] {
            0 => 1,
            1 => 9,
            2 => 2,
            _ => 9 + u64_at(at + 1),
        };
    }
    assert_eq!(bytes[at], 1, "a snapshot follows");
    (start_time, values, at + 1)
}

fn sealed(mut body: Vec<u8>) -> Vec<u8> {
    let crc = sim_fmi::crc32(&body);
    body.extend(crc.to_le_bytes());
    body
}

/// A serialized state with a flipped byte, a truncated sample, a start time that is not a number or a set value of
/// another type than its variable's is refused as the
/// state is deserialized, with `fmi2Error` and a log message; the instance, which went back to the state before, goes
/// on as it did.
#[test]
fn a_damaged_serialized_state_is_refused_and_the_instance_goes_on() {
    let entry = MACHINES[0];
    let (model, resources) = unpack(entry, "damaged");
    let dt = model.config_text.lines().find_map(|l| l.trim().strip_prefix("dt_s = ")).unwrap().parse::<f64>().unwrap();
    let (time, size) = (vr(&model, &Kind::Signal(0)), 16.0 * dt);
    let c = instantiate_started(&model, &resources);
    let step = |k: usize| {
        unsafe { assert_eq!(fmi2DoStep(c, k as f64 * size, size, 1), fmi2OK) };
        get_reals(c, &[time])
    };
    (0..3).for_each(|k| drop(step(k)));
    let mut state = std::ptr::null_mut();
    let (mut n, mut bytes) = (0, Vec::new());
    unsafe {
        assert_eq!(fmi2GetFMUstate(c, &mut state), fmi2OK);
        assert_eq!(fmi2SerializedFMUstateSize(c, state, &mut n), fmi2OK);
        bytes.resize(n, 0);
        assert_eq!(fmi2SerializeFMUstate(c, state, bytes.as_mut_ptr() as *mut c_char, n), fmi2OK);
    }
    let after: Vec<_> = (3..6).map(step).collect();
    let (start_time, values, sample) = state_offsets(&bytes);
    let body = &bytes[..bytes.len() - 4];
    let signals = u64::from_le_bytes(body[sample..sample + 8].try_into().unwrap()) as usize;
    assert!(signals > 1);
    let mut flipped = bytes.clone();
    flipped[sample + 8 + 3] ^= 4;
    let mut not_a_number = body.to_vec();
    not_a_number[start_time..start_time + 8].copy_from_slice(&f64::NAN.to_le_bytes());
    // The sample one number short, its length in front corrected, the checksum right.
    let mut short = body[..sample].to_vec();
    short.extend((signals as u64 - 1).to_le_bytes());
    short.extend(&body[sample + 8..sample + 8 + 8 * (signals - 1)]);
    short.extend(&body[sample + 8 + 8 * signals..]);
    // The sample's time not finite.
    let mut late = body.to_vec();
    late[sample + 8..sample + 16].copy_from_slice(&f64::INFINITY.to_le_bytes());
    // A Boolean set for the time output, a Real (outputs are never set: its tag is 0, none).
    let at = values[time as usize];
    assert_eq!(body[at], 0);
    let mut boolean = body[..at].to_vec();
    boolean.extend([2, 1]);
    boolean.extend(&body[at + 1..]);
    for (what, damaged) in [
        ("flipped", flipped),
        ("start time", sealed(not_a_number)),
        ("short", sealed(short)),
        ("time", sealed(late)),
        ("type", sealed(boolean)),
    ] {
        let mut slot = std::ptr::null_mut();
        let status = unsafe { fmi2DeSerializeFMUstate(c, damaged.as_ptr() as *const c_char, damaged.len(), &mut slot) };
        assert_eq!((what, status), (what, fmi2Error));
        assert!(slot.is_null());
    }
    // Set back to the state, the instance gives the steps it gave.
    unsafe { assert_eq!(fmi2SetFMUstate(c, state), fmi2OK) };
    assert_eq!((3..6).map(step).collect::<Vec<_>>(), after);
    unsafe {
        assert_eq!(fmi2FreeFMUstate(c, &mut state), fmi2OK);
        fmi2FreeInstance(c);
    }
}

/// A string that is not UTF-8 was read as the empty string (a `config_file` of it ran the embedded config); it is
/// refused and the value stays. Booleans and strings are read from initialisation mode on, as Reals are.
#[test]
fn a_string_that_is_not_utf8_is_refused_and_reads_wait_for_initialisation() {
    let entry = MACHINES[0];
    let (model, resources) = unpack(entry, "strings");
    let c = instantiate(&model.guid, &resources, fmi2CoSimulation);
    let (config_file, enable) = (vr(&model, &Kind::ConfigFile), vr(&model, &Kind::Enable));
    let (mut on, mut text) = (0, null());
    unsafe {
        assert_eq!(fmi2GetBoolean(c, &enable, 1, &mut on), fmi2Error);
        assert_eq!(fmi2GetString(c, &config_file, 1, &mut text), fmi2Error);
        let bad = [0xffu8, 0xfe, 0];
        let bad = bad.as_ptr() as *const c_char;
        assert_eq!(fmi2SetString(c, &config_file, 1, &bad), fmi2Error);
        assert_eq!(fmi2SetupExperiment(c, 0, 0.0, 0.0, 0, 0.0), fmi2OK);
        assert_eq!(fmi2EnterInitializationMode(c), fmi2OK);
        assert_eq!(fmi2GetBoolean(c, &enable, 1, &mut on), fmi2OK);
        assert_eq!(fmi2GetString(c, &config_file, 1, &mut text), fmi2OK);
        assert_eq!(std::ffi::CStr::from_ptr(text).to_bytes(), b"");
        assert_eq!(fmi2SetString(c, &config_file, 1, &bad), fmi2Error);
        assert_eq!(fmi2GetString(c, &config_file, 1, &mut text), fmi2OK);
        assert_eq!(std::ffi::CStr::from_ptr(text).to_bytes(), b"");
        fmi2FreeInstance(c);
    }
}

/// `program.orientation_speed_rad_s` is read with the simulation, for every path `command.run_path` plans: a config
/// whose speed is not above 0 is refused on leaving initialisation (it was refused at each run_path before).
#[test]
fn an_orientation_speed_not_above_zero_is_refused_when_the_simulation_is_built() {
    let entry = MACHINES[0];
    let (model, resources) = unpack(entry, "orientation");
    let file = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(format!("fmi-orientation-{}.toml", entry.id));
    std::fs::write(&file, format!("{}\n[program]\norientation_speed_rad_s = 0.0\n", model.config_text)).unwrap();
    let c = instantiate(&model.guid, &resources, fmi2CoSimulation);
    set_text(c, vr(&model, &Kind::ConfigFile), file.to_str().unwrap());
    unsafe {
        assert_eq!(fmi2EnterInitializationMode(c), fmi2OK);
        assert_eq!(fmi2ExitInitializationMode(c), fmi2Error);
        fmi2FreeInstance(c);
    }
}

fn instantiate_started(model: &Model, resources: &CString) -> fmi2Component {
    let c = instantiate(&model.guid, resources, fmi2CoSimulation);
    start(c);
    c
}

#[test]
fn the_guid_changes_with_the_model_description() {
    let entry = MACHINES[0];
    let text = entry.config().to_text().unwrap();
    let (a, b) = (Model::new(entry, &text, "en").unwrap(), Model::new(entry, &text, "en").unwrap());
    assert_eq!(a.guid, b.guid);
    assert_ne!(a.guid, Model::new(entry, &text, "de").unwrap().guid, "the descriptions are part of it");
    let mut cfg = entry.config();
    // An effect switch: the FMU's boolean start values are the effects (`drive.braking_module` is no variable).
    let (name, on) = cfg
        .leaves()
        .into_iter()
        .filter(|(p, _)| p.starts_with("effects."))
        .find_map(|(p, v)| Some((p, v.as_bool()?)))
        .unwrap();
    cfg.set_text(&format!("{name} = {}", !on)).unwrap();
    assert_ne!(a.guid, Model::new(entry, &cfg.to_text().unwrap(), "en").unwrap().guid, "a start value is part of it");
}

fn set_bool(c: fmi2Component, vr: u32, on: bool) {
    unsafe { assert_eq!(fmi2SetBoolean(c, &vr, 1, &(on as i32)), fmi2OK) };
}

fn set_text(c: fmi2Component, vr: u32, text: &str) {
    let text = CString::new(text).unwrap();
    unsafe { assert_eq!(fmi2SetString(c, &vr, 1, &text.as_ptr()), fmi2OK) };
}

fn signal_refs(model: &Model) -> Vec<u32> {
    let signals = model.variables.iter().enumerate().filter(|(_, v)| matches!(v.kind, Kind::Signal(_)));
    signals.map(|(i, _)| i as u32).collect()
}

/// A state whose simulation cannot be built again (its config file is gone) is refused, and the instance goes on
/// where it was: before, it was left in step mode without a simulation, and every later step was refused.
#[test]
fn a_state_that_cannot_be_set_leaves_the_instance_as_it_was() {
    let entry = MACHINES[0];
    let (model, resources) = unpack(entry, "atomic");
    let file = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(format!("fmi-atomic-{}.toml", entry.id));
    std::fs::write(&file, &model.config_text).unwrap();
    let cfg = load_config(entry, &model.config_text).unwrap();
    let mut sim = Sim::new(entry, &cfg).unwrap();
    let interval = cfg.positive("profile.setpoint_interval_s").unwrap();
    let steps = (interval / sim.dt).round() as u64;
    let signals = signal_refs(&model);
    let c = instantiate(&model.guid, &resources, fmi2CoSimulation);
    set_text(c, vr(&model, &Kind::ConfigFile), file.to_str().unwrap());
    set_bool(c, vr(&model, &Kind::Cycle), true);
    start(c);
    sim.command(Command::StartCycle).unwrap();
    let mut state = std::ptr::null_mut();
    let mut expected = Vec::new();
    for k in 0..12 {
        if k == 4 {
            unsafe { assert_eq!(fmi2GetFMUstate(c, &mut state), fmi2OK) };
        }
        if k == 8 {
            std::fs::remove_file(&file).unwrap();
            unsafe { assert_eq!(fmi2SetFMUstate(c, state), fmi2Error) };
        }
        unsafe { assert_eq!(fmi2DoStep(c, k as f64 * interval, interval, 1), fmi2OK, "step {k}") };
        (0..steps).for_each(|_| sim.step());
        sim.sample(&mut expected);
        assert_eq!(get_reals(c, &signals), expected, "step {k}");
    }
    unsafe {
        assert_eq!(fmi2FreeFMUstate(c, &mut state), fmi2OK);
        fmi2FreeInstance(c);
    }
}

/// On every machine with its cycle started through `command.cycle`: a state taken on the way, set after the
/// simulation ran on, gives bit for bit the steps it gave the first time, from its snapshot; serialized with the
/// snapshot as bytes and set on a new instance (no steps to replay: a serialized state has none), the same again.
#[test]
fn a_restored_snapshot_continues_as_the_simulation_did_on_every_machine() {
    for entry in MACHINES.iter().copied().chain(machine_files()) {
        let (model, resources) = unpack(entry, "snapshot");
        let cfg = load_config(entry, &model.config_text).unwrap();
        let interval = cfg.positive("profile.setpoint_interval_s").unwrap();
        let signals = signal_refs(&model);
        let step = |c: fmi2Component, k: usize| {
            unsafe { assert_eq!(fmi2DoStep(c, k as f64 * interval, interval, 1), fmi2OK, "{} step {k}", entry.id) };
            get_reals(c, &signals)
        };
        let c = instantiate(&model.guid, &resources, fmi2CoSimulation);
        set_bool(c, vr(&model, &Kind::Cycle), true);
        start(c);
        for k in 0..15 {
            step(c, k);
        }
        let mut state = std::ptr::null_mut();
        unsafe { assert_eq!(fmi2GetFMUstate(c, &mut state), fmi2OK) };
        let at_state = get_reals(c, &signals);
        let after: Vec<Vec<f64>> = (15..30).map(|k| step(c, k)).collect();
        unsafe { assert_eq!(fmi2SetFMUstate(c, state), fmi2OK) };
        assert_eq!(get_reals(c, &signals), at_state, "{}: the outputs at the state", entry.id);
        assert_eq!((15..30).map(|k| step(c, k)).collect::<Vec<_>>(), after, "{}: from the snapshot", entry.id);
        let mut size = 0;
        let mut bytes = Vec::new();
        let other = instantiate(&model.guid, &resources, fmi2CoSimulation);
        let mut restored = std::ptr::null_mut();
        unsafe {
            assert_eq!(fmi2SerializedFMUstateSize(c, state, &mut size), fmi2OK);
            bytes.resize(size, 0);
            assert_eq!(fmi2SerializeFMUstate(c, state, bytes.as_mut_ptr() as *mut c_char, size), fmi2OK);
            assert_eq!(fmi2FreeFMUstate(c, &mut state), fmi2OK);
            fmi2FreeInstance(c);
            assert_eq!(fmi2DeSerializeFMUstate(other, bytes.as_ptr() as *const c_char, size, &mut restored), fmi2OK);
            assert_eq!(fmi2SetFMUstate(other, restored), fmi2OK);
            assert_eq!(fmi2FreeFMUstate(other, &mut restored), fmi2OK);
        }
        assert_eq!(
            (15..30).map(|k| step(other, k)).collect::<Vec<_>>(),
            after,
            "{}: from the serialized snapshot",
            entry.id
        );
        unsafe { fmi2FreeInstance(other) };
    }
}

/// `command.target.<axis>` and `command.move` move every machine as `Command::MoveTo` moves a plain simulation, bit
/// for bit, to the target (the first axis up to 5 % of its range further in); the trigger held true gives no second move.
/// `command.path` and `command.run_path` run a path as `plan_path` and `Command::Trajectory` do, and a text that is no
/// path gives a warning.
#[test]
fn the_move_and_path_inputs_move_the_machine() {
    for entry in MACHINES.iter().copied().chain(machine_files()) {
        let (model, resources) = unpack(entry, "inputs");
        let cfg = load_config(entry, &model.config_text).unwrap();
        let mut sim = Sim::new(entry, &cfg).unwrap();
        let interval = cfg.positive("profile.setpoint_interval_s").unwrap();
        let steps = (interval / sim.dt).round() as u64;
        let signals = signal_refs(&model);
        let axis = sim.machine.axes()[0].clone();
        let start_pose = sim.control.set_pos.clone();
        // 5 % of the range further in; halved where the controller refuses it (an arm's pose it cannot reach), which
        // leaves the controller as it was.
        let range = axis.max - axis.min;
        let mut offset = if start_pose[0] < 0.5 * (axis.min + axis.max) { 0.05 } else { -0.05 } * range;
        let target = loop {
            let mut target = start_pose.clone();
            target[0] += offset;
            if sim.command(Command::MoveTo(target.clone())).is_ok() {
                break target;
            }
            offset *= 0.5;
            assert!(offset.abs() > 1e-3 * range, "{}: no move of the first axis is taken", entry.id);
        };
        let c = instantiate(&model.guid, &resources, fmi2CoSimulation);
        // The targets start at the start pose, as the setpoints do.
        let target_ref = vr(&model, &Kind::Target(0));
        assert_eq!(model.variables[target_ref as usize].start, Some(format!("{:?}", start_pose[0])), "{}", entry.id);
        unsafe { assert_eq!(fmi2SetReal(c, &target_ref, 1, &target[0]), fmi2OK) };
        set_bool(c, vr(&model, &Kind::Move), true);
        start(c);
        let mut expected = Vec::new();
        let mut k = 0;
        let position = sim.signal_index(&format!("axis.{}.position", axis.id)).unwrap();
        let tolerance = 1e-3 * (axis.max - axis.min);
        // Until the move is done and the axis has settled to the target (a slow position loop, the palletiser's base
        // turn at Kv 20, settles after its setpoint ends), and some more.
        let off = |e: &[f64]| e.get(position).is_none_or(|p| (p - target[0]).abs() >= tolerance);
        while sim.control.busy() || k < 20 || off(&expected) {
            assert!(k < 5000, "{}: the move does not end", entry.id);
            unsafe { assert_eq!(fmi2DoStep(c, k as f64 * interval, interval, 1), fmi2OK, "{} {k}", entry.id) };
            (0..steps).for_each(|_| sim.step());
            sim.sample(&mut expected);
            assert_eq!(get_reals(c, &signals), expected, "{} at step {k}", entry.id);
            k += 1;
        }
        assert!(
            (expected[position] - target[0]).abs() < tolerance,
            "{}: {} / {}",
            entry.id,
            expected[position],
            target[0]
        );
        if entry.id == MACHINES[0].id {
            // Back along a path given as text: a line to the start pose.
            let line = format!("line,{}", start_pose.iter().map(|x| format!("{x:?}")).collect::<Vec<_>>().join(","));
            set_text(c, vr(&model, &Kind::PathText), &line);
            set_bool(c, vr(&model, &Kind::RunPath), true);
            let pieces = sim_components::path::parse(&line).unwrap();
            let points = sim.plan_path(&pieces, false).unwrap();
            sim.command(Command::Trajectory(points)).unwrap();
            let first = k;
            while sim.control.busy() || k < first + 2 {
                assert!(k < first + 5000, "the path does not end");
                unsafe { assert_eq!(fmi2DoStep(c, k as f64 * interval, interval, 1), fmi2OK, "path {k}") };
                (0..steps).for_each(|_| sim.step());
                sim.sample(&mut expected);
                assert_eq!(get_reals(c, &signals), expected, "path at step {k}");
                k += 1;
            }
            assert!(
                (expected[position] - start_pose[0]).abs() < tolerance,
                "{} / {}",
                expected[position],
                start_pose[0]
            );
            // A text that is no path: a warning, and the machine stays.
            set_bool(c, vr(&model, &Kind::RunPath), false);
            unsafe { assert_eq!(fmi2DoStep(c, k as f64 * interval, interval, 1), fmi2OK) };
            set_text(c, vr(&model, &Kind::PathText), "this is not a path");
            set_bool(c, vr(&model, &Kind::RunPath), true);
            unsafe { assert_eq!(fmi2DoStep(c, (k + 1) as f64 * interval, interval, 1), fmi2Warning) };
        }
        unsafe { fmi2FreeInstance(c) };
    }
}

/// With the parameter `time_optimal`, `command.path_file` and `command.run_path` run a path as `sim-cli run --path FILE
/// --time-optimal` does (`Sim::plan_path` timed at the motor limits, then `Command::Trajectory`), bit for bit; and
/// `command.trajectory_file` runs its poses at times as `sim-cli run --trajectory FILE` does (`parse_trajectory`, then
/// `Command::Trajectory`): the planned poses written with every digit give the same run again.
#[test]
fn a_time_optimal_path_and_a_trajectory_file_run_as_with_the_cli() {
    let entry = MACHINES[0];
    let (model, resources) = unpack(entry, "optimal");
    let cfg = load_config(entry, &model.config_text).unwrap();
    let interval = cfg.positive("profile.setpoint_interval_s").unwrap();
    let signals = signal_refs(&model);
    let mut sim = Sim::new(entry, &cfg).unwrap();
    let axis = sim.machine.axes()[0].clone();
    let mut target = sim.control.set_pos.clone();
    target[0] += if target[0] < 0.5 * (axis.min + axis.max) { 0.05 } else { -0.05 } * (axis.max - axis.min);
    let line = format!("line,{}\n", target.iter().map(|x| format!("{x:?}")).collect::<Vec<_>>().join(","));
    let pieces = sim_components::path::parse(&line).unwrap();
    let optimal = sim.plan_path(&pieces, true).unwrap();
    assert_ne!(optimal, sim.plan_path(&pieces, false).unwrap(), "timed at the motor limits, not at the axis limits");
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR"));
    let (path_file, trajectory_file) =
        (dir.join(format!("fmi-optimal-{}.path", entry.id)), dir.join(format!("fmi-optimal-{}.csv", entry.id)));
    std::fs::write(&path_file, &line).unwrap();
    let poses: String = optimal
        .iter()
        .map(|(t, pose)| format!("{t:?},{}\n", pose.iter().map(|x| format!("{x:?}")).collect::<Vec<_>>().join(",")))
        .collect();
    std::fs::write(&trajectory_file, format!("time,pose\n{poses}")).unwrap();
    // The plain simulation, as the command line runs it, sampled at every communication point.
    let steps = (interval / sim.dt).round() as u64;
    sim.command(Command::Trajectory(optimal.clone())).unwrap();
    let mut expected = Vec::new();
    for _ in 0..(optimal.last().unwrap().0 / interval).ceil() as usize + 20 {
        (0..steps).for_each(|_| sim.step());
        let mut sample = Vec::new();
        sim.sample(&mut sample);
        expected.push(sample);
    }
    for by_trajectory in [false, true] {
        let c = instantiate(&model.guid, &resources, fmi2CoSimulation);
        if by_trajectory {
            set_text(c, vr(&model, &Kind::TrajectoryFile), trajectory_file.to_str().unwrap());
        } else {
            set_bool(c, vr(&model, &Kind::TimeOptimal), true);
            set_text(c, vr(&model, &Kind::PathFile), path_file.to_str().unwrap());
        }
        set_bool(c, vr(&model, &Kind::RunPath), true);
        start(c);
        for (k, row) in expected.iter().enumerate() {
            unsafe { assert_eq!(fmi2DoStep(c, k as f64 * interval, interval, 1), fmi2OK, "step {k}") };
            assert_eq!(&get_reals(c, &signals), row, "trajectory file {by_trajectory}, step {k}");
        }
        unsafe { fmi2FreeInstance(c) };
    }
}

/// An outside controller through the FMU: the first motor in torque mode with a torque that varies from step to step,
/// then in velocity mode, then back in position mode, gives bit for bit the signals of a plain `Sim` whose drive is put
/// in the same modes with the same setpoints (`Sim::set_drive_mode`); the other motors hold in position mode.
#[test]
fn torque_and_velocity_modes_through_the_fmu_match_a_plain_simulation_bit_for_bit() {
    use sim_components::DriveMode;
    for entry in MACHINES.iter().copied() {
        let (model, resources) = unpack(entry, "modes");
        let cfg = load_config(entry, &model.config_text).unwrap();
        let mut sim = Sim::new(entry, &cfg).unwrap();
        let signals = signal_refs(&model);
        let c = instantiate(&model.guid, &resources, fmi2CoSimulation);
        start(c);
        let (mode, torque, velocity) =
            (vr(&model, &Kind::DriveMode(0)), vr(&model, &Kind::Torque(0)), vr(&model, &Kind::Velocity(0)));
        let interval = cfg.positive("profile.setpoint_interval_s").unwrap();
        let steps = (interval / sim.dt).round() as u64;
        // Around the torque that holds the start pose, by a tenth of the rated torque.
        let (hold, swing) = (sim.control.drives[0].torque, 0.1 * sim.control.rated_torque());
        let mut expected = Vec::new();
        for k in 0..30 {
            let wanted = match k {
                0..10 => DriveMode::Torque(hold + swing * (0.7 * k as f64).sin()),
                10..20 => DriveMode::Velocity(0.5 * (k - 10) as f64),
                _ => DriveMode::Position,
            };
            match wanted {
                DriveMode::Torque(t) => {
                    set_text(c, mode, "torque");
                    unsafe { assert_eq!(fmi2SetReal(c, &torque, 1, &t), fmi2OK) };
                }
                DriveMode::Velocity(v) => {
                    set_text(c, mode, "velocity");
                    unsafe { assert_eq!(fmi2SetReal(c, &velocity, 1, &v), fmi2OK) };
                }
                DriveMode::Position => set_text(c, mode, "position"),
            }
            let time = k as f64 * interval;
            assert_eq!(unsafe { fmi2DoStep(c, time, interval, 1) }, fmi2OK, "{} at {time}", entry.id);
            if wanted != sim.control.drives[0].mode() {
                sim.set_drive_mode(0, wanted).unwrap();
            }
            for _ in 0..steps {
                sim.step();
            }
            sim.sample(&mut expected);
            assert_eq!(get_reals(c, &signals), expected, "{} at {time}", entry.id);
            assert_eq!(sim.control.drives[0].mode(), wanted, "{}", entry.id);
        }
        unsafe {
            assert_eq!(fmi2Terminate(c), fmi2OK);
            fmi2FreeInstance(c);
        }
    }
}

/// A torque or speed input that is NaN or infinite is taken by `fmi2SetReal` and refused at the step with
/// `fmi2Warning` (`error-setpoint-not-finite`): the drive stays in position mode and every output stays finite.
#[test]
fn a_non_finite_torque_or_speed_input_gives_a_warning() {
    let entry = MACHINES[0];
    let (model, resources) = unpack(entry, "nan-torque");
    let interval = load_config(entry, &model.config_text).unwrap().positive("profile.setpoint_interval_s").unwrap();
    let signals = signal_refs(&model);
    let c = instantiate(&model.guid, &resources, fmi2CoSimulation);
    start(c);
    let mut k = 0;
    for (name, kind) in [("torque", Kind::Torque(0)), ("velocity", Kind::Velocity(0))] {
        for bad in [f64::NAN, f64::INFINITY] {
            set_text(c, vr(&model, &Kind::DriveMode(0)), name);
            unsafe { assert_eq!(fmi2SetReal(c, &vr(&model, &kind), 1, &bad), fmi2OK) };
            unsafe { assert_eq!(fmi2DoStep(c, k as f64 * interval, interval, 1), fmi2Warning, "{name} {bad}") };
            assert!(get_reals(c, &signals).iter().all(|x| x.is_finite()), "{name} {bad}");
            k += 1;
        }
    }
    unsafe { fmi2FreeInstance(c) };
}

/// `command.fault` as `PART:KIND:SEVERITY` injects a fault at the next communication point: the signals are those of a plain
/// simulation that is given the same fault (`Sim::inject`) at that point, bit for bit; the same text again injects nothing more;
/// a fault the machine cannot take is a warning and nothing changes.
#[test]
fn a_fault_text_input_injects_the_fault_as_a_plain_simulation_does() {
    let entry = MACHINES[0];
    let (model, resources) = unpack(entry, "fault-input");
    let mut cfg = load_config(entry, &model.config_text).unwrap();
    let table = sim_components::inject::fault_table(entry, &cfg).unwrap();
    let taken = table.iter().find(|r| r.refused.is_none()).unwrap();
    let refused = table.iter().find(|r| r.refused.is_some()).unwrap();
    let spec = format!("{}:{}:0.5", taken.part, taken.kind);
    let (c, fault) = (instantiate(&model.guid, &resources, fmi2CoSimulation), vr(&model, &Kind::Fault));
    start(c);
    let mut sim = Sim::new(entry, &cfg).unwrap();
    let signals = signal_refs(&model);
    let size = 16.0 * sim.dt;
    let mut expected = Vec::new();
    for k in 0..6 {
        if k == 2 {
            set_text(c, fault, &spec);
            sim.inject(entry, &mut cfg, &spec).unwrap();
        }
        if k == 4 {
            // The same text is not a second fault; another one the machine refuses is a warning.
            set_text(c, fault, &spec);
        }
        let status = unsafe { fmi2DoStep(c, k as f64 * size, size, 1) };
        assert_eq!(status, fmi2OK, "step {k}");
        for _ in 0..16 {
            sim.step();
        }
        sim.sample(&mut expected);
        assert_eq!(get_reals(c, &signals), expected, "step {k}");
    }
    assert_eq!(sim.fault_report().len(), 1);
    set_text(c, fault, &format!("{}:{}", refused.part, refused.kind));
    assert_eq!(unsafe { fmi2DoStep(c, 6.0 * size, size, 1) }, fmi2Warning);
    unsafe { fmi2FreeInstance(c) };
}

/// The fourth word of `command.fault`, the start, is on the importer's clock: with the experiment starting at 100 s, a fault set to
/// start at 100.02 s has not begun at 100.01 s and has at 100.03 s (on the simulation's own clock 100.02 s would never come).
#[test]
fn a_fault_start_is_on_the_importers_clock() {
    let entry = MACHINES[0];
    let (model, resources) = unpack(entry, "fault-start");
    let cfg = load_config(entry, &model.config_text).unwrap();
    let table = sim_components::inject::fault_table(entry, &cfg).unwrap();
    let taken = table.iter().find(|r| r.refused.is_none()).unwrap();
    let c = instantiate(&model.guid, &resources, fmi2CoSimulation);
    unsafe {
        assert_eq!(fmi2SetupExperiment(c, 0, 0.0, 100.0, 0, 0.0), fmi2OK);
        assert_eq!(fmi2EnterInitializationMode(c), fmi2OK);
        assert_eq!(fmi2ExitInitializationMode(c), fmi2OK);
    }
    let active = model.variables.iter().position(|v| v.name == "fault.active_count").unwrap() as u32;
    set_text(c, vr(&model, &Kind::Fault), &format!("{}:{}:1:100.02", taken.part, taken.kind));
    let size = 160.0 * 6.25e-5;
    for (k, want) in [(0, 0.0), (1, 0.0), (2, 1.0)] {
        assert_eq!(unsafe { fmi2DoStep(c, 100.0 + k as f64 * size, size, 1) }, fmi2OK, "step {k}");
        assert_eq!(get_reals(c, &[active]), [want], "at {} s", 100.0 + (k + 1) as f64 * size);
    }
    unsafe { fmi2FreeInstance(c) };
}

/// A start before the experiment's (50 s with the experiment at 100 s; 0.3 s, a rounding before an experiment at 0.1 + 0.2
/// = 0.30000000000000004 s) has already come: the fault begins at once, without a warning.
#[test]
fn a_fault_start_before_the_experiment_begins_at_once() {
    let entry = MACHINES[0];
    let (model, resources) = unpack(entry, "fault-past");
    let cfg = load_config(entry, &model.config_text).unwrap();
    let table = sim_components::inject::fault_table(entry, &cfg).unwrap();
    let taken = table.iter().find(|r| r.refused.is_none()).unwrap();
    let active = model.variables.iter().position(|v| v.name == "fault.active_count").unwrap() as u32;
    for (start, at) in [(100.0, "50"), (0.1 + 0.2, "0.3")] {
        let c = instantiate(&model.guid, &resources, fmi2CoSimulation);
        unsafe {
            assert_eq!(fmi2SetupExperiment(c, 0, 0.0, start, 0, 0.0), fmi2OK);
            assert_eq!(fmi2EnterInitializationMode(c), fmi2OK);
            assert_eq!(fmi2ExitInitializationMode(c), fmi2OK);
        }
        set_text(c, vr(&model, &Kind::Fault), &format!("{}:{}:1:{at}", taken.part, taken.kind));
        assert_eq!(unsafe { fmi2DoStep(c, start, 0.01, 1) }, fmi2OK, "start {start}");
        assert_eq!(get_reals(c, &[active]), [1.0], "start {start}");
        unsafe { fmi2FreeInstance(c) };
    }
}

/// A state taken after `command.fault` injected a fault carries the fault: set on a second instance that never saw it (also serialized
/// and read back), the run goes on as the first one did, bit for bit, with the fault in force; without it in the state the second
/// instance would be healthy and differ.
#[test]
fn a_saved_fmu_state_carries_the_faults_injected_before_it() {
    // A guide's friction: the fault the machine takes at once and that it feels at every speed.
    a_saved_state_carries("friction", None);
}

/// And one taken while a loose pulley slips on its shaft: what it has slipped goes with it.
#[test]
fn a_saved_fmu_state_carries_a_slip_under_way() {
    a_saved_state_carries("slip", Some("pulley"));
}

fn a_saved_state_carries(kind: &str, part: Option<&str>) {
    let entry = MACHINES[0];
    let (model, resources) = unpack(entry, &format!("state-faults-{kind}"));
    let cfg = load_config(entry, &model.config_text).unwrap();
    let table = sim_components::inject::fault_table(entry, &cfg).unwrap();
    let of = |p: &str| part.is_none_or(|part| part == p);
    let row = table.iter().find(|r| r.refused.is_none() && r.kind == kind && of(&r.part)).unwrap();
    let (fault, signals) = (vr(&model, &Kind::Fault), signal_refs(&model));
    // The axis moves (a setpoint 1 mm on at every step): friction is felt only by a carriage that moves.
    let setpoint = vr(&model, &Kind::Setpoint(0));
    let first: f64 = model.variables[setpoint as usize].start.as_ref().unwrap().parse().unwrap();
    let step = |c: fmi2Component, k: usize| {
        let (size, target) = (16.0 * 6.25e-5, first + 0.001 * (k + 1) as f64);
        unsafe { assert_eq!(fmi2SetReal(c, &setpoint, 1, &target), fmi2OK) };
        assert_eq!(unsafe { fmi2DoStep(c, k as f64 * size, size, 1) }, fmi2OK, "step {k}");
        get_reals(c, &signals)
    };
    let c = instantiate_started(&model, &resources);
    set_text(c, fault, &format!("{}:{}:1", row.part, row.kind));
    for k in 0..3 {
        step(c, k);
    }
    let mut state = std::ptr::null_mut();
    let (mut size, mut bytes) = (0, Vec::new());
    unsafe {
        assert_eq!(fmi2GetFMUstate(c, &mut state), fmi2OK);
        assert_eq!(fmi2SerializedFMUstateSize(c, state, &mut size), fmi2OK);
        bytes.resize(size, 0);
        assert_eq!(fmi2SerializeFMUstate(c, state, bytes.as_mut_ptr() as *mut c_char, size), fmi2OK);
    }
    let after: Vec<Vec<f64>> = (3..8).map(|k| step(c, k)).collect();
    // The fault is in force in the first instance: a healthy one that is given the same setpoints goes another way.
    let healthy = instantiate_started(&model, &resources);
    let healthy_run: Vec<Vec<f64>> = (0..8).map(|k| step(healthy, k)).collect();
    assert_ne!(healthy_run[3..], after[..], "the fault changes nothing the test can see");
    unsafe { fmi2FreeInstance(healthy) };
    let other = instantiate_started(&model, &resources);
    let mut restored = std::ptr::null_mut();
    unsafe {
        assert_eq!(fmi2DeSerializeFMUstate(other, bytes.as_ptr() as *const c_char, size, &mut restored), fmi2OK);
        assert_eq!(fmi2SetFMUstate(other, restored), fmi2OK);
    }
    assert_eq!((3..8).map(|k| step(other, k)).collect::<Vec<_>>(), after);
    // The restored fault is still an injected one: severity 0 injected after it clears it.
    let active = model.variables.iter().position(|v| v.name == "fault.active_count").unwrap() as u32;
    assert_eq!(get_reals(other, &[active]), [1.0]);
    set_text(other, fault, &format!("{}:{}:0", row.part, row.kind));
    step(other, 8);
    assert_eq!(get_reals(other, &[active]), [0.0], "the restored fault was not taken as injected");
    unsafe {
        fmi2FreeFMUstate(c, &mut state);
        fmi2FreeFMUstate(other, &mut restored);
        fmi2FreeInstance(c);
        fmi2FreeInstance(other);
    }
}

/// `command.fault` set but not yet applied (no step since) when a state is taken: setting the state and stepping again injects
/// the fault, as the first step did, bit for bit. Before, the state did not say the text had not been applied and the retried
/// step ran healthy.
#[test]
fn a_state_taken_before_a_set_fault_is_applied_applies_it_when_set() {
    let entry = MACHINES[0];
    let (model, resources) = unpack(entry, "state-pending-fault");
    let cfg = load_config(entry, &model.config_text).unwrap();
    let table = sim_components::inject::fault_table(entry, &cfg).unwrap();
    let row = table.iter().find(|r| r.refused.is_none() && r.kind == "friction").unwrap();
    let (fault, signals, setpoint) = (vr(&model, &Kind::Fault), signal_refs(&model), vr(&model, &Kind::Setpoint(0)));
    let first: f64 = model.variables[setpoint as usize].start.as_ref().unwrap().parse().unwrap();
    // The axis moves (a setpoint 1 mm on at every step): friction is felt only by a carriage that moves.
    let step = |c: fmi2Component, k: usize| {
        let (size, target) = (16.0 * 6.25e-5, first + 0.001 * (k + 1) as f64);
        unsafe { assert_eq!(fmi2SetReal(c, &setpoint, 1, &target), fmi2OK) };
        assert_eq!(unsafe { fmi2DoStep(c, k as f64 * size, size, 1) }, fmi2OK, "step {k}");
        get_reals(c, &signals)
    };
    let healthy = instantiate_started(&model, &resources);
    let healthy_run: Vec<Vec<f64>> = (0..6).map(|k| step(healthy, k)).collect();
    let c = instantiate_started(&model, &resources);
    set_text(c, fault, &format!("{}:{}:1", row.part, row.kind));
    let mut state = std::ptr::null_mut();
    unsafe { assert_eq!(fmi2GetFMUstate(c, &mut state), fmi2OK) };
    let run: Vec<Vec<f64>> = (0..6).map(|k| step(c, k)).collect();
    assert_ne!(run, healthy_run, "the fault changes nothing the test can see");
    unsafe { assert_eq!(fmi2SetFMUstate(c, state), fmi2OK) };
    let retried: Vec<Vec<f64>> = (0..6).map(|k| step(c, k)).collect();
    assert_eq!(retried, run);
    unsafe {
        fmi2FreeFMUstate(c, &mut state);
        fmi2FreeInstance(c);
        fmi2FreeInstance(healthy);
    }
}

/// An FMU is not written for a config that names a file outside the FMU (`cam.table_file = "my_cam.csv"`: the importer
/// would not find it), by the function the CLI and Python export through; a built-in name or none goes.
#[test]
fn an_export_refuses_a_config_that_names_a_file() {
    let entry = MACHINES.iter().copied().find(|m| m.config().get("cam.table_file").is_ok()).unwrap();
    let with = |name: &str| {
        let mut cfg = entry.config();
        cfg.set_text(&format!("cam.table_file = {name:?}")).unwrap();
        Model::for_export(entry, &cfg.to_text().unwrap(), "en", 2)
    };
    assert!(matches!(with("my_cam.csv"), Err(sim_core::ConfigError::Part("error-fmu-file", _))));
    assert!(with("").is_ok());
}
