//! A PLC-commanded move runs in the simulator and reports back position and following error.
//! The PLC here is an OPC UA client in the test; a real controller speaks the same protocol.

use opcua::client::{ClientBuilder, IdentityToken, Session};
use opcua::crypto::SecurityPolicy;
use opcua::types::{
    AttributeId, DataValue, MessageSecurityMode, NodeId, NumericRange, StatusCode, TimestampsToReturn, Variant,
    WriteValue,
};
use sim_components::Sim;
use sim_core::MachineEntry;
use sim_machines::{MACHINES, translations};
use sim_opcua::{Link, NAMESPACE, Security, serve_secured};
use std::path::PathBuf;
use std::sync::Arc;
use std::time::Duration;

struct Plc {
    session: Arc<Session>,
    namespace: u16,
    _link: Link,
    /// The machine, for the messages of the waits.
    id: &'static str,
}

fn scratch(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(name)
}

/// Starts the simulator's server on a free local port and connects a client to it.
async fn connect(entry: &'static MachineEntry, name: &str) -> Plc {
    connect_with(entry, &entry.config(), name).await
}

/// The shipped config, a mover that floats started at nine tenths of its range of height: at its shipped 1 mm the tilts these
/// tests ask for, a fifth of the range about both axes, would put its corners into the tiles (59 mm x 2 x 0.016 rad =
/// 1.9 mm), which the machine refuses.
fn with_room_to_tilt(entry: &MachineEntry) -> sim_core::Config {
    let mut cfg = entry.config();
    if let (Ok(low), Ok(high)) = (cfg.f64("mover.min_gap_m"), cfg.f64("mover.max_gap_m")) {
        let mut pose = cfg.f64s("start.pose").unwrap();
        pose[2] = low + 0.9 * (high - low);
        cfg.set_text(&format!("start.pose = {pose:?}")).unwrap();
    }
    cfg
}

/// `connect` with the config `cfg`.
async fn connect_with(entry: &'static MachineEntry, cfg: &sim_core::Config, name: &str) -> Plc {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let url = format!("opc.tcp://{}/", listener.local_addr().unwrap());
    let labels = translations("en", entry);
    let pki = scratch(&format!("{name}-server"));
    let link = serve_secured(entry, cfg, &labels, listener, &pki, Duration::from_millis(10), &Security::default())
        .await
        .unwrap();

    let mut client = ClientBuilder::new()
        .application_name("test-plc")
        .application_uri("urn:test-plc")
        .pki_dir(scratch(&format!("{name}-client")))
        .create_sample_keypair(true)
        .trust_server_certs(true)
        .session_retry_limit(1)
        .client()
        .unwrap();
    let endpoint = (url.as_str(), SecurityPolicy::None.to_str(), MessageSecurityMode::None);
    let (session, event_loop) = client.connect_to_matching_endpoint(endpoint, IdentityToken::Anonymous).await.unwrap();
    event_loop.spawn();
    // A minute only against a hang: the handshake waits for the host, not for the simulation.
    assert!(tokio::time::timeout(Duration::from_secs(60), session.wait_for_connection()).await.unwrap());
    // A client finds the simulator's variables through the namespace URI, like any PLC would.
    let namespace = session.get_namespace_index(NAMESPACE).await.unwrap();
    assert_eq!(namespace, link.namespace);
    Plc { session, namespace, _link: link, id: entry.id }
}

/// Ends the machine's server: a test over every machine would run them all beside the last.
impl Drop for Plc {
    fn drop(&mut self) {
        self._link.handle.cancel();
    }
}

impl Plc {
    fn node(&self, name: &str) -> NodeId {
        NodeId::new(self.namespace, name.to_string())
    }

    async fn read(&self, names: &[String]) -> Vec<Variant> {
        let nodes: Vec<_> = names.iter().map(|n| self.node(n).into()).collect();
        let values = self.session.read(&nodes, TimestampsToReturn::Neither, 0.0).await.unwrap();
        values
            .into_iter()
            .zip(names)
            .map(|(v, name)| {
                assert!(v.status.is_none_or(|s| s.is_good()), "{}: {name}: {:?}", self.id, v.status);
                v.value.unwrap_or_else(|| panic!("{name} has no value"))
            })
            .collect()
    }

    async fn numbers(&self, names: &[String]) -> Vec<f64> {
        self.read(names)
            .await
            .into_iter()
            .map(|v| if let Variant::Double(x) = v { x } else { panic!("not a number: {v:?}") })
            .collect()
    }

    async fn write(&self, values: Vec<(String, Variant)>) -> Vec<StatusCode> {
        let writes: Vec<WriteValue> = values
            .into_iter()
            .map(|(name, value)| WriteValue {
                node_id: self.node(&name),
                attribute_id: AttributeId::Value as u32,
                index_range: NumericRange::None,
                value: DataValue { value: Some(value), ..Default::default() },
            })
            .collect();
        self.session.write(&writes).await.unwrap()
    }

    /// The simulated time, `signal.time`.
    async fn now(&self) -> f64 {
        self.numbers(&["signal.time".to_string()]).await[0]
    }

    /// Panics once `seconds` of simulated time have passed since `from`, or two minutes of wall time since `wall` (only
    /// against a hang): a wait counted in polls of wall time ran out on a loaded host, which simulates slower than real
    /// time.
    async fn within(&self, from: f64, wall: std::time::Instant, seconds: f64, what: &str) {
        let now = self.now().await;
        assert!(
            now - from < seconds && wall.elapsed() < Duration::from_secs(120),
            "{}: {what} within {seconds} s (simulated {} s, wall {:?})",
            self.id,
            now - from,
            wall.elapsed()
        );
    }

    async fn planning(&self) -> bool {
        matches!(self.read(&["status.planning".to_string()]).await[0], Variant::Boolean(true))
    }

    async fn busy(&self) -> bool {
        matches!(self.read(&["status.busy".to_string()]).await[0], Variant::Boolean(true))
    }

    /// Waits until the server has carried out what was written before, then until the simulation has run `seconds` on
    /// (`simulated`): two more ticks of its loop (`status.cycles`), as the first may have taken its commands before the
    /// write came. Waits in wall time ended before that on a loaded host, and on the machines the simulator runs no
    /// faster than real time (the six-legged platform, the platform on cables in space), whose ticks take 0.1 s of simulated time each and
    /// longer than that. A path is carried out once it is planned, beside the loop.
    async fn carried_out(&self, seconds: f64) {
        let ticks = || async {
            match self.read(&["status.cycles".to_string()]).await[0] {
                Variant::UInt64(n) => n,
                ref v => panic!("status.cycles: {v:?}"),
            }
        };
        let (until, start) = (ticks().await + 2, std::time::Instant::now());
        while ticks().await < until || self.planning().await {
            assert!(
                start.elapsed() < Duration::from_secs(120),
                "{}: the server did not tick twice and plan the path within 120 s",
                self.id
            );
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        self.simulated(seconds).await;
    }
}

/// The variables are generated from the signal list: every signal of every machine can be read.
#[tokio::test(flavor = "multi_thread")]
async fn every_signal_of_every_machine_is_a_variable() {
    for entry in MACHINES.iter().copied() {
        let plc = connect(entry, &format!("signals-{}", entry.id)).await;
        let sim = Sim::new(entry, &entry.config()).unwrap();
        let names: Vec<String> = sim.signal_infos().iter().map(|s| format!("signal.{}", s.id)).collect();
        assert!(names.len() > 15);
        // Once the loop has published (two ticks): every signal has a value.
        plc.carried_out(0.0).await;
        let values = plc.numbers(&names).await;
        assert!(values.iter().all(|v| v.is_finite()));
        // The simulation runs behind the server, and the signals follow it: counted in the loop's ticks and the
        // simulated time, not the wall clock (a loaded host gave less than 0.05 s of simulated time in 0.2 s of wall time).
        let time = names.iter().position(|n| n == "signal.time").unwrap();
        plc.carried_out(0.05).await;
        let later = plc.numbers(&names).await;
        assert!(later[time] >= values[time] + 0.05, "{}: time went from {} to {}", entry.id, values[time], later[time]);
        // Signals are read-only.
        assert!(!plc.write(vec![(names[2].clone(), Variant::Double(1.0))]).await[0].is_good());
    }
}

/// Phase 6: a PLC-commanded move runs in the simulator and reports back position and following error.
#[tokio::test(flavor = "multi_thread")]
async fn a_plc_commanded_move_runs_and_reports_position_and_following_error() {
    for entry in MACHINES.iter().copied() {
        // The process machines' cut and press forces are loads their loops take, outside the feedforward, as in the
        // cycle test of sim-machines: the rotary knife's move starts with the blade in the cut (7.76 mrad of following
        // error with the cut force, 0.31 without).
        let mut cfg = with_room_to_tilt(entry);
        if cfg.bool("effects.process_force").is_ok() {
            cfg.set_text("effects.process_force = false").unwrap();
        }
        let plc = connect_with(entry, &cfg, &format!("move-{}", entry.id)).await;
        let sim = Sim::new(entry, &cfg).unwrap();
        let axes = sim.machine.axes();
        let start = sim.control.set_pos.clone();
        // Every axis moves 0.2 of its range towards the middle.
        let target: Vec<f64> = axes
            .iter()
            .zip(&start)
            .map(|(a, s)| s + 0.2 * (a.max - a.min) * (0.5 * (a.min + a.max) - s).signum())
            .collect();
        let (twist, off) = twist_in_move(entry, &cfg, &target);
        let position: Vec<String> = axes.iter().map(|a| format!("signal.axis.{}.position", a.id)).collect();
        let error: Vec<String> = axes.iter().map(|a| format!("signal.axis.{}.following_error", a.id)).collect();

        let mut writes: Vec<(String, Variant)> =
            axes.iter().zip(&target).map(|(a, t)| (format!("command.target.{}", a.id), Variant::Double(*t))).collect();
        writes.push(("command.move".into(), Variant::Boolean(true)));
        assert!(plc.write(writes).await.iter().all(|s| s.is_good()));

        // The PLC polls while the move runs.
        let (mut was_busy, mut peak_error) = (false, vec![0f64; axes.len()]);
        let (from, wall) = (plc.now().await, std::time::Instant::now());
        loop {
            tokio::time::sleep(Duration::from_millis(20)).await;
            let busy = plc.busy().await;
            for (peak, e) in peak_error.iter_mut().zip(plc.numbers(&error).await) {
                *peak = peak.max(e.abs());
            }
            was_busy |= busy;
            // Or over between two polls (a short move on a loaded host): idle with the setpoints on the target.
            let set: Vec<String> = axes.iter().map(|a| format!("signal.axis.{}.position_setpoint", a.id)).collect();
            if !busy && plc.numbers(&set).await.iter().zip(&target).all(|(s, t)| (s - t).abs() < 1e-6) {
                break;
            }
            plc.within(from, wall, 10.0, "the move did not finish").await;
            if was_busy && !busy {
                break;
            }
        }
        plc.simulated(0.3).await;
        let reached = plc.numbers(&position).await;
        // The setpoint is the target; the tool is off it by what the gearboxes and belts give way under the weight
        // they hold (`at_rest_within`), or where the move left them in their friction and play: as far as the same move
        // without the server leaves it, times the same 1.2 (`twist_in_move`).
        let setpoint = plc
            .numbers(&axes.iter().map(|a| format!("signal.axis.{}.position_setpoint", a.id)).collect::<Vec<_>>())
            .await;
        let at_rest = at_rest_within(entry, &target);
        for i in 0..axes.len() {
            let rest = at_rest.max(1.2 * off[i]);
            assert!(
                (setpoint[i] - target[i]).abs() < 1e-6,
                "{}: axis {i} set to {} m, target {} m",
                entry.id,
                setpoint[i],
                target[i]
            );
            assert!(
                (reached[i] - target[i]).abs() < rest,
                "{}: axis {i} at {} m, target {} m, within {rest} m",
                entry.id,
                reached[i],
                target[i]
            );
            // Below 1 mm, and on a fast machine 0.04 mm per m/s2 of its fastest linear axis (the delta's diagonal move
            // at 50 m/s2 per axis: up to 1.4 mm, 2 mm allowed). A turning axis in rad, as the same limit 100 mm from its
            // axis, as in the cycle test of sim-machines; plus the twist of the gears beyond its motors, which no drive's
            // loop sees: the four-arm delta's tool turn moves some 6.6 rad per rad of arm angle, so the gears' twist
            // under the move's torques shows on it as 14 to 25 mrad (the run on rigid gears: 5 mrad), elsewhere a few
            // urad. The twist: how far the tool was from its motors' pose in the same move run here (`twist_in_move`).
            let fastest = axes.iter().filter(|a| a.unit == "m").map(|a| a.max_acc).fold(0.0, f64::max);
            let limit = f64::max(1e-3, 4e-5 * fastest);
            let (limit, unit) = if axes[i].unit == "rad" { (limit / 0.1 + twist[i], "rad") } else { (limit, "m") };
            assert!(
                peak_error[i] > 1e-7 && peak_error[i] < limit,
                "{}: axis {i} reported a following error of {} {unit}, limit {limit} {unit}",
                entry.id,
                peak_error[i]
            );
        }
        let status = plc.read(&["status.refused".to_string()]).await;
        assert_eq!(status[0], Variant::from(""), "{}", entry.id);

        // A target outside the travel range is refused, and the PLC can see why.
        plc.write(vec![
            (format!("command.target.{}", axes[0].id), Variant::Double(axes[0].max + 1.0)),
            ("command.move".into(), Variant::Boolean(true)),
        ])
        .await;
        let key = "error-target-out-of-range";
        assert_eq!(refusal(&plc, key).await, Variant::from(key), "{}", entry.id);
        assert!(
            !plc.write(vec![("command.move".into(), Variant::Double(1.0))]).await[0].is_good(),
            "a number is not a start signal"
        );
    }
}

/// The PLC sends setpoints: a stream of positions every 20 ms is followed smoothly, because the
/// simulator interpolates between them and keeps the servo loops to itself.
#[tokio::test(flavor = "multi_thread")]
async fn streamed_setpoints_from_the_plc_are_followed() {
    let entry = MACHINES[0];
    let plc = connect(entry, "stream").await;
    let sim = Sim::new(entry, &entry.config()).unwrap();
    let axis = &sim.machine.axes()[0];
    let start = sim.control.set_pos[0];
    let position = vec![format!("signal.axis.{}.position", axis.id)];
    let setpoint = format!("command.setpoint.{}", axis.id);
    // 20 mm in 25 steps of 0.8 mm: a slow ramp of 40 mm/s.
    for step in 1..=25 {
        assert!(plc.write(vec![(setpoint.clone(), Variant::Double(start + 0.0008 * step as f64))]).await[0].is_good());
        plc.carried_out(0.02).await;
    }
    plc.carried_out(0.3).await;
    let reached = plc.numbers(&position).await[0];
    assert!((reached - (start + 0.02)).abs() < 2e-4, "at {reached} m after the ramp, wanted {} m", start + 0.02);
    assert_eq!(plc.numbers(&[setpoint]).await[0], start + 0.02, "the setpoint reads back what was written");
}

/// Disable and Enable from the PLC: disabled, no motor has current (a coasting rotor keeps its iron drag) and a move is refused with the reason;
/// enabled again, the move runs.
#[tokio::test(flavor = "multi_thread")]
async fn the_plc_disables_and_enables_the_drives() {
    for entry in MACHINES.iter().copied() {
        let plc = connect(entry, &format!("enable-{}", entry.id)).await;
        let sim = Sim::new(entry, &entry.config()).unwrap();
        let current: Vec<String> =
            sim.machine.motors().iter().map(|m| format!("signal.motor.{}.current", m.id)).collect();
        let set = |name: &str| vec![(name.to_string(), Variant::Boolean(true))];
        let refused = || async { plc.read(&["status.refused".to_string()]).await.remove(0) };

        // Half a second into the cycle the machine is away from its start pose.
        assert!(plc.write(set("command.cycle")).await[0].is_good());
        plc.carried_out(0.5).await;
        assert!(plc.busy().await);

        assert!(plc.write(set("command.disable")).await[0].is_good());
        plc.carried_out(0.1).await;
        assert!(plc.numbers(&current).await.iter().all(|i| *i == 0.0), "{}: current while disabled", entry.id);
        assert!(!plc.busy().await, "{}: the cycle runs on", entry.id);
        plc.write(set("command.move")).await;
        plc.carried_out(0.1).await;
        assert_eq!(refused().await, Variant::from("error-disabled"), "{}", entry.id);

        // Enabled, the move back to the start pose is accepted and runs. The targets are written with it:
        // unwritten, they are where the axes stand.
        assert!(plc.write(set("command.enable")).await[0].is_good());
        plc.carried_out(0.05).await;
        let mut back: Vec<(String, Variant)> = sim
            .machine
            .axes()
            .iter()
            .zip(&sim.control.set_pos)
            .map(|(a, p)| (format!("command.target.{}", a.id), Variant::Double(*p)))
            .collect();
        // The move ran: the setpoints, which stood where the axes stood, arrive at the targets. Not whether it is still
        // busy two ticks of the server on (0.2 s): the four-arm delta's move back is 4 mm and over by then, as the D3's.
        let setpoints: Vec<String> =
            sim.machine.axes().iter().map(|a| format!("signal.axis.{}.position_setpoint", a.id)).collect();
        let targets: Vec<f64> = sim.control.set_pos.clone();
        let there = |at: &[f64]| at.iter().zip(&targets).all(|(a, t)| (a - t).abs() < 1e-6);
        assert!(!there(&plc.numbers(&setpoints).await), "{}: already at the start pose, no move to see", entry.id);
        back.extend(set("command.move"));
        plc.write(back).await;
        plc.carried_out(0.0).await;
        assert_eq!(refused().await, Variant::from(""), "{}", entry.id);
        let (from, wall) = (plc.now().await, std::time::Instant::now());
        while !there(&plc.numbers(&setpoints).await) {
            plc.within(from, wall, 10.0, "no move after enabling").await;
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        assert!(
            !plc.write(vec![("command.disable".into(), Variant::Double(1.0))]).await[0].is_good(),
            "a number is not a switch"
        );
    }
}

/// A Boolean is accepted for every flag: false on a trigger is a write that does nothing, as `command.reset_pacing`.
/// A cycle under way runs on through false writes to disable, enable, move and run_path.
#[tokio::test(flavor = "multi_thread")]
async fn false_on_a_trigger_is_good_and_does_nothing() {
    let plc = connect(MACHINES[0], "false-triggers").await;
    assert!(plc.write(vec![("command.cycle".into(), Variant::Boolean(true))]).await[0].is_good());
    plc.carried_out(0.3).await;
    assert!(plc.busy().await);
    for name in ["command.disable", "command.enable", "command.move", "command.run_path"] {
        assert!(plc.write(vec![(name.into(), Variant::Boolean(false))]).await[0].is_good(), "{name}");
    }
    plc.carried_out(0.2).await;
    assert!(plc.busy().await, "a false write stopped the cycle");
}

/// The text inputs (the masters' ids, the cam table) are published after a client writes one, not every tick: what
/// was written reads back, and still does after a write to another text of the axis and further ticks.
#[tokio::test(flavor = "multi_thread")]
async fn written_texts_read_back_and_stay() {
    let entry = MACHINES[0];
    let plc = connect(entry, "texts-read-back").await;
    let id = Sim::new(entry, &entry.config()).unwrap().machine.axes()[0].id;
    assert_eq!(plc.axis_read(id, "CamIn.Table").await, Variant::from(""));
    let table = "0, 0\n0.5, 0.01\n1, 0\n";
    plc.axis_write(id, &[("CamIn.Table", table.into()), ("GearIn.Master", "nowhere".into())]).await;
    plc.carried_out(0.05).await;
    assert_eq!(plc.axis_read(id, "CamIn.Table").await, Variant::from(table));
    assert_eq!(plc.axis_read(id, "GearIn.Master").await, Variant::from("nowhere"));
    plc.axis_write(id, &[("CamIn.Master", "elsewhere".into())]).await;
    plc.carried_out(0.05).await;
    assert_eq!(plc.axis_read(id, "CamIn.Master").await, Variant::from("elsewhere"));
    assert_eq!(plc.axis_read(id, "CamIn.Table").await, Variant::from(table));
    assert_eq!(plc.axis_read(id, "GearIn.Master").await, Variant::from("nowhere"));
}

/// Polls until a move that was started is over.
async fn move_done(plc: &Plc) {
    let (mut was_busy, from, wall) = (false, plc.now().await, std::time::Instant::now());
    loop {
        tokio::time::sleep(Duration::from_millis(20)).await;
        let busy = plc.busy().await;
        if was_busy && !busy {
            return;
        }
        was_busy |= busy;
        plc.within(from, wall, 10.0, "the move did not start and finish").await;
    }
}

/// The setpoint and target variables follow the controller where the PLC does not write them. They used to
/// keep the start pose: after a move, a setpoint written for one axis sent the other back to where it
/// started (0.25 m in 10 ms), and a target written for one axis moved the other back as well.
#[tokio::test(flavor = "multi_thread")]
async fn a_write_to_one_axis_leaves_the_others_where_they_are() {
    let entry = MACHINES
        .iter()
        .copied()
        .find(|m| Sim::new(m, &m.config()).unwrap().machine.axes().len() > 1)
        .expect("no machine with two axes");
    let plc = connect(entry, "one-axis").await;
    let sim = Sim::new(entry, &entry.config()).unwrap();
    let axes = sim.machine.axes();
    let names = |kind: &str| -> Vec<String> { axes.iter().map(|a| format!("{kind}.{}", a.id)).collect() };
    let refused = || async { plc.read(&["status.refused".to_string()]).await.remove(0) };
    // Every axis moves 0.2 of its range towards the middle.
    let target: Vec<f64> = axes
        .iter()
        .zip(&sim.control.set_pos)
        .map(|(a, s)| s + 0.2 * (a.max - a.min) * (0.5 * (a.min + a.max) - s).signum())
        .collect();
    let mut writes: Vec<(String, Variant)> =
        names("command.target").into_iter().zip(&target).map(|(n, t)| (n, Variant::Double(*t))).collect();
    writes.push(("command.move".into(), Variant::Boolean(true)));
    assert!(plc.write(writes).await.iter().all(|s| s.is_good()));
    move_done(&plc).await;
    plc.carried_out(0.3).await;
    // Both variables read where the axes now stand.
    for kind in ["command.setpoint", "command.target"] {
        let shown = plc.numbers(&names(kind)).await;
        assert!(
            shown.iter().zip(&target).all(|(s, t)| (s - t).abs() < 1e-9),
            "{kind} reads {shown:?} after a move to {target:?}"
        );
    }

    // A setpoint for the second axis alone: it is followed, and the first axis stays.
    assert!(
        plc.write(vec![(names("command.setpoint").remove(1), Variant::Double(target[1] + 0.001))]).await[0].is_good()
    );
    plc.carried_out(0.3).await;
    assert_eq!(refused().await, Variant::from(""));
    let positions: Vec<String> = names("signal.axis").iter().map(|n| format!("{n}.position")).collect();
    let reached = plc.numbers(&positions).await;
    assert!(
        (reached[0] - target[0]).abs() < 2e-4 && (reached[1] - target[1] - 0.001).abs() < 2e-4,
        "at {reached:?} after a setpoint for one axis from {target:?}"
    );
    assert!(
        (plc.numbers(&names("command.target")).await[1] - target[1] - 0.001).abs() < 1e-9,
        "the target does not read where the setpoint took the axis"
    );

    // A target for the first axis alone, and a move: the second axis stays where the setpoint took it.
    plc.write(vec![
        (names("command.target").remove(0), Variant::Double(target[0] - 0.05)),
        ("command.move".into(), Variant::Boolean(true)),
    ])
    .await;
    move_done(&plc).await;
    plc.carried_out(0.3).await;
    let reached = plc.numbers(&positions).await;
    assert!(
        (reached[0] - target[0] + 0.05).abs() < 2e-4 && (reached[1] - target[1] - 0.001).abs() < 2e-4,
        "at {reached:?} after a move of one axis from {target:?}"
    );
    assert_eq!(refused().await, Variant::from(""));
}

/// A refusal stays readable until a command of the same kind is accepted. It used to be wiped by the next
/// accepted command of any kind, so a PLC streaming setpoints never saw why its move was refused.
#[tokio::test(flavor = "multi_thread")]
async fn a_refusal_stays_until_a_command_of_its_kind_is_accepted() {
    for entry in MACHINES.iter().copied() {
        let plc = connect(entry, &format!("refused-{}", entry.id)).await;
        let sim = Sim::new(entry, &entry.config()).unwrap();
        let axis = &sim.machine.axes()[0];
        let (target, setpoint) = (format!("command.target.{}", axis.id), format!("command.setpoint.{}", axis.id));
        let refused = || async { plc.read(&["status.refused".to_string()]).await.remove(0) };
        let go = || ("command.move".to_string(), Variant::Boolean(true));

        plc.write(vec![(target.clone(), Variant::Double(axis.max + 1.0)), go()]).await;
        plc.carried_out(0.1).await;
        assert_eq!(refused().await, Variant::from("error-target-out-of-range"), "{}", entry.id);
        // Where the tool stands before the setpoints: under load a little off the setpoint (the gears' give).
        let before = plc.numbers(&[format!("signal.axis.{}.position", axis.id)]).await[0];
        // Accepted commands of other kinds: enabling, and setpoints that are followed.
        assert!(plc.write(vec![("command.enable".to_string(), Variant::Boolean(true))]).await[0].is_good());
        for step in 1..=5 {
            assert!(
                plc.write(vec![(setpoint.clone(), Variant::Double(sim.control.set_pos[0] + 0.0005 * step as f64))])
                    .await[0]
                    .is_good()
            );
            // Every 20 ms of simulated time: where the simulator runs slower than real time, setpoints sent by the wall
            // clock came together in one of its ticks and were refused as a jump (`error-setpoint-too-far`).
            plc.carried_out(0.02).await;
        }
        // An input shaper gives the last setpoint out over one to one and a half periods of its mode (the crane's mast, 2.8 Hz).
        let cfg = entry.config();
        let shaped = cfg.bool("effects.input_shaping").unwrap_or(false);
        let held = if shaped { 1.5 / cfg.f64("profile.shaper_frequency_hz").unwrap() } else { 0.0 };
        plc.carried_out(0.1 + held).await;
        let position = plc.numbers(&[format!("signal.axis.{}.position", axis.id)]).await[0];
        assert!((position - before - 0.0025).abs() < 2e-4, "{}: the setpoints were not followed", entry.id);
        assert_eq!(
            refused().await,
            Variant::from("error-target-out-of-range"),
            "{}: an accepted setpoint wiped the refused move",
            entry.id
        );
        // An accepted move settles it.
        plc.write(vec![(target.clone(), Variant::Double(sim.control.set_pos[0])), go()]).await;
        plc.carried_out(0.1).await;
        assert_eq!(refused().await, Variant::from(""), "{}", entry.id);
    }
}

/// Commands written in one write are carried out in the order written: enabling a machine that coasted
/// while disabled, then a path, then running it, plans the path from where the machine stands once enabled.
/// The path used to be planned before the enable was carried out, from where the machine stood when it was
/// disabled, and was refused with `error-trajectory-start`.
#[tokio::test(flavor = "multi_thread")]
async fn enable_path_and_run_in_one_write_run_the_path() {
    for entry in MACHINES.iter().copied() {
        let plc = connect(entry, &format!("enable-path-{}", entry.id)).await;
        let axes = Sim::new(entry, &entry.config()).unwrap().machine.axes().to_vec();
        let refused = || async { plc.read(&["status.refused".to_string()]).await.remove(0) };
        let set = |name: &str| (name.to_string(), Variant::Boolean(true));
        // Disabled in the middle of the cycle, the machine coasts away from its last setpoint.
        plc.write(vec![set("command.cycle")]).await;
        plc.carried_out(0.5).await;
        plc.write(vec![set("command.disable")]).await;
        plc.carried_out(0.3).await;
        let middle = axes.iter().map(|a| format!("{}", 0.5 * (a.min + a.max))).collect::<Vec<_>>().join(",");
        let written = plc
            .write(vec![
                set("command.enable"),
                ("command.path".into(), Variant::from(format!("line,{middle}").as_str())),
                set("command.run_path"),
            ])
            .await;
        assert!(written.iter().all(|s| s.is_good()));
        plc.carried_out(0.0).await;
        // Where the cycle stood at the disable is up to a tick of the loop late on a loaded host, and from full speed a
        // machine can coast beyond its range (the mover on its track, 16 November 2026): a path from there is refused
        // as out of range, rightly. Refused for anything else, or out of range from inside it, fails.
        let refusal = refused().await;
        if refusal == Variant::from("error-path-range") {
            let at =
                plc.numbers(&axes.iter().map(|a| format!("signal.axis.{}.position", a.id)).collect::<Vec<_>>()).await;
            assert!(
                axes.iter().zip(&at).any(|(a, x)| *x < a.min || *x > a.max),
                "{}: refused as out of range, standing inside it at {at:?}",
                entry.id
            );
            continue;
        }
        assert_eq!(refusal, Variant::from(""), "{}", entry.id);
        // Busy, or there already: where the simulator's ticks take 0.1 s of simulated time each (the platform on cables
        // in space), a short way to the middle was run within the two ticks `carried_out` waits (seen on 16 November
        // 2026 on a quiet host, after the test had passed the run before).
        let busy = plc.busy().await;
        let setpoints = plc
            .numbers(&axes.iter().map(|a| format!("signal.axis.{}.position_setpoint", a.id)).collect::<Vec<_>>())
            .await;
        let there = axes.iter().zip(&setpoints).all(|(a, s)| (s - 0.5 * (a.min + a.max)).abs() < 1e-6);
        assert!(busy || there, "{}: the path does not run, setpoints {setpoints:?}", entry.id);
    }
}

/// `command.run_path` written together with `command.path` runs that path, whichever comes first in the
/// write. With the path after it, the path written before was run while `command.path` read the new one.
#[tokio::test(flavor = "multi_thread")]
async fn run_path_written_before_the_path_runs_the_new_path() {
    for entry in MACHINES.iter().copied() {
        let plc = connect(entry, &format!("run-then-path-{}", entry.id)).await;
        let axes = Sim::new(entry, &entry.config()).unwrap().machine.axes().to_vec();
        let refused = || async { plc.read(&["status.refused".to_string()]).await.remove(0) };
        plc.simulated(0.2).await;
        // The old path cannot be read: run, it is refused.
        plc.write(vec![("command.path".into(), Variant::from("line,0.5\ncircle,1,2"))]).await;
        plc.carried_out(0.0).await;
        // To the middle of the travel and on to three quarters of it: the planar platform on cables starts in the middle, where
        // a line to the middle alone was over before it could be seen running.
        let point = |share: f64| {
            axes.iter().map(|a| format!("{}", a.min + share * (a.max - a.min))).collect::<Vec<_>>().join(",")
        };
        let new = format!("line,{}\nline,{}", point(0.5), point(0.75));
        plc.write(vec![
            ("command.run_path".into(), Variant::Boolean(true)),
            ("command.path".into(), Variant::from(new.as_str())),
        ])
        .await;
        plc.carried_out(0.0).await;
        assert_eq!(refused().await, Variant::from(""), "{}: the old path was run", entry.id);
        assert!(plc.busy().await, "{}: the new path does not run", entry.id);
        assert_eq!(plc.read(&["command.path".to_string()]).await[0], Variant::from(new.as_str()));
    }
}

/// While a path is planned the loop keeps its beat: a zigzag of 4000 lines, planned as fast as the motors allow, takes the
/// planner far longer than a tick, and `status.cycles` counts on meanwhile (planned inside the tick, it stood still and
/// `status.planning` was never seen). The machine counts as busy, a move is refused, and a disable drops the plan: no
/// path runs after it.
#[tokio::test(flavor = "multi_thread")]
async fn the_loop_keeps_its_beat_while_a_path_is_planned() {
    let entry = MACHINES[0];
    let plc = connect(entry, "plan-beside").await;
    let axes = Sim::new(entry, &entry.config()).unwrap().machine.axes().to_vec();
    let point =
        |share: f64| axes.iter().map(|a| format!("{}", a.min + share * (a.max - a.min))).collect::<Vec<_>>().join(",");
    let zigzag: String = (0..4000).map(|i| format!("line,{}\n", point(if i % 2 == 0 { 0.4 } else { 0.6 }))).collect();
    let set = |name: &str| (name.to_string(), Variant::Boolean(true));
    plc.write(vec![
        ("command.path".into(), Variant::from(zigzag.as_str())),
        set("command.path_time_optimal"),
        set("command.run_path"),
    ])
    .await;
    let names = ["status.planning", "status.busy", "status.cycles"].map(String::from);
    let start = std::time::Instant::now();
    let mut beats = Vec::new();
    while beats.len() < 2 || beats[beats.len() - 1] < beats[0] + 20 {
        assert!(start.elapsed() < Duration::from_secs(60), "20 beats while planning not seen: {beats:?}");
        match plc.read(&names).await[..] {
            [Variant::Boolean(true), Variant::Boolean(busy), Variant::UInt64(cycles)] => {
                assert!(busy, "planning and not busy");
                beats.push(cycles);
            }
            _ => assert!(beats.is_empty(), "planned within {} beats: too short a plan for this test", beats.len()),
        }
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    plc.write(vec![set("command.move")]).await;
    assert_eq!(refusal(&plc, "error-busy").await, Variant::from("error-busy"));
    assert!(plc.planning().await, "the refused move ended the plan");
    plc.write(vec![set("command.disable")]).await;
    plc.carried_out(0.0).await;
    assert!(start.elapsed() < Duration::from_secs(60) && !plc.busy().await, "the plan outlived the disable");
}

/// How far `pose` is from the polyline through `points`, over the axes `group`.
fn off_path(points: &[(f64, Vec<f64>)], pose: &[f64], group: &[usize]) -> f64 {
    let segment = |a: &[f64], b: &[f64]| {
        let (ab, ap): (Vec<f64>, Vec<f64>) =
            (group.iter().map(|&i| b[i] - a[i]).collect(), group.iter().map(|&i| pose[i] - a[i]).collect());
        let length = ab.iter().map(|d| d * d).sum::<f64>();
        let along = if length > 0.0 {
            (ab.iter().zip(&ap).map(|(d, p)| d * p).sum::<f64>() / length).clamp(0.0, 1.0)
        } else {
            0.0
        };
        ab.iter().zip(&ap).map(|(d, p)| (p - along * d).powi(2)).sum::<f64>().sqrt()
    };
    points.windows(2).map(|w| segment(&w[0].1, &w[1].1)).fold(f64::INFINITY, f64::min)
}

/// What `run_path` saw: the poses read on the way, the simulator time it was busy with the path (from the first poll
/// that read busy to the first that read idle), the largest step of `signal.time` between two polls, counted from a
/// read before the path was written (the busy time is that coarse), and the mean step.
struct Polled {
    poses: Vec<Vec<f64>>,
    busy: f64,
    largest_step: f64,
    mean_step: f64,
}

/// Runs `text` as a path from the PLC and polls until it is over.
async fn run_path(plc: &Plc, text: &str, time_optimal: bool, planned: f64, position: &[String]) -> Polled {
    let writes = vec![
        ("command.path".to_string(), Variant::from(text)),
        ("command.path_time_optimal".to_string(), Variant::Boolean(time_optimal)),
        ("command.run_path".to_string(), Variant::Boolean(true)),
    ];
    // The time before the write: the path starts after it. Without it the first poll, late behind a slow write, was
    // taken for the start (the delta busy for 0.27 s of a 0.31 s plan).
    let mut before = plc.numbers(&["signal.time".to_string()]).await[0];
    assert!(plc.write(writes).await.iter().all(|s| s.is_good()));
    // Busy, planning and the time in one read, so that a slow answer does not put time between them.
    let mut names = position.to_vec();
    names.extend(["signal.time".into(), "status.busy".into(), "status.planning".into()]);
    let (mut poses, mut started, mut times, wall) = (Vec::new(), None, vec![before], std::time::Instant::now());
    loop {
        tokio::time::sleep(Duration::from_millis(10)).await;
        let mut values = plc.read(&names).await;
        let planning = matches!(values.pop(), Some(Variant::Boolean(true)));
        let busy = matches!(values.pop(), Some(Variant::Boolean(true)));
        let mut read: Vec<f64> = values
            .into_iter()
            .map(|v| if let Variant::Double(x) = v { x } else { panic!("not a number: {v:?}") })
            .collect();
        let time = read.pop().unwrap();
        // The machine stands, with the time going on, while the path is planned beside the loop: the path starts after it.
        if planning {
            (before, times) = (time, vec![time]);
            assert!(wall.elapsed() < Duration::from_secs(120), "{}: still planning", plc.id);
            continue;
        }
        times.push(time);
        // The planned time and ten seconds of simulated time (a thousand polls of 10 ms of wall time ran out on a loaded
        // host, where the simulation runs slower than the wall clock); two minutes of wall time only against a hang.
        assert!(
            time - before < planned + 10.0 && wall.elapsed() < Duration::from_secs(120),
            "{}: the path planned for {planned} s did not start and finish within ten seconds more",
            plc.id
        );
        match (busy, started) {
            (true, None) => started = Some(time),
            (false, Some(start)) => {
                let steps: Vec<f64> = times.windows(2).map(|w| w[1] - w[0]).collect();
                let (largest_step, mean_step) = (
                    steps.iter().fold(0.0, |a: f64, b| a.max(*b)),
                    (times[times.len() - 1] - times[0]) / steps.len() as f64,
                );
                return Polled { poses, busy: time - start, largest_step, mean_step };
            }
            _ => {}
        }
        if started.is_some() {
            poses.push(read);
        }
    }
}

/// Polls `status.refused` until it reads `key`, for up to two minutes (a loaded machine answers a write late: the
/// palletiser's tick that plans a path took more than 5 s with two builds running); what it read last.
async fn refusal(plc: &Plc, key: &str) -> Variant {
    let start = std::time::Instant::now();
    loop {
        let now = plc.read(&["status.refused".to_string()]).await.remove(0);
        if now == Variant::from(key) || start.elapsed() > Duration::from_secs(120) {
            return now;
        }
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
}

/// Two starts of a path in one write: the first is planned beside the loop, the second refused with error-busy, which stays
/// to be read when the plan is there and the path runs. Until 25 December 2026 the plan's arrival wiped it, as an accepted
/// command of its kind: a PLC polling slower than the planning never saw its second start refused.
#[tokio::test(flavor = "multi_thread")]
async fn a_start_refused_while_a_path_is_planned_stays_refused_when_it_runs() {
    let plc = connect(MACHINES[0], "refused-planning").await;
    let axes = Sim::new(MACHINES[0], &MACHINES[0].config()).unwrap().machine.axes().to_vec();
    let middle: Vec<String> = axes.iter().map(|a| format!("{}", 0.5 * (a.min + a.max))).collect();
    let go = || ("command.run_path".to_string(), Variant::Boolean(true));
    let path = Variant::from(format!("line,{}", middle.join(",")).as_str());
    plc.write(vec![("command.path".into(), path), go(), go()]).await;
    plc.carried_out(0.0).await;
    let read = plc.read(&["status.refused".to_string(), "status.busy".to_string()]).await;
    assert_eq!(read, [Variant::from("error-busy"), Variant::Boolean(true)]);
}

/// Paths over OPC UA: the PLC writes the text of a path file and starts it; the simulator plans it from where
/// the machine stands, as `Sim::plan_path` does, and runs it in real time. The poses the PLC reads lie on the
/// planned path within the path error the analysis gives for it, and the end is reached within the settling
/// tolerance. Paths that cannot be read, planned or run are refused with the reason, and nothing moves.
#[tokio::test(flavor = "multi_thread")]
async fn a_path_from_the_plc_is_planned_and_run() {
    for entry in MACHINES.iter().copied() {
        // A mover that floats has nothing but its loops to hold it: at rest it hunts within a count of its position sensor (1 um,
        // 8.5 urad: +-0.5 um and up to 6 urad; not at all without the counts), more than the 1e-6 a machine may move here on a
        // refused path. It is run without the counts.
        let mut cfg = entry.config();
        if cfg.f64("mover.min_gap_m").is_ok() {
            cfg.set_text("effects.encoder_resolution = false").unwrap();
        }
        let plc = connect_with(entry, &cfg, &format!("path-{}", entry.id)).await;
        let sim = Sim::new(entry, &cfg).unwrap();
        let axes = sim.machine.axes();
        let position: Vec<String> = axes.iter().map(|a| format!("signal.axis.{}.position", a.id)).collect();
        let refused = || async { plc.read(&["status.refused".to_string()]).await.remove(0) };
        let point = |share: f64| {
            axes.iter().map(|a| format!("{}", a.min + share * (a.max - a.min))).collect::<Vec<_>>().join(",")
        };
        let text = format!("# two lines\nline,{}\nline,{}\n", point(0.5), point(0.75));
        plc.simulated(0.2).await;
        let at_rest = plc.numbers(&position).await;
        let rest_setpoint = plc
            .numbers(&axes.iter().map(|a| format!("signal.axis.{}.position_setpoint", a.id)).collect::<Vec<_>>())
            .await;

        // Refused, with the reason, and the machine stays: a line that cannot be read, a path out of the
        // stroke, an arc on a machine with one axis.
        let beyond = axes.iter().map(|a| format!("{}", a.max + 0.1)).collect::<Vec<_>>().join(",");
        let mut bad = vec![
            ("line,0.5\ncircle,1,2".to_string(), "opcua-error-path-line"),
            (format!("line,{beyond}"), "error-path-range"),
        ];
        if axes.len() == 1 {
            bad.push(("arc,0.6,0.25,0.5,0.25,cw".into(), "error-path"));
        }
        for (path, key) in bad {
            let written = plc
                .write(vec![
                    ("command.path".into(), Variant::from(path.as_str())),
                    ("command.run_path".into(), Variant::Boolean(true)),
                ])
                .await;
            assert!(written.iter().all(|s| s.is_good()));
            assert_eq!(refusal(&plc, key).await, Variant::from(key), "{}: {path}", entry.id);
            assert!(!plc.busy().await, "{}: {path}", entry.id);
            let now = plc.numbers(&position).await;
            assert!(
                now.iter().zip(&at_rest).all(|(n, r)| (n - r).abs() < 1e-6),
                "{}: moved to {now:?} from {at_rest:?} on {path}",
                entry.id
            );
        }
        assert!(
            !plc.write(vec![("command.path".into(), Variant::Double(1.0))]).await[0].is_good(),
            "a number is not a path"
        );

        // The same path the simulator would plan, and the path error the analysis gives for it.
        let pieces = sim_components::path::parse(&text).unwrap();
        let planned = sim.plan_path(&pieces, false).unwrap();
        let analysed =
            sim_components::analysis::analyse_trajectory(&mut Sim::new(entry, &cfg).unwrap(), planned.clone()).unwrap();
        // Like with like: the PLC's machine runs cold, so the analysis too (with effects.thermal_warm_start it puts the
        // windings and gears at their settled warmth: the palletiser's turn 2.192 mrad off the path warm, 2.263 cold, as
        // polled). And the PLC's path starts anywhere inside the profile cycle, the analysis's at its start: the largest
        // over eight starts across one cycle (the palletiser's turn 2.26255 to 2.26276 mrad), which also sample the run
        // every eighth of the analysis's millisecond. Between two such samples a peak of an error that rings at f can
        // rise by (pi f dt)^2 / 2 of it, 1.1e-6 at its 5.3 Hz over 2 base steps (seen: 4e-7 above, polled every step);
        // 1e-5 of it is allowed.
        let mut cold = cfg.clone();
        if cold.get("effects.thermal_warm_start").is_ok() {
            cold.set_text("effects.thermal_warm_start = false").unwrap();
        }
        let cycle = cold.f64("profile.cycle_s").unwrap();
        let mut path_error = [0f64; 2];
        for phase in 0..8 {
            let mut fresh = Sim::new(entry, &cold).unwrap();
            for _ in 0..(phase as f64 * cycle / 8.0 / fresh.dt).round() as usize {
                fresh.step();
            }
            let cold = sim_components::analysis::analyse_trajectory(&mut fresh, planned.clone()).unwrap();
            // The place (axes in m) and the turn (axes in rad) each by itself, as the analysis gives them since 14 November.
            for (worst, now) in path_error.iter_mut().zip([cold.path_error_peak, cold.path_angle_error_peak]) {
                *worst = worst.max(now * (1.0 + 1e-5));
            }
        }
        let groups =
            [false, true].map(|turn| (0..axes.len()).filter(|&i| (axes[i].unit == "rad") == turn).collect::<Vec<_>>());
        let slow = run_path(&plc, &text, false, planned.last().unwrap().0, &position).await;
        assert_eq!(refused().await, Variant::from(""), "{}: an accepted path leaves a refusal", entry.id);
        assert_eq!(
            plc.read(&["command.path".to_string()]).await[0],
            Variant::from(text.as_str()),
            "the path reads back what was written"
        );
        // Polled while it ran: at least half the polls its planned time takes at the mean step seen (a loaded machine
        // polls less often, and the simulator still keeps to real time).
        let slow_plan = planned.last().unwrap().0;
        let polls = slow.poses.len() as f64;
        assert!(
            polls >= 0.5 * slow_plan / slow.mean_step,
            "{}: {polls} poses read in {slow_plan} s, a poll every {} s",
            entry.id,
            slow.mean_step
        );
        // The path error is the tool's from its setpoints. An input shaper on some axes only bends their way off the planned
        // lines, by design: the stacker crane's holds its travel back by the mast's period, not its lift (0.128 m off the
        // planned line at 2.5 m/s, 25 December 2026). There the way is the setpoints', from the same path run here.
        let bends = cfg.bool("effects.input_shaping").unwrap_or(false)
            && cfg.array("profile.shaper_axes").is_ok_and(|shaped| !shaped.is_empty() && shaped.len() < axes.len());
        let mut way = planned.clone();
        if bends {
            let mut run = Sim::new(entry, &cfg).unwrap();
            run.command(sim_components::Command::Trajectory(planned.clone())).unwrap();
            way.clear();
            while run.control.busy() {
                run.step();
                way.push((run.time(), run.control.set_pos.clone()));
            }
        }
        for (group, path_error) in groups.iter().zip(path_error) {
            let worst = slow.poses.iter().map(|p| off_path(&way, p, group)).fold(0.0, f64::max);
            assert!(
                worst <= path_error,
                "{}: axes {group:?} {worst} off the planned path, the analysis gives {path_error}",
                entry.id
            );
        }
        // Read once the tool rests, 1 s on: the spatial cable-driven platform still rings in rz 0.3 s after the path, at
        // 5 Hz and 1e-4 rad decaying with 0.35 s, as its winches' meshes stick and leave the drives nothing to damp it
        // with but the cables' damping (it rests 2.3e-4 to 2.5e-4 rad off, its gears' play; 3.08e-4 was read at 0.3 s).
        plc.simulated(1.0).await;
        let end = &planned.last().unwrap().1;
        let reached = plc.standing(entry, &position, end).await;
        // The setpoint stands on the path's end; the tool is off it by what gears and belts give way under the load
        // there (`at_rest_within`; on the delta up to its setpoint slack, which can be more than the settling
        // tolerance at the range's rim).
        let setpoint = plc
            .numbers(&axes.iter().map(|a| format!("signal.axis.{}.position_setpoint", a.id)).collect::<Vec<_>>())
            .await;
        assert!(
            setpoint.iter().zip(end).all(|(s, e)| (s - e).abs() < 1e-6),
            "{}: set to {setpoint:?}, the path ends at {end:?}",
            entry.id
        );
        let tolerance = at_rest_within(entry, end);
        assert!(
            reached.iter().zip(end).all(|(r, e)| (r - e).abs() < tolerance),
            "{}: at {reached:?}, the path ends at {end:?}, within {tolerance} m",
            entry.id
        );
        // The busy time is known to one poll: within the largest step of `signal.time` seen, and 1 ms.
        assert!(
            (slow.busy - slow_plan).abs() <= slow.largest_step + 1e-3,
            "{}: busy for {} s, planned {slow_plan} s, polled up to {} s apart",
            entry.id,
            slow.busy,
            slow.largest_step
        );

        // Busy: a path started while one runs is refused.
        // Back by the middle, a stop on the way, so that it still runs when the second start arrives on a loaded machine.
        // Back to the setpoint the path was first planned from, not to the pose measured there: the time-optimal plan
        // below is compared with one from that setpoint, and where the path's first point is next to it, a start that
        // a sag of micrometres moves times that first short line anew (a tilting platform's: 12 ms from its setpoint,
        // 4 urad and 2.6 um off the middle, 1 ms from where it stood; its plan of 0.264 s ran in 0.253).
        let back = format!(
            "line,{}\nline,{}",
            point(0.5),
            rest_setpoint.iter().map(|p| format!("{p}")).collect::<Vec<_>>().join(",")
        );
        plc.write(vec![
            ("command.path".into(), Variant::from(back.as_str())),
            ("command.run_path".into(), Variant::Boolean(true)),
        ])
        .await;
        let start = std::time::Instant::now();
        while !plc.busy().await {
            assert!(start.elapsed() < Duration::from_secs(120), "{}: not on the way back", entry.id);
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        plc.write(vec![("command.run_path".into(), Variant::Boolean(true))]).await;
        assert_eq!(refusal(&plc, "error-busy").await, Variant::from("error-busy"), "{}", entry.id);
        // Then until the way back is over. It was seen busy above, so not `move_done`, which waits to see it busy first:
        // the linear delta's way back takes 0.5 s, and on a loaded machine it was over before the refusal was read back.
        // Up to 30 s of wall time, as the start above: on a loaded host the six-axis arm's way back took more than 10.
        let start = std::time::Instant::now();
        while plc.busy().await {
            assert!(start.elapsed() < Duration::from_secs(120), "{}: still on the way back", entry.id);
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        plc.simulated(0.3).await;

        // Time-optimal: the same path from the same pose finishes sooner, as in the command-line tool.
        let fast_plan = sim.plan_path(&pieces, true).unwrap().last().unwrap().0;
        let fast = run_path(&plc, &text, true, fast_plan, &position).await;
        assert_eq!(refused().await, Variant::from(""), "{}", entry.id);
        // The plans, where the motors bind before the belts: where the axis limits take a belt section below the tension
        // the time-optimal plan keeps, that plan is slower (the linear delta; the command-line tool's test runs this path
        // too and checks that it keeps the belts above it). Else sooner by 5 % at least, or by half of what the axes' jerk
        // limits leave where that is less than 10 %. The time-optimal plan keeps the jerk limits (the motors take the place
        // of the speed and acceleration limits alone), so it is no quicker than the plan with the jerk limits alone. On the
        // planar delta's two short lines, from rest to rest at the corner, that is 4 (d / 2 j)^(1/3) per line by hand, with
        // the axes' 2500 m/s^3 along each (d 0.206 and 0.233 m, j 3381 and 2911 m/s^3): 0.125 + 0.137 = 0.262 s, 6.8 % below
        // the 0.281 s within the axis limits, of which 5 % would ask three quarters. The run keeps to its plan as the slow
        // one does.
        // Nor where the axis limits take a gearbox's or pulley's output torque above the share of its rating the
        // time-optimal plan keeps (profile.torque_reserve, a limit of that plan since 14 November): the delta's lines
        // here, planned in 0.310 s time-optimal against 0.313 s within the axis limits, which ask more of its gearboxes
        // than 0.8 of their 192 N m. And a belt conveyor's sag, as in the tests of the app and the command line: within the
        // axis limits 0.89 % of the 1 % allowed, the plan keeps 0.8 % in its rigid model (with 1.25 % allowed it is quicker).
        let floor = cfg.f64("ratings.belt_min_tension_n").unwrap_or(f64::NEG_INFINITY)
            + cfg.f64("profile.tension_margin_n").unwrap_or(0.0);
        let reserve = cfg.f64("profile.torque_reserve").unwrap();
        let gears_bind = sim_components::analysis::verdicts(&cfg, &analysed)
            .unwrap()
            .iter()
            .any(|v| matches!(v.check, "gearbox-peak" | "pulley-torque" | "belt-sag") && v.value > reserve * v.limit);
        if !gears_bind && analysed.belt_tension.is_none_or(|(slackest, _)| slackest >= floor) {
            let lifted: Vec<_> = axes
                .iter()
                .map(|a| sim_core::AxisInfo { max_vel: 1e3 * a.max_vel, max_acc: 1e3 * a.max_acc, ..a.clone() })
                .collect();
            let path_tolerance = cfg.f64("profile.path_tolerance_m").unwrap();
            let jerk_plan = sim_components::path::plan(
                &lifted,
                &planned[0].1,
                &pieces,
                cfg.f64("profile.cycle_s").unwrap(),
                path_tolerance,
                sim.machine.setpoint_slack(),
            )
            .unwrap()
            .last()
            .unwrap()
            .0;
            // What is sooner is the plan as fast as the motors allow at each point: the limits over the whole path
            // (profile.time_optimal_cycle_limits, since 22 December 2026) may slow the one that is run, as the planar
            // delta's, whose motor 1 the quicker lines heat beyond its rating.
            let mut points_only = cfg.clone();
            points_only.set_text("profile.time_optimal_cycle_limits = false").unwrap();
            let free = Sim::new(entry, &points_only).unwrap().plan_path(&pieces, true).unwrap().last().unwrap().0;
            assert!(free <= fast_plan, "{}: {free} s without the limits over the path, {fast_plan} s", entry.id);
            let sooner = (0.05 * slow_plan).min(0.5 * (slow_plan - jerk_plan));
            assert!(
                free < slow_plan - sooner,
                "{}: planned {free} s time-optimal, {slow_plan} s within the axis limits, {jerk_plan} s with the jerk limits alone",
                entry.id
            );
        }
        assert!(
            (fast.busy - fast_plan).abs() <= fast.largest_step + 1e-3,
            "{}: busy for {} s time-optimal, planned {fast_plan} s, polled up to {} s apart",
            entry.id,
            fast.busy,
            fast.largest_step
        );
    }
}

/// PLCopen axis variables: `axis.<id>.<name>`.
impl Plc {
    async fn axis_read(&self, axis: &str, name: &str) -> Variant {
        self.read(&[format!("axis.{axis}.{name}")]).await.remove(0)
    }

    async fn axis_flag(&self, axis: &str, name: &str) -> bool {
        matches!(self.axis_read(axis, name).await, Variant::Boolean(true))
    }

    async fn axis_number(&self, axis: &str, name: &str) -> f64 {
        self.numbers(&[format!("axis.{axis}.{name}")]).await[0]
    }

    /// `at`, read 0.3 s after Done, is at `wanted` within `rest` (`at_rest_within`); or a mode still rings out, as in the
    /// velocity check of the PLCopen test: then within the machine's settling tolerance more, and within `rest` 1 s
    /// later. An arm on its track stood 5.8 mrad off 0.3 s after a move of 0.05 rad at full speed, with 4.2 mrad of
    /// sag allowed, and 3.2 mrad off 1 s later (16 November 2026): a ring of 2.8 mrad, its tolerance 3 mrad.
    async fn rests_at(
        &self,
        entry: &'static MachineEntry,
        axis: &sim_core::AxisInfo,
        (at, wanted, rest): (f64, f64, f64),
        pose: &[f64],
    ) {
        if (at - wanted).abs() < rest {
            return;
        }
        let key = if axis.unit == "rad" { "ratings.settling_tolerance_rad" } else { "ratings.settling_tolerance_m" };
        let tolerance = entry.config().f64(key).unwrap_or(0.0);
        self.simulated(1.0).await;
        let later = self.standing(entry, &[format!("axis.{}.ActualPosition", axis.id)], pose).await[0];
        assert!(
            (at - wanted).abs() < rest + tolerance && (later - wanted).abs() < rest,
            "{}.{}: at {at} {unit}, wanted {wanted} {unit}, within {rest} {unit} and a ring inside the settling tolerance of {tolerance} {unit}; at {later} {unit} 1 s later",
            entry.id,
            axis.id,
            unit = axis.unit
        );
    }

    async fn axis_write(&self, axis: &str, values: &[(&str, Variant)]) {
        let written = self
            .write(values.iter().map(|(name, value)| (format!("axis.{axis}.{name}"), value.clone())).collect())
            .await;
        assert!(written.iter().all(|s| s.is_good()), "{axis}: {values:?} -> {written:?}");
    }

    /// Polls `name` every 10 ms until it is true; panics after `seconds` of simulated time, or a minute of wall time.
    /// Returns the simulated time it took. (Counted in wall time, the six-axis arm's MoveAbsolute ran out of its 5 s on
    /// a loaded host, which runs the simulation slower than the wall clock.)
    async fn until(&self, axis: &str, name: &str, seconds: f64) -> f64 {
        let names = [format!("axis.{axis}.{name}"), "signal.time".to_string()];
        let (mut from, start) = (None, std::time::Instant::now());
        loop {
            let read = self.read(&names).await;
            let Variant::Double(now) = read[1] else { panic!("signal.time: {:?}", read[1]) };
            let took = now - *from.get_or_insert(now);
            if read[0] == Variant::Boolean(true) {
                return took;
            }
            assert!(
                took < seconds && start.elapsed() < Duration::from_secs(120),
                "{}: {axis}.{name} not true within {seconds} s",
                self.id
            );
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    }

    /// Waits until the simulation has run `seconds` on (`signal.time`): a loaded machine runs it slower than the wall
    /// clock, so that a wait in wall time can end before the axis has settled.
    async fn simulated(&self, seconds: f64) {
        let time = || async { self.numbers(&["signal.time".to_string()]).await[0] };
        let (until, start) = (time().await + seconds, std::time::Instant::now());
        while time().await < until {
            assert!(
                start.elapsed() < Duration::from_secs(120),
                "{}: the simulation did not run {seconds} s within 120 s",
                self.id
            );
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    }

    /// Where variables stand: per name the middle of the span it covers while the simulation runs on for one period of
    /// the machine's lowest mode at `pose` (`Machine::resonance_hz`, at most 5 s; one reading where it reports none), as
    /// the app's tests read a pose (`standing` in sim-app's tests/app.rs). A load that swings free pulls the axis that
    /// carries it to and fro by its drive's give: the crane's bridge, its load swinging at 0.35 Hz without input shaping,
    /// stood 0.29 mm off a MoveAbsolute's target 0.3 s after Done and 0.26 mm 1 s later, and 0.27 mm off a path's end
    /// (0.2 mm allowed, 24 November 2026); the middle of its swing is within the 0.2 mm.
    async fn standing(&self, entry: &'static MachineEntry, names: &[String], pose: &[f64]) -> Vec<f64> {
        let machine = (entry.build)(&entry.config()).unwrap();
        let period =
            machine.resonance_hz(pose).filter(|hz| hz.is_finite() && *hz > 0.0).map_or(0.0, |hz| (1.0 / hz).min(5.0));
        let (until, start) = (self.now().await + period, std::time::Instant::now());
        let mut low = self.numbers(names).await;
        let mut high = low.clone();
        while self.now().await < until {
            assert!(
                start.elapsed() < Duration::from_secs(120),
                "{}: the simulation did not run {period} s within 120 s",
                self.id
            );
            for (i, v) in self.numbers(names).await.into_iter().enumerate() {
                (low[i], high[i]) = (low[i].min(v), high[i].max(v));
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        low.iter().zip(&high).map(|(l, h)| 0.5 * (l + h)).collect()
    }

    /// A rising edge on `<fb>.Execute`: false, then true, in one write, with the inputs before them.
    async fn execute(&self, axis: &str, fb: &str, inputs: &[(&str, f64)]) {
        let mut values: Vec<(String, Variant)> =
            inputs.iter().map(|(name, v)| (format!("{fb}.{name}"), Variant::Double(*v))).collect();
        values.push((format!("{fb}.Execute"), Variant::Boolean(false)));
        values.push((format!("{fb}.Execute"), Variant::Boolean(true)));
        let values: Vec<(&str, Variant)> = values.iter().map(|(n, v)| (n.as_str(), v.clone())).collect();
        self.axis_write(axis, &values).await;
    }
}

/// How far the tool may be from its setpoint at rest at `pose`: what gearboxes and belts give way under the load there,
/// which the encoders do not see. The offset after 0.5 s at rest with `pose` as the start pose, times 1.2, and at
/// least 0.2 mm (some hundredths of a millimetre on the gantries; on the delta with its catalogue gearboxes up to
/// 0.69 mm at the poses of these tests, so the machine's whole 2.3 mm setpoint slack is not needed). A target off by
/// 1 mm fails the setpoint's own check to 1e-6 m.
fn at_rest_within(entry: &'static MachineEntry, pose: &[f64]) -> f64 {
    let mut cfg = entry.config();
    cfg.set_text(&format!("start.pose = {pose:?}")).unwrap();
    let mut sim = Sim::new(entry, &cfg).unwrap();
    sim.run(0.5, |_| {});
    let mut out = Vec::new();
    sim.sample(&mut out);
    let at = |id: String| out[sim.signal_index(&id).unwrap()];
    let sag = sim
        .machine
        .axes()
        .iter()
        .map(|a| (at(format!("axis.{}.position_setpoint", a.id)) - at(format!("axis.{}.position", a.id))).powi(2))
        .sum::<f64>()
        .sqrt();
    (1.2 * sag).max(2e-4)
}

/// Per axis, how far the tool gets from its motors' pose (the forward kinematics of the motor angles, the gears taken
/// as rigid) in a move from the start pose to `target` and 0.3 s on, run without the server: the twist of the gears and
/// belts beyond the motors, which the drives' loops do not see. And, second, how far the tool is from `target` at most
/// from 0.3 s to 1 s after that move (when the test reads it): where the move leaves the gears. Their friction and play
/// hold them anywhere in a band, so the tool rests elsewhere than when it starts at `target`: the four-arm delta's tool
/// turn 0.31 to 0.82 mrad off, 0.75 with every loss and play off (its gravity sag through the springs), 0 started there.
fn twist_in_move(entry: &'static MachineEntry, cfg: &sim_core::Config, target: &[f64]) -> (Vec<f64>, Vec<f64>) {
    let mut sim = Sim::new(entry, cfg).unwrap();
    let (n, m) = (sim.machine.axes().len(), sim.machine.motors().len());
    let (mut twist, mut off) = (vec![0f64; n], vec![0f64; n]);
    sim.command(sim_components::Command::MoveTo(target.to_vec())).unwrap();
    let (mut pos, mut vel, mut angle, mut speed, mut at_motors) =
        (vec![0.0; n], vec![0.0; n], vec![0.0; m], vec![0.0; m], vec![0.0; n]);
    let (mut rest, settled) = (0, (0.3 / sim.dt) as usize);
    while rest < (1.0 / sim.dt) as usize {
        sim.step();
        if !sim.control.busy() {
            rest += 1;
        }
        sim.machine.tool_state(&sim.state, &mut pos, &mut vel);
        if rest >= settled {
            for k in 0..n {
                off[k] = off[k].max((pos[k] - target[k]).abs());
            }
        }
        if rest > settled {
            continue;
        }
        sim.machine.motor_state(&sim.state, &mut angle, &mut speed);
        sim.machine.forward(&angle, &mut at_motors);
        for k in 0..n {
            twist[k] = twist[k].max((pos[k] - at_motors[k]).abs());
        }
    }
    (twist, off)
}

/// 0.2 of the axis range from `from` towards the middle.
fn towards_middle(axis: &sim_core::AxisInfo, from: f64) -> f64 {
    from + 0.2 * (axis.max - axis.min) * (0.5 * (axis.min + axis.max) - from).signum()
}

/// MC_Power, MC_Home, MC_MoveAbsolute and MC_MoveRelative on every axis of every machine: the state goes Disabled,
/// Standstill, Homing, DiscreteMotion and back, Done comes when the axis is there, and the axis is there.
#[tokio::test(flavor = "multi_thread")]
async fn plcopen_power_home_and_moves_reach_their_targets() {
    for entry in MACHINES.iter().copied() {
        let cfg = with_room_to_tilt(entry);
        let plc = connect_with(entry, &cfg, &format!("plcopen-{}", entry.id)).await;
        let sim = Sim::new(entry, &cfg).unwrap();
        // The setpoint is the target to 1e-6 m; the tool is off it by what gearboxes and belts give way at the pose the
        // setpoints make (`at_rest_within`).
        let setpoints: Vec<String> =
            sim.machine.axes().iter().map(|a| format!("signal.axis.{}.position_setpoint", a.id)).collect();
        let index = |id: &str| sim.machine.axes().iter().position(|a| a.id == id).unwrap();
        for (axis, home) in sim.machine.axes().iter().zip(&sim.control.set_pos) {
            let id = axis.id;
            tokio::time::sleep(Duration::from_millis(50)).await;
            assert_eq!(plc.axis_read(id, "State").await, Variant::from("Disabled"), "{}", entry.id);
            assert_eq!(plc.axis_read(id, "StateID").await, Variant::Int32(1), "{}.{id}", entry.id);
            plc.axis_write(id, &[("Power.Enable", Variant::Boolean(true))]).await;
            plc.until(id, "Power.Status", 1.0).await;
            assert!(
                plc.axis_flag(id, "Power.Valid").await && !plc.axis_flag(id, "IsHomed").await,
                "{}.{id}: powered, not valid or already homed",
                entry.id
            );
            assert_eq!(plc.axis_read(id, "State").await, Variant::from("Standstill"), "{}.{id}", entry.id);

            plc.execute(id, "Home", &[]).await;
            plc.until(id, "Home.Done", 5.0).await;
            assert!(
                plc.axis_flag(id, "IsHomed").await && !plc.axis_flag(id, "Home.Busy").await,
                "{}.{id}: Home done, not homed or still busy",
                entry.id
            );

            let target = towards_middle(axis, *home);
            // Busy and Active, and the state, from the edge on until the move is done: polled, as a loaded machine answers
            // late. At half the top speed, or slower so that the move takes 0.5 s of simulated time at least (some
            // axes were there in 0.1 s), a poll comes while it runs; one that ended unseen fails.
            let speed = f64::min(0.5 * axis.max_vel, (target - home).abs() / 0.5);
            plc.execute(id, "MoveAbsolute", &[("Position", target), ("Velocity", speed)]).await;
            let outputs: Vec<String> = ["MoveAbsolute.Busy", "MoveAbsolute.Active", "MoveAbsolute.Done", "State"]
                .iter()
                .map(|n| format!("axis.{id}.{n}"))
                .collect();
            let start = std::time::Instant::now();
            loop {
                let read = plc.read(&outputs).await;
                if read[0] == Variant::Boolean(true) {
                    assert_eq!(
                        (&read[1], &read[3]),
                        (&Variant::Boolean(true), &Variant::from("DiscreteMotion")),
                        "{}.{id}",
                        entry.id
                    );
                    break;
                }
                assert!(
                    read[2] != Variant::Boolean(true) && start.elapsed() < Duration::from_secs(120),
                    "{}.{id}: MoveAbsolute not seen busy before {read:?}",
                    entry.id
                );
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
            // 5 s, or what the move itself takes where that is longer: its distance at its speed, the ramps up and down,
            // and 2 s for the input shaper's tail and settling (a crane's bridge: 1.7 m at 0.4 m/s, some 7 s).
            let move_time = (target - home).abs() / speed + speed / axis.max_acc + 2.0;
            plc.until(id, "MoveAbsolute.Done", move_time.max(5.0)).await;
            plc.simulated(0.3).await;
            let at = plc.axis_number(id, "ActualPosition").await;
            let set = plc.numbers(&setpoints).await;
            assert!(
                (set[index(id)] - target).abs() < 1e-6,
                "{}.{id}: set to {} m, target {target} m",
                entry.id,
                set[index(id)]
            );
            let rest = at_rest_within(entry, &set);
            plc.rests_at(entry, axis, (at, target, rest), &set).await;
            // At rest: below 0.01 m/s or rad/s, or a mode that rings out, as in the move test of sim-machines: inside the
            // machine's settling tolerance at the frequency it reports (`resonance_hz`), so below 2 pi f times the
            // tolerance, and gone 1 s later. The arms' shoulder and elbow ring so after their move here: at 7 to 10 Hz
            // (7.2 reported), 0.4 mrad, 14 to 25 mrad/s 0.3 s after Done, a factor of about 0.45 less every 0.2 s, below
            // 0.1 mrad/s 1 s later (run without the server); a 3 mrad tolerance allows 135 mrad/s at 7.2 Hz.
            let v = plc.axis_number(id, "ActualVelocity").await;
            if v.abs() >= 1e-2 {
                let key =
                    if axis.unit == "rad" { "ratings.settling_tolerance_rad" } else { "ratings.settling_tolerance_m" };
                let tolerance = entry.config().f64(key).unwrap_or(0.0);
                let frequency = sim.machine.resonance_hz(&set).unwrap_or(0.0);
                let ring = std::f64::consts::TAU * frequency * tolerance;
                plc.simulated(1.0).await;
                let later = plc.axis_number(id, "ActualVelocity").await;
                assert!(
                    v.abs() < ring && later.abs() < 1e-2,
                    "{}.{id}: at {v} {unit}/s 0.3 s after MoveAbsolute.Done (a ring of {frequency} Hz inside the settling tolerance of {tolerance} {unit}: below {ring}), at {later} {unit}/s 1 s later",
                    entry.id,
                    unit = axis.unit
                );
            }

            // 0.05 m back, or a quarter of the range on a shorter axis: the linear delta's z has 100 mm with its home 10 mm
            // below the top, and 0.05 m back from 20 mm below home would end 30 mm above home, beyond the range.
            let back = 0.05f64.min(0.25 * (axis.max - axis.min)) * (target - home).signum();
            plc.execute(id, "MoveRelative", &[("Distance", -back)]).await;
            plc.until(id, "MoveRelative.Done", 5.0).await;
            plc.simulated(0.3).await;
            let moved = plc.axis_number(id, "ActualPosition").await;
            let (set, wanted) = (plc.numbers(&setpoints).await, target - back);
            assert!(
                (set[index(id)] - wanted).abs() < 1e-6,
                "{}.{id}: set to {} m, wanted {wanted} m",
                entry.id,
                set[index(id)]
            );
            let rest = at_rest_within(entry, &set);
            plc.rests_at(entry, axis, (moved, wanted, rest), &set).await;
            assert_eq!(plc.axis_read(id, "State").await, Variant::from("Standstill"), "{}.{id}", entry.id);
            assert_eq!(plc.read(&["status.refused".to_string()]).await[0], Variant::from(""), "{}.{id}", entry.id);
        }
    }
}

/// MC_Stop in the middle of a move brakes with its deceleration: the move reports CommandAborted, Stop reports Done
/// once the axis stands, after about v / d, short of the target. The axis stays in Stopping while Execute is held,
/// refuses a move there, and is in Standstill once Execute falls.
#[tokio::test(flavor = "multi_thread")]
async fn plcopen_stop_brakes_a_move_in_the_middle() {
    let entry = MACHINES[0];
    let plc = connect(entry, "plcopen-stop").await;
    let sim = Sim::new(entry, &entry.config()).unwrap();
    let axis = &sim.machine.axes()[0];
    let (id, home) = (axis.id, sim.control.set_pos[0]);
    plc.axis_write(id, &[("Power.Enable", Variant::Boolean(true))]).await;
    plc.until(id, "Power.Status", 1.0).await;
    let far = if home - axis.min > axis.max - home {
        axis.min + 0.05 * (axis.max - axis.min)
    } else {
        axis.max - 0.05 * (axis.max - axis.min)
    };
    let speed = 0.25 * axis.max_vel;
    plc.execute(id, "MoveAbsolute", &[("Position", far), ("Velocity", speed), ("Acceleration", axis.max_acc)]).await;
    plc.carried_out(0.4).await;
    let v = plc.axis_number(id, "ActualVelocity").await.abs();
    assert!((v - speed).abs() < 0.1 * speed, "at {v} m/s, wanted {speed} m/s");
    let deceleration = 1.0;
    plc.execute(id, "Stop", &[("Deceleration", deceleration)]).await;
    let took = plc.until(id, "Stop.Done", 2.0).await;
    assert!(plc.axis_flag(id, "MoveAbsolute.CommandAborted").await && !plc.axis_flag(id, "MoveAbsolute.Done").await);
    assert!((took - speed / deceleration).abs() < 0.08, "stopped in {took} s, v / d = {} s", speed / deceleration);
    plc.carried_out(0.3).await;
    let at = plc.axis_number(id, "ActualPosition").await;
    assert!((at - far).abs() > 0.05, "went on to the target: {at} m");
    assert_eq!(plc.axis_read(id, "State").await, Variant::from("Stopping"));
    plc.execute(id, "MoveRelative", &[("Distance", 0.01)]).await;
    plc.carried_out(0.05).await;
    assert!(plc.axis_flag(id, "MoveRelative.Error").await);
    assert_eq!(plc.axis_read(id, "MoveRelative.ErrorID").await, Variant::UInt16(sim_opcua::plcopen::ERR_STATE));
    plc.axis_write(id, &[("Stop.Execute", Variant::Boolean(false))]).await;
    plc.carried_out(0.05).await;
    assert_eq!(plc.axis_read(id, "State").await, Variant::from("Standstill"));
    assert!(!plc.axis_flag(id, "Stop.Done").await, "Done stays after Execute fell");
}

/// Two axes move at the same time, each with its own profile, started 0.1 s apart; both arrive.
#[tokio::test(flavor = "multi_thread")]
async fn plcopen_axes_move_at_the_same_time() {
    let entry = MACHINES
        .iter()
        .copied()
        .find(|m| Sim::new(m, &m.config()).unwrap().machine.axes().len() > 1)
        .expect("no machine with two axes");
    let plc = connect(entry, "plcopen-concurrent").await;
    let sim = Sim::new(entry, &entry.config()).unwrap();
    let axes = sim.machine.axes();
    let targets: Vec<f64> = axes.iter().zip(&sim.control.set_pos).map(|(a, h)| towards_middle(a, *h)).collect();
    for axis in &axes[..2] {
        plc.axis_write(axis.id, &[("Power.Enable", Variant::Boolean(true))]).await;
    }
    plc.execute(axes[0].id, "MoveAbsolute", &[("Position", targets[0]), ("Velocity", 0.3 * axes[0].max_vel)]).await;
    plc.carried_out(0.1).await;
    plc.execute(axes[1].id, "MoveAbsolute", &[("Position", targets[1]), ("Velocity", 0.3 * axes[1].max_vel)]).await;
    plc.carried_out(0.05).await;
    assert!(
        plc.axis_flag(axes[0].id, "MoveAbsolute.Busy").await && plc.axis_flag(axes[1].id, "MoveAbsolute.Busy").await,
        "not both moving"
    );
    for axis in &axes[..2] {
        plc.until(axis.id, "MoveAbsolute.Done", 5.0).await;
    }
    plc.carried_out(0.3).await;
    for (axis, target) in axes[..2].iter().zip(&targets) {
        let at = plc.axis_number(axis.id, "ActualPosition").await;
        assert!((at - target).abs() < 2e-4, "{}: at {at} m, target {target} m", axis.id);
        assert!(!plc.axis_flag(axis.id, "MoveAbsolute.CommandAborted").await);
    }
}

/// Errors: a move on an axis that is not powered fails with ErrorID 1 and the axis stays where it is. Drives switched
/// off from outside put a powered axis into ErrorStop (ErrorID 7); MC_Reset leaves it and switches the drives on again.
#[tokio::test(flavor = "multi_thread")]
async fn plcopen_errors_and_reset() {
    let entry = MACHINES[0];
    let plc = connect(entry, "plcopen-errors").await;
    let sim = Sim::new(entry, &entry.config()).unwrap();
    let axis = &sim.machine.axes()[0];
    let id = axis.id;
    use sim_opcua::plcopen::{ERR_DRIVES_OFF, ERR_NOT_POWERED, ERR_RANGE};
    plc.execute(id, "MoveRelative", &[("Distance", 0.01)]).await;
    plc.carried_out(0.05).await;
    assert!(plc.axis_flag(id, "MoveRelative.Error").await && !plc.axis_flag(id, "MoveRelative.Busy").await);
    assert_eq!(plc.axis_read(id, "MoveRelative.ErrorID").await, Variant::UInt16(ERR_NOT_POWERED));
    plc.axis_write(id, &[("MoveRelative.Execute", Variant::Boolean(false)), ("Power.Enable", Variant::Boolean(true))])
        .await;
    plc.carried_out(0.05).await;
    assert!(!plc.axis_flag(id, "MoveRelative.Error").await, "the falling edge clears Error");
    plc.execute(id, "MoveAbsolute", &[("Position", axis.max + 0.1)]).await;
    plc.carried_out(0.05).await;
    assert_eq!(plc.axis_read(id, "MoveAbsolute.ErrorID").await, Variant::UInt16(ERR_RANGE));
    assert_eq!(plc.axis_read(id, "State").await, Variant::from("Standstill"), "a refused block is no axis error");

    plc.write(vec![("command.disable".into(), Variant::Boolean(true))]).await;
    plc.carried_out(0.05).await;
    assert_eq!(plc.axis_read(id, "State").await, Variant::from("ErrorStop"));
    assert_eq!(plc.axis_read(id, "ErrorID").await, Variant::UInt16(ERR_DRIVES_OFF));
    assert!(plc.axis_flag(id, "Power.Error").await && !plc.axis_flag(id, "Power.Status").await);
    plc.execute(id, "MoveRelative", &[("Distance", 0.01)]).await;
    plc.carried_out(0.05).await;
    assert!(plc.axis_flag(id, "MoveRelative.Error").await, "a move in ErrorStop");
    plc.execute(id, "Reset", &[]).await;
    plc.until(id, "Reset.Done", 1.0).await;
    plc.until(id, "Power.Status", 1.0).await;
    assert_eq!(plc.axis_read(id, "State").await, Variant::from("Standstill"));
    plc.execute(id, "MoveRelative", &[("Distance", 0.01)]).await;
    plc.until(id, "MoveRelative.Done", 2.0).await;
}

/// A crash (effects.crash: the machine with one axis into a wall it meets at x = 0.47; effects.drive_monitoring trips the
/// blocked drive, which stops on its fault reaction) puts the powered axis into ErrorStop with ErrorID 8, not 7.
/// MC_Reset switches the drives on again, they stay on, and the axis moves out of the wall.
#[tokio::test(flavor = "multi_thread")]
async fn plcopen_a_crash_is_reported_reset_and_left() {
    use sim_opcua::plcopen::ERR_CRASH;
    // The wall lies across the stroke of the machine with one axis, where its scene draws the carriage.
    let entry = *MACHINES.iter().find(|e| e.config().f64s("start.pose").unwrap().len() == 1).unwrap();
    let mut cfg = entry.config();
    cfg.set_text(r#"obstacles = [{ name = "wall", centre_m = [0.75, -0.03, 0.06], size_m = [0.1, 0.2, 0.2] }]"#)
        .unwrap();
    cfg.set_text("effects.crash = true").unwrap();
    cfg.set_text("effects.drive_monitoring = true").unwrap();
    let plc = connect_with(entry, &cfg, "plcopen-crash").await;
    let id = Sim::new(entry, &cfg).unwrap().machine.axes()[0].id;
    plc.axis_write(id, &[("Power.Enable", Variant::Boolean(true))]).await;
    plc.until(id, "Power.Status", 1.0).await;
    plc.execute(id, "MoveAbsolute", &[("Position", 0.9)]).await;
    plc.until(id, "Error", 5.0).await;
    assert_eq!(plc.axis_read(id, "ErrorID").await, Variant::UInt16(ERR_CRASH));
    plc.execute(id, "Reset", &[]).await;
    plc.until(id, "Reset.Done", 1.0).await;
    plc.until(id, "Power.Status", 1.0).await;
    plc.carried_out(0.2).await;
    assert_eq!(
        plc.axis_read(id, "State").await,
        Variant::from("Standstill"),
        "ErrorID {:?}",
        plc.axis_read(id, "ErrorID").await
    );
    plc.execute(id, "MoveAbsolute", &[("Position", 0.1)]).await;
    plc.until(id, "MoveAbsolute.Done", 5.0).await;
    plc.carried_out(0.3).await;
    let at = plc.axis_number(id, "ActualPosition").await;
    assert!((at - 0.1).abs() < 2e-4 && plc.axis_flag(id, "Power.Status").await, "at {at} m");
}

/// Execute acts on its rising edge only: writing true again while it is true does not start the block again; Done
/// stays while Execute is held and clears when it falls.
#[tokio::test(flavor = "multi_thread")]
async fn plcopen_execute_is_edge_triggered() {
    let entry = MACHINES[0];
    let plc = connect(entry, "plcopen-edge").await;
    let id = Sim::new(entry, &entry.config()).unwrap().machine.axes()[0].id;
    plc.axis_write(id, &[("Power.Enable", Variant::Boolean(true))]).await;
    plc.execute(id, "MoveRelative", &[("Distance", 0.02)]).await;
    plc.until(id, "MoveRelative.Done", 2.0).await;
    plc.carried_out(0.2).await;
    let at = plc.axis_number(id, "ActualPosition").await;
    plc.axis_write(id, &[("MoveRelative.Execute", Variant::Boolean(true))]).await;
    plc.carried_out(0.3).await;
    assert!(plc.axis_flag(id, "MoveRelative.Done").await && !plc.axis_flag(id, "MoveRelative.Busy").await);
    assert!((plc.axis_number(id, "ActualPosition").await - at).abs() < 1e-4, "true written again moved the axis");
    assert_eq!(
        plc.axis_read(id, "MoveRelative.Execute").await,
        Variant::Boolean(true),
        "Execute reads back what was written"
    );
    plc.axis_write(id, &[("MoveRelative.Execute", Variant::Boolean(false))]).await;
    plc.carried_out(0.05).await;
    assert!(!plc.axis_flag(id, "MoveRelative.Done").await);
    // Execute dropped while the move runs: the move goes on and Done is shown until the next rising edge.
    plc.axis_write(id, &[("MoveRelative.Execute", Variant::Boolean(true))]).await;
    plc.axis_write(id, &[("MoveRelative.Execute", Variant::Boolean(false))]).await;
    plc.until(id, "MoveRelative.Done", 2.0).await;
    plc.carried_out(0.2).await;
    assert!((plc.axis_number(id, "ActualPosition").await - at - 0.02).abs() < 2e-4);
    assert!(plc.axis_flag(id, "MoveRelative.Done").await);
}

/// The pacing's bookkeeping agrees with itself on any host (`pacing_adds_up`). On a host that keeps up (no tick late
/// by more than a cycle) nothing is lost and the real-time factor is 1.
fn pacing_adds_up(pacing: &sim_opcua::Pacing, dt: f64) {
    let (wall, sim, lost) = (pacing.wall_s, pacing.sim_s, pacing.lost_s);
    // What was due and not dropped is simulated, to the part of a step left over (and the one carried over a reset).
    assert!(
        lost >= 0.0 && (sim + lost - wall).abs() <= 2.0 * dt + 1e-9,
        "simulated {sim} s and lost {lost} s of {wall} s"
    );
    // A tick more than the cap late is an overrun (the cap is two cycles at least), so without one at most the step
    // carried over is dropped.
    if pacing.overruns == 0 {
        assert!(lost <= dt && (pacing.realtime_factor() - 1.0).abs() <= 3.0 * dt / wall, "{pacing:?}");
    }
    // The mean period is off the cycle by no more than the deviations' root mean square, whatever the host.
    let (mean, rms) = (pacing.period_s(), pacing.jitter_rms_s());
    assert!((mean - pacing.cycle_s).abs() <= rms + 1e-12 && rms <= pacing.jitter_max_s + 1e-12, "{pacing:?}");
}

/// The pacing variables: the nominal cycle, the measured period, jitter and real-time factor as the loop's bookkeeping
/// gives them, the steps as the simulated time, and a reset that starts the count anew. Asserted on the bookkeeping, not
/// on what the host's scheduler gave (a loaded host misses the cycle and the real-time factor; that is measured, not a
/// defect).
#[tokio::test(flavor = "multi_thread")]
async fn pacing_is_measured_and_can_be_reset() {
    let plc = connect(MACHINES[0], "pacing").await;
    let count = |v: &Variant| if let Variant::UInt64(n) = v { *n } else { panic!("{v:?}") };
    // A hundred ticks of the loop, however long they take.
    let start = std::time::Instant::now();
    while count(&plc.read(&["status.cycles".into()]).await[0]) < 100 {
        assert!(start.elapsed() < Duration::from_secs(60), "the loop did not tick 100 times in 60 s");
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
    let names: Vec<String> =
        ["cycle_s", "cycle_period_s", "jitter_max_s", "jitter_rms_s", "realtime_factor", "cycles", "steps"]
            .iter()
            .map(|n| format!("status.{n}"))
            .chain(["signal.time".to_string()])
            .collect();
    let read = plc.read(&names).await;
    let p: Vec<f64> = read[..5].iter().map(|v| if let Variant::Double(x) = v { *x } else { panic!("{v:?}") }).collect();
    assert_eq!(p[0], 0.01);
    assert!(
        p[2] >= p[3] && p[3] >= 0.0 && (p[1] - 0.01).abs() <= p[3] + 1e-12,
        "period {} s, jitter {:?}",
        p[1],
        &p[2..4]
    );
    assert!(p[4] > 0.0 && p[4] <= 1.0 + 1e-3, "real-time factor {}", p[4]);
    // The steps are the simulated time, read in the same tick.
    let dt = Sim::new(MACHINES[0], &MACHINES[0].config()).unwrap().dt;
    let Variant::Double(time) = read[7] else { panic!("{:?}", read[7]) };
    assert!((count(&read[6]) as f64 * dt - time).abs() < 1e-9, "{} steps at {time} s", count(&read[6]));
    pacing_adds_up(&plc._link.pacing.lock().unwrap().clone(), dt);
    // Reset: the count starts anew, seen once the loop has taken the write.
    let cycles = count(&read[5]);
    plc.write(vec![("command.reset_pacing".into(), Variant::Boolean(true))]).await;
    let start = std::time::Instant::now();
    while count(&plc.read(&["status.cycles".into()]).await[0]) >= cycles {
        assert!(start.elapsed() < Duration::from_secs(60), "no reset within 60 s");
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
}

/// A cycle longer than 0.1 s keeps real time: each tick runs the whole cycle's steps. Before the most a tick makes up for
/// was raised to two cycles, every tick of 0.25 s dropped 0.15 s (`lost_s` 60 % of the wall time); now nothing is lost
/// unless a tick comes later than 0.5 s, which a quarter of the run is allowed to on a loaded host.
#[tokio::test(flavor = "multi_thread")]
async fn a_long_cycle_keeps_real_time() {
    let entry = MACHINES[0];
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let link = serve_secured(
        entry,
        &entry.config(),
        &translations("en", entry),
        listener,
        &scratch("long-cycle-server"),
        Duration::from_millis(250),
        &Security::default(),
    )
    .await
    .unwrap();
    let start = std::time::Instant::now();
    while link.pacing.lock().unwrap().cycles < 6 {
        assert!(start.elapsed() < Duration::from_secs(60), "the loop did not tick 6 times in 60 s");
        tokio::time::sleep(Duration::from_millis(50)).await;
    }
    let pacing = link.pacing.lock().unwrap().clone();
    let dt = Sim::new(entry, &entry.config()).unwrap().dt;
    pacing_adds_up(&pacing, dt);
    assert!(pacing.lost_s <= 0.25 * pacing.wall_s, "lost {} s of {} s: {pacing:?}", pacing.lost_s, pacing.wall_s);
}

/// A fault written to `command.fault` as PART:KIND:SEVERITY is injected from that moment (the machine's fault report has it, which
/// the PLC sees as a change of the signals); one the machine refuses and a spec that does not read are shown in `status.refused` and
/// change nothing; the empty text a client may write first does nothing.
#[tokio::test(flavor = "multi_thread")]
async fn a_fault_written_by_the_plc_is_injected_and_a_refused_one_is_shown() {
    let entry = MACHINES[0];
    let plc = connect(entry, "fault-input").await;
    let table = sim_components::inject::fault_table(entry, &entry.config()).unwrap();
    let taken = table.iter().find(|r| r.refused.is_none()).unwrap();
    let refused_row = table.iter().find(|r| r.refused.is_some()).unwrap();
    let text = |spec: String| vec![("command.fault".to_string(), Variant::from(spec))];
    let refused = || async { plc.read(&["status.refused".to_string()]).await.remove(0) };
    assert!(plc.write(text(String::new())).await[0].is_good());
    plc.carried_out(0.1).await;
    assert_eq!(refused().await, Variant::from(""));
    for bad in ["nothing", "a:b:c:d", &format!("{}:{}", refused_row.part, refused_row.kind)] {
        assert!(plc.write(text(bad.to_string())).await[0].is_good());
        plc.carried_out(0.1).await;
        assert_ne!(refused().await, Variant::from(""), "{bad}");
    }
    assert!(plc.write(text(format!("{}:{}:0.5", taken.part, taken.kind))).await[0].is_good());
    plc.carried_out(0.1).await;
    assert_eq!(refused().await, Variant::from(""), "the fault the machine takes settles the refusal");
}

/// The same fault written again is the fault once: after five writes of one text, one fault is in force (not five). A later text
/// with severity 0 clears it, and a refused fault is not settled by an accepted `command.cycle` of `false` (a stop), which is
/// another kind of command.
#[tokio::test(flavor = "multi_thread")]
async fn a_fault_written_again_is_one_fault_a_zero_clears_it_and_a_refusal_is_its_own_kind() {
    let entry = MACHINES[0];
    let plc = connect(entry, "fault-again").await;
    let table = sim_components::inject::fault_table(entry, &entry.config()).unwrap();
    let taken = table.iter().find(|r| r.refused.is_none()).unwrap();
    let text = |spec: String| vec![("command.fault".to_string(), Variant::from(spec))];
    let active = || async { plc.numbers(&["signal.fault.active_count".to_string()]).await[0] };
    for _ in 0..5 {
        assert!(plc.write(text(format!("{}:{}:1", taken.part, taken.kind))).await[0].is_good());
        plc.carried_out(0.05).await;
    }
    assert_eq!(active().await, 1.0, "one fault, not one per write");
    let injections = || plc._link.injections.load(std::sync::atomic::Ordering::Relaxed);
    assert_eq!(injections(), 1, "the same text again is not injected again");
    assert!(plc.write(text(format!("{}:{}:0", taken.part, taken.kind))).await[0].is_good());
    plc.carried_out(0.05).await;
    assert_eq!(active().await, 0.0, "severity 0 clears it");
    assert_eq!(injections(), 2);
    let refused = || async { plc.read(&["status.refused".to_string()]).await.remove(0) };
    assert!(plc.write(text("nothing:here".into())).await[0].is_good());
    plc.carried_out(0.05).await;
    assert_ne!(refused().await, Variant::from(""));
    assert!(plc.write(vec![("command.cycle".to_string(), Variant::from(false))]).await[0].is_good());
    plc.carried_out(0.05).await;
    assert_ne!(refused().await, Variant::from(""), "a stop is not a fault: it does not settle the refusal");
}
