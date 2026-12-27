//! PLC link: the simulator as an OPC UA server. A PLC (or any client) sends targets and setpoints
//! and reads back every signal. The servo loops stay inside the simulator; OPC UA is far too slow
//! to close them.
//!
//! The variables are generated from the simulation's signal list, never written per machine:
//!
//! | node (string id in the simulator's namespace) | type    | access | meaning                                   |
//! | --------------------------------------------- | ------- | ------ | ----------------------------------------- |
//! | `signal.<signal id>`                          | Double  | read   | every signal of the simulation            |
//! | `command.target.<axis id>`                    | Double  | write  | target of the next point-to-point move    |
//! | `command.move`                                | Boolean | write  | true starts the move to the targets       |
//! | `command.setpoint.<axis id>`                  | Double  | write  | streamed position setpoint, interpolated  |
//! | `command.cycle`                               | Boolean | write  | true starts the cycle, false stops it     |
//! | `command.disable`                             | Boolean | write  | true switches the drives off (brakes on)  |
//! | `command.enable`                              | Boolean | write  | true switches the drives on again         |
//! | `command.stop_category`                       | Int32   | write  | 0, 1 or 2 stops the machine in that stop category (`Command::Halt`) |
//! | `command.path`                                | String  | write  | a path, in the text of a path file        |
//! | `command.fault`                               | String  | write  | `PART:KIND[:SEVERITY[:START_S]]`: a fault, injected from now on (`sim-cli faults` lists them); the same text again is not a second fault, and an injected fault replaces the injected one of its part and kind that started before it (severity 0 clears it), the config's own faults stay; a refusal shows in `status.refused` |
//! | `command.path_time_optimal`                   | Boolean | write  | plan the path as fast as the motors allow |
//! | `command.run_path`                            | Boolean | write  | true plans `command.path` and runs it     |
//! | `status.busy`                                 | Boolean | read   | a move, path or the cycle is under way, or a path is being planned |
//! | `status.planning`                             | Boolean | read   | a path is being planned, beside the loop  |
//! | `status.refused`                              | String  | read   | key of the last refused command, or empty |
//!
//! An axis the PLC does not write stays where it is: `command.target.<axis id>` reads the planned position
//! until it is written, and again after the move it was written for; `command.setpoint.<axis id>` reads the
//! setpoint the controller follows, which is the planned position whenever no setpoint is on its way. So a
//! write to one axis never carries an old value for the others.
//!
//! The path is planned from where the machine stands when `command.run_path` arrives, as
//! `Sim::plan_path` plans it (format: see `sim_components::path`). A path that cannot be read is refused with
//! `opcua-error-path-line`; one that cannot be planned or run with the key the planner or the controller gives.
//! A thread of its own plans it on a copy of the simulation, so the loop keeps its beat however long that takes
//! (`status.planning`). Until the path runs or is refused the machine counts as busy: a move, a setpoint, the cycle or
//! another path is refused with `error-busy`, and what switches the drives off or stops the machine drops the plan.
//!
//! `status.refused` keeps a refusal until a command of the same kind (move, setpoint, cycle start, ...) is
//! accepted. Accepted commands of another kind, such as a stream of setpoints, do not wipe it.
//!
//! Next to these, every axis has PLCopen motion function blocks as handshake variables (see `plcopen` and
//! docs/plc.md), in the folder `axis.<axis id>`:
//!
//! | node                                     | type    | access | meaning                                           |
//! | ---------------------------------------- | ------- | ------ | ------------------------------------------------- |
//! | `axis.<id>.Power.Enable`                 | Boolean | write  | MC_Power: true powers the axis                    |
//! | `axis.<id>.Power.Status`, `.Valid`       | Boolean | read   | drives on; on and without error                   |
//! | `axis.<id>.Power.Error`, `.ErrorID`      | Boolean, UInt16 | read | the axis error (ErrorStop), also unpowered |
//! | `axis.<id>.<FB>.Execute`                 | Boolean | write  | rising edge starts FB = Home, MoveAbsolute, MoveRelative, Stop, Reset, GearIn, GearOut, CamIn, CamOut |
//! | `axis.<id>.GearIn.Master`, `.CamIn.Master`, `.CamIn.Table` | String | write | the master's axis id; the client's cam table |
//! | `axis.<id>.GearIn.RatioNumerator`, ..., `.CamIn.CamTableID` | Double | write | inputs of GearIn and CamIn, taken on the rising edge |
//! | `axis.<id>.MoveAbsolute.Position`, `.Velocity`, `.Acceleration`, `.Deceleration`, `.Jerk` | Double | write | inputs, taken on the rising edge |
//! | `axis.<id>.MoveRelative.Distance`, ...   | Double  | write  | as for MoveAbsolute                               |
//! | `axis.<id>.Stop.Deceleration`            | Double  | write  | braking deceleration of MC_Stop                   |
//! | `axis.<id>.<FB>.Done`, `.Busy`, `.Active`, `.CommandAborted`, `.Error` | Boolean | read | outputs (`InGear`, `InSync` for GearIn, CamIn) |
//! | `axis.<id>.<FB>.ErrorID`                 | UInt16  | read   | why the block failed, 0 without error             |
//! | `axis.<id>.State`, `.StateID`            | String, Int32 | read | PLCopen state (Disabled 1, Standstill 2, ErrorStop 3, Stopping 4, Homing 5, DiscreteMotion 6, ContinuousMotion 7, SynchronizedMotion 8) |
//! | `axis.<id>.ActualPosition`, `.ActualVelocity` | Double | read | from the simulated axis                      |
//! | `axis.<id>.IsHomed`, `.Error`, `.ErrorID` | Boolean, Boolean, UInt16 | read | homed; the axis error (ErrorStop) |
//!
//! The loop's real-time pacing is measured from the wall-clock times of its ticks, since the start or the last
//! `command.reset_pacing`:
//!
//! | node                         | type    | access | meaning                                                   |
//! | ---------------------------- | ------- | ------ | --------------------------------------------------------- |
//! | `status.cycle_s`             | Double  | read   | the loop's nominal cycle                                  |
//! | `status.cycle_period_s`      | Double  | read   | mean measured time between ticks                          |
//! | `status.jitter_max_s`        | Double  | read   | largest deviation of a tick period from the cycle         |
//! | `status.jitter_rms_s`        | Double  | read   | root mean square of that deviation                        |
//! | `status.overruns`            | UInt64  | read   | ticks that came more than a whole cycle late              |
//! | `status.cycles`              | UInt64  | read   | ticks measured                                            |
//! | `status.realtime_factor`     | Double  | read   | simulated time over wall-clock time                       |
//! | `status.behind`              | Boolean | read   | the loop dropped simulated time in the last second: the machine runs in slow motion |
//! | `status.steps`               | UInt64  | read   | simulation steps since the start                          |
//! | `command.reset_pacing`       | Boolean | write  | true starts the measurement anew                          |
//!
//! The clients' cycle, from the arrival times of their Read and Write requests (`ClientTiming`), reset with the pacing:
//!
//! | node                                                   | type    | access | meaning                                |
//! | ------------------------------------------------------ | ------- | ------ | -------------------------------------- |
//! | `status.client_writes`, `status.client_reads`          | UInt64  | read   | intervals measured                     |
//! | `status.client_write_mean_s`, `status.client_read_mean_s` | Double | read  | mean interval                          |
//! | `status.client_write_std_s`, `status.client_read_std_s`   | Double | read  | standard deviation of the intervals    |
//! | `status.client_write_max_s`, `status.client_read_max_s`   | Double | read  | largest interval                       |
//!
//! The values' quality (`supervise`): where the loop has not ticked for `STALLED`, every value it publishes turns
//! `UncertainLastUsableValue` until it ticks again; where the simulation ended by itself, `BadDeviceFailure`, and after
//! `LAST_WORDS` the server ends (`Link::failure`).
//!
//! Endpoints, certificates and users: see `Security`. docs/plc.md has the IEC 61131-3 type of every node.

pub mod plcopen;

use opcua::crypto::SecurityPolicy;
use opcua::server::address_space::{AccessLevel, AddressSpace, NodeType, VariableBuilder};
use opcua::server::diagnostics::NamespaceMetadata;
use opcua::server::node_manager::memory::{
    InMemoryNodeManager, InMemoryNodeManagerBuilder, InMemoryNodeManagerImpl, InMemoryNodeManagerImplBuilder,
    SimpleNodeManagerBuilder, SimpleNodeManagerImpl,
};
use opcua::server::node_manager::{
    MonitoredItemRef, MonitoredItemUpdateRef, ParsedReadValueId, ParsedWriteValue, RequestContext, ServerContext,
    WriteNode,
};
use opcua::server::{ANONYMOUS_USER_TOKEN_ID, CreateMonitoredItem, ServerBuilder, ServerHandle, ServerUserToken};
use opcua::sync::RwLock;
use opcua::types::{
    AttributeId, DataEncoding, DataTypeId, DataValue, MessageSecurityMode, MonitoringMode, NodeId, NumericRange,
    ObjectId, ServerState, StatusCode, TimestampsToReturn, Variant,
};
use plcopen::{Axis, ERR_CRASH, ERR_DRIVES_OFF, ERR_REFUSED, FBS};
use sim_components::cam::Cam;
use sim_components::path::Piece;
use sim_components::{Command, Sim, Snapshot};
use sim_core::{Config, MachineEntry, Translations};
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::mpsc::{Receiver, Sender, TryRecvError, channel};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError, Weak};
use std::time::{Duration, Instant};
use tokio::net::TcpListener;
use tokio::task::{JoinError, JoinHandle};

pub const NAMESPACE: &str = "urn:kinematics-simulation";

/// (language code, translation file contents) for the link's own messages.
pub static I18N: &[(&str, &str)] = &[("en", include_str!("../i18n/en.ftl")), ("de", include_str!("../i18n/de.ftl"))];

/// A failure to start, as a translation key and a detail.
#[derive(Debug)]
pub struct LinkError(pub &'static str, pub String);

/// What a refusal was of: a kind of command, or a fault (which is no command, and settled only by an accepted fault).
#[derive(Clone, Copy, PartialEq)]
enum Refusal {
    Command(std::mem::Discriminant<Command>),
    Fault,
}

impl Refusal {
    fn of(command: &Command) -> Self {
        Self::Command(std::mem::discriminant(command))
    }
}

/// What a client wrote.
enum Input {
    Target(usize, f64),
    Move,
    Setpoint(usize, f64),
    Cycle(bool),
    Disable,
    Enable,
    Halt(sim_components::StopCategory),
    Path(String),
    /// `PART:KIND[:SEVERITY[:START_S]]`: a fault to inject from now on (`Sim::inject`).
    Fault(String),
    PathTimeOptimal(bool),
    RunPath,
    /// A PLCopen input of an axis: `Power.Enable`, `<FB>.Execute`, or a number such as `MoveAbsolute.Position`.
    AxisFlag(usize, String, bool),
    AxisNumber(usize, String, f64),
    /// A text input of an axis: a master's axis id or a cam table (`plcopen::TEXTS`).
    AxisText(usize, String, String),
    ResetPacing,
    /// `Link::run_trajectory`.
    Trajectory(Vec<(f64, Vec<f64>)>),
    /// The loop held up for that long, or without a time a panic in it: for the tests of `supervise`.
    #[cfg(test)]
    Fail(Option<Duration>),
}

/// So long without a tick of the loop, the values are marked as stale: longer than the ticks of a machine that is
/// simulated slower than real time (some 0.3 s).
const STALLED: Duration = Duration::from_secs(2);
/// So long the server still answers after the simulation has ended by itself, with Bad values, before it ends too: a
/// client that reads or is told once a second learns of it.
const LAST_WORDS: Duration = Duration::from_secs(5);
/// So long `status.behind` stays true after simulated time was dropped.
const BEHIND: Duration = Duration::from_secs(1);

/// The poses at times of a planned path, or the key of the refusal.
type Plan = Result<Vec<(f64, Vec<f64>)>, &'static str>;

/// A path being planned beside the loop; dropped, the plan is not wanted any more.
struct Planning {
    plan: Receiver<Plan>,
    _wanted: Arc<()>,
}

/// Plans `pieces` in a thread of its own, on a simulation of the same machine and config brought to where the running one
/// is (`Sim::plan_path` has it from there). A plan cannot be stopped half-way: one that is dropped is computed to its
/// end, and the next waits for it (`turn`), so that however often a PLC starts and stops one, a single thread computes.
/// Not a blocking task of tokio's: the runtime would wait for it at the end of the process.
fn plan_beside(
    entry: &'static MachineEntry,
    cfg: Config,
    at: Snapshot,
    (pieces, time_optimal): (Vec<Piece>, bool),
    turn: Arc<Mutex<()>>,
) -> Planning {
    let ((answer, plan), wanted) = (channel(), Arc::new(()));
    let still = Arc::downgrade(&wanted);
    // Where the thread cannot start or panics, `answer` is dropped, and the loop refuses the path.
    let _ = std::thread::Builder::new().name("plan".into()).spawn(move || {
        let _turn = locked(&turn);
        if still.strong_count() == 0 {
            return;
        }
        let planned = || {
            let mut sim = Sim::new(entry, &cfg).map_err(|e| e.key())?;
            sim.restore(&at).map_err(|e| e.key())?;
            sim.plan_path(&pieces, time_optimal).map_err(|e| e.key)
        };
        let _ = answer.send(planned());
    });
    Planning { plan, _wanted: wanted }
}

/// The loop's real-time pacing, measured from the wall-clock times of its ticks since the last reset.
#[derive(Debug, Clone, Default)]
pub struct Pacing {
    /// The nominal cycle.
    pub cycle_s: f64,
    pub cycles: u64,
    pub wall_s: f64,
    pub sim_s: f64,
    jitter_square_sum: f64,
    pub jitter_max_s: f64,
    /// Ticks that came more than a whole cycle late.
    pub overruns: u64,
    /// Wall-clock time the loop did not simulate: what a tick came later than the most it makes up for (`simulate`).
    /// `sim_s + lost_s` is `wall_s` to within a step on any host; `lost_s` is 0 on a host that keeps up.
    pub lost_s: f64,
}

impl Pacing {
    fn record(&mut self, period: f64, simulated: f64, lost: f64) {
        let jitter = period - self.cycle_s;
        self.cycles += 1;
        self.wall_s += period;
        self.sim_s += simulated;
        self.lost_s += lost;
        self.jitter_square_sum += jitter * jitter;
        self.jitter_max_s = self.jitter_max_s.max(jitter.abs());
        self.overruns += u64::from(period > 2.0 * self.cycle_s);
    }

    pub fn period_s(&self) -> f64 {
        self.wall_s / self.cycles.max(1) as f64
    }

    pub fn jitter_rms_s(&self) -> f64 {
        (self.jitter_square_sum / self.cycles.max(1) as f64).sqrt()
    }

    pub fn realtime_factor(&self) -> f64 {
        if self.wall_s > 0.0 { self.sim_s / self.wall_s } else { 0.0 }
    }
}

/// The time between consecutive requests of one kind (Read or Write) from the clients, since the last reset.
#[derive(Debug, Clone, Default)]
pub struct Intervals {
    /// Intervals measured: one fewer than the requests.
    pub count: u64,
    sum_s: f64,
    square_sum_s2: f64,
    pub max_s: f64,
    last: Option<Instant>,
}

impl Intervals {
    /// A request arrived at `at`.
    pub fn record(&mut self, at: Instant) {
        if let Some(last) = self.last.replace(at) {
            let interval = at.saturating_duration_since(last).as_secs_f64();
            self.count += 1;
            self.sum_s += interval;
            self.square_sum_s2 += interval * interval;
            self.max_s = self.max_s.max(interval);
        }
    }

    pub fn mean_s(&self) -> f64 {
        self.sum_s / self.count.max(1) as f64
    }

    /// Standard deviation of the intervals around their mean (of the population: divided by the count).
    pub fn std_s(&self) -> f64 {
        (self.square_sum_s2 / self.count.max(1) as f64 - self.mean_s().powi(2)).max(0.0).sqrt()
    }
}

/// How regularly the clients read and write the simulator's variables: a PLC that reads and writes once a task cycle
/// shows its cycle and jitter here. One Read or Write request counts once, however many variables it holds; reads of
/// other attributes than the value (browsing) and subscriptions do not count.
#[derive(Debug, Clone, Default)]
pub struct ClientTiming {
    /// The intervals of the open session with the most reads, and of the one with the most writes: each client's own cycle, not
    /// the requests of two clients mixed into one series, nor those of a client that has gone (closed, expired) or is
    /// silent (for 10 of its cycles, at least 1 s; its series goes on when it asks again).
    pub reads: Intervals,
    pub writes: Intervals,
    /// Per session id: the session (gone once the server dropped it, closed or expired), its reads and its writes.
    sessions: std::collections::HashMap<u32, (Open, Intervals, Intervals)>,
    /// The sessions left out of the published figures as silent, sorted: the figures are chosen again when it changes.
    quiet: Vec<u32>,
}

/// A session as the server holds it, not kept alive by being timed.
type Open = Weak<dyn std::any::Any + Send + Sync>;

impl ClientTiming {
    fn record(&mut self, context: &RequestContext, at: Instant, write: bool) {
        let before = self.sessions.len();
        // A client that crashed or lost its network leaves its session on the server until the session times out: one
        // silent for 10 of its own cycles (at least 1 s) is not published. Not the one asking now: its pause is an interval.
        let silent = |(_, reads, writes): &(Open, Intervals, Intervals)| {
            let last = reads.last.max(writes.last);
            let cycles = [reads, writes].into_iter().filter(|i| i.count > 0).map(Intervals::mean_s);
            let limit = (10.0 * cycles.fold(f64::INFINITY, f64::min)).max(1.0);
            last.is_some_and(|last| at.saturating_duration_since(last).as_secs_f64() > limit)
        };
        let asking = context.session_id;
        // A silent session keeps its series (a stalled PLC goes on with it); only the server dropping it deletes it.
        self.sessions.retain(|_, s| s.0.strong_count() > 0);
        let mut quiet: Vec<u32> =
            self.sessions.iter().filter(|(id, s)| **id != asking && silent(s)).map(|(id, _)| *id).collect();
        quiet.sort_unstable();
        if self.sessions.len() < before || quiet != self.quiet {
            let busiest = |of: fn(&(Open, Intervals, Intervals)) -> &Intervals| {
                let open = self.sessions.iter().filter(|(id, _)| !quiet.contains(id));
                open.map(|(_, s)| of(s)).max_by_key(|i| i.count).cloned().unwrap_or_default()
            };
            (self.reads, self.writes) = (busiest(|s| &s.1), busiest(|s| &s.2));
            self.quiet = quiet;
        }
        let session = Arc::downgrade(&context.session);
        let open: Open = session;
        let mine =
            self.sessions.entry(context.session_id).or_insert_with(|| (open, Default::default(), Default::default()));
        // Only a session that passes the one published takes its place: two clients on one cycle do not take turns.
        let (mine, published) = if write { (&mut mine.2, &mut self.writes) } else { (&mut mine.1, &mut self.reads) };
        mine.record(at);
        if mine.count > published.count {
            *published = mine.clone();
        }
    }
}

/// The simple in-memory node manager, with the arrival of every Read and Write request timed.
pub struct Timed {
    simple: SimpleNodeManagerImpl,
    clients: Arc<Mutex<ClientTiming>>,
    /// What a write to each writable variable does.
    writes: Mutex<HashMap<NodeId, WriteInput>>,
}

type WriteInput = Box<dyn Fn(DataValue) -> StatusCode + Send + Sync>;

impl Timed {
    fn on_write(&self, id: NodeId, input: impl Fn(DataValue) -> StatusCode + Send + Sync + 'static) {
        locked(&self.writes).insert(id, Box::new(input));
    }
}

#[async_trait::async_trait]
impl InMemoryNodeManagerImpl for Timed {
    async fn init(&self, address_space: &mut AddressSpace, context: ServerContext) {
        self.simple.init(address_space, context).await
    }

    fn name(&self) -> &str {
        self.simple.name()
    }

    fn namespaces(&self) -> Vec<NamespaceMetadata> {
        self.simple.namespaces()
    }

    async fn read_values(
        &self,
        context: &RequestContext,
        address_space: &RwLock<AddressSpace>,
        nodes: &[&ParsedReadValueId],
        max_age: f64,
        timestamps_to_return: TimestampsToReturn,
    ) -> Vec<DataValue> {
        let arrived = Instant::now();
        let values = self.simple.read_values(context, address_space, nodes, max_age, timestamps_to_return).await;
        // Counted once answered: a read of the measurement is not in its own answer.
        locked(&self.clients).record(context, arrived, false);
        values
    }

    async fn write(
        &self,
        context: &RequestContext,
        address_space: &RwLock<AddressSpace>,
        nodes_to_write: &mut [&mut WriteNode],
    ) -> Result<(), StatusCode> {
        // Before the write is carried out: `command.reset_pacing` clears what it is counted in.
        locked(&self.clients).record(context, Instant::now(), true);
        let mut space = address_space.write();
        let types = context.type_tree.read();
        let inputs = locked(&self.writes);
        for write in nodes_to_write {
            // Checked for the node and the user's rights with an empty value, which has no type: async-opcua (0.20) refuses
            // a number of another type than the variable's, so a PLC's REAL or INT. Each input checks the type (`number`).
            let asked = write.value();
            let probe = ParsedWriteValue {
                node_id: asked.node_id.clone(),
                attribute_id: asked.attribute_id,
                index_range: asked.index_range.clone(),
                value: Variant::Empty.into(),
            };
            let status = match (space.validate_node_write(context, &probe, &*types), inputs.get(&asked.node_id)) {
                (Err(refused), _) => refused,
                (Ok(_), Some(input)) if asked.attribute_id == AttributeId::Value => input(asked.value.clone()),
                _ => StatusCode::BadNotWritable,
            };
            write.set_status(status);
        }
        Ok(())
    }

    async fn create_value_monitored_items(
        &self,
        context: &RequestContext,
        address_space: &RwLock<AddressSpace>,
        items: &mut [&mut &mut CreateMonitoredItem],
    ) {
        self.simple.create_value_monitored_items(context, address_space, items).await
    }

    async fn set_monitoring_mode(&self, context: &RequestContext, mode: MonitoringMode, items: &[&MonitoredItemRef]) {
        self.simple.set_monitoring_mode(context, mode, items).await
    }

    async fn modify_monitored_items(&self, context: &RequestContext, items: &[&MonitoredItemUpdateRef]) {
        self.simple.modify_monitored_items(context, items).await
    }

    async fn delete_monitored_items(&self, context: &RequestContext, items: &[&MonitoredItemRef]) {
        self.simple.delete_monitored_items(context, items).await
    }
}

/// The guard of `mutex`, also after a thread panicked holding it: the values behind these locks are measurements, so
/// one panic must not make every later client request panic as well.
pub fn locked<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}

/// The secured endpoints, each offered with `Sign` and with `SignAndEncrypt`: every policy async-opcua has that OPC UA
/// does not deprecate (Basic128Rsa15 and Basic256 are, and are left out).
pub const POLICIES: [(&str, SecurityPolicy); 3] = [
    ("basic256sha256", SecurityPolicy::Basic256Sha256),
    ("aes128_sha256_rsaoaep", SecurityPolicy::Aes128Sha256RsaOaep),
    ("aes256_sha256_rsapss", SecurityPolicy::Aes256Sha256RsaPss),
];

/// How the server lets clients in. It offers at the same URL the security policy `None` and every policy of `POLICIES`
/// with `Sign` and with `SignAndEncrypt`. Its application instance certificate (self-signed, valid for 365 days) is
/// created in the pki folder on the first start: `own/cert.der` and `private/private.pem` (`certificate_days_left`,
/// `renew_certificate`).
#[derive(Debug, Clone, Default)]
pub struct Security {
    /// Accept every client certificate and store it in `<pki>/trusted` (for commissioning). Off, a client certificate
    /// that is not in `<pki>/trusted` is refused and stored in `<pki>/rejected`, to be moved to `trusted` by hand.
    pub trust_all: bool,
    /// The user name and password a client may log in with.
    pub user: Option<(String, String)>,
    /// User certificates (X.509 user tokens, `.der` or `.pem`): a client that signs with the private key of one of them
    /// logs in as that user, named after the file.
    pub user_certs: Vec<PathBuf>,
}

impl Security {
    /// Whether a client must log in. Then no client gets in anonymously and the endpoint without security is not
    /// offered, so that a password never travels in clear.
    pub fn logins(&self) -> bool {
        self.user.is_some() || !self.user_certs.is_empty()
    }
}

/// The server's application instance certificate in `pki_dir`, where async-opcua stores it.
fn own_certificate(pki_dir: &Path) -> PathBuf {
    pki_dir.join("own").join("cert.der")
}

/// Days until the server's certificate in `pki_dir` expires (negative once it has); `None` without one (the next start
/// creates it).
pub fn certificate_days_left(pki_dir: &Path) -> Option<f64> {
    let cert = opcua::crypto::CertificateStore::read_cert(&own_certificate(pki_dir)).ok()?;
    let end = cert.not_after().ok()?.timestamp() as f64;
    let now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).ok()?.as_secs_f64();
    Some((end - now) / 86_400.0)
}

/// The private key's folder `<pki>/private` with mode 0700 (made, or an existing one tightened) and the key in it
/// with 0600: async-opcua writes the key with the process's umask, which leaves it readable to other users. Called
/// before the server is built, so that the folder is closed before the key is written into it, and after it, when the
/// key exists. A key not there yet is no error.
fn protect_private_key(pki_dir: &Path) -> std::io::Result<()> {
    let private = pki_dir.join("private");
    std::fs::create_dir_all(&private)?;
    set_mode(&private, 0o700)?;
    match set_mode(&private.join("private.pem"), 0o600) {
        Err(e) if e.kind() != std::io::ErrorKind::NotFound => Err(e),
        _ => Ok(()),
    }
}

/// The unix permission bits of `path`.
#[cfg(unix)]
fn set_mode(path: &Path, mode: u32) -> std::io::Result<()> {
    use std::os::unix::fs::PermissionsExt;
    std::fs::set_permissions(path, std::fs::Permissions::from_mode(mode))
}

/// No unix modes elsewhere (Windows keeps the folder's access list): only whether `path` is there.
#[cfg(not(unix))]
fn set_mode(path: &Path, _mode: u32) -> std::io::Result<()> {
    std::fs::metadata(path).map(drop)
}

/// Sets the server's certificate and private key in `pki_dir` aside (`.old` beside them, replacing an older one), so
/// that the next start creates new ones, valid for 365 days. Clients that trusted the old certificate must trust the
/// new one. Nothing to do without one.
pub fn renew_certificate(pki_dir: &Path) -> std::io::Result<()> {
    for file in [own_certificate(pki_dir), pki_dir.join("private").join("private.pem")] {
        if file.exists() {
            let mut old = file.clone().into_os_string();
            old.push(".old");
            std::fs::rename(&file, old)?;
        }
    }
    Ok(())
}

/// The config of `--config FILE` (or else the machine's default) with every `--set path=value` on top, read as sim-cli
/// reads them; and the trajectory of `--trajectory FILE` (`sim_components::path::parse_trajectory`), to run at the start
/// (`Link::run_trajectory`).
pub fn configured(
    entry: &MachineEntry,
    config: Option<&Path>,
    sets: &[String],
    trajectory: Option<&Path>,
) -> Result<(Config, Option<Vec<(f64, Vec<f64>)>>), LinkError> {
    let read = |path: &Path| {
        sim_core::files::read_to_string(path)
            .map_err(|e| LinkError("opcua-error-file", format!("{}: {e}", path.display())))
    };
    let config_error = |e: sim_core::ConfigError| LinkError(e.key(), e.detail().into());
    let mut cfg = match config {
        Some(path) => {
            let text =
                sim_core::upgrade::read(sim_core::upgrade::Kind::Config, read(path)?, &path.display().to_string());
            sim_components::load_config(entry, &text).map_err(config_error)?
        }
        None => entry.config(),
    };
    for assignment in sets {
        sim_components::set_config_text(entry, &mut cfg, assignment).map_err(config_error)?;
    }
    let points = match trajectory {
        Some(path) => Some(
            sim_components::path::parse_trajectory(&read(path)?)
                .map_err(|line| LinkError("opcua-error-file", format!("{}: {line}", path.display())))?,
        ),
        None => None,
    };
    Ok((cfg, points))
}

pub struct Link {
    pub handle: ServerHandle,
    /// Index of the simulator's namespace on this server.
    pub namespace: u16,
    pub pacing: Arc<Mutex<Pacing>>,
    pub clients: Arc<Mutex<ClientTiming>>,
    /// How many `command.fault` texts the simulation was given to inject (`Sim::inject`, taken or refused): a repeat is not one.
    pub injections: Arc<AtomicUsize>,
    failure: Arc<Mutex<Option<String>>>,
    inputs: Sender<Input>,
}

impl Link {
    /// Why the simulation or the server ended by itself; `None` while they run and after a stop that was asked for.
    pub fn failure(&self) -> Option<String> {
        locked(&self.failure).clone()
    }

    /// Runs the poses at times `points` (`Command::Trajectory`) at the next tick; a refusal shows in `status.refused`.
    pub fn run_trajectory(&self, points: Vec<(f64, Vec<f64>)>) {
        let _ = self.inputs.send(Input::Trajectory(points));
    }
}

impl Drop for Link {
    fn drop(&mut self) {
        self.handle.cancel();
    }
}

/// A number a client wrote, of any IEC 61131-3 numeric type: LREAL, REAL, SINT, INT, DINT, LINT, USINT, UINT, UDINT,
/// ULINT. A 64-bit integer beyond 2^53 is refused: a double would not hold it exactly.
pub fn number(value: &DataValue) -> Option<f64> {
    // Compared as integers: 2^53 + 1 as a double is already 2^53.
    const EXACT: u64 = 1 << 53;
    match value.value.as_ref()? {
        Variant::Double(v) => Some(*v),
        Variant::Float(v) => Some(*v as f64),
        Variant::SByte(v) => Some(*v as f64),
        Variant::Byte(v) => Some(*v as f64),
        Variant::Int16(v) => Some(*v as f64),
        Variant::UInt16(v) => Some(*v as f64),
        Variant::Int32(v) => Some(*v as f64),
        Variant::UInt32(v) => Some(*v as f64),
        Variant::Int64(v) => (v.unsigned_abs() <= EXACT).then_some(*v as f64),
        Variant::UInt64(v) => (*v <= EXACT).then_some(*v as f64),
        _ => None,
    }
}

fn text(value: &DataValue) -> Option<String> {
    if let Some(Variant::String(s)) = &value.value { Some(s.as_ref().to_string()) } else { None }
}

fn flag(value: &DataValue) -> Option<bool> {
    if let Some(Variant::Boolean(on)) = value.value { Some(on) } else { None }
}

/// Starts the server on `listener` and the simulation behind it, in real time, in ticks of `cycle`.
/// `labels` names the variables for people browsing the server; `pki_dir` holds the server's keys. Clients
/// are let in as `security` says (`Security::default()`: anonymous, and only client certificates already trusted).
pub async fn serve_secured(
    entry: &'static MachineEntry,
    cfg: &Config,
    labels: &Translations,
    listener: TcpListener,
    pki_dir: &Path,
    cycle: Duration,
    security: &Security,
) -> Result<Link, LinkError> {
    let sim = Sim::new(entry, cfg).map_err(|e| LinkError(e.key(), e.detail().into()))?;
    // Worked out on first use, 0.6 s with two arms of four axes (0.63 to 0.76 s in the first path's tick): not in the loop.
    sim.planner().setpoint_slack();
    // The PLCopen axes stream one setpoint per setpoint interval, counted in simulation steps.
    let interval = cfg.f64("profile.setpoint_interval_s").map_err(|e| LinkError(e.key(), e.detail().into()))?;
    let stream_steps = ((interval / sim.dt).round() as u64).max(1);
    let mut plc: Vec<Axis> =
        sim.machine.axes().iter().zip(&sim.control.set_pos).map(|(info, home)| Axis::new(info, *home)).collect();
    // The machine's own electronic cam, for MC_CamIn's CamTableID 1: each slave's table through 1440 points of the
    // master's period with their slopes.
    if let Some(run) = sim.machine.cam() {
        let n = 1440;
        let mut at = vec![[0.0; 4]; plc.len()];
        let mut rows = vec![Vec::with_capacity(n + 1); plc.len()];
        for k in 0..=n {
            let m = run.period * k as f64 / n as f64;
            sim.machine.cam_at(m, &mut at);
            for (row, s) in rows.iter_mut().zip(&at) {
                row.push((m, s[0], Some(s[1])));
            }
        }
        for (axis, row) in plc.iter_mut().zip(&rows) {
            axis.own_cam = Cam::from_table(row).ok().map(|cam| (cam, run));
        }
    }
    let address = listener.local_addr().map_err(|e| LinkError("opcua-error-start", e.to_string()))?;
    let clients = Arc::new(Mutex::new(ClientTiming::default()));
    let timed = {
        let clients = clients.clone();
        move |context: ServerContext, space: &mut AddressSpace| Timed {
            simple: SimpleNodeManagerBuilder::new(
                NamespaceMetadata { namespace_uri: NAMESPACE.to_owned(), ..Default::default() },
                "simulator",
            )
            .build(context, space),
            clients,
            writes: Mutex::default(),
        }
    };
    let mut builder = ServerBuilder::new();
    let mut user_tokens: Vec<String> = Vec::new();
    if let Some((user, password)) = &security.user {
        builder = builder.add_user_token("user", ServerUserToken::user_pass(user.as_str(), password.as_str()));
        user_tokens.push("user".into());
    }
    for (i, path) in security.user_certs.iter().enumerate() {
        // Read here: async-opcua passes over a certificate it cannot read without a word, and nobody could log in.
        opcua::crypto::CertificateStore::read_cert(path)
            .map_err(|_| LinkError("opcua-error-user-cert", path.display().to_string()))?;
        let user = path.file_stem().map_or(String::new(), |s| s.to_string_lossy().into_owned());
        let id = format!("x509-{i}");
        builder = builder.add_user_token(id.clone(), ServerUserToken::x509(user, path));
        user_tokens.push(id);
    }
    if user_tokens.is_empty() {
        user_tokens.push(ANONYMOUS_USER_TOKEN_ID.into());
    }
    let user_tokens: Vec<&str> = user_tokens.iter().map(String::as_str).collect();
    // With a login, no endpoint without security: async-opcua takes a password sent in clear (an empty encryption
    // algorithm) even where the policy asks for it encrypted.
    if !security.logins() {
        builder =
            builder.add_endpoint("none", ("/", SecurityPolicy::None, MessageSecurityMode::None, &user_tokens[..]));
    }
    for (name, policy) in POLICIES {
        for (suffix, mode) in
            [("sign", MessageSecurityMode::Sign), ("sign_encrypt", MessageSecurityMode::SignAndEncrypt)]
        {
            builder = builder.add_endpoint(format!("{name}_{suffix}"), ("/", policy, mode, &user_tokens[..]));
        }
    }
    let protect = |e: std::io::Error| LinkError("opcua-error-start", e.to_string());
    protect_private_key(pki_dir).map_err(protect)?;
    // Where a person moves a client's certificate to: async-opcua makes these folders only with their first certificate.
    for folder in ["trusted", "rejected"] {
        std::fs::create_dir_all(pki_dir.join(folder)).map_err(protect)?;
    }
    let (server, handle) = builder
        .application_name("sim-opcua")
        // Not the namespace URI: the application URI becomes namespace 1, and the same URI twice
        // would make the variables' namespace index ambiguous.
        .application_uri(format!("{NAMESPACE}:server"))
        .product_uri(format!("{NAMESPACE}:server"))
        .create_sample_keypair(true)
        .pki_dir(pki_dir)
        .trust_client_certs(security.trust_all)
        // An IPv6 address in brackets, as it is in a URL: the endpoints are built from it as `opc.tcp://{host}:{port}`.
        .host(match address.ip() {
            std::net::IpAddr::V6(ip) => format!("[{ip}]"),
            ip => ip.to_string(),
        })
        .port(address.port())
        .discovery_urls(vec![format!("opc.tcp://{address}/")])
        .default_endpoint(if security.logins() { "basic256sha256_sign_encrypt" } else { "none" })
        .with_node_manager(InMemoryNodeManagerBuilder::new(timed))
        .build()
        .map_err(|e| LinkError("opcua-error-start", e.to_string()))?;
    protect_private_key(pki_dir).map_err(protect)?;
    let manager = handle
        .node_managers()
        .get_of_type::<InMemoryNodeManager<Timed>>()
        .ok_or(LinkError("opcua-error-start", String::new()))?;
    let namespace = handle.get_namespace_index(NAMESPACE).ok_or(LinkError("opcua-error-start", String::new()))?;
    let node = |name: String| NodeId::new(namespace, name);

    // The address space, generated from the signal list and the machine's axes.
    let signals = sim.signal_infos();
    let axes: Vec<&'static str> = sim.machine.axes().iter().map(|a| a.id).collect();
    let axis_keys: Vec<&'static str> = sim.machine.axes().iter().map(|a| a.key).collect();
    let (inputs, inbox) = channel::<Input>();
    // The variables the loop writes every tick, whose quality hangs on it: all a client cannot write but the nominal cycle.
    let mut live: Vec<NodeId> = Vec::new();
    {
        let mut space = manager.address_space().write();
        let folder = node("simulator".into());
        space.add_folder(&folder, "simulator", labels.tr(entry.key), &NodeId::from(ObjectId::ObjectsFolder));
        let mut add_to = |space: &mut opcua::server::address_space::AddressSpace,
                          parent: &NodeId,
                          id: &NodeId,
                          name: &str,
                          label: String,
                          kind: DataTypeId,
                          start: Variant,
                          writable: bool| {
            let variable = VariableBuilder::new(id, name, label).data_type(kind).value(start).organized_by(parent);
            let access = if writable {
                AccessLevel::CURRENT_READ | AccessLevel::CURRENT_WRITE
            } else {
                if name != "status.cycle_s" {
                    live.push(id.clone());
                }
                AccessLevel::CURRENT_READ
            };
            variable.access_level(access).user_access_level(access).insert(space);
        };
        for (i, axis) in plc.iter().enumerate() {
            let parent = node(format!("axis.{}", axes[i]));
            space.add_folder(
                &parent,
                format!("axis.{}", axes[i]).as_str(),
                format!("{} · {}", labels.tr(axis_keys[i]), labels.tr("opcua-plcopen-axis")),
                &folder,
            );
            for (name, start, writable) in axis.variables(true, (0.0, 0.0)) {
                let kind = match start {
                    Variant::Boolean(_) => DataTypeId::Boolean,
                    Variant::UInt16(_) => DataTypeId::UInt16,
                    Variant::Int32(_) => DataTypeId::Int32,
                    Variant::String(_) => DataTypeId::String,
                    _ => DataTypeId::Double,
                };
                let label = format!("{} · {name}", labels.tr(axis_keys[i]));
                add_to(
                    &mut space,
                    &parent,
                    &node(format!("axis.{}.{name}", axes[i])),
                    &name,
                    label,
                    kind,
                    start,
                    writable,
                );
            }
        }
        let mut add = |id: &NodeId, name: &str, label: String, kind: DataTypeId, start: Variant, writable: bool| {
            add_to(&mut space, &folder, id, name, label, kind, start, writable)
        };
        for signal in &signals {
            let label =
                format!("{} · {} [{}]", labels.tr(&signal.owner_key), labels.tr(&signal.quantity_key), signal.unit);
            add(&node(format!("signal.{}", signal.id)), &signal.id, label, DataTypeId::Double, 0.0.into(), false);
        }
        for (i, axis) in axes.iter().enumerate() {
            for (kind, key) in [("target", "opcua-target"), ("setpoint", "opcua-setpoint")] {
                let name = format!("command.{kind}.{axis}");
                let label = format!("{} · {}", labels.tr(axis_keys[i]), labels.tr(key));
                add(&node(name.clone()), &name, label, DataTypeId::Double, sim.control.set_pos[i].into(), true);
            }
        }
        for (name, key, kind, start, writable) in [
            ("command.move", "opcua-move", DataTypeId::Boolean, Variant::from(false), true),
            ("command.cycle", "opcua-cycle", DataTypeId::Boolean, Variant::from(false), true),
            ("command.disable", "opcua-disable", DataTypeId::Boolean, Variant::from(false), true),
            ("command.enable", "opcua-enable", DataTypeId::Boolean, Variant::from(false), true),
            ("command.stop_category", "opcua-stop-category", DataTypeId::Int32, Variant::from(-1i32), true),
            ("command.path", "opcua-path", DataTypeId::String, Variant::from(""), true),
            ("command.fault", "opcua-fault", DataTypeId::String, Variant::from(""), true),
            ("command.path_time_optimal", "opcua-path-time-optimal", DataTypeId::Boolean, Variant::from(false), true),
            ("command.run_path", "opcua-run-path", DataTypeId::Boolean, Variant::from(false), true),
            ("status.busy", "opcua-busy", DataTypeId::Boolean, Variant::from(false), false),
            ("status.planning", "opcua-planning", DataTypeId::Boolean, Variant::from(false), false),
            ("status.refused", "opcua-refused", DataTypeId::String, Variant::from(""), false),
            ("status.cycle_s", "opcua-cycle-s", DataTypeId::Double, Variant::from(cycle.as_secs_f64()), false),
            ("status.cycle_period_s", "opcua-cycle-period", DataTypeId::Double, Variant::from(0.0), false),
            ("status.jitter_max_s", "opcua-jitter-max", DataTypeId::Double, Variant::from(0.0), false),
            ("status.jitter_rms_s", "opcua-jitter-rms", DataTypeId::Double, Variant::from(0.0), false),
            ("status.overruns", "opcua-overruns", DataTypeId::UInt64, Variant::from(0u64), false),
            ("status.cycles", "opcua-cycles", DataTypeId::UInt64, Variant::from(0u64), false),
            ("status.realtime_factor", "opcua-realtime-factor", DataTypeId::Double, Variant::from(0.0), false),
            ("status.behind", "opcua-behind", DataTypeId::Boolean, Variant::from(false), false),
            ("status.steps", "opcua-steps", DataTypeId::UInt64, Variant::from(0u64), false),
            ("command.reset_pacing", "opcua-reset-pacing", DataTypeId::Boolean, Variant::from(false), true),
            ("status.client_writes", "opcua-client-writes", DataTypeId::UInt64, Variant::from(0u64), false),
            ("status.client_write_mean_s", "opcua-client-write-mean", DataTypeId::Double, Variant::from(0.0), false),
            ("status.client_write_std_s", "opcua-client-write-std", DataTypeId::Double, Variant::from(0.0), false),
            ("status.client_write_max_s", "opcua-client-write-max", DataTypeId::Double, Variant::from(0.0), false),
            ("status.client_reads", "opcua-client-reads", DataTypeId::UInt64, Variant::from(0u64), false),
            ("status.client_read_mean_s", "opcua-client-read-mean", DataTypeId::Double, Variant::from(0.0), false),
            ("status.client_read_std_s", "opcua-client-read-std", DataTypeId::Double, Variant::from(0.0), false),
            ("status.client_read_max_s", "opcua-client-read-max", DataTypeId::Double, Variant::from(0.0), false),
        ] {
            add(&node(name.into()), name, labels.tr(key).into(), kind, start, writable);
        }
    }
    // Writes arrive on the server's tasks; they are queued for the simulation loop.
    let on_write =
        |name: String, convert: fn(&DataValue, usize) -> Option<Input>, index: usize, inputs: Sender<Input>| {
            manager.inner().on_write(node(name), move |value| match convert(&value, index) {
                Some(input) => inputs.send(input).map_or(StatusCode::BadShutdown, |_| StatusCode::Good),
                None => StatusCode::BadTypeMismatch,
            });
        };
    // A trigger: true sends the input, false is a valid write that does nothing (a Boolean is accepted for every flag).
    let on_trigger = |name: &str, input: fn() -> Input| {
        let inputs = inputs.clone();
        manager.inner().on_write(node(name.into()), move |value| match flag(&value) {
            Some(true) => inputs.send(input()).map_or(StatusCode::BadShutdown, |_| StatusCode::Good),
            Some(false) => StatusCode::Good,
            None => StatusCode::BadTypeMismatch,
        });
    };
    for (i, axis) in axes.iter().enumerate() {
        on_write(format!("command.target.{axis}"), |v, i| Some(Input::Target(i, number(v)?)), i, inputs.clone());
        on_write(format!("command.setpoint.{axis}"), |v, i| Some(Input::Setpoint(i, number(v)?)), i, inputs.clone());
    }
    on_trigger("command.move", || Input::Move);
    on_write("command.cycle".into(), |v, _| Some(Input::Cycle(flag(v)?)), 0, inputs.clone());
    on_trigger("command.disable", || Input::Disable);
    on_trigger("command.enable", || Input::Enable);
    on_write(
        "command.stop_category".into(),
        |v, _| {
            let n = number(v).filter(|n| n.fract() == 0.0 && (0.0..=2.0).contains(n))?;
            sim_components::StopCategory::from_number(n as u8).map(Input::Halt)
        },
        0,
        inputs.clone(),
    );
    on_write("command.path".into(), |v, _| Some(Input::Path(text(v)?)), 0, inputs.clone());
    on_write("command.fault".into(), |v, _| Some(Input::Fault(text(v)?)), 0, inputs.clone());
    on_write("command.path_time_optimal".into(), |v, _| Some(Input::PathTimeOptimal(flag(v)?)), 0, inputs.clone());
    on_trigger("command.run_path", || Input::RunPath);
    // The client timing starts anew at once, in this write: the loop would count the writes that come before its tick.
    let (reset, timing) = (inputs.clone(), clients.clone());
    manager.inner().on_write(node("command.reset_pacing".into()), move |value| match flag(&value) {
        Some(on) => {
            if on {
                *locked(&timing) = ClientTiming::default();
                return reset.send(Input::ResetPacing).map_or(StatusCode::BadShutdown, |_| StatusCode::Good);
            }
            StatusCode::Good
        }
        None => StatusCode::BadTypeMismatch,
    });
    for (i, axis) in plc.iter().enumerate() {
        for (name, start, writable) in axis.variables(true, (0.0, 0.0)) {
            if !writable {
                continue;
            }
            let inputs = inputs.clone();
            let (is_flag, is_text) = (matches!(start, Variant::Boolean(_)), matches!(start, Variant::String(_)));
            manager.inner().on_write(node(format!("axis.{}.{name}", axes[i])), move |value| {
                let input = if is_flag {
                    flag(&value).map(|on| Input::AxisFlag(i, name.clone(), on))
                } else if is_text {
                    text(&value).map(|t| Input::AxisText(i, name.clone(), t))
                } else {
                    number(&value).map(|v| Input::AxisNumber(i, name.clone(), v))
                };
                match input {
                    Some(input) => inputs.send(input).map_or(StatusCode::BadShutdown, |_| StatusCode::Good),
                    None => StatusCode::BadTypeMismatch,
                }
            });
        }
    }

    let pacing = Arc::new(Mutex::new(Pacing { cycle_s: cycle.as_secs_f64(), ..Default::default() }));
    let injections = Arc::new(AtomicUsize::new(0));
    let beat = Arc::new(Mutex::new(Instant::now()));
    let failure = Arc::new(Mutex::new(None));
    let serving = tokio::spawn(server.run_with(listener));
    let simulation = SimLoop {
        sim,
        entry,
        cfg: cfg.clone(),
        inbox,
        handle: handle.clone(),
        namespace,
        axes,
        plc,
        stream_steps,
        interval,
        cycle,
        pacing: pacing.clone(),
        clients: clients.clone(),
        injections: injections.clone(),
        beat: beat.clone(),
    };
    // On a thread of its own, with the runtime's timer: a step that takes long, or a loop that is stuck, holds up none of
    // the runtime's workers, so neither the server's answers nor `supervise`.
    let simulation = tokio::task::spawn_blocking(|| tokio::runtime::Handle::current().block_on(simulate(simulation)));
    tokio::spawn(supervise(simulation, serving, handle.clone(), live, beat, failure.clone()));
    Ok(Link { handle, namespace, pacing, clients, injections, failure, inputs })
}

/// Watches the simulation and the server. The simulation ends by itself only by a defect (a panic): its last values must
/// not pass for the machine's. They turn `BadDeviceFailure` ("a failure in the data source that generates the value", OPC
/// UA Part 8), without a value; `LAST_WORDS` later the server ends, with why in `failure`, for the process to end with
/// an error. While the loop is stuck (no tick for `STALLED`) they are `UncertainLastUsableValue` ("whatever was
/// updating this value has stopped doing so"); the next tick writes them Good again.
async fn supervise(
    mut simulation: JoinHandle<()>,
    mut serving: JoinHandle<Result<(), String>>,
    handle: ServerHandle,
    live: Vec<NodeId>,
    beat: Arc<Mutex<Instant>>,
    failure: Arc<Mutex<Option<String>>>,
) {
    let panicked = |e: JoinError| match e.try_into_panic() {
        Ok(panic) => match panic.downcast::<String>() {
            Ok(text) => *text,
            Err(panic) => panic.downcast_ref::<&str>().map_or("panic".into(), |text| text.to_string()),
        },
        Err(e) => e.to_string(),
    };
    // Also where the runtime ends and drops this task: the loop's thread would go on.
    let _ends_the_loop = handle.token().clone().drop_guard();
    let mut stalled = false;
    let why = loop {
        tokio::select! {
            end = &mut simulation => break end.map_or_else(panicked, |()| "the simulation ended".into()),
            end = &mut serving => break match end {
                Ok(Ok(())) => "the server ended".into(),
                Ok(Err(e)) => e,
                Err(e) => panicked(e),
            },
            _ = tokio::time::sleep(STALLED / 10) => {
                let now = locked(&beat).elapsed() > STALLED;
                if now && !stalled {
                    mark(&handle, &live, StatusCode::UncertainLastUsableValue);
                }
                stalled = now;
            }
        }
    };
    if handle.token().is_cancelled() {
        return;
    }
    *locked(&failure) = Some(why);
    mark(&handle, &live, StatusCode::BadDeviceFailure);
    handle.set_server_state(ServerState::Failed);
    tokio::time::sleep(LAST_WORDS).await;
    handle.cancel();
}

/// Gives the variables `nodes` the quality `status`: an uncertain one with the value it had and its time, a bad one without.
fn mark(handle: &ServerHandle, nodes: &[NodeId], status: StatusCode) {
    let Some(manager) = handle.node_managers().get_of_type::<InMemoryNodeManager<Timed>>() else { return };
    let last = |space: &AddressSpace, id: &NodeId| match space.find(id) {
        Some(NodeType::Variable(v)) if !status.is_bad() => {
            v.value(TimestampsToReturn::Both, &NumericRange::None, &DataEncoding::Binary, 0.0)
        }
        // An empty value: async-opcua gives the status of a variable without any value as Good.
        _ => Variant::Empty.into(),
    };
    let values: Vec<DataValue> = {
        let space = manager.address_space().read();
        nodes.iter().map(|id| DataValue { status: Some(status), ..last(&space, id) }).collect()
    };
    let _ = manager.set_values(handle.subscriptions(), nodes.iter().zip(values).map(|(id, v)| (id, None, v)));
}

struct SimLoop {
    sim: Sim,
    /// What the faults are injected into: the machine and the config the simulation runs on.
    entry: &'static MachineEntry,
    cfg: Config,
    inbox: Receiver<Input>,
    handle: ServerHandle,
    namespace: u16,
    axes: Vec<&'static str>,
    plc: Vec<Axis>,
    /// Simulation steps per setpoint interval, and the interval in seconds.
    stream_steps: u64,
    interval: f64,
    cycle: Duration,
    pacing: Arc<Mutex<Pacing>>,
    clients: Arc<Mutex<ClientTiming>>,
    injections: Arc<AtomicUsize>,
    /// When the loop last ticked (`supervise`).
    beat: Arc<Mutex<Instant>>,
}

impl SimLoop {
    /// One setpoint interval of the PLCopen axes: each runs its profile, and the positions of those that moved go to
    /// the controller as one setpoint. A setpoint the controller refuses is an axis error for each of them.
    fn stream(&mut self) -> Option<&'static str> {
        let setpoint = self.sim.control.external_setpoint().to_vec();
        let moving: Vec<bool> = self.plc.iter().map(Axis::moving).collect();
        plcopen::advance_all(&mut self.plc, self.interval, &setpoint);
        // Drives that went off in this tick (a trip, a crash), or that stop on their fault reaction until they are off,
        // are the axes' error, ErrorID 7 or 8 once off, not the setpoint the stopping controller refuses.
        if !moving.contains(&true) || !self.sim.control.enabled() || self.sim.control.reacting() {
            return None;
        }
        let err = self.sim.command(Command::Setpoint(self.plc.iter().map(|a| a.pos).collect())).err()?;
        for (axis, _) in self.plc.iter_mut().zip(&moving).filter(|(_, m)| **m) {
            axis.fault(ERR_REFUSED);
        }
        Some(err.key)
    }
}

/// Steps the simulation in real time and publishes every signal once a cycle (a hundred times a second by default).
async fn simulate(mut s: SimLoop) {
    let Some(manager) = s.handle.node_managers().get_of_type::<InMemoryNodeManager<Timed>>() else { return };
    let namespace = s.namespace;
    let node = |name: String| NodeId::new(namespace, name);
    let signal_nodes: Vec<NodeId> = s.sim.signal_infos().iter().map(|i| node(format!("signal.{}", i.id))).collect();
    let (mut target, mut setpoint) = (s.sim.control.set_pos.clone(), s.sim.control.set_pos.clone());
    // Targets the PLC has written for the move to come.
    let mut target_written = vec![false; target.len()];
    // The last refusal: the kind of command and why.
    let mut refused: Option<(Refusal, &'static str)> = None;
    // The last `command.fault` text taken up, refused or not: the same text again is not a second fault (a PLC writes all its
    // variables every cycle).
    let mut last_fault = String::new();
    // The path the PLC has written, and whether to plan it as fast as the motors allow.
    let (mut path, mut time_optimal) = (String::new(), false);
    let mut sample = Vec::new();
    let actual: Vec<(Option<usize>, Option<usize>)> = s
        .axes
        .iter()
        .map(|id| {
            (s.sim.signal_index(&format!("axis.{id}.position")), s.sim.signal_index(&format!("axis.{id}.velocity")))
        })
        .collect();
    let axis_nodes: Vec<Vec<NodeId>> = s
        .plc
        .iter()
        .zip(&s.axes)
        .map(|(axis, id)| {
            axis.variables(true, (0.0, 0.0)).into_iter().map(|(name, _, _)| node(format!("axis.{id}.{name}"))).collect()
        })
        .collect();
    // The names of the variables published every tick, built once.
    let target_nodes: Vec<NodeId> = s.axes.iter().map(|axis| node(format!("command.target.{axis}"))).collect();
    let setpoint_nodes: Vec<NodeId> = s.axes.iter().map(|axis| node(format!("command.setpoint.{axis}"))).collect();
    let [path_node, time_optimal_node, busy_node, planning_node, refused_node, behind_node] = [
        "command.path",
        "command.path_time_optimal",
        "status.busy",
        "status.planning",
        "status.refused",
        "status.behind",
    ]
    .map(|n| node(n.into()));
    let pacing_nodes = [
        "status.cycle_period_s",
        "status.jitter_max_s",
        "status.jitter_rms_s",
        "status.overruns",
        "status.cycles",
        "status.realtime_factor",
        "status.steps",
    ]
    .map(|n| node(n.into()));
    let client_nodes = [
        "status.client_writes",
        "status.client_write_mean_s",
        "status.client_write_std_s",
        "status.client_write_max_s",
        "status.client_reads",
        "status.client_read_mean_s",
        "status.client_read_std_s",
        "status.client_read_max_s",
    ]
    .map(|n| node(n.into()));
    // The axes whose text inputs (master, cam table) a client wrote: published once, not every tick.
    let mut texts_changed = vec![false; s.plc.len()];
    // Whether a PLCopen axis was powered at the last tick: switched off all together, the drives go off.
    let mut was_powered = false;
    // The path being planned beside the loop (`plan_beside`), and whose turn it is to compute one.
    let (mut planning, turn) = (None::<Planning>, Arc::new(Mutex::new(())));
    let trajectory = Refusal::of(&Command::Trajectory(Vec::new()));
    // When simulated time was last dropped.
    let mut dropped: Option<Instant> = None;
    let mut last = Instant::now();
    let mut next = last;
    let mut owed = 0.0;
    while !s.handle.token().is_cancelled() {
        // Ticks on a fixed grid of deadlines, so that the mean period is the cycle. A tick more than a cycle late is not
        // made up for with a burst of ticks: the steps owed are counted from the wall clock anyway. (A dedicated thread
        // with `std::thread::sleep` was tried: on a loaded Windows host it came late more often than the runtime's timer.)
        next += s.cycle;
        let now = Instant::now();
        if next > now {
            tokio::select! {
                biased;
                () = s.handle.token().cancelled() => break,
                () = tokio::time::sleep(next - now) => {}
            }
        } else if now - next > s.cycle {
            // Behind (a machine the simulator runs slower than real time, such as a six-legged platform, or a loaded host).
            next = now;
        }
        // In the order they arrived, after the path that was being planned; `None` is a path to run, planned when its
        // turn comes.
        let (mut commands, mut planned) = (Vec::new(), false);
        let answer = planning.as_ref().map(|p| p.plan.try_recv());
        if let Some(plan) = answer.filter(|a| !matches!(a, Err(TryRecvError::Empty))) {
            planning = None;
            match plan.unwrap_or(Err("opcua-error-planning")) {
                Ok(points) => {
                    planned = true;
                    commands.push(Some(Command::Trajectory(points)));
                }
                Err(key) => refused = Some((trajectory, key)),
            }
        }
        let mut new_setpoint = false;
        // Not in the middle of a client's write, which holds this lock until all its values are queued (`Timed::write`): a tick
        // between `command.run_path` and `command.path` ran the path from before.
        let inputs: Vec<Input> = {
            let _no_write = locked(&manager.inner().writes);
            s.inbox.try_iter().collect()
        };
        for input in inputs {
            match input {
                Input::Target(i, v) => (target[i], target_written[i]) = (v, true),
                Input::Setpoint(i, v) => {
                    setpoint[i] = v;
                    new_setpoint = true;
                }
                Input::Move => {
                    commands.push(Some(Command::MoveTo(target.clone())));
                    target_written.fill(false);
                }
                Input::Cycle(on) => commands.push(Some(if on { Command::StartCycle } else { Command::Stop })),
                Input::Disable => commands.push(Some(Command::Disable)),
                Input::Enable => commands.push(Some(Command::Enable)),
                Input::Halt(category) => commands.push(Some(Command::Halt(category))),
                Input::Path(text) => path = text,
                Input::Fault(spec) if spec.is_empty() || spec == last_fault => {}
                Input::Fault(spec) => {
                    // Refused (not a fault of this machine, an effect off, a value missing): shown in `status.refused`, nothing changed.
                    s.injections.fetch_add(1, Ordering::Relaxed);
                    match s.sim.inject(s.entry, &mut s.cfg, &spec) {
                        Ok(()) if refused.is_some_and(|(k, _)| k == Refusal::Fault) => refused = None,
                        Ok(()) => {}
                        Err(e) => refused = Some((Refusal::Fault, e.key())),
                    }
                    last_fault = spec;
                }
                Input::PathTimeOptimal(on) => time_optimal = on,
                Input::RunPath => commands.push(None),
                Input::AxisFlag(i, name, on) if name == "Power.Enable" => s.plc[i].power(on),
                Input::AxisFlag(i, name, on) => {
                    if let Some(k) = FBS.iter().position(|fb| name.strip_suffix(".Execute") == Some(*fb)) {
                        let setpoint = s.sim.control.external_setpoint()[i];
                        let busy = s.sim.control.busy() || planning.is_some();
                        plcopen::execute_in(&mut s.plc, i, k, on, setpoint, busy);
                    }
                }
                Input::AxisNumber(i, name, v) => _ = s.plc[i].set_param(&name, v),
                Input::AxisText(i, name, t) => {
                    _ = s.plc[i].set_text(&name, t);
                    texts_changed[i] = true;
                }
                Input::ResetPacing => {
                    let mut pacing = locked(&s.pacing);
                    *pacing = Pacing { cycle_s: pacing.cycle_s, ..Default::default() };
                }
                Input::Trajectory(points) => commands.push(Some(Command::Trajectory(points))),
                #[cfg(test)]
                Input::Fail(None) => panic!("a panic in the loop"),
                #[cfg(test)]
                Input::Fail(Some(time)) => std::thread::sleep(time),
            }
        }
        // The controller's drives are on while a PLCopen axis is powered and not in ErrorStop (also after MC_Reset),
        // and go off when the last axis is switched off. Without PLCopen axes they are left to the commands above.
        let powered = s.plc.iter().any(|a| a.enable);
        if s.plc.iter().any(|a| a.enable && a.error_id == 0) && !s.sim.control.enabled() {
            commands.push(Some(Command::Enable));
        } else if was_powered && !powered {
            commands.push(Some(Command::Disable));
        }
        was_powered = powered;
        // Axes written together arrive together: one setpoint command per tick.
        if new_setpoint {
            commands.push(Some(Command::Setpoint(setpoint.clone())));
        }
        for command in commands {
            // The path planned till now comes first: it settled an older refusal when it was asked for, and one that came
            // while it was planned is another command's.
            let planned = std::mem::take(&mut planned);
            // The path written last, also later in the same write, planned from where the commands before
            // left the machine; refused like the trajectory it would become.
            let command = match command {
                Some(command) => command,
                None => match sim_components::path::parse(&path) {
                    Err(_) => {
                        refused = Some((trajectory, "opcua-error-path-line"));
                        continue;
                    }
                    // A machine under way refuses the path whatever its plan: not after planning it.
                    Ok(_) if planning.is_some() || s.sim.control.busy() || s.plc.iter().any(Axis::moving) => {
                        refused = Some((trajectory, "error-busy"));
                        continue;
                    }
                    Ok(pieces) => {
                        let path = (pieces, time_optimal);
                        refused = refused.filter(|(kind, _)| *kind != trajectory);
                        planning = Some(plan_beside(s.entry, s.cfg.clone(), s.sim.snapshot(), path, turn.clone()));
                        continue;
                    }
                },
            };
            let kind = Refusal::of(&command);
            // While a path is planned the machine stands where the plan starts: what would move it is refused, as while
            // the path runs, and what stops it drops the plan (a stop of the cycle stops no path).
            if planning.is_some() {
                match command {
                    Command::Disable | Command::Halt(_) => planning = None,
                    Command::Enable | Command::Stop => {}
                    _ => {
                        refused = Some((kind, "error-busy"));
                        continue;
                    }
                }
            }
            match s.sim.command(command) {
                Err(e) => refused = Some((kind, e.key)),
                // Only a command of the same kind settles a refusal: a refused move stays to be read while
                // setpoints stream on.
                Ok(()) if !planned && refused.is_some_and(|(refused_kind, _)| refused_kind == kind) => refused = None,
                Ok(()) => {}
            }
        }
        // The wall clock only decides how many steps are due. A slow host falls behind instead of
        // piling up work; only lag beyond two cycles counts as falling behind, so that long cycles keep real time.
        let now = Instant::now();
        let period = (now - last).as_secs_f64();
        let due = owed + period;
        owed = f64::min(due, f64::max(0.1, 2.0 * s.cycle.as_secs_f64()));
        let lost = due - owed;
        if lost > 0.0 {
            dropped = Some(now);
        }
        last = now;
        let steps_before = s.sim.step;
        while owed >= s.sim.dt {
            if s.sim.step.is_multiple_of(s.stream_steps)
                && let Some(key) = s.stream()
            {
                refused = Some((Refusal::of(&Command::Setpoint(Vec::new())), key));
            }
            s.sim.step();
            owed -= s.sim.dt;
        }
        locked(&s.pacing).record(period, (s.sim.step - steps_before) as f64 * s.sim.dt, lost);
        // Drives switched off by `command.disable`, a trip or a crash: an error for every powered axis.
        if !s.sim.control.enabled() {
            for axis in s.plc.iter_mut().filter(|a| a.enable && a.error_id == 0) {
                axis.fault(if s.sim.crashed { ERR_CRASH } else { ERR_DRIVES_OFF });
            }
        }

        // The mirrors follow the controller where the PLC has not written: after a move the axes stand
        // elsewhere, and a write to one axis would send the others back to a value from before it.
        for (i, planned) in s.sim.control.planned_pos().iter().enumerate() {
            if !target_written[i] {
                target[i] = *planned;
            }
        }
        setpoint.copy_from_slice(s.sim.control.external_setpoint());

        s.sim.sample(&mut sample);
        let mut values: Vec<(NodeId, DataValue)> =
            signal_nodes.iter().cloned().zip(sample.iter().map(|v| DataValue::new_now(*v))).collect();
        for i in 0..s.axes.len() {
            values.push((target_nodes[i].clone(), DataValue::new_now(target[i])));
            values.push((setpoint_nodes[i].clone(), DataValue::new_now(setpoint[i])));
        }
        values.push((path_node.clone(), DataValue::new_now(path.as_str())));
        values.push((time_optimal_node.clone(), DataValue::new_now(time_optimal)));
        values.push((busy_node.clone(), DataValue::new_now(s.sim.control.busy() || planning.is_some())));
        values.push((planning_node.clone(), DataValue::new_now(planning.is_some())));
        values.push((behind_node.clone(), DataValue::new_now(dropped.is_some_and(|at| at.elapsed() < BEHIND))));
        values.push((refused_node.clone(), DataValue::new_now(refused.map_or("", |(_, key)| key))));
        let pacing = locked(&s.pacing).clone();
        for (name, value) in pacing_nodes.iter().zip([
            Variant::from(pacing.period_s()),
            pacing.jitter_max_s.into(),
            pacing.jitter_rms_s().into(),
            pacing.overruns.into(),
            pacing.cycles.into(),
            pacing.realtime_factor().into(),
            s.sim.step.into(),
        ]) {
            values.push((name.clone(), DataValue::new_now(value)));
        }
        let clients = locked(&s.clients).clone();
        for (name, value) in client_nodes.iter().zip([
            Variant::from(clients.writes.count),
            clients.writes.mean_s().into(),
            clients.writes.std_s().into(),
            clients.writes.max_s.into(),
            clients.reads.count.into(),
            clients.reads.mean_s().into(),
            clients.reads.std_s().into(),
            clients.reads.max_s.into(),
        ]) {
            values.push((name.clone(), DataValue::new_now(value)));
        }
        let drives_on = s.sim.control.enabled();
        for (((axis, nodes), (position, velocity)), changed) in
            s.plc.iter().zip(&axis_nodes).zip(&actual).zip(texts_changed.iter_mut())
        {
            let at = |index: &Option<usize>| index.map_or(f64::NAN, |k| sample[k]);
            // The text inputs only after a client wrote one: a cam table is long.
            for (id, (_, value, _)) in
                nodes.iter().zip(axis.variables_with(drives_on, (at(position), at(velocity)), *changed))
            {
                if !matches!(value, Variant::Empty) {
                    values.push((id.clone(), DataValue::new_now(value)));
                }
            }
            *changed = false;
        }
        let _ =
            manager.set_values(s.handle.subscriptions(), values.iter().map(|(id, value)| (id, None, value.clone())));
        *locked(&s.beat) = Instant::now();
    }
}

#[cfg(test)]
mod tests {
    use super::Intervals;
    use std::time::{Duration, Instant};

    /// Requests at intervals of 10, 10, 10 and 30 ms: four intervals, mean (30 + 30) / 4 = 15 ms, largest 30 ms;
    /// deviations −5, −5, −5 and +15 ms, so the standard deviation is √((3 · 25 + 225) / 4) = √75 = 8.660 ms. The
    /// first request starts the series and is no interval itself.
    #[test]
    fn intervals_give_count_mean_standard_deviation_and_largest() {
        let mut intervals = Intervals::default();
        let mut at = Instant::now();
        intervals.record(at);
        assert_eq!((intervals.count, intervals.mean_s(), intervals.std_s()), (0, 0.0, 0.0));
        for ms in [10, 10, 10, 30] {
            at += Duration::from_millis(ms);
            intervals.record(at);
        }
        assert_eq!(intervals.count, 4);
        assert!((intervals.mean_s() - 0.015).abs() < 1e-12, "{}", intervals.mean_s());
        assert!((intervals.max_s - 0.030).abs() < 1e-12, "{}", intervals.max_s);
        assert!((intervals.std_s() - 75f64.sqrt() * 1e-3).abs() < 1e-9, "{}", intervals.std_s());
    }

    /// Before the server is built the key's folder is made with no key in it (no error); once the key is there, a
    /// second call closes it. On unix the folder ends up 0700 and the key 0600 from the umask's 0755 and 0644.
    #[test]
    fn the_private_key_and_its_folder_are_closed_to_others() {
        let pki = std::env::temp_dir().join(format!("sim-opcua-key-modes-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&pki);
        super::protect_private_key(&pki).unwrap();
        let (private, key) = (pki.join("private"), pki.join("private").join("private.pem"));
        assert!(private.is_dir());
        std::fs::write(&key, "key").unwrap();
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let mode = |p: &std::path::Path| std::fs::metadata(p).unwrap().permissions().mode() & 0o777;
            std::fs::set_permissions(&private, std::fs::Permissions::from_mode(0o755)).unwrap();
            std::fs::set_permissions(&key, std::fs::Permissions::from_mode(0o644)).unwrap();
            super::protect_private_key(&pki).unwrap();
            assert_eq!((mode(&private), mode(&key)), (0o700, 0o600));
        }
        super::protect_private_key(&pki).unwrap();
        std::fs::remove_dir_all(&pki).unwrap();
    }

    /// The first machine's link on a free port, with its values as a client reads them (`read`).
    async fn link(name: &str) -> super::Link {
        let entry = sim_machines::MACHINES[0];
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let pki = std::env::temp_dir().join(format!("sim-opcua-{name}-{}", std::process::id()));
        let labels = sim_machines::translations("en", entry);
        let (cfg, cycle) = (entry.config(), Duration::from_millis(10));
        super::serve_secured(entry, &cfg, &labels, listener, &pki, cycle, &Default::default()).await.unwrap()
    }

    fn read(link: &super::Link, name: &str) -> opcua::types::DataValue {
        use super::*;
        let manager = link.handle.node_managers().get_of_type::<InMemoryNodeManager<Timed>>().unwrap();
        let space = manager.address_space().read();
        let Some(NodeType::Variable(v)) = space.find(&NodeId::new(link.namespace, name.to_string())) else {
            panic!("no {name}")
        };
        v.value(TimestampsToReturn::Both, &NumericRange::None, &DataEncoding::Binary, 0.0)
    }

    /// Waits until `done`, for a minute at most.
    async fn until(what: &str, done: impl Fn() -> bool) {
        let start = Instant::now();
        while !done() {
            assert!(start.elapsed() < Duration::from_secs(60), "not within a minute: {what}");
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    }

    /// A panic in the loop: its values turn Bad and carry no value any more, the nominal cycle and what a client writes
    /// stay, and the server ends by itself and says why. With the simulation's handle dropped the last values stood
    /// there as Good for ever.
    #[tokio::test(flavor = "multi_thread")]
    async fn a_simulation_that_ends_turns_its_values_bad_and_ends_the_server() {
        use opcua::types::{StatusCode, Variant};
        let link = link("panic").await;
        until("ticking", || read(&link, "signal.time").value.is_some_and(|t| t != Variant::Double(0.0))).await;
        assert!(link.failure().is_none());
        link.inputs.send(super::Input::Fail(None)).unwrap();
        until("bad", || read(&link, "signal.time").status == Some(StatusCode::BadDeviceFailure)).await;
        assert!(!link.handle.token().is_cancelled(), "ended before a client could see it");
        for name in ["signal.time", "status.busy", "status.cycles"] {
            let now = read(&link, name);
            assert_eq!((now.status, now.value), (Some(StatusCode::BadDeviceFailure), Some(Variant::Empty)), "{name}");
        }
        assert!(read(&link, "status.cycle_s").status.is_none_or(|s| s.is_good()));
        assert_eq!(link.failure().as_deref(), Some("a panic in the loop"));
        until("ended", || link.handle.token().is_cancelled()).await;
    }

    /// The loop held up for longer than `STALLED`: its values turn uncertain and keep the last one; the next tick makes
    /// them Good again, and the time dropped (all but the 0.1 s it makes up for) shows in `status.behind` for a second.
    #[tokio::test(flavor = "multi_thread")]
    async fn a_loop_that_stands_still_marks_its_values_until_it_goes_on() {
        use opcua::types::{StatusCode, Variant};
        let link = link("stall").await;
        until("ticking", || read(&link, "signal.time").value.is_some_and(|t| t != Variant::Double(0.0))).await;
        link.inputs.send(super::Input::Fail(Some(super::STALLED + Duration::from_secs(2)))).unwrap();
        let uncertain = Some(StatusCode::UncertainLastUsableValue);
        until("uncertain", || read(&link, "signal.time").status == uncertain).await;
        assert!(matches!(read(&link, "signal.time").value, Some(Variant::Double(t)) if t > 0.0));
        let good = |name: &str| read(&link, name).status.is_none_or(|s| s.is_good());
        until("good again", || good("signal.time") && good("status.behind")).await;
        assert_eq!(read(&link, "status.behind").value, Some(Variant::Boolean(true)));
        until("caught up", || read(&link, "status.behind").value == Some(Variant::Boolean(false))).await;
        assert!(link.failure().is_none() && !link.handle.token().is_cancelled());
    }

    /// The loop takes nothing from the middle of a write (`Timed::write` holds the lock for all its values): ten ticks between
    /// `command.run_path` and the `command.path` of the same write ran the path from before (seen on a Windows runner,
    /// 27 December 2026).
    #[tokio::test(flavor = "multi_thread")]
    async fn a_write_is_taken_up_whole() {
        use super::*;
        let link = link("whole-write").await;
        let ticks = || match read(&link, "status.cycles").value {
            Some(Variant::UInt64(n)) => n,
            _ => 0,
        };
        // The old path cannot be read: run, it is refused for its line.
        link.inputs.send(Input::Path("circle,1,2".into())).unwrap();
        let from = ticks();
        until("the old path", || ticks() >= from + 2).await;
        {
            let manager = link.handle.node_managers().get_of_type::<InMemoryNodeManager<Timed>>().unwrap();
            let _write = locked(&manager.inner().writes);
            link.inputs.send(Input::RunPath).unwrap();
            std::thread::sleep(Duration::from_millis(100));
            link.inputs.send(Input::Path("line,0.1".into())).unwrap();
        }
        let from = ticks();
        until("the new path", || ticks() >= from + 2).await;
        assert_ne!(
            read(&link, "status.refused").value,
            Some(Variant::from("opcua-error-path-line")),
            "the old path was run"
        );
    }

    /// Every key the link shows has a German and an English entry.
    #[test]
    fn every_link_message_exists_in_every_language() {
        let sources = [include_str!("lib.rs"), include_str!("main.rs")].concat();
        let keys: Vec<&str> = sources
            .split('"')
            .filter(|s| s.starts_with("opcua-") && s.len() > 6 && s.chars().all(|c| c.is_ascii_lowercase() || c == '-'))
            .collect();
        assert!(keys.len() >= 10, "{keys:?}");
        for (lang, text) in super::I18N {
            let tr = sim_core::Translations::parse(text);
            for key in &keys {
                assert!(tr.has(key), "no '{lang}' entry for '{key}'");
            }
        }
    }
}
