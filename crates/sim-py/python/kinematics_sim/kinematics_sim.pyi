"""Type stubs of the native module kinematics_sim.kinematics_sim (crates/sim-py/src/lib.rs), re-exported by the package."""

from os import PathLike
from typing import Any, Callable, Literal, Mapping, Sequence, TypeVar, TypedDict, final

import numpy as np
import numpy.typing as npt

__version__: str
__all__ = [
    "Config", "Sim", "Job", "Cancelled", "machines", "signals", "label", "run", "analyze", "verdicts", "sizing", "search_parts", "sweep", "optimise", "fit", "identify",
    "step", "bode", "tuning", "margins", "modes", "sensitivity", "global_sensitivity", "posterior", "replay", "compare", "report", "check_dataset", "fmu",
    "why", "explain", "best_order", "best_place", "design", "line", "stand", "profile_choices", "capability", "cad", "aas", "urdf_as_machine_file", "use_catalog", "project_check",
    "path_notes", "not_judged", "left_out", "faults", "fault_run",
    "accuracy", "__version__",
]

T = TypeVar("T")
FloatArray = npt.NDArray[np.float64]
BoolArray = npt.NDArray[np.bool_]

class MachineRow(TypedDict):
    id: str
    name: str

def build() -> dict[str, Any]:
    """The program itself: `version`, `commit` ("" for a build without git), `modified` (the source was changed since that
    commit) and `catalogue_sha256`."""

def named_files(text: str) -> list[tuple[str, str]]:
    """`Config.named_files` of the TOML text of a config or a task, without opening them; what its `set` lines name too."""

class Cancelled(Exception):
    """A `Job` was cancelled while its callable ran."""

@final
class Job:
    """A long analysis to watch and stop from another thread: every function `run`'s callable calls belongs to it."""

    def __init__(self) -> None: ...
    def cancel(self) -> None:
        """Stops the job from any thread: no new run starts, `run` raises `Cancelled` when the ones under way end."""
    @property
    def done(self) -> int:
        """Runs finished so far."""
    @property
    def total(self) -> int:
        """Runs planned so far (later batches add to it)."""
    @property
    def cancelled(self) -> bool: ...
    def run(self, callable: Callable[[], T]) -> T:
        """`callable()` on this thread as part of the job; raises `Cancelled` where the job was cancelled."""

@final
class Config:
    """A machine's config: its default, or TOML text, or a config file; values set on top as `sim-cli --set` does."""

    def __new__(
        cls,
        machine: str | None = None,
        text: str | None = None,
        path: str | PathLike[str] | None = None,
        *,
        machine_file: str | PathLike[str] | None = None,
        machine_text: str | None = None,
    ) -> Config:
        """A registered machine by id, a machine file (docs/machine-files.md) or the text of one (TOML); one of the three."""
    @property
    def machine(self) -> str: ...
    def __getitem__(self, path: str, /) -> Any: ...
    def __setitem__(self, path: str, value: bool | int | float | str | Sequence[Any] | dict[str, Any], /) -> None:
        """An int beyond 64 bits raises OverflowError."""
    def set(self, assignment: str) -> None:
        """One `path = value` assignment with the value in TOML syntax, exactly as `sim-cli --set` takes it."""
    def copy(self) -> Config: ...
    def drawn(self, seed: int) -> Config:
        """A copy with every value of `[bounds]` drawn at random between its bounds, and sensor noise of its
        own; the same for the same seed."""
    def leaves(self) -> dict[str, Any]: ...
    def named_files(self) -> list[tuple[str, str]]:
        """The files the config names (a key ending in `_file`), as (key, name); not an empty name or one built in."""

    def to_toml(self) -> str: ...
    def made_with(self) -> dict[str, Any]:
        """What a result of this config is made with: `version`, `commit` and `modified` of the program, `catalogue_sha256`,
        `config_sha256` (of the values, whatever the file's layout), `file` (the files it names with their hashes), `assumed`
        (every estimate and placeholder with its value), `not_stated` and `effects_off`."""

@final
class Sim:
    """A simulation stepped from Python, for a controller of your own (docs/python.md, "Test your own controller")."""

    def __new__(cls, config: Config, *, max_points: int = 100_000) -> Sim:
        """At rest at the start pose, drives enabled, every motor in position mode. `analyze(points=True)` keeps at
        most `max_points` operating points per motor (at least 2), thinned evenly over the run, so a long run needs
        bounded memory; every verdict and column is counted from every sample."""
    def step(
        self,
        *,
        torque: Sequence[float] | None = None,
        velocity: Sequence[float] | None = None,
        setpoint: Sequence[float] | None = None,
        time: float | None = None,
    ) -> dict[str, float]:
        """One controller cycle (`cycle`), or `time` seconds in whole base steps, with at most one of: `torque` (N m
        per motor, torque mode), `velocity` (rad/s per motor, velocity mode), `setpoint` (per tool axis, position
        mode). Every signal at its end. A refused mode or setpoint raises ValueError."""
    def stop(self, category: Literal[0, 1, 2]) -> None:
        """Stop category 0 (torque off), 1 (quick-stop ramp, then off) or 2 (brake the plan, hold with torque on);
        it runs in the steps that follow. A refused stop raises ValueError."""
    def enable(self) -> None:
        """The drives on again after a stop, holding where the motors stand."""
    def signals(self) -> dict[str, float]: ...
    def readings(self) -> dict[str, float]:
        """What the drives read now, by the ids of `signals`: angle_setpoint, angle (the encoder's), speed_command, speed,
        torque_command, current (the sensors'), voltage, dc_link_voltage per motor. A real controller has these."""
    @property
    def axes(self) -> dict[str, list[Any]]:
        """The tool axes: id, unit, min, max."""
    @property
    def motors(self) -> dict[str, list[Any]]:
        """The motors: id, torque (the most with its drive, N m; N on a linear motor), speed (the highest, rad/s; m/s)."""
    @property
    def enabled(self) -> bool:
        """Whether the drives are on: not after a stop, nor once a drive has tripped (DC link overvoltage, or its monitoring)."""
    @property
    def time(self) -> float: ...
    @property
    def dt(self) -> float: ...
    @property
    def cycle(self) -> float:
        """profile.setpoint_interval_s: what a step runs without `time`."""
    @property
    def modes(self) -> list[Literal["position", "velocity", "torque"]]: ...
    def reset(self) -> None: ...
    def analyze(self, *, points: bool = False) -> dict[str, Any]:
        """The columns of `analyze` over the run since the start or the last `reset`."""
    def verdicts(self) -> dict[str, Any]:
        """"check", "motor", "value", "limit", "ok" on the run since the start or the last `reset`."""
    def inject_fault(self, part: str, kind: str, severity: float = 1.0) -> None:
        """Inject a fault from now on (`faults(config)` lists the parts and kinds); refused with ValueError, nothing changed, where
        the machine cannot take it. `reset` keeps it."""
    def fault_report(self) -> dict[str, list[Any]]:
        """What the injected faults did: part, kind, severity (now), start_s, begun, and where the drives' monitoring tripped
        after the fault began detected_by (the monitor or None), detected_motor, detected_after_s."""

def machines(lang: Literal["en", "de"] = "en") -> list[MachineRow]: ...
def signals(config: Config) -> dict[str, list[str]]:
    """{"id": [...], "unit": [...]} in the order `run` gives the signals."""
def label(config: Config, key: str, lang: Literal["en", "de"] = "en") -> str:
    """The text of a message key for the config's machine, e.g. "check-motor-thermal"; a key with none comes back as is."""

def run(
    config: Config,
    *,
    cycle: bool = False,
    move_to: Sequence[float] | None = None,
    path: str | None = None,
    path_file: str | None = None,
    trajectory: str | None = None,
    time_optimal: bool = False,
    time: float = 2.0,
    every: int = 16,
    disable_at: float | None = None,
) -> dict[str, FloatArray]:
    """Every signal over `time` seconds, sampled every `every` base steps; "time" first. At most 1e8 base steps and
    2.5e8 values sampled: beyond, ValueError."""

def analyze(
    config: Config,
    *,
    path: str | None = None,
    path_file: str | None = None,
    trajectory: str | None = None,
    time_optimal: bool = False,
    points: bool = False,
) -> dict[str, Any]:
    """The load per motor over one pass of the cycle (or a path), one row per motor; torque_unit and speed_unit give
    each motor's units ("N" and "m/s" on a linear motor)."""

def path_notes(config: Config, path: str, *, path_file: str | None = None) -> list[str]:
    """What is worth knowing about a path or program that reads: a workpiece frame it names without its place, and of a
    drawing (`path_file` ending in ".dxf") its contours, the open ones and what is not read."""

def verdicts(
    config: Config,
    *,
    bands: bool = False,
    samples: int | None = None,
    seed: int = 1,
    worst: bool = False,
    path: str | None = None,
    path_file: str | None = None,
    time_optimal: bool = False,
    numerics: bool = False,
) -> dict[str, Any]:
    """The checks of the cycle, one row per check and motor; with numerics how far the numerics may have each value wrong
    (numerical_error, numerical_order) and undecided, a room to the limit smaller than that; with bands their low, high and worst case (and nominal,
    limit_low, limit_high); with bands and worst the worst corner of the bounds per check (worst, worst_ok,
    at_high_bound, at_low_bound, runs). Every table has unit, source (where the limit comes from: catalogue, cad,
    fixed, set, not-stated, estimate, placeholder) and note (ids joined by ";")."""

def numerics(
    config: Config, *, path: str | None = None, path_file: str | None = None, time_optimal: bool = False
) -> dict[str, Any]:
    """How far the numerics may have every figure and check of the cycle (or a path) wrong: figure, motor, value, limit,
    ok, undecided, error, sampling_error, order (4 is the method's own; NaN: it did not close in evenly) and unit."""

def not_judged(config: Config, judged: dict[str, Any], *, lang: Literal["en", "de"] = "en") -> dict[str, list[Any]]:
    """The checks the config asks for that `judged` (a `verdicts` result of the same config) has no row of: check,
    motor, reason and gap (True where it could be judged here and is not: a rating missing, or judged by the stop study
    alone; False where the machine or its cycle has nothing it could judge). No pass and no failure."""

def left_out(config: Config, *, lang: Literal["en", "de"] = "en") -> dict[str, Any]:
    """The physical effects the config has off, so left out of every result with it: effect, size and unit (how far it
    moves the tool at rest, or its torque at the motor; NaN where only `full_physics` tells), share (of the settling
    tolerance or the motor's rated torque) and text. The largest share first."""

def sizing(
    config: Config,
    *,
    supply: str | None = None,
    vendor: str | None = None,
    series: str = "",
    gearboxes: str | None = None,
    axes: bool = False,
    motor_id: str | None = None,
    drives: str = "paired",
    rank_by: str = "cost",
    duties: list[tuple[Config, float]] | None = None,
    path: str | None = None,
    path_file: str | None = None,
    time_optimal: bool = False,
) -> dict[str, Any]:
    """Every catalogue motor on the config's cycle, passing first, ranked by `rank_by`; the columns of `sim-cli search`,
    with torque_unit the unit of peak_torque_nm ("N" on a machine of linear motors)."""

def search_parts(
    config: Config,
    kind: Literal[
        "coupling", "brake", "pinion", "rack", "valve", "cup", "ejector", "bearing", "chain", "scale", "cable_chain",
        "buffer", "screw_bearing", "rope", "pulley", "safety_device", "safety_relay",
    ],
) -> dict[str, Any]:
    """Every catalogue part of a kind in place of the config's on its cycle, passing first, the lightest at the top:
    part_number, maker, mass_kg, passes, tightest_check, tightest_utilisation, refused and estimated."""

def sweep(
    config: Config,
    *,
    motor: int = 0,
    from_hz: float = 5.0,
    to_hz: float = 500.0,
    count: int = 120,
    amplitude: float | None = None,
) -> dict[str, FloatArray]:
    """The frequency response torque to speed of one motor: frequency_hz, gain_rad_s_per_nm, phase_deg."""

def optimise(
    config: Config,
    *,
    runs: int = 40,
    nominal: bool = False,
    worst: bool = False,
    pareto: bool = False,
    path: str | None = None,
    path_file: str | None = None,
    time_optimal: bool = False,
) -> dict[str, Any]:
    """A shorter cycle that passes every verdict: cycle_s (before, after), changes, robust, pareto."""

def fit(
    config: Config,
    *,
    trace_file: str | PathLike[str] | None = None,
    map_file: str | PathLike[str] | None = None,
    stiffness: bool = False,
    stiffness_key: str | None = None,
    sweep_file: str | PathLike[str] | None = None,
    sweep_motor: int = 0,
    amplitude: float | None = None,
) -> dict[str, Any]:
    """What a measurement says the config should be: quantity, of, config, fitted, standard_error, units (per row, ""
    where none), advice, and errors (the fits that found nothing; their rows are missing)."""

def identify(
    *,
    trace_file: str | PathLike[str] | None = None,
    map_file: str | PathLike[str] | None = None,
    config: Config | None = None,
    motor: int = 0,
    from_hz: float | None = None,
    to_hz: float | None = None,
    step_from: float | None = None,
    step_to: float | None = None,
    motor_inertia: float | None = None,
    sweep_file: str | PathLike[str] | None = None,
) -> dict[str, Any]:
    """One motor's drive train from its trace: quantity, of, value, standard_error, ci95_low, ci95_high, notes, overlay,
    and errors (the fits that found nothing; their rows are missing)."""

def step(config: Config, *, axis_index: int = 0, size: float = 0.001, time: float = 0.5) -> dict[str, Any]:
    """One axis's answer to a setpoint step: time_s, setpoint, response; rise_time_s, overshoot, settling_time_s."""

def bode(
    config: Config,
    *,
    axis_index: int = 0,
    from_hz: float = 1.0,
    to_hz: float = 200.0,
    count: int = 40,
    amplitude: float = 0.0005,
) -> dict[str, FloatArray]:
    """The closed-loop response of one axis's position loop: frequency_hz, gain, gain_db, phase_deg."""

def tuning(config: Config, *, size: float = 0.001, amplitude: float = 0.0005) -> dict[str, Any]:
    """Per axis: axis, rise_time_s, overshoot, settling_time_s, bandwidth_hz (NaN where none below 200 Hz)."""

def margins(config: Config, *, bands: bool = False, all_poses: bool = False) -> dict[str, Any]:
    """Per run and motor the velocity loop's margins: run, motor, crossover_hz, phase_margin_deg, gain_margin_db,
    peak_sensitivity, peak_frequency_hz, ok. crossover_hz and phase_margin_deg are NaN without a gain crossover in the
    band (not measurable; ok then judges the gain margin alone). With all_poses, test both endpoints of each
    bound at each cycle pose, also without friction. ok then includes the tuning targets, stable remains separate."""

def faults(config: Config) -> dict[str, list[Any]]:
    """Every part and kind of fault the machine takes: part, kind, ok (the config takes it) and reason (why not, else "").
    Inject one with `config["fault"] = [{"part": ..., "kind": ..., "severity": 1.0, "start_s": 0.5}]`."""

def diagnose(config: Config, *, report: str | None = None, lang: Literal["en", "de"] = "en") -> dict[str, Any]:
    """Which signal shows the config's faults best and where in it to look, from the cycle with them and without them:
    signals (columns signal, unit, healthy, faulty, difference, share), place (kind "turning" with motor, order, hz,
    amplitude_nm, share; "along" with axis, unit, from, to, share; "everywhere", "unclear", "too-small", "nothing"),
    expected (what the fault's geometry says), tripped_s, parted_s, compared_s, sentences. `report` writes .pdf or .html.
    ValueError where the config has no fault."""

def workspace(
    config: Config, *, z: float | None = None, points: int = 61, report: str | None = None,
    lang: Literal["en", "de"] = "en",
) -> dict[str, Any]:
    """The workspace map at `z` of the third axis (default the middle of its range), `points` (2 to 1001) nodes a side: x, y,
    and per node (y first) condition (inf out of reach), goes and acceleration_m_s2 (what the motors' peak torque gives in
    the worst direction); z, axes, units, rated_condition; over the travel range reached_share, worst_condition,
    above_rated_share, least_acceleration_m_s2, most_acceleration_m_s2. ValueError for a machine without such a map."""

def parts(
    config: Config, *, prices: str | None = None, report: str | None = None, lang: Literal["en", "de"] = "en"
) -> dict[str, Any]:
    """The catalogue parts the config names: part, part_number, count, maker, mass_kg (of all pieces, NaN where unknown),
    table, estimated (what the maker does not print), with `prices` (a price list's text) price and, where it has CO2, co2_kg; and total (mass_kg,
    mass_missing, price, currency, price_missing, co2_kg, co2_missing; price and co2_kg None where one is missing)."""

def transmission(
    config: Config, *, key: Literal["gearbox.ratio", "geometry.pulley_radius_m"] = "gearbox.ratio",
    low: float | None = None, high: float | None = None, count: int = 9, gearboxes: str | None = None,
) -> dict[str, Any]:
    """The gear ratio or pulley radius from `low` to `high` (half to twice the config's), each on the cycle: kind, value,
    gearbox, torque_per_acceleration, inertia_ratio, cycle_s, passes, tightest_check, tightest_utilisation; classic (the
    least torque per acceleration), best and torque_unit. `gearboxes`: a series whose gearboxes are tried around the best."""

def compare_kinematics(
    task: str,
    machines: Sequence[str | Config],
    *,
    supply: str | None = None,
    vendor: str | None = None,
    series: str = "",
    gearboxes: str | None = None,
    drives: Literal["paired", "neighbours", "all"] = "paired",
    rank_by: str = "cost",
) -> dict[str, Any]:
    """One task (a task file's text) on several machines (ids or configs), the catalogue searched on each: per machine
    refused, meets, passes, motor, gearbox, drive, supply, cost_kg, cycle_s, target_s, energy_j, tightest_check, ..."""

def tune(
    config: Config, *, phase_margin_deg: float | None = None, gain_margin_db: float | None = None, notch: bool = True
) -> dict[str, Any]:
    """Per motor the largest velocity gain that keeps the margins (35 degrees, 6 dB) at every pose of the cycle: motor,
    kp_before, kp_after, kv_before, kv_after, phase_before_deg, gain_before_db, phase_after_deg, gain_after_db, met,
    lowered_together; all_met, notches (columns), settings (`path=value` words) and the tuned config."""

def parameters(config: Config, *, family: Literal["s120", "s210"] | None = None) -> dict[str, Any]:
    """The drive settings with the SINAMICS parameter of each: motor, key, value, unit, parameter, name, parameter_value
    (NaN where none is known), parameter_unit, basis. Check each number against the drive's own firmware version."""

def upgrade_text(text: str) -> tuple[str, list[str]]:
    """The text of a config, machine, task, project or line file of an earlier version as this one has it, and what
    changed (empty: it is up to date)."""

def fault_run(
    config: Config,
    *,
    cycle: bool = False,
    move_to: Sequence[float] | None = None,
    path: str | None = None,
    path_file: str | None = None,
    trajectory: str | None = None,
    time_optimal: bool = False,
    time: float = 2.0,
) -> dict[str, list[Any]]:
    """Run `time` s as `run` does and give what the injected faults did, the columns of `Sim.fault_report`."""

def fault_dataset(
    config: Config,
    folder: str | PathLike[str],
    *,
    draws: int = 10,
    seed: int = 1,
    severities: Sequence[float] = (1.0,),
    onset: bool = False,
    time: float | None = None,
    sample_s: float = 1e-3,
) -> dict[str, int]:
    """Write labelled recordings of faults into a new or empty folder (docs/python.md, "Datasets of faults"): `draws` machines
    within the config's [bounds] run the cycle healthy and with each fault of config["fault"] (none: every fault the config
    takes) at each share of `severities`. Counts: runs, refused, unseen (no reading shows the fault), left_out."""

def accuracy(
    config: Config, *, points: int = 5, repeats: int = 5, dwell: float = 0.3, bands: int = 0, seed: int = 1,
    report: str | None = None, lang: Literal["en", "de"] = "en",
) -> dict[str, Any]:
    """Static positioning accuracy along ISO 230-2 and ISO 9283: per axis and target axis, target, mean_up, mean_down,
    std_up, std_down; "summary" per axis (reversal, repeatability and, 95 % sure, repeatability_low
    and _high, systematic, mean_range, accuracy); tool_accuracy, tool_repeatability, tool_repeatability_interval,
    tool_direction_variation; "verdicts" (check, value, limit, ok). With `bands` or `report` also
    "findings", the figures as rows as `safety` gives them."""

def modes(config: Config, *, axis_index: int = 0, points: int = 21) -> dict[str, FloatArray]:
    """The modes over one axis's stroke: position, mode<i>_hz, mode<i>_damping (NaN where a place lacks one), and
    mode<i>_small_hz where the small-amplitude modes differ (a gearbox's hysteresis)."""

def sensitivity(config: Config, *, delta: float = 0.2, groups: Sequence[str] | None = None) -> dict[str, Any]:
    """Each parameter at its low and high value, strongest first: parameter, value, low, high, relative changes."""

def global_sensitivity(
    config: Config,
    *,
    method: Literal["morris", "sobol"] = "morris",
    samples: int | None = None,
    seed: int = 1,
    groups: Sequence[str] | None = None,
    results: Sequence[str] | None = None,
) -> dict[str, Any]:
    """All values of [bounds] moving at once, ranked per result: result, rank, parameter, and mu_star, mu, sigma
    (morris) or first, first_low, first_high, total, total_low, total_high (sobol)."""

def posterior(
    config: Config,
    *,
    trace_file: str | PathLike[str],
    parameters: Mapping[str, tuple[float, float]],
    map_file: str | PathLike[str] | None = None,
    walkers: int | None = None,
    steps: int = 200,
    seed: int = 1,
    predict: int = 0,
) -> dict[str, Any]:
    """What a recording says about uncertain values, as probabilities. parameters gives each path its low and high value;
    every value between them is equally likely before the recording. walkers x steps replays. Returns rows (parameter,
    config, low_5, median, high_95, learned), draws (per parameter the kept combinations), effective, accepted, and with
    predict > 0 results (result, low_5, median, high_95, holds) of the cycle over that many of them."""

def replay(
    config: Config, *, trace_file: str | PathLike[str], map_file: str | PathLike[str] | None = None
) -> dict[str, Any]:
    """Replay the setpoints and return the overlay and per-motor residuals. Rotary limits use torque_*_nm
    and following_error_*_rad, linear ones force_*_n and following_error_*_m. In mixed machines
    inapplicable RMS and peak cells are NaN."""

def compare(config: Config, *, effect: str, signals: Sequence[str] | None = None) -> dict[str, Any]:
    """Compare both runs at the covered on-run timestamps. Returns time, <id>.on, <id>.off,
    differences, matched_samples, on_samples and off_samples."""

def why(config: Config, *, lang: Literal["en", "de"] = "en") -> dict[str, Any]:
    """Where the cycle's time goes ("shares"), how it stands ("base"), the single changes that help most ("levers", each
    with its "config"), and all of it in words ("sentences")."""

def explain(config: Config, *, lang: Literal["en", "de"] = "en") -> list[dict[str, Any]]:
    """Each verdict's formulas with this cycle's numbers: check, motor, value, limit, formula and limit_formula (text,
    numbers, terms; None where there is none), section of the model reference, and lines in words."""

def best_order(config: Config) -> dict[str, Any]:
    """The cycle's jobs in the order with the shortest ways between them: order, ways_before_s, ways_after_s, proven, config."""

def best_place(config: Config, *, goal: Literal["cycle", "energy", "reserve"] = "cycle") -> dict[str, Any]:
    """Where in the working range the cycle's task runs best: places (columns), best (its row) and config."""

def design(
    task: str,
    *,
    machines: Sequence[str] | None = None,
    supply: str = "400v",
    series: str = "",
    gearboxes: str | None = None,
    prices: str | None = None,
    quick: bool = False,
    seed: int = 1,
    lang: Literal["en", "de"] = "en",
) -> dict[str, Any]:
    """A machine for a task (the text of a task file, `prices` that of a price list): proposals (each with its config), or
    near where nothing does it, ruled_out, failed, sets, simulated and sentences."""

def stand(
    config: Config,
    *,
    table: Sequence[float] | None = None,
    profile: str | None = None,
    at: Sequence[float] | None = None,
) -> dict[str, Any]:
    """The stand under the machine: members (columns), weight_kg, first_modes_hz, config. With `table` (length, width, height
    in m) and `profile` ("8 80x80") the machine is put on such a table first."""

def profile_choices(config: Config, *, what: Literal["stand", "beam"] = "stand") -> dict[str, Any]:
    """Every catalogue profile in the stand or as the beam, lightest first: profile, weight_kg, first_mode_hz,
    deflection_m, stress_pa, ok (columns)."""

def line(
    text: str,
    *,
    configs: Mapping[str, Config] | None = None,
    folder: str | None = ".",
    repeats: int | None = None,
    time_s: float | None = None,
    full_s: float | None = None,
    size: bool = False,
    lang: Literal["en", "de"] = "en",
) -> dict[str, Any]:
    """Several machines at the same belts, from the text of a line file (its `machine` a name of `configs`, a machine id or a
    file; files are looked for in `folder`, with None no file is opened):
    loss, picks_per_min and made_per_min (each the mean and the low and high end of its 95 % interval, NaN from a single
    run), quick (machines, belts and buffers as columns), sentences; with `full_s` also full and clearance_m, from every
    machine simulated in full that long. With `size` instead tried (columns; fits None where the runs do not decide it),
    line, the text of the line with the fewest machines, or None, and sentences."""

def cell(
    text: str,
    *,
    configs: Mapping[str, Config] | None = None,
    folder: str | None = ".",
    time_s: float | None = None,
    report: str | None = None,
    lang: Literal["en", "de"] = "en",
) -> dict[str, Any]:
    """Several robots in one space, from the text of a cell file (its `machine` as in `line`): each robot's cycle alone and
    with the waiting at the shared zones, the smallest distance between two of them with the bodies and the time. As
    `safety` gives its findings."""

def cad(config: Config, path: str, *, pose: Sequence[float] | None = None) -> None:
    """Writes the machine as it is drawn to a .step, .stp, .glb or .3mf file: envelope bodies by name and in place, not a
    manufacturing drawing."""

def export(
    config: Config, out: str | PathLike[str], *, path: str | None = None, path_file: str | None = None,
    time_optimal: bool = False, time: float | None = None, every: int | None = None, lang: Literal["en", "de"] = "en",
) -> None:
    """Writes the machine, its cycle or its results for another program, by the ending of `out`: .xlsx (`analyze`, `verdicts`,
    `parts` and `run`, a sheet each), .3mf, .xml (MuJoCo), .urdf, .zip (a ROS 2 package), .yaml (a ROS 2 JointTrajectory),
    .src (KUKA KRL), .mod (ABB RAPID) or .nc, .ngc, .gcode. `path` (the text of a path or program, `path_file` its name) goes
    in place of the cycle; `time` (2 s) and `every` (16 steps) are `run`'s, for .xlsx alone. What a format cannot hold is
    refused with the reason. Test a robot program at low speed on the real cell."""

def linearise(
    config: Config, *, pose: Sequence[float] | None = None, friction: Literal["none", "stuck"] = "none",
    path: str | None = None, lang: Literal["en", "de"] = "en",
) -> dict[str, Any]:
    """The mechanics as a linear model around rest at a pose (default the start pose), without the control loops: "A", "B",
    "C", "D" as arrays, the names "states", "inputs", "outputs", "pose", "friction", and "drives" (gains and cycles).
    `path` (.m or .py) writes the MATLAB script or Python module as well, its notes in `lang`."""

def error_budget(config: Config) -> list[dict[str, Any]]:
    """What the tool's error is made of at the cycle's worst stop and in the worst moment of a move, a dict each: moment,
    time, pose, total, rest, scatter, geometry (what the `[tolerances]` of the config leave the tool off by with 95 %, beside
    the sum; None without them), and bars (columns cause, random, value, calculated, lever, factor, change)."""

def learn(
    config: Config,
    *,
    source: Literal["encoder", "scale", "tool"] = "encoder",
    gain: float = 0.7,
    cutoff_hz: float = 100.0,
    passes: int = 10,
    lang: Literal["en", "de"] = "en",
) -> dict[str, Any]:
    """Learns a repeated cycle's error away, pass by pass: passes (errors from each source), best, floor, cutoff_hz, factor
    (what a pass leaves per frequency), table (the correction), verdicts judged with it, sentences."""

def capability(config: Config, *, pose: Sequence[float] | None = None, lang: Literal["en", "de"] = "en") -> dict[str, Any]:
    """What the motors can do at the tool there (default the start pose): columns quantity (velocity, acceleration, force,
    stiffness), unit, x, y, z, least, most (in any direction), and sentences."""

def project_check(
    project: str,
    *,
    configs: Mapping[str, Config] | None = None,
    folder: str | None = ".",
    offer: str | None = None,
    path: str | None = None,
    lang: Literal["en", "de"] = "en",
) -> dict[str, Any]:
    """A project file's text: each variant held to each requirement (`variants`: variant, status, machine, meets, error,
    failing_checks, requirements with value and ok, price, unpriced), and the offer for the variant `offer` written to `path`
    (.pdf or .html). `configs` gives machines by the names the file uses; files are looked for in `folder` (None: none)."""

def use_catalog(catalog: str | PathLike[str] | None = None, *, extra: str | PathLike[str] | None = None) -> None:
    """The catalogue from a folder (a copy of `catalog/`) in place of the built-in one, and over it the company's own parts
    from `extra`. For the whole process and once, before any part is looked up."""

def tolerances(
    config: Config, *, poses: int = 20, samples: int = 2000, seed: int = 1, report: str | None = None,
    lang: Literal["en", "de"] = "en",
) -> dict[str, Any]:
    """How far the tool stands off by manufacturing and assembly tolerances ([tolerances] of the config), at the cycle's start
    and over `poses` of the workspace: findings as `safety` gives them. "tolerance_mean", "tolerance_95" and
    "tolerance_997" of "workspace" and of each pose, "tolerance_share_..." what each tolerance has of the variance, in %."""

def safety(
    config: Config, *, stops: int = 20, worst: bool = True, bands: int = 0, seed: int = 1, report: str | None = None,
    lang: Literal["en", "de"] = "en",
) -> dict[str, Any]:
    """The distance a protective device needs (ISO 13855), from stops at `stops` moments of the cycle; settings in the
    config's [safety]. `worst`: from the longest stop within the config's bounds (payload, friction, brakes). `bands`: over
    so many runs with everything uncertain between its bounds, "low" and "high" of each row. "rows" (quantity, of, value,
    standard_error, unit, limit, ok, low, high), "passed" and "notes", which name the settings not given; `report` writes
    them as .pdf or .html. An estimate for the layout, not a safety proof."""

def stopping(
    config: Config, *, category: int | None = None, stops: int = 20, worst: bool = True, bands: int = 0, seed: int = 1,
    report: str | None = None, lang: Literal["en", "de"] = "en",
) -> dict[str, Any]:
    """Time and way of a stop in `category` (without it `safety.stop_category`), findings as `safety` gives them."""

def electrics(
    config: Config, *, bands: int = 0, seed: int = 1, report: str | None = None, lang: Literal["en", "de"] = "en"
) -> dict[str, Any]:
    """Motor cables, voltage drop, supply, breaker, short circuit, harmonics and the cabinet's warmth over the cycle, as
    `safety` gives its findings; settings in [wiring] and [cabinet]."""

def supply_networks(
    config: Config, *, bands: int = 0, seed: int = 1, report: str | None = None, lang: Literal["en", "de"] = "en"
) -> dict[str, Any]:
    """The mains and the 24 V network over time: whether the drives run on through a dip, how far the axes travel in an
    outage, whether supply, fuses and cables of the 24 V network suffice, whether the holding brakes open in time and what a
    short circuit in one branch leaves of the others. As `safety` gives its findings; settings in [mains], [supply_24v] and
    [wiring]."""

def performance_level(config: Config, *, report: str | None = None, lang: Literal["en", "de"] = "en") -> dict[str, Any]:
    """Performance level of the stop function (ISO 13849-1:2023): required and reached, findings as `safety` gives them, the
    levels as numbers 1 (a) to 5 (e); settings in [stop_function], [stop_input], [stop_logic] and [stop_output]. An estimate
    for the layout, no proof."""

def contact_limits(
    config: Config, *, bands: int = 0, seed: int = 1, report: str | None = None, lang: Literal["en", "de"] = "en"
) -> dict[str, Any]:
    """How fast the tool may hit each region of the body along the cycle (ISO/TS 15066, the transient contact of two bodies
    and a spring), where the cycle is faster, and how long it takes held to it. As `safety` gives its findings; settings in
    [body_contact] and [[body_contact.region]]. An estimate that replaces no measurement."""

def coupled_margins(
    config: Config, *, report: str | None = None, lang: Literal["en", "de"] = "en"
) -> dict[str, Any]:
    """The stability of all motors' loops together at each pose of the cycle: stable or not, the disk margin with the gain and
    phase every loop may change by at once, the sensitivity peaks. As `safety` gives its findings."""

def strength(config: Config, *, report: str | None = None, lang: Literal["en", "de"] = "en") -> dict[str, Any]:
    """The struts, welds and bolts of the config's [strength] and the stand's members on the cycle's forces, each as the share
    of what it bears (at most 1). As `safety` gives its findings."""

def full_physics(config: Config, *, report: str | None = None, lang: Literal["en", "de"] = "en") -> dict[str, Any]:
    """The cycle with every physical effect on that the config has a switch and values for, against the config as it is:
    "before" and "value" of each verdict and main figure, "note" where a verdict changes, and what each effect does alone,
    the strongest first. The notes name the effects that could not be switched on and those that rest on estimates."""

def calibration_poses(config: Config, *, poses: int = 40) -> str:
    """A CSV table of tool poses to measure, the measured columns empty."""

def calibrate(
    config: Config, table: str, *, known_frame: bool = False, report: str | None = None,
    lang: Literal["en", "de"] = "en",
) -> dict[str, Any]:
    """The real dimensions and motor zeros from the filled table's text: findings as `safety` gives them, and "config" with
    the dimensions found. `known_frame`: measured in the machine's own frame."""

def measuring_runs(config: Config, folder: str | PathLike[str], *, lang: Literal["en", "de"] = "en") -> list[str]:
    """Writes the runs to drive on the real machine and the instructions into `folder`; the files' names."""

def measure(
    config: Config, *, trace_file: str | PathLike[str], checks: Sequence[str | PathLike[str]] = (),
    map_file: str | PathLike[str] | None = None, report: str | None = None, lang: Literal["en", "de"] = "en",
) -> dict[str, Any]:
    """How exact the model is: masses and friction are matched to `trace_file` and compared, before and after, with the
    recordings `checks`. Findings as `safety` gives them, and "config" with the matched values."""

def cad_solids(path: str | PathLike[str]) -> list[dict[str, Any]]:
    """The solids of a STEP file: name, volume_m3, centre_m, closed (else its mass has to be given) and "faces" (face, moves,
    origin_m, axis), the axes to choose joints from."""

def from_cad(path: str | PathLike[str], plan: str, machine_file: str | PathLike[str]) -> list[float]:
    """Writes a machine file and its links' meshes from a STEP file and a plan's text (joints, solids and masses; see
    docs/user-guide.md); the mass in kg of what each joint carries."""

def urdf_as_machine_file(text: str, name: str) -> str:
    """A URDF file's text as a machine file's, its joints as [[machine.joint]] nodes."""

def report(
    config: Config,
    path: str | PathLike[str],
    *,
    bands: bool = False,
    lang: Literal["en", "de"] = "en",
    numerics: bool = False,
) -> bool:
    """The sizing report as PDF (a path ending in .pdf) or HTML; True where no check failed. A check not judged is no
    failure, so True does not mean every check passed: `not_judged` lists those, as the report does."""

def check_dataset(path: str | PathLike[str]) -> list[str]:
    """What keeps a dataset folder from being published; empty where nothing does."""

def fmu(
    config: Config,
    path: str | PathLike[str],
    *,
    binaries: Sequence[str | PathLike[str]],
    fmi: Literal[2, 3] = 2,
    lang: Literal["en", "de"] = "en",
    author: str = "",
    model_version: str = "",
    licence: str = "",
) -> None:
    """The machine as an FMI 2.0 or 3.0 Co-Simulation FMU carrying the given sim-fmi binaries; author, model_version and
    licence go into its description."""

def aas(
    config: Config,
    shell: str,
    path: str | PathLike[str],
    *,
    binaries: Sequence[str | PathLike[str]],
    fmi: Literal[2, 3] = 2,
    lang: Literal["en", "de"] = "en",
) -> None:
    """The machine as an Asset Administration Shell (.aasx) with its FMU; `shell` is the text of a shell file."""
