# Python module

`kinematics_sim` runs the simulator from Python: the machines, their configs, runs, the cycle analysis, the verdicts with
their error bands, the catalogue sizing, the cycle optimiser, the frequency sweep and the fitting and identification
from measured traces, the loop analyses (step, Bode, tuning, margins, modes), sensitivity, replay, effect comparison,
the sizing report, the dataset check and the FMU export. Every command of `sim-cli` but `bundle` and `rerun` is a
function (`list` is `machines`; the [table of the front ends](integrations.md#which-front-end-has-what) has them all, and
what the functions leave out is listed at the end), and they give the same numbers (the tests in
`crates/sim-py/tests` compare them). Results come as NumPy arrays and as dicts of equal-length columns;
`pandas.DataFrame(result)` takes every table as it is.

Source: `crates/sim-py` (PyO3 0.30.1, built with maturin 1.16.0). The wheel is abi3: one wheel per platform serves
every CPython from 3.10 on. Type stubs and the `py.typed` marker are in the wheel. The extra `kinematics-sim[mcp]` adds
an MCP server for LLM clients: [MCP server and coding agents](mcp.md).

## Install

```bash
pip install kinematics-sim
```

PyPI has the wheels of each release for Windows, Linux (x86-64) and macOS (Apple silicon), after 1.2.1 also for Linux on ARM64 and macOS on Intel; the extra `mcp` is
there from 1.1.0 on. For the state of the repository, build the wheel there and install it:

```bash
pip install maturin==1.16.0
cd crates/sim-py
maturin build --release --out ../../target/wheels
pip install ../../target/wheels/kinematics_sim-*.whl
```

`maturin develop --release` installs it into the active virtual environment instead. A Rust toolchain (1.98.1) is
needed for either. CI builds the wheel for Windows and Linux and keeps it as an artifact (`wheel-windows-latest`,
`wheel-ubuntu-latest`).

## Use

```python
import kinematics_sim as ks
import pandas as pd

ks.machines()                       # [{"id": "t-gantry", "name": "T-gantry"}, ...]; ks.machines("de") in German

cfg = ks.Config("t-gantry")         # the default config; Config("t-gantry", path="my.toml") or text="..."
cfg["mass.payload_kg"]              # 2.0
cfg["mass.payload_kg"] = 3.5        # the value at a dotted path
cfg.set('parts.motor = "1FK2104-5AK"')   # exactly as sim-cli --set: the value in TOML syntax
cfg.to_toml()                       # the config as TOML

run = pd.DataFrame(ks.run(cfg, cycle=True, time=2.0))   # every signal, one column each, "time" first
pd.DataFrame(ks.analyze(cfg))                           # one row per motor, the columns of sim-cli analyze
pd.DataFrame(ks.verdicts(cfg, bands=True))              # one row per check and motor, with low, high, worst_ok
pd.DataFrame(ks.sizing(cfg, series="1FK2"))             # every catalogue motor on this cycle, passing first
```

| function | what it does | as on the command line |
| --- | --- | --- |
| `machines(lang="en")` | the machines of the registry, with their names in English or German | `sim-cli list` |
| `Config(machine, text=None, path=None)` | a machine's default config, a config in TOML text, or a config file | `--config FILE` |
| `Config(machine_file=FILE, text=None, path=None)` | the same for a machine from a machine file ([machine files](machine-files.md)), or with `machine_text=TOML` from the text of one; an error in the file names the file and line | `--machine-file FILE` |
| `cfg[path] = value`, `cfg.set("path = value")` | a value set on top. A part named under `[parts]` (`cfg["parts.motor"] = "1FK2104-5AK"`) acts as `--motor` and the other part options: all named parts come in from the catalogue together, and every other value set stays on top of theirs, in whatever order the two were set | `--set`, `--motor` and the other part options |
| `signals(cfg)` | `{"id": [...], "unit": [...]}`, the signals in the order `run` gives them | the header of `sim-cli run` |
| `label(cfg, key, lang="en")` | the text of a message key for the machine, e.g. `"check-motor-thermal"` (what a verdict judges, with its unit); a key with no text comes back as it is | the texts of `sim-app` and the report |
| `run(cfg, cycle=, move_to=, path=, path_file=, trajectory=, time_optimal=, time=2.0, every=16, disable_at=)` | `{signal id: array}` over `time` seconds, sampled every `every` base steps | `sim-cli run` |
| `analyze(cfg, path=, path_file=, trajectory=, time_optimal=, points=False)` | the load per motor over one pass of the cycle, or over a path; `points=True` adds the operating points per motor as an (n, 2) array of speed (rad/s) and torque (N m); `torque_unit` and `speed_unit` give each motor's units (`"N m"` and `"rad/s"`, on a linear motor `"N"` and `"m/s"`) | `sim-cli analyze` (the column names are fixed: on a linear motor `*_torque_nm` holds N and `peak_speed_rad_s` m/s; the CLI's trailing `torque_unit,speed_unit` columns, and those of `--points` and `--breakdown`) |
| `path_notes(cfg, path, path_file=None)` | what is worth knowing about a program that reads: a workpiece frame it names without its place, a drawing's contours, open ends and entities not read | the notes of `sim-cli analyze --path` |
| `verdicts(cfg, bands=False, samples=None, seed=1, worst=False, path=None, path_file=None, time_optimal=False, numerics=False)` | the checks; with `bands` their lowest and highest value over the `[bounds]` and whether the worst case passes; with `samples` N runs drawn between the bounds and the share that passed; with `bands=True, worst=True` the worst corner per check: `worst`, `limit`, `worst_ok`, `at_high_bound` and `at_low_bound` (lists of parameters), and `runs`; with `path` (the text of a path file or robot CSV, or with `path_file` a program by that name's extension) the path's run is judged in place of the cycle; with `numerics` also `numerical_error`, `numerical_order` and `undecided` | `sim-cli verdicts [--bands] [--samples N --seed S] [--worst] [--path FILE [--time-optimal]]` |
| `numerics(cfg, path=None, path_file=None, time_optimal=False)` | how far the numerics may have every figure and check wrong: `figure`, `motor`, `value`, `limit`, `ok`, `undecided` (its room to the limit is smaller than the error), `error`, `sampling_error`, `order`, `unit` | `sim-cli numerics` |
| `sizing(cfg, supply=None, vendor=None, series="", gearboxes=None, axes=False, motor_id=None, drives="paired", rank_by="cost", duties=None, path=None, path_file=None, time_optimal=False)` | every catalogue motor on the config's cycle, passing and cheapest first; `supply` one of the catalogue's (`"400v"` when left out), `vendor` a maker's supplies or `"all"` makers', with the columns `vendor` and `supply`; `drives` `"paired"`, `"neighbours"` or `"all"`, `rank_by` as `--rank-by` (`"energy"`, `"cost=1,energy=0.5"`, ...), `duties` a duty mix as a list of `(Config, weight)`, the first the config searched on. The columns of the wide table: `rank`, `front`, `cycle_s`, `energy_j`, `thermal_utilisation`, `drive_current_utilisation`, `following_error_m`, `settling_error_m`, `inertia_ratio`, `failing` and `estimated` (lists), `u_<check>` per check (NaN where a candidate has none), `torque_unit` (of `peak_torque_nm`: `"N"` on a machine of linear motors, else `"N m"`, the CLI's trailing column); with `path` each candidate runs the path in place of the cycle | `sim-cli search [--drives] [--rank-by] [--config --config --weights] [--path FILE [--time-optimal]]` |
| `search_parts(cfg, kind)` | every catalogue part of one kind (`coupling`, `brake`, `pinion`, `rack`, `valve`, `cup`, `ejector`, `bearing`, `chain`, `scale`, `cable_chain`, `buffer`, `screw_bearing`, `rope`, `pulley`, `safety_device` or `safety_relay`) on this cycle, passing first | `sim-cli search --part` |
| `why(cfg, lang="en")` | where the cycle's time goes (`shares`: `cause`, `segment`, `axis`, `seconds`), how it stands (`base`), the single changes that help (`levers`, each with what the cycle then is and its `config`), and `sentences` | `sim-cli why` |
| `explain(cfg, lang="en")` | each verdict's formulas with this cycle's numbers: `check`, `motor`, `value`, `limit`, `formula` and `limit_formula` (`text`, `numbers`, `terms`), `section`, `lines` | `sim-cli verdicts --explain` |
| `stand(cfg, table=[1.4, 0.6, 0.8], profile="8 80x80")`, `profile_choices(cfg, what="stand")` | the stand's `members` as columns, `weight_kg`, `first_modes_hz` and its `config`; every catalogue profile there or as the beam, lightest first | `sim-cli stand` |
| `capability(cfg, pose=None, lang="en")` | what the motors can do at the tool there: per `quantity` (`velocity`, `acceleration`, `force`, `stiffness`) how far along `x`, `y`, `z`, the `least` and the `most` in any direction, and `sentences` | `sim-cli capability` |
| `cad(cfg, path, pose=None)` | the machine's bodies as a STEP, GLB or 3MF file, by the ending; envelopes, not a manufacturing drawing | `sim-cli cad` |
| `export(cfg, out, path=None, path_file=None, time_optimal=False, time=None, every=None, lang="en")` | the machine, its cycle or its results for another program, by the ending of `out`: Excel, MuJoCo, ROS 2, KRL, RAPID or G-code ([user guide](user-guide.md#the-machine-and-its-cycle-for-other-programs)); `path` is the text of a path or program in place of the cycle; `ValueError` says what the format cannot hold | `sim-cli export` |
| `linearise(cfg, pose=None, friction="none", path=None)` | the mechanics as a linear model around rest: `A`, `B`, `C`, `D` as arrays, `states`, `inputs`, `outputs`, `drives`; `path` writes it as .m or .py | `sim-cli linearise` |
| `error_budget(cfg)` | what the tool's error is made of at the worst stop and in the worst moment of a move, a dict each with `total`, `rest`, `scatter`, `geometry` (what `[tolerances]` make there, one standard deviation, or `None`) and `bars` (columns `cause`, `random`, `value`, `calculated`, `lever`, `factor`, `change`) | `sim-cli error-budget` |
| `learn(cfg, source="encoder", gain=0.7, cutoff_hz=100.0, passes=10, lang="en")` | a repeated cycle's error learnt away: `passes` (errors from encoder, scale and tool), `best`, `floor`, `factor`, `table`, `verdicts` judged with the correction, `sentences` | `sim-cli learn` |
| `aas(cfg, shell, path, binaries=, fmi=2, lang="en")` | the machine as an Asset Administration Shell with its FMU; `shell` the text of a shell file | `sim-cli aas` |
| `line(text, configs=None, folder=".", repeats=None, time_s=None, full_s=None, size=False, lang="en")` | several machines at the same belts, from a line file's text: `loss`, `picks_per_min`, `made_per_min` (mean and the ends of its 95 % interval, NaN with a single run), `quick` (`machines` with their shares of time busy, down, blocked and starved, availability and OEE, `belts`, `buffers`, as columns), with `full_s` also `full` and `clearance_m`; with `size` the lines `tried`, each with `fits` (true, false, or `None` where the runs do not decide it), and the text of the best `line`. `configs` gives configs by the names the text uses as `machine` | `sim-cli line` |
| `cell(text, configs=None, folder=".", time_s=None, report=None, lang="en")` | several robots in one space, from a cell file's text: each cycle alone and with the waiting at shared zones, the smallest distance between two robots with the time; `rows`, `passed`, `notes` | `sim-cli cell` |
| `urdf_as_machine_file(text, name)` | a URDF file's text as a machine file's | `sim-cli urdf` |
| `use_catalog(catalog=None, *, extra=None)` | another catalogue folder, and your own parts over it; once, before any part is looked up | `sim-cli --catalog`, `--catalog-extra` |
| `project_check(project, configs=None, folder=".", offer=None, path=None, lang="en")` | a project file's text: `variants`, each with `meets`, `failing_checks`, `requirements` (`value`, `ok`), `price` and `unpriced`; the offer for the variant `offer` written to `path` | `sim-cli project check`, `project offer` |
| `safety(config, stops=20, worst=True, bands=0, seed=1, report=None, lang="en")` | the distance a protective device needs (ISO 13855): `rows` (quantity, of, value, standard_error, unit, limit, ok, low, high), `passed`, `notes`; `worst`: from the longest stop within the bounds; `bands`: so many runs over what is uncertain give `low` and `high`; `report` writes .pdf or .html | `sim-cli safety` |
| `tolerances(config, poses=20, samples=2000, seed=1, report=None, lang="en")` | how far the tool stands off by manufacturing and assembly tolerances (`[tolerances]`): mean, 95 % and 99.7 % per pose and over the workspace, and each tolerance's share, as `safety` gives its findings | `sim-cli tolerances` |
| `stopping(config, category=None, stops=20, worst=True, bands=0, seed=1, report=None, lang="en")` | time and way of a stop, as `safety` gives its findings | `sim-cli stop --worst` |
| `electrics(config, bands=0, seed=1, report=None, lang="en")` | motor cables, voltage drop, supply, breaker, short circuit, harmonics and the cabinet's warmth, as `safety` gives its findings | `sim-cli electrics` |
| `supply_networks(config, bands=0, seed=1, report=None, lang="en")` | the mains and the 24 V network over time: dip, outage, short circuits, supply, fuses, brakes, as `safety` gives its findings | `sim-cli networks` |
| `performance_level(config, report=None, lang="en")` | performance level of the stop function (ISO 13849-1:2023), required and reached, as `safety` gives its findings | `sim-cli performance` |
| `contact_limits(config, bands=0, seed=1, report=None, lang="en")` | how fast the tool may hit a person, by body region along the cycle, and the time the cycle takes held to it (an estimate), as `safety` gives its findings | `sim-cli contact` |
| `strength(config, report=None, lang="en")` | struts, welds, bolts and the stand's members on the cycle's forces, as `safety` gives its findings | `sim-cli strength` |
| `coupled_margins(config, report=None, lang="en")` | the stability of all loops together, as `safety` gives its findings | `sim-cli coupled-margins` |
| `left_out(config, lang="en")` | the effects of the real machine the config has off: `effect`, `size`, `unit`, `share` and `text`; NaN where no size can be worked out at rest | what `sim-cli verdicts` prints last |
| `full_physics(config, report=None, lang="en")` | the cycle with every physical effect on: each row also has `before` and `note` | `sim-cli full-physics` |
| `config.named_files()`, `named_files(text)` | the files a config names (keys ending in `_file`), as (key, name); of a TOML text without opening them | |
| `config.made_with()`, `build()` | what a result rests on: the program's `version`, `commit` and `modified`, the hashes of config and catalogue, `assumed`; every result of a config carries it as `result.made_with` | `sim-cli --version`, the file `<out>.source.toml` |
| `calibration_poses(config, poses=40)`, `calibrate(config, table, known_frame=False, report=None, lang="en")` | the table of poses to measure; from the filled one the real dimensions and zeros, and `config` with them | `sim-cli calibrate` |
| `measuring_runs(config, folder, lang="en")`, `measure(config, trace_file=, checks=(), map_file=None, report=None, lang="en")` | the runs to drive and the instructions; how exact the model is before and after the match, and `config` with the matched values | `sim-cli measure` |
| `cad_solids(path)`, `from_cad(path, plan, machine_file)` | the solids of a STEP file with the axes its faces offer, a `UserWarning` where the file names no length unit; the machine file and its meshes from a plan's text | `sim-cli from-cad` |
| `best_order(cfg)`, `best_place(cfg, goal="cycle")` | the jobs' best `order` with `ways_before_s`, `ways_after_s` and `proven`; the `places` tried as columns and the `best` one's row; each with its `config` | `sim-cli order`, `sim-cli place` |
| `design(task, machines=None, supply="400v", series="", gearboxes=None, prices=None, quick=False, seed=1, lang="en")` | a machine for a task (the text of a task file): `proposals` (`lightest` or with prices `cheapest`, `fastest`, `economical`, each with its `config`; None where nothing does it), `near`, `ruled_out`, `failed`, `sentences` | `sim-cli design` |
| `sweep(cfg, motor=0, from_hz=5.0, to_hz=500.0, count=120, amplitude=None)` | the frequency response from a motor's torque to its speed: `frequency_hz`, `gain_rad_s_per_nm`, `phase_deg`, and `left_out_hz`, the frequencies left out where the machine drifted to where its model has no answer or never settled | `sim-cli sweep` |
| `optimise(cfg, runs=40, nominal=False, worst=False, pareto=False, path=None, path_file=None, time_optimal=False)` | a shorter cycle that passes every verdict: `cycle_s`, `dwell_error_peak_m` and `dwell_angle_error_peak_rad` as (before, after), `runs`, `changes` (columns `setting`, `before`, `after`), `robust` (what the bands cost, or None), with `pareto` the front as columns; with `path` the path's time is shortened in place of the cycle's | `sim-cli optimise [--path FILE [--time-optimal]]` |
| `fit(cfg, trace_file=, map_file=, stiffness=False, stiffness_key=, sweep_file=, sweep_motor=0, amplitude=)` | what a measured trace or sweep says the config should be: `quantity`, `of`, `config`, `fitted`, `standard_error` (NaN where the command line leaves the cell empty), `units`, the unit of each row (`""` where it has none; the rigid values `moved_mass_kg`, `viscous_friction_n_s_m`, `coulomb_friction_n`, `constant_force_n` are kg, N s/m, N, N on a linear axis and kg m², N m s/rad, N m, N m on a rotary one; the CLI's trailing `units` column), `advice`, what to change, and `errors` (see below); where the trace picks or drops the payload, the rows `payload_step_s` and `payload_factor_change` (a joints fit: `payload_step_s`) too, as the command line writes them | `sim-cli fit` |
| `identify(trace_file=, map_file=, config=, motor=0, from_hz=, to_hz=, step_from=, step_to=, motor_inertia=, sweep_file=)` | one motor's drive train from its own trace: `quantity`, `of`, `value`, `standard_error`, `ci95_low`, `ci95_high`, `notes` (what the trace could not tell), `overlay` (measured and modelled signals with `time`) and `errors` | `sim-cli identify [--overlay]` |
| `step(cfg, axis_index=0, size=0.001, time=0.5)` | an axis's answer to a setpoint step: `time_s`, `setpoint`, `response`, and `rise_time_s`, `overshoot`, `settling_time_s` | `sim-cli step` |
| `bode(cfg, axis_index=0, from_hz=1.0, to_hz=200.0, count=40, amplitude=0.0005)` | the closed-loop response of an axis's position loop: `frequency_hz`, `gain`, `gain_db`, `phase_deg` | `sim-cli bode` |
| `tuning(cfg, size=0.001, amplitude=0.0005)` | per axis `rise_time_s`, `overshoot`, `settling_time_s`, `bandwidth_hz` (NaN where the response stays above -3 dB to 200 Hz) | `sim-cli tuning` |
| `margins(cfg, bands=False)` | per run and motor the velocity loop's `crossover_hz`, `phase_margin_deg`, `gain_margin_db`, `peak_sensitivity`, `peak_frequency_hz`, `ok`; `crossover_hz` and `phase_margin_deg` are NaN where the loop has no gain crossover in the band (not measurable; the CLI leaves the cells empty), and `ok` is then the gain margin's alone | `sim-cli margins [--bands]` |
| `modes(cfg, axis_index=0, points=21)` | the modes over an axis's stroke: `position`, `mode<i>_hz`, `mode<i>_damping` (NaN where a place lacks one), and `mode<i>_small_hz` where the machine's small-amplitude modes differ (a gearbox's hysteresis stiffness K1 + sigma, the 3-axis delta) | `sim-cli modes` |
| `sensitivity(cfg, delta=0.2, groups=None)` | each parameter at its low and high value, strongest first: `parameter`, `value`, `low`, `high`, the relative changes of peak and RMS torque and cycle time, the least belt tension | `sim-cli sensitivity [--group G]` |
| `global_sensitivity(cfg, method="morris", samples=None, seed=1, groups=None, results=None)` | all values of `[bounds]` at once, ranked per result: `result`, `rank`, `parameter`, and `mu_star`, `mu`, `sigma` (Morris) or `first`, `first_low`, `first_high`, `total`, `total_low`, `total_high` (Sobol') | `sim-cli sensitivity --method morris\|sobol` |
| `posterior(cfg, trace_file=, parameters=, map_file=None, walkers=None, steps=200, seed=1, predict=0)` | what a recording says about uncertain values, as probabilities; `parameters` gives each path its low and high value: `rows` (`parameter`, `config`, `low_5`, `median`, `high_95`, `learned`), `draws`, `effective`, `accepted`, and with `predict` `results` (`result`, `low_5`, `median`, `high_95`, `holds`) | `sim-cli posterior` |
| `replay(cfg, trace_file=, map_file=None)` | a trace's setpoints through the simulator: per motor torque and following error apart (RMS, peak), and `overlay`, measured and simulated side by side | `sim-cli replay [--out FILE]` |
| `compare(cfg, effect=, signals=None)` | the cycle with `effects.<effect>` on and off: `time`, `<id>.on`, `<id>.off`, and `differences` (`signal`, `unit`, `peak_difference`, `rms_difference`) | `sim-cli compare [--differences FILE]` |
| `report(cfg, path, bands=False, lang="en", numerics=False)` | the sizing report as PDF (a path ending in .pdf) or HTML (.html, .htm); returns whether every check passed | `sim-cli report` |
| `check_dataset(path)` | what keeps a dataset folder from being published, one text per problem; empty: ready | `sim-cli check-dataset` |
| `fmu(cfg, path, binaries=[...], fmi=2, lang="en")` | the machine as an FMI 2.0 or 3.0 FMU ([FMI](fmi.md)) carrying the sim-fmi binaries named (`cargo build -p sim-fmi --release` builds the one of this platform) | `sim-cli fmu [--binary FILE]` |
| `diagnose(cfg, report=None, lang="en")` | which signal shows the config's `[[fault]]` entries best and where in it to look, from the cycle with them and without them: `signals`, `place`, `expected`, `sentences`; no recording is read | `sim-cli diagnose` |
| `workspace(cfg, z=None, points=61, report=None, lang="en")` | where a parallel machine reaches on a slice: `condition` and `acceleration_m_s2` per node (y first), and over the travel range `reached_share`, `worst_condition`, `least_acceleration_m_s2` | `sim-cli workspace` |
| `parts(cfg, prices=None, report=None, lang="en")` | the catalogue parts the config names, with count, `mass_kg` (NaN where unknown), what is `estimated`, and with a price list's text their `price` and, where the list has it, `co2_kg`; `total` names what lacks a mass, a price or a CO2 figure | `sim-cli parts` |
| `transmission(cfg, key="gearbox.ratio", low=None, high=None, count=9, gearboxes=None)` | the gear ratio or pulley radius over a range, each on the cycle, with `best` and the `classic` one of least torque per acceleration | `sim-cli transmission` |
| `compare_kinematics(task, machines, supply=, vendor=, series="", gearboxes=, drives="paired", rank_by="cost")` | one task (a task file's text) on several machines (ids or configs), the catalogue searched on each | `sim-cli compare-kinematics` |
| `tune(cfg, phase_margin_deg=None, gain_margin_db=None, notch=True)` | per motor the largest velocity gain that keeps the margins at every pose of the cycle, the notches, and the tuned `config` | `sim-cli tune` |
| `parameters(cfg, family=None)` | the drive settings with the SINAMICS parameter of each | `sim-cli parameters` |
| `upgrade_text(text)` | an earlier version's file as this one has it, and what changed | `sim-cli upgrade` |

`path` and `trajectory` take the text of a path file or a trajectory file (formats: `sim_components::path`), not a file
name: `ks.analyze(cfg, path=open("pick.path").read())`. `trace_file`, `map_file` and `sweep_file` take file names, as the
command line does (a vendor export is decoded from its bytes). A refused config, command, path or trace raises
`ValueError` with the simulator's message in English; an unknown machine or config key read with `cfg[path]` raises
`KeyError`; an int beyond 64 bits set with `cfg[path] = value` raises `OverflowError` (TOML's integers are 64-bit; before
14 November 2026 it became a float silently). `run` takes at most 1e8 base steps and samples at most 2.5e8 values (2 GB
of arrays); a longer run raises `ValueError` at once instead of seeming to hang or exhausting the memory: raise `every`,
or run in pieces.

A config change is checked as a config file is: a key the machine's default config does not have is refused by name.

`fit` and `identify` run several fits, and one may find nothing (a measured sweep with no resonance, a trace with no
ringing after `step_from`, no two-mass model). The command line writes what the others found and then fails; these two
functions return what the others found, and list each fit that found nothing in `result["errors"]` (its rows are not in
the table). Check it: an empty list means every fit asked for is there. What keeps every fit from starting (a refused
config, an unreadable trace or sweep file) still raises `ValueError`.

## Faults

`ks.faults(config)` lists every fault the machine takes as columns `part`, `kind`, `ok` and `reason` (why a config does not take it: an
effect to switch on, config values it lacks, or a failure that is not modelled). Inject one through the config, as `--fault` does on the
command line:

```python
cfg["fault"] = [{"part": "motor.m", "kind": "magnet_loss", "severity": 0.5, "start_s": 0.2, "ramp_s": 0.1}]
```

`ks.fault_run(cfg, cycle=True, time=2.0)` runs it and `Sim.fault_report()` reports a stepped run: per fault the `severity` now, `begun`,
and where the drives' monitoring (`effects.drive_monitoring = true`) tripped after it began `detected_by`, `detected_motor` and
`detected_after_s`. The MCP server has the same as `list_faults`, `inject_fault`, `clear_faults` and `run_with_faults`
([mcp.md](mcp.md)).

Faults of one part and kind in the list (and those of `[maintenance]`) act together, whatever their order. `Sim.inject_fault(part,
kind, severity)` injects one into a stepped run from now on; it replaces the earlier fault injected so of its part and kind, so the
same call again does not compound and severity 0 clears it, and leaves the config's own faults as they are (`fault[].injected` in
the [config reference](config-reference.md#fault-fault_options-and-fault_law)). The MCP `inject_fault` adds to the session's list instead,
as `--fault`: its faults layer, so a repeat compounds and severity 0 does not clear (`clear_faults` does).

### Datasets of faults

`ks.fault_dataset(cfg, "folder", draws=10, severities=[0.5, 1.0])` writes labelled recordings to train and to test a fault detection
on, the same as `sim-cli faults MACHINE --dataset FOLDER` ([user guide](user-guide.md#inject-faults-and-wear) has the files and
what to mind). It runs every fault of `cfg["fault"]`, or without one every fault the config takes, on `draws` machines drawn from the
config's `[bounds]`, and returns how many recordings there are (`runs`), how many a drawn machine refused (`refused`), how many show the
fault in no reading (`unseen`), and how many kinds of fault the config does not take (`left_out`).

`crates/sim-py/examples/fault_detection.py` teaches a nearest-neighbour classifier, in NumPy alone, on two thirds of the machines and
tests it on the others: with six faults and healthy machines it names 79 % of 28 recordings of the single axis rightly, a guess 14 %. The
strong ones it always finds; a wrong current sensor and a warmer winding it takes for a healthy machine half the time, as they change
the readings less than one machine differs from the next.

## Test your own controller

`ks.Sim(cfg)` is a simulation you step yourself, so that a controller written in Python closes the loop on the
simulated mechanics:

```python
sim = ks.Sim(cfg)                      # at rest at the start pose, drives on, every motor in position mode
out = sim.step(torque=[0.3])           # one cycle (sim.cycle = profile.setpoint_interval_s) in torque mode, N m per motor
out = sim.step(velocity=[20.0], time=0.001)   # 1 ms in velocity mode, rad/s per motor (m/s on a linear motor)
out = sim.step(setpoint=[0.5])         # position mode: a setpoint per tool axis, interpolated as from a PLC
out["motor.a.angle"], out["motor.a.speed"], out["motor.a.current"]   # every signal at the end of the step
sim.signals(), sim.time, sim.dt, sim.modes   # ["torque"], ...
sim.analyze()                          # the columns of ks.analyze over the run since the start or reset()
sim.verdicts()                         # the verdicts on that run: check, motor, value, limit, ok
sim.stop(1)                            # a category 1 stop (0: torque off, 2: brake and hold); step() runs it
sim.enable()                           # the drives on again
sim.reset()
```

`ks.Sim(cfg, max_points=100_000)`: the operating points `sim.analyze(points=True)` gives are kept to at most
`max_points` per motor, thinned evenly over the run (the first one is kept), so a run of any length needs bounded
memory. Every verdict and every column of `analyze` is counted from every millisecond sample, thinned or not.

The modes are a servo drive's: in torque mode your torque replaces the velocity loop's output, in velocity mode your
speed replaces the position loop's; either way it still passes the drive's torque filter, torque limit and delay, the
current loop, the winding and the DC link, so a torque above the limit is clamped and current, voltage and winding
temperature are as real. A step with none of `torque`, `velocity`, `setpoint` keeps the modes and setpoints. A mode
switch does not make the torque jump where the drive's own loops take over (their PI starts from the torque last asked
for); a setpoint or another plan command is refused while a drive is out of position mode, and a setpoint puts every
drive back in it. [FMI export](fmi.md#your-own-controller-torque-and-velocity-mode) has the details, which are the
same.

`analyze()` and `verdicts()` judge your controller's run as `ks.analyze` and `ks.verdicts` judge the built-in drive on
the cycle: peak and RMS torque, thermal utilisation, winding rise, energy and the DC link, the gearbox and belt checks.
"cycle_s" is the time run. The path and tracking errors there are measured against the controller's plan, which stands
still while you drive: judge the following of your own setpoints yourself.

`crates/sim-py/examples/own_controller.py` is a worked example: it measures the inertia at the motor with two torques
(2.311e-4 kg m^2 on the belt axis; by hand 6.208 kg with the belt (0.0198944/5)^2 + 2e-5/25 + 0.43e-4 + 0.423e-4 =
1.844e-4, which it reads with friction, losses and belt stretch off: the friction and the gearbox's no-load torque differ
between the two runs, and the belt stretches), tunes a
PD on the motor angle for 20 Hz, runs it at 1 kHz on the move the built-in cascade runs, and prints both runs' load and
failing checks. The PD needs about the RMS torque of the cascade (0.263 against 0.265 N m) and, having no integrator,
stops 0.007 rad short against the guides' friction.

`sim.readings()` gives what the drives read, by the same ids: the encoder's angle with its noise, counts and faults, the filtered speed,
the current sensors' current. `sim.signals()` has the true values, which a controller on the real machine does not have. `sim.axes` and
`sim.motors` list the axes' ranges and the motors' highest torque and speed, `sim.enabled` says whether a drive has tripped.
`cfg.drawn(seed)` is another machine of the same kind: every value of `[bounds]` drawn at random between its bounds.

## Learn a controller

With the extra `gym` (`pip install "kinematics-sim[gym]"`) every machine is an environment for
[Gymnasium](https://gymnasium.farama.org), the interface the common libraries for reinforcement learning take:

```python
import gymnasium
import kinematics_sim.gym

env = gymnasium.make("kinematics_sim/Motion-v0", config="single-axis")   # or a ks.Config
obs, info = env.reset(seed=1)
obs, reward, terminated, truncated, info = env.step(env.action_space.sample())
```

An episode is a move, planned with the config's own limits, from the start pose to a random target within `reach` (0.2: a fifth of each
axis's range to either side); `reset(options={"target": [...]})` gives one. The policy moves the motors through their drives:

| | per motor |
| --- | --- |
| Action, −1 to 1 | the share of the highest torque (`action="torque"`) or speed (`"velocity"`), held for one `cycle` (default: the config's) |
| Observation | the angle to go to the setpoint, in units of what the motor turns in 10 ms at its highest speed; its speed; the setpoint's speed now and a step on; the last action |
| Reward per step | the mean of exp(−(angle to go)²) less `effort` (0.05) times the mean square of the action: 1 at best |
| Ends early | where a drive trips, or a motor is more than `lost` (20) units off |

What makes it more than a toy: angle and speed are the drives' readings, not the truth; the torque passes the drive's limit, current loop,
winding and DC link; and with `vary=True` (the default) each episode is on another machine of `[bounds]`, planned with the nominal
one, so that a policy learns to live with what is not known about the real machine. A seed gives the same episode again. The model is no
proof that a policy is safe: try it on the real machine at low torque and speed, with its own monitoring on.

`crates/sim-py/examples/learn_motion.py` learns torque control of a machine with NumPy alone (the cross-entropy method on a linear
policy). On the single axis it goes from a reward of 0.40 (standing still) to 0.99 and above in five rounds, on machines and targets
it has not seen.

## Parameter sweeps

Every long call releases Python's global interpreter lock, so a thread pool runs several on all processors:

```python
from concurrent.futures import ThreadPoolExecutor

def peak(mass):
    c = cfg.copy()
    c["mass.payload_kg"] = mass
    return ks.analyze(c)["peak_torque_nm"].max()

with ThreadPoolExecutor() as pool:
    peaks = list(pool.map(peak, [1.0, 2.0, 4.0, 8.0]))
```

`crates/sim-py/examples/parameter_sweep.ipynb` is a worked example: the T-gantry's payload from 0.5 kg to 8 kg, peak and
RMS torque, thermal utilisation and the verdicts per mass, and the signals of one run as a DataFrame. The test suite
runs it from top to bottom.

## Cancel a long call

A `Job` counts the runs of the analyses called inside it and stops them from another thread (the MCP server does this
when a call times out). `job.cancel()` starts no new run; `job.run` raises `kinematics_sim.Cancelled` (an `Exception`)
once the runs under way have ended:

```python
import threading

job = ks.Job()
t = threading.Thread(target=lambda: job.run(lambda: ks.verdicts(cfg, bands=True, samples=2000)))
t.start()
print(job.done, "of", job.total)  # runs finished, runs planned so far (later batches add to it)
job.cancel(); t.join()            # the thread's job.run raised ks.Cancelled
```

Every function the callable calls on that thread belongs to the job; one that raises something else keeps its error.
A job that is cancelled before `run` ends the first batch at once. Calls without a job run to the end as before.

## Tests

```bash
cargo build -p sim-cli -p sim-fmi --release   # the tests compare with them
pip install "pytest==9.2.0" pandas matplotlib nbformat nbclient ipykernel
pytest crates/sim-py/tests
```

The suite checks the machine list, config reading, setting and refusals, the TOML round trip, `run` against
`sim-cli run` (same samples to 1e-8), `analyze` and `verdicts` against the command line, that a heavier payload needs
more torque, the order of the sizing table, that two threads get the same result, and the notebook. 11 tests pass on
Windows with CPython 3.14 (13 November 2026). Added on 14 November 2026: a machine file run against
`sim-cli run --machine-file`, its refusals, `sweep`, `optimise`, `fit` and `identify` against the command line on one
pass of the cycle, the overflow of 2^63 (one more than the largest 64-bit integer) and the guard on `run(time=1e12)`;
those 10 pass on Windows with CPython 3.14. Added later that day, each against the command line on a shipped config:
`step`, `bode`, `tuning`, `margins`, `modes`, `sensitivity`, `replay` (with its overlay), `compare` (with its
differences), `report` (the same HTML), `check_dataset`, `fmu` (the same FMU bytes, FMI 2.0 and 3.0), `verdicts` at the
worst corner, `sizing` of one motor of a machine file and by vendor, and `fit` and `identify` with a sweep that has no
resonance (the same rows as the command line writes before it fails, and the failure in `errors`); those 13 pass on
Windows with CPython 3.14 in 19 minutes, most of it the worst-corner search and the sizing.

## Not covered

What the command line writes to the error stream beside its table (the clearance of a planned path to obstacles, the
thermal start of the measured pass, the conveyor's picks, the search's timing and screened count, the deviation of a
planned path) has no place in the results. `analyze`'s `--breakdown` and `--budget` tables, `optimise`'s TOML of the new
cycle and `search`'s `--robust` have no argument. `sim-cli component` and `sim-cli milling` have no function: they read a study file. `path=` takes the text; `path_file=` says what the file is called, by which a
G-code, KRL, RAPID or robot CSV program is told from a path file. `fmu` needs the sim-fmi binaries named. Error messages are
in English only; the texts in results come in the language of `lang`.
