# MCP server and coding agents

Two ways for an LLM to drive the simulator: the **MCP server** for chat clients (Claude Desktop, Claude Code, Cursor,
any client of the Model Context Protocol), and **`sim-cli`** for coding agents that have a shell. Both give the
numbers of the [Python module](python.md) and the [command line](user-guide.md); neither makes them more certain:
read [what it can and cannot tell you](overview.md#what-it-can-and-cannot-tell-you) first.

## The MCP server

`kinematics_sim.mcp` is a server on top of the Python module, written with the official MCP Python SDK (`mcp` 2.x,
`MCPServer`), on stdio. It keeps configs as named sessions in its memory, so a conversation can build variants and
compare them, and it gives compact JSON: units in the key names, tables cut to their top rows with the number left
out, and a `notes` field in every result with what the numbers cannot claim (which values are estimates, what was not
validated), so that the model passes the limits on instead of overclaiming.

### Install

The extra `mcp` is on PyPI from 1.1.0 on. With [uv](https://docs.astral.sh/uv/) nothing has to be
installed by hand:

```bash
uvx --from "kinematics-sim[mcp]" kinematics-sim-mcp
```

or into an environment of your own: `pip install "kinematics-sim[mcp]"`, then `kinematics-sim-mcp` (or
`python -m kinematics_sim.mcp`). From the repository: `pip install maturin==1.16.0 "mcp>=2.3,<3"`, then
`maturin develop --release` in `crates/sim-py` ([Python module](python.md#install)).

A call that runs longer than 900 s is given up with a message (set `KINEMATICS_SIM_MCP_TIMEOUT_S` to change it), and
so is one the client cancels: its job (`kinematics_sim.Job`, [Python module](python.md#cancel-a-long-call)) is cancelled,
so no new run starts and its thread ends once the runs under way have. Long calls report progress every 5 s to a client
that asks for it: the progress is the seconds used of the timeout (it rises with every notice, as MCP wants), the
message says the runs finished of runs planned so far. A panic of the simulator's core is answered as a tool error
("the model failed internally") and the server and its sessions stay.

Limits, so that one call or a client's retries cannot use the machine for hours or the memory without end: at most 32
sessions (a new one beyond that drops the least recently used; there is no tool to delete one), `optimise_cycle` at most
200 `runs`, `positioning_accuracy` at most 20 `points` and 20 `repeats`, and `bands` at most 200 runs. A call above a limit is refused with a message
that names it. (The constants are at the top of `kinematics_sim/mcp.py`.)

### Client configuration

**Claude Code:**

```bash
claude mcp add kinematics-sim -e KINEMATICS_SIM_MCP_OUT_DIR="$HOME/kinematics-sim" -- uvx --from "kinematics-sim[mcp]" kinematics-sim-mcp
```

The variables are in [the output folder](#files-the-output-folder) below.

**Claude Desktop** (`claude_desktop_config.json`; Settings, Developer, Edit Config) and **Cursor** (`.cursor/mcp.json`
in a project, or `~/.cursor/mcp.json`) take the same entry:

```json
{
  "mcpServers": {
    "kinematics-sim": {
      "command": "uvx",
      "args": ["--from", "kinematics-sim[mcp]", "kinematics-sim-mcp"],
      "env": { "KINEMATICS_SIM_MCP_OUT_DIR": "C:\\Users\\me\\Documents\\kinematics-sim" }
    }
  }
}
```

With the package installed in an environment, `"command": "kinematics-sim-mcp"` (the full path to the script in that
environment) and no `args` does the same.

### Tools

| Tool | What it gives |
| --- | --- |
| `list_machines` | Every machine: id and name |
| `describe_machine` | A machine or session: name, motors and axes, the settings that matter with their labels and units, the estimates with their `[bounds]` (value, low, high), the effects on and off |
| `create_session` | A named config in the server's memory: a machine's default, TOML text, a copy of another session, or a machine of your own: `machine_file` names a [machine file](machine-files.md) in the [input folder](#files-the-input-folder), `machine_toml` is the text of one. Both are checked as `sim-cli --machine-file` checks them, and an error names the line |
| `list_sessions` | The sessions, their machines and how many values differ from the default |
| `get_config` | Values by dotted path, every value under a prefix (`motor.`), or the whole config as TOML |
| `set_config_values` | Values by dotted path, all or nothing; a misspelt key is refused with the keys it may have meant |
| `config_diff` | What differs from the machine's default, or from another session |
| `check_sizing` | Pass or fail per check and motor: value, limit, `margin_share` (share of the limit left, negative where exceeded) and a one-line meaning, the `unit`, the limit's `source` (catalogue, derived, chosen, estimate, placeholder, not-stated, ...) and `note`; tightest first. `not_judged` lists the checks asked for but not judged, with why; `on_estimates` the checks whose limit is an estimate, a placeholder or not stated; `left_out` the effects of the real machine that are switched off, with their size where it can be worked out at rest. `passed` is true only where no check failed, none was left unjudged and, with `bands=true`, none failed in its worst case (until 14 December 2026 it ignored the last two). `bands=true` adds the range with each estimate alone at its bounds and `worst_ok` |
| `analyze_cycle` | Per motor peak and RMS torque, peak speed, utilisation of the torque-speed curve, thermal utilisation, winding rise, RMS current, energy in and regenerated; more columns on request |
| `run_path` | A path given inline (lines, arcs, splines; the format of a [path file](user-guide.md#run-a-path-and-read-path-error)): duration, path error, tracking error, load per motor |
| `find_motor` | The catalogue search: the top N motors with drive and gearbox, passing and cheapest first, with what each fails and which of its values are estimates |
| `stand_and_profiles` | The stand of profiles under the machine, its weight and lowest frequencies; every catalogue profile there or as the beam |
| `why_this_cycle_time` | Where the cycle's time goes and which single changes help, each simulated; `apply` keeps one as a session |
| `explain_checks` | How each check's value and limit are worked out: the formula, the numbers put in and what each of them is; `check` keeps one |
| `best_order_and_place` | The jobs in the order with the shortest ways, or the best place of the whole task for time, energy or reserve |
| `design_machine` | A machine for a task: dimensions, place, pace and motors searched together, three proposals to keep as sessions |
| `line_of_machines` | Several machines at the same belts, from sessions: parts nobody takes, picks a minute, how busy each is; `size` finds how many are needed, `full_s` simulates them in full |
| `cell_of_robots` | Several robots in one space, from sessions: the smallest distance between two of them with the time and the bodies, and how long each waits for a shared zone |
| `check_project` | A customer's project: every variant held to every requirement, and with `offer` its offer written to the output folder |
| `safety_distance` | How far a light curtain, scanner, two-hand control or guard has to stand from the machine, from its longest stop within the bounds (ISO 13855, edition 2010 or 2024); no safety proof |
| `tolerances` | How far the tool stands off by manufacturing and assembly tolerances, per pose and over the workspace, and which tolerance matters most |
| `stopping_time` | Time and way of a stop, as configured and at the worst within the bounds |
| `performance_level` | The performance level the stop function needs and reaches (ISO 13849-1:2023); no safety proof |
| `contact_limits` | How fast the tool may hit a person per body region, where the cycle is faster, and the time it would take held to it; an estimate, no replacement for the measurement |
| `cables_and_cabinet` | Motor cables, voltage drop, supply, breaker, short circuit, harmonics and the cabinet's warmth from the cycle's currents |
| `supply_networks` | The mains and the 24 V network over time: dip, outage, all axes at once, supply, fuses, cables, short circuits and whether the brakes open |
| `strength_of_parts` | Buckling of struts, fatigue of welds, bolted joints and the stand's members on the cycle's forces, each as the share of what it bears; the parts are the config's `[strength]` |
| `full_physics` | The cycle with every physical effect on, against the config as it is: which checks change, what each effect does alone, and what could not be switched on |
| `calibrate_geometry` | The table of tool poses to measure, and from the filled one the real dimensions and motor zeros |
| `optimise_cycle` | A shorter cycle that passes every check: cycle time before and after and the settings changed, as values `set_config_values` takes |
| `loop_margins` | Per motor the velocity loop's crossover, phase and gain margin, peak sensitivity at each pose the cycle stops at; failing rows first, then the smallest phase margin; `top` caps the rows |
| `stability_of_all_loops` | Stable or not with all loops closed, and by how much every gain and phase may change at once |
| `made_with` | What a session's results rest on: commit of the program, hashes of config, catalogue and named files, every assumed value |
| `positioning_accuracy` | ISO 230-2 per axis and ISO 9283 at the tool (simulated); with `bands` each figure's lowest and highest value |
| `sensitivity` | Which uncertain values move the results most (one at a time, or Morris / Sobol' over all bounds): what to measure first |
| `list_faults` | Every fault the machine takes (part and kind), whether this config takes it, and if not why: the effect to switch on, the config values it lacks, or that the failure is not modelled |
| `tool_capability` | What the motors can do at the tool in a pose: speed, acceleration, force and the drives' stiffness along x, y and z, the least and the most in any direction, and in words how the ways compare |
| `inject_fault` | Adds a fault (part, kind, severity, start, ramp) to the session's config list, as `--fault`: faults there layer, so the same fault again compounds and severity 0 does not clear one (`clear_faults` does), unlike Python's `Sim.inject_fault`, which replaces; refused in words, with nothing changed, where the machine cannot take it |
| `clear_faults` | Takes every fault out of a session |
| `run_with_faults` | Runs the cycle (or a path) and says what each fault did: its severity now, whether the run reached its start, and whether a drive's monitoring tripped after it (which monitor, which motor, how long after) |
| `find_part` | Every catalogue part of one kind (coupling, brake, pinion, rack, valve, cup, ejector, bearing, chain) in place of the session's on its cycle, the passing ones first, the lightest at the top; why the machine does not take one, and what is estimated |
| `write_report` | The sizing report as HTML or PDF, into the output folder under a file name ending in `.html` or `.pdf`; `no_check_failed` (until 14 December 2026 `every_check_passed`, which it never said: a check not judged is no failure) |
| `export_cad` | The machine's bodies as STEP, GLB or 3MF, into the output folder |
| `export_for` | The machine, its cycle or its results for Excel, MuJoCo, ROS 2, KUKA KRL, ABB RAPID or G-code, by the file's ending, into the output folder |
| `linear_model` | The mechanics as a linear model for MATLAB (.m) or Python (.py), into the output folder |
| `error_budget` | What the tool's error is made of at the worst stop and in the worst moment of a move, and what one change would bring |
| `learn_cycle` | A repeated cycle's error learnt away pass by pass, the checks judged with the correction |
| `export_shell` | The machine as an Asset Administration Shell with its FMU (`.aasx`), into the output folder |
| `export_fmu` | An FMI 2.0 or 3.0 FMU, into the output folder under a file name ending in `.fmu`, carrying the sim-fmi library the operator set up |
| `diagnose_faults` | Which signal shows the session's faults best and where in it to look, from the cycle with them and without them; it reads no recording |
| `signals_of_run` | The course of up to 10 signals over a cycle, a path or a move: at most 200 samples each, with least, greatest and RMS value |
| `effect_on_and_off` | What one physical effect does to every signal of the cycle |
| `parts_list` | The catalogue parts a session names: count, maker, mass, what is an estimate, and with your price list what they cost |
| `workspace_map` | Where a parallel machine reaches and how well it moves there: condition number and acceleration, at most 41 nodes a side |
| `gear_ratio` | The gear ratio or pulley radius that suits the cycle, each value simulated |
| `compare_machines` | One task on several machines, the motors searched on each |
| `tune_loops` | The largest velocity gains that keep the margins at every pose, with notches; `save_as` keeps the tuned config |
| `loop_response` | Rise time, overshoot and bandwidth per axis, a step's course, or a frequency response |
| `resonances` | Natural frequencies and dampings over an axis's stroke |
| `drive_parameters` | The drive settings with the SINAMICS parameter that takes each |
| `replay_recording` | A drive trace's setpoints through the simulator: how far the model is from the real machine. The file lies in the input folder |
| `fit_recording` | Inertia, friction and stiffness from a trace or a measured sweep in the input folder |
| `identify_drive_train` | One motor's inertia, friction and resonance from its own trace in the input folder, without a model |
| `measure_machine` | The runs to drive on a real machine, and from their recordings how exact the matched model is |

`session` takes a session's name or a machine id (its default config, not stored).

### Files: the output folder

A tool is called by a model, and a model can be steered by what it reads (a web page, a file, a message: prompt
injection). So the two tools that write files write only where the operator, who starts the server, says:

| Variable | Effect |
| --- | --- |
| `KINEMATICS_SIM_MCP_OUT_DIR` | The output folder (created if missing). Default: `kinematics-sim-output` in the server's working directory, which is wherever the client starts it: set it |
| `KINEMATICS_SIM_MCP_IN_DIR` | The input folder: the only place a machine file, a recording, or a file named by a config value may be read from (see below). Unset, only machine files are readable, from the server's working directory |
| `KINEMATICS_SIM_MCP_CATALOG` | A catalogue folder in place of the built-in one, as `sim-cli --catalog` |
| `KINEMATICS_SIM_MCP_CATALOG_EXTRA` | A folder with your own parts over the catalogue, as `sim-cli --catalog-extra` |
| `KINEMATICS_SIM_MCP_OVERWRITE` | `1` lets a tool replace an existing file; otherwise an existing name is refused |
| `KINEMATICS_SIM_FMI_BINARIES` | The sim-fmi libraries an FMU carries (`sim_fmi.dll`, `libsim_fmi.so`, `libsim_fmi.dylib`), separated by `;` on Windows and `:` elsewhere. Without it, as `sim-cli fmu` does, this platform's library beside a `sim-cli` on `PATH` (a release ships them together; `cargo build -p sim-fmi --release` builds it) |
| `KINEMATICS_SIM_MCP_TIMEOUT_S` | Seconds before a call is given up (default 900) |

The model gives a file name, or a relative path inside the folder (`variants/gantry-3kg.html`). A name that leads out
of the folder is refused: `..`, an absolute path, a drive (`C:x.html`), a network path, a link or junction inside the
folder that points out of it. So is a name with another extension, and an existing file unless overwriting is allowed.
The result gives the full path written, to show the user. The FMU's binaries never come from the call.

### Files: the input folder

The same holds for reading. A few config values name a file the simulator opens when the machine is built: any key
ending in `_file` (`arm.urdf_file`, a cam's `table_file`). Through `create_session` and `set_config_values` a model
may leave such a value empty or at the machine's own default (the built-in URDF names), or name a file of at most 5 MB
inside the folder in `KINEMATICS_SIM_MCP_IN_DIR`. That is checked after resolving the path and before any value is assigned, so a
refused path is never opened; `..` and links out of the folder are refused, and a network path by its name alone. A
relative path is the server's working directory's. File settings inside tables, lists of any depth and a task's `set`
lines count too: the simulator's own reader lists them, and the finished config is asked again before it becomes a
session. Anything else gets one fixed refusal that does not say whether the file exists. The CLI and the app read any path.

Your own machines (`create_session` with `machine_file`) come from the same folder, or from the server's working directory
where the folder is not set: a `.toml`, `.json` or `.urdf` file of at most 5 MB, named relative to it. `..`, links out of the folder and any
other file are refused with one message. The files a machine file names (`arm.urdf_file`, `table_file`) need the folder to be
set, as above. The tools only read a machine file; none writes one.

The recordings of a real machine (`replay_recording`, `fit_recording`, `identify_drive_train`, `measure_machine`) come from
the same folder, named relative to it, with the same limit and the same refusal. Without the folder these tools read nothing.
Which command of `sim-cli` each tool stands for is in the [table of the front ends](integrations.md#which-front-end-has-what).

The resource `kinematics-sim://limits` is a summary of [what it can and cannot tell you](overview.md#what-it-can-and-cannot-tell-you);
the prompt `size_a_motor` (argument: a description of the machine) walks a model through describe, configure,
analyse, check, search, bands and sensitivity.

### A worked example

What a conversation in Claude Code looks like with the server added (the tool results are real, trimmed; the model's
wording is an example):

> **You:** The T-gantry from the simulator with 3.5 kg instead of 2 kg: do the motors still pass?

The model calls `create_session {"name": "heavier", "machine": "t-gantry"}` and then
`set_config_values {"session": "heavier", "values": {"mass.paylod_kg": 3.5}}` with a typo. The server refuses:

```text
Error executing tool set_config_values: nothing was changed. mass.paylod_kg: Configuration has a value this
machine does not know: mass.paylod_kg (did you mean mass.payload_kg, mass.z_axis_kg, mass.carriage_kg?)
```

It retries with `mass.payload_kg`, then calls `analyze_cycle {"session": "heavier"}`:

```json
{"motors": [{"motor": "a", "cycle_s": 6.08, "peak_torque_nm": 0.6213, "rms_torque_nm": 0.1871,
             "peak_speed_rad_s": 201.6, "utilisation": 0.1640, "thermal_utilisation": 0.1473,
             "winding_rise_k": 1.57, "rms_current_a": 0.4161, "energy_in_j": 95.9, "energy_regenerated_j": 12.5},
            {"motor": "b", "peak_torque_nm": 0.4592, "thermal_utilisation": 0.1319, "...": "..."}],
 "notes": "utilisation and thermal_utilisation above 1 fail. ... Only one machine (a ball screw bench) was measured; ..."}
```

and `check_sizing {"session": "heavier", "bands": true, "top": 3}`:

```json
{"passed": true, "failed": [], "worst_case_failed": [], "not_judged": [],
 "on_estimates": ["belt-tension", "belt-tooth-load", "...", "dc-link-energy", "..."],
 "rows": [{"check": "dc-link-energy", "motor": "a", "meaning": "Largest braking into the DC link [J]",
           "value": 6.205, "limit": 6.205, "ok": true, "low": 6.205, "high": 6.205, "worst_ok": true,
           "unit": "J", "source": "placeholder", "note": "link-full", "margin_share": 0.0},
          {"check": "dc-link-overvoltage", "motor": "a", "meaning": "Highest DC link voltage [V]",
           "value": 224.7, "limit": 257.6, "ok": true, "worst_ok": true, "unit": "V", "source": "estimate",
           "margin_share": 0.1277, "...": "..."}],
 "row_count": 41, "rows_left_out": 38,
 "notes": "margin_share: share of the limit left (negative: exceeded by). ... worst_ok judges each estimate alone at its bounds, one at a time (not the worst corner of all at once). ..."}
```

> **Model:** No check fails: with 3.5 kg each of the 41 checks passes, also with each estimated value alone at
> its bounds (one at a time, not the worst corner of all of them at once; `sim-cli verdicts --bands --worst` searches
> that). The braking energy's limit is a
> placeholder. The motors are
> lightly loaded (motor A at 17 % of its torque-speed curve and 15 % thermally); the rows closest to their limits are
> the DC link's (the braking fills the link and the resistor takes the rest; voltage 13 % below its limit), not the
> motors.
> These numbers rest on estimated friction, damping and stiffness (this default config is a placeholder machine, not
> a product), so treat them as a comparison with the 2 kg case rather than as a guarantee.

Asked for a smaller motor, it calls `find_motor {"session": "heavier", "series": "1FK2", "top": 2}`: all 28 candidates
of the series pass, the lightest first, 1FK2203-2AK with the drive 6SL3210-5HE10-4UF0 (1.16 kg, tightest check
`gearbox-radial-load` at 0.43, three of its values `estimated`).

### Tests

`crates/sim-py/tests/test_mcp.py` drives the server through the SDK's own client, in process for every tool and once
over stdio as a client starts it (`python -m kinematics_sim.mcp`): on the first two machines of the registry (the
T-gantry and the single axis) it checks the tools against the module's own results (verdicts, analysis, path error,
search order, margins, accuracy), the sessions and the diff, the refusal of a misspelt key with the key meant, the
all-or-nothing set, a path that leaves the travel range, the report and the FMU written into the output folder (and
`..`, an absolute path, another extension, an existing file and, where the system lets a test make one, a link out of
the folder refused; the FMU's library only from the operator's variable), the timeout, the resource and the prompt. 10 tests pass on Windows with CPython 3.14 and `mcp` 2.3.0 in about 3 minutes (16 November 2026).

Not tried: the server in Claude Desktop, Cursor or another client's own process (the tests use the SDK's client, as
the clients do, but not the clients themselves); Linux and macOS; Python 3.10 to 3.13; the HTTP transports.

## Using sim-cli from a coding agent

An agent with a shell (Claude Code, Cursor, Codex) can run `sim-cli` from a [release](install.md) or a build
(`cargo build -p sim-cli --release`, then `target/release/sim-cli`). What it needs to know:

- **Output:** results are CSV on standard output, one header line, units in the column names (`peak_torque_nm`,
  `winding_rise_k`); messages, warnings and summaries (thermal start, accuracy figures, search time) go to the error
  stream. `--out FILE` writes the CSV to a file instead.
- **Exit codes:** 0 when the command ran and everything it judged passes; 1 when it ran and printed a failing row
  (`verdicts`, `margins`, `stop`, `accuracy`, `report`): the table is whole, read it for which check says `FAIL`, and
  do not treat the 1 as a crash; 2 for a refused option, config, key or value, with one line on the error stream saying
  what (`Configuration has a value this machine does not know: mass.paylod_kg`, `This command has no such option: --band`). A result that is
  `inf` or `nan` comes with a note on the error stream: the loop is unstable, `sim-cli margins MACHINE` measures it.
- **Values:** `--set path=value` (repeatable, dotted path as in the [config reference](config-reference.md), a misspelt
  key is refused), `--config FILE` for a whole config, `--motor ARTICLE`, `--gearbox`, `--drive` for catalogue parts.
- **Help:** `sim-cli help` (or `--help`) lists the commands, one to a line; `sim-cli help COMMAND` (or
  `sim-cli COMMAND --help`) prints the options of that command alone, `sim-cli help options` those every command takes,
  `help paths` the path file formats and `help units` the units of the columns; all exit 0. A wrong call names the help
  of its command in one line and exits 2. `sim-cli --version` prints the version and the git commit. The [user guide](user-guide.md) has
  the details.
- **Keep the output small:** write long tables with `--out FILE` and read the head; pick columns with `cut -d, -f...`.
  `run` writes every signal (115 columns on the T-gantry) at every 16th base step: use `--every 160` or more, or
  `analyze` for the summary. Piping into `head` can end `sim-cli` with a "failed printing to stdout" panic once
  `head` closes the pipe: harmless, but write to a file to keep the log clean.

The commands that answer the common questions (outputs from a Windows build of 16 November 2026, trimmed; the times
were taken on a 16-thread machine with other work running and vary with load):

| Question | Command | Time |
| --- | --- | --- |
| Which machines are there? | `sim-cli list` | instant |
| Does it pass? | `sim-cli verdicts t-gantry [--set mass.payload_kg=3.5]` | 5 to 45 s |
| Does it pass with the estimates at their bounds? | `sim-cli verdicts t-gantry --bands` | 80 s |
| How loaded is each motor? | `sim-cli analyze t-gantry` | 5 to 45 s |
| Which catalogue motor? | `sim-cli search t-gantry --series 1FK2` | 15 s |
| How much faster can the cycle be? | `sim-cli optimise t-gantry --runs 8` | 60 s |
| Is the velocity loop stable enough? | `sim-cli margins t-gantry` | 3 s |
| How accurate is it at rest? | `sim-cli accuracy t-gantry --points 3 --repeats 2` | 7 s |
| What should I measure first? | `sim-cli sensitivity single-axis` | 13 s |
| How well does it follow a path? | `sim-cli analyze t-gantry --path corner.path` | 13 s |
| An FMU for Simulink or Modelica | `sim-cli fmu t-gantry --out t.fmu --binary sim_fmi.dll` | 1 s |

```text
$ sim-cli list
t-gantry	T-gantry
single-axis	Single axis
delta-d3	Delta picker (3 arms)
...

$ sim-cli verdicts t-gantry
check,motor,value,limit,result,unit,source,note
motor-peak,a,0.1633,1.000,ok,1,estimate,
motor-thermal,a,2.015,100.0,ok,K,estimate,
motor-s1,a,0.2115,1.270,ok,N m,estimate,
...                                      (40 rows)

$ sim-cli verdicts t-gantry --set mass.payload_kg=40 | grep FAIL
braking-resistor-continuous,b,26.97,20.00,FAIL,W,placeholder,
settling,,0.0003804,0.0001000,FAIL,m,fixed,
brake-reserve,a,0.8804,0.6154,FAIL,N m,estimate,
brake-reserve,b,0.8804,0.6154,FAIL,N m,estimate,
belt-least-tension,,0,0,FAIL,N,chosen,

$ sim-cli verdicts t-gantry --bands
check,motor,value,limit,result,low,high,worst_case,limit_low,limit_high,unit,source,note
(rows below without their last five columns)
motor-peak,a,0.1633,1.000,ok,0.1595,0.1706,ok
motor-thermal,a,2.015,100.0,ok,1.831,2.302,ok
...

$ sim-cli analyze t-gantry --set mass.payload_kg=3.5 --out load.csv
$ cut -d, -f1-7,11 load.csv
motor,cycle_s,peak_torque_nm,rms_torque_nm,peak_speed_rad_s,utilisation,thermal_utilisation,winding_rise_k
a,6.080000,0.621348,0.187122,201.6437,0.1640,0.1473,1.57
b,6.080000,0.459164,0.167545,201.5951,0.1209,0.1319,1.26

$ sim-cli search t-gantry --series 1FK2 --out search.csv
Not simulated (a part the config cannot take, or a cycle that does not run; the reason is in the table): 0 / 28 candidates
$ cut -d, -f2,4,7,9-11 search.csv | head -3
motor,drive,mass_kg,result,tightest_check,tightest_utilisation
1FK2203-2AK,6SL3210-5HE10-4UF0,1.16,ok,settling,0.5090
1FK2103-2AH,6SL3210-5HE10-4UF0,1.18,ok,settling,0.5532

$ sim-cli optimise t-gantry --runs 8
setting,before,after
cycle_s,6.0800,3.6220
dwell_error_peak_m,4.965e-5,5.738e-5
dwell_angle_error_peak_rad,0.000e0,0.000e0
bands_fastest_cycle_s,,3.6220
bands_fastest_fails,,
bands_steps_back,,0
bands_excused,,
axis.x.max_velocity_m_s,0.8,1.44
axis.z.max_velocity_m_s,0.4,0.72
effects.corner_blending,false,true
...

$ sim-cli margins t-gantry
run,motor,crossover_hz,phase_margin_deg,gain_margin_db,peak_sensitivity,peak_frequency_hz,play_margin_db,result
,a,180.1,53.0,9.54,1.826,277.3,,ok
,b,167.9,56.4,9.98,1.743,277.3,,ok

$ sim-cli accuracy t-gantry --points 3 --repeats 2 --out acc.csv
Accuracy along ISO 230-2, axis x [m]: B 2.319e-5, R 2.320e-5, E 5.032e-5, M 3.733e-5, A 5.034e-5 (...)
Accuracy at the tool along ISO 9283, over the axes in metres: AP 6.128e-5, RP 4.185e-7, vAP 2.319e-5 (...)

$ sim-cli sensitivity single-axis | cut -d, -f1-8 | head -3
parameter,value,low,high,peak_torque_low,peak_torque_high,rms_torque_low,rms_torque_high
friction_x.viscous_n_s_m,20.0,10.0,40.0,-0.0425,+0.0860,-0.1386,+0.3021
gearbox.ratio,5.0,4.0,6.0,+0.1551,-0.0981,+0.1568,-0.0943

$ sim-cli analyze t-gantry --path corner.path --out path.csv
$ cut -d, -f1-3,16-18 path.csv
motor,cycle_s,peak_torque_nm,path_error_peak_m,path_error_rms_m,tracking_error_peak_m
a,2.128000,0.597417,1.626e-4,9.360e-5,1.930e-4
b,2.128000,0.278093,1.626e-4,9.360e-5,1.930e-4

$ sim-cli fmu t-gantry --out t.fmu --binary target/release/sim_fmi.dll
```

`corner.path` is [`examples/corner.path`](../examples/corner.path) (a line, an arc and a line). In `sensitivity` the
`_low` and `_high` columns are relative changes (`+0.0860`: 8.6 % more); in `accuracy` the figures are in metres.
Every column is explained in the [user guide](user-guide.md).
