# User guide

One section per task. Each gives the command, what the output means, and the limits that matter for that task. The physics behind it is in the [model reference](model-reference.md); the config keys are in the [config reference](config-reference.md).
Deutsche Fassung: [Benutzerhandbuch](de/benutzerhandbuch.md).

- [First steps: the simple mode](#first-steps-the-simple-mode)
- [Common to all commands](#common-to-all-commands)
- [Size a motor for a cycle](#size-a-motor-for-a-cycle)
- [Check a real catalogue machine](#check-a-real-catalogue-machine)
- [Find the lightest motor](#find-the-lightest-motor)
- [See which unknown parameters matter, and judge with error bands](#see-which-unknown-parameters-matter-and-judge-with-error-bands)
- [Shorten a cycle](#shorten-a-cycle)
- [Size a delta picker](#size-a-delta-picker)
- [Size a linear delta](#size-a-linear-delta)
- [Size a hexapod or a cable robot](#size-a-hexapod-or-a-cable-robot)
- [Size a tripod](#size-a-tripod)

- [Size a winder](#size-a-winder)
- [Run a path and read path error](#run-a-path-and-read-path-error)
- [Programs: G-code and robot programs](#programs-g-code-and-robot-programs)
- [Verdicts, search and optimise on a path](#verdicts-search-and-optimise-on-a-path)
- [Shape the moves](#shape-the-moves)
- [Tune gains and use input shaping](#tune-gains-and-use-input-shaping)
- [Replay a drive trace and fit parameters](#replay-a-drive-trace-and-fit-parameters)
- [See where torque and energy go](#see-where-torque-and-energy-go)
- [Inject faults and wear](#inject-faults-and-wear)
- [Record raw signals, switch the drives off](#record-raw-signals-switch-the-drives-off)
- [Connect a PLC over OPC UA](#connect-a-plc-over-opc-ua)
- [Use the model in Simulink / Modelica via FMI](#use-the-model-in-simulink--modelica-via-fmi)
- [Use the app](#use-the-app)

The examples write `sim-cli` for `cargo run -q --release -p sim-cli --`. All output shown was produced by the commands shown.

## First steps: the simple mode

You know little about motors and drives, and you want to try a machine? Start here. You need no command line and no prior
knowledge. Start the app (`sim-app`). The first time, it opens in the simple mode, with four short tips. If you see many
tabs and plots instead, click **Simple** at the top left.

On the left you see the machine. Drag with the mouse to look at it from all sides, turn the wheel to come closer. On the
right there are three steps.

**1. What do you want to move?** Five pictures stand for five kinds of work: carry, pick, lift, turn, and work on
material. Click one, and cards show which machines can do it and what each is good for. Click a card to take it.

**2. Your task.** Two to five sliders: how heavy is the part, how far does it go, how long may one round take? Each slider
only goes as far as makes sense for this machine. You can also click the number and type. Hold the mouse still over a word,
and you read what it means.

**3. Result.** Press **Start**. The machine runs, and in the background it is worked out whether everything holds: motor,
belt, bearings and so on. Then a traffic light tells you:

- **Green:** it works, day in, day out. Every check was done, and every one passes.
- **Yellow:** nothing is wrong so far, but something could not be checked, or you broke a part and the machine copes. The
  text says which.
- **Red:** it does not work like this. The text says what is wrong and what you can try, for example "The motor gets too
  hot. Try a lighter part, or more time per round."

With a green or yellow light the big figures stand below it: time per round, parts per hour, electricity, its cost per
year, and how far off target the machine is when it stops. With a red light, or while something is broken, there are none:
nobody gets those parts. Put in your own power price and running hours: 0.20 € a kWh and 4000 hours are only a guess.
The figures count what the motors draw. Control, lights and compressed air come on top.

As soon as the first round has run, usually within a second and on the slowest machines after about four, a **first, rough result** appears and says that it is
one: the machine started it cold and has not settled into its rhythm yet, so its light is never green. The final result
follows by itself and takes its place; a bar shows how far it is.

When it is red, press **Make it work**. The app looks for a setting that passes: it repairs what you broke, then it tries
stronger motors, then a slower pace. Your weight, your distance and your pauses stay as they are. It then says what it
changed, and **Undo this change** brings your own setting back. The first setting that works is put in at once; the app
then goes on looking for a better one, a stronger motor or a quicker pace, and puts that in its place if there is one. You
can cancel at any time and keep what is there. If it finds nothing, it says what still fails at the slowest pace and which
sliders to change.

**Break something.** Tear the belt, make a motor weak, let a part jam: one click breaks it, one click repairs it. The
result then says first what the broken part does. Press
**Start again** and watch what happens. Nothing can go wrong for real.

**Show me the details** opens the expert view with the same machine and the same settings, and **Simple** brings you back.
If you changed something in the expert view that has no slider, the simple mode says so at the top, and it still counts.

What to keep in mind: some limits are estimates and not a maker's figures; the simple mode says when that is the case.
The result is good for a first idea. Before you buy or build something, let somebody check it who knows about machines.
The app remembers the mode, your price and your hours.

## Common to all commands

```text
sim-cli COMMAND MACHINE [options]
```

`MACHINE` is `t-gantry` or `single-axis` (`sim-cli list` prints them). Options that every command but `list` takes:

| Option | Effect |
| --- | --- |
| `--machine-file FILE` | In place of `MACHINE`: a machine defined in a TOML or JSON file, wired together from components without Rust code (an FMU of it carries the file). See [machine files](machine-files.md) |
| `--config FILE` | Use this config instead of the machine's default. The EXCT-30 config is `crates/machine-t-gantry/exct-30.toml` |
| `--motor ARTICLE` | Put a motor of the Siemens S210 catalogue into the config, e.g. `1FK2205-4AF`. Sets `parts.motor` |
| `--supply 230v` or `400v` | The supply the motor data is for. Sets `parts.motor_supply`. Default as in the config |
| `--gearbox SIZE-FRAME-RATIO` | Put a catalogue gearbox into the config, e.g. `NRK070-04-5`. Sets `parts.gearbox` |
| `--set path=value` | Change one config value, e.g. `--set mass.payload_kg=3.0`. Repeatable. Applied after the parts, so single values can be set on top of a catalogue part; a drive's installation conditions (`ratings.drive_ambient_c`, `drive_altitude_m`, `drive_pulse_frequency_hz`) before them, as the drive is derated when it is put in. A key the config has not got is added where a config file may have it: a motor's own value in `[drive.<id>]` and the other per-motor tables (`--set drive.b.velocity_kp_nm_s_rad=0.05`), or a key a file may add (the ratings beyond the default, these conditions); any other is refused with the nearest key |
| `--resize key=value` | Change a dimension together with what hangs on it (masses, inertias, stiffnesses, dampings), e.g. `--resize geometry.upper_arm_m=0.5`. Repeatable; before `--set`. For a machine with laws of size, today the three-arm delta: see [Size a delta picker](#size-a-delta-picker) |
| `--out FILE` | Write the CSV to a file instead of standard output. The file is written beside the target and moved over it when the command has its result, so a failing command leaves an existing file as it was |
| `--lang en` or `de` | Language of messages. The CSV headers are not translated |
| `--catalog DIR` | Read the component catalogue from DIR, a copy of [`catalog/`](../catalog) of the same schema version, instead of the one built in; every table of the built-in catalogue must be there (a copy older than a table is refused, naming the file), and a table with a missing column or a short row is refused, naming the file and the column or line (see [catalogue](catalogue.md)). `sim-app` takes it too |
| `--catalog-extra DIR` | Your own parts over the catalogue (see "Your own parts" below) |

Rules that are easy to trip over:

- `--set` only changes values that exist. A misspelt key is refused and the nearest key is named where one is close (`Configuration has a value this machine does not know: mass.cariage_kg (did you mean mass.carriage_kg?)`), and so is a value of the wrong type. A value out of range is shown with its path and value, and with the limit where a mass, radius, stiffness, damping, payload or other shared reading of the config refused it (`Configuration value is out of range: mass.payload_kg = -5 (must not be negative)`, or `(must be above 0)`, or the finite-number limit of at most 1e15); a check made elsewhere shows the value only.
- `--motor`, `--supply` and `--gearbox` need a `[parts]` table in the config. All three shipped configs have one.
- Every option except `--cycle`, `--time-optimal`, `--bands` and `--worst` takes a value. An option without its value is refused (`This option needs a value: --time`), and so is an option the command does not know, such as a misspelt one (`This command has no such option: --cylce`). A number has to be finite: `--time inf` is refused. A value may also follow an equals sign: `--time=0.5`.
- A word the command does not take is refused, with the option it was near (`run single-axis cycle`: `did you mean --cycle?`); a command judges one machine at a time. So is a file whose ending does not say what is written into it: a report ends in `.pdf`, `.html` or `.htm`, a table in `.csv` or, as an Excel workbook, in `.xlsx`.
- `--cycle`, `--move`, `--trajectory` and `--path` exclude each other (`Only one of these options can be given at a time: --cycle --move`).
- A config file may only have keys that the machine's default config has: a misspelt key is refused (`Configuration has a value this machine does not know: mass.cariage_kg`, after the file and the line). The exceptions are `[bounds]`, which has its own check, and `ratings.pulley_max_torque_nm`.
- Numbers are checked when a config is read. NaN and infinity are refused for every value, a negative number where the quantity cannot be negative (a payload, a damping, a backlash, the belt pretension), and a start pose outside the axis ranges. The message names the key: `Configuration value is out of range: gearbox.backlash_rad`.
- A failure prints one line on the error stream and exits with code 2.
- `sim-cli help` lists the commands, one to a line, in the language of `--lang`; `sim-cli help COMMAND` (or `sim-cli COMMAND --help`) prints the options of one command, `sim-cli help options` those every command takes, `sim-cli help paths` the path file formats and `sim-cli help units` the units of the columns. A call with wrong or missing arguments names the help of its command. `sim-cli --version` (or `-V`) prints the version and the git commit.
- Exit codes: 0 when the command ran and everything it judged passes, 1 when it ran and printed a failing row (`FAIL` in the result column of `verdicts`, `margins`, `report`'s checks, `replay --tolerance` and `fit --within`, or among the verdicts `stop` and `accuracy` print on the error stream) or `analyze` ran into a trip of the drives and its figures end there, 2 for a usage or config error. The table is printed in full before the code is 1, so a script can read the rows and test the code. The overhead crane's default config fails `residual-sway` on purpose, so `verdicts` exits 1 on it.
- A result that is not finite (an unstable loop gives `inf` or `nan`, and so does a winding that heats up without end) is named on the error stream after the table: run `sim-cli margins MACHINE` to measure the loops.
- If the axis limits ask more of a motor than the drive data allows, commands that start a simulation directly (`run`) print a warning on the error stream and carry on:

  ```text
  $ sim-cli run t-gantry --set axis.x.max_velocity_m_s=2.0 --time 0.01 --out x.csv
  The axis limits ask for more motor speed than the drive allows: Motor A: 603.1848 > 542.7680
  The axis limits ask for more motor speed than the drive allows: Motor B: 603.1848 > 542.7680
  ```

  The check compares the motor speed at the highest axis speeds with the motor's highest speed `drive.max_speed_rad_s`, and the rigid-model torque at the highest axis accelerations with the torque motor and drive give at that speed, for every combination of axis directions.

### Where does this result come from?

Six months later nobody knows which config a table was made from. So the program writes it down:

- Beside `--out result.csv` lies `result.csv.source.toml`: the program's version and git commit (`modified = true` if its source had been changed
  since), the command, the SHA-256 of the config's values and of the catalogue, how many of the config's numbers
  have which source (`[sources]`: catalogue, derived, chosen, estimate, ...), every value that is an estimate or a placeholder, and the
  effects that were off. A report has the same on a page of its own.
- `sim-cli --version` prints the commit. A program built without git says so.
- `sim-cli bundle result.zip verdicts t-gantry --config mine.toml` runs a command and packs everything into one zip (or folder): the files it read, the config
  with the catalogue's parts put in, the catalogue rows used, and the results.
- `sim-cli rerun result.zip` runs it again and says for each result whether the figures are the same: exit code 1 if one differs, with how many
  values and by how much at most. If the program or catalogue is another one than then, it says so. The run is held to the bundle's own folder: a
  full path, a drive, a network path, `..` out of it or a link is refused before anything is opened, wherever the name stands. So is a bundle
  with a `.toml` or `.json` that cannot be read.
- `bundle` lists every file it takes in. Look through the list before you pass the bundle on, above all if the config came from someone else: a
  file it names goes with it.
- A file named by the config that is larger than 100 MB, or is no regular file, is not hashed; the result says so (`not_hashed`).

### An older config file

A file of an older version is read as this version writes it. Every change is named, for instance
`An older file, a value has a new name: mine.toml: tool_gearbox -> gearbox.4`. Effects and values that did not exist yet are set so that the
simulation does what it did before. `sim-cli upgrade mine.toml` writes the file in its new form with your comments, `--out OTHER` to another file.
That holds for configs, machine files, tasks, projects, lines and the app's settings. A file from a newer version is refused: update the program.

## Size a motor for a cycle

The cycle is the list of `[[cycle.segment]]` in the config: target pose, dwell time, and whether the payload is attached on arrival. Edit a copy of the config to change it; `--set` cannot edit the cycle.

```text
$ sim-cli analyze t-gantry
Thermal start: warm, at the rises the cycle settles at; largest change of a rise over the measured pass 0.000 K
motor,cycle_s,peak_torque_nm,rms_torque_nm,peak_speed_rad_s,utilisation,thermal_utilisation,belt_tension_min_n,belt_tension_max_n,rms_current_a,winding_rise_k,energy_in_j,energy_regenerated_j,peak_regenerated_power_w,largest_regeneration_j,path_error_peak_m,path_error_rms_m,tracking_error_peak_m,dwell_error_peak_m,path_angle_error_peak_rad,path_angle_error_rms_rad,tracking_angle_error_peak_rad,dwell_angle_error_peak_rad,cubic_mean_torque_nm,braking_resistor_energy_j,braking_resistor_mean_power_w,dc_link_peak_voltage_v,belt_slack_time_s,radial_load_peak_n,guide_load_peak_n,guide_life_km,mains_energy_j,guide_life_h,pulley_bearing_life_h,gearbox_life_h,belt_tooth_utilisation,gearbox_gearing_life_h,motor_bearing_life_h,housing_rise_k,drive_overload,torque_unit,speed_unit
a,6.080000,0.783081,0.285983,201.3754,0.2090,0.2252,156.28,282.08,0.2684,3.71,233.700,2.293,25.83,1.341,1.276e-4,6.899e-5,1.936e-4,8.174e-5,0.000e0,0.000e0,0.000e0,0.000e0,0.346461,0.000,0.000,572.60,0.0000e0,5.4369e2,1.8794e2,4.8945e8,0.000,5.1588e8,3.3234e4,3.9083e11,1.8834e-1,,,0.00,0.0000,N m,rad/s
b,6.080000,0.697947,0.269102,201.3875,0.1862,0.2119,156.28,282.08,0.2525,3.28,214.714,2.989,33.76,1.993,1.276e-4,6.899e-5,1.936e-4,8.174e-5,0.000e0,0.000e0,0.000e0,0.000e0,0.320162,0.000,0.000,587.77,0.0000e0,5.4369e2,1.8794e2,4.8945e8,0.000,5.1588e8,3.3168e4,6.0082e11,1.5704e-1,,,0.00,0.0000,N m,rad/s
```

The simulator starts the cycle, lets the first pass go by, and measures the second. One row per motor. Columns that describe the machine, not one motor, repeat in every row.

| Column | Unit | Meaning |
| --- | --- | --- |
| `cycle_s` | s | Duration of the measured pass |
| `peak_torque_nm` | N m | Highest absolute motor torque (from the winding current, at the motor shaft) |
| `rms_torque_nm` | N m | RMS of the motor torque over the pass |
| `peak_speed_rad_s` | rad/s | Highest absolute motor speed |
| `utilisation` | fraction | Highest ratio of the torque the velocity loop asks for (before the torque limit) to the torque the torque-speed curve leaves at that speed. Above 1 the cycle asks for more than the curve gives: the drive sits on its torque limit and the axis falls behind |
| `thermal_utilisation` | fraction | RMS torque over `drive.rated_torque_nm`. For information; the verdict `motor-thermal` judges the winding rise, which rests on `motor.rated_current_a` |
| `belt_tension_min_n`, `_max_n` | N | Lowest and highest tension of any belt section, looked at once per millisecond. Machine-wide |
| `rms_current_a` | A | RMS winding current |
| `winding_rise_k` | K | Temperature rise the winding settles at if this cycle repeats for long |
| `energy_in_j` | J | Electrical energy the winding drew while the power was positive |
| `energy_regenerated_j` | J | Energy fed back while braking |
| `peak_regenerated_power_w` | W | Highest power fed back |
| `largest_regeneration_j` | J | Most energy fed back in one braking (one unbroken stretch of negative power) |
| `path_error_peak_m`, `_rms_m` | m | How far the tool was from the path its setpoint drew, in the axes in m (its place). Machine-wide |
| `tracking_error_peak_m` | m | The peak [tool position error](model-reference.md#tool-position-error): how far the tool was from where its plan was at the same moment, in the axes in m. Machine-wide |
| `dwell_error_peak_m` | m | Most the tool was off its target in the second half of a dwell, in the axes in m. Machine-wide |
| `path_angle_error_peak_rad`, `_rms_rad`, `tracking_angle_error_peak_rad`, `dwell_angle_error_peak_rad` | rad | The same three of the axes in rad (the tool's turn: the D4's c, the SCARA's c, an arm's orientation or its joints, the table), apart: metres and radians are never added. 0 on a machine without such an axis. Machine-wide |
| `cubic_mean_torque_nm` | N m | Cube root of the mean of torque cubed, weighted with speed, of the motor torque. The check `gearbox-continuous` takes the same mean of the gearbox output torque |
| `braking_resistor_energy_j` | J | Energy the simulated braking resistor burned. 0 without `effects.dc_link` |
| `braking_resistor_mean_power_w` | W | That energy over the cycle time |
| `dc_link_peak_voltage_v` | V | Highest DC link voltage. Stays at `drive.bus_voltage_v` without `effects.dc_link` |
| `belt_slack_time_s` | s | Time any belt section spent without tension. Machine-wide |
| `radial_load_peak_n` | N | Highest pull of the belt on a pulley shaft. Machine-wide |
| `guide_load_peak_n` | N | Highest load on the guide with the highest equivalent load. Machine-wide. Empty, with the three guide columns, where the model puts no load across any guide (a vertical axis without an overhang, as the induction lift: it read 0 and both lives `inf` until 14 December 2026); the error stream says so, and `guide-load` and `guide-life` are not judged |
| `guide_life_km` | km | L10 = (C / P)³ · 50 km for that guide. Empty without `ratings.guide_dynamic_load_rating_n` |
| `mains_energy_j` | J | With `effects.regenerative_supply`: energy the line module fed back into the mains over the pass (after its efficiency); what is drawn is not in it (`energy_in_j`). 0 without |
| `guide_life_h` | h | `guide_life_km` over the mean speed of that guide's axis. Machine-wide |
| `pulley_bearing_life_h` | h | Rating life of the bearing that takes the belt's pull on this motor's pulley shaft: (C / P)³ · 10⁶ / (60 n), C = `ratings.pulley_bearing_load_rating_n`, P the cubic mean of the radial load weighted with the speed, n the pulley's mean speed in r/min; times ISO 281's a_ISO for lubrication and contamination where the config has the four values it needs |
| `gearbox_life_h` | h | Life of the gearbox's planet bearings by Siemens' formula, 20000 h · (n2B / n2) · (M2N / M2eq)^(10/3). Empty without `ratings.gearbox_rated_torque_nm` and `gearbox_reference_speed_rpm` (the EXCT-30 has no gearbox) |
| `belt_tooth_utilisation` | fraction | The belt's tooth load on this motor's pulley over what its teeth allow at the pulley's speed (Megadyne's method, with `ratings.belt_service_factor`), the highest over the cycle. Not a life: no belt maker publishes one |
| `gearbox_gearing_life_h` | h | Life of the gearbox's gearing from the torque above its rated torque (Palmgren–Miner on Siemens' two torque figures). Empty where the cycle never takes the gearbox above `ratings.gearbox_rated_torque_nm` |
| `motor_bearing_life_h` | h | Life of the motor's bearings under the belt's pull. Only where the pulley sits on the motor shaft (`ratings.motor_bearing_load_rating_n` set, no gearbox); of the shipped configs only the EXCT-30 has it |
| `housing_rise_k` | K | With `effects.motor_thermal_nodes`: the rise the motor's stator and housing settle at, the winding's times the housing's share of the thermal resistance; 0 without |
| `drive_overload` | 1 = rated current held | With `effects.drive_overload`: the highest the drive's thermal image (i²t) reaches when the cycle repeats for long; 0 without |
| `torque_unit`, `speed_unit` | | The unit of the torque and speed columns: `N m` and `rad/s`, on a linear motor `N` and `m/s` |

The exact definitions are in the [model reference](model-reference.md#analysis-quantities).

`--points FILE` also writes the operating points, one per millisecond and motor (`motor,speed_rad_s,torque_nm`), for plotting over the torque-speed curve.

Then judge the cycle:

```text
$ sim-cli verdicts t-gantry
Thermal start: warm, at the rises the cycle settles at; largest change of a rise over the measured pass 0.000 K
check,motor,value,limit,result,unit,source,note
motor-peak,a,0.2090,1.000,ok,1,derived,
motor-thermal,a,3.712,100.0,ok,K,catalogue,
motor-s1,a,0.2860,1.270,ok,N m,catalogue,
motor-speed,a,201.4,542.8,ok,rad/s,derived,
drive-current,a,0.2684,1.200,ok,A,catalogue,
drive-peak-current,a,0.7380,4.200,ok,A,catalogue,
gearbox-radial-load,a,536.5,1600,ok,N,catalogue,
gearbox-continuous,a,0.7969,110.0,ok,N m,catalogue,
gearbox-input-speed,a,1923,7000,ok,rpm,catalogue,
gearbox-peak,a,2.132,176.0,ok,N m,catalogue,
pulley-bearing-life,a,33234,20000,ok,h,catalogue,
gearbox-life,a,390827677228,20000,ok,h,catalogue,life-above-1e6-h
belt-tooth-load,a,0.1883,1.000,ok,1,catalogue,
dc-link-energy,a,1.342,11.15,ok,J,estimate,
dc-link-overvoltage,a,572.6,820.0,ok,V,catalogue,
...
settling,,0.00008174,0.0001000,ok,m,fixed,
brake-reserve,a,0.1391,2.031,ok,N m,catalogue,
brake-reserve,b,0.1391,2.031,ok,N m,catalogue,
belt-tension,,282.1,1805,ok,N,catalogue,
belt-least-tension,,156.3,0,ok,N,chosen,
self-collision,,0.02499,0,ok,m,chosen,
guide-load,,187.9,23470,ok,N,catalogue,
guide-life,,515883141,20000,ok,h,catalogue,life-above-1e6-h
thermal-warm-start,,0.00002383,0.1000,ok,K,fixed,
These checks rest on a limit that is an estimate, a placeholder or a value no tag names: dc-link-energy. Run with --bands to see whether they hold with the uncertain values at their bounds; a value without bounds in [bounds] is tested at its own value only.
```

The last three columns (added 13 December 2026, after the five a script may already read) say what a row rests on:

- `unit`: of value and limit (the table below; `1` is a share or a count). A machine's own check takes its signal's unit.
- `source`: where the limit comes from, the weakest of the values behind it (for a life the load rating the life is
  worked out from; the required life itself is a requirement), as the config's comments tag them: `catalogue` (a
  maker's document, or brought by a part named in `[parts]`), `cad`, `derived` (worked out from printed values, as a 1FK2
  motor's winding), `fixed` (by what the check is: the curve's share 1,
  no tooth jump; or a requirement, `[requirement]`: the required life), `chosen` (a design decision of the machine: geometry, task, gains), `set` (`--set`), `not-stated`
  (no tag), `estimate` (also a comment naming both catalogue and estimate) or `placeholder` (a comment calls it one). A
  gearbox rating that a catalogue gearbox named in `[parts]` does not bring is kept from the file and judges the new
  gearbox: `estimate`. A pass with `estimate` or `placeholder` there is no pass on catalogue data.
- `note`: ids joined by `;`. `life-above-1e6-h`: a life above 10^6 h (114 years). The number is kept in the CSV, but it
  only says the part does not wear out on this cycle: the rating formulas were not fitted that far out, so the report,
  the app and the browser show "> 1e6" and no margin. `link-full`: `dc-link-energy` at its limit with a braking
  resistor to take the rest, which is no figure "at its limit". `within-numerical-error`: see `--numerics` below. `fails-within-bounds` and `only-at-bounds`: see the
  error bands below. `check-note-<check>`: the machine's own words, e.g. the crane's `rope-min-tension`, whose value is
  the shortfall below the least rope tension in N, not the tension.

On the error stream come the checks the config asks for that were not judged, each with why: a rating missing beside
others of the same check (a config with `required_life_h` and a gearbox's rated torque but no
`gearbox_reference_speed_rpm`, as the winder's until 14 December 2026: `gearbox-life (unwind): not judged: needs
ratings.gearbox_reference_speed_rpm`), no axis
of the kind (`settling` on the six-axis arm, which has no axis in m), no dwell in the pass (`settling` on a conveyor
config, whose grip follows the belt: until 14 December 2026 it read 0 against the tolerance, ok), no motion of the
setpoint (`tracking`), or judged only by `sim-cli stop`
(`stopping-distance`, `brake-work` and, with the DC link simulated, `stop-dc-link`, where the config rates the stop).
`self-collision: cannot happen: ...` is an answer, not a gap: the machine cannot run into itself by its construction (one
carriage on one straight guide, one part on one axle), and the line says why. A check none of
whose ratings the config has is not asked for and not listed; nor is `gearbox-life` for a strain wave gear, which
`strain-wave-life` judges. A check not judged is no failure: the exit code stays 0 for it, and where it could be judged
here and is not (a rating missing, or judged by `sim-cli stop` alone) `report` says "no check fails, N not judged" in
place of "every check passes"; a check the machine or its cycle has nothing to judge for is listed but not counted. Then, without `--bands`, the checks whose limit is an estimate, a
placeholder or a value no tag names, which a run with `--bands` tests at their bounds (a value without bounds in
`[bounds]` at its own value only).

Last come the effects of the real machine the result leaves out because the config has them off, with the size of each that
can be worked out at rest: at the tool against the settling tolerance (the beam's sag, half the play, half the lost
motion), at the motor against its rated torque (the gearbox's drag, the shaft's breaking away). The others are named
without a size: `sim-cli full-physics` runs the cycle with them. `analyze` says the same; the report has it after the
checks, the app in the cycle's table, Python as `left_out`, MCP in `check_sizing`.

| Check | Value | Limit | Unit |
| --- | --- | --- | --- |
| `motor-peak` | `utilisation` (the torque asked for, not the torque delivered) | 1 | fraction |
| `motor-thermal` | `winding_rise_k` (with `effects.motor_thermal_nodes` the winding node's, which settles where the one node does) | `motor.rated_temperature_rise_k` | K |
| `motor-s1` | `rms_torque_nm` at the cycle's mean speed, as Siemens sizes a cycle | the S1 curve there: the maker's graph (`motor.s1_curve_*`, which a named S210 motor brings), else the static torque k_t `motor.stall_current_a` at standstill, straight to `drive.rated_torque_nm` at the rated speed | N m |
| `motor-speed` | `peak_speed_rad_s`, where the config gives `drive.max_speed_rad_s` (a catalogue motor sets it) | `drive.max_speed_rad_s` | rad/s |
| `drive-overload` | `drive_overload`, with `effects.drive_overload` only | the image's trip level, r² − (r² − 1) exp(−`ratings.drive_max_current_time_s` / `drive_overload_time_constant_s`), r = maximum over rated current | 1 = rated current held |
| `pulley-torque` | peak of the torque at the gearbox output (signal `gearbox.<motor id>.output_torque`) | `ratings.pulley_max_torque_nm` | N m |
| `gearbox-continuous` | cubic mean of the torque at the gearbox output, weighted with speed | `ratings.gearbox_rated_torque_nm` | N m |
| `gearbox-input-speed` | peak motor speed | `ratings.gearbox_max_input_speed_rpm` | r/min |
| `gearbox-thermal-speed` | the cycle's heat-equivalent motor speed, (mean of \|n1\|^(5/3) with the dwells)^(3/5): the steady speed at which the gear's drag (∝ n^(2/3), Palmgren) makes the same heat; at least the time mean the makers average. n1N holds at T2N and 20 °C ambient, for the duty its maker rates (cyclic S5 for WITTENSTEIN, S1 for Neugart; see the catalogue guide); a warmer place is not charged | `ratings.gearbox_rated_input_speed_rpm` (n1N) | r/min |
| `gearbox-peak` | peak of the torque at the gearbox output, looked at every simulation step | `ratings.gearbox_max_torque_nm` | N m |
| `dc-link-energy` | energy into the DC link capacitors | room between the DC link voltage (`drive.bus_voltage_v`) and the braking threshold | J |
| `braking-resistor-continuous` | mean power of the resistor | `ratings.braking_resistor_continuous_w` | W |
| `braking-resistor-peak` | peak power of the resistor | `ratings.braking_resistor_peak_w` | W |
| `dc-link-overvoltage` | highest DC link voltage (only with `effects.dc_link`) | `ratings.dc_link_overvoltage_v` | V |
| `drive-trip` | a drive tripped on its monitoring (only with `effects.drive_monitoring`): the run ends at the trip; the row appears only after such a trip and fails it | none | |
| `settling` | `dwell_error_peak_m` | `ratings.settling_tolerance_m` | m |
| `settling-angle` | `dwell_angle_error_peak_rad` | `ratings.settling_tolerance_rad` | rad |
| `tracking` | `tracking_error_peak_m` | `ratings.tracking_tolerance_m` (no shipped config sets it) | m |
| `tracking-angle` | `tracking_angle_error_peak_rad` | `ratings.tracking_tolerance_rad` (no shipped config sets it) | rad |
| `part-slip` | how far the part slipped in the grip at most (with `effects.gripper_dynamics`; 1000: lost) | `ratings.part_slip_tolerance_m` | m |
| `part-placed` | how far the part stood off its place in the grip as it was put down (with `effects.gripper_dynamics`) | `ratings.part_place_tolerance_m` | m |
| `gripper-hold` | the most the held part asks of a vacuum cup, m (a_z + g) + m \|a_xy\| / μ (with a vacuum `[gripper]`) | its hold A p_hold over `ratings.gripper_safety_factor` | N |
| `brake-reserve` | torque at rest a holding brake holds against gravity, at the worst pose with payload (with `effects.holding_brake`) | the low end of the brake's torque over `safety.brake_reserve` | N m |
| `belt-tension` | highest belt tension | `ratings.belt_max_tension_n` | N |
| `belt-least-tension` | lowest belt tension | `ratings.belt_min_tension_n` | N |
| `gearbox-radial-load` | `radial_load_peak_n` | `ratings.shaft_max_radial_load_n` | N |
| `guide-load` | `guide_load_peak_n` | `ratings.guide_max_load_n` | N |
| `pulley-bearing-life` | `pulley_bearing_life_h` | `ratings.required_life_h` | h |
| `gearbox-life` | `gearbox_life_h` | `ratings.required_life_h` | h |
| `gearbox-gearing-life` | `gearbox_gearing_life_h` (only where the cycle exceeds the rated torque) | `ratings.required_life_h` | h |
| `motor-bearing-life` | `motor_bearing_life_h` | `ratings.required_life_h` | h |
| `guide-life` | `guide_life_h` | `ratings.required_life_h` | h |
| `belt-tooth-load` | `belt_tooth_utilisation` | 1 | fraction |
| `gearbox-thermal` | where the hottest gearbox settles on the cycle (only with `effects.part_heating`; none on a direct drive) | `thermal.gearbox_max_rise_k` | K |
| `guide-thermal` | where the hottest guide settles on the cycle (only with `effects.part_heating`) | `thermal.guide_max_rise_k` | K |
| `belt-tooth-jump` | how often the belt's teeth jumped over a driven pulley in the cycle (only with `effects.belt_tooth_jump`) | 0 | count |
| `belt-span-resonance` | how close a free belt span's first sideways mode came to what the drive excites, at steady speed, as a share of the mode (only with `effects.belt_span_vibration`); passes at or above the limit | `ratings.belt_span_resonance_band` | fraction |
| `thermal-warm-start` | how far the rises the measured pass started at lie from those it settles at, or, where no pass settles at its own start, from those the passes hold on average (only with `effects.thermal_warm_start`, where something that warms acts back on the run) | 0.1 | K |
| `thermal-cycle-repeat` | only where the warm start converged neither per pass nor over a period: how far apart two passes started at the same rises settle; beyond the limit the cycle's motion does not repeat itself (a load still swinging from the pass before), which no start temperature settles | 0.1 | K |

Limits for this task:

- Which thermal start was used is on the error stream (`Thermal start: cold` or `warm`) and in the row `thermal-warm-start`. With `effects.thermal_warm_start` (on in the shipped configs) the measured pass runs with the windings and, with `effects.thermal_feedback`, the gearboxes and guides at the rises they settle at when the cycle repeats for long, found by repeating the cycle (at most 4 warm passes, to 0.1 K, then a period of 2 or 3 passes, or one more pass that tells whether the cycle repeats at all: `thermal-cycle-repeat`); off, it starts cold and a cycle of seconds sees every part at ambient. With the feedback on, the EXCT-30's X guide settles at 15.9 K started warm, 23.7 K judged from cold (its oil thins as it warms). See the [model reference](model-reference.md#thermal-warm-start).
- A rating that the config leaves out is not judged. No row is not a pass. The same holds for `gearbox-thermal` and `guide-thermal` with `effects.part_heating` and `effects.thermal_feedback` off, for `belt-tooth-jump` without `effects.belt_tooth_jump` and for `belt-span-resonance` without `effects.belt_span_vibration`. With it on, the EXCT-30's X guide settles at 23.7 K of 40 K and fails the worst case of `--bands` (47.4 K at the high bound of its thermal resistance); the thermal resistances are estimates (see the config reference).
- `belt-least-tension` and the lives are the checks where the value has to stay above the limit. `belt-least-tension` also fails if any section spent any time without tension.
- The lives are the makers' formulas with ratings that are partly estimates; see the [model reference](model-reference.md#analysis-quantities) for what they leave out. The motors' own bearings have a figure only where the pulley sits on the motor shaft, as on the EXCT-30 (`motor-bearing-life`); in the default configs the belt does not pull on a motor shaft.
- `dc-link-energy` is `ok` whenever the config has a braking resistor to fall back on, even when the value is at or above the limit. The two resistor rows appear only when the resistor is needed. All three default configs simulate the DC link (`effects.dc_link = true`); with it off the braking rows are estimates from what the motor feeds back.
- A braking threshold at or below `drive.bus_voltage_v` is refused (`Configuration value is out of range: ratings.braking_threshold_v`), simulated or not: it is a rating for another DC link voltage.
- Values are printed with four significant digits and no exponent, so `settling` shows as `0.00008174`.
- `motor-peak` judges what the velocity loop asks for before the torque limit. A cycle that sits on the torque limit fails it; the delivered torque, which never exceeds the curve, is `peak_torque_nm` of `analyze`.
- With input shaping, a dwell and the gripper wait until the shaped setpoint has arrived, one period of the shaper after the plan. `settling` is then judged from that moment.
- Gearbox and pulley torques are the torque at the gearbox output, the signal `gearbox.<motor id>.output_torque`. In the elastic model that is what the gear's spring passes on to the pulley, with the efficiency applied (with `effects.gearbox_mesh_friction`, on in the joint kit and the cable robots, the efficiency's loss is a friction in the mesh: it holds a load at rest anywhere between the torques that lower and lift it, and a gear driven back passes 1 / (2 − η) of the power instead of η); in the rigid model it is the value the solver works out. The torque that accelerates the rotor itself does not count against the gearbox, and a load that drives the gearbox back (braking, lowering) counts with what it puts on the output. `cubic_mean_torque_nm` of `analyze` is still the motor's.
- The motor, gearbox and drive of the default configs are catalogue parts; friction, damping and the DC link's capacitance are estimates with bounds. See the README on what the absolute numbers rest on.

**The gripper's time, and whether a vacuum cup holds.** By default the gripper grips and lets go at once on arrival. With `effects.gripper_time` and a `[gripper]` table (see the [config reference](config-reference.md#gripper)) jaws take `close_s` and `open_s`, and a vacuum cup the time its generator needs to evacuate it to the switch level and its vent to let go (a first-order build-up from cup volume and flow). The dwell at pick and place lasts at least that long, and the machine takes the payload's mass over linearly over that time (from none to all while it grips, back to none while it lets go) instead of in one step; a short dwell makes the cycle longer: on the single axis jaws of 0.3 s and 0.25 s against dwells of 0.1 s add 0.35 s. With a vacuum gripper and `ratings.gripper_safety_factor` the verdict `gripper-hold` judges the most the held part asks of the cup, m (a_z + g) + m |a_xy| / μ from the tool's acceleration, against the cup's hold A p_hold over the factor: on the rigid single axis (10 m/s², 2 kg, μ 0.5) 61.46 N, which a 70 N cup holds and a 55 N one does not. A faster cycle raises it, and `optimise` stops where the cup still holds. Of the shipped configs the scissor lift has it on: its 200 kg are set down on the platform and lifted off over 0.3 s each (an estimate), and its gearbox peak no longer depends on the base step (33.08 N m at 62.5 µs, 33.09 N m at 31.25 µs; 35.46 and 36.13 N m when the load came in one step).

**A gripper that moves, and a part that swings in it.** `effects.gripper_dynamics` simulates the gripper itself: jaws on
compressed air or an electric drive, or cups on an ejector, whose force builds up while they close; and the part on the give of
the fingers or cups, which swings with the moves, slips where friction does not hold it, and pushes the machine back.

```text
$ sim-cli verdicts --machine-file machines/gripper-portal.toml
$ sim-cli verdicts --machine-file machines/gripper-portal.toml --set gripper.friction_coefficient=0.05
$ sim-cli run --machine-file machines/gripper-portal.toml --cycle --time 4 --out grip.csv
```

`part-slip` tells how far the part slipped, `part-placed` how far it was off its place as it was put down. In the second line the pads are too
slippery: the part falls out, and `part-slip` says 1000. The traces `gripper.*` show the force, the vacuum or the jaw's way, and
the part's swing. If `part-placed` is too large, let the part swing out (a longer dwell, less jerk) or stiffen the
fingers; if it slips, press harder or take pads with more grip. To use it on another machine, copy the
[`[gripper]`](config-reference.md#gripper) table and switch on `gripper_time` and `gripper_dynamics`.

**One DC link for all drives.** `effects.shared_dc_link` (off by default, needs `effects.dc_link`) gives the drives of a machine one DC link, as with one Line Module on a SINAMICS S120. What a braking motor feeds back, a motoring one draws; only the net power charges the capacitors. The link has the capacitance of all drives together (each brings `ratings.dc_link_capacitance_uf`), one chopper with one braking resistor of the `[ratings]` powers, and one trip. Every motor then shows the same DC link voltage and resistor power, and the braking checks appear once per motor with the same shared values. On a machine with one drive the switch changes nothing.

```text
$ sim-cli verdicts t-gantry --set effects.shared_dc_link=true
...
dc-link-energy,a,0.6926,11.15,ok,J,estimate,
dc-link-overvoltage,a,557.1,820.0,ok,V,catalogue,
...
dc-link-energy,b,0.6926,11.15,ok,J,estimate,
dc-link-overvoltage,b,557.1,820.0,ok,V,catalogue,
...
```

On the default cycle the motors' own DC links rise from 540 V to 572.6 V (A) and 587.8 V (B), the shared one only to 557.1 V, since what one motor gives back the other draws. None reaches the chopper's threshold, 770 V; where one does, `dc-link-energy` says `link-full` and two rows judge the braking resistor.

**Feeding back into the mains.** `effects.regenerative_supply` (off by default, needs `effects.dc_link`) puts a regenerative line module in place of the plain rectifier, as an Active Line Module on a SINAMICS S120: it holds the DC link at the bus level from above too and feeds what the motors give back into the mains, up to `ratings.line_module_max_power_w`, of which `ratings.line_module_efficiency` arrives there. The braking resistor then takes only what is beyond the line module's power. `analyze` reports the energy fed back per motor (column `mains_energy_j`), the energy budget gets the rows `mains` and `line_module` (its loss), the app shows both, and two checks judge the line module: `line-module-continuous` (its mean power, drawn and fed back, against `line_module_rated_power_w`) and `line-module-peak` (its highest power against `line_module_max_power_w`). The shipped values are the smallest S120 Active Line Module, 16 kW rated and 35 kW at most, far above what these machines need. On the default T-gantry 5.18 J of the 5.28 J the motors regenerate per cycle go back into the mains; the resistor burns nothing and the DC link stays at 540 V.

## Check a real catalogue machine

A config can describe a real machine with its values taken from the catalogue. [`exct-30.toml`](../crates/machine-t-gantry/exct-30.toml) does that for a Festo EXCT-30 with two Siemens 1FK2205-4AF motors on S210 converters at 400 V. Every value in it is marked `[catalogue]` or `[estimate]`.

```text
$ sim-cli analyze t-gantry --config crates/machine-t-gantry/exct-30.toml
Thermal start: warm, at the rises the cycle settles at; largest change of a rise over the measured pass 0.000 K
motor,cycle_s,peak_torque_nm,rms_torque_nm,peak_speed_rad_s,utilisation,thermal_utilisation,belt_tension_min_n,belt_tension_max_n,rms_current_a,winding_rise_k,...
a,2.048000,3.787129,1.525919,156.9741,0.3057,0.3317,255.09,555.79,1.2028,9.33,...
b,2.048000,3.152214,1.460168,156.9647,0.2548,0.3174,255.09,555.79,1.1494,8.90,...
```

Five values in this config are choices of the designer, made so that the checks pass in the worst case of the error bands ([below](#see-which-unknown-parameters-matter-and-judge-with-error-bands)): a belt pretension of 450 N, an X jerk limit of 150 m/s³, input shaping at a fixed 25 Hz with a second shaper at 17.5 Hz, and corner blending. The comments in the file give the reasons.

Like the default configs, this one has `effects.dc_link = true`, so the braking rows of `verdicts` are simulated, not estimated: the DC link voltage rises to 756 V, below the chopper threshold of 770 V, so the resistor stays cold.

```text
dc-link-energy,a,26.18,41.88,ok,J,estimate,
dc-link-overvoltage,a,692.8,820.0,ok,V,catalogue,
dc-link-energy,b,38.99,41.88,ok,J,estimate,
dc-link-overvoltage,b,756.4,820.0,ok,V,catalogue,
```

**Parts by name.** `[parts]` in a config, or `--motor`, `--supply`, `--gearbox`, `--drive`, `--belt` and `--axis` on the command line, name a motor, a gearbox, a drive, a belt and an axis from the catalogue. Their catalogue values then replace the config's numbers. They go in in the order axis, belt, gearbox, motor, drive, so a belt named beside an axis replaces the axis's belt:

| Part | What it sets |
| --- | --- |
| Motor | `motor.rotor_inertia_kgm2`, `motor.torque_constant_nm_a` (static torque over stall current), `motor.max_current_a`, `motor.torque_constant_at_max_current_nm_a`, `motor.rated_current_a` (the catalogue's own, at most 1.05 times the stall current), `motor.thermal_time_constant_s` (where the configuration manual has it), `drive.peak_torque_nm` (capped by `ratings.pulley_max_torque_nm` over the gear ratio), `drive.rated_torque_nm`, `drive.rated_speed_rad_s`, `drive.bus_voltage_v` (the DC link voltage: 540 V for `400v`, 325 V for `230v`), `drive.no_load_speed_rad_s` (sqrt(3/2) × DC link voltage over the torque constant), and `ratings.braking_threshold_v` and `ratings.dc_link_overvoltage_v` scaled with the DC link voltage |
| Motor on S120 (`--supply s120`) | The same keys from the S120 data: for a 1FK7 or 1FT7 [`motors_s120.csv`](../catalog/siemens/motors_s120.csv) and its data sheet (maximum torque and current, thermal time constant), for a 1FK2 or 1FT2 its S120 configuration manual. A 1FK7 or 1FT7 also brings its winding: `motor.resistance_ohm` and `motor.inductance_h` are three times the data sheet's phase values (the model's one winding carries the phase current at three times the phase voltage), and the current controller is retuned with them, `drive.current_kp_v_a` = L / T for the config's own current loop time constant T (its inductance over its gain) and `drive.current_tn_s` = L / R. The DC link is 540 V |
| Gearbox | `gearbox.ratio`, `gearbox.efficiency`, `gearbox.stiffness_nm_rad`, `gearbox.backlash_rad` and `gearbox.inertia_at_input_kgm2` (both where the manual gives them), `ratings.gearbox_rated_torque_nm` and `ratings.gearbox_max_torque_nm` (where the config has them) |
| Drive | An S210 converter ([`converters_s210.csv`](../catalog/siemens/converters_s210.csv)) or an S120 Motor Module ([`motor_modules_s120.csv`](../catalog/siemens/motor_modules_s120.csv)) by article number: `ratings.drive_rated_current_a` and `ratings.drive_max_current_a`, its rated and maximum output current (per axis for a Double Motor Module). Where the config gives the drive's installation conditions (`ratings.drive_ambient_c`, the cabinet's air, not the machine's `ambient_c`; `drive_altitude_m`; `drive_pulse_frequency_hz`; a config file may add them, absent means the rated 40 °C, 1000 m and the rated pulse frequency) the rated and the base load current are derated by Siemens' tables ([`derating_s210.csv`](../catalog/siemens/derating_s210.csv), [`derating_s120.csv`](../catalog/siemens/derating_s120.csv)), a condition beyond them is refused naming the key, and the factors of an S120 multiply (an assumption on the safe side: Siemens does not say how they combine). The maximum current is not derated (Siemens does not say whether it is); the search's `estimated` names `drive-derating`. A config that names no drive part has its drive by hand, which the conditions cannot derate: `sim-cli` refuses them there, naming the key (`search` excepted, whose candidates bring their drives). `verdicts` judges the cycle's RMS motor current against the first (`drive-current`) and its peak against the second (`drive-peak-current`). With `effects.drive_current_limit` (on in the shipped configs) the drive's maximum current also limits the simulated current: a cycle that asks more lags behind its plan, and `drive-peak-current` judges the current asked for. The DC link: an S210 converter brings its internal braking resistor and trip level ([`braking_s210.csv`](../catalog/siemens/braking_s210.csv)); an S120 Motor Module its DC link capacitance (half per axis for a Double) and, as it has no resistor of its own, the Braking Module's of [`braking_s120.csv`](../catalog/siemens/braking_s120.csv): `braking_resistor_continuous_w` 1.5 kW, `_peak_w` 100 kW, `braking_threshold_v` 770 V, and `dc_link_overvoltage_v` 820 V, the booksize units' trip. One Braking Module serves the whole line-up, so with an S120 Motor Module (`drive.braking_module` on) `verdicts` judges the axes' braking power together, once for the machine: the mean of their sum against 1.5 kW and the peak of their summed power against 100 kW. An S210, with a resistor of its own, is judged per axis |
| Belt | As profile-width, e.g. `AT5-25`: a Megadyne MEGALINEAR belt with standard steel cords ([`megadyne/belts.csv`](../catalog/megadyne/belts.csv); T5, AT3, AT5, AT10 and the HTD-compatible MTD3, MTD5, MTD8). `belt.stiffness_ea_n` (the allowable pull over the stretch at it, 4 mm/m), `belt.mass_kg_m`, `belt.tooth_pitch_m`, and where the config has them `ratings.belt_max_tension_n` (the allowable pull, a quarter of the breaking strength), `ratings.belt_width_mm` and the tooth load table `ratings.belt_tooth_load_rpm` and `_n_cm`. A width between two standard widths is interpolated, one outside them taken in proportion to the nearest |
| Axis | By name: `EXCT-15`, `EXCT-30`, `EXCT-100` (Festo, [`festo/belt_axes.csv`](../catalog/festo/belt_axes.csv)) and Bahr's axes and X/Z gantries as series-size, e.g. `ELZI-40` or `ELZ-60S` ([`bahr/belt_axes.csv`](../catalog/bahr/belt_axes.csv)). An X/Z gantry goes on a config with a Z stroke, a single axis on one with one stroke; the other way round, and a stroke the axis does not have, is refused. Sets `geometry.pulley_radius_m`, the belt (as above, for the axis's profile and width: Festo's EXCT as AT, Bahr's HTD as MTD; Festo's EA from its stated stretch), `ratings.belt_teeth_in_mesh` (half the pulley's teeth), `ratings.pulley_max_torque_nm` where the config has it (Festo's maximum torque; Bahr's peak feed force times the radius), and the moved masses: Bahr's gantry sheets give them per axis (Z axis, and the carriage as X less Z); Festo gives the Z mass of its torque formula, and the carriage is fitted so that the machine needs Festo's torque at 45 degrees, as `exct-30.toml` was written. The strokes stay; an EXCT gets the shortest Z stroke Festo offers that holds the config's. A single axis brings its moving mass as the carriage (Festo EGC and ELGA, Rexroth CKR; Bahr's single axes state none, so the config's carriage stays) and its no-load torque over the pulley radius as the guide's sliding friction, the breakaway level moved by as much; the viscous part, preload and load-dependent friction stay the config's. A gantry keeps the config's friction |
| Stepper or induction motor | On a config with `motor.kind` `"stepper"` or `"induction"`, whatever the supply: Festo EMMT-ST and EMMS-ST (`EMMT-ST-57-M`), Siemens 1LE1003 (`1LE1003-0EB4`). The motor's own keys and, for an EMMT-ST, the maker's torque curve |
| Coupling, brake, pinion, rack, valve, cup, ejector, bearing, chain, linear encoder, cable chain, shock absorber, screw bearing, wire rope, timing belt pulley, protective device, safety relay | `--coupling ROBA-ES-24-98ShA`, `--brake ROBA-stop-M-8-891.10`, `--pinion PK1-2-22H-090`, `--rack NRS20-6B1000-R1`, `--valve VUVS-L20-M52-MD-G18-F7`, `--cup VAS-30-1/8-NBRx4` (four), `--ejector VN-07-H`, `--bearing 6205-C`, `--chain 08B-1`, `--scale LIC-4113-3UM`, `--cable-chain 2400.02.250.0`, `--buffer MC3325EUM-1`, `--screw-bearing "BEAS 020052-2RS"`, `--rope S14-6-1770`, `--pulley ZRS-26-5M-25`, `--safety-device C4P-SA06011A00+C4P-EA06011C00`, `--safety-relay 3SK1121-1AB40`. What each sets, and which machine has a place for it: [the catalogue](catalogue.md#couplings-brakes-pinions-valves-and-the-rest) |
| Any but the drive | `drive.velocity_kp_nm_s_rad`, retuned for the part (see below) |

**Mechanics of other makers** (since 14 November 2026, see [the catalogue](catalogue.md#mechanics-gearboxes-screws-guides-linear-motors-belts-belt-axes)): a gearbox by name also from WITTENSTEIN (`SP+100MF-19-20`, size-hub-ratio), Neugart, Apex and Harmonic Drive, with `-r` after it for the reduced backlash (`SP100-05-20-r`); an axis by name also a ball screw of HIWIN (`25-20K4-FDC`, into the config's screw tables), a guide set of four carriages of HIWIN, Bosch Rexroth or THK (`HGH25CAx4`, `FNS25x4`, `SHS25Cx4`, the guide ratings, each on its maker's own basis of 50 or 100 km), both joined with `+`, and Festo's and Rexroth's single belt axes (`EGC-TB-KF-70`, `CKR-110`); a motor by name also a linear motor (`1FN3050-2WC00-0xAx` at `s120`, `AL8024-0G` at `beckhoff-400v`). `search --gearboxes` takes a maker or a maker's series (`wittenstein-sp`, `neugart-ple`), and `search --axes` on the screw, rack and linear motor axes tries the screws, guides and linear motors.

What a part by name does **not** set, and what follows from that:

- **Winding resistance and inductance.** Siemens does not publish them for the 1FK2 and 1FT2. A motor by name gets both, and its back-EMF constant, worked out of Siemens' short-circuit braking table (`siemens/winding_derived.csv`, marked `[derived]`): on 40 motors 1FK7, for which Siemens prints the resistance too, the same calculation gives it within 0.86 to 1.09 of the printed value. The current controller is retuned for them, and `[bounds]` holds that scatter. The search names them `motor-winding-derived`. (For the 1FK7 and 1FT7 on S120 both are set from the data sheet, see above.)
- **Brake and encoder.** `parts.motor_brake = true` takes the motor's inertia and weight with its holding brake (the search weighs it so too); `parts.motor_encoder` names the encoder (`AS22DQC`, `AM22DQC`, for a 1FT2 also the 26-bit `AS26DQC`, `AM26DQC`) and sets `drive.encoder_counts_per_rev`.
- **The drive with the motor.** Naming a motor does not name its drive; the config's drive ratings stay. The search pairs each motor with its drive (below).
- **The DC link capacitance and the braking resistor's powers.** They stay as the config has them. The braking threshold and the trip level keep their ratio to the DC link voltage, which need not be the real drive's: set all five DC link ratings for the real drive before trusting the braking rows.
- **Gearbox input speed, radial load and life.** The Apex, Harmonic Drive, Neugart and WITTENSTEIN files give the highest input speed and radial force (Harmonic Drive: the input speed only) and set `ratings.gearbox_max_input_speed_rpm` and `ratings.shaft_max_radial_load_n` where the config has them and the row has the figure; a Harmonic Drive strain wave gear also sets `strain_wave.rated_torque_nm` and `strain_wave.rated_life_h` (CSF 7000 h, CSG and SHG 10000 h). The Siemens gearbox files do not have them, and `ratings.pulley_bearing_load_rating_n` and `ratings.gearbox_reference_speed_rpm` (the planet bearings' reference speed, Siemens' own) stay as the config has them.

**The velocity gain is retuned.** A motor with a much lighter rotor oscillates with a gain tuned for a heavier one, which is a failure of the tuning, not of the motor. So wherever a part is named (`[parts]`, `--motor`, `--gearbox`, the search), `drive.velocity_kp_nm_s_rad` is scaled by the square root of (ratio of the inertia the motors turn) × (ratio of the rotor inertias, the gearbox's own included). The reference is the config's own numbers as the file states them before the part goes in: the gain in a config is taken to be tuned for the rotor, gearbox and masses written in that config. Where the lower gain would leave the position loop too close to its edge of stability, `drive.kv_1_s` is lowered with it: a P position loop on a PI velocity loop on an inertia J is stable while (Kp / J) (Tn + 1/Kv) > 1, and the retune keeps that figure at 1.25 at least, or at the config's own where that is smaller (`velocity_tn_s` stays: the integral holds the axis against friction in the dwell). A part that leaves the figure above that keeps the config's Kv. `--set drive.velocity_kp_nm_s_rad=...` (or `drive.kv_1_s`) on the command line is applied after the parts and overrides the retuned value.

```text
$ sim-cli verdicts t-gantry --config crates/machine-t-gantry/exct-30.toml --motor 1FK2204-6AF
motor-peak,a,0.3636,1.000,ok,1,derived,
motor-thermal,a,12.53,100.0,ok,K,catalogue,
...
settling,,0.00005522,0.0001000,ok,m,fixed,
...
belt-least-tension,,244.5,0,ok,N,chosen,
...
```

The rotor of the 1FK2204-6AF has 28 % of the inertia of the config's 1FK2205-4AF, both with their holding brake; the gain goes from 0.45 to 0.13 N m s/rad. (0.45 happens to be calm for this motor too.) The 1FK2104-5AF has a ninth of the inertia: with the gain left at 0.45 it oscillates and its winding never settles. Retuned to 0.049 with Kv left at 50 (`--set drive.kv_1_s=50`) its position loop is unstable (the figure above is 0.71): it does not come to rest in the dwells (24 mm off its target), a belt section goes slack, and its winding's rise does not settle; Kv 49.9 and 50.1 give the same. The retune lowers Kv with the gain, to 23, and then it runs the cycle calmly with 1.24 N m RMS, and misses `settling` (0.23 mm against 0.1 mm): its gain, held to the rotor's crossover, is too low to settle within the dwell.

An unknown article is refused: `The catalogue has no such part: motor 1FK9`. A motor that the catalogue does not offer at the chosen supply is refused the same way, and so are unknown drives, belts and axes.

Naming the axis of `exct-30.toml` gives its own numbers back (the test `an_axis_by_name_gives_the_numbers_of_the_hand_written_exct_30`): the carriage fitted again is 7.302 kg against the file's 7.30 kg, the belt's mass from the AT5 table 97.9 g/m against the file's estimate of 0.1 kg/m.

### Where a check's number comes from

`verdicts --explain` adds each check's formulas after the table, with this cycle's numbers and where each of them comes from:

```console
$ sim-cli verdicts single-axis --explain
...
RMS torque at the mean speed against the S1 curve [N m], Motor
Value: sqrt(A / T) = sqrt(0.3514 / 2.202) = 0.3995 N m
  A = 0.3514 N^2 m^2 s (torque squared, summed over the cycle)
  T = 2.202 s (cycle time)
Limit: 1.270 N m (torque motor and drive give at that speed)
docs/model-reference.md#torque-speed-curve
```

A value that is no formula but was read off the simulated cycle says so; the gearing's life, a sum over the load spectrum, has none yet.
The app unfolds the same under the check picked in the top bar, the sizing report lists it, Python has it as `explain`, MCP as
`explain_checks`.

## Find the lightest motor

```text
$ sim-cli search t-gantry --config crates/machine-t-gantry/exct-30.toml --series 1FK2
Not simulated (a part the config cannot take, or a cycle that does not run; the reason is in the table): 0 / 28 candidates
Search time on 16: 31.3 s
axis,motor,gearbox,drive,vendor,supply,mass_kg,cost_kg,result,tightest_check,tightest_utilisation,peak_torque_nm,winding_rise_k
,1FK2204-5AF,,6SL3210-5HE10-8UF0,siemens,400v,3.75,7.50,ok,dc-link-energy,0.7936,3.4691,21.76
,1FK2204-5AK,,6SL3210-5HE11-5UF0,siemens,400v,3.75,7.50,ok,dc-link-energy,0.7782,3.4692,25.60
,1FK2204-6AF,,6SL3210-5HE11-0UF0,siemens,400v,4.40,8.80,ok,dc-link-energy,0.8100,3.4497,12.53
,1FK2205-2AF,,6SL3210-5HE11-0UF0,siemens,400v,4.75,9.50,ok,dc-link-energy,0.8865,3.5993,15.03
...
,1FK2208-3AC,,6SL3210-5HE13-5UF0,siemens,400v,14.60,29.20,ok,motor-peak,0.5784,7.1500,9.22
...
,1FK2104-6AF,,6SL3210-5HE11-0UF0,siemens,400v,4.25,8.50,FAIL,settling,1.0218,3.2531,11.71
,1FK2104-5AK,,6SL3210-5HE11-5UF0,siemens,400v,3.70,7.40,FAIL,settling,2.2600,3.2125,23.29
,1FK2104-5AF,,6SL3210-5HE10-8UF0,siemens,400v,3.70,7.40,FAIL,settling,2.2623,3.2125,21.11
,1FK2203-4AK,,6SL3210-5HE10-8UF0,siemens,400v,1.97,3.94,FAIL,settling,4.1496,3.5804,105.67
,1FK2104-4AF,,6SL3210-5HE10-4UF0,siemens,400v,2.90,5.80,FAIL,settling,5.8592,3.5224,102.81
...
,1FK2203-2AK,,6SL3210-5HE10-4UF0,siemens,400v,1.53,3.06,FAIL,motor-thermal,inf,1.8513,inf
,1FK2103-2AH,,6SL3210-5HE10-4UF0,siemens,400v,1.55,3.10,FAIL,motor-thermal,inf,1.9508,inf
,1FK2210-4AB,,6SL3210-5HE15-0UF0,siemens,400v,31.00,62.00,FAIL,belt-least-tension,inf,12.8590,21.86
,1FK2210-4AC,,6SL3210-5HE17-0UF0,siemens,400v,31.00,62.00,FAIL,belt-least-tension,inf,13.1658,23.15
```

(The columns from `rank` on are left out here; see [which drive works best](#which-drive-works-best-rank-mix-sweep-and-compare).) On the EXCT-30 the lightest passing motor is the 1FK2204-5AF (3.75 kg with its holding brake), and its winding settles 21.8 K warm. Its tightest check is the braking energy, which fills 0.79 of the room in the DC link's capacitors; so it is for all that pass but the three 1FK2208, whose tightest is `motor-peak`. Next comes the dwell for the 1FK2204-5AF and -5AK (0.60 of the tolerance) and the 1FK2204-6AF (0.55), and for the heavier ones the belt's pull on a pulley shaft (1000 N of 2000 N), which hardly depends on the motor: compare them by `winding_rise_k` and `peak_torque_nm`. The pulley shaft bearings last about 325000 h, against 20000 h required. The 1FK2104 fail: the 6AF just misses `settling` (0.102 mm against 0.1 mm: its low gain lets the carriage run past the stop, where the guide's friction turns round and the friction feedforward does not), the 5AF too (0.23 mm, see the retuned gain [above](#check-a-real-catalogue-machine)), the 4AF as well (0.59 mm), its winding settles at 102.8 K where 100 K are allowed, and its drive carries slightly more than its rated current. Before 14 November the 1FK2208-3AC was ruled out without a simulation by the shared rated speed and peak torque (13 of the 28; see below), though it passes every verdict.

The search runs every motor of the catalogue that is offered at the supply on the config's cycle, each with the drive the catalogue pairs with it, on all processor cores. Passing motors come first, cheapest first. Failing ones follow, nearest to passing first. A candidate whose drives trip on DC link overvoltage comes after all of these, with `inf` as its `tightest_utilisation`: its figures end at the trip.

**Cost.** No catalogue file has a price, and Siemens publishes no list prices on a server that can be read automatically (its Industry Mall refuses such access). The installed weight stands in for the price: `cost_kg` is motor and gearbox times the number of motors that take the candidate (not those with a motor of their own, `[motor.<id>]` or `[parts.<id>]`), plus the axis where one of the catalogue is tried (`--axes`). Passing candidates are ranked by it, then by `mass_kg`. For a motor search on a fixed machine the two give the same order.

**Parts list.** `sim-cli parts MACHINE` lists what the config names from the catalogue, one line per part: `part,part_number,count,maker,mass_kg,table,estimated`. `estimated` names what the maker does not print and the run takes from an estimate or the config. Weight and price are those of all pieces; the weight is empty where the catalogue has none (drives, and a belt, whose length no config has). `--prices FILE` adds the price of each line and says the total, or which parts your list lacks; with CO2 figures in the list, theirs too (see "Your own prices" below). `--report FILE.pdf` (or .html) writes the list as a report. The same table is in the sizing report and in the app under Config file (both without prices); Python has `parts`, MCP `parts_list`. A drive for two axes is counted once per motor. Most shipped configs name no part and have an empty list; the EXCT-30, the arms and SCARAs of a URDF file, the stacker crane and some machine files name theirs.

**Your own parts.** Parts the catalogue does not have, or that you have better data of, go into a folder laid out as the catalogue is, with only the tables you add to:

```text
parts/
  acme/motors_xm.csv      a maker the catalogue does not have
  acme/drives_xd.csv
  neugart/gearbox_ple.csv rows in place of the catalogue's, or beside them
  prices.csv
$ sim-cli search t-gantry --catalog-extra parts --supply acme-400v
```

- A new table is of one of these kinds, told by its file name: `motors_*.csv`, `drives_*.csv`, `gearbox_*.csv`, `belt_axes_*.csv`, `linear_motors_*.csv`, `motor_shafts.csv`, `ball_screws.csv`, `linear_guides.csv`, `couplings.csv`, `holding_brakes.csv`, `pinions_*.csv`, `racks.csv`, `valves.csv`, `suction_cups.csv`, `vacuum_generators.csv`, `deep_groove_bearings.csv`, `roller_chains.csv`, `linear_encoders.csv`, `cable_chains.csv`, `shock_absorbers.csv`, `screw_bearings.csv`, `wire_ropes.csv`, `electric_cylinders.csv`, `safety_devices.csv`, `safety_relays.csv`, `timing_pulleys.csv`, `worm_gearboxes.csv`, `stepper_motors.csv`, `induction_motors_*.csv`. The columns are the catalogue's ([schema](../catalog/README.md#schema-1), SI units); only those that name the row must be there, and a motor needs its inertia, mass, highest torque, current and speed too. Rows can also be added to any motor, drive, gearbox, belt, axis or profile table the catalogue has.
- A row with the key of one of the catalogue's (part number and line voltage; size, frame and ratio of a gearbox) stands in its place.
- A maker with motors is a supply of its own, `acme-400v`, wherever a supply is asked for.
- Every row is held to the catalogue's schema and to its checks: a rated power that is not torque times speed, a maximum torque below the static one, a paired drive that no table has are refused with the file and the line.
- The parts list and the report mark such a part as your own data. `prices.csv` is the price list `parts` takes when `--prices` names none.
- The app takes the same option; Python has `use_catalog(extra=...)`, the MCP server the environment variable `KINEMATICS_SIM_MCP_CATALOG_EXTRA`.

**Your own prices.** Weight is a stand-in; a price list of your own replaces it ([why no shipped table has prices](catalogue.md#what-stands-in-for-the-price)). Write a CSV with the header `part_number,price`, one part per line, `#` notes and blank lines allowed, and give it as `--prices FILE`. The part numbers are the strings the table prints in its columns `motor`, `gearbox`, `drive` and `axis`; the price is a positive number in whatever currency you use (this file carries none and the program prints none; the header `part_number,price,currency,date` has one currency for the whole list and the day of each price, `2026-12-01`). The list can carry CO2 too: end the header with `co2_kg` (kg of CO2 equivalent of one piece) or `co2_kg,co2_kg_per_kg` (the second per kg of the part's weight; one of the two per line), for example `part_number,price,co2_kg,co2_kg_per_kg`. A line with a CO2 figure may leave its price empty. `sim-cli parts` then has a column `co2_kg` and says the sum, or names the parts without a figure, which are never counted as 0. The catalogue has no CO2 figures: take them from the makers' product declarations and write the source in a `#` note. A candidate's `price` is the sum over its motor, gearbox, drive and axis, each times how many of it the machine takes (three motors buy three of the motor, the gearbox and the drive; a motor with its own `[parts.<id>]` buys its own, one with hand-entered values none; the config's kept axis and belt count too; a mechanical axis such as `25-10K3-FDC+FNS25x4` is its screw and its four `FNS25` carriages; with `--motor-id` that motor's parts alone), and exists only where every part is in your list. With `--prices` the default ranking becomes `--rank-by price` (priced passing candidates first, cheapest first, ties in the weight order; unpriced ones after them), the table gets a `price` column beside `cost_kg` (empty where there is none), and the error stream says how many candidates have no price and names up to ten part numbers to add. A duplicate part number, a price that is not a positive number or a missing header is refused with file and line. `--rank-by price` is also a criterion for mixes (`price=1,energy=0.5`), but a mix cannot place a candidate without a price, so it is refused while a passing one has none; without `--prices` it is refused too.

```text
$ cat prices.csv
part_number,price
# EUR, supplier quote of March
1FK2104-6AF,900
6SL3210-5HE11-0UF0,200
$ sim-cli search t-gantry --config crates/machine-t-gantry/exct-30.toml --series 1FK2104-6AF --prices prices.csv
```

(The EXCT-30 has two motors, each with its drive: 2 × 900 + 2 × 200 = 2200 in the `price` column of the 1FK2104-6AF's row, beside its 8.50 in `cost_kg`.)

| Option | Effect |
| --- | --- |
| `--series PREFIX` | Only article numbers that start this way, e.g. `1FK2`, `1FT2105`, `1FK7`, `AM804` or `AKM2G` |
| `--vendor NAME` | The supplies of that maker, all of them unless `--supply` names one: `siemens`, `beckhoff`, `br`, `kollmorgen`, `lenze`, `mitsubishi`, `rexroth`, `sew`, `yaskawa`, or `all` for every supply of every maker. The candidates of all of them are ranked together; the columns `vendor` and `supply` say whose each is. E.g. `--vendor beckhoff --series AM804` |
| `--supply 230v`, `400v` or `s120` | `230v` and `400v`: the S210 motors ([`motors_s210.csv`](../catalog/siemens/motors_s210.csv)) at that supply, each with the S210 converter the D 32 catalogue lists beside it (at 230 V the single-phase one where there is one). `s120`: the motors on a SINAMICS S120 at 400 V, the 1FK7 and 1FT7 of [`motors_s120.csv`](../catalog/siemens/motors_s120.csv) with a data sheet and the 1FK2 and 1FT2 of their S120 manuals, each with its Single Motor Module (see [parts by name](#check-a-real-catalogue-machine)). `s210new-230v`, `s210new-400v`: the S210 motors with the new 6SL5310 converters D 32 lists beside them. `<vendor>-<volts>v` (e.g. `beckhoff-400v`, `kollmorgen-240v`): another maker's motors at that line voltage, each with the drive the maker pairs it with, or where the maker publishes no pairing the smallest of its drives that carries the motor's stall current ([the catalogue](catalogue.md#other-makers)). Default `400v` |
| `--gearboxes SERIES` | Also try each motor with every gearbox of that series (`NRB`, `NRK`, `NLC`, or a size such as `NRK070`) that fits its frame and has a ratio between half and twice the config's; on a direct drive (ratio 1) between half and twice the classic optimum for that motor, beside the motor without a gearbox (see [which drive works best](#which-drive-works-best-rank-mix-sweep-and-compare)). Only for the motors the series is made for |
| `--axes` | Also try every axis of the catalogue of the machine's kind (below) |
| `--prices FILE` | Your price list, `part_number,price` (see "Your own prices" above): adds the column `price`, ranks by it by default, and allows `--rank-by price` |
| `--motor-id ID` | Size one motor of a machine with several, a machine file's motor `ID`: each candidate becomes `[parts.ID]`, the other motors stay as the file has them, that motor's own velocity gain is retuned, `--gearboxes` fits its own ratio, and `cost_kg` is that one motor's weight (see [machine files](machine-files.md#motors-that-differ)). Not with `--axes` |

| Column | Meaning |
| --- | --- |
| `axis` | The axis of the catalogue the motor was tried on; empty for the config's own |
| `motor`, `gearbox` | The candidate. `gearbox` is empty where the config's own gearbox stayed |
| `drive` | The drive the catalogue pairs with the motor; the cycle is judged against its currents (`drive-current`, `drive-peak-current`) |
| `vendor`, `supply` | The maker and the supply the motor was tried at (`siemens` for `230v`, `400v`, `s120`, `s210new-*`) |
| `mass_kg` | Mass of the motor, with its holding brake where `parts.motor_brake` is on and the maker prints it, and of its gearbox (Siemens' configuration manual 01/2023, see [the catalogue](catalogue.md)) |
| `cost_kg` | The stand-in for the price: installed weight, see above |
| `price` | Only with `--prices`: your price for the candidate's parts, empty where one of them is not in your list |
| `result` | `ok` if every verdict passes |
| `tightest_check` | The check closest to its limit, or furthest beyond it. Two DC link checks are left out while they pass, because their ratio says nothing about the margin: `dc-link-energy` when a braking resistor is in use (the capacitors then fill to their limit by design) and `dc-link-overvoltage` (the voltage is never below the DC link's own level). The belt's slack counts once it fails (a pushed section: `inf`). With `--motor-id` only that motor's checks count, and the whole machine's where they fail. For a candidate that was not simulated: why (`config`, a cycle error, `axis-stroke`, `axis-payload`, `axis-speed`) |
| `tightest_utilisation` | Value over limit of that check |
| `peak_torque_nm` | Highest peak torque of any motor of the machine; with `--motor-id` of that motor |
| `winding_rise_k` | Highest settled winding rise of any motor; with `--motor-id` of that motor |

**Other makers.** Since 14 November 2026 the catalogue has, beside Siemens, the servo motors and drives of eight more makers, every value from a public document of the maker (page or table in the table's metadata, no estimates). `--vendor all` tries them all together; the columns `vendor` and `supply` say whose a candidate is.

| Maker | Motors, drives | Supplies | Pairing of motor and drive |
| --- | --- | --- | --- |
| Beckhoff | AM8000/AM8500, AX8000 and AX5000 | `beckhoff-400v`, `beckhoff-480v` | Not published: the smallest drive that carries the stall current |
| B&R | 8LSA..-3, ACOPOS P3 | `br-400v` | From the 8LS manual |
| Kollmorgen | AKM, AKM2G, AKD | `kollmorgen-240v`, `kollmorgen-400v` | AKM2G from the selection guide; AKM by stall current |
| Lenze | MCS, m850, i950 | `lenze-400v` | From the selection tables |
| Mitsubishi | HK-KT, HK-ST, MR-J5 | `mitsubishi-200v`, `mitsubishi-400v` | Combination table (standard torque) |
| Rexroth | MS2N, ctrlX DRIVE | `rexroth-400v` | Not published: by stall current |
| SEW | CMP, MOVIDRIVE system/modular | `sew-400v` | MOVIDRIVE system's motor-inverter assignment |
| Yaskawa | SGM7J, SGM7A, SGD7S | `yaskawa-200v`, `yaskawa-400v` | Combination tables |

What is missing and how the simulator fills the gaps (rated values SEW and Kollmorgen do not print, stall values Yaskawa and Mitsubishi do not print, the peak current of Mitsubishi's amplifiers, DC link data), the sources and the plausibility checks are in the [catalogue](catalogue.md#other-makers).

Every candidate is simulated. Before 14 November the catalogue numbers were a screen first: the motor speed at the highest axis speeds against the shared rated speed, the rigid torque at the highest accelerations against the shared peak torque, every axis at its limits at once. That ruled out motors that pass every verdict (on EXCT-30 at 400 V 32 of 84, on the CoreXY 21), so the verdicts judge now: `motor-peak` against the torque-speed curve, `motor-speed` against the maximum speed. A candidate that cannot run (a part the config cannot take, a cycle refused) is listed with `NaN` and why. The error stream says how many candidates that were, with `--gearboxes` how many motors no gearbox of the series fits (they are tried with the config's own, `gearbox` empty), and how long the search took on how many cores.

Each candidate's velocity gain is retuned by the rule of [parts by name](#check-a-real-catalogue-machine): the square root of (ratio of the inertia the motors turn) × (ratio of the rotor inertias), against the config's own numbers. A linear motor's gain goes with the whole moving mass alone: its coil moves with the load, joined by nothing elastic. `--gearbox NAME` for the whole search and `--gearboxes SERIES` give the same result for the same pair: the gearbox's inertia has a key of its own (`gearbox.inertia_at_input_kgm2`) and stays when a motor goes in.

With gearboxes, on the single axis:

```text
$ sim-cli search single-axis --series 1FK2104 --gearboxes NRK070
Not simulated (a part the config cannot take, or a cycle that does not run; the reason is in the table): 0 / 35 candidates
No gearbox of the series fits, so tried with the config's own gearbox (gearbox empty in the table): 0 candidates
Search time on 16: 1.8 s
axis,motor,gearbox,drive,vendor,supply,mass_kg,cost_kg,result,tightest_check,tightest_utilisation,peak_torque_nm,winding_rise_k
,1FK2104-4AF,NRK070-04-10,6SL3210-5HE10-4UF0,siemens,400v,4.30,4.30,ok,gearbox-input-speed,0.6859,0.7370,10.02
,1FK2104-4AF,NRK070-04-3,6SL3210-5HE10-4UF0,siemens,400v,4.30,4.30,ok,settling,0.5156,0.8449,8.03
,1FK2104-4AF,NRK070-04-4,6SL3210-5HE10-4UF0,siemens,400v,4.30,4.30,ok,settling,0.5108,0.7358,7.06
,1FK2104-4AF,NRK070-04-5,6SL3210-5HE10-4UF0,siemens,400v,4.30,4.30,ok,settling,0.4769,0.6916,6.96
...
```

The S120 motors on the EXCT-30:

```text
$ sim-cli search t-gantry --config crates/machine-t-gantry/exct-30.toml --supply s120 --series 1FK7
Not simulated (a part the config cannot take, or a cycle that does not run; the reason is in the table): 0 / 61 candidates
Search time on 16: 97.7 s
axis,motor,gearbox,drive,vendor,supply,mass_kg,cost_kg,result,tightest_check,tightest_utilisation,peak_torque_nm,winding_rise_k
,1FK7040-2AK7,,6SL3120-1TE13-0AD0,siemens,s120,3.20,6.40,ok,motor-s1,0.8365,3.4591,60.32
,1FK7042-2AC7,,6SL3120-1TE13-0AD0,siemens,s120,4.60,9.20,ok,gearbox-radial-load,0.5012,3.4791,17.22
,1FK7042-2AF7,,6SL3120-1TE13-0AD0,siemens,s120,4.60,9.20,ok,gearbox-radial-load,0.5012,3.4794,17.99
,1FK7042-2AK7,,6SL3120-1TE15-0AD0,siemens,s120,4.60,9.20,ok,gearbox-radial-load,0.5012,3.4788,18.87
...
,1FK7034-2AK7,,6SL3120-1TE13-0AD0,siemens,s120,3.50,7.00,FAIL,settling,1.1471,3.3166,56.34
...
```

**Axis combinations.** `--axes` keeps the config's cycle, payload and strokes and tries every motor on every axis of the catalogue of the machine's kind: on the T-gantry the Festo EXCT-15, -30 and -100 and Bahr's X/Z gantries ELZI 30, 40 and 60; on the single axis Bahr's 56 single axes. Each axis goes in as `[parts] axis` does ([parts by name](#check-a-real-catalogue-machine)). Before any motor is tried, the axis's catalogue numbers rule it out where the stroke is longer than it has (`axis-stroke`; an EXCT gets the shortest Z stroke Festo offers that holds the config's), the payload is above its rating (`axis-payload`; Festo's rated load, or Bahr's dynamic vertical load on the slide against the Z axis and payload), or an axis limit of the config above its speed or acceleration (`axis-speed`). Such an axis has one row without motor. On the EXCT-30's cycle, all S210 motors at 400 V:

```text
$ sim-cli search t-gantry --config crates/machine-t-gantry/exct-30.toml --axes
Not simulated (a part the config cannot take, or a cycle that does not run; the reason is in the table): 2 / 338 candidates
Search time on 16: 111.5 s
axis,motor,gearbox,drive,vendor,supply,mass_kg,cost_kg,result,tightest_check,tightest_utilisation,peak_torque_nm,winding_rise_k
ELZI-40,1FK2205-2AF,,6SL3210-5HE11-0UF0,siemens,400v,4.75,28.55,ok,settling,0.6022,4.0878,14.90
ELZI-40,1FT2205-2AC,,6SL3210-5HE10-8UF0,siemens,400v,4.80,28.65,ok,settling,0.5931,4.0800,14.56
ELZI-40,1FT2205-2AF,,6SL3210-5HE11-0UF0,siemens,400v,4.80,28.65,ok,settling,0.5925,4.0894,14.96
...
EXCT-30,1FK2204-5AF,,6SL3210-5HE10-8UF0,siemens,400v,3.75,48.60,ok,dc-link-energy,0.7836,3.4353,21.36
...
EXCT-100,1FK2204-6AF,,6SL3210-5HE11-0UF0,siemens,400v,4.40,60.03,ok,settling,0.9970,4.8801,29.36
...
ELZI-40,1FK2204-6AF,,6SL3210-5HE11-0UF0,siemens,400v,4.40,27.85,FAIL,settling,1.1495,4.0196,15.18
...
ELZI-30,,,,,,NaN,NaN,FAIL,axis-speed,NaN,NaN,NaN
EXCT-15,,,,,,NaN,NaN,FAIL,axis-stroke,NaN,NaN,NaN
```

The Bahr ELZI 40 is the lightest axis that carries this cycle (19.05 kg at 1 m by 0.25 m, against 41.1 kg for the EXCT-30), so it ranks first. The EXCT-15 has no 250 mm Z stroke; the ELZI 30 allows 2 m/s, the config asks for 2.5 m/s. Read the ELZI rows with care: the config's shaper, belt pretension, friction, frame and tool estimates are the EXCT-30's, and Bahr publishes neither the gantry's rated payload nor the belt's stretch (the belt is Megadyne's HTD-compatible MTD5 at the sheet's width).

Limits for this task:

- **Weight stands in for price.** See above. The drive's weight is not counted: the converter files have none.
- The retuning is a rule of thumb, not a tuning from the machine's frequency response. A candidate can still fail for its gain. Check a chosen motor with `tuning`.
- The axis search keeps everything of the config that the axis does not set: its gearbox, frame, shaper and gains, the viscous part of the friction, and a gantry's whole friction (`estimated`: `axis-friction`). Bahr's single axes state no moved mass, so the config's carriage stays for them (`axis-mass`); Bahr's maximum lengths are taken as the longest stroke.
- Belts are not searched; a belt is named with `--belt`. Combinations of different motors per axis are not searched.
- The DC link capacitance and the braking resistor stay as the config has them; the braking threshold and the trip level are scaled to the motor's DC link voltage (see the previous section). So the braking rows of a candidate with another drive rest on the config's DC link.

## Which drive works best: rank, mix, sweep and compare

The search above answers "which is the lightest motor that passes". The same search answers more with these options; the table has the same rows and more columns.

**The wide table.** After `winding_rise_k` every row has:

| Column | Meaning |
| --- | --- |
| `rank` | The row's place in the ranking (`--rank-by`, below) |
| `front` | `true` for a passing candidate that no other passing one beats in all of cost, drive size (its rated current), margin (`tightest_utilisation`), energy, following error and cycle time at once: the candidates worth a look whatever weighs most |
| `cycle_s` | Cycle time (with a duty mix the mean per cycle, weighted) |
| `unslowed_cycle_s` | Only where a time-optimal cycle was slowed for the candidate (`profile.time_optimal_cycle_limits`): the cycle time as fast as its torque allows. It passes, but not at that time; compare `cycle_s` with the other rows, or use `--rank-by time`. Empty: nothing was slowed |
| `energy_j` | Energy from the supply per cycle, J: what the drives drew less what they fed back, plus what the braking resistor burned (as the optimiser's front counts it), and what the drives' own electronics turn to heat |
| `thermal_utilisation` | RMS torque over the torque the motor gives continuously, the highest of the motors |
| `drive_current_utilisation` | The drive's RMS current over its rated current (the `drive-current` check) |
| `following_error_m`, `settling_error_m` | The most the tool lagged behind its setpoint, and the most it was off its target late in a dwell, m |
| `inertia_ratio` | Load over motor inertia at mid travel: what the motor turns besides its rotor (the load, and a gearbox's own inertia), reflected to its shaft, over the rotor's; the highest of the motors (with `--motor-id` that motor's). Per axis it is the rigid machine's torque per unit of that axis's acceleration over the motor acceleration it takes, standing |
| `failing` | Every check that fails, separated by `;` |
| `estimated` | What the motor and drive leave to the config's estimates (empty: everything from the catalogue): `motor-winding` (no phase resistance and inductance), `motor-winding-derived` (both worked out of the maker's braking table: Siemens' 1FK2 and 1FT2), `motor-thermal-time`, `motor-pole-pairs`, `motor-brake` (a brake is chosen, the maker prints no inertia and weight with it), `motor-standstill` and `motor-rated` (another maker prints no standstill or no rated values; the other ones stand for them), `drive-max-current` (no peak current printed: Mitsubishi), `drive-base-load` (no base load current: every drive but the S120 Motor Modules), `drive-derating` (the drive's currents derated by installation conditions that are not the rated ones) |
| `u_<check>` | One column per check of any candidate: its utilisation, value over limit (for a life, limit over value), the highest of the motors. Empty where a candidate has no such check |

**Rank by what matters.** `--rank-by` orders the passing candidates by `cost` (the default), `margin` (the tightest check's utilisation), `energy`, `error` (following error), `thermal`, `inertia` (inertia ratio), `drive` (the drive's rated current), `time` (the cycle time, which differs between motors on a time-optimal cycle) or `price` (your price list, `--prices`; the default with it), or by a weighted mix such as `--rank-by cost=1,energy=0.5`: each figure over the best one of the passing candidates, times its weight, summed, so that kilograms and joules weigh as the weights say. Failing candidates follow as before.

**The drive as a dimension.** `--drives neighbours` tries each motor with the drive the catalogue pairs with it and with the next size down and up by rated output current: among the S210 converters of the supply (at 230 V the 1 AC and 3 AC ones, at 400 V the 3 AC ones), the S120 Single Motor Modules, or the maker's drives at the line voltage. `--drives all` tries every drive of the supply. A smaller drive is judged against its own currents (`drive-current`, `drive-peak-current`) and, with effects.drive_current_limit, limits the simulated current. On the EXCT-30 the 1FK2204-5AF runs on the 6SL3210-5HE10-4UF0 (1.2 A) at 0.990 of its rated current, on its paired 5HE10-8UF0 (2.3 A) at 0.52:

```text
$ sim-cli search t-gantry --config crates/machine-t-gantry/exct-30.toml --series 1FK2 --drives neighbours
Not simulated (a part the config cannot take, or a cycle that does not run; the reason is in the table): 0 / 77 candidates
Search time on 16: 47.4 s
motor,drive,cost_kg,result,tightest_check,tightest_utilisation,rank,front,cycle_s,energy_j,thermal_utilisation,drive_current_utilisation,inertia_ratio,estimated
1FK2204-5AF,6SL3210-5HE10-4UF0,7.50,ok,drive-current,0.9901,1,true,2.0480,489.21,0.5253,0.9901,15.293,motor-winding-derived;motor-pole-pairs;drive-base-load
1FK2204-5AF,6SL3210-5HE10-8UF0,7.50,ok,dc-link-energy,0.7936,2,true,2.0480,538.37,0.5253,0.5166,15.293,motor-winding-derived;motor-pole-pairs;drive-base-load
1FK2204-5AF,6SL3210-5HE11-0UF0,7.50,ok,dc-link-energy,0.7936,3,false,2.0480,591.61,0.5253,0.3960,15.293,motor-winding-derived;motor-pole-pairs;drive-base-load
1FK2204-5AK,6SL3210-5HE11-0UF0,7.50,ok,dc-link-energy,0.7782,4,true,2.0480,588.73,1.4007,0.7756,15.293,motor-winding-derived;motor-pole-pairs;drive-base-load
...
```

(Columns picked from the table.) The catalogue has no weight of a drive, so `cost_kg` leaves the drive out; the front and `--rank-by drive` count its size instead.

**Duty mix.** A machine rarely runs one cycle only. Give each cycle as a config of its own, several `--config FILE`, and how often each runs with `--weights W1,W2,...` (1 each without): weight 3 against 1 is three cycles of the first to one of the second. Each candidate runs every cycle with the same parts and is judged on the worst result per check (a peak, a speed, a life) but on the heat over the mix, as the cycles take turns, each w times in a row, in the order given, over and over: the highest the winding's temperature model reaches in that periodic state (its one node, or two with `effects.motor_thermal_nodes`, its resistance rising with its temperature), driven by each cycle's heat; the drive's RMS current through the drive's thermal image (`ratings.drive_overload_time_constant_s`, with the chips where the config has `drive_chip_share`; without a time constant sqrt(Σ w I² t / Σ w t) of the cycles' RMS currents I); `motor-s1` and `thermal_utilisation` as each cycle's share of its limit squared into the motor's one node. Cycles far shorter than the time constants (minutes) give the heat of the mix's mean, cycles far longer the worst cycle's own. `energy_j` and `cycle_s` are the weighted mean per cycle. The parts and `--set` of the command line go into every config; the first config is the one the search is set up on. Each config may have its own path or timing. On the EXCT-30 with three cycles of an empty gripper to one with the 3 kg payload (`exct-30-empty.toml`, not in the repository: `exct-30.toml` with `effects.payload = false`), the 1FK2204-5AF's thermal utilisation drops from 0.53 to 0.47, and its tightest check stays the braking energy of the loaded cycle; the 1FK2104 fail `settling` on the loaded cycle, as alone (27 December 2026):

```text
$ sim-cli search t-gantry --config crates/machine-t-gantry/exct-30.toml --config exct-30-empty.toml --weights 1,3 --series 1FK2 --rank-by cost=1,energy=1
motor,drive,cost_kg,result,tightest_check,tightest_utilisation,rank,front,cycle_s,energy_j,thermal_utilisation,drive_current_utilisation
1FK2204-5AF,6SL3210-5HE10-8UF0,7.50,ok,dc-link-energy,0.7936,1,true,2.0480,526.56,0.4696,0.4798
1FK2204-6AF,6SL3210-5HE11-0UF0,8.80,ok,dc-link-energy,0.8100,2,true,2.0480,564.32,0.3601,0.3769
1FK2204-5AK,6SL3210-5HE11-5UF0,7.50,ok,dc-link-energy,0.7782,3,true,2.0480,658.88,1.2522,0.4322
...
```

**Other parts than motors.** `search MACHINE --part KIND` tries every part of one kind instead of motors: `coupling`, `brake`, `pinion`, `rack`, `valve`, `cup`, `ejector`, `bearing`, `chain`, `scale`, `cable_chain`, `buffer`, `screw_bearing`, `rope`, `pulley`, `safety_device` or `safety_relay`. The motor and all else stay as they are. One row per part: `part,part_number,maker,mass_kg,result,tightest_check,tightest_utilisation,refused,estimated`, the passing ones first and the lightest at the top. `refused` says why the machine does not take a part, `estimated` what the maker does not print. Cups are tried as many as the config names (`parts.cup = "...x4"`), one without a name. A part that no check judges passes on every cycle: read `tightest_check` to see whether the part is what limits. The options of the motor search (`--gearboxes`, `--vendor`, ...) do not go with `--part`. In the app it is "Other parts" on the search tab, in Python `search_parts(config, kind)`, for an assistant the tool `find_part`.

**Robust ranking.** `--robust N` judges the first N passing candidates once more, each at the worst corner of the bounds of its own config (`verdicts --bands --worst`; the bounds follow a part put in, as for `verdicts`), and adds the columns `robust_rank`, `robust_result`, `robust_check` and `robust_utilisation`; the error stream says whether the order of the N changes (those that pass at the worst corner first). It costs a worst-corner search per candidate, a few hundred cycles on a config with many bounds: on the EXCT-30 four candidates took 14 minutes on 16 threads. In that run, of 25 December 2026 on an earlier config, all four failed at their worst corner, the first on `thermal-warm-start` (its warm start did not settle there), the second on `settling` (utilisation 3.82), the others on `pulley-bearing-life` (2.01 both), and the order stayed (`search t-gantry --config crates/machine-t-gantry/exct-30.toml --series 1FK2 --robust 4`). With a duty mix each config is judged at its own worst corner, and those verdicts are mixed as the search mixes the cycles (the heat over the mix).

**Gear ratio and pulley radius.** `sim-cli transmission MACHINE` sweeps the gearbox ratio (`--key gearbox.ratio`, the default) or the pulley radius (`--key geometry.pulley_radius_m`) from `--from` to `--to` in `--count` values spaced evenly on a log scale (by default half to twice the config's, 9 values), each run on the cycle with the velocity gain retuned for it, and adds the classic optimum: the value at which the motors need the least torque per unit acceleration (for a pure inertia J_m i + J_L / i is least at i = sqrt(J_L / J_m)). A swept pulley radius takes the pulley's inertia `pulley.inertia_kgm2` with it as a disc of the same width and material, with r⁴. Each row has the torque per unit acceleration (of every axis in turn, summed), the inertia ratio, the cycle time and the result with its tightest check; the error stream says the classic optimum and the best value for the cycle (the passing row with the most margin). With `--gearboxes SERIES` and a motor (`--motor`, or the config's `[parts] motor`) the series' gearboxes that fit the motor within half to twice the best ratio are run as well, rows `catalogue`. The EXCT-30 is a direct drive (ratio 1):

```text
$ sim-cli transmission t-gantry --config crates/machine-t-gantry/exct-30.toml --motor 1FK2104-5AF --from 1 --to 20 --count 7 --gearboxes NRK
Classic optimum (least torque per unit acceleration) and best value for the cycle of gearbox.ratio: 4.8212, 2.7144
kind,value,gearbox,torque_per_acceleration,inertia_ratio,cycle_s,result,tightest_check,tightest_utilisation,torque_unit
sweep,1.000000,,0.396192,30.5862,2.0480,FAIL,settling,2.2623,N m
sweep,1.647549,,0.257479,11.2680,2.0480,FAIL,settling,1.0413,N m
sweep,2.714418,,0.184297,4.1512,2.0480,ok,dc-link-energy,0.8145,N m
sweep,4.472136,,0.158020,1.5293,2.0480,FAIL,motor-speed,1.0007,N m
classic,4.821192,,0.157575,1.3159,2.0480,FAIL,motor-speed,1.0778,N m
...
catalogue,3.000000,NRK070-04-3,0.190350,3.6985,2.0480,ok,dc-link-energy,0.8683,N m
catalogue,4.000000,NRK070-04-4,0.174208,2.1239,2.0480,ok,motor-speed,0.8950,N m
catalogue,5.000000,NRK070-04-5,0.172262,1.4019,2.0480,FAIL,motor-speed,1.1177,N m
...
```

The classic optimum (4.8) needs the least torque but fails: the motor would have to turn 1.08 times its maximum speed. The direct drive (ratio 1) and the ratio 1.65 fail as well, on `settling` (see [parts by name](#check-a-real-catalogue-machine)). At 2.7 the cycle passes; at 4.5 the motor's speed limit is just passed. The best for this cycle is 2.71, and the NRK gearboxes of ratio 3 and 4 that fit the frame pass, those of ratio 5 do not. `search --gearboxes SERIES` does the same on a direct drive: it tries each motor without a gearbox and with the series' gearboxes around its own classic optimum (the square root of the load's inertia over its rotor's); on a geared machine around the config's ratio, as before.

**Gearbox radial load per motor.** `gearbox-radial-load` is judged per motor: each shaft's peak radial load against that motor's own `ratings.shaft_max_radial_load_n` (a smaller Z gearbox has its own, `[ratings.<id>]`). Before 14 November it was judged once for the machine, the highest shaft against the shared rating; a machine that reports no shaft of its own motors still is.

### Which kinematics for a task

`sim-cli compare-kinematics TASK.toml --machines ID,ID,...` runs one task on several kinematics and gives per machine the best combination of parts side by side. The task file ([`examples/pick-place-task.toml`](../examples/pick-place-task.toml)) is in tool space:

| Key | Meaning |
| --- | --- |
| `pick`, `place` | x, y, z in m from each machine's origin, z up |
| `lift_m` | How far the tool lifts above pick and place |
| `dwell_s` | How long the gripper acts at pick and at place |
| `pick_deg`, `place_deg` | How the part lies about z at the pick and has to lie at the place, degrees; also per `[[job]]`. The tool turns while it moves, the shortest way round that the turning axis's limits leave. A machine without a turning axis is refused (`task-turn-missing`). Left out: no turn |
| `payload_inertia_kgm2` | The part's inertia about the turning axis, put into the config's payload inertia. On an arm it is about the part's own centre |
| `payload_kg` | The payload, put into each config's `mass.payload_kg` (refused on a machine whose config has none) |
| `cycle_time_s` or `rate_per_min` | The target: one pick and one place in this time; `meets` says whether the best candidate passes and is that fast |
| `via` | Optional points the way across passes through (the `via` of `[[cycle.segment]]`) |
| `set` | Optional settings made on every machine's config, e.g. `['profile.cycle_timing = "time_optimal"']` |
| `[origin]` | Optional, per machine id, its origin in its own tool coordinates (one value per axis); by default the middle of its axis ranges |

Each machine gets the cycle: start above the pick, down to it (the gripper closes and dwells), up, across through the via points, down to the place (it opens), up, back. A task position goes to the machine's axis of id `x`, `y` or `z` (in m); its other axes stay at the origin. A machine the task cannot be mapped onto is listed with why: `task-axis-missing` (the task moves along an axis the machine has not, e.g. z on the H-bot), `task-out-of-range` (a pose beyond an axis's range), the machine's own reason for a pose it cannot reach (e.g. outside a delta's working range), `task-payload`, `task-origin` or `task-set`. Then the catalogue search runs on each, at each machine's own supply unless `--supply` or `--vendor` names one, with `--series`, `--gearboxes`, `--drives` and `--rank-by` as for `search`. Machines by id, and each `--machine-file FILE` as well, each with its default config and `--set`.

```text
$ sim-cli compare-kinematics examples/pick-place-task.toml --machines t-gantry,delta-d3,delta-d2 --machine-file machines/h-bot.toml --series 1FK2
machine,result,refused,motor,gearbox,drive,supply,cost_kg,cycle_s,target_s,meets,energy_j,tightest_check,tightest_utilisation,thermal_utilisation,following_error_m,inertia_ratio,passing,tried,estimated
t-gantry,ok,,1FK2203-2AK,,6SL3210-5HE10-4UF0,400v,3.06,2.0720,1.5000,false,415.24,settling,0.9950,0.6766,4.0277e-4,5.770,26,28,motor-winding-derived;motor-pole-pairs;drive-base-load
delta-d3,ok,,1FK2104-5AF,,6SL3210-5HE10-8UF0,400v,11.10,0.7620,1.5000,true,244.12,settling,0.7674,0.7462,1.4442e-3,34.063,22,28,motor-winding-derived;motor-pole-pairs;drive-base-load
delta-d2,ok,,1FK2104-5AF,,6SL3210-5HE10-8UF0,400v,7.40,0.7620,1.5000,true,181.75,motor-s1,0.6310,0.6311,8.8504e-4,18.963,22,28,motor-winding-derived;motor-pole-pairs;drive-base-load
h-bot,refused,task-axis-missing z,,,,,,,1.5000,false,,,,,,,0,0,
```

The gantry's lightest motor passes, but its cycle at the gantry's own axis limits takes 2.07 s against the 1.5 s asked; both deltas make it in 0.76 s. The cycle is timed as each config times it; to compare at the motors' limits, set the timing in `set`.

The Python function `sizing` gives the same columns ([Python](python.md)).

## From a task to a machine, and why a cycle takes as long as it does

Four commands design instead of checking what is there. The app has them on the tab **Design**, its simple mode as **I have a
task** above the machines' cards and **Why does it take this long?** under a result.

### A machine for a task

`sim-cli design TASK.toml` searches dimensions, place, speed limits, motors, gearboxes and drives together and proposes three
machines: the lightest (with `--prices FILE` the cheapest), the fastest and the most economical, all of which do the task and
pass every check. `--write PREFIX` writes them as configs.

```text
$ sim-cli design examples/design-task.toml --quick --series 1FK2 --write picker
```

The task file is the one of `compare-kinematics` with these keys more:

| Key | Meaning |
| --- | --- |
| `[[job]]` with `pick`, `place`, `pick_deg`, `place_deg` | Several jobs, done one after the other, in place of `pick` and `place` |
| `accuracy_m` | How near to its target the tool has to be when a dwell starts (`settling`) |
| `life_h` | The life the guides, gearboxes and bearings have to reach |
| `max_power_w` | The most mean power from the supply (`supply-power`) |
| `[space]` with `centre_m`, `size_m` | The room the whole machine has to stay in over its cycle (`fits-space`) |
| `[[forbidden]]` with `name`, `centre_m`, `size_m` | Boxes it has to stay out of (`collision`) |
| `mount = "free"`, or `[mount]` with `at_m`, `turn_deg` | Where the machine stands: searched; or at a place, turned by quarter turns about z. Left out: the task in the middle of the axes' ranges |
| `[sizes]` | Dimensions kept to, by config key: a value or `[least, most]` |

How it searches: a Latin hypercube of `--sets` sets of dimensions and places (2000, `--quick` 400) is weighed on the rigid
machine, which costs no simulation: whether it reaches every point, fits the room and how its motors are strained. The best
`--simulated` (50, `--quick` 5) and a few drawn at random are simulated with every motor that fits, then the best are refined
in small steps and driven faster until a check fails. Everything proposed was simulated and judged. The full search also judges
the proposals in the error bands. The result is the best found, not proven to be the best there is; the same `--seed` gives the
same result. Where nothing does the task it says what comes nearest and what fails there, and exits 1.

Which dimensions a machine may change stands in its `design.toml` ([config reference](config-reference.md#designtoml)). Without
`--machines` every machine that has one is tried, which takes some minutes (`--quick`: under a minute each); `--machine-file` adds a machine file. The weight is that of the motors,
gearboxes and moving structure, not of the frame. `examples/design-task.toml` has every key.

### The stand, the beam and the counterweight

`sim-cli stand <machine> --table 1.4x0.6x0.8 --profile "8 80x80" --write out.toml` puts a machine on a table of aluminium profile;
it prints each member's weight and stress and the lowest frequencies. `--choose stand` tries every profile of item and Bosch
Rexroth there, `--choose beam` as the T-gantry's beam, and names the lightest that keeps the limits in `[ratings]`. In the app:
**Design**, section *Stand and beam*. Corners count as perfectly stiff unless `stand.joint_stiffness_nm_rad` says otherwise, so a
real stand is softer.

A counterweight, a gas spring or a spring that helps a lifting axis is a `[[balancer]]` in the config
([config reference](config-reference.md#balancer)), with `effects.balancer = true`:

```toml
[[balancer]]
axis = "z"
kind = "counterweight"
mass_kg = 5.0
carried_by = ["x"]
```

The verdicts then also say whether the rope stays taut, whether the spring's stroke is enough and whether the brake holds the load
alone if the balancer fails.

A `[payload.product]` says how tall and wide the product is; the verdicts `product-tip` and `product-slip` say whether it stays put.

### Do rods, welds and bolts hold?

Say in the config which signal loads which part, and every run judges it:

```toml
[strength]
fatigue_safety_factor = 1.35         # [estimate]

[[strength.weld]]
id = "bracket"
force = "axis.x.guide_load"              # a signal of your machine
area_m2 = 4.0e-4
detail_category_pa = 40e6            # [estimate] from the table of your standard

[[strength.bolt]]
id = "gearbox flange"
size = "M8"
grade = "8.8"
count = 4
axial = "axis.x.guide_load"
thread_friction = 0.12               # [estimate]
tightening_factor = 1.6
load_factor = 0.2                    # [estimate]
settling_loss_n = 1500.0             # [estimate]
```

`sim-cli strength MACHINE --config FILE` lists every strut, weld and bolt and the members of a `[stand]`: buckling, yielding, fatigue
over `ratings.required_life_h`, the joint opening or slipping. Each figure is the share of what the part bears; over 1 it fails. A share of 0
for fatigue means that no swing of the cycle is large enough to count.

```text
$ sim-cli strength single-axis --config mine.toml
quantity,of,value,standard_error,unit,limit,result,low,high
weld-fatigue,bracket,0.000000e0,,,1.000000e0,ok,,
bolt-stress,gearbox flange,8.226566e-1,,,1.000000e0,ok,,
bolt-opening,gearbox flange,1.160313e-3,,,1.000000e0,ok,,
bolt-fatigue,gearbox flange,2.471777e-4,,,1.000000e0,ok,,
```

`verdicts`, the report and the app's checks show the worst part of each. All keys are in the
[config reference](config-reference.md#strength), the formulas and what they leave out in the [model reference](model-reference.md#strength).
In the app: tab Commissioning; in Python `strength`, over MCP `strength_of_parts`. It is a layout check: the proof for a certificate has
conditions a program cannot see, such as how the weld is made and tested.

### A customer's project, and the offer

A project is a folder with a `project.toml`: what the customer asked for, the machines tried for it, how far each has got, and what
the offer needs. [`examples/project`](../examples/project/project.toml) is one.

```text
$ sim-cli project new cell-7 --name "Cell 7"
$ sim-cli project add cell-7 t-gantry --config my.toml --motor 1FK2205-4AF --name "Gantry"
$ sim-cli project check cell-7
$ sim-cli project status cell-7 "Gantry" chosen
$ sim-cli project offer cell-7 --out offer.pdf
```

`add` copies the config file into the folder, with its comments, and writes what the command line sets on top as the variant's `set`.
`check` runs every variant and prints a table, one line per variant, with the value and the result of every requirement; the exit code is
1 where no variant meets them all. A requirement is about one of these (`of`), within `min` and `max`:

| `of` | What |
| --- | --- |
| `cycle_time_s`, `energy_j`, `power_w` | Of one pass: its time, the energy from the supply, the two divided |
| `path_error_m`, `tracking_error_m`, `dwell_error_m` | How far the tool was from its path, from its setpoint, and from its target in a dwell |
| `parts_mass_kg`, `price` | The parts named in `[parts]`, with the offer's own positions in the price; open where the catalogue or the price list lacks one |
| `checks` | How many of the simulation's checks fail (`max = 0` without a limit) |
| a check, `motor-thermal` | Its value, on the motor nearest its limit; without `min` and `max` its own limit counts |
| a config value, `mass.payload_kg` | The value itself |

The offer has the logo (PNG, JPEG or SVG; a PDF takes a JPEG or a PNG without transparency), the company, the performance against
what was asked, the parts with prices and the assumptions: your notes, the checks that rest on estimates, and the ones not
judged. `markup = 0.25` sells the parts at 1.25 times the prices of the list; the offer does not say it. A part without a price stays
in the offer as open, and the sum is then called incomplete.

The app has all of it in its tab Project: the variants side by side, the machine shown added with a button, a variant opened, the offer
written. In Python it is `project_check`, over MCP `check_project`. Customers' names and prices stay in your folder: no error
message repeats them.

### The machine as a CAD file

`sim-cli cad delta-d3 --out delta.step` writes the bodies the 3D view draws, boxes and cylinders by name, in place and in colour, as a
STEP assembly in mm (AP214, z up); `--out delta.glb` writes the same as GLB in m, `--out delta.3mf`
as 3MF in mm with closed meshes, names and colours. `--pose 0,0.1,-0.8` puts the tool elsewhere than at the
start. The app's button CAD file… (tab Config file) writes the machine as it stands on the screen, Python has `cad`, MCP `export_cad`.
The bodies are envelopes for planning the room the machine takes, **not a manufacturing drawing**; the file says so too. Toothed belts
and webs are strips 4 mm thick, ropes and rods are round.

### The machine and its cycle for other programs

`sim-cli export MACHINE --out FILE` writes the file its ending names. `--path FILE` puts a path or program in place of the cycle. A machine
or a motion the format cannot hold is refused with the reason. In the app it is the button For other programs… (tab Config file; without
the workbook), in Python `export`, over MCP `export_for`.

| Ending | For | What is in it |
|---|---|---|
| `.xlsx` | Excel, LibreOffice | The tables of `analyze`, `verdicts`, `parts` and `run` (`--time`, `--every`), a sheet each: real numbers, units in the frozen header row. Any other command's `--out FILE.xlsx` writes its one table |
| `.3mf` | 3D printing, CAD | The bodies the 3D view draws, as `cad` writes them |
| `.xml` | MuJoCo (MJCF) | Bodies with mass, centre of mass and inertia, joints with limits, motors with gear and torque limit, damping, dry friction and rotor inertia |
| `.urdf`, `.zip` | ROS 2 | The same as a URDF with a `ros2_control` block; the package adds `package.xml`, a launch file, joint limits and controllers |
| `.yaml` | ROS 2 | The cycle or path as a JointTrajectory, a point every 10 ms with positions and velocities |
| `.src`, `.mod`, `.nc` (`.ngc`, `.gcode`) | KUKA KRL, ABB RAPID, G-code | Points, speeds, blending, waits and gripper outputs; the header names the units, the frame and what to check |

What to know before you use them:

- **Test a robot program at low speed on the real cell, with the tool, base and payload set there.** The controller plans its own
  accelerations, so its time differs from the simulated one. The robot itself is not in the file, and neither is a check that it reaches
  the points or the speeds: a KUKA stops at a `$VEL.CP` above its own `$VEL_MA.CP`.
- MuJoCo and ROS get rigid bodies. Belt and gearbox elasticity, backlash, the control loops and the supply stay here.
- A delta has closed chains. MuJoCo gets them as `equality` constraints; a URDF is a tree and cannot hold them, so it is refused. Every
  machine without a rigid model of its bodies (hexapod, tripod, cable robot and others) is refused by both. A machine file is written
  where its axes stand on each other (the portals, an H-bot, single axes); one with turning axes, a yawing bridge, a counterweight or
  idlers that couple two axes (the CoreXY) is refused.
- A robot program needs a tool moved in x, y, z. Jobs with conveyor tracking, cams, splines, pressing or signals to wait for are refused.
- On 27 December 2026 we opened every file the shipped machines give: MJCF and URDF in MuJoCo 4.2, the URDF in yourdfpy too, 3MF in lib3mf
  in strict mode, the workbooks in openpyxl, all without a warning. We have not opened the files in Excel, ROS 2, a slicer, a KUKA, an ABB
  or a CNC control.

### The machine as an Asset Administration Shell

`sim-cli aas t-gantry --config my.toml --shell shell.toml --out machine.aasx` writes a package that other programs of Industry 4.0 read (AASX
Package Explorer, BaSyx): the nameplate, the technical data, the parts and the simulation model with its FMU, each after the IDTA's
submodel template (02006 4.0, 02003 2.0, 02011 1.1, 02005 1.1). [`examples/shell.toml`](../examples/shell.toml) says what is needed from you: an
address of your own that every id starts with, who makes the machine and where, the product's name and numbers, and the version of the
model. Nothing is made up: what is missing is refused by its key or stays out. The list of parts has what `[parts]` names and is left
out where the config names none. With a `serial_number` the shell is that of one machine, without of a type. The values are those of
the simulation, and the shell says so. `tools/aas/check_shell.py` checks a package with the IDTA's own test tool and against the templates.
Not covered: signing the package, and the older versions of the templates.

### A machine from a CAD file

The app's tab **From CAD** makes a machine of a STEP file, the way back from the export above:

1. Read the file. The 3D view shows its solids in place of the machine; say which of the file's axes is up.
2. Click a round face (a bore, a shaft, a bearing seat) and make it a turning joint, or a flat one and make it a sliding joint, from the
   base outwards. Set the limits; the slider beside them moves what the joint carries, so a wrong axis shows at once.
3. Give each solid to the base or to a joint, and say what it is made of. Mass, centre and inertia come from its volume and the
   material's density. A motor or a bought part is not solid through: choose **Mass** and type what it weighs.
4. Click a face for the tool point, then **Create machine**: a machine file with a mesh per link beside it, opened at once.

**Save selection** keeps joints, solids and masses as a small TOML file for a changed CAD file. `sim-cli from-cad robot.step` lists the
solids, `--faces` the axes there are to choose from, and `--plan selection.toml --out robot.toml` writes the machine without the app; in Python these are
`cad_solids` and `from_cad`.

What to know: serial chains only (arms, gantries), not deltas or other closed loops. The motors, gearboxes and gains of the new
machine are placeholders until you choose them, and it carries no payload until you enter one (`arm.payload_kg`). The meshes are only drawn: collision checks still use the links as lines. A solid whose surface has gaps is marked,
and needs a typed mass. Read were files of OpenCascade and hand-made ones; an export of SolidWorks, NX or Inventor has not been tried
yet. What could not be read is listed. Units are the file's own, inches too; a file that names no unit of length is read as mm, and the app, the
command line and Python (as a warning) say so: compare one dimension before you go on.

### Why does the cycle take this long?

`sim-cli why <machine>` splits the cycle time by its causes: an axis at its speed, acceleration or jerk limit, a motor at its
torque, dwells, grippers, waiting for a sensor or a part, settling. Then it tries single changes, each in a run of its own, and
says what each brings in time, energy and reserve: a limit 20 % higher, a dimension 10 % larger or smaller, a tenth less dwell,
the next motor, a switch such as the friction feedforward. Where a check fails, the changes that make it pass or bring it nearer
come first. Two changes together do not add up; for that there are `optimise` and `design`. In the app each has a button **Take
over**, which one Undo takes back. The sizing report has the answer before its verdicts.

### The best order and the best place

`sim-cli order <machine>` puts the jobs of a cycle with several picks and places in the order with the shortest ways between
them: up to twelve jobs proven, more by swapping. `sim-cli place <machine> --goal cycle|energy|reserve` moves and turns the
whole task within the working range and simulates the best places; the table has every place tried, for a map. `--write FILE`
writes the config with what was found.

## See how far the numerics may be off

```text
sim-cli numerics delta-d3
sim-cli verdicts delta-d3 --numerics
```

`numerics` runs the cycle again at half and a quarter of the integration's step and gives, for every figure (peak and RMS torque, currents, temperatures, the error at the tool, ...) and every check, how far the value may be off: `error` in the value's own unit, the part of it that comes from reading the figures at every step only (`sampling_error`), and the `order` it closed in with (4 is the method's own; empty where contacts or stick-slip keep it from closing in evenly). `verdicts --numerics` adds `numerical_error` and `numerical_order` to its table. A check that passes by less than its error is `undecided` and makes the exit code 1. `report --numerics` puts the table into the report; in the app tick "numerical error" beside "Check the cycle", on the [browser page](web.md) beside "Run sizing check". Without it, each of them says that the numerical error was not checked. [How it is worked out](model-reference.md#how-far-the-numerics-may-have-a-figure-wrong).

## See which unknown parameters matter, and judge with error bands

A config gives each uncertain value a low and a high bound in `[bounds]`, a table that mirrors the config:

```toml
[bounds]
belt.pretension_n = [350.0, 550.0]
friction_x.coulomb_n = [12.0, 26.0]
```

A part named in `[parts]` or by `--motor`, `--supply`, `--drive`, ... carries its own values, and the bounds of those values follow it: they are scaled by the part's value over the config's own, so a band keeps its width relative to the value (see [config reference](config-reference.md#bounds)). EXCT-30's braking threshold bounds, 750 to 790 V around 770 V on its 540 V bus, move with the threshold for a 230 V motor and drive, which follows their 325 V bus.

**Sensitivity.** The cycle is run with each parameter at its low and at its high value, one at a time, and the rows are sorted by how much the results change. `ratings.bearing_reliability_percent` is left out: it is a choice of how to judge, and 20 % either way leaves its range of 90 to 99.95 %:

```text
$ sim-cli sensitivity t-gantry --config crates/machine-t-gantry/exct-30.toml --group mass --group friction_x --group belt
parameter,value,low,high,peak_torque_low,peak_torque_high,rms_torque_low,rms_torque_high,cycle_time_low,cycle_time_high,belt_tension_min_low_n,belt_tension_min_high_n
friction_x.viscous_n_s_m,20.0,10.0,40.0,-0.0416,+0.0833,-0.0157,+0.0429,+0.0000,+0.0000,262.96,239.35
mass.z_axis_kg,4.7,3.7600000000000002,5.64,-0.0622,+0.0628,-0.0643,+0.0657,+0.0000,+0.0000,266.02,244.18
mass.carriage_kg,7.3,5.84,8.76,-0.0570,+0.0577,-0.0463,+0.0478,+0.0000,+0.0000,269.11,240.75
mass.payload_kg,3.0,2.4000000000000004,3.5999999999999996,-0.0335,+0.0338,-0.0264,+0.0268,+0.0000,+0.0000,262.30,247.83
friction_x.coulomb_n,20.0,12.0,26.0,-0.0200,+0.0153,-0.0086,+0.0073,+0.0000,+0.0000,260.49,251.06
...
belt.pretension_n,450.0,350.0,550.0,+0.0001,+0.0001,+0.0000,-0.0000,+0.0000,+0.0000,155.09,355.09
belt.damping_n_s_m,100.0,50.0,200.0,+0.0001,-0.0001,-0.0001,+0.0000,+0.0000,+0.0000,255.11,255.03
```

| Column | Meaning |
| --- | --- |
| `parameter`, `value` | Config path and its value in the config |
| `low`, `high` | The two values the cycle was run with: the config's bounds, or the value times (1 − delta) and (1 + delta) where it has none |
| `peak_torque_low`, `_high` | Relative change of the peak torque (a fraction: `+0.0833` is +8.33 %), of the motor it changes most |
| `rms_torque_low`, `_high` | The same for the RMS torque |
| `cycle_time_low`, `_high` | Relative change of the cycle time |
| `belt_tension_min_low_n`, `_high_n` | Lowest belt tension in N at the low and at the high value. An absolute value, not a change |

| Option | Effect |
| --- | --- |
| `--group TABLE` | Only vary this config table. Repeatable. Without it every table is varied except `sim`, `effects`, `drive`, `profile`, `start`, `axis` and `temperature` |
| `--delta FRACTION` | Width for values without bounds. Default 0.2 |

The masses in the example have no bounds in the config, so they were varied by 20 %. A parameter whose changed value the machine refuses is left out of the table. The pretension hardly moves the torques, so it stands far down, but it sets the lowest belt tension: 155 N at its low bound. A parameter that only a switched-off effect uses would change nothing, so it is left out too.

**Error bands on the verdicts.**

```text
$ sim-cli verdicts t-gantry --config crates/machine-t-gantry/exct-30.toml --bands
Thermal start: warm, at the rises the cycle settles at; largest change of a rise over the measured pass 0.000 K
check,motor,value,limit,result,low,high,worst_case,limit_low,limit_high,unit,source,note
motor-peak,a,0.3057,1.000,ok,0.2950,0.3275,ok,1.000,1.000,1,derived,
motor-thermal,a,9.335,100.0,ok,9.172,9.787,ok,100.0,100.0,K,catalogue,
motor-s1,a,1.526,5.836,ok,1.502,1.591,ok,5.836,5.836,N m,catalogue,
motor-speed,a,157.0,628.3,ok,157.0,157.0,ok,628.3,628.3,rad/s,catalogue,
drive-current,a,1.203,5.000,ok,1.183,1.256,ok,5.000,5.000,A,catalogue,
drive-peak-current,a,3.002,19.00,ok,2.896,3.217,ok,19.00,19.00,A,catalogue,
pulley-torque,a,3.179,12.50,ok,3.046,3.446,ok,12.50,12.50,N m,catalogue,
gearbox-radial-load,a,984.7,2000,ok,784.7,1185,ok,1500,3000,N,estimate,
pulley-bearing-life,a,326114,20000,ok,73226,1196053,ok,20000,20000,h,estimate,
...
belt-tooth-load,a,0.3591,1.000,ok,0.2992,0.5130,ok,1.000,1.000,1,chosen,
dc-link-energy,a,26.18,41.88,ok,20.02,30.45,ok,20.94,83.76,J,estimate,
dc-link-overvoltage,a,692.8,820.0,ok,621.1,770.0,ok,820.0,820.0,V,catalogue,
...
settling,,0.00004027,0.0001000,ok,0.00003574,0.00004392,ok,0.0001000,0.0001000,m,fixed,
...
belt-tension,,555.8,2140,ok,455.8,655.8,ok,1434,3210,N,estimate,
belt-least-tension,,255.1,0,ok,155.1,355.1,ok,0,0,N,chosen,
...
guide-load,,185.4,2000,ok,177.6,279.7,ok,1000,4000,N,estimate,
guide-life,,3656884,20000,ok,457110,29255070,ok,20000,20000,h,estimate,life-above-1e6-h
thermal-warm-start,,0.00007058,0.1000,ok,0.00004013,0.0001242,ok,0.1000,0.1000,K,fixed,
...
braking-resistor-continuous,a,,,,2.556,2.556,ok,100.0,100.0,W,catalogue,only-at-bounds
braking-resistor-peak,a,,,,108.9,108.9,ok,5700,5700,W,catalogue,only-at-bounds
```

`low` and `high` are the lowest and highest value the check took over all runs: the config as it is, and each bounded parameter at its low and at its high bound. `worst_case` is `ok` only if the check passed in every run. Here every check passes in every run: with the belt set to its low bound of 350 N the slackest section keeps 155 N, the tool is at most 0.044 mm off its target in the dwell, and the belt pulls a pulley shaft with at most 1202 N. The pulley shaft bearings last 324600 h as written and at least 72900 h, against 20000 h required (motor B's, the lower). Their load rating and the lubrication values behind a_ISO are estimates (Festo publishes none; see the config's comments). This run simulated 133 cycles (66 bounded values, 2 · 66 + 1, as the optimiser's error bands below count them) on all processor cores.

`limit_low` and `limit_high` are the lowest and highest limit over the runs: a limit with bounds of its own (the DC
link's room, a rating with `[bounds]`) moves too, and a worst case may fail on the limit alone (the mover track's
`mover-guide-load`). A row that passes as written but fails at a bound has the note `fails-within-bounds` (the report
and the app say "ok, fails within bounds", and the app's summary turns amber). A row that only a run at a bound brought
up (the crane's `thermal-cycle-repeat`, where one bound's warm start did not converge; a braking resistor that only a
bound needs) has empty `value`, `limit` and `result`, which are the config's as it is, and the note `only-at-bounds`.

An earlier state of this config failed here: with 300 N of pretension a belt set to 200 N went slack, and with the frame at the soft end of its bounds the tool was 0.16 mm off in the dwell, against a tolerance of 0.1 mm (the tool position counts the frame's sway). The pretension was raised to 450 N, the X jerk limit lowered from 500 to 150 m/s³, and input shaping and corner blending were switched on; later a second shaper at 17.5 Hz was added for the worst corner (below). The cycle takes 2.048 s now, against 2.136 s before. The tool position counts the X beam's sag too: with the beam's stiffness guessed at 8.4e4 N m² and half of it at the low bound the tool was 0.109 mm off; worked out from the outline in Festo's CAD model and the axis's weight it is 7.3e5 N m² (at least 4.7e5), and `settling` passes at every bound (24 December 2026).

**All bounded values at once.** With `--samples N` the cycle is run N times, each time with all bounded values between their bounds:

```text
$ sim-cli verdicts t-gantry --config crates/machine-t-gantry/exct-30.toml --bands --samples 200
Thermal start: warm, at the rises the cycle settles at; largest change of a rise over the measured pass 0.000 K
check,motor,value,limit,result,low,high,worst_case,pass_share,limit_low,limit_high,unit,source,note
motor-peak,a,0.3057,1.000,ok,0.2885,0.3542,ok,1.000,1.000,1.000,1,derived,
motor-thermal,a,9.335,100.0,ok,9.023,10.25,ok,1.000,100.0,100.0,K,catalogue,
motor-s1,a,1.526,5.836,ok,1.483,1.660,ok,1.000,5.836,5.836,N m,catalogue,
motor-speed,a,157.0,628.3,ok,156.9,157.0,ok,1.000,628.3,628.3,rad/s,catalogue,
drive-current,a,1.203,5.000,ok,1.165,1.309,ok,1.000,5.000,5.000,A,catalogue,
drive-peak-current,a,3.002,19.00,ok,2.832,3.480,ok,1.000,19.00,19.00,A,catalogue,
pulley-torque,a,3.179,12.50,ok,2.957,3.746,ok,1.000,12.50,12.50,N m,catalogue,
gearbox-radial-load,a,984.7,2000,ok,785.4,1191,ok,1.000,1502,2996,N,estimate,
pulley-bearing-life,a,326114,20000,ok,25340,4032567,ok,1.000,20000,20000,h,estimate,
...
belt-tooth-load,a,0.3591,1.000,ok,0.2902,0.5542,ok,1.000,1.000,1.000,1,chosen,
dc-link-energy,a,26.18,41.88,ok,16.12,32.92,ok,1.000,19.68,88.68,J,estimate,
dc-link-overvoltage,a,692.8,820.0,ok,604.6,786.9,ok,1.000,820.0,820.0,V,catalogue,
...
settling,,0.00004027,0.0001000,ok,0.00002822,0.00004610,ok,1.000,0.0001000,0.0001000,m,fixed,
...
belt-tension,,555.8,2140,ok,454.6,659.0,ok,1.000,1438,3207,N,estimate,
belt-least-tension,,255.1,0,ok,139.9,356.9,ok,1.000,0,0,N,chosen,
...
guide-load,,185.4,2000,ok,171.4,320.7,ok,1.000,1005,3993,N,estimate,
guide-life,,3656884,20000,ok,213655,24862067,ok,1.000,20000,20000,h,estimate,life-above-1e6-h
thermal-warm-start,,0.00007058,0.1000,ok,0.00002548,0.0002381,ok,1.000,0.1000,0.1000,K,fixed,
braking-resistor-continuous,a,,,,0.05652,5.398,ok,1.000,100.0,100.0,W,catalogue,only-at-bounds
braking-resistor-peak,a,,,,9.056,220.7,ok,1.000,5700,5700,W,catalogue,only-at-bounds
...
```

The values are drawn as a Latin hypercube: each value's range is cut into N equal parts, each part is used in exactly one run, and the order of the parts is random per value. The random numbers come from `--seed S` (default 1), so the same call gives the same table. `low`, `high` and `worst_case` are the envelope of these runs and the config as it is. `pass_share` is the share of the runs, the config as it is included, in which the check passed. Here the bands are wider than one at a time (140 N instead of 155 N in the slackest section, 0.046 mm instead of 0.044 mm off in the dwell, 1209 N instead of 1202 N on a pulley shaft), and every check passes in all 201 runs. The pulley shaft bearings last 25250 h at least, near the 20000 h required.

`--samples` without `--bands`, 0 samples, a fraction, and `--seed` without `--samples` are refused (exit code 2). The runs of both kinds use all processor cores.

**The worst corner.** With `--worst` the bands search, per check, for the combination of bounds that makes it worst:

```text
$ sim-cli verdicts t-gantry --config crates/machine-t-gantry/exct-30.toml --bands --worst
Cycles simulated in the search for the worst corners: 3461
check,motor,worst,limit,worst_case,at_high_bound,at_low_bound,unit,source,note
motor-peak,a,0.4114,1.000,ok,beam.bending_stiffness_nm2;beam.damping_ratio;beam.mass_kg_m;beam.section_modulus_m3;belt.damping_n_s_m;belt.mass_kg_m;belt.tooth_force_n;drive.current_noise_a;drive.encoder_noise_counts;friction_x.bristle_stiffness_n_m;friction_x.coulomb_n;friction_x.stribeck_m_s;friction_x.viscous_n_s_m;friction_z.bristle_damping_n_s_m;friction_z.bristle_stiffness_n_m;friction_z.coulomb_n;friction_z.stiction_n;friction_z.stribeck_m_s;geometry.span_min_m;geometry.z_com_drop_m;geometry.z_tool_drop_m;hard_stop.damping_n_s_m;hard_stop.stiffness_n_m;motor.cogging_nm;motor.d_inductance_h;motor.friction_breakaway_nm;motor.friction_coulomb_nm;motor.friction_stribeck_rad_s;motor.friction_viscous_nm_s_rad;motor.inductance_h;motor.pole_pairs;motor.ripple_fraction;ratings.bearing_contamination_factor;ratings.bearing_lubricant_viscosity_mm2_s;ratings.belt_max_tension_n;ratings.belt_teeth_in_mesh;ratings.braking_resistor_rated_rise_k;ratings.braking_resistor_time_constant_s;ratings.braking_threshold_v;ratings.dc_link_capacitance_uf;ratings.gearbox_gearing_wohler_exponent;ratings.guide_dynamic_load_rating_n;ratings.guide_max_load_n;ratings.line_module_efficiency;ratings.pulley_bearing_fatigue_limit_n;ratings.pulley_bearing_load_rating_n;ratings.pulley_bearing_mean_diameter_mm;ratings.shaft_max_radial_load_n;tool_flex.lateral_stiffness_n_m,belt.pretension_n;frame.damping_n_s_m;frame.mass_kg;frame.stiffness_n_m;friction_x.bristle_damping_n_s_m;friction_x.preload_n;friction_x.stiction_n;friction_z.preload_n;friction_z.viscous_n_s_m;gearbox.damping_nm_s_rad;gearbox.stiffness_nm_rad;geometry.guide_spacing_m;motor.cogging_order;motor.friction_smoothing_rad_s;motor.resistance_ohm;tool_flex.damping_n_s_m;tool_flex.tilt_stiffness_nm_rad,1,derived,
...
pulley-bearing-life,a,10047,20000,FAIL,beam.damping_ratio;beam.mass_kg_m;beam.section_modulus_m3;belt.damping_n_s_m;belt.pretension_n;drive.current_noise_a;drive.encoder_noise_counts;frame.damping_n_s_m;friction_x.bristle_damping_n_s_m;friction_x.coulomb_n;friction_x.preload_n;friction_x.stiction_n;friction_x.stribeck_m_s;friction_x.viscous_n_s_m;friction_z.coulomb_n;friction_z.stiction_n;friction_z.stribeck_m_s;gearbox.damping_nm_s_rad;geometry.span_min_m;geometry.z_tool_drop_m;hard_stop.damping_n_s_m;hard_stop.stiffness_n_m;motor.cogging_nm;motor.cogging_order;motor.d_inductance_h;motor.friction_coulomb_nm;motor.friction_viscous_nm_s_rad;motor.pole_pairs;ratings.belt_max_tension_n;ratings.belt_teeth_in_mesh;ratings.braking_resistor_rated_rise_k;ratings.braking_resistor_time_constant_s;ratings.braking_threshold_v;ratings.dc_link_capacitance_uf;ratings.gearbox_gearing_wohler_exponent;ratings.guide_dynamic_load_rating_n;ratings.guide_max_load_n;ratings.line_module_efficiency;ratings.shaft_max_radial_load_n;tool_flex.tilt_stiffness_nm_rad,beam.bending_stiffness_nm2;belt.mass_kg_m;belt.tooth_force_n;frame.mass_kg;frame.stiffness_n_m;friction_x.bristle_stiffness_n_m;friction_z.bristle_damping_n_s_m;friction_z.bristle_stiffness_n_m;friction_z.preload_n;friction_z.viscous_n_s_m;gearbox.stiffness_nm_rad;geometry.guide_spacing_m;geometry.z_com_drop_m;motor.friction_breakaway_nm;motor.friction_smoothing_rad_s;motor.friction_stribeck_rad_s;motor.inductance_h;motor.resistance_ohm;motor.ripple_fraction;ratings.bearing_contamination_factor;ratings.bearing_lubricant_viscosity_mm2_s;ratings.pulley_bearing_fatigue_limit_n;ratings.pulley_bearing_load_rating_n;ratings.pulley_bearing_mean_diameter_mm;tool_flex.damping_n_s_m;tool_flex.lateral_stiffness_n_m,h,estimate,
...
dc-link-energy,a,44.58,92.43,ok,beam.damping_ratio;beam.mass_kg_m;beam.section_modulus_m3;belt.damping_n_s_m;belt.mass_kg_m;belt.pretension_n;drive.current_noise_a;drive.encoder_noise_counts;frame.stiffness_n_m;friction_x.bristle_damping_n_s_m;friction_x.preload_n;friction_z.bristle_stiffness_n_m;friction_z.stiction_n;friction_z.stribeck_m_s;gearbox.damping_nm_s_rad;gearbox.stiffness_nm_rad;geometry.span_min_m;geometry.z_tool_drop_m;hard_stop.damping_n_s_m;hard_stop.stiffness_n_m;motor.cogging_nm;motor.cogging_order;motor.d_inductance_h;motor.friction_smoothing_rad_s;motor.friction_viscous_nm_s_rad;motor.inductance_h;motor.pole_pairs;ratings.bearing_contamination_factor;ratings.bearing_lubricant_viscosity_mm2_s;ratings.belt_max_tension_n;ratings.belt_teeth_in_mesh;ratings.braking_resistor_rated_rise_k;ratings.braking_resistor_time_constant_s;ratings.braking_threshold_v;ratings.dc_link_capacitance_uf;ratings.gearbox_gearing_wohler_exponent;ratings.guide_dynamic_load_rating_n;ratings.guide_max_load_n;ratings.line_module_efficiency;ratings.pulley_bearing_fatigue_limit_n;ratings.pulley_bearing_load_rating_n;ratings.pulley_bearing_mean_diameter_mm;ratings.shaft_max_radial_load_n;tool_flex.lateral_stiffness_n_m,beam.bending_stiffness_nm2;belt.tooth_force_n;frame.damping_n_s_m;frame.mass_kg;friction_x.bristle_stiffness_n_m;friction_x.coulomb_n;friction_x.stiction_n;friction_x.stribeck_m_s;friction_x.viscous_n_s_m;friction_z.bristle_damping_n_s_m;friction_z.coulomb_n;friction_z.preload_n;friction_z.viscous_n_s_m;geometry.guide_spacing_m;geometry.z_com_drop_m;motor.friction_breakaway_nm;motor.friction_coulomb_nm;motor.friction_stribeck_rad_s;motor.resistance_ohm;motor.ripple_fraction;tool_flex.damping_n_s_m;tool_flex.tilt_stiffness_nm_rad,J,estimate,
...
settling,,0.00007343,0.0001000,ok,beam.damping_ratio;beam.mass_kg_m;beam.section_modulus_m3;belt.damping_n_s_m;belt.mass_kg_m;belt.tooth_force_n;drive.current_noise_a;drive.encoder_noise_counts;friction_x.coulomb_n;friction_x.stiction_n;friction_x.stribeck_m_s;friction_z.bristle_stiffness_n_m;friction_z.preload_n;gearbox.damping_nm_s_rad;geometry.span_min_m;geometry.z_com_drop_m;geometry.z_tool_drop_m;hard_stop.damping_n_s_m;hard_stop.stiffness_n_m;motor.cogging_nm;motor.cogging_order;motor.d_inductance_h;motor.friction_smoothing_rad_s;motor.inductance_h;motor.pole_pairs;motor.resistance_ohm;motor.ripple_fraction;ratings.bearing_contamination_factor;ratings.bearing_lubricant_viscosity_mm2_s;ratings.belt_max_tension_n;ratings.belt_teeth_in_mesh;ratings.braking_resistor_rated_rise_k;ratings.braking_resistor_time_constant_s;ratings.braking_threshold_v;ratings.dc_link_capacitance_uf;ratings.gearbox_gearing_wohler_exponent;ratings.guide_dynamic_load_rating_n;ratings.guide_max_load_n;ratings.line_module_efficiency;ratings.pulley_bearing_fatigue_limit_n;ratings.pulley_bearing_load_rating_n;ratings.pulley_bearing_mean_diameter_mm;ratings.shaft_max_radial_load_n,beam.bending_stiffness_nm2;belt.pretension_n;frame.damping_n_s_m;frame.mass_kg;frame.stiffness_n_m;friction_x.bristle_damping_n_s_m;friction_x.bristle_stiffness_n_m;friction_x.preload_n;friction_x.viscous_n_s_m;friction_z.bristle_damping_n_s_m;friction_z.coulomb_n;friction_z.stiction_n;friction_z.stribeck_m_s;friction_z.viscous_n_s_m;gearbox.stiffness_nm_rad;geometry.guide_spacing_m;motor.friction_breakaway_nm;motor.friction_coulomb_nm;motor.friction_stribeck_rad_s;motor.friction_viscous_nm_s_rad;tool_flex.damping_n_s_m;tool_flex.lateral_stiffness_n_m;tool_flex.tilt_stiffness_nm_rad,m,fixed,
belt-tension,,685.2,1434,ok,beam.damping_ratio;beam.mass_kg_m;beam.section_modulus_m3;belt.mass_kg_m;belt.pretension_n;drive.current_noise_a;drive.encoder_noise_counts;frame.mass_kg;friction_x.bristle_stiffness_n_m;friction_x.coulomb_n;friction_x.stiction_n;friction_x.viscous_n_s_m;friction_z.bristle_damping_n_s_m;friction_z.preload_n;friction_z.stiction_n;geometry.span_min_m;geometry.z_com_drop_m;geometry.z_tool_drop_m;hard_stop.damping_n_s_m;hard_stop.stiffness_n_m;motor.cogging_nm;motor.d_inductance_h;motor.friction_breakaway_nm;motor.friction_coulomb_nm;motor.friction_viscous_nm_s_rad;motor.pole_pairs;motor.resistance_ohm;motor.ripple_fraction;ratings.bearing_contamination_factor;ratings.bearing_lubricant_viscosity_mm2_s;ratings.belt_teeth_in_mesh;ratings.braking_resistor_rated_rise_k;ratings.braking_resistor_time_constant_s;ratings.braking_threshold_v;ratings.dc_link_capacitance_uf;ratings.gearbox_gearing_wohler_exponent;ratings.guide_dynamic_load_rating_n;ratings.guide_max_load_n;ratings.line_module_efficiency;ratings.pulley_bearing_fatigue_limit_n;ratings.pulley_bearing_load_rating_n;ratings.pulley_bearing_mean_diameter_mm;ratings.shaft_max_radial_load_n,beam.bending_stiffness_nm2;belt.damping_n_s_m;belt.tooth_force_n;frame.damping_n_s_m;frame.stiffness_n_m;friction_x.bristle_damping_n_s_m;friction_x.preload_n;friction_x.stribeck_m_s;friction_z.bristle_stiffness_n_m;friction_z.coulomb_n;friction_z.stribeck_m_s;friction_z.viscous_n_s_m;gearbox.damping_nm_s_rad;gearbox.stiffness_nm_rad;geometry.guide_spacing_m;motor.cogging_order;motor.friction_smoothing_rad_s;motor.friction_stribeck_rad_s;motor.inductance_h;ratings.belt_max_tension_n;tool_flex.damping_n_s_m;tool_flex.lateral_stiffness_n_m;tool_flex.tilt_stiffness_nm_rad,N,estimate,
belt-least-tension,,92.93,0,ok,beam.bending_stiffness_nm2;beam.damping_ratio;beam.mass_kg_m;beam.section_modulus_m3;belt.mass_kg_m;belt.tooth_force_n;drive.current_noise_a;drive.encoder_noise_counts;frame.mass_kg;friction_x.coulomb_n;friction_x.stiction_n;friction_x.stribeck_m_s;friction_x.viscous_n_s_m;friction_z.bristle_damping_n_s_m;friction_z.bristle_stiffness_n_m;friction_z.coulomb_n;friction_z.stiction_n;friction_z.stribeck_m_s;friction_z.viscous_n_s_m;gearbox.stiffness_nm_rad;geometry.z_com_drop_m;geometry.z_tool_drop_m;hard_stop.damping_n_s_m;hard_stop.stiffness_n_m;motor.cogging_nm;motor.d_inductance_h;motor.friction_coulomb_nm;motor.friction_stribeck_rad_s;motor.friction_viscous_nm_s_rad;motor.inductance_h;motor.pole_pairs;motor.ripple_fraction;ratings.bearing_contamination_factor;ratings.bearing_lubricant_viscosity_mm2_s;ratings.belt_max_tension_n;ratings.belt_teeth_in_mesh;ratings.braking_resistor_rated_rise_k;ratings.braking_resistor_time_constant_s;ratings.braking_threshold_v;ratings.dc_link_capacitance_uf;ratings.gearbox_gearing_wohler_exponent;ratings.guide_dynamic_load_rating_n;ratings.guide_max_load_n;ratings.line_module_efficiency;ratings.pulley_bearing_fatigue_limit_n;ratings.pulley_bearing_load_rating_n;ratings.pulley_bearing_mean_diameter_mm;ratings.shaft_max_radial_load_n;tool_flex.lateral_stiffness_n_m;tool_flex.tilt_stiffness_nm_rad,belt.damping_n_s_m;belt.pretension_n;frame.damping_n_s_m;frame.stiffness_n_m;friction_x.bristle_damping_n_s_m;friction_x.bristle_stiffness_n_m;friction_x.preload_n;friction_z.preload_n;gearbox.damping_nm_s_rad;geometry.guide_spacing_m;geometry.span_min_m;motor.cogging_order;motor.friction_breakaway_nm;motor.friction_smoothing_rad_s;motor.resistance_ohm;tool_flex.damping_n_s_m,N,chosen,
guide-load,,380.3,1000,ok,beam.bending_stiffness_nm2;beam.damping_ratio;beam.mass_kg_m;beam.section_modulus_m3;belt.pretension_n;drive.current_noise_a;drive.encoder_noise_counts;frame.mass_kg;friction_x.coulomb_n;friction_x.stiction_n;friction_x.viscous_n_s_m;friction_z.bristle_stiffness_n_m;friction_z.coulomb_n;friction_z.stiction_n;friction_z.stribeck_m_s;friction_z.viscous_n_s_m;gearbox.stiffness_nm_rad;geometry.z_com_drop_m;geometry.z_tool_drop_m;hard_stop.damping_n_s_m;hard_stop.stiffness_n_m;motor.cogging_nm;motor.d_inductance_h;motor.friction_breakaway_nm;motor.friction_coulomb_nm;motor.friction_viscous_nm_s_rad;motor.inductance_h;motor.pole_pairs;motor.ripple_fraction;ratings.bearing_contamination_factor;ratings.bearing_lubricant_viscosity_mm2_s;ratings.belt_max_tension_n;ratings.belt_teeth_in_mesh;ratings.braking_resistor_rated_rise_k;ratings.braking_resistor_time_constant_s;ratings.braking_threshold_v;ratings.dc_link_capacitance_uf;ratings.gearbox_gearing_wohler_exponent;ratings.guide_dynamic_load_rating_n;ratings.line_module_efficiency;ratings.pulley_bearing_fatigue_limit_n;ratings.pulley_bearing_load_rating_n;ratings.pulley_bearing_mean_diameter_mm;ratings.shaft_max_radial_load_n;tool_flex.lateral_stiffness_n_m;tool_flex.tilt_stiffness_nm_rad,belt.damping_n_s_m;belt.mass_kg_m;belt.tooth_force_n;frame.damping_n_s_m;frame.stiffness_n_m;friction_x.bristle_damping_n_s_m;friction_x.bristle_stiffness_n_m;friction_x.preload_n;friction_x.stribeck_m_s;friction_z.bristle_damping_n_s_m;friction_z.preload_n;gearbox.damping_nm_s_rad;geometry.guide_spacing_m;geometry.span_min_m;motor.cogging_order;motor.friction_smoothing_rad_s;motor.friction_stribeck_rad_s;motor.resistance_ohm;ratings.guide_max_load_n;tool_flex.damping_n_s_m,N,estimate,
guide-life,,104543,20000,ok,beam.damping_ratio;beam.mass_kg_m;beam.section_modulus_m3;belt.pretension_n;drive.current_noise_a;drive.encoder_noise_counts;frame.mass_kg;friction_x.bristle_stiffness_n_m;friction_x.coulomb_n;friction_x.stiction_n;friction_x.stribeck_m_s;friction_x.viscous_n_s_m;friction_z.bristle_stiffness_n_m;friction_z.coulomb_n;friction_z.stiction_n;friction_z.stribeck_m_s;friction_z.viscous_n_s_m;gearbox.damping_nm_s_rad;geometry.z_com_drop_m;geometry.z_tool_drop_m;hard_stop.damping_n_s_m;hard_stop.stiffness_n_m;motor.d_inductance_h;motor.friction_breakaway_nm;motor.friction_coulomb_nm;motor.friction_stribeck_rad_s;motor.friction_viscous_nm_s_rad;motor.pole_pairs;motor.resistance_ohm;motor.ripple_fraction;ratings.bearing_contamination_factor;ratings.bearing_lubricant_viscosity_mm2_s;ratings.belt_max_tension_n;ratings.belt_teeth_in_mesh;ratings.braking_resistor_rated_rise_k;ratings.braking_resistor_time_constant_s;ratings.braking_threshold_v;ratings.dc_link_capacitance_uf;ratings.gearbox_gearing_wohler_exponent;ratings.guide_max_load_n;ratings.line_module_efficiency;ratings.pulley_bearing_fatigue_limit_n;ratings.pulley_bearing_load_rating_n;ratings.pulley_bearing_mean_diameter_mm;ratings.shaft_max_radial_load_n,beam.bending_stiffness_nm2;belt.damping_n_s_m;belt.mass_kg_m;belt.tooth_force_n;frame.damping_n_s_m;frame.stiffness_n_m;friction_x.bristle_damping_n_s_m;friction_x.preload_n;friction_z.bristle_damping_n_s_m;friction_z.preload_n;gearbox.stiffness_nm_rad;geometry.guide_spacing_m;geometry.span_min_m;motor.cogging_nm;motor.cogging_order;motor.friction_smoothing_rad_s;motor.inductance_h;ratings.guide_dynamic_load_rating_n;tool_flex.damping_n_s_m;tool_flex.lateral_stiffness_n_m;tool_flex.tilt_stiffness_nm_rad,h,estimate,
thermal-warm-start,,0.007048,0.1000,ok,beam.bending_stiffness_nm2;beam.damping_ratio;beam.mass_kg_m;beam.section_modulus_m3;belt.mass_kg_m;drive.current_noise_a;drive.encoder_noise_counts;frame.damping_n_s_m;frame.mass_kg;friction_x.preload_n;friction_z.bristle_stiffness_n_m;friction_z.coulomb_n;friction_z.stiction_n;friction_z.stribeck_m_s;gearbox.damping_nm_s_rad;gearbox.stiffness_nm_rad;geometry.span_min_m;geometry.z_tool_drop_m;hard_stop.damping_n_s_m;hard_stop.stiffness_n_m;motor.cogging_order;motor.d_inductance_h;motor.friction_smoothing_rad_s;motor.friction_viscous_nm_s_rad;motor.inductance_h;motor.pole_pairs;motor.ripple_fraction;ratings.bearing_contamination_factor;ratings.bearing_lubricant_viscosity_mm2_s;ratings.belt_max_tension_n;ratings.belt_teeth_in_mesh;ratings.braking_resistor_rated_rise_k;ratings.braking_resistor_time_constant_s;ratings.braking_threshold_v;ratings.dc_link_capacitance_uf;ratings.gearbox_gearing_wohler_exponent;ratings.guide_dynamic_load_rating_n;ratings.guide_max_load_n;ratings.line_module_efficiency;ratings.pulley_bearing_fatigue_limit_n;ratings.pulley_bearing_load_rating_n;ratings.pulley_bearing_mean_diameter_mm;ratings.shaft_max_radial_load_n;tool_flex.tilt_stiffness_nm_rad,belt.damping_n_s_m;belt.pretension_n;belt.tooth_force_n;frame.stiffness_n_m;friction_x.bristle_damping_n_s_m;friction_x.bristle_stiffness_n_m;friction_x.coulomb_n;friction_x.stiction_n;friction_x.stribeck_m_s;friction_x.viscous_n_s_m;friction_z.bristle_damping_n_s_m;friction_z.preload_n;friction_z.viscous_n_s_m;geometry.guide_spacing_m;geometry.z_com_drop_m;motor.cogging_nm;motor.friction_breakaway_nm;motor.friction_coulomb_nm;motor.friction_stribeck_rad_s;motor.resistance_ohm;tool_flex.damping_n_s_m;tool_flex.lateral_stiffness_n_m,K,fixed,
```

It starts from the one-at-a-time runs: each check gets the corner where every bounded value is at the bound that made that check worse alone. Then, up to three times, each value that moved the check is flipped to its other bound, one at a time, and what made it worse is kept (all such flips together, or the best one alone, whichever is worse). The last two columns name the values at their high and at their low bound, separated by `;`. "Worse" is judged by the margin to the limit, because some limits are bounded themselves: in this config the DC link's capacitance and threshold, so the `limit` column shows the limit at that corner. `dc-link-energy` is judged by the energy instead: it fails only where the braking resistor is needed and has no rating, and with a resistor the link fills up to its room at every corner that brakes hard, so its margin says nothing (motor B's link is full at 41.88 J at a bound of the bands above, and that check passes; the corner in the table stores 44.58 J of its 92.43 J of room on motor A, with the capacitance and the threshold at their high bounds, against 26.18 J as configured). The one-at-a-time runs and the config as it is count as candidates too, so the worst is never better than the bands; where one of them is the worst, the values it leaves as configured are named in neither column. The search took 3461 cycles here.

On the EXCT-30 it found what neither band mode found: with the 25 Hz shaper alone and all values at their worst at once the tool was 0.115 mm off its target in the dwell, against 0.1 mm allowed (0.044 mm one at a time, 0.046 mm in 200 samples, both with the second shaper below). A second shaper at 17.5 Hz, the peak of the tool's response, brings it to 0.073 mm (the comment of `profile.shaper2_frequency_hz` in the file lists what else was tried). The belt keeps 93 N in its slackest section and the shafts carry 1231 N of their 1500 N at the lowest rating bound. The pulley shaft bearings fail at their worst corner, every bounded value against them at once: 9964 h of 20000 h (motor B's). Their rating and lubrication values are estimates, so this is the part to ask Festo about, not proof that the axis wears out.

`--worst` without `--bands`, or with `--samples` or `--seed`, is refused (exit code 2). The app has it as "worst corner" beside the error bands.

**Global sensitivity: which bounded values to measure first.** The sensitivity above moves one value at a time; `--method` moves all values of `[bounds]` at once and ranks them per result, so a value that matters only together with another one shows too.

```text
$ sim-cli sensitivity t-gantry --method morris --samples 10
Cycles simulated for the global sensitivity: 610
Measure these first: motor-peak:a: mass.z_axis_kg, gearbox.no_load_torque_nm, mass.carriage_kg
...
result,rank,parameter,mu_star,mu,sigma
motor-peak:a,1,mass.z_axis_kg,0.04542,-0.04542,0.002270
motor-peak:a,2,gearbox.no_load_torque_nm,0.02059,-0.02059,0.001023
motor-peak:a,3,mass.carriage_kg,0.01491,-0.01491,0.001795
...
```

`--method morris` is Morris' elementary-effects screening: from a random start on a grid of four levels per value (0, 1/3, 2/3 and 1 of its range) each value is stepped once by 2/3 of its range, in a random order; `--samples` such trajectories (10 by default) cost `samples` × (k + 1) cycles for k bounded values. `--method sobol` gives Sobol' indices (Saltelli's sampling, Jansen's estimators) for the variance of a result: `--samples` N base rows (64 by default), N × (k + 2) cycles. Both use all processor cores and `--seed S` (default 1): the same call gives the same table.

| Column | Meaning |
| --- | --- |
| `result` | What is ranked: a verdict's margin, `check` or `check:motor` (its room to the limit in the check's unit, as `verdicts` shows value and limit: limit − value, or value − limit for the checks that must stay above their limit; negative where it fails), or a figure of the cycle: `peak-torque:motor`, `rms-torque:motor` (N m), `winding-rise:motor` (K), `path-error-peak`, `path-error-rms`, `dwell-error-peak` (m; the dwell error is the settling) |
| `rank` | 1 is the value to measure first for this result |
| `mu_star` (Morris) | Mean of the absolute effects: how much the result changes when the value goes over its whole range, in the result's unit. The ranking figure |
| `mu` (Morris) | Mean of the effects with their sign. Near 0 with a large `mu_star`: the effect changes sign over the range |
| `sigma` (Morris) | Spread of the effects: large against `mu_star` where the effect depends on the other values (interaction) or is curved |
| `first`, `first_low`, `first_high` (Sobol) | Share of the result's variance the value explains alone, with its bootstrap 95 % interval (200 resamples of the rows) |
| `total`, `total_low`, `total_high` (Sobol) | Share with all its interactions; the ranking figure. A value with total 0 does not matter, whatever the others do |

| Option | Effect |
| --- | --- |
| `--method morris\|sobol` | Global instead of one at a time. Refused together with `--delta` |
| `--samples N` | Morris trajectories (10) or Sobol' base rows (64) |
| `--seed S` | Another set of random numbers (1) |
| `--result NAME` | Only the rows of this result. Repeatable; an unknown name is refused (after the runs, which name the results) |
| `--group TABLE` | Only the bounds of this config table. Repeatable |

On the default T-gantry (60 bounded values that act on the cycle, 610 cycles) the ranking is what the physics says:

| Result | 1st | 2nd | 3rd |
| --- | --- | --- | --- |
| `motor-thermal:a` (K of room) | `gearbox.no_load_torque_nm` 2.0 | `mass.z_axis_kg` 1.1 | `motor.friction_coulomb_nm` 1.0 |
| `motor-peak:a` | `mass.z_axis_kg` 0.045 | `gearbox.no_load_torque_nm` 0.021 | `mass.carriage_kg` 0.015 |
| `settling` (m of room) | `mass.z_axis_kg` 3.3e-5 | `belt.stiffness_ea_n` 2.0e-5 | `mass.carriage_kg` 5.5e-6 |
| `path-error-peak` (m) | `frame.stiffness_n_m` 6.5e-5 | `mass.carriage_kg` 4.9e-5 | `mass.z_axis_kg` 3.9e-5 |
| `belt-least-tension` (N of tension) | `mass.z_axis_kg` 33 | `mass.carriage_kg` 16 | `friction_x.coulomb_n` 8.0 |
| `pulley-bearing-life:a` (h) | `ratings.bearing_lubricant_viscosity_mm2_s` | `ratings.pulley_bearing_fatigue_limit_n` | `ratings.bearing_contamination_factor` |

The Z axis's mass (3.35 to 7.5 kg by its bounds) leads the peak torque, the settling and the belt's slackest section, so weigh it first. The gearbox's drag leads the heat, with the motor's friction third: measure the friction of the drive train next (a constant-speed run per axis, see "Replay a drive trace and fit parameters"). The brake's reserve depends on the Z axis's mass alone (`brake-reserve:a`, μ* 0.081 N m, σ 0): a value that acts alone and in a straight line has σ near 0. The frame's stiffness has σ (2.5e-6 m) 1.6 times its μ* on settling: how far it moves the place where the tool settles depends on the other values.

On the D3 (44 values, 450 cycles) the masses lead every torque and heat result (for `rms-torque:1` `mass.platform_kg`, `mass.forearm_pair_kg`, `mass.elbow_kg`, then `geometry.upper_arm_m`; μ* 0.39, 0.24, 0.13, 0.11 N m), and the gearbox's play leads the tool's accuracy: `gearbox.backlash_rad` leads `path-error-peak` and `settling`, followed for the path by `gearbox.stiffness_nm_rad` and `mass.platform_kg`, for the dwell by `gearbox.lost_motion_band_rad`. So: weigh the platform and the forearms, and measure the gearboxes' lost motion.

Sobol' on the D3's masses alone, for its first motor's RMS torque:

```text
$ sim-cli sensitivity delta-d3 --method sobol --samples 32 --group mass --result rms-torque:1
Cycles simulated for the global sensitivity: 320
Measure these first: rms-torque:1: mass.platform_kg, mass.forearm_pair_kg, mass.elbow_kg
result,rank,parameter,first,first_low,first_high,total,total_low,total_high
rms-torque:1,1,mass.platform_kg,0.765,0.591,0.844,0.820,0.561,1.168
rms-torque:1,2,mass.forearm_pair_kg,0.125,-0.229,0.401,0.237,0.145,0.419
...
```

32 rows are few: the first-order indices of the smaller values come out near −0.2 (below 0, which the estimator allows) and their intervals are wide. Screen with Morris first, then run Sobol' with `--group` on the few values that lead, and raise `--samples` until the intervals are narrow enough to decide. Python: `ks.global_sensitivity(cfg, method="morris", samples=10, groups=None, results=None)` returns the same columns.

Limits for this task:

- **Plain `--bands` is one at a time.** Two values that are both off can take a result beyond its band. `--samples` shows that.
- **Samples do not find the worst corner.** A sample never sits exactly on a bound (plain `--bands` does that), and a few dozen runs do not find the worst combination of many values. `--worst` searches for it, but it is a search, not a proof: a worst case that no chain of single flips from the corner of the one-at-a-time signs reaches, or one between the bounds (a stiffness that puts a resonance on the cycle), can be missed. Run all three.
- The bounds are themselves estimates. A value without bounds counts as known: in the default T-gantry the payload, the belt's pretension and the gearbox's backlash, for example.
- Where a bound changes a rating (the EXCT-30 config bounds its DC link ratings), the `limit` column still shows the nominal limit.
- A bound on a key that the config does not have is refused. So is a pair where low is above high.

### With everything the real machine does

Many effects are off in the shipped configs, so that a first run is fast and simple: warm magnets, sensor noise, the bus's delay, a base that
gives way, a brake that needs time. `sim-cli full-physics MACHINE` switches on every one the config has values for and shows the cycle before and
after:

- one row per verdict and main figure, `before` and `value`; `note` says which verdict fails now (`full-fails-now`) or passes now;
- then one row per effect (`full_effect_share`), the strongest first (on the T-gantry, for one, the jitter of the setpoints on the
  fieldbus, then the heat's effect on friction and belts; its belt span's resonance is a check that then fails): how much of a limit it uses up alone, and which check moves most. The
  shares do not add up to the whole change, since effects act on each other;
- on the error stream what could not be switched on and why (another effect excludes it, a value is missing, the machine refuses it), and
  which of the effects rest on estimates. Read those before you trust a verdict that has flipped.

What is a choice and not physics stays as the config has it: input shaping, corner blending, notch filters, a load encoder, regenerative
supply, drive monitoring, the crash check. `sim-cli report MACHINE --full-physics` puts the table into the report. In the app: tab
Commissioning; in Python and over MCP `full_physics`.

## Shorten a cycle

```text
$ sim-cli optimise t-gantry --config crates/machine-t-gantry/exct-30.toml
setting,before,after
cycle_s,2.0480,1.7560
dwell_error_peak_m,4.027e-5,5.648e-5
dwell_angle_error_peak_rad,0.000e0,0.000e0
bands_fastest_cycle_s,,1.3900
bands_fastest_fails,,belt-least-tension settling
bands_steps_back,,4
bands_excused,,
Cycles simulated: search + error bands 40 + 798
axis.x.max_acceleration_m_s2,25.0,56.25
axis.x.max_velocity_m_s,2.5,3.75
axis.z.max_acceleration_m_s2,15.0,33.75
axis.z.max_velocity_m_s,1.5,2.25
effects.input_shaping,true,false
```

The optimiser tries corner blending and higher velocity, acceleration and jerk limits (all axes together, in steps of ×1.5 and ×1.2). It keeps a change if the cycle gets shorter and every verdict still passes, among them `settling`, so a faster move that leaves the tool swinging at the pick does not count. Input shaping makes no cycle shorter by itself, because every stop waits one period of the shaper. So it is tried where it can help: a faster setting that fails on `settling` alone is run again with the shaper (and with `effects.shaper_follows_pose` where the machine reports a resonance) and taken if it then passes and is shorter; one that still fails on `settling` alone with the shaper is run again with a second shaper (see [Tune gains and use input shaping](#tune-gains-and-use-input-shaping)). Where the shaper is on already, switching it off is tried too. The first rows are the cycle time and the dwell error (position and angle) before and after. The other rows are what to change in the config. No config file is edited. The settings tried in one step of the search run side by side on the processor cores, a batch at a time (the first alone, as it is often taken, then twice as many each batch while they fail, up to one per core), and are then counted in their order as if they had run one after the other: the first faster one is taken and the runs after it are dropped, so the result and the number of runs are the same with any number of cores (with 16 threads the default single axis's 40 runs took 9 s instead of 26 s). The steps themselves follow each other, each from the setting the step before took.

**In the error bands.** The result also has to pass every check in the error bands of the config's `[bounds]` (one value at a time, as `verdicts --bands`), not only with the config as written. The search itself judges as written; then its fastest setting is judged in the bands, and where it fails there, the steps the search took are gone back, fastest first, until one passes (2n + 1 cycles per step judged, n the bounded values). A check that the cycle as configured fails in its bands already cannot be kept, so it is not judged: it is listed as `bands_excused`. The `bands_*` rows say how fast the search got on the config as written (`bands_fastest_cycle_s`), what that fails in the bands, and how many steps back the result is; the error stream says how many cycles the search and the bands took.

The EXCT-30 config has corner blending and the shaper on already, so here the optimiser raises the limits and switches the shaper off (both shapers). On the config as written that gives 1.39 s, but with the values at their bounds the belt goes slack and the tool fails `settling` in the dwell. Four steps back, with the jerk as configured, passes: 2.05 s to 1.76 s, the tool 0.056 mm off in the dwell instead of 0.040 mm. The shipped config passes every check in its bands, so nothing is excused (`bands_excused` is empty). The bands took 798 cycles (six settings at 133 each, 66 bounded values), the search 40. The default T-gantry goes from 6.08 s to 2.78 s, with 242 cycles of bands: its cycle as configured fails `pulley-bearing-life` and `settling` in its bands already, so both are excused, and the fastest setting fails nothing else there.

`--nominal` judges the config as written alone, as before: on the EXCT-30 1.39 s. `--runs N` limits the number of cycles of the search (default 40); the bands come on top.

**At the worst corner.** `--worst` judges the result at the worst corner of all bounds at once (as `verdicts --bands --worst`) instead of in the bands, rows `worst_*` in place of `bands_*`. A worst-corner search costs some 2000 cycles where the bands cost 2n + 1, so it is kept down three ways: the search stops at the first batch of runs that fails a check the result is judged on (a failing step costs about as much as its bands); the fastest step is judged first, and where it fails, the steps from the fastest down until one passes (until 17 November a bisection, which could end below a faster step that passes); and each search starts from the worst corners of the step judged before. All runs share the processors. A check the cycle as configured fails at its worst corner is excused, as in the bands; finding that out takes one whole search of the cycle as configured, where the fastest step fails. On the EXCT-30 no step the search took holds at the worst corner: the fastest, 1.390 s, fails `belt-least-tension` and `settling` there, so does every one of the eight steps, the cycle as configured fails `pulley-bearing-life` there already (excused), and the result is the cycle as configured, 2.048 s (`worst_steps_back,,8`): 40 cycles of search and 5855 of worst-corner search (27 December 2026; on 21 November 5371 of them took 18 min on 4 threads). On 26 November 2026 the default T-gantry went from 6.08 s to 3.38 s (3.25 s in the bands; the search's 3.244 s failed `settling` at the corner), four steps back: 40 cycles of search and 3769 of worst-corner search, 97 min on 16 threads while other jobs ran on the machine; the config has changed since. That is too long for every run, so it is not the default: run it on a result before you build it. In the app, tick "worst corner" beside "with error bands" before you run the optimiser.

**Energy against cycle time.** `--pareto FILE` writes the settings that no other beats in cycle time, energy per cycle from the supply and peak motor utilisation at once, fastest first, as CSV: `cycle_s,energy_j,peak_utilisation,velocity_factor,acceleration_factor,jerk_factor,corner_blending,input_shaping` (the factors on the axes' limits as configured). They come from the settings the search ran anyway that pass every check as written, and six slower ones from the result (acceleration and jerk, and all three limits, at 0.8, 0.6 and 0.4 times). The energy is what the drives drew less what they fed back, plus what the braking resistor burned and what the drives' own electronics turn to heat; with no resistor (no DC link simulated) braking energy counts as fed back. On the EXCT-30 the front runs from 1.39 s at 658 J and a peak utilisation of 0.59 to 2.66 s at 755 J and 0.22; the least energy is 620 J at 1.85 s, as a slower cycle runs the electronics longer. The result's 1.76 s takes 622 J. A slower acceleration saves the kinetic energy a stop burns in the resistor, ½ m v² where the move does not reach its top speed (`a_lower_acceleration_takes_the_hand_calculated_braking_energy_less_from_the_supply`). The app draws the front below the optimiser's table.

**Lift heights and rounded lifts.** The cycle's geometry is a variable too. A lift, traverse and lower (lift straight up from the pick, traverse at that height, lower straight down to the place; the default T-gantry has two) is tried first as low as `profile.min_clearance_m` allows: that far above the higher of pick and place, and where the config has `obstacles`, that far above the obstacles in the way of the traverse, measured from the machine's collision bodies (see below). The shipped T-gantry configs set it to the lifts they have, so nothing changes there. With an obstacle of 0.1 m:

```text
$ sim-cli optimise t-gantry --set profile.min_clearance_m=0.1
setting,before,after
cycle_s,6.0800,2.0200
...
cycle.segment[1-2-3].lift_m,0.3500,0.1500
cycle.segment[4-5-0].lift_m,0.3500,0.1500
```

With the other steps (higher limits, corner blending, input shaping) the cycle takes 2.02 s (the same with `--nominal`: in the bands it fails only `pulley-bearing-life` and `settling`, which the cycle as configured fails there too, so both are excused; the bands took 242 cycles, the search 40). Lowering alone saves 2.000 s: four Z moves of 0.2 m less at 0.4 m/s (`the_optimiser_lowers_the_lifts_to_the_clearance_and_saves_the_hand_calculated_time`). Segments are counted from 0. Last, once nothing else helps, the optimiser also tries to round a lift's two corners: one segment that goes straight up, through a via point on a spline, and straight down (`via` in [`[[cycle.segment]]`](config-reference.md#cyclesegment)), timed by the path planner, as long as the path keeps the clearance; such a row reads `cycle.segment[1-2-3].via_m,,0.5000 0.3000`. On the default T-gantry it never won: an arch is slower than two stops with corner blending. In the app, "Apply" writes the new cycle into the config (saved, the file is then written without its comments).

**Over obstacles.** Where the config has `obstacles`, each lift is lowered no further than its traverse keeps `profile.min_clearance_m` to them with the machine's collision bodies (the T-gantry's Z axis, flange and payload), looked at every millimetre at rest. A box across the traverse puts the lift at its top plus the clearance plus how far the lowest body reaches below the tool. With a 0.1 m box under the middle of the default T-gantry's traverse:

```text
$ sim-cli optimise t-gantry --set profile.min_clearance_m=0.05 --set 'obstacles=[{ name = "box", centre_m = [0.65, -0.05, -0.65], size_m = [0.1, 0.2, 0.1] }]'
setting,before,after
cycle_s,6.0800,2.6280
...
cycle.segment[1-2-3].lift_m,0.3500,0.2521
cycle.segment[4-5-0].lift_m,0.3500,0.1521
```

By hand: the box's top at -0.6 m in the view, the payload's bottom 0.802 m below the tool on the way there, the flange's 0.702 m on the way back: -0.6 + 0.05 + 0.802 = 0.252 m and 0.152 m (without the box both would go down to 0.1 m). That is the setting the search ends at, 2.63 s with corner blending and 2.25 times the speeds. In the bands it fails `collision` first, besides `pulley-bearing-life` and `settling`, which the cycle as configured fails there too and which are excused; with the lifts a little higher it passes, no step back. The lifts end 0.1 mm higher: the run sways the payload nearer than the plan at rest, and the bounds a little more, so the optimiser runs such a setting again with the lifts higher by what was missing (`the_optimiser_lifts_each_traverse_over_a_box_across_it_by_hand`). A lift that an obstacle raised is also tried rounded through a via point over the obstacle, its ends as low as pick and place allow; a via point whose planned path comes nearer to an obstacle than the clearance is not run.

**A way round an obstacle.** Where a move without via points (a segment with no `via` of its own) cannot keep `profile.min_clearance_m` on the straight line in axis space, `optimise` looks for one before it varies anything else: a rapidly-exploring random tree (RRT-connect, seeded, so the same config gives the same way) grows through the axis ranges, each edge and via point checked every 3 mm with the machine's collision bodies; the first way found is shortcut and tidied (each via point pulled toward the chord, axis by axis, so the free axes do not wander) and its ends squared (the move arrives at and leaves the pick and the place along the last axis, as a lift does: an oblique landing swings the payload and fails `settling`). Six seeds give up to six ways per blocked leg; they are ranked by planned duration, and the optimiser takes the fastest whose cycle, written as `via` and `corners_m` (straight lines through the points, corners rounded as far as the clearance and the machine's own parts allow, then half, a quarter, none), passes every verdict as configured; if it does not, the next set. The result is the row `cycle.segment[n].via_m` of the changes (`optimised-route` in the app's table). A pick or place that is itself nearer than the clearance to an obstacle is `error-route-end` (the route cannot start or end there: move the obstacle or lower the clearance); a way that does not exist, `error-route-none`; a cycle through a way that brings two parts of the machine nearer than the clearance, `error-route-own` (only for what the ways add: a cycle that kept its own parts too near as it was configured, such as the delta-h4's at 0.0345 m, gets its ways and is refused afterwards like any cycle that fails as configured, `ways_are_given_for_a_cycle_whose_own_parts_were_too_close_as_it_was`). The six seeds search on threads of their own, so a blocked move costs the time of one search. Tests: `a_box_across_a_straight_traverse_gets_a_way_over_it_that_keeps_the_clearance_by_hand` (the T-gantry, a hand route over the box keeps 48 mm), `a_post_across_the_portals_diagonal_gets_a_way_round_it_as_good_as_the_one_by_hand` (the xyz-portal, the post's hand detour keeps 81.6 mm), `the_optimiser_goes_on_from_the_way_the_router_gave_a_box_across_the_traverse`, `a_move_into_an_obstacle_or_behind_a_wall_is_refused_with_its_own_message`. The fastest way of each blocked move is then made quicker: its via points are moved one coordinate at a time (steps of 8 % and 2 % of the axis range, at most 36 trials) wherever the planner's time along it falls and the clearance holds; on the T-gantry box the first segment's two legs take about 4.1 s against 5.5 s for the hand route over the box, 5.5 s without that step (`a_box_across_a_straight_traverse_gets_a_way_over_it_that_keeps_the_clearance_by_hand`). Limits: the search is over straight lines in axis space and the polish only moves points a little (it stays on the side of the obstacle the search chose), so the way is quick, not time-optimal; obstacles are fixed boxes; a segment that has its own `via` is left as written.

**A height profile.** Where two or more obstacles are in a traverse's way, the lift is also tried as a profile that passes each at its own height: two via points per obstacle, at its top plus the clearance plus the body below the tool, where the traverse at the lowest height begins and ends to come nearer to it than the clearance; obstacles whose stretches overlap are passed as one, at the higher height. The path runs on a spline through them, so the machine does not stop at each one, and goes down between them as far as the spline does. The spline sags a little between its points: where the planned path comes nearer than the clearance, the points are raised by what it lacks (three times at most), and a profile that still does not keep it is not tried. The optimiser takes it where it is faster; such a row lists every point, apart by `;`. One obstacle in the way gives no profile: the lift at its height, as above (`the_lift_passes_two_boxes_each_at_its_own_height`). Two boxes under the default T-gantry's traverse, 0.1 m wide at 0.3 m and 0.7 m of the axis, their tops at -0.7 and -0.6 m: on the way there the profile passes them at 0.152 m (from 0.151 to 0.449 m) and 0.252 m (from 0.551 to 0.849 m); the spline sagged 11.6 mm below that, so the points go 11.6 mm higher, and the cycle through them runs with `effects.crash` on and keeps 51 mm. On the way back only the second box is in the way of the flange: no profile. The optimiser does not take it there: with `--runs 200` it ends at 2.09 s (201 cycles of search, 484 of bands, one step back) with the lifts flat at 0.252 and 0.152 m, corner blending, input shaping and higher limits; on the default limits the profile on the way there with the way back flat takes 5.23 s with corner blending against 4.09 s for the flat lifts (26 November 2026, the profile written by hand as the test builds it); as with one via point, an arch on a spline is slower on this gantry than two stops with blending.

Limits for this task:

- A search by trial, not a proof of the optimum. It stops at the first setting from which no single step is an improvement.
- Only lifts, traverses and lowers are varied (heights, via points, profiles); pick and place and the other segments stay as configured.
- The cycle as configured has to pass every verdict to begin with, or the command is refused.
- A candidate whose axis limits exceed the motor limits (the warning of [Common to all commands](#common-to-all-commands)) is not accepted.
- Without `--worst` it judges the error bands one value at a time, not the samples or the worst corner. Run `verdicts --bands --worst` on the result, or optimise with `--worst`. The result above takes back the margins the config was given for its worst case: at the worst corner (3612 cycles) it fails `settling` (0.22 mm against 0.1 mm; the belt keeps 39 N), and `pulley-bearing-life` as the shipped config does.

**Corner blending by hand:** `--set effects.corner_blending=true`, with `profile.blend_time_s` as the longest lead. The next segment starts while the current one is still braking. It applies only where the machine need not stop: no dwell, no gripper action, no valve to command or sensor to wait for, no axis reversing, and only on the ramps. On lift-traverse-lower cycles every axis stays within its limits; for other shapes of cycle the sum of two segments on one axis is not checked against the limits.

## Size a delta picker

`delta-d3` is a three-arm rotary delta (Clavel), sized like the Autonox DELTA RL3-1200-3kg: working range 1200 mm across, 200 mm high at the edge and 386 mm at the centre, 3 kg payload, three Siemens 1FT2105-4AF motors on S210 converters behind SP100 precision planetary gearboxes of ratio 20. Autonox does not publish its arm lengths and masses; [the config](../crates/machine-delta-d3/default.toml) marks every value `[catalogue]` or `[estimate]` and bounds the estimates. Its cycle is the Adept cycle 25/305/25 mm (up 25 mm, across 305 mm, down 25 mm and back), each leg a move of its own with a stop, and 35 ms at pick and place for the gripper.

The tool is the platform's centre, x, y and z in metres, z up from the plane of the arms' shoulder axes (so the platform works at about −0.7 to −1.1 m). A target outside the working range is refused with its reason: outside the cylinder or below its spherical bottom, out of the arms' reach, beyond an arm's stop, or too near a singularity.

```text
$ sim-cli analyze delta-d3
Thermal start: warm, at the rises the cycle settles at; largest change of a rise over the measured pass 0.005 K
motor,cycle_s,peak_torque_nm,rms_torque_nm,peak_speed_rad_s,utilisation,thermal_utilisation,...,rms_current_a,winding_rise_k,...
1,0.720000,6.941935,2.485432,118.2607,0.4631,0.5403,,,2.3502,20.57,...
2,0.720000,3.952342,1.491358,64.7126,0.2639,0.3242,,,1.3922,6.94,...
3,0.720000,3.952342,1.491358,64.7126,0.2639,0.3242,,,1.3922,6.94,...
```

The cycle lies along x, so arm 1 (pointing along +x) works hardest, and arms 2 and 3 alike. Its 0.720 s are the S-curves by hand (traverse d/v + v/a + a/j = 0.1817 s, a 25 mm lift 4 (d / 2j)^(1/3) = 0.0684 s, 0.7069 s with the dwells) on the controller's 1 ms profile cycle (`the_adept_cycle_takes_the_hand_calculated_time`). The makers' figures for the same cycle are shorter (ABB IRB 360-3/1130: 0.40 s at 1 kg, 0.52 s at 3 kg): they round the corners instead of stopping, and run faster than the 3 m/s and 50 m/s² this config allows each axis. `sim-cli optimise delta-d3` rounds the corners through via points (splines on three axes) and raises the limits as far as every check allows.

```text
$ sim-cli verdicts delta-d3
motor-peak,1,0.4631,1.000,ok,1,derived,
motor-thermal,1,20.57,100.0,ok,K,catalogue,
drive-current,1,2.350,5.000,ok,A,catalogue,
gearbox-continuous,1,59.81,259.0,ok,N m,catalogue,
gearbox-peak,1,121.4,347.0,ok,N m,catalogue,
gearbox-life,1,19768457,20000,ok,h,catalogue,life-above-1e6-h
...
settling,,0.0001683,0.0005000,ok,m,chosen,
singularity,,2.072,5.000,ok,1,chosen,
thermal-warm-start,,0.004616,0.1000,ok,K,fixed,
```

Every check passes, with `--bands` too, at both bounds of every estimate (peak gearbox torque 113 to 130 N m, settling 0.12 to 0.21 mm); the search for the worst corner of all the estimates at once (`--bands --worst`, 1747 cycles) passes too, settling 0.42 mm of 0.5 mm (27 December 2026). What to read from them:

- **Gearbox.** The arm's gearbox, Siemens' SP100 precision planetary (the SP+ 100 of WITTENSTEIN alpha), carries up to 121 N m of its maximum acceleration torque T2B of 347 N m; the cubic mean, 60 N m, is what its rated torque T2N of 259 N m is for, and below that the gearing takes no damage. Its planet bearings last 19.8 million h, by Siemens' reference speed of 59 r/min with the rated torque Siemens states it at, 347 N m (`gearbox_life_reference_torque_nm`; 6.4 million h with 259 N m beside it, the two sheets' figures mixed, until 14 December 2026). (Until 13 December 2026 the config judged against Siemens' printing of the same gearbox, 347 N m as the rated torque and the geared motor's 278 N m as the maximum.) Its no-load torque (0.93 N m at the motor at 3000 r/min and 20 °C), the motor's breakaway and the flanks' lost motion with a hysteresis of half an arcmin are on (`effects.gearbox_drag`, `motor_stiction`, `gearbox_lost_motion`, see the [model reference](model-reference.md#gearbox)); the drag's heat warms the gearbox. Until 14 November 2026 the config had the economy NRB080 (192 N m maximum, 120 N m rated): its peaks above 120 N m wore its gearing to about 11600 h of the 20000 h required.
- **Settling: a sizing finding, settled by the gearbox.** It is judged against 0.5 mm, an estimate of the positioning accuracy of the class (Festo EXPT: ±0.5 mm), not the 0.1 mm repeatability the makers state. The gearboxes' twist and backlash under the platform's weight leave the tool off where the motors' encoders put it, the same every pass, which repeatability does not see. With the economy NRB080's 9 arcmin the cycle failed: 0.64 mm at pick and place at rest, 0.68 mm in the dwell, up to 2.09 mm at the rim's lower edge; every economy gearbox of this size and ratio (NRB, NRK, NLC) has 7 to 9 arcmin. So the config takes the precision SP100 with the reduced-backlash option: at most 3 arcmin (a typical 2.25 taken, bounds 1.5 to 3) and three times as stiff (31 N m/arcmin). Siemens fits it to 1FT2 motors only, so the motor is the 1FT2105-4AF, whose torque, current and inertia in D 32 are the 1FK2105-4AF's Autonox names. 0.17 mm in the dwell, up to 0.66 mm at the rim's lower edge at rest (that with the heavier arms before 24 December 2026).
- **Singularity**: the highest condition number of the Jacobian in the cycle, against `ratings.max_condition_number` (5). Near a singularity a little motor angle moves the platform a lot and the motor torques for a force grow without bound; the working range has up to 3.6, the cycle 2.07.
- **No belt, pulley or guide checks**: the delta has none.

To size for another payload, change `mass.payload_kg` (and `ratings` where the parts change); for another motor or gearbox, name them as on the other machines (`--motor`, `--gearbox`, `sim-cli search delta-d3`). Paths on three axes are written `line,x,y,z`, `spline,x,y,z` and `arc,x,y,z,cx,cy,cz,cw` (see [run a path](#run-a-path-and-read-path-error)).

**Another size.** `--set geometry.upper_arm_m=0.55` alone gives a longer arm that weighs and bends as the short one. `--resize geometry.upper_arm_m=0.55` takes its mass, inertia, stiffness and damping along (m ~ L and J ~ L³ of its tube, the hub stays, bending stiffness ~ 1/L, sideways ~ 1/L³), with their `[bounds]`, retunes the velocity gain and moves the input shaper's frequency with the resonance. The largest gearbox torque of the cycle:

| Upper arm | `gearbox-peak` of motor 1 |
| --- | --- |
| 0.40 m, as shipped | 121.4 N m |
| 0.55 m with `--set` | 151.9 N m |
| 0.55 m with `--resize` | 153.8 N m |

The dimensions are `geometry.upper_arm_m`, `geometry.forearm_m`, `geometry.platform_radius_m` and `geometry.base_radius_m`, each within a range; the laws are in [`design.toml`](../crates/machine-delta-d3/design.toml) ([format](config-reference.md#designtoml)). The working range, the cycle and the payload stay: they are the task. The parts stay too, so size motor and gearbox again afterwards. No check looks at the buckling of the forearm rods: with the rated payload at 50 m/s² on all three axes at once a rod carries at most 390 N as shipped and 660 N at the worst allowed size, at least 2.5 times below its buckling load; heavier or faster than that, work it out by hand.

The forearms are rigid rods with their mass and rotational inertia, their spin about their own axes included (`effects.forearm_inertia`; off, the lumped model of Codourey and Olsson, which puts 2.5 % more RMS torque on motor 1 in this cycle: 2.548 against 2.485 N m, peak 7.056 against 6.942 N m; the spin alone changes the peak by 1e-6 N m). With `effects.link_elasticity` (off by default; its stiffnesses are estimates) the upper arms bend, in the plane they turn in and out of it, and the platform rings after a move: the cycle's tracking error grew from 4.0 to 5.3 mm and the dwell error from 0.68 to 0.73 mm (with the NRB080). The lowest mode with the motors held (the gearboxes' springs, with the switch the arms' bending too) is what `effects.shaper_follows_pose` sets the input shaper to: at the centre with the arms level the platform's sideways mode, 52 Hz on the SP100s alone, 32 Hz with bending arms (the forearms lumped; 28 and 23 Hz with the NRB080's third of the stiffness). The forearm rods and the upper arms are collision bodies: a forearm or an arm that runs into an obstacle is a crash.

What the delta does not have: elastic rods and ball joints, the arms' bending out of the plane they turn in, the ball joints' cone limits (the stops and the working range stand in), a fourth axis, a transition curve where two arcs meet in different planes. Trace replay and fit take it since 13 November, the fit in its motors' coordinates (see [Replay a drive trace and fit parameters](#replay-a-drive-trace-and-fit-parameters)). Held by constant motor torques it is unstable in its vertical mode in the upper part of its range; the drives' position loops hold it (see the [model reference](model-reference.md#delta-picker-d3)).

### The planar delta D2

`delta-d2` is a two-arm delta in the vertical x-z plane: two rotary arms, each with a pair of forearms down to a plate that keeps its orientation, sized like the Codian Robotics D2-800-S020 (working range 800 mm wide and 477 mm high, 5 kg payload, up to 210 picks a minute). Codian names no motors; the config uses the D3's 1FT2105-4AF on S210 converters behind its SP100 gearbox of ratio 20, and marks every value `[catalogue]` or `[estimate]` ([the config](../crates/machine-delta-d2/default.toml)). The tool pose is (x, z); paths are written `line,x,z` and `arc,x,z,cx,cz,cw` as on the gantries. The cycle is the D3's Adept cycle in the plane, 100 mm below the top of the range: 0.720 s.

```text
$ sim-cli verdicts delta-d2
motor-peak,1,0.5355,1.000,ok,1,derived,
gearbox-continuous,1,60.57,259.0,ok,N m,catalogue,
gearbox-peak,1,138.3,347.0,ok,N m,catalogue,
...
settling,,0.0002077,0.0005000,ok,m,chosen,
singularity,,1.135,5.000,ok,1,chosen,
thermal-warm-start,,0.01090,0.1000,ok,K,fixed,
```

Every check passes, with `--bands` too (settling 0.16 to 0.26 mm, gearbox peak up to 146 N m); the search for the worst corner of all the estimates at once (`--bands --worst`) fails by a hair, settling 0.5001 mm of 0.5 mm, everything else passes (27 December 2026). Two arms carry the 5 kg where the D3's three carry 3 kg, so the gearbox works nearer its rating: the lines planned within the axis limits took it to 233 N m of the SP100's T2B of 347 N m with the heavier arms before 24 December 2026 (the NRB080 the config had until 14 November 2026 was taken to 247 N m of its 192 N m). Its backlash, the SP100's typical 2.25 arcmin with reduced backlash, was an estimate of 1 arcmin before: with the NRB080's 9 arcmin the cycle failed settling, 0.85 mm, for the D3's reason: both arms always hold the plate up and rest at one side of their backlash. The model keeps the plate level, as the real machine's parallelograms do (see the [model reference](model-reference.md#delta-picker-d2)).

## Size a linear delta

`delta-linear` is a linear delta: three vertical toothed-belt axes on the columns of a frame, each carriage with a pair of rods down to a plate that stays level. It is sized like the Festo EXPT-95 tripod: working range 950 mm across and 100 mm high, EGC-80 belt axes driven without gearbox, 1 kg rated load at its highest dynamics, here with three Siemens 1FK2205-2AF motors on S210 converters. Festo publishes neither rod length nor column layout nor moving masses; [the config](../crates/machine-delta-linear/default.toml) marks every value `[catalogue]` or `[estimate]` and bounds the estimates. Its cycle is the D3's Adept cycle 25/305/25 mm, at the top of the range.

The tool is the plate's centre, x, y and z in metres, z up from the carriages' upper stop (the plate works at −1.12 to −1.22 m). A target is refused with its reason where it lies outside the cylinder, out of the rods' reach, where a rod would stand at more than 60° to its column (upright: from the vertical), where a carriage would leave its stroke, or too near a singularity.

```text
$ sim-cli analyze delta-linear
Thermal start: warm, at the rises the cycle settles at; largest change of a rise over the measured pass 0.012 K
motor,cycle_s,peak_torque_nm,rms_torque_nm,peak_speed_rad_s,utilisation,thermal_utilisation,belt_tension_min_n,belt_tension_max_n,rms_current_a,winding_rise_k,...
1,0.720000,4.683436,1.912595,106.0663,0.4350,0.6375,163.91,516.81,1.5528,23.89,...
2,0.720000,3.809541,1.304016,58.6078,0.3543,0.4347,163.91,516.81,1.0551,10.58,...
3,0.720000,3.809541,1.304016,58.6078,0.3543,0.4347,163.91,516.81,1.0551,10.58,...
```

The cycle lies along x, towards column 1 and away from it, so column 1 works hardest. Its 0.720 s are the D3's: the same cycle and axis limits. Festo times the EXPT-95 at up to 150 of these cycles a minute at light loads (0.4 s each) with rounded corners and up to 7 m/s and 110 m/s²; `sim-cli optimise delta-linear` rounds the corners and raises the limits as far as every check allows.

```text
$ sim-cli verdicts delta-linear
motor-peak,1,0.4350,1.000,ok,1,derived,
motor-thermal,1,23.89,100.0,ok,K,catalogue,
drive-current,1,1.553,3.000,ok,A,catalogue,
pulley-torque,1,3.795,5.000,ok,N m,catalogue,
gearbox-radial-load,1,774.6,1500,ok,N,estimate,
pulley-bearing-life,1,23729,20000,ok,h,estimate,
belt-tooth-load,1,0.7576,1.000,ok,1,chosen,
...
settling,,0.00001980,0.0005000,ok,m,catalogue,
belt-tension,,516.8,1000,ok,N,estimate,
belt-least-tension,,163.9,0,ok,N,chosen,
guide-load,1,110.4,3050,ok,N,catalogue,
guide-life,1,550484140,20000,ok,h,derived,life-above-1e6-h
...
singularity,,3.278,5.000,ok,1,chosen,
thermal-warm-start,,0.01166,0.1000,ok,K,fixed,
```

Every check passes. With `--bands` one fails at a bound of an estimate: the pulley bearing's life (5126 h on column 1 with C at its low bound of 3000 N; Festo publishes no bearing for the EGC's drive shaft). What to read from them:

- **Motor.** A Compact motor, for its rotor: the High Dynamic 1FK2104-5AF has the torque (its 7.5 N m against 4.7 N m needed), but 0.65 kg cm² of rotor against about 6 kg cm² of carriage, plate and pulley at its shaft: its velocity loop rang near 450 Hz above 0.1 N m s/rad and the cycle settled to 2.5 mm, not 0.5 mm. The 1FK2205-2AF's 4.0 kg cm² take a gain of 0.25 with at least 47.4° of phase margin over the bounds, 38.5° with the motors' and guides' friction off (27 December 2026), and an integral time of 0.012 s (0.01 s left 34°), short so that the integrator pushes the carriages through their guides' friction soon after a move.
- **Belts.** Each column's belt carries the carriage's weight and its share of the plate's (22 N at the centre) and what accelerating them takes: 164 to 517 N in its two sections, against the pretension of 300 N.
- **Singularity.** The condition number is 3.15 already at the centre: a metre of carriage moves the plate further sideways than up. The range has up to 3.98, at its bottom rim opposite a column.
- **Guides, pulley bearings, belt teeth.** The EGC-80's guide carries at most 110 N across column 1 (3050 N allowed for Festo's 5000 km): it holds the plate's weight at rest (3.4 N at the centre) and, through the rods, what accelerating the plate sideways at 50 m/s² takes. Its life is far beyond the 20000 h. The pulley shaft's bearing carries both belt sections' pull, up to 775 N, and lasts 23729 h on column 1 with an estimated C of 5000 N. The belt's teeth are at 0.76 of what gives Festo's 350 N of feed force, as the pulley torque is at 3.795 of 5 N m: Festo gives one figure for both. No gearbox checks: the axes have none.

**Inclined columns.** `geometry.column_incline_deg` leans the columns, positive with their tops towards the axis; the carriages then travel along them (their stroke and upper stop count along the column), the belt holds the carriage's weight times the cosine and the guide the rest. The shipped machine stands upright. The default range and cycle suit an outward lean and small inward ones; at +20° the cycle's corner (−0.1525, 0, −1.13) is refused, column 1's rod standing 60° from its column:

```text
$ sim-cli verdicts delta-linear --set geometry.column_incline_deg=-20
pulley-torque,1,4.249,5.000,ok,N m,catalogue,
belt-tooth-load,1,0.8482,1.000,ok,1,chosen,
settling,,0.00003199,0.0005000,ok,m,catalogue,
guide-load,1,33.04,3050,ok,N,catalogue,
singularity,,3.715,5.000,ok,1,chosen,
...
```

Leaning out, the columns run nearly along the rods: the guides carry less (33 N against 110 N upright), the condition number rises (3.72 against 3.28) and so does the peak torque of motor 1. Leaning in by 10° every check passes (guide 138 N); by 20° with `workspace.max_rod_angle_deg=65` too, but the pulley bearing of column 1 (16250 h against 20000 h; the guide carries 152 N).

What the linear delta does not have: an elastic frame, elastic rods and joints, a fourth axis, the guides' moments, and warming belts and pulleys (its guides warm with `effects.part_heating`: 9.6 K on the cycle). Trace replay and fit take it, the fit in its motors' coordinates as on the D3. See the [model reference](model-reference.md#linear-delta).

### The parallel SCARA

`parallel-scara` is the D2's five-bar laid flat, as Mitsubishi's RP series: the two arms turn about vertical axes and
the plate moves in the horizontal x-y plane; at the plate a Z stroke on a ball screw (motor 3, a 1FK2103-2AH behind a
coupling, 20 mm lead, 200 mm stroke) and a turn of the tool about z (motor 4, a 1FK2103-2AH behind an NRB060-03-8 of
ratio 8). Gravity is out of the plane: the arms' motors hold nothing at rest, the Z motor holds the carriage and the
payload. The tool pose is (x, y, z, c); paths are written `line,x,y,z,c`. The cycle is the Adept cycle laid flat: down
25 mm on the stroke, up, across 305 mm with the tool turned by 90°, down, up and back, the pick 20 mm above the place,
so every axis moves on each traverse: 0.906 s.

```text
$ sim-cli verdicts parallel-scara
motor-peak,1,0.5011,1.000,ok
gearbox-peak,1,134.1,347.0,ok
motor-peak,3,0.4549,1.000,ok
...
settling,,0.0002052,0.0005000,ok
screw-speed,3,1526,4710,ok
singularity,,1.135,5.000,ok
```

Every check passes. With `--bands` one fails at a bound, `self-collision`: the parts keep 21.5 mm there of the 25 mm asked
for, 31.5 mm as shipped. The plate carries 12.8 kg (the two units, the carriage and the payload) against
the D2's 6.4 kg, so the axes accelerate at 30 m/s² instead of 50. Their gearboxes are the D2's SP100 now, and at 50
(`--set axis.x.max_acceleration_m_s2=50 --set axis.y.max_acceleration_m_s2=50`) every check still passes: the arms'
gearboxes at up to 218 N m of their T2B of 347 N m, motor 1 at 0.815 of its peak. Switch an axis off with `--set z_axis.enabled=false` or `--set tool_turn.enabled=false`, and give the cycle
targets and `start.pose` with as many values, e.g.

```text
$ sim-cli verdicts parallel-scara --set tool_turn.enabled=false --set 'start.pose=[0.1525,-0.5,0.075]' \
    --set 'cycle.segment=[{target=[0.1525,-0.5,0.05],dwell_s=0.035,payload=false}, ...]'
```

### The wafer handler

`wafer-handler` is the R-θ-Z arm of semiconductor handling: a column that lifts (motor 3, a 1FK2103-2AH on a ball screw
16 x 10) and turns (motor 1), and an arm of two links of 320 mm whose forearm and end effector are coupled to the
shoulder by steel bands at 2:1 and 1:2, so that motor 2 runs the wafer straight in and out along the radial line while
the effector keeps pointing outwards (motors 1 and 2: 1FK2103-2AH behind strain wave gears of ratio 50). The tool pose
is (r, θ, z): the wafer centre's distance from the column's axis, the effector's direction (rad), the lift. The cycle
swaps a 300 mm wafer between a load port and a chamber 90° apart at r = 0.55 m and 0.2 m apart in height: turn to the
chamber while rising, extend and settle, lower the wafer onto it, draw back, turn back while lowering, extend under the
next wafer and settle, lift it, draw it back to r = 0.05 m: 7.76 s.

```text
$ sim-cli verdicts wafer-handler
motor-peak,1,0.08244,1.000,ok
...
settling,,0.00001429,0.0001500,ok
settling-angle,,0.00003980,0.0002000,ok
wafer-slip,,1.809,2.452,ok
effector-direction,,0.000004789,0.0005000,ok
elbow-band-slack,,0.06405,0.5000,ok
wrist-band-slack,,0.01165,0.5000,ok
singularity,,1.226,4.000,ok
```

The motors are lightly loaded: what limits the cycle is the wafer on its friction pads (`wafer.hold = "pads"`, μ 0.3),
`wafer-slip`, its in-plane acceleration against μ g over the safety factor 1.2. Turning fast pushes the wafer outwards
(r θ̇²) and motor 2 holds the arm against it; extending during a turn adds the Coriolis acceleration 2 ṙ θ̇. So the turn
happens with the wafer drawn back near the column's axis, and faster limits fail: `--set
axis.r.max_acceleration_m_s2=3 --set axis.r.max_jerk_m_s3=30` slips the wafer (`wafer-slip` 3.35 m/s² against 2.45). Vacuum
pads (`wafer.hold = "vacuum"`) or an edge grip (`"edge"`) hold more. The bands stretch under the arm's acceleration
(`effects.band_elasticity`): the forearm and the effector lag and ring on them near 17 Hz, the effector turns out of its
radial line (`effector.direction_error`, judged at the stations by `effector-direction`), and each span's swing is
judged against half its pretension. `sim-cli optimise wafer-handler` keeps every verdict, `wafer-slip` among them. See
the [mechanisms](mechanisms.md#banded-r-theta-z-arm-wafer-handler) and the
[model reference](model-reference.md#wafer-handler).

### The four-axis delta D4

`delta-d4` is the D3 with a fourth axis that turns the tool about the vertical, as ABB's IRB 360 with its fourth axis: a fourth, smaller motor in the centre of the base (a 1FK2104-4AF on its own S210 converter), behind a planetary gearbox of ratio 8 (Siemens NRB060-04-8), drives a telescopic shaft with a cardan joint at each end down to the tool's shaft in the platform. The tool pose is (x, y, z, c), c in rad; `start.pose` and the cycle's targets have four values. Its cycle is the D3's Adept cycle with the tool turned by 90° on each traverse (+90° to the pick, back to 0° to the place): still 0.720 s, the turn fits into the traverse. The two cardan joints are bent alike (both shafts vertical), so the tool turns exactly with the motor; only the shaft between them turns unevenly (`shaft.speed`). The shaft's weight share and the telescope's friction load the arms ([the config](../crates/machine-delta-d4/default.toml), [model reference](model-reference.md#delta-picker-d4)).

```text
$ sim-cli verdicts delta-d4
motor-peak,1,0.5308,1.000,ok,1,derived,
gearbox-peak,1,140.6,192.0,ok,N m,catalogue,
...
motor-peak,4,0.1269,1.000,ok,1,derived,
gearbox-peak,4,2.263,29.00,ok,N m,catalogue,
...
settling,,0.0003051,0.0005000,ok,m,chosen,
settling-angle,,0.0002927,0.005000,ok,rad,chosen,
singularity,,2.072,5.000,ok,1,chosen,
thermal-warm-start,,0.008550,0.1000,ok,K,fixed,
```

Every check passes. Motor 1 carries more than on the D3 (peak 0.531 against 0.463 of its limit): the shaft's 0.7 kg at the platform and the telescope's friction, and the D4 keeps the NRB080 gearbox the D3 had until 14 November 2026. The fourth motor has its own motor, gearbox, drive and ratings (`[motor.4]`, `[gearbox.4]`, `[drive.4]`, `[ratings.4]` over the shared tables): a 1FK2104-4AF at 13 % of its peak, its gearbox judged by the common `gearbox-*` checks against its own 18 and 29 N m. The still smaller 1FK2103-2AH has the torque and passes the cycle, but its rotor is too light for the speed loop behind the soft shaft: tuned to settle the tool, its loop kept 24° of phase margin at the payload inertia's high bound. `sim-cli search delta-d4 --motor-id 4` sizes it alone. The gearboxes' backlash is an estimate of 3 arcmin on the arms and 1 arcmin on the tool (reduced-backlash precision planetaries, as on the D2): with the catalogue's 9 and 10 arcmin (`--set gearbox.backlash_rad=2.618e-3 --set gearbox.4.backlash_rad=2.909e-3`) settling fails, 0.70 mm, the arms' sag in their backlash; the tool rests 1.71 mrad off in its own, which `settling-angle` judges apart, against 5 mrad. With `--bands` settling is at most 0.37 mm; one check fails there, `self-collision`: as shipped the clearance is the 25 mm asked for, at a bound 15.3 mm. A path with a turn is written `line,x,y,z,c`; arcs and splines take three axes and are refused on the D4. `sim-cli modes delta-d4` lists the tool's torsion (41 Hz with the payload: the telescopic shaft twists) beside the arms' modes.

### The Quattro-type delta H4

`delta-h4` is a four-arm delta of the Quattro / H4 type, sized near the Omron Quattro s650H class: working range 1300 mm
across, 250 mm high at the edge and 450 mm at the centre, 6 kg payload, four Siemens 1FK2105-6AF on S210 converters
behind planetary gearboxes of ratio 20 (WITTENSTEIN SP+ 100 MF, reduced backlash, at most 3 arcmin). Omron publishes no geometry, masses or drives; every such value is
an `[estimate]` with bounds ([the config](../crates/machine-delta-h4/default.toml)). There is no fourth motor for the
tool: the plate is in two parts, arms 1 and 2 carrying one and arms 3 and 4 the other, and the parts slide against each
other; a pinion between a rack on each part and a gear stage turn the tool by 30 rad per metre of half slide
([mechanisms](mechanisms.md#two-part-plate-with-a-rack-and-pinion-amplifier-delta-h4)). The tool pose is (x, y, z, c),
c in rad; the cycle is the D3's Adept cycle with the tool turned by 90° on each traverse, at 100 mm below the top of the
range: 0.720 s. The signal `plate.slide` is the parts' slide against each other (2 h), `plate.amplifier_twist` the
amplifier's twist at the tool.

```text
$ sim-cli verdicts delta-h4
motor-peak,1,0.5226,1.000,ok,1,derived,
motor-thermal,1,28.91,100.0,ok,K,catalogue,
gearbox-peak,1,226.1,347.0,ok,N m,catalogue,
...
settling,,0.0003536,0.0005000,ok,m,chosen,
self-collision,,0.02800,0.02500,ok,m,chosen,
singularity,,2.028,5.000,ok,1,chosen,
thermal-warm-start,,0.004482,0.1000,ok,K,fixed,
```

Every check passes. The tool's rest in the dwell takes most of its room, a finding of the type: the tool's turn is 30 times
the plate's slide, so the arms' gearbox twist and backlash, which the motors' encoders do not see, and the ringing of the
slide after the traverse move and turn the tool: `settling` 0.35 mm of the 0.5 mm allowed and `settling-angle` 3.1 of
5 mrad, at the worst of the bounds (`--bands`) 0.41 mm and 4.5 mrad. With an economy gearbox's 9 arcmin
(`--set gearbox.backlash_rad=2.618e-3`) `settling` fails, 0.86 mm; with 1 arcmin and an input shaper at 12 Hz
(`--set gearbox.backlash_rad=2.909e-4 --set effects.input_shaping=true --set profile.shaper_frequency_hz=12 --set profile.shaper_damping=0.1`)
0.28 mm and 1.0 mrad. Motor 1 (along +x, the cycle's direction) works hardest: 0.52 of its peak, 29 K winding rise; motors 2
and 4 carry 0.23 and 0.24. `sim-cli modes delta-h4` lists the arms' four modes (37.0 Hz twice at the centre, 58.5 and 65.8 Hz;
24 Hz at the rim) and the tool's turn on the amplifier (76.5 Hz with the payload).

### SCARA and six-axis arm in tool space

By default the SCARA's and the arm's axes are their joints, so a move is a straight line of the joints and a curve of the tool. With `kinematics.tool_space = true` the axes are the flange's pose (SCARA: x, y, z in m and the turn c in rad; arm: x, y, z and the orientation rx, ry, rz as a rotation vector), and moves, paths and cycles are straight lines of the tool, as on the deltas. Two configs have it on, with a cycle of straight lines:

```bash
sim-cli verdicts scara --config crates/machine-joint-kit/config/scara-tool.toml
```

```bash
sim-cli verdicts urdf-arm --config crates/machine-joint-kit/config/arm-tool.toml
```

Both pass every check. The SCARA picks 100 mm down, carries the part 500 mm across at x = 0.4 m turning it by 1.5 rad, and back: 2.542 s, motor 1 at 6 % of its peak and 288 of its 560 rad/s (the arm swings fastest where the line passes nearest the base), settling 0.04 mm. The arm does the same with its flange pointing down all along (ry = π/2): 3.858 s, motor 2 at 16 % of its peak, settling 1.7 mm of the 5 the config allows and the flange's orientation 2.4 of 5 mrad (`settling-angle`; 2.3 mm and 3.1 mrad before the gears' stiffness curve, 14 December 2026): under the 6 kg payload the gears twist and the flange rests away from where the encoders put it (0.003 mm and 0.02 mrad in the rigid model, `--set effects.joint_elasticity=false`). A path in tool space is written `line,x,y,z,c` (or six numbers on the arm); `--time-optimal` times it as fast as the motors allow through the inverse kinematics: the SCARA's line across (`line,0.4,0.25,0.15,1.5` from the start pose) takes 0.764 s instead of 1.025 s, motor 1 at 542 of its 560 rad/s. A target the arm cannot reach is refused with the reason (`The arm cannot reach the target.`), as is one too near a singularity (the SCARA's stretched arm: `workspace.max_condition_number`, 25), and a path through one. The SCARA's elbow is `kinematics.elbow` ("right" or "left"); the arm keeps the branch of `kinematics.home_joints` (shoulder, elbow and wrist as there).

### Six-axis arm on a linear track

`arm-on-track` is the six-axis arm on an 80 kg carriage that runs 4 m on a floor track, driven through a rack and pinion
by a 1FK2105-4AF behind a planetary gearbox of ratio 10: a seventh axis, the first, in metres. Track and arm are one
chain, so the arm's swing pushes on the track and the track's acceleration loads every joint of the arm; the carriage's
four guide blocks carry the arm's weight and its tilting moments, and `guide-load` and `guide-life` judge the most loaded
block ([mechanisms](mechanisms.md#an-arm-on-a-track)).

```bash
sim-cli verdicts arm-on-track
sim-cli verdicts arm-on-track --config crates/machine-joint-kit/config/arm-on-track-tool.toml
```

The default cycle picks at 0.5 m on the arm's left and places at 3.5 m on its right, the arm swinging round while the
track travels, and back empty: 7.27 s, every check passes; the track's motor at 17 % of its peak torque and
3334 r/min (rated 3000, limit 6000), the rack's teeth at 581 of their 7672 N, the most loaded guide block at 882 N (3526 N for the set of four,
against 320 N a block from the weight alone). In tool space the axes are the track's position beside the flange's
x, y, z, rx, ry, rz (`kinematics.tool_axes = ["j1", "x", ...]`): seven axes for seven joints, the track given and the arm
solved for the pose, so a line moves the track and the flange straight together.

## Size a press, a rotary knife or a flying saw

`machine-crank-cam` has the crank and cam cases of a servo sizing tool ([mechanisms](mechanisms.md#crank-and-cam-mechanisms-machine-crank-cam)).
Their shipped cycles are ordinary segments; with `cam.run = true` each runs its electronic cam, and a pass is one master
period at speed:

```text
$ sim-cli analyze slider-crank --set cam.run=true          # 30 strokes a minute
motor,cycle_s,peak_torque_nm,rms_torque_nm,peak_speed_rad_s,utilisation,thermal_utilisation
1,2.000000,1.948341,0.812789,117.4063,0.1299,0.1767
$ sim-cli analyze rotary-knife --set cam.run=true          # 0.5 m formats at 1 m/s
1,0.500000,2.746092,0.939393,151.7533,0.1836,0.2042
$ sim-cli analyze flying-saw --set cam.run=true            # 1.5 m lengths at 1 m/s
1,1.500000,4.348219,1.848413,176.3643,0.2903,0.4018
```

All three pass every verdict. The knife's peak motor speed is the hand calculation's: between cuts on a 0.5 m format the
roll turns 15.17 rad/s at mid-span (1 / R + 1.875 × (12.76 − 1 / R)), times the gearbox's 10. The press's own checks are
the rod force (2.7 kN against 20 kN), the ram guide's load across and the crank bearing's load. Change the format, the
web speed or the strokes and look again: `--set knife.format_length_m=0.35` asks 26.6 rad/s of the roll, beyond its axis
limit of 20, and `run` and the app say so (`limit-cam-speed`, with acceleration and jerk). A press cam of your own goes
into `[[cam.segment]]`, or as a CSV of master and slave (and slopes) into `cam.table_file`. In the app the scope shows the
ram's position and force, the rod force and the inertia the crank feels over the stroke; the following error is that of
the slave against the cam.

The toggle press (`toggle-press`) is the knuckle-joint form: its crank pushes the knee of two links in line, and near
their dead centre a small crank torque holds a large ram force. `sim-cli verdicts toggle-press` judges, besides the
motor's checks, the press force against the force capacity at every pose (`press-capacity`: the rated 20 kN, or less
where the crank's torque over the ratio dx/dq gives less: 3976 N half way down the stroke), the links' and the rod's
forces and the frame's stretch (`frame-deflection`, 0.23 mm under the 11.5 kN of the shipped part against 0.4 mm). Move
the forming force up the stroke (`--set 'process.distance_m=[0.02, 0.021, 0.022, 0.023]'`) and `press-capacity` and
`motor-peak` fail (1.88 and 26.4), and with them the drive's current, the motor's heating and its S1 point, the gearbox's
peak and its gearing's life, and `settling-angle`: far from the dead centre the mechanism gives little force, and the crank stops
1.18 rad short of its target. In the scope the ram's height stops
0.23 mm above the bottom dead centre (`ram.height`, the frame's stretch, `effects.frame_stretch`), and in the dwell at
the dead centre the press force stays while the motor's torque falls to almost nothing.

`toggle-press-screw` is the same press with the knee on the nut of a ball screw: no gearbox, and the screw's own checks
(`screw-speed`, `screw-buckling`, `screw-static`, `screw-dn`, `screw-life`) beside the press's. The force grows the same way
towards the dead centre: the motor's 15 N m give 5457 N at the ram 55 mm up and the rated 20 kN from 6.5 mm on.

## Size a hexapod or a cable robot

Two parallel kinematics, generic proportions with Siemens 1FK2105-4AF motors on S210 drives (every other value an
estimate, bounded); see [mechanisms](mechanisms.md#parallel-kinematics-hexapod-and-cable-robots) and the
[config reference](config-reference.md#hexapod).

`hexapod` is a Stewart-Gough platform of 25 kg (up to 30 kg on it) on six electric cylinders, each a ball screw 25 x 10
on its own motor. The tool pose is x, y, z (m) and the platform's orientation rx, ry, rz (rad, a rotation vector); its
cycle shifts, tilts and turns the platform and back.

```text
$ sim-cli analyze hexapod
motor,cycle_s,peak_torque_nm,rms_torque_nm,peak_speed_rad_s,utilisation,...
1,1.294000,1.135856,0.339225,109.7811,0.0758,...
3,1.294000,1.354113,0.537614,160.9327,0.0905,...
$ sim-cli verdicts hexapod
settling,,0.000001528,0.00005000,ok,m,fixed,
screw-buckling,3,394.9,206997,ok,N,estimate,
...
```

Every check passes. Each leg's force (`joint.<i>.force`) is judged against its screw's buckling load and static rating;
a target is refused where a leg would leave its stroke, stand steeper at a joint than 40°, or near a singularity
(`workspace.max_condition_number`; the workspace map shows the condition number). The velocity loop's gain is 0.32 N m
s/rad: with 0.1 the platform settles 5.1 µm off at the dwells, against 1.5 µm with 0.32.

`hexapod-rotary` is the other build of a hexapod, a motion base on six cranks (6-RSS): six 1FT2104-5AF with planetary
gearboxes SP100 50:1 on the base, each turning a crank of 200 mm, each crank joined to the platform by a rod of 550 mm
with a ball joint at both ends; a platform of 35 kg carrying a seat with its occupant, 80 kg, 300 mm above the platform
joints. Its cycle heaves the platform up, then surges, sways, rolls, pitches and yaws it, each from the pose before,
and brings it back level.

```text
$ sim-cli verdicts hexapod-rotary
...
gearbox-peak,3,129.3,347.0,ok,N m,catalogue,
...
settling,,0.0002871,0.001000,ok,m,chosen,
...
crank-dead-centre,1,0.4376,1.222,ok,rad,chosen,
...
platform-ball-joint,1,0.5734,0.6981,ok,rad,chosen,
...
rod-buckling,4,680.9,3530,ok,N,estimate,
...
singularity,,3.589,15.00,ok,1,chosen,
...
```

Every check passes. Beyond the motors' and the gearboxes' own, each leg is judged for its crank's distance from the
dead centre (`crank-dead-centre`: the rod's angle from the crank's tangent against 90° less
`ratings.crank_dead_centre_margin_deg`, where the motor's torque arm falls with its cosine), its rod's buckling
(`rod-buckling`: the compression against the Euler load of the tube in `[rod]` over its safety) and both ball joints'
angles. A target is refused where a rod cannot reach, a crank comes nearer its dead centre than
`workspace.min_dead_centre_margin_deg`, a ball joint would leave its angle, two rods would come nearer than
`workspace.min_rod_clearance_m`, or near a singularity. `crank.branch` picks the cranks' configuration (`"out"` or
`"in"`) once for all legs.
On its cycle the motors use at most 36 % of their torque curve, the gearboxes see at most 129 of their 347 N m (T2B; rated T2N 277 N m), the
cranks keep at least 65° from their dead centres, the rods carry at most 681 N against the 3530 N their buckling allows,
and the platform settles within 0.29 mm: much of it the gearboxes' twist and backlash under the seat's weight, which the
motors' encoders do not see. The velocity loops' gain is 0.09 N m s/rad, their integral time
50 ms (49.9° and 12.3 dB at the level pose, 41.2° and 10.7 dB with the friction and the gearboxes' drag off, then at least
41.0° over the poses the cycle stops at; 0.12 leaves 34.4° at the least of them; with 30 ms the platform settles within
0.50 mm, not 0.29, 27 December 2026).

`cable-planar` hangs a carriage of 3 kg (up to 2 kg on it) in a vertical plane from 4 cables, `cable-spatial` a platform
of 4 kg (up to 4 kg) with six degrees of freedom from 8; each cable runs over a swivelling pulley onto a winch behind a
planetary gearbox 5:1. The tensions come from a small QP, those nearest the pretension (`cable.reference_tension_n`)
that carry the platform within the band from `cable.min_tension_n` to the breaking load over the safety factor:

```text
$ sim-cli verdicts cable-planar
settling,,0.0001370,0.0003000,ok,m,chosen,
cable-max-tension,2,186.6,400.0,ok,N,estimate,
cable-min-tension,2,0,0,ok,N,fixed,
...
$ sim-cli modes cable-planar
position,mode1_hz,mode1_damping,mode2_hz,mode2_damping
-0.600000,26.2007,0.04929,31.8525,0.06000
...
```

Every check passes on both. `cable-min-tension` fails when a cable fell below the least tension at any moment (its
value: by how much); with 60 N of pretension the planar robot's bottom-left cable went slack while the carriage
accelerated up and right at 10 m/s², which 120 N prevent. A target where no tensions in the band hold the platform with
its payload is refused as outside the wrench-feasible workspace. The cables stretch with EA / l, so the stiffness and
the modes change over the workspace (`sim-cli modes`): 24.6 Hz at the planar robot's centre. The spatial robot's cables
run from corner to corner and hold little moment: turns of 0.04 rad already take some to the band's top, so it may turn
by 0.035 rad (at the band's top the motors' holding brakes would have no reserve, `brake-reserve`), and its
platform rests up to 0.52 mrad off its orientation in the dwells (`settling-angle`, against 2 mrad; its position
0.03 mm off, against 1 mm).

## Size a tripod

`tripod` is a 3-RPS tilting table: a platform of 20 kg carrying 40 kg off its centre (0.05 m out, 0.1 m up) on three
electric cylinders, each a Hiwin 20-10K3-FDC ball screw on a Siemens 1FK2104-4AF with an S210, a trunnion at the base
and a ball joint at the platform (see [mechanisms](mechanisms.md#tripod) and the [config
reference](config-reference.md#tripod)). The tool pose is z (m) and the tilts rx, ry (rad); the platform's shift in x,
y and its turn about its normal follow from the legs and are reported (`platform.x`, `platform.y`, `platform.turn`,
`platform.pose_error`). Its cycle tilts about x, about y raised and both lowered with the part on the table, and goes back level without it:

```text
$ sim-cli verdicts tripod
motor-peak,1,0.1997,1.000,ok,1,derived,
...
tripod-leg-force,1,387.2,1500,ok,N,estimate,
tripod-leg-stroke,2,0.05161,0.1000,ok,m,chosen,
tripod-revolute-angle,2,0.2100,0.5236,ok,rad,chosen,
tripod-cone-angle,2,0.3762,0.6109,ok,rad,chosen,
tripod-parasitic,,0.002872,0.005000,ok,m,chosen,
```

Every check passes; the motors are used to a fifth of their peak and run 8 K warm, sized for a heavier load or faster
tilts. Beyond the screws' checks each leg's force is judged against the cylinder's 1500 N, its extension against its
stroke, its swing at the trunnion and its cone at the ball joint against 30° and 35°; `tripod-parasitic` judges the
largest distance of a point of the joint circle from where a pure tilt would put it, 2.9 mm against the 5 mm of
`ratings.parasitic_tolerance_m` (leave the key out to judge none). A target is refused where a leg would leave its
stroke or a joint its range, or near a singularity (`workspace.max_condition_number`; level the condition number is
√2). The velocity loops (`sim-cli margins tripod`), with a gain of 0.03 N m s/rad, keep at least 57.6° and 19.1 dB, and 48.9° and 18.4 dB across the bounds (`--bands`).

## Size a stepper or an induction motor

`motor.kind` puts another motor behind the drive (see [model reference](model-reference.md#stepper-motor) and
[config reference](config-reference.md#motor-kinds)); without it every machine keeps its servo motor. Three
machine files show them, with [estimate] values where the catalogue has none:

```text
$ sim-cli verdicts --machine-file machines/stepper-axis.toml
$ sim-cli verdicts --machine-file machines/stepper-servo-axis.toml
$ sim-cli verdicts --machine-file machines/induction-lift.toml
$ sim-cli verdicts --machine-file machines/induction-lift.toml --set geometry.incline_deg=0 --set 'drive.induction_control="vf"'
```

**A stepper belt axis.** A NEMA 23 stepper (1.26 N m holding torque at 2.8 A per phase, 0.9 Ω, 2.5 mH, 50 rotor teeth)
straight on a 16 mm pulley, 48 V, 16 microsteps, the drive set to 3.5 A (`drive.stepper_current_a`, 88 % of the rating:
holding torque 1.11 N m). The drive runs open loop: it counts the setpoint in microsteps and puts the current vector there,
and the rotor follows on the "magnetic spring" of the holding torque. Three checks size it:

- `stepper-synchronism`: the highest load angle over the cycle against the pull-out angle, 90° electrical. The shipped
  cycle reaches 0.45 rad (26°). A rotor that falls out of step has lost position for good (the drive does not know): the
  value then is above π. With `--set mass.payload_kg=25` the 5 m/s² alone ask for 2.08 N m of the 1.11 N m, and it fails.
- `motor-peak`: the torque against the pull-out curve, the holding torque up to the corner speed, here 85 rad/s
  ((R I + k_E ω)² + (N ω L I)² = U²), falling above: 47 % on the shipped cycle. The torque-speed chart shows the curve.
- `motor-thermal`: a stepper carries its current at standstill too; the winding settles at 59 K of its 80 K. At the full
  3.96 A it would sit at its rated rise. `effects.standstill_current_reduction` turns the current down once the motor has
  stood for `drive.standstill_delay_s`: a quarter of the heat at half the current, and half the holding torque.

Siemens' S1 check (`motor-s1`) is a servo motor's and is not made. In the scope the motor speed shows the rotor ringing
on its spring after each move (about 60 Hz here, sqrt(N T_hold / J) / 2π with the load's inertia), and the following
error the load angle at the motor: the true position against the counted one.

**The same axis under control.** `machines/stepper-servo-axis.toml` gives the axis a stepper with an encoder and a
field-oriented drive (`drive.stepper_control = "closed_loop"`), a Festo EMMT-ST-57-M by name. The drive sets only the
current the torque needs and closes speed and position loops as a servo drive does, so the motor cannot fall out of step:
the axis runs at three times the speed and acceleration, stays at 4 K instead of 59 K and rests 0.05 mm off its
target at most. The load angle is not judged; in its place `stepper-torque-reserve` asks for a share of the torque-speed curve left
free (`ratings.stepper_torque_reserve`, 20 %), 44 % here. With 12 kg nothing is left: the check fails, and with it `motor-peak`
and `settling` (6.5 mm off in the dwell), but the axis only lags and comes back to its target, no steps lost. `effects.field_weakening` lets the motor turn beyond 2600 rpm on the maker's second, field-weakened curve.
The velocity loop is tuned with `sim-cli margins --machine-file machines/stepper-servo-axis.toml`.

**An induction motor lift.** A four-pole 1.5 kW, 400 V, 50 Hz motor (1440 rpm, 10 N m) through a gearbox 10 onto a
vertical belt lift with 50 kg, field-oriented (`drive.induction_control = "foc"`) under the drive's speed and position
loops. Its torque-speed curve is the breakdown curve of its equivalent circuit (27.1 N m at the rated voltage) and the
converter's current limit; the copper loss of stator and rotor heats it. It passes every check: 27 % of the curve,
22.3 K, 0.1 mm off its target in the dwells against the 0.5 mm allowed. Laid flat and run on V/f (the third command) the
converter follows the plan's speed open loop with the slip compensated, and the carriage stops about 8 mm off its targets:
V/f has no position. The motor's data are the name plate (`rated_voltage_v`, `rated_frequency_hz`,
`drive.rated_speed_rad_s` for the rated slip) and the equivalent circuit (`resistance_ohm`, `rotor_resistance_ohm`,
`magnetizing_inductance_h`, the two leakages); makers publish the circuit for some series, else it has to be estimated
(the files say which and bound them).

**A catalogue motor in either.** `--motor` names a Festo stepper or a Siemens induction motor there, and `search` tries
all of them on the cycle (a stepper of 5.4 A needs a larger drive than the file's 4.2 A, or `drive-current` fails):

```text
$ sim-cli verdicts --machine-file machines/stepper-axis.toml --motor EMMT-ST-57-M --set ratings.drive_rated_current_a=6
$ sim-cli search --machine-file machines/induction-lift.toml
```

For an EMMT-ST the pull-out check uses Festo's own torque curve. Siemens prints no equivalent circuit for the 1LE1003: it is
worked out from the name plate and marked as an estimate (see [the catalogue](catalogue.md#couplings-brakes-pinions-valves-and-the-rest)).

## Size a pneumatic axis beside a servo axis

Pick-and-place machines often lift with a pneumatic cylinder while servo axes travel. A machine file adds one with a
`[[machine.cylinder]]` node and a table of its values (bore, rod, stroke, moved mass, dead volumes, supply pressure,
the valve's and tube's ISO 6358 C and b, the meter-out throttles, the cushions, the seals; keys in
[config-reference.md](config-reference.md#a-machine-files-pneumatic-cylinders)). The cycle commands it by its valve and
waits for its end-position sensors:

```toml
[[cycle.segment]]
target = [0.1]          # X to the pick
dwell_s = 0.05          # counted once the sensor reports
payload = false
valves = { z = "extend" }
wait = ["z.extended"]
```

`machines/pneumatic-axis.toml` is a servo X with a Festo DSBC-32-100 Z hanging down from its carriage:

```text
$ sim-cli verdicts --machine-file machines/pneumatic-axis.toml
$ sim-cli run --machine-file machines/pneumatic-axis.toml --cycle --time 5 --out z.csv
```

The verdicts judge the cylinder beside the motor: `cushion-energy` (the kinetic energy entering the cushion, 0.012 to
0.029 J here, against the cylinder's rated 0.4 J) and `load-factor` (what it works against over its theoretical force
at supply pressure, 0.024 against the usual 0.7). The traces `cylinder.z.*` have the piston's position and speed, both
chambers' pressures and temperatures, the spool and the end sensors, the last stroke times (0.55 s out, 0.65 s back),
the speed entering the cushion and at the stop, bounce and settling, the air per double stroke (1.10 normal litres)
and its energy at the compressor (474 J at 0.12 kWh/m³). The extend speed is set by the rod side's meter-out throttle:
choked, the piston runs at C p0 / A2 (0.216 m/s here), whatever the load. Within the cushion the bleed screw sets the
speed the same way (0.05 l/(s bar): 0.072 m/s). A cylinder whose dead volume is too small for the step is refused with
`error-cylinder-unstable`, which names the rate and the sub-step it needs (`sim.substeps`).

Festo prints C and b for no VUVG valve; the shipped valve's are estimated from its nominal flow. A VUVS-L or MPYE by name
(`--valve VUVS-L20-M52-MD-G18-F7`) brings printed ones, and the MPYE makes the valve a proportional one. The moved mass
belongs in the carriage's; a cylinder that lies along the axis carrying it pushes it back.

**A pneumatic axis that stops anywhere.** With a proportional valve and a position loop the cylinder is an axis of the
tool. `machines/servo-pneumatic-axis.toml` has one: `tool_axis = true` in its `[[machine.cylinder]]` node, targets with
two numbers (`target = [0.1, 0.04]`), and the loop's values in `[cylinder_z]`.

```text
$ sim-cli verdicts --machine-file machines/servo-pneumatic-axis.toml
$ sim-cli verdicts --machine-file machines/servo-pneumatic-axis.toml --set cylinder_z.loop_damping=1.5
```

Four checks judge it: how far it is behind its setpoint (`cylinder-following`), how close it rests to it
(`cylinder-accuracy`), how much of the valve it uses (`cylinder-valve`) and whether the loop is stable with room to spare
(`cylinder-stability`: at most 2; 1000 means unstable, as in the second line). To tune: raise `loop_damping` first, then
`loop_frequency_hz`, while `cylinder-stability` stays below 2. Where that is not enough, take a faster valve
(`valve_bandwidth_hz`), a wider bore, or more mass. Expect some tenths of a millimetre at rest, not a servo screw's hundredths.

**A hydraulic axis.** The same with oil: `medium = "oil"` in the cylinder's table, as in `machines/hydraulic-axis.toml` (in the app:
New machine, "Rack axis with a hydraulic lift that stops anywhere").

```text
$ sim-cli verdicts --machine-file machines/hydraulic-axis.toml
$ sim-cli verdicts --machine-file machines/hydraulic-axis.toml --set cylinder_z.valve_rod_share=1 --set cylinder_z.valve_flow_l_min=12
```

Five more checks judge the hydraulics: the pressure in the chambers (`cylinder-pressure`), the piston's speed (`cylinder-speed`), the
supply (`cylinder-supply`), suction by a pulling load (`cylinder-suction`, which the second line fails, as it does `cylinder-valve`: a small valve with equal edges on a
cylinder of unequal areas) and the rod's buckling (`cylinder-buckling`). To tune, keep `loop_frequency_hz` below about a fifth of
the trace `cylinder.z.natural_frequency`, and choose a valve whose `valve_bandwidth_hz` is at least three times that frequency.

## Press with a force, or drive to a stop

A workpiece on an axis is a `[contact]`; how the force is controlled is `[force_control]`. A segment then presses after it has
arrived, or ends where it meets a stop:

```toml
[contact]
axis = "x"
direction = 1                 # the tool moves into it towards larger x
position_m = 0.5
stiffness_n_per_m = 1.0e6     # [estimate]
damping_ns_per_m = 1000.0     # [estimate]

[force_control]
source = "sensor"             # or "current": no sensor, with the friction's error
gain_m_per_ns = 2.0e-5
sensor_delay_s = 0.002
sensor_noise_n = 0.5
tolerance_n = 5.0

[[cycle.segment]]
target = [0.499]
dwell_s = 0.0
payload = true
press = { force_n = 200.0, approach_m_s = 0.02, max_travel_m = 0.01, hold_s = 0.5 }

[[cycle.segment]]             # drive to a stop with 20 % of the peak torque
target = [0.6]
dwell_s = 0.3
payload = true
torque_limit = 0.2
until = "contact"
contact_error_m = 0.002
```

`verdicts` then judges the force at the end (`press-force`), the way to it or to the stop (`press-travel`) and, with
`ratings.press_max_overshoot` and `ratings.press_min_phase_margin_deg`, the overshoot and how far the control is from swinging on
the stiffest workpiece `[bounds]` allow. `sim-cli why` shows the time the pressing takes. The signal is `contact.force`. A stiff
workpiece needs a small gain: the time constant is 1/(gain · stiffness), 50 ms here. See
[Pressing and fixed stops](model-reference.md#pressing-and-fixed-stops) for what is left out.

## Carry an open cup without spilling

```toml
[payload.liquid]
shape = "cylinder"            # or "box" with size_m = [x, y]
radius_m = 0.05
fill_m = 0.1
freeboard_m = 0.015           # from the liquid to the rim
density_kg_m3 = 1000.0
damping = 0.01                # [estimate]
shape_moves = true            # let the input shaper calm the liquid
```

`verdicts` then judges the highest wave at the rim (`liquid-spill`). A 100 mm cup, 100 mm deep in water, swings at 3.0 Hz: a move that
starts at 1.8 m/s² sends the wave up 16 mm, the same move shaped for it 9 mm. The price is time: the shaped move takes up to a
period longer. The payload's mass has to include the liquid. The liquid also pushes back on the machine; its swing is in the motors' torques. See [Liquids](model-reference.md#liquids) for where this ends: waves
above a tenth of the vessel's width are never called safe.

## Size a winder

`winder` is a web line: an unwind roll, a dancer, a rewind roll, both rolls centre-driven (details in
[mechanisms](mechanisms.md#winder-and-unwinder-with-a-dancer-machine-winder)). Its axis is the line position in metres of
web; the shipped run is 3 m at the roll's start, up to 2 m/s and down again, and back. A run takes metres of a roll of
1286 m, while the motors' load changes with the roll: the speed is highest at the core, the torque at the full roll, the
inertia grows with r⁴. So beside the motors' own checks the winder judges both ends of the roll:

```text
$ sim-cli verdicts winder
check,motor,value,limit,result,unit,source,note
...
web-tension,,102.6,250.0,ok,N,chosen,
web-slack,,0.3106,1.000,ok,1,chosen,
dancer-travel,,0.000008372,0.04000,ok,m,chosen,
inertia-ratio,unwind,8.579,15.00,ok,1,chosen,
torque-at-full-roll,unwind,4.124,18.00,ok,N m,catalogue,
torque-at-core,unwind,1.322,18.00,ok,N m,catalogue,
speed-at-core,unwind,311.1,471.1,ok,rad/s,derived,
tension-torque-at-full-roll,unwind,2.204,5.400,ok,N m,catalogue,
...
```

`web-tension` and `web-slack` are the web's highest tension against what it may carry and its lowest against its
minimum (the minimum over the lowest: above 1 fails); `dancer-travel` the dancer's largest travel against its room.
Per motor: the inertia ratio at the full roll (the roll's inertia at the motor over rotor and gearbox), the motor torque at
the full roll and at the core for the line speed, acceleration and tension of each moment of the cycle, the motor speed
at the core, and the tension's torque at the full roll against the rated torque. Read the inertia ratio first: here it,
not the torque, decides the motor (a smaller 1FK2 has the torque, and 24 times its inertia at the full roll).

What to change: `web.tension_n` and `web.taper` (the tension at the core and how it falls towards a large roll),
`axis.web.max_velocity_m_s` and `max_acceleration_m_s2` (the line), `roll.core_radius_m` and `full_radius_m`, the web's
`thickness_m`, `width_m`, `density_kg_m3`, `gearbox.ratio` (speed at the core against torque and inertia at the full
roll), and `roll.run_from_m` to run the cycle elsewhere on the roll. An emergency stop: `sim-cli stop winder --category 2`
brakes the line along its path and keeps the web's tension; a category 1 stop brakes each motor on its own ramp, which
parts the rolls where their radii differ and overloads the web.

## Run a path and read path error

A path file has one piece per line. The path starts where the machine stands (`start.pose`).

```text
# line, arc, line from the start pose (0.1, 0.35)
line,0.5,0.35
arc,0.6,0.25,0.5,0.25,cw
line,0.6,0.05
```

| Line | Meaning |
| --- | --- |
| `line,a,b` | Straight to this point: one position per axis, in metres |
| `arc,a,b,ca,cb,cw` or `ccw` | On a circle around the centre (ca, cb) to the point (a, b). `cw` and `ccw` are seen with the first axis to the right and the second upwards |
| `spline,a,b` | On a smooth curve through this point. Lines of `spline` that follow one another form one curve, one via point per line |
| `line,x,y,z`, `spline,x,y,z`, `arc,x,y,z,cx,cy,cz,cw` or `ccw` | The same on a machine with three axes (the delta). An arc lies in the plane of its start, its end and its centre, and `cw`/`ccw` is seen from the side of that plane its normal points to, taken upwards (+z), for a vertical plane towards the viewer (−y), for the y-z plane from +x. A half or full turn leaves the plane open and is refused. Transition curves (`profile.path_tolerance_m`) are laid in the plane of the arc they meet; two arcs that meet in different planes keep their junction, and a line has to lie in its arc's plane to 1 nm (write the numbers with all their digits) |
| empty, or starting with `#` | Skipped |

An arc whose end is the end point of the piece before it (the same numbers, to a nanometre) is a full turn. Any other arc turns from that point to its own end, however short: an arc of 80 µm is an arc of 80 µm. The stated end has to lie on the circle around the centre through the end point of the piece before, within 10 µm. The arc is laid from where the path really stands and keeps the radius it has there, so it ends beside its stated end by what the two radii differ. Over arcs that follow one another around one centre these offsets add up if every stated end lies further out than the one before: four arcs, each 9 µm further out, end 36 µm beside the last stated end. Where the path ends beside a stated end, the largest such distance is part of the deviation the planner reports (`The planned path is off ...`, below, and "Planned path off the given one" in the app). The command line says it from 0.05 µm, the smallest it can show.

The first piece has no point before it. A path starts at the setpoint of the machine at rest, which belt stretch and gear twist put up to 0.1 mm from the start pose (some hundredths of a millimetre on the default gantry). So an arc as the first piece is judged against where the machine stands: its end may be 0.1 mm off the circle through that place, and it has to end at least 1 mm from that place. Nearer, a full turn cannot be told from a short arc, so neither is guessed and the path is refused (`The path starts with an arc that ends less than 1 mm from where the machine stands. ...`). To start a path with a full turn or with an arc shorter than that, state its start first with a `line` to the start pose; the arc is then judged against that point. Arcs need a machine with two axes, or three (in a plane, see the table), or more: then the arc is on the first three and the other axes go along evenly with the distance (`arc,x,y,z,c,cx,cy,cz,cw` on the SCARA or the D4, six positions and the centre on the arm in tool space). On the delta the setpoint at rest can be up to 0.7 mm from the start pose (`Machine::setpoint_slack`: what its gearboxes' twist and backlash can sag under the platform's weight anywhere in the range, worked out from stiffness, backlash and masses; at rest at the default start pose the simulation is 0.2 mm off), and a first arc's end may be that far off the circle. That slack is for where a path starts only: a pose further from the start than the slack has to lie within the range (on an axis whose start lies beyond an end, no further beyond than the start), so a path cannot run past the range where a move there is refused.

A spline runs through all its via points with no step in position, direction or curvature at a via point (a cubic spline over the straight distance between the points). It leaves the line or arc before it in that piece's direction and ends in the direction the line or arc after it starts with. At an end of the path, or where there is no line or arc, it ends without curvature. Splines need a machine with two to six axes. Via points and directions that would make the curve turn back on the spot are refused (`The path cannot be laid out: ...`).

A spline can swing past its via points: between them the curve bulges outwards, the more the sharper it has to turn. A curve that leaves the travel range although every via point is inside is refused (`The path leaves the travel range. ...`). Move the via points inwards or add one where it bulges.

```text
$ sim-cli analyze t-gantry --path corner.path
Thermal start: warm, at the rises the cycle settles at; largest change of a rise over the measured pass 0.000 K
motor,cycle_s,peak_torque_nm,...,path_error_peak_m,path_error_rms_m,tracking_error_peak_m,dwell_error_peak_m,...
a,2.128000,0.771157,...,1.782e-4,1.028e-4,1.951e-4,0.000e0,...

$ sim-cli analyze t-gantry --path corner.path --time-optimal
a,1.658000,1.059488,...,396.0884,0.2928,0.2827,124.63,...
```

For a path, `cycle_s` is the planned duration plus 0.3 s of rest at the end, so that the settling of the tool counts.

Two planners time the path:

| | Default | `--time-optimal` |
| --- | --- | --- |
| Speed and acceleration | The limits of every axis (`[axis.*]`) | What each motor allows by its own drive and motor: up to its maximum speed (`drive.max_speed_rad_s`, or the gearbox's input speed rating where lower, less 1 %), its torque-speed curve at the speed it turns (above the rated speed falling) or the torque of the drive's maximum current (`ratings.drive_max_current_a`) and as it brakes no more than the braking resistor takes, less (1 − `profile.torque_reserve`) of its torque at a standstill at every speed, and the same share of the gearbox's and the pulley's torque rating at the output; the guides', the belt's and the machine's own parts' ratings (screw, rack) |
| Jerk | The limit of every axis | The same |
| At a corner (direction turns by more than 1 mrad) | Stops; with `profile.corner_tolerance_m` a corner between two lines is rounded within that tolerance and passed without a stop | The same |
| Where a line meets an arc | Slows down so far that the step in acceleration stays within half the jerk limit; with `profile.path_tolerance_m` a transition curve takes the path into the arc at speed (below) | The same |
| On a spline | Each span between two via points gets one speed, one acceleration and one jerk limit, from its tightest curvature and the fastest change of curvature on it (sampled at 257 places, raised by 5 % as margin), shared out as on arcs | The same, from what the motors allow |
| Where a spline meets a line or an arc | The curvature steps, so it slows down as from a line into an arc; with `profile.path_tolerance_m` the spline's end is eased to the curvature of its neighbour, and the junction is passed at speed (below) | The same |
| Model used to plan | None, only the axis limits | The rigid model: no friction, no belt stretch |

The time-optimal plan keeps every motor within its curve less the reserve and within its maximum speed, and every axis within its jerk limit at every planned pose. With the default jerk limit of 100 m/s³ the jerk decides nearly everywhere: the example's motors turn at up to 396 rad/s, below their limit of 543 rad/s less 1 %, and ask for at most 0.29 of the torque available at their speed (`utilisation`). A higher jerk limit makes it faster (0.65 s plus rest at 2000 m/s³).

Reading the result:

- `path_error_peak_m` is the distance of the tool tip from the line its setpoint has drawn, wherever along it. Lagging behind along the path does not count. This is the number for contour accuracy.
- `tracking_error_peak_m` is the distance from where the setpoint is at the same moment. It includes the lag.
- On the T-gantry the tool tip is the tip of the leaning Z axis (`effects.tool_flex`) on a frame that sways (`effects.frame_compliance`), seen from the floor where the workpiece stands. It is not the carriage's position along the beam and not what the motor encoders say.
- With `effects.base_compliance` (every machine, off as shipped) the whole machine stands on a base on springs (`[base]`), and the tool tip moves with it too. By default one-way: the base sways under the machine's reactions, but the motors do not feel it. With `effects.base_reaction` it is two-way: the base's acceleration pushes on everything that moves on it, so the sway shows in the following error and the drives hold against it, and the base's energy and damping loss are in the energy budget (`power.base`). With the crash (`effects.crash`) and obstacles the base is always two-way. It costs computing time: every step works the machine's mass out from its energy at each of its speeds and each pair of them (model reference, "Compliant base").

**Arcs entered at speed.** Where a line runs into an arc the acceleration towards the centre steps from 0 to v²/r, so the default planner passes that place at a crawl: 0.07 m/s for a radius of 0.1 m at 100 m/s³. With `profile.path_tolerance_m` above 0, both planners first put transition curves (clothoids) there, and where two arcs meet: curves whose curvature changes evenly with the distance. To fit one in, the arc keeps its centre and gets a slightly smaller radius, so the planned path is off the lines and arcs of the file by a small amount, and the error stream says by how much:

```text
$ sim-cli analyze t-gantry --path corner.path --set profile.path_tolerance_m=0.0001
The planned path is off the given lines and arcs by up to 0.1000 mm (transition curves, and arcs that end beside their stated end).
Thermal start: warm, at the rises the cycle settles at; largest change of a rise over the measured pass 0.000 K
motor,cycle_s,peak_torque_nm,...,path_error_peak_m,...
a,1.890000,0.771153,...,1.305e-4,...
```

1.89 s instead of 2.13 s, with every axis still within its velocity, acceleration and jerk limit. The rules:

| | |
| --- | --- |
| Deviation of an arc of radius r with curves of length L | e = L² / (24 r). The arc moves in by this much; on the curves the path is closer to the given one |
| Length of the curves | Per arc, L = v³ dk / (0.4 j): what the faster of its two junctions needs to pass at the speed v of its slower piece, with 0.4 of the smallest jerk limit j. dk is the step of the curvature, 1 / r for a line into an arc. But no longer than the tolerance allows on that arc: L = sqrt(24 · tolerance · r). Arcs that hand over to one another turning the same way share one L |
| Speed on a curve that is shorter than needed | v = (0.4 j L / dk)^(1/3) |
| Example above (r = 0.1 m, 100 m/s³, arc at 0.4 m/s) | Needed 16 mm, allowed sqrt(24 · 0.0001 · 0.1) = 15.5 mm: the arc moves in by the full 0.1 mm and is entered at 0.396 m/s instead of 0.071 m/s. With a tolerance of 1 mm the curves are the 16 mm they need, and the path is off by 0.107 mm |

Each arc gets the curves its own junctions need. An arc at a corner, at the start or end of the path, or next to a spline has to end there where the file says. If its other end meets a line or an arc, it still gets its curve: its circle shrinks and moves towards the fixed end so that it passes through that end in the same direction, and leaves the room for the curve at the other end. An arc that turns more than half a circle that way moves by at most half the tolerance (halfway round the new circle is twice that inside the old one), so its curve is shorter. An arc fixed at both ends meets nothing in its direction and keeps its radius. If a piece is too short for its curves, or a curve would turn half a circle or more (a tolerance that is large against the radius of a tight arc), every length of the path is halved, up to eight times; after that the path is planned as given. On three axes (the delta) the curves lie in the plane of the arc they meet. With a tolerance of 0 (the default) nothing changes.

**A path with a spline.** Two via points between two lines:

```text
# line, a curve through two via points, line; from the start pose (0.1, 0.35)
line,0.3,0.35
spline,0.45,0.3
spline,0.55,0.15
line,0.55,0.05
```

```text
$ sim-cli analyze t-gantry --path curve.path
Thermal start: warm, at the rises the cycle settles at; largest change of a rise over the measured pass 0.000 K
motor,cycle_s,peak_torque_nm,...,path_error_peak_m,path_error_rms_m,tracking_error_peak_m,dwell_error_peak_m,...
a,2.084000,0.768967,...,1.795e-4,1.036e-4,1.952e-4,0.000e0,...

$ sim-cli analyze t-gantry --path curve.path --time-optimal
a,1.637000,0.854929,...,247.3642,0.2282,0.2341,146.02,...
```

2.084 s within the axis limits, with 0.3 s of rest. The time-optimal run takes 1.637 s, as fast as the motors allow. The limits over the cycle do not slow it down: the pulley bearings, the closest of them, last 22,900 h of the 20,000 h of `ratings.required_life_h`. The curve leaves the first line horizontally and arrives on the last one going straight down, but with the curvature its via points ask for, so the path slows down at both junctions as into an arc. With `--set profile.path_tolerance_m=0.0001` the spline's ends are eased: near each junction the spline is bent so that its curvature there is that of the line (0), over a length l = sqrt(tolerance / (0.01728 dk)) for a step dk of the curvature, at most half the span, and only as long as the speed needs. The via points stay where they are; the spline moves by at most the tolerance. Here: 1.984 s within the axis limits and 1.506 s as fast as the motors allow. The eased part changes its curvature about nine times as fast as a clothoid of the same length would, so it is passed more slowly than a transition curve between a line and an arc (see the [model reference](model-reference.md#transition-curves-profilepath_tolerance_m)).

Other ways to give a path:

- `--trajectory FILE`: poses at times, CSV with the time in seconds and one position per axis per line; semicolons between the values and commas in the decimals, as Excel writes them in German, are read too. Lines that do not start with a number are skipped. The first time has to be 0 and the first pose where the setpoint stands, on each axis within the machine's setpoint slack (`Machine::setpoint_slack`: 0.1 mm on the gantries, 0.7 mm on the delta); times have to rise; every pose has to lie within the travel range, except near the start (see the limits below); the path ends at rest. The controller runs a cubic curve through the points.
- `sim-cli run MACHINE --path FILE` or `--trajectory FILE` writes all signals instead of the analysis.

Limits for this task:

- Without a path tolerance a rounded corner is slow with the default planner: 0.07 m/s into an arc of 0.1 m radius at 100 m/s³.
- Splines: without a path tolerance, where one joins a line or an arc the curvature steps, so the path passes that junction slowly, like a line into an arc. With one, the eased junction is passed at speed, but more slowly than a clothoid would allow for the same deviation. A span has one limit, from its tightest place, so a span with one tight bend is slow along its whole length.
- Transition curves between lines and arcs: none where two arcs meet in their direction in different planes (three axes), which the path passes slowly; a piece too short for its curves halves the curves of the whole path, not only its own. Their length follows the speeds the plan allows: the axis limits, or for `--time-optimal` the motors (the example takes 1.369 s with a tolerance of 0.1 mm, 1.658 s without).
- The time-optimal plan knows the belt's tension ratings (`ratings.belt_max_tension_n`, `belt_min_tension_n`): it takes `profile.tension_margin_n` (31 N on the default T-gantry, the guide friction the belt pulls) off both and keeps every section's tension in the rigid model within `profile.tension_reserve` (0.5) of the room to what is left, because the belt's vibration can add as much again as the rigid model's change of tension (see the [model reference](model-reference.md#as-fast-as-the-motors-allow---time-optimal)). It also keeps every other rating whose verdict depends on the motion at a point of the path: the drive's maximum current (`ratings.drive_max_current_a`, with `effects.drive_current_limit` or without, as "drive-peak-current" judges it either way), `profile.torque_reserve` of the gearbox's and the pulley's torque rating at the output (`ratings.gearbox_max_torque_nm`, `pulley_max_torque_nm`, where the machine reports the gearbox's output torque), the gearbox's maximum input speed (`ratings.gearbox_max_input_speed_rpm`), the guides' load rating (`ratings.guide_max_load_n`), the braking resistor's peak power (`ratings.braking_resistor_peak_w`: a braking that would feed back more is not available), and the machine's own parts: a screw's speed, d n and axial force, a rack's feed force. Speed ratings keep 1 % back for the loops' following. It knows the gearbox's losses (`gearbox.efficiency` with `effects.gearbox_efficiency`: the motor gives them on top), the motors', guides' and joints' friction, and keeps `profile.torque_reserve` of the guides' rating, as of the motors' torques. `profile.time_optimal_margin` (1 in the shipped configs) plans at that share of every limit: 0.9 for 90 %. A time-optimal cycle, run, passes the plan's own checks on every shipped machine (a test per machine, `crates/sim-machines/tests/time_optimal.rs`). Settling, wafer slip and the crane's residual sway are not in the plan: run `analyze` or `verdicts` on it. On the delta the gearboxes' M2max binds where it is below what the motors give through the ratio: with the 192 N m of the NRB080 it had until 14 November a line across its range takes 0.431 s, with the shipped SP+ 100's 347 N m 0.413 s, both with `profile.time_optimal_cycle_limits` off (with it 0.435 s and 0.422 s, see the [model reference](model-reference.md#as-fast-as-the-motors-allow---time-optimal)).
- It also keeps limits that are judged over the whole cycle (`profile.time_optimal_cycle_limits`, on): the winding's temperature, S1, the RMS current, the gearbox's mean torque, the lives of gears, guides, screws and pulley bearings (`ratings.required_life_h`), with `effects.part_heating` the warming of gearboxes and guides, and the braking resistor's mean power. Where a motor would get too hot or a part wear out too soon, it moves more slowly, with the least loss for its time. That costs the linear motor axis 0.663 → 0.749 s, the flying saw 0.840 → 0.948 s, the rack axis 1.280 → 1.332 s, the rotary table 1.321 → 1.417 s, the URDF arm 1.795 → 1.944 s, the SCARA 1.110 → 1.151 s, the four-arm delta 0.676 → 0.695 s, the parallel SCARA 0.782 → 0.788 s and the stacker crane 31.84 → 34.23 s; the others keep their cycle time. `search` shows both times (`cycle_s`, `unslowed_cycle_s`). A cycle with a cam or a conveyor is not judged so, because the cam or the belt sets its motion: run `verdicts` on it. If no speed is slow enough, because holding the load is already too much, the cycle or path is refused (`error-cycle-limits`). Set it to false for the bare fastest motion, for example a single move that is not repeated: a path is judged as if it were run again and again with 0.3 s of rest. A program with a feed on every move is not touched.
- The time-optimal plan reads the motors' limits point by point (every 2 mm) and follows the highest speed they allow within a piece, up and down, but it is not proven the fastest one possible: the runs from both ends of a piece meet on a short cruise or on the speed curve, whichever is quicker, and on a curve the ramps get 0.4 of the jerk limit (see the [model reference](model-reference.md#as-fast-as-the-motors-allow---time-optimal)). Planning takes some milliseconds (2 to 21 ms on the shipped machines). On the full model the motors can pass the speed the plan keeps to by what the control loops and the belts' twist add; the plan keeps that twist's speed back too, so with a jerk limit of 2000 m/s³ both of the example's motors reach 537 rad/s, within the drive's 543.
- A machine that stands on an end of a stroke has its setpoint some hundredths of a millimetre beyond it: the setpoint is where the motors stand, under belt stretch and gear twist. A path from there starts that far outside the travel range and is run. Only near its start may a path leave the range: a pose within the machine's setpoint slack of the start (0.1 mm on the gantries, 0.7 mm on the delta) may lie that far outside it; any other pose has to lie within the range (on an axis whose start lies beyond an end, no further beyond than the start; rounding of 1e-9 m aside). Other poses are refused (`The path leaves the travel range. ...` for a path of pieces, `The trajectory needs at least two points inside the travel range, at rising times from 0.` for poses at times).
- The payload is as the machine has it when planning (attached, at the start).
- `sensitivity` works on the cycle only, not on a path; `verdicts`, `search` and `optimise` take `--path` (see [Verdicts, search and optimise on a path](#verdicts-search-and-optimise-on-a-path)). With `--set 'profile.cycle_timing="time_optimal"'` the commands judge the cycle timed as fast as the motors allow, each segment rest to rest (T-gantry 3.376 s against 6.080 s within the axis limits; see the [config reference](config-reference.md#profile)).
- In the app paths are under "Path" (see [Use the app](#use-the-app)); a PLC sends them over OPC UA (see [Connect a PLC over OPC UA](#connect-a-plc-over-opc-ua)).

## Check for obstacles and crashes

Put the obstacles of the work area into the config as boxes along the axes of the 3D view (see the [config reference](config-reference.md#top-level) for where each machine's tool is), and say how close the machine may come with `profile.min_clearance_m`:

```text
$ sim-cli run single-axis --move 0.9 --time 1.5 --out run.csv --set "effects.crash=true" \
    --set "effects.drive_monitoring=true" \
    --set 'obstacles=[{name="wall",centre_m=[0.75,-0.03,0.06],size_m=[0.1,0.2,0.2]}]'
Planned path: least clearance to the obstacles -115.0 mm
Planned path: first contact with an obstacle at the pose 0.4700
Run: least clearance to the obstacles -0.4 mm
Run: first contact with an obstacle (name: time, speed of the tool, pose) wall: 0.4700 s, 1.0000 /s, 0.4700
Run: largest contact force, contact force now and impact energy 9850.0 N, 358.2 N, 3.0572 J
Run: the drives tripped (monitor: motor, time; fault reaction per motor) following error beyond its window: m, 0.4810 s; m: OFF3, the speed ramps down on the fast-stop ramp
Run: stopping distance per axis from the trip (the machine stood at) 0.0001 (0.5020 s)
```

- `run` says before the run what the move, path or cycle keeps from the obstacles as planned, and after it the run's least clearance and its first contact: when, how fast the tool went and where; with the crash the largest contact force, the force now and the impact energy; and when the drives tripped, which monitor of which motor, how each drive stops and how far each axis went from the trip until the machine stood. Nothing is said without obstacles or a trip.
- `verdicts` says the same of the cycle as planned and judges the run with the check `collision`: its least clearance against `profile.min_clearance_m`, failing at any contact. Without obstacles the check is not made.
- `effects.crash` (off by default) makes the obstacles push back, with their contact stiffness and damping (`stiffness_n_m`, `damping_n_s_m` in an obstacle's entry; 1e7 N/m and 1e4 N s/m without), with the drives on or off: the axes in contact are blocked, the others go on. A drive at its current limit pushes with its peak torque times ratio over pulley radius (940 N on the single axis) and stays there as long as nothing trips it. Off, contacts are reported and the machine moves through.
- **Moving obstacles.** An entry with `motion` moves: a cart from place to place at times (`motion = { at_s = [0.0, 1.0, 2.0], shift_m = [[0, 0, 0], [0, 0.5, 0], [0, 0, 0]], repeat = true }`), or boxes on a belt (`motion = { velocity_m_s = [0.5, 0, 0], length_m = 1.0, pitch_m = 0.4 }`). The run holds the machine against each where it is then, with `effects.crash` with the speed of the two into each other, and the energy budget says what the obstacle pushed with (row `obstacles`). A path planned with its times (`--time-optimal`) is checked against them at those times; where no times are given (the planned path of a cycle, `optimise`, the way round an obstacle, `order`), the whole room the obstacle sweeps counts. With `wait = true` in the entry each move of the cycle waits at rest until it passes the obstacle with `profile.min_clearance_m` to spare (at most 60 s, looked at every 10 ms), and the plans leave the obstacle out. The run shows only the times it covers: an obstacle that comes every 7 s is not met by a verdict over a cycle of 2 s.
- `effects.drive_monitoring` (off by default) has the drives watch themselves as servo drives do: the following error against a window (`drive.following_error_window_rad`, 1 rad at the motor), the following error at standstill against a tighter one, a motor held at its torque limit at low speed for 3 s, and optionally the torque against the model's. The first that trips stops all drives, each by `drive.fault_reaction` (per motor as `[drive.<id>]`): `"off3"` ramps down on the fast-stop ramp (`off3_ramp_s`, 0.1 s from the rated speed), `"off1"` on the normal ramp (`off1_ramp_s`, 1 s), `"current_limit"` brakes at the torque limit, `"sto"` lets the motor coast. A blocked axis trips some window / speed after the contact (11 ms on the single axis at 1 m/s); an axis not in contact stops within v² / (2a) of its ramp. Enabling the drives acknowledges the trip; enabled again, they can take the machine out of the obstacle, and a move into it trips them again. A PLCopen axis reports a crash as ErrorID 8 once the drives are off.
- `--time-optimal` refuses a path that comes nearer than the clearance; `optimise` takes no setting whose run does.
- In the app, the Parameters tab has an Obstacles section: each box with its name, centre and size (dragged or typed, in the 3D view's coordinates, in m; an edge stays above 1 mm because the config refuses 0), Remove and Add obstacle (a 0.1 m cube beside the tool), and whether it stands, goes from place to place or rides on a belt. Every change is written as the whole `obstacles` list through the same path as any other edit, so undo, redo, Save and the running simulation take it as they take a parameter; writing the list rewrites that entry without its comments.
- **The cycle as bars.** Over the replay bar lies one bar per segment of the cycle, as long as it takes: as planned, and once a whole pass has run, as measured. The rest at its target is darker, amber bars hold the part, a line runs along with the machine. A click opens a segment and marks its target in the view: target, rest, whether it holds the part, and with pneumatic valves what it commands and waits for; Duplicate and Remove are beside them. Dragging a bar puts the segment in another place. A cycle that never puts the part down is said. Every edit is one undo step. A target the machine cannot reach is refused with its reason. The bars are not shown where a cam or a conveyor runs in place of the segments.
- **A path by clicking.** The Parameters tab also lists the cycle's targets (Path targets) with Remove, and a switch, Click in the view to add a target. With it on, a click in the 3D view (not a drag, which still turns the camera) adds a segment to `cycle.segment`, no dwell, with the payload of the last one, at the pose that puts the tool where the pointer looks; the line through the targets, closed on the first, is drawn in the view. The pose comes from the machine's own mapping into the scene by least squares (`pick::pose_on_ray`, no code per machine): a machine with two axes in a plane (the T-gantry) lands where the ray meets its plane, one with three (the portal, a delta) on the ray at the depth of the last target, so a click in Front, Side or Top with the parallel camera sets the two coordinates you see; an axis that does not move the tool in the scene (a yaw) keeps the last target's value. A ray no pose within the axes' limits meets (more than 1 mm off) adds nothing and says so in Messages. One click is one undo step. Each target has After (the next click adds after it, not at the end) and Remove; with the switch on, a target is taken by its sphere in the view (within 12 pixels) and dragged, the whole drag one undo step (`a_target_is_dragged_by_its_sphere_and_a_click_adds_after_the_one_asked_for`). Find a way round looks for the ways in the background and draws them as lines through their via points in the view, changing nothing; Use this way writes them into the cycle (one undo step), Drop it forgets them, and any other edit of the config drops them (`a_way_round_a_box_is_drawn_first_and_only_then_taken_and_undo_takes_it_out`). `optimise` finds the way round the obstacles between the targets. Tests: `an_oblique_ray_through_the_gantrys_plane_gives_back_the_pose_it_went_through`, `a_ray_down_through_the_portals_volume_lands_at_the_seeds_depth_by_hand`, `a_click_in_the_view_adds_a_target_where_it_looked_and_a_drag_adds_none`.
- The app draws the obstacles as translucent boxes with their edges, red while touched, the clearance to the nearest as a red line with its value in mm, and the first contact as a red mark on the timeline. When the drives trip, Messages says at once which motor tripped when, on which monitor, and how each drive stops, while the 3D view and the scopes show the axes ramping down or coasting; once the machine stands, how far each axis went from the trip.
- The clearance is between the boxes of the tool, carriage, Z axis, platform and payload as the 3D view draws them (not their CAD shapes) and the capsules of the slanted parts: the delta's forearm rods and upper arms, the D4's telescope and the winder's rolls at their radius, each the points within half its drawn width of its drawn segment, exact however it slants.
- **The machine's own parts against each other.** `run` and `verdicts` also say, apart from the obstacles' figure, the least clearance between two parts of the machine itself along the planned path or cycle, in mm, which two (`box N` is the Nth box, `capsule N` the Nth capsule of the machine's collision parts, counted from 1) and at which pose: `Planned path: least clearance between the machine's own parts (clearance, the two parts, pose) ...`. It is looked at at every pose the obstacle check samples (every millimetre, the machine at rest) and judged against `profile.min_own_clearance_m` (0: only a contact fails), without that key against `profile.min_clearance_m`: a gap below it, or an overlap, is said as `the machine's own parts come too close or touch`. It does not need obstacles. Which pairs count: every machine that can run into itself groups its drawn parts into bodies that move as one (a frame, a carriage, a rod, the platform with its tool) and names the bodies that meet by design at a guide, a hinge or a bearing; those pairs are left out, every other pair is checked, however near it stands at the start. The parts have the sizes they are drawn with: frames, columns, beams, carriages, cylinders, rods, motors, tools and payloads count, trim (cable chains, brackets, limit stops, pins, housings of belts) does not. A machine that names no bodies (one of your own through the plug-in interface) falls back on the start pose: parts that touch (to 1 nm), overlap or lie closer than the clearance to each other there (`start.pose`, with the payload on and off) are taken as joined, whatever pose a path starts from. **That fallback cannot see a collision between parts that are already in contact, or nearer than the clearance, at the start pose.** The arms, SCARAs, the palletiser and the four-arm delta (plate parts with their rods, rods with their arm, the carriage with the plate parts, the tool and the payload; the carriage, hung under the plate, is checked against the rods, whose ends the tool's turn moves over it: 28 mm at the nearest) say their adjacency exactly instead (link with the next link, across a link of no length, and with the links of no length at the next one's end, such as the point at a SCARA's flange; the flange with the last two links) and draw their links as capsules for it; their bars as drawn do not include the base or the motors. Not known, and so not checked: the payload's size on a machine file (it has a mass only), how the load of the planar cable robot hangs beside its cables, the frame of the rotary hexapod. A machine that cannot run into itself (a slide on one guide, a turntable, a cam drive) says `self-collision: cannot happen` and why; one with no two parts to compare says `not judged`: that is "not checked", not "clear". The run is judged as the obstacles are: every millisecond of the run (as the obstacles, every step), the same pairs in the simulated pose, also where only the machine moves (a load swinging in a dwell, an axis coasting); the least over the run is the verdict `self-collision` against the same limit, failing at any contact, with the exit code; a machine that is not checked, or cannot collide, has no such row, as `collision` has none without obstacles. A time-optimal path that brings two parts that near is refused (`error-path-self-collision`), one within the axis limits is planned and reported. The parts do not push each other in the simulation: nothing stops a run on it.

## How far does it travel after an emergency stop?

Stop the cycle (or a path, `--path FILE`) at many moments and see how far the machine goes before it stands:

```text
$ sim-cli stop t-gantry --category 1 --points 3
moment,trigger[s],tool_distance[m],stop_time[s],stood,peak_deceleration[m/s2],hard_stop,peak_dc_link[V],braking_resistor_energy[J],tripped,x_distance[m],z_distance[m],...
grid,0,0.000113,0,true,3.262,false,540.03,0.0000,false,0.000004,0.000113,...
grid,2.0263125,0.025849,0.068125,true,48.932,false,604.20,0.0000,false,0.025849,0.000223,...
fastest_x,2.087,0.026298,0.0686875,true,44.048,false,604.38,0.0000,false,0.026298,0.000227,...
grid,4.0526875,0.000298,0.0065625,true,14.105,false,552.31,0.0000,false,0.000068,0.000298,...
fastest_z,4.375,0.006626,0.031125,true,17.087,false,546.13,0.0000,false,0.000092,0.006626,...
worst,2.087,0.026298,0.0686875,true,44.048,false,604.38,0.0000,false,0.026298,0.000227,...
Worst stop: triggered at 2.0870 s (fastest_x)
Stop verdict: stop-dc-link: 604.4 / 820.0 ok
```

- The stop categories are those of IEC 60204-1 as a servo drive makes them (`--category`, 0 without it): **0** takes the torque off at once (STO, as `--disable-at`): the axes coast until the holding brakes hold. **1** brakes every drive on its quick-stop ramp (`drive.off3_ramp_s`, the time from the rated speed), with its torque and current limits and the DC link and braking chopper acting as in any move; once all stand the brakes engage and the torque goes off, or when `drive.ss1_time_s` (0.5 s) runs out first. **2** brakes the planned motion at the axes' acceleration limits along the direction it moves and holds there with the torque on.
- The moments: where each axis is fastest (`fastest_x`), where the kinetic plus potential energy is largest (`energy`), and `--points` moments evenly over the pass (`grid`, 20 by default). Moments that coincide give one row: here the energy is largest where X is fastest. The last row repeats the worst, the stop that took the tool farthest.
- Per stop: how far the tool got from where it was at the trigger (the farthest, over the axes in metres) and each axis, the time until every axis stays below 10 mm/s (a turning one below 0.01 rad/s; `safety.standstill_speed_m_s`, `_rad_s`) or only swings by less than 1 mm (1 mrad; `safety.standstill_window_m`, `_rad`) on its belt and brake, the peak deceleration over 1 ms, whether an axis went into its hard stop, the DC link's peak voltage, the energy the braking resistor took, and whether a drive tripped on overvoltage (it then coasts, as in category 0).
- `stopping-distance` judges the worst against `ratings.max_stopping_distance_m`, which you add to `[ratings]` in a config file (`--config`), and fails when any stop runs into an axis's end stop (its distance is cut short there) or has not stood still within its horizon (column `stood`: three times the longer of its drives' longest OFF3 ramp from their speeds at the trigger plus the brakes' engagement delay, and the longest of its axes' speed over acceleration limit, a category 2 stop's braking; at least 3 s; then 0.1 s more, for which every axis has to stay slow); `stop-dc-link` (with `effects.dc_link`) fails when a stop trips a drive or has not ended.
- `brake-work` judges, per motor, the most work its holding brake took in one stop by slipping (columns `<motor>_brake_work[J]`: its torque times the angle it slipped, so what the axis, its rotor and its load still had in them when it engaged, and what gravity adds until it stands) against `ratings.brake_max_work_j`, the permissible friction work of the brake's data sheet. No table in the catalogue prints it: without the key the work is given and the check is not judged.
- An axis coasts, and a hanging one falls, while its brake engages: a stop counts `brake.engage_delay_s` (0.03 s, an estimate) whatever `effects.brake_delay` says (off by default, for the simulation), and says so. On the T-gantry in category 0 (`sim-cli stop t-gantry --points 3`) the worst stop takes the tool 24.5 mm, with brakes that hold at once (`--set brake.engage_delay_s=0`) 5.4 mm; stopped where Z is fastest it goes 8.5 mm and 1.4 mm. A brake without a delay in the config is named.
- **The worst stop within the bounds** (`--worst`): the payload from none to full, and friction, brake torque and brake delay between their `[bounds]`, each alone at its low and its high end, then all that made it worse together. A holding brake without bounds of its own counts down to 80 % of its torque (`safety.brake_torque_low_share`). One row per figure instead of one per stop, and which values gave the longest and the farthest stop (the five that matter most by name). A search, no proof. `--bands` draws everything uncertain `--samples` times (20) between its bounds and adds each row's lowest and highest value; `--report FILE` writes the rows as .pdf or .html.
- One stop at a time: `sim-cli run t-gantry --cycle --stop-at 5.076 --stop-category 1` writes every signal around it. From Python `ks.Sim(config).stop(1)` stops a stepped simulation, `enable()` switches it on again; the FMU's input `command.stop_category` says how `command.enable` turning false stops the drives; over OPC UA writing 0, 1 or 2 to `command.stop_category` stops the machine.
- What it does not know: category 2 brakes along the direction of motion, not along a curved path; no jerk limit in a stop; the brakes have one delay for all; nothing has been compared with a measured stop yet (see [validation](validation.md#stops-and-brake-delays)).

### How far away does the light curtain have to be?

`sim-cli safety delta-d3 --set 'safety.device="scanner"' --set safety.detection_capability_m=0.07` stops the cycle at many moments, takes the
longest stop within the bounds of payload, friction and brakes (as `stop --worst`; `--nominal` takes the config as it is), adds the response
times of the device, the safety controller and the drives, and gives the distance after ISO 13855 for a light curtain, a scanner, a two-hand
control or a guard with an interlock. `safety.edition` chooses the 2010 edition or the 2024 one, as far as public sources give its formulas.
With `safety.curtain_top_m` and `safety.hazard_height_m` it also judges reaching over a curtain's upper edge and takes the larger distance;
without them the result says that this is open; without the hazard's height alone it takes the height that asks for most and says so. A guard whose openings are not given counts with 0.85 m, an arm's length; without openings
write `safety.guard_reach_m = 0.0`. With `safety.distance_m` it checks a distance as mounted. On an axis that gravity pulls it also
compares the holding brake with its load. The keys are in [`[safety]`](config-reference.md#safety-wiring-and-cabinet).

Every setting you did not give is named with the value taken for it. `--bands` adds the lowest and highest value of each row. In the app it is the
first part of the tab Commissioning, in Python `safety` and `stopping`, over MCP `safety_distance` and `stopping_time`.

**It is an estimate for the layout, not a safety proof.** The proof needs the stopping time measured on the finished machine and a risk
assessment.

### Does the holding brake hold?

`verdicts` judges every holding brake on an axis that gravity pulls with `brake-reserve`: the torque at rest at the worst pose, payload
included, against the brake's lowest torque (its `[bounds]`, else 80 % of it) over a reserve of 1.3, the test torque of the DGUV leaflet
FBHM-005 on vertical axes. `safety.brake_reserve` and `safety.brake_torque_low_share` change both.

**Reading a stop.** Each trigger in `sim-cli stop` records signed axis rates, the fraction of the payload held,
the first brake engagement and, where available, each gearbox's peak absolute output torque and its time after
the command. A blank brake time means no engagement was observed. The emergency limit requires a named gearbox
and matching ratio with a published rating. The cycle rating cannot substitute for it. Inspect the notes even
when the command succeeds. A missing limit leaves the load unjudged. The largest torque, longest stop and
farthest stop can occur at different triggers. The worst-case search optimises time and distance only.

### Which performance level does the stop need?

`sim-cli performance delta-d3` works out the performance level the risk asks of the stop function (S, F and P of ISO 13849-1:2023), and the one its
three parts reach in a row: the sensor, the logic, and what switches off. Each part has the maker's failures per hour (`pfh_per_h`), or
its category, mean time to a dangerous failure or B10d cycles, diagnostic coverage and points against a common cause; in category 2 also
how often it is tested and by what. The keys are in
[`[stop_function]` and its parts](config-reference.md#stop-function). It also says how soon parts that wear have to be replaced.
**An estimate for the layout, no proof:** software, systematic failures and the validation are not looked at. In the app it is in the tab
Commissioning, in Python `performance_level`, over MCP `performance_level`.

### How fast may it hit a person?

`sim-cli contact MACHINE` answers it for a robot that works beside people without a fence. It takes the hit as two bodies and a
spring: the machine with what it weighs at the tool in the direction it moves, the person's body part with its own mass and
stiffness. The speed permitted is F / sqrt(mu k), with 1/mu = 1/m_H + 1/m_R. What the machine weighs comes from its own
masses at every pose of the cycle (`body_contact.mass = "inertia"`, the drives' rotors included), or is half the moving mass and the
load (`"half"`), the simple form of the standard. With `body_contact.area_m2`, the area that touches first, the pressure is
judged too.

Per body region it prints the fastest the tool goes against what is permitted there, how long it is too fast, and how long the
cycle would take if it were slowed down to the permitted speed wherever it is above it. Without your own values it takes ten
regions from the DGUV information sheet FB HM-080 (August 2017, table A.2) with the stiffnesses and masses printed in
arXiv 2311.13814 (table 1). The other parts of the machine are judged beside the tool: an elbow, a forearm or a turning tool often
goes faster. `contact_part_speed` gives the place that comes nearest to the limit, by the force alone, as nobody has said how much of
a link touches. The shipped SCARA keeps within the neck's limit at its tool (1.15 of 1.27 m/s) and not at its elbow (1.40 of
1.30 m/s). The head is not in it: a moving machine may not hit it. Your own
regions stand in [`[[body_contact.region]]`](config-reference.md#contact-with-a-person), see [`examples/contact.toml`](../examples/contact.toml).

**It is an estimate for the layout and does not replace the measurement** of force and pressure on the finished machine, nor the risk
assessment. The parts are judged at their ends, middles and corners; a clamped hand is not judged. In the app it is in the tab
Commissioning, in Python and over MCP `contact_limits`.

### How exactly the machine has to be built

`sim-cli tolerances delta-linear` answers how far the tool stands off because no rod is exactly as long as on the drawing, no zero is set exactly, no joint sits exactly in its place and no axis is exactly square. It draws 2000 machines within
their tolerances and gives the mean, and what 95 % and 99.7 % of them keep, at the cycle's start, at 20 poses and over the workspace. Then it says which tolerance has the largest share: that one is worth
tightening, the others are not.

```toml
[tolerances]
class = "f"                   # lengths without their own: ISO 2768-1 fine
zero_m = 5.0e-5               # how exactly the carriages are set to zero
[[tolerances.of]]
key = "geometry.rod_m"        # a dimension with a tolerance of its own
plus_minus = 5.0e-5
```

What you leave out is estimated and named in the result; all keys are in [`[tolerances]`](config-reference.md#tolerances). `--poses` and `--samples` change how much is tried. The figure is that of a machine as assembled, without load, heat and play:
what the parts give under load is in `verdicts` and `error-budget`, and with a `[tolerances]` table in the config `error-budget` shows this one beside them. A machine that was measured and
[calibrated](#the-real-leg-lengths-and-zero-points) is better. In the app: last part of the tab Commissioning; in Python and over MCP `tolerances`.

### Cables, fuse and cabinet

`sim-cli electrics delta-d3` goes from the motors back to the supply, with the currents of your cycle: the cross-section of each motor
cable, its voltage drop and what the cable leaves of the motor's torque at speed, the supply's current, the fuse, the supply cable, and how
warm the cabinet gets, with the fan or cooler it needs where that is too warm. The line current is what the simulated rectifiers draw; without a
simulated DC link each drive counts by itself, as its rectifier gives nothing back. The breaker is chosen for the RMS current, for its instant trip and
for the warmth of its bimetal over the pass. Also judged: the motor cable's length against the drive's limit, the motors' continuous (S1) torque and warmth in their air
and altitude, the current at switching on, the short circuit at the cabinet, how soon a fault to earth is switched off, and the cable that
survives it. The distortion of the line current is given with and without a choke. Lengths, way of laying, supply and cabinet are in
[`[wiring]` and `[cabinet]`](config-reference.md#safety-wiring-and-cabinet). Drives of the catalogue count with their printed loss, others with
25 W and 10 W per ampere (the same losses are in the energy from the supply and in `supply-power`), and a rectifier or line module with its loss
on what it draws and on what it feeds back, each by itself. The 25 W and 10 W are an estimate the result names, as it names every setting not given. `--bands` adds the lowest and highest value of each
row. Not covered: EMC, control cables and the makers' own breaker and cable tables. In the app it is in the tab Commissioning, in Python
`electrics`, over MCP `cables_and_cabinet`.

### Voltage dips, mains outage and the 24 V network

`sim-cli networks delta-d3` follows both supplies over the cycle, millisecond by millisecond, and says pass or fail with value and limit.

- **Mains.** How low the DC links get in the cycle, with all axes accelerating at once, and through a dip (`mains.dip_share`, `dip_s`; 20 %
  for one cycle as given). Whether the drives run on, and how far the tool gets off its path meanwhile. Below
  `ratings.dc_link_undervoltage_v` a drive switches off, also in a normal run.
- **Outage.** The mains go at the worst moments: each axis at its fastest, the largest energy, the highest power. After
  `mains.outage_detection_s` the control stops every axis on its ramp, from what the DC links hold and what the braking axes give back. You get
  the longest way and time until the machine stands, whether the energy was enough, and how fast the motors still were as the holding brakes closed.
- **24 V.** The smallest supply of the catalogue that carries everything, also as all brakes open together; for each branch its fuse, its
  cable and the voltage at its end; for each holding brake the voltage at the end of its motor cable and when it is open. A brake that opens late
  or never makes the axis drive against it: the motor's torque then is given.
- **Short circuit.** At the end of each branch: how long it lasts and what voltage the others keep. The controller has to stay on.
- **Both together.** Without mains the 24 V supply holds for some 15 to 35 ms at its rated current, longer with less. Then the brakes fall in, moving or
  not. `supply_24v.buffer_s` is the time a buffer module or a DC UPS adds.

The curves of currents, DC link voltage and motion are in the app (tab Commissioning) and in the report (`--report networks.pdf`). Settings are
in [`[mains]` and `[supply_24v]`](config-reference.md#safety-wiring-and-cabinet); the result names every one you left out. Not covered: switching
spikes, EMC, an electronic circuit in detail. In Python and over MCP `supply_networks`.

## How accurate and repeatable is an axis?

Run the machine to a line of targets along each axis, as a laser interferometer test does, and see where the tool really stands at each one:

```text
$ sim-cli accuracy t-gantry --points 3 --repeats 2
axis,unit,target,mean_up,mean_down,std_up,std_down,reversal
x,m,0.100000,8.3366e-6,2.4132e-5,2.4917e-7,1.3771e-9,-1.5795e-5
x,m,0.500000,-8.9983e-6,8.9288e-6,3.7889e-8,8.8951e-9,-1.7927e-5
x,m,0.900000,-2.4087e-5,-7.6787e-6,8.1589e-9,3.1733e-8,-1.6408e-5
Accuracy along ISO 230-2, axis x [m]: B 1.793e-5, R 1.802e-5 (95 %: 1.797e-5 … 3.180e-5), E 4.822e-5, M 3.212e-5, A 4.824e-5 (B reversal, R bidirectional repeatability, E systematic deviation, M range of the mean deviation, A accuracy)
z,m,0.050000,-8.7690e-5,-7.5423e-5,1.6794e-7,2.9591e-8,-1.2267e-5
z,m,0.250000,-8.9777e-5,-7.6708e-5,1.2586e-7,4.1241e-8,-1.3069e-5
z,m,0.450000,-8.8137e-5,-7.5663e-5,8.5546e-8,5.7877e-8,-1.2474e-5
Accuracy along ISO 230-2, axis z [m]: B 1.307e-5, R 1.340e-5 (95 %: 1.322e-5 … 2.487e-5), E 1.435e-5, M 1.686e-6, A 1.467e-5 (B reversal, R bidirectional repeatability, E systematic deviation, M range of the mean deviation, A accuracy)
Accuracy at the tool along ISO 9283, over the axes in metres: AP 1.138e-4, RP 2.974e-7 (95 %: 2.974e-7 … inf), vAP 1.793e-5 (AP pose accuracy, RP pose repeatability, vAP between the approach directions)
```

- `--bands` adds the lowest and highest value of each figure over runs with everything uncertain between its bounds (`--samples`, 20), `--report FILE` writes them as .pdf or .html; both give one row per figure. In the app: tab Commissioning.
- The test (`sim_components::accuracy::study`): per axis `--points` targets (5) evenly over the middle 80 % of its stroke, the other axes at the start pose; ISO 230-2's linear cycle run `--repeats` times (5): up through all targets, each approached from below, then down, each approached from above, with an overrun of 5 % of the stroke before the first target of each pass. At each target the machine rests `--dwell` seconds (0.3) and the tool's real pose is averaged over the last tenth of that. Targets the machine cannot reach (with their overruns) are left out, an axis with fewer than two left is named as not measured, a target not reached within ten minutes is an error; one simulation runs the whole test, so the parts warm as it goes.
- Per target the mean deviation (real less target) and its standard deviation from below (`up`) and from above (`down`), and their difference, the reversal. Per axis ISO 230-2's figures: B the largest reversal error, R the bidirectional repeatability (the largest of 2s↑ + 2s↓ + |B_j|, 4s↑ and 4s↓; beside it what R lies between with 95 % confidence for this number of repeats, from the chi-squared distribution: five leave each s between 0.60 and 2.87 times the one found; one approach has no spread and is refused), E the systematic deviation (range of all means), M the range of the mean bidirectional deviation, A the accuracy (max(x̄ + 2s) − min(x̄ − 2s)). At the tool, over the axes in metres, ISO 9283's: AP the largest distance of a target's barycentre (per direction) from the target, RP the largest l̄ + 3 S_l (beside it its 95 % interval; two repeats leave it open upwards, since two approaches always lie equally far from their barycentre), vAP the largest distance between the two directions' barycentres.
- What puts the tool off: everything the simulation has, as configured: backlash, gearbox twist and belt stretch under the load the axis holds at rest, guide and frame compliance, the encoder's step, sensor noise (`effects.sensor_noise`, off in the shipped configs, so the repeatability there is the reversal alone), friction where the axis settles. On the T-gantry the Z axis stands 83 µm low in the middle of its stroke, 21 µm by the beam's sag and the other 62 µm by what gives in its drive under its own weight; on the single axis the gearbox's 7 arcmin of backlash give 41 µm of the 60 to 92 µm reversal (`sim-cli accuracy single-axis --points 3 --repeats 2`).
- With a linear encoder beside the axes (`parts.scale`, or `effects.load_encoder` and **`scale_error`** with `accuracy.scale_error_m`, `scale_error_length_m` and `scale_interpolation_error_m`) the axis is off by the scale's own error instead: from −e at one end of the travel to +e at the other, e its accuracy grade times the travel over the grade's length (at least 1) plus the interpolation's error. Its expansion with temperature is not modelled. `sim-cli accuracy screw-axis --set 'parts.scale="LIC-4113-3UM"'`. A scale longer than the maker makes it, or on a tool axis no carriage runs along (a delta's x), is refused.
- Two more effects, both off unless a config file switches them on in `[effects]`: **`thermal_growth`**, the screw or belt grown with its temperature, and **`lead_error`**, a lead (pitch) error table. They act on the axes listed in `[accuracy]`:

  ```toml
  [effects]
  thermal_growth = true
  lead_error = true

  [accuracy]
  # Steel 11.5e-6 / K by default; the belt's [estimate] is that of its steel cords, 11.5e-6 / K.
  screw_expansion_per_k = 11.5e-6
  belt_expansion_per_k = 11.5e-6
  axes = [
      # A screw fixed at x = 0, 4 K warm by itself plus the rise of the guide's heated part, with a pitch table
      # (position, error) in the axis's unit, linear between rows.
      { axis = "x", drive = "screw", fixed_end = 0.0, rise_k = 4.0, heated_part = "guide_x",
        lead_error = [[0.0, 0.0], [0.4, 6.0e-6], [0.8, -2.0e-6]] },
  ]

  [ratings]
  max_positioning_error_m = 50.0e-6
  max_repeatability_m = 20.0e-6
  ```

  The real position is then the one the motor encoder holds plus expansion × (rise_k + the heated part's rise) × (x − fixed_end) plus the table's error at x. `heated_part` is one of the machine's heated parts (`effects.part_heating`; the gearbox and guide ids of the [thermal view](model-reference.md#thermal-model-and-view)); without part heating its rise stays 0. With `effects.load_encoder` neither effect applies: the scale reads the carriage itself.
- The verdicts: `positioning-accuracy` judges the largest A of the axes in metres against `ratings.max_positioning_error_m`, `positioning-repeatability` their largest R against `ratings.max_repeatability_m`; without the rating, no verdict. Where nothing was measured they fail.
- From Python: `ks.accuracy(config, points=5, repeats=5, dwell=0.3)`, the same columns, a `summary` per axis, the tool's figures and the verdicts.
- What it does not know: the growth and the pitch error are a map from the encoder's position to the real one, applied to the tool pose at rest; the run's signals and dynamics do not carry them. The frame's own growth, a temperature gradient along the screw and the screw's own heating from its nut are not modelled (give them as `rise_k`). See [validation](validation.md#hand-calculations-positioning-accuracy).

## Programs: G-code and robot programs

`--path FILE` (and the app's path field) reads a program as well as a path file, by the file's extension. Its moves become the lines and arcs of a path, timed by the same planners.

```text
$ sim-cli analyze t-gantry --path pocket.nc
$ sim-cli run delta-d3 --path pick.mod --time-optimal
```

| Extension | Read as | What is read |
| --- | --- | --- |
| `.nc`, `.ngc`, `.gcode`, `.g`, `.cnc`, `.tap` | G-code (DIN 66025 / ISO 6983) | G0 rapid, G1 line, G2/G3 arc (centre I, J, K from the start, or R; R < 0 the longer arc), F feed per minute, G17/G18/G19 plane, G20 inch / G21 mm (default), G90 absolute (default) / G91 incremental; X, Y, Z, A, B, C for the axes of those ids (A, B, C in degrees); a G2/G3 that also names the plane's third axis is a helix, and P n in it adds n - 1 full circles; the drilling cycles G81, G82, G83 and G73 with R, Q, P, L, G98/G99 and G80 (see below); G4 P (dwell in seconds), G61, G64 and G64 P (corner modes, see below). Taken without effect: N, O, S, T words, M1, M3 to M9, M10 and M11 (clamp and unclamp: the payload does not follow them), M19, M48, M49, G40, G49, G54, G94, comments `( )` and `;`, `%` lines; M2 and M30 end the program |
| `.src` | KUKA KRL | `PTP {X 100, Y 0, Z 500}`, `LIN {...}`, `CIRC {aux}, {end}` in mm and degrees; components left out are kept from the point before; A, B, C, S, T and others move axes of those names where the machine has them and are left out otherwise. On an arm in tool space (axes x, y, z, rx, ry, rz) A, B, C are the orientation (Rz(A) Ry(B) Rx(C)). Points declared in the file (`DECL E6POS P1={X 100, ...}`, also POS and FRAME, in the program or in a data list in the same file) are read by their name. `$VEL.CP = 0.2` (m/s), also as `$VEL = {CP 0.2, ...}`, `BAS(#VEL_CP, 0.2)` or `BAS(#CP_PARAMS, 0.2)`, is the speed along the path of the LIN and CIRC moves after it; PTP runs at the axes' limits. `WAIT SEC 0.5` is a dwell |
| `.mod`, `.prg` | ABB RAPID | `MoveL`, `MoveJ`, `MoveC` to robtargets in place (`[[x, y, z], [q1, q2, q3, q4], ...]`) or declared (`CONST robtarget p10 := [[...]];`), positions in mm; on an arm in tool space the quaternion is the orientation. The speed: `v100` (mm/s), `vmax` (the axes' limits), in place `[250, 500, 5000, 1000]` or declared (`VAR speeddata vfast := [...];`), its TCP speed, or `\V:=200`; the zone is left out. `WaitTime 0.5` is a dwell, `WaitRob` a stop |
| `.dxf` | drawing (DXF as text) | LINE, ARC, CIRCLE, LWPOLYLINE and POLYLINE with their arcs, SPLINE, from the model space. See "A drawing as a path" below |
| any other, with lines `MoveL`, `MoveJ`, `MoveC` | robot moves as CSV | `MoveL,x,y,z`, `MoveJ,x,y,z`, `MoveC,via...,end...`: one value per axis in m (rad) |
| any other | path file | as above |

- The program starts where the machine stands; an axis a block does not name stays.
- Each move at a feed (G1/G2/G3 at F, a RAPID move at its speed, a KRL LIN or CIRC at `$VEL.CP`) is planned within the axis limits with its speed along the path capped at its own feed. In G-code F is modal and the moves between two G0 form one run, so a changed F changes the cap with no stop (a corner still stops the path); RAPID and KRL runs at different speeds follow one another with a stop between. F is read as Siemens SINUMERIK does with its default FGROUP: degrees per minute for a block that moves only rotary axes, and in a mixed block the rotary axes follow in the linear axes' time. F is the speed along the path: G1 X100 Y100 F6000 runs the diagonal at 100 mm/s, each axis at 70.7 mm/s (before 14 November F capped each axis, and the diagonal ran at 141 mm/s). G0, `vmax`, PTP and robot CSV run at the axes' limits, as fast as the motors allow with `--time-optimal`. On an arm in tool space (x, y, z, rx, ry, rz) a RAPID or KRL speed is the tool centre's, and the tool turns at no more than `program.orientation_speed_rad_s` (500 degrees per second where the config has none, RAPID's default `v_ori`): a move takes the longer of the two times, and one that only turns the tool runs at that rate. G-code's F counts as above.
- G-code's dwell and corner words follow LinuxCNC's G-code reference (the G-code above is otherwise DIN 66025, with Siemens' reading of F): `G4 P0.5` stops the path at the end of the move before, stands 0.5 s (P in seconds, 0 to 3600; whole profile cycles, as a cycle segment's dwell) and goes on; here `G4` stands alone in its block, which LinuxCNC does not ask. `G61` is LinuxCNC's exact path: corner tolerance 0 from there on, so corners are stopped at and moves in one direction run on (`G61.1`, exact stop at every block, is not read). `G64 P0.02`, with P in the program's length unit (G20 inch, G21 mm), sets the corner tolerance from that block on, as `profile.corner_tolerance_m` has it: a curve nowhere further than P from the two lines (0.5 mm at a right angle starts 2.67 mm before the corner). LinuxCNC bounds the distance from the programmed corner instead, so at a right angle the curve here passes up to sqrt(2) P = 1.41 P from the corner, at a sharper turn further. `G64` without P, and `G64 P0` as in LinuxCNC, is the config's `profile.corner_tolerance_m` (0 in every shipped config: then G64 stops too), where LinuxCNC keeps the best speed at any deviation; `G64 Q` is not read. The mode in force for the block after a corner governs it; a change of mode, like a dwell, ends the run, so the corner at the change is stopped at, whichever way the mode changes (LinuxCNC's reference does not say how it treats that corner). Siemens' `G4 F` and Fanuc's `G4 P` in milliseconds, are not read in these forms.
- `profile.feed_override` (default 1, above 0 and at most 2: this simulator's limit, not a vendor's; Sinumerik's and LinuxCNC's override switches go to 200 %) multiplies the programmed feed of every move with one (G1, G2, G3, a RAPID move's speed, a KRL LIN or CIRC's `$VEL.CP`); G0, `vmax`, PTP and robot CSV, which have no feed, are not scaled, and the axes' limits still hold, so 2 on a feed above half the limit runs at the limit. It is a planning value, set in the config or with `--set`; the running simulation (OPC UA) does not change it. At 1 the plan is the one without the key.
- A PTP or MoveJ is a straight line in the machine's axes, as a MoveL: the readers suit machines whose axes are positions (gantries, deltas) and arms in tool space.
- The drilling cycles are LinuxCNC's. A block goes at rapid to the hole and along the plane's third axis (Z in G17) to R, feeds to the depth and goes back at rapid. G81 only drills, G82 stands P seconds at the bottom, G83 drills in pecks of Q and goes out to R after each and back to 0.254 mm above the bottom, G73 drills in pecks of Q and backs off 0.254 mm after each. The depth, R, Q and P keep their value from block to block, and each block that names an axis drills a hole; L repeats it (with G91 one step further each time). G98 (the default) goes back to where the axis stood before the first cycle, G99 to R. With G91 R counts from there and the depth from R. G80 or another motion ends the cycle; after G80 a motion has to be named again.
- In KRL and RAPID a `FOR` between whole numbers is written out (up to 100,000 statements, and up to 50 loops in one another; more are refused with the line). The program is the first DEF of a KRL file, in RAPID the PROC `main` or the only one.
- Lines of a robot program that change neither its path nor its time pass: comments, declarations, outputs, messages, counters and clocks, tool and base, the start of KUKA's own programs (`BAS(#INITMOV,0)`, the interrupt on `$STOPMESS`). So do accelerations, axis speeds and approximations (`$ACC`, `$VEL_AXIS`, `$VEL.ORI1`, `$APO`, `AccSet`): the config's stand in their place, and the simulator says so with their lines.
- Anything else is refused with its line: another G code (G41, G53, ...) or letter, M0 and M98, a word its block has no use for (an R or I in a G1), a G4 without P or with a P outside 0 to 3600 or a move in its block, a negative G64 P, a G1 before any F, an axis the machine does not have, an arc on whose way A, B or C turns, an arc whose start and end are at different distances from its centre, a drilling cycle without R or a depth. In robot programs: what is only decided while the program runs (IF, SWITCH, TEST, LOOP, WHILE, REPEAT, GOTO, a FOR with a variable for a bound, a call, WAIT FOR, WaitDI, WaitUntil, HALT, Stop), an override other than 100 %, MoveAbsJ, PTP_REL, SPLINE, `Offs`, a point the file does not declare, a point in joint angles. Before 26 December such lines of KRL and RAPID were skipped without a word.

### Where the workpiece lies

A path file, a program or a drawing is read in the machine's coordinates, unless a frame says where its zero point lies:

```text
$ sim-cli analyze delta-d3 --path pocket.nc --frame -0.25,-0.25,-1.05,0,0,0.785
```

`--frame X,Y,Z[,RX,RY,RZ]` (m and rad) is `program.frame_origin_m` and `program.frame_turn_rad` of the config: the file's zero point in the machine's coordinates, and a turn about the machine's x, then y, then z axis. Arcs stay arcs, also where the frame tilts their plane; an arm's orientation turns with the frame, and so does a tool's axis `c` where the frame turns about z only. A gantry with the axes x and z takes a frame that keeps the path in its plane (a shift in x and z, a turn about y); any other is refused.

G54, a RAPID move's `\WObj` and KRL's `$BASE` name such a frame, and its values stand in the control, not in the program. Without a frame the simulator reads the program in the machine's coordinates and says so, with the word and its line. In the app the frame stands under the file in the Path tab, in m and degrees.

### A drawing as a path

```text
$ sim-cli analyze delta-d3 --path plate.dxf --frame 0,0,-0.85 --set program.dxf_speed_m_s=0.2 --set program.dxf_lift_m=0.02
Contours in the drawing: 2
```

- Edges whose ends lie within `program.dxf_join_m` (0.01 mm where left out) become one contour. The contours run nearest first; between them the machine moves at the axes' limits, lifted by `program.dxf_lift_m` along the third axis where that is set.
- `program.dxf_speed_m_s` is the speed along the contours; left out, they too run at the axes' limits.
- The drawing's x and y are the machine's first two axes (x and z on a gantry with those two). The third axis is at 0 of the frame, without a frame where the machine stands.
- The unit is the file's own (`$INSUNITS`). A file that names none is refused until `program.dxf_unit_m` says it (0.001 for millimetres).
- Contours that do not close are said with their two ends in mm, and so is what is not read: blocks (INSERT), texts, hatches, ellipses. Explode blocks before the export. Binary DXF and entities out of the drawing's plane are refused.
- Edges of a 3D model: the FreeCAD macro in `tools/cad` saves the edges selected as a path file.

## Verdicts, search and optimise on a path

`verdicts`, `search` and `optimise` judge the configured cycle; with `--path FILE` (and `--time-optimal`) they judge a path or program in its place, read as `run --path` reads it (path file, G-code, KRL, RAPID, robot CSV). The path is planned once first, so a line that cannot be read is said with its number before any run. Every run then plans the path anew from where the machine stands, with that run's config: the bands with each bounded value, each catalogue candidate with its motor, gearbox and drive, each optimiser setting with its limits.

```text
$ sim-cli verdicts t-gantry --path pocket.nc --bands
$ sim-cli search t-gantry --path corner.path --time-optimal --series 1FK2
$ sim-cli optimise t-gantry --path corner.path --runs 20
```

- The run is measured as `analyze --path` measures it: the path and 0.3 s of rest. With `effects.thermal_warm_start` it is repeated (back to the path's start and a rest between passes) until the windings and parts start a pass at the rises they settle at, as a cycle is.
- The optimiser shortens the path's time: the axis limits (all three factors), the input shaper, and, where the config allows a deviation (the larger of `profile.path_tolerance_m` and `corner_tolerance_m`), the transition curves and the corners rounded within it. It has no lifts to lower on a path; its changes are config values (`profile.*`, `axis.*`, `effects.*`).
- Under the hood the config gets an optional `[path]` table ([config reference](config-reference.md#path)); a config file with one judges its path in place of the cycle in every command and in Python.

## Pick from a moving conveyor

[`crates/machine-delta-d3/conveyor.toml`](../crates/machine-delta-d3/conveyor.toml) is the D3's default with a [`[conveyor]`](config-reference.md#conveyor) table: a belt along x at 0.3 m/s brings a part every second through a window 0.5 m long; the delta meets each part with the belt's speed, moves with it while the gripper closes, lifts it off and places it at a fixed place. The table works the same on the other deltas and the gantries (one value per tool axis).

```text
$ sim-cli analyze delta-d3 --config crates/machine-delta-d3/conveyor.toml
Thermal start: warm, at the rises the cycle settles at; largest change of a rise over the measured pass 0.010 K
Conveyor: picks, tracking error during the grip along the belt, parts missed 60.00 / min, 0.104 mm, 0.00 / min
$ sim-cli verdicts delta-d3 --config crates/machine-delta-d3/conveyor.toml
...
pick-tracking,,0.0001038,0.001000,ok,m,chosen,
parts-missed,,0,0,ok,1/min,fixed,
$ sim-cli analyze delta-d3 --config crates/machine-delta-d3/conveyor.toml --set conveyor.pitch_s=0.5
Conveyor: picks, tracking error during the grip along the belt, parts missed 63.63 / min, 0.095 mm, 63.63 / min
```

- The delta's own pass takes 0.94 s; at a part a second it waits for each part to reach the window, and picks 60 a minute, all the belt brings. At a part every 0.5 s it cannot keep up: the parts that leave the window unpicked are missed, and `parts-missed` fails.
- `pick-tracking` is the most the tool was from the part along the belt while the gripper closed, against `conveyor.tracking_tolerance_m`.
- `run --cycle` runs the passes as any cycle; its trace shows the payload attached at the end of each grip.
- In the app, open the file with "Open…" in the config panel and start the cycle: the 3D view draws the belt, its slats running with it, and the parts on it.
- The T-gantry, the D2, the D4 and the linear delta have a conveyor example next to their default config (`crates/machine-t-gantry/conveyor.toml` and likewise): the deltas pick a part a second from a belt at 0.3 m/s (the D4 turns each by 90 degrees to the place), the T-gantry a part every 5 s from a belt at 0.1 m/s, its pass taking about 3.7 s.
- With `conveyor.ramp_s` the belt speeds up first; parts are picked during the ramp too, met where they are with their speed then.
- With input shaping the passes are planned for the shaped setpoint: the part a mean shaper delay ahead and grip and release longer by the shaper, so the gripper closes while the shaped setpoint is on the part.
- With a [`[conveyor.source]`](config-reference.md#conveyor) table the parts come at random, lie anywhere across the belt, are of several kinds that go to different places, and are seen by a camera that is off by a little.

### A tool changer

A machine that changes its tool in the cycle has `[tool_changer]` in its config: each tool with its mass, its centre of mass and its
inertia, and the time it takes to couple. A segment takes a tool with `tool = "name"` and puts it down with `tool = ""` where
it stops, as `payload` does with the part. From then on the drives, the feedforward and the energy carry the tool and what it holds.
One tool has to be put down before the next is taken, and neither with a part in it. With `max_force_n` and `max_moment_nm`,
the rating of the coupling's maker, the verdicts `tool-coupling-force` and `tool-coupling-moment` say whether it holds.
[`examples/tool-changer.toml`](../examples/tool-changer.toml) has two tools; the keys are in the
[config reference](config-reference.md#tool-changer), the equations in the [model reference](model-reference.md#a-tool-changer).

### Several robots in one space

`sim-cli cell CELL.toml` lets several machines that stand in one space run their cycles side by side. It gives the smallest distance
between any two of them with the time and the two bodies, and how long each waits for the zones that only one may be in at
a time.

```text
$ sim-cli cell examples/cell.toml
```

| Key | Meaning |
| --- | --- |
| `time_s` | How long they run, 60 s where left out; `--time` in its place |
| `min_clearance_m` | What two robots have to keep; closer, or touching, is a failure and exit code 1 |
| `[[robot]]` with `name`, `machine`, `config`, `set` | A machine by its id or file, with its config and changed values, as in a line |
| `base_m`, `turn_deg` | Where its own zero stands in the space, and how far it is turned about z |
| `start_s` | When it starts its first cycle |
| `[[zone]]` with `name`, `centre_m`, `size_m`, `robots` | A box only one of the robots named may be in |

Each cycle is simulated once as it repeats, then all run side by side. A robot asks for a zone at the last stop of its cycle
outside it, for every zone it passes until its next stop outside, and the first to ask goes first. So two robots never block each
other for good. A robot that never stops outside a zone cannot wait, and the command says so. A zone is free again when the last
body has left it.

**The distance holds for these cycle and starting times.** Only a zone keeps two robots apart whatever their timing. Frames and
cables are not looked at. In Python it is `cell`, over MCP `cell_of_robots`; the app does not have it.

### A line of several machines

`sim-cli line LINE.toml` works out several machines at the same belts. [`examples/line.toml`](../examples/line.toml) has two deltas picking 90 parts a minute that come at random:

```text
$ sim-cli line examples/line.toml --full 5
way,kind,name,parts,lost,picked,picks_per_min,busy,pass_s,down,blocked,starved,oee
quick,belt,in,5397.0,5.2,,,,,,,,
quick,machine,first,,,3769.2,62.82,0.9861,0.9418,0.0000,0.0000,0.0139,0.9512
quick,machine,second,,,1622.4,27.04,0.4248,0.9426,0.0000,0.0000,0.5752,0.4094
Parts nobody took (95 % confidence): 0.10 % (0.05 to 0.15 %)
Picks a minute, all machines together: 89.9 (89.0 to 90.7)
...
Least distance between two machines: first / second: 457 mm (1.85 s)
```

- **The quick way** goes from pass to pass with the machines' own pass planner: eight runs of an hour in some seconds. Each run has other parts, and what is said is their mean with its 95 % confidence interval. `--repeats` and `--time` change how many and how long.
- **`--full S`** also simulates every machine in full, all in step, for S seconds: the least distance between two machines, and each motor's effective and peak torque. The passes of the two ways agree within 2 %.
- **`--size`** tries the numbers of machines, spacings and belt speeds of the file's `[size]` and names the fewest machines that surely (99 %) lose no more than `max_loss` of the parts; `--write FILE` keeps that line. A line gets more runs, up to 48, until its range lies on one side of `max_loss`; one that is still open then is named as undecided and not taken. Without a line that fits the exit code is 1. A line with buffers is not sized. A run lasts ten minutes, with breakdowns five of their intervals and at most 28 hours.
- In the app the tab Design has a section *A line of several machines*: the same numbers, and *Simulate in full* records the line and plays it in the 3D view in place of the machine. It takes longer than the time it shows, so it is a recording and not live.
- **Buffers and breakdowns**: a machine with `into` places into a `[[buffer]]` and waits where that is full, one with `from` takes from it and waits where it is empty. `mtbf_s` and `mttr_s` let a machine break down by chance, after that long of running and for that long on average. The columns say what each machine did with its time: `busy`, `down`, `blocked`, `starved`, and `oee`, its picks against those of a machine that never stands. [`examples/line-buffer.toml`](../examples/line-buffer.toml) has two deltas with a buffer between them. How often your machines stand is your own records' to say: the example's values are made up.
- **How sure it is**: behind each mean stands the range the true value lies in with 95 % confidence. Runs that lost nothing do not prove that nothing is ever lost, so the range then ends at what they can rule out. A single run (`--repeats 1`) has no range, and the text says so.
- Not in it: a DC link shared by the machines, rejects, planned stops and crews that repair one machine at a time.

A line file:

| Key | Meaning |
| --- | --- |
| `rule` | Who takes a part: `"first"` (default) the first along the belt that can, `"share"` each in turn, `"nearest"` whoever grips it first |
| `seed`, `time_s`, `repeats` | The parts' seed (1), how long a run lasts (3600 s) and how many runs (10) |
| `[[belt]]` `name`, `start_m`, `length_m`, `speed_m_s`, `ramp_s` | A belt along +x of the 3D view from `start_m` ([0, 0, 0]) |
| `parts_per_min`, `arrival`, `min_spacing_m` | How many parts, `"even"` (default) or `"random"`, and the least distance from one to the next |
| `lateral_m`, `turn_rad`, `camera_error_m`, `kinds` | How far beside the belt's middle and how turned a part lies at most, how far off the camera is, and the kinds with their shares (`{ a = 1, b = 3 }`) |
| `[[machine]]` `name`, `machine`, `config`, `set`, `belt`, `at_m` | A machine id or machine file, its config (which needs a `[conveyor]`; files are looked for beside the line file), changes as with `--set`, its belt, and where the machine's zero stands along it. Belt speed, parts and where the belt runs come from the line |
| `from`, `into` | On a machine: the buffer it takes from, in place of `belt` and `at_m`, and the one it places into |
| `mtbf_s`, `mttr_s` | On a machine, both or none: how long it runs on average between two breakdowns, and how long a repair takes (1 to 1e9 s, 1 to 1e6 s) |
| `[[buffer]]` `name`, `capacity`, `start_parts`, `at_m` | A store between machines: how many parts it holds, how many are in it at the start (0), and where they are taken ([x, y, z]) |
| `turned`, `places` | Stands on the other side of the belt (half a turn); which kinds it takes and where it puts each (`{ a = [0.1, -0.3, -0.8] }`), without it every kind |
| `[[zone]]` `name`, `centre_m`, `size_m`, `machines` | A room only one of these machines may be in at a time; the others wait outside |
| `[size]` `machines`, `spacing_m`, `speed_m_s`, `max_loss` | For `--size`: the least and the most machines, the spacings and belt speeds to try, and the share of parts that may be lost |

## Shape the moves

`profile.shape` sets the shape of every move from rest to rest (`MoveTo`, the cycle's segments); a `[[cycle.segment]]` can name its own with `shape = "..."`:

- `"s-curve"` (default): seven segments, the jerk limit used fully.
- `"sin2"`: the speed rises as sin² over each ramp (Bestehorn); its peak acceleration is (π/2) v / T_ramp, its jerk smooth inside the ramp.
- `"poly345"` and `"poly4567"`: the polynomial motion laws of VDI 2143, which run the whole move without a cruise; 4-5-6-7 also starts and ends without jerk. Peak speeds 1.875 h / T and 2.1875 h / T for a move of h in T.

```text
$ sim-cli analyze t-gantry --set 'profile.shape = "sin2"'
$ sim-cli analyze delta-d3 --set 'profile.shape = "poly4567"' --set profile.deceleration_ratio=0.8
```

`profile.deceleration_ratio` brakes within a share of the acceleration limits (the S-curve and sin² then brake on a ramp of their own). For an axis that lifts against gravity, `profile.vertical_axis = "z"` (`"-z"` where up is minus) and `profile.up_acceleration_ratio` give it less acceleration upwards than downwards: a move up speeds up gently and brakes hard, a move down the other way round.

Trajectories (`--trajectory`, planned paths, a segment's via points) run a cubic spline through their poses whose acceleration is continuous (`profile.trajectory_spline = "c2"`); `"hermite"` runs the curve as before 14 November 2026, whose acceleration steps at each pose.

## Tune gains and use input shaping

The gains are in `[drive]`: `kv_1_s` (position), `velocity_kp_nm_s_rad` and `velocity_tn_s` (velocity), `current_kp_v_a` and `current_tn_s` (current). The three commands below put a test signal on the position setpoint only, without feedforward, so they show the feedback loops.

**Friction feedforward.** `effects.friction_feedforward` adds friction to the torque feedforward, so that the velocity loop's integrator need not build it up while the axis moves. `drive.friction_feedforward_model` says which: `"characteristic"`, the points `drive.friction_feedforward_*` a drive records at constant speeds, or `"machine"`, the friction of the machine's own model along the plan (guides, motor shaft, gearbox, joints, idlers, cable chain), held where the plan stops, as the guide itself holds. It is on with `"machine"` in most shipped configs, where the tool follows better with it (the single axis's following error 134 um to 81 um, the T-gantry's 273 um to 194 um; the screw axis's 76.8 um to 31.3 um and its settling at the pick 42.5 um to 7.4 um); the [validation](validation.md#friction-feedforward-in-the-shipped-configs) has the table for every config and why the H4 keeps it off. A feedforward does not change the loop's margins. Try it on any config with `--set effects.friction_feedforward=true --set 'drive.friction_feedforward_model="machine"'`.

**One line per axis:**

```text
$ sim-cli tuning t-gantry
axis,rise_time_s,overshoot,settling_time_s,bandwidth_hz
x,0.02775,0.0677,0.47625,19.200
z,0.05025,0.0081,0.08750,10.001

$ sim-cli tuning t-gantry --set drive.kv_1_s=150
axis,rise_time_s,overshoot,settling_time_s,bandwidth_hz
x,0.01300,0.3803,0.50000,22.271
z,0.00625,0.3362,0.05050,46.202
```

| Column | Unit | Meaning |
| --- | --- | --- |
| `rise_time_s` | s | Time from 10 % to 90 % of a 1 mm step |
| `overshoot` | fraction | Highest excursion beyond the step, as a fraction of it |
| `settling_time_s` | s | After this time the tool stays within 2 % of the step |
| `bandwidth_hz` | Hz | Where the closed-loop gain first falls below 1/√2. Empty if it never does up to 200 Hz |

With Kv = 45 1/s (50 until 22 November 2026, when X's closed loop rode its frame mode above 1/√2 and its band read 20.5 Hz) the position loop behaves like a first-order lag with time constant 1/Kv: a rise time of 2.2 / Kv = 49 ms and a bandwidth of about Kv / 2π = 7 Hz. Z rises in 50 ms; its gain falls below 1/√2 a little later, at 10 Hz. In X the tool position counts the frame's sway: the step sets the lightly damped frame mode (about 21 Hz) ringing, which is the 6.8 % of overshoot and the 0.48 s until the tool stays within 2 %. Kv = 150 makes X overshoot by 38 %.

**Stability margins of the velocity loops.** `margins` measures each motor's velocity loop open: a sine torque is added to what the loop asks for, with the machine holding its start pose, and the loop's answer gives the open-loop response L at 60 frequencies from 10 Hz to 2 kHz (a drive's own measurement function works this way). Where |L| is still below 1 at 10 Hz (the integrators put the crossover lower), the measurement steps on down at the same spacing until |L| > 1, to 1 Hz at the lowest. A sharp resonance can hide between two of those points, 9.4 % apart: the machine's resonances at the start pose (`sim-cli modes`) are measured too, and wherever L or the plant (motor torque to speed) turns by more than 30° or changes by more than 3 dB from one point to the next, their middle is measured as well, in up to eight rounds, down to points 0.1 % apart. On the default configs this adds a few points and leaves the margins nearly as they were. Of all these points only those that decide a margin are measured; a short sweep before tells which they are:

```text
$ sim-cli margins t-gantry
run,motor,crossover_hz,phase_margin_deg,gain_margin_db,peak_sensitivity,peak_frequency_hz,play_margin_db,result
,a,40.8,79.7,19.54,1.190,231.7,,ok
,b,40.2,80.7,19.96,1.190,211.8,,ok
start.pose=[0.1 0.05],a,45.6,82.3,19.45,1.212,211.8,,ok
start.pose=[0.1 0.05],b,46.4,80.0,19.96,1.187,231.7,,ok
start.pose=[0.9 0.35],a,40.4,80.1,19.59,1.195,211.8,,ok
start.pose=[0.9 0.35],b,40.7,80.2,19.87,1.187,231.7,,ok
start.pose=[0.9 0.05] effects.payload=false,a,49.5,78.6,19.62,1.196,231.7,,ok
start.pose=[0.9 0.05] effects.payload=false,b,48.8,81.9,19.74,1.200,253.5,,ok
...
Motor A: least over the poses the cycle stops at: 78.56 deg start.pose=[0.9 0.05] effects.payload=false, 19.45 dB start.pose=[0.1 0.05] (phase margin, gain margin, then the margin across the backlash, each at its pose)
Motor B: least over the poses the cycle stops at: 79.96 deg start.pose=[0.1 0.05], 19.74 dB start.pose=[0.9 0.05] effects.payload=false (phase margin, gain margin, then the margin across the backlash, each at its pose)

$ sim-cli margins single-axis --bands
run,motor,crossover_hz,phase_margin_deg,gain_margin_db,peak_sensitivity,peak_frequency_hz,play_margin_db,result
,m,85.8,71.3,14.54,1.352,231.7,,ok
start.pose=[0.9] effects.payload=false,m,85.6,72.3,14.68,1.358,193.6,,ok
belt.damping_n_s_m=50.0,m,84.9,71.1,14.53,1.355,231.7,,ok
belt.damping_n_s_m=200.0,m,86.2,71.5,14.56,1.355,211.8,,ok
...
```

| Column | Unit | Meaning |
| --- | --- | --- |
| `run` | | Empty for the config as it is at its start pose; `start.pose=[...]` for each other pose the cycle stops at (the targets of `cycle.segment`, once each, with the payload the cycle has there; a pose it reaches with and without the payload is listed twice, the one without as `start.pose=[...] effects.payload=false`); with `--bands` one row per motor for each value of `[bounds]` at its low and at its high bound, at the start pose. With several poses stderr names per motor the least phase margin, gain margin and margin across the play over them, each with its pose |
| `crossover_hz` | Hz | Where \|L\| = 1, the crossover with the smallest phase margin. Below 10 Hz where the measurement stepped down (the T-gantry's motor A with the motors' Coulomb friction at the high bound: 7.7 Hz, 95.4°). Empty, as is `phase_margin_deg`, where the loop has no gain crossover down to 1 Hz; the result is then the gain margin's alone |
| `phase_margin_deg` | ° | The angle between L and −1 there: 180° plus the phase of L (the phase followed without jumps), by whole turns to between −180° and 180°, either sign, the least over the crossovers (a resonance that lifts \|L\| over 1 after the phase has passed −180° inside the unit circle crosses again away from −1: the linear motor axis's coupling at its damping's low bound, 68° there at 1.7 kHz); negative where L encircles −1 (`gain_margin_db` negative): the loop is unstable |
| `gain_margin_db` | dB | By how much the gain may rise before L reaches −1, at the worst place where the phase falls through −180° that a later rise through −180° with \|L\| > 1 does not undo (a Nyquist count, the net one: a fall and a rise beyond −1, in either order, undo each other; below the crossover that is the conditionally stable kind); negative where \|L\| > 1 there (unstable); `inf` if no such place up to 2 kHz |
| `peak_sensitivity` | | The highest \|1 / (1 + L)\|: 1 over the shortest distance of L from −1. Up to 2 means at least 6 dB and 29° |
| `peak_frequency_hz` | Hz | Where it is highest |
| `play_margin_db` | dB | With `effects.gearbox_backlash` on: by how much the gain may rise before the loop can hammer across the play, from a time run without friction that starts the swing at a high gain and lowers the gain until it dies. Empty where the play is not what limits the gain, or there is none on that motor. Told, not judged: the time run below decides `result`. The five-bar's tool turn: 5.12 dB at the shipped 0.038 N m s/rad (it can hammer from 0.068, with its friction between 0.12 and 0.15) |
| `result` | | `ok`, or `FAIL` where a margin is negative or the measurement is not valid: the loop ran into its torque limit or moved on its own (oscillated) during it. Then the loop is unstable and its margins are `NaN`. Also `FAIL` where the loop hammers across its gearbox's play: inside the play the measurement sees the rotor alone and the margins can look fine, so with `effects.gearbox_backlash` on each loop is also kicked at rest by a sweep of its motor's rated torque and watched for 0.3 s; one that keeps swinging from flank to flank (and does not with the play off) is named on stderr, e.g. `Motor tool turn: hammers across the backlash at 415 Hz, 0.25 N m` (the frequency, and the peak of the torque the loop asks for), the five-bar's tool turn at 0.15 N m s/rad |

The default configs' velocity gains were chosen with it: at least 35° of phase margin and 6 dB of gain margin in every run of `--bands`, also with `--set effects.motor_friction=false --set effects.guide_friction=false` (friction damps the loop near standstill, as the measurement holds the machine, but not in a cruise). Found (27 December 2026, on the named parts the configs have since then): T-gantry 0.029 N m s/rad, at least 68.3° and 18.6 dB, with friction off 41.0° and 17.4 dB; single axis 0.05, 59.1° and 13.5 dB, with friction off 45.7° and 12.5 dB; EXCT-30 0.45, 51.2° and 10.9 dB, with friction off 44.7° and 10.3 dB. A gain of 0.08 on the lighter rotors of the parts before left the T-gantry 12° and 2 dB (motor B hunted in its gearbox backlash in a cruise) and the single axis 1° and 0.3 dB (it went unstable with the belt at its stiffest bound).

**Checking the gains across poses.** `sim-cli margins MACHINE --all-poses` or `margins(config, all_poses=True)`
in Python checks the nominal configuration and each individual bound at every distinct cycle pose and load state,
also with friction switched off as in the tuner. The CLI fails on instability or a missed tuning target (35° when
there is a crossover and 6 dB). The faster `--bands` checks bounds at the start and judges stability. Neither
search covers all combinations, intermediate positions or arbitrarily narrow resonances. At the eight corners of the T-gantry’s
belt damping, belt stiffness and gearbox stiffness its 0.029 N m s/rad keeps 42.3° and 17.2 dB with friction off.

**Finding the gains: `sim-cli tune`.** `tune MACHINE [--phase-margin DEG] [--gain-margin DB] [--no-notch] [--bands] [--corners KEYS]` does by program what the paragraph above did by hand. For each motor, in the order the machine lists them, it looks for the largest `drive.velocity_kp_nm_s_rad` at which the least phase margin and the least gain margin over all poses of the cycle (the start pose and every target of `cycle.segment`, as `margins` takes them) reach the targets (35° and 6 dB, the pair the shipped configs are held to) and the loop is stable at every pose (`result` `ok` in `margins`). It starts at the config's own gain, doubles or halves it up to eight times until the targets are met and missed, then bisects six times (1.1 % resolution): at most 15 measurements per motor, each measuring every motor at every pose, with friction as configured and again with motor and guide friction off (the switches `margins` is held to in the tests: `effects.motor_friction` and the first of `effects.guide_friction`, `joint_friction`, `winch_friction`, `dancer_friction` the config has; friction damps the loop near standstill but not in a cruise), so a gain has to meet the targets in both (the least margins in the table are over both passes, the pose of the second named `friction=off ...`; a config with friction off already is measured once). `drive.velocity_tn_s` stays. `drive.kv_1_s` stays at the config's own where the gain rises and is lowered where the gain falls, so that the position loop keeps its own margin Kp/J (Tn + 1/Kv) (the catalogue's retune does the same with a floor of 1.25); `tune` prints the rows of the keys it changed, and a motor's `--set` words are on the error stream. Motors act on each other through the mechanics, so after the last motor all motors are measured once more with all tuned gains set; a motor that misses the targets there is lowered by 20 % (at most four times) and named. The gains it prints are those of that last measurement. Where no gain meets the targets (or the joint check fails after four rounds) the rows say `FAIL`, the exit code is 1 and the gains are the best found. The default search uses nominal inputs. Add `--bands` to check and reduce the gains across individual bounds or `--corners` with a comma-separated list to include joint endpoints. Verify the resulting settings with `margins --bands` (the single axis: `tune` gave 0.042 against the then shipped 0.025, which kept 50° and 10.8 dB over its bounds where 0.042 kept 30° and 6.0 dB; the rotary knife 0.33 against 0.20, 26° and 5.4 dB over its bounds against 43° and 10.0 dB; those figures are from before 25 November 2026, when `tune` took friction as configured alone: the T-gantry's 0.049 and 0.051 against the then shipped 0.037 left 33° with friction off, which is why the shipped gain is lower). The table has per key `before` and `after` and the least phase margin and gain margin over the poses before and after, each with the pose it occurs at; nothing is written to a file. Unlike `tuning`, which only measures one axis's step and frequency response, `tune` changes the gains and measures the loops. Notch: for each motor in turn, where the gain margin stops its gain (the next gain up misses the gain margin) at a resonance (the next gain's sensitivity peaks at a mode of the machine or up to 1.5 times above it), `tune` puts the notch (`effects.notch_filter`, `drive.notch_frequency_hz`) on the machine's mode that makes the peak (the highest mode `sim-cli modes` reports at or below it, at that pose; on the peak itself a notch lags the loop where it already turns), 0.7 times that frequency wide (the flying saw's hand-tuned ratio), searches the gain again and keeps the notch only where the gain is at least 15 % higher with it; the `--set` words then include the notch. `--no-notch` leaves it out. The switch belongs to the whole machine: where a notch is kept it is on, and every motor without one gets `drive.<id>.notch_frequency_hz=0` (0 Hz is no notch) in the `--set` words, which add a motor's own key where the config has none. The app has it on the Commissioning tab (Tune the loops: the margins, with or without a notch, and a button that takes the result into the config), Python has `tune`, MCP `tune_loops`.

**The step response as a trace:**

```text
$ sim-cli step t-gantry --axis-index 0
time_s,setpoint,response
0.000000,1.000000000e-3,0.000000000e0
0.000250,1.000000000e-3,8.595624212e-13
0.000500,1.000000000e-3,3.095371459e-9
...
```

`--axis-index N` (0 is the first axis; `--axis` names a catalogue axis, as for every command), `--size M` (default 0.001 m), `--time SECONDS` (default 0.5). `response` is the tool position relative to where it stood, four samples per millisecond.

**The closed-loop frequency response:**

```text
$ sim-cli bode t-gantry --axis-index 0 --count 8
frequency_hz,gain,gain_db,phase_deg
1.0000,9.943678e-1,-0.049,-11.883
2.1317,9.896735e-1,-0.090,-22.138
4.5440,8.990162e-1,-0.925,-41.913
9.6863,7.555704e-1,-2.435,-74.144
20.6478,5.499561e-1,-5.193,155.537
...
```

`gain` is tool amplitude over setpoint amplitude. The phase turning past −180° (155.5° at 20.6 Hz) is the frame mode, which the tool position counts. Options: `--from HZ` (1), `--to HZ` (200), `--count N` (40), `--amplitude M` (0.0005 m). Frequencies have to be above zero here too.

**The mechanics without control:**

```text
$ sim-cli sweep single-axis --from 20 --to 200 --count 12
frequency_hz,gain_rad_s_per_nm,phase_deg
20.0000,4.118754e1,-80.114
...
24.6569,3.311692e1,-80.452
```

A sine torque on one motor on top of the holding torques, measured at that motor's speed. Belt resonances show as peaks; the load swinging against the held motor shows as a dip. Options: `--motor N` (index, 0 is the first), `--from` (5), `--to` (500), `--count` (120), `--amplitude NM` (1.5 N m, or 40 % of the drive's peak torque where that is less). Frequencies have to be above zero: `--from 0` is refused (`Configuration value is out of range: frequency`). With friction on, a small amplitude mostly measures stiction and the gears' soft lost motion: at 0.05 N m the single axis shows several shallow dips between 15 and 57 Hz instead of its one near 84 Hz. The default amplitude finds it on every motor of both default configs and of `exct-30.toml` (20.9 Hz on the T-gantry, 21.8 Hz on the EXCT-30, 81.1 Hz on the single axis; there backlash, lost motion, drag and friction together lower it by one step of the sweep, from 84.3 Hz). A larger one is no better: at 2 N m the single axis shows its dip at 72 Hz. The rows may be in any order of frequency, and `--from` may be above `--to`. Each frequency is measured once the response has settled: a window of whole periods (0.2 s and 5 periods at least) is steady when its two parts (the first of an even number of periods, so that a response repeating every two periods, as nonlinear joints give, counts as steady) give the same gain and phase within 10 % of the speed's swing (its amplitude as a sine): a steady response, linear or not (friction's harmonics fall out over whole periods), has the same complex gain in every whole number of periods, and the window's figure then lies within 5 % of each half's. Against the swing rather than the response itself, because at a dip the response is near nothing while a mode excited at the start still rings at its own frequency. The default sweeps of 16 machines, the linear axes among them, keep every gain they had. A window that is not steady counts as settling and the next one is measured, until two steady windows in a row agree (up to 10 windows). Before 13 December 2026 the first window was taken as it was: the Geneva drive read 43 rad/s per N m at 6.8 Hz where it settled at 15. The test does not catch everything: the toggle press at 139 Hz then still read 0.31 in its first window, where it settled at 2.36 over four times as long, as its large start-up motion made the halves agree within 10 % of the swing. Held by constant torques alone, a machine may drift at some frequencies to where its model has no answer (a parallel platform tipped to a singular pose: the rotary hexapod's default sweep between 5 and 8.9 Hz), or wander from pose to pose and never settle (the same sweep up to 14.2 Hz, where a change of the frequency by a millionth of itself changed the gain from 83 to 69: its own sweep fitted against its config read × 0.696 ± 0.115 instead of × 1, × 1.000 ± 0.043 now). Those frequencies are left out of the rows and named on the error stream ("Left out of the response, ...: 5.00, 5.20 Hz"); where every frequency is left out, the sweep is refused. The default sweeps that lost rows by it: the planar motor 120 to 83, the rotary hexapod to 96, the planar cable robot to 101, the tripod and the stacker crane to 118, the hexapod, the spatial cable robot and the pair of SCARAs to 119; the others keep all 120. The app names them below its table, the web page beside its status; in the app a motor whose every frequency is left out has no line and is named there, and the sweep is refused only where every motor's is, each motor named.

**The notch filter:** `--set effects.notch_filter=true`, with `drive.notch_frequency_hz` and `drive.notch_bandwidth_hz`. It acts on the torque setpoint.

**Input shaping.** A ZVD shaper spreads every setpoint over three steps half a vibration period apart, so that the swings they start cancel:

```text
--set effects.input_shaping=true --set profile.shaper_frequency_hz=25 --set profile.shaper_damping=0.03
```

`profile.shaper_type` picks the shaper: `"zv"` (two steps, the shortest, 31 % left at ±20 % off the frequency), `"zvd"` (default, three steps, 10 %), `"zvdd"` (four, 3 %), `"ei"` (three steps, V = `profile.shaper_ei_tolerance` left at the frequency and at most about V over ±20 %) and `"ei2"` (two-hump EI, four steps, a wider band within V). Further resonances go into `profile.shaper_modes`, each convolved with the others, and can act on some axes only; `profile.shaper_axes` limits the first and second shaper the same way. An axis that is shaped lags one that is not, so a straight path through both bends: the stacker crane, its travel shaped and its lift not, leaves a planned line by up to 0.13 m at 2.5 m/s (the path error of the analysis is the tool's from its setpoints and does not hold this):

```text
--set 'profile.shaper_axes = ["x"]' --set 'profile.shaper_modes = [{ frequency_hz = 42.0, damping = 0.02, type = "ei", axes = ["z"] }]'
```

Set the frequency to the resonance of the tool. On the T-gantry that changes with the Z height, so `--set effects.shaper_follows_pose=true` lets the shaper take the frequency from the machine at the planned pose. The shaper takes the lowest mode the machine reports, on the T-gantry the frame swaying with the carriage on it (18.7 Hz at z = 0.05 m and 20.1 Hz at z = 0.15 m for the default config at x = 0.9 m, from `sim-cli modes t-gantry --axis-index 1 --points 11 --set 'start.pose=[0.9,0.35]'`). The single axis reports its carriage on the belt (62.5 Hz at x = 0.5 m). A second shaper (`profile.shaper2_frequency_hz` above 0) follows the machine's second mode as well: on the T-gantry the carriage swaying against the frame with the Z axis leaning, 30.6 Hz at z = 0.05 m.

**Resonances over the stroke**, to choose the shaper frequencies: `modes` asks the machine for its modes at `--points` places (21 by default) over the stroke of one axis (`--axis-index`, the first by default), the other axes at the start pose. A machine that reports none writes the column `position` alone. The app's tuning panel plots the same over the axis it measures, under the shaper frequencies configured.

```text
$ sim-cli modes t-gantry --axis-index 1 --points 3
position,mode1_hz,mode1_damping,mode2_hz,mode2_damping,mode3_hz,mode3_damping,mode4_hz,mode4_damping
0.000000,17.5366,0.02269,27.8748,0.03631,72.5457,0.08616,115.6824,0.05252
0.250000,20.5272,0.01640,51.3317,0.04206,84.0044,0.07587,203.0705,0.02510
0.500000,19.1571,0.01580,33.8239,0.02878,76.1798,0.08369,92.3573,0.07107
```

The Z axis is stiffest where its centre of mass hangs at the carriage (z = 0.3 m here), and every mode rises towards there (with `--points 11` the second mode peaks at 52.1 Hz at z = 0.3 m).

What it does on the EXCT-30 cycle. The config has the shaper on, at a fixed 25 Hz with a second one at 17.5 Hz; the first run switches both off:

```text
$ sim-cli analyze t-gantry --config crates/machine-t-gantry/exct-30.toml --set effects.input_shaping=false
Thermal start: warm, at the rises the cycle settles at; largest change of a rise over the measured pass 0.000 K
motor,cycle_s,...,path_error_peak_m,...,dwell_error_peak_m
a,1.852000,...,5.396e-4,...,6.349e-5

$ sim-cli analyze t-gantry --config crates/machine-t-gantry/exct-30.toml
a,2.048000,...,4.456e-4,...,4.027e-5
```

With the shapers the tool is 0.040 mm off its target in the dwell instead of 0.064 mm, and the cycle takes 2.048 s instead of 1.852 s.

The tool swing after a traverse is the signal `axis.x.tool_deflection` of `run`.

**A second resonance.** `--set profile.shaper2_frequency_hz=62` adds a second ZVD shaper (damping `profile.shaper2_damping`), convolved with the first: nine copies of the plan instead of three, and each move ends both periods later. A shaper at f_s leaves cos²(π f / (2 f_s)) of an undamped mode at f: one at 25 Hz leaves 53 % of a mode at 62 Hz, and the two together leave nothing of either (the test `a_second_shaper_suppresses_a_second_resonance_by_the_zvd_formula`). 0, as in the two default configs, is no second shaper; the EXCT-30 has one at 17.5 Hz. It stays at its frequency when the first follows the pose. `optimise` tries it where a faster setting with the shaper still fails `settling` alone, at this frequency or, where it is 0, at the resonance the machine reports at the start pose if that is more than 10 % off the first shaper's.

**Fieldbus delay and jitter.** `--set effects.fieldbus_delay=true` makes the drives use the motor setpoints `profile.fieldbus_delay_cycles` profile cycles late. `--set effects.fieldbus_jitter=true` makes each frame take 0 to `profile.fieldbus_jitter_cycles` cycles more, drawn evenly and the same in every run (from `drive.noise_seed`); a late frame leaves the drives the one before. At 1 m/s on the single axis one cycle of jitter puts the drive's position setpoint 0 or 0.25 rad behind, half the time each: an RMS of 0.18 rad. It works with or without the delay.

Limits for this task:

- The step is 1 mm. With friction on it also shows stiction.
- The shaper handles two resonances at most (`profile.shaper2_frequency_hz`, below). The frame mode and the stiffness of the control loops are not in the frequency the machine reports.
- Each move's setpoint ends one vibration period later. Where the cycle dwells or the gripper acts, both wait for the shaped setpoint, so the cycle above is 196 ms longer: two dwells, each waiting about one period of each shaper (1/25 s + 1/17.5 s = 97 ms). Segments without a dwell and without a gripper action go on with the plan.
- Most of the path error on the EXCT-30 is the frame giving way under the acceleration forces (0.54 mm peak without the shapers, 0.45 mm with them), which a shaper set to the tool's resonance does little about.
- No real drive has been compared. Drive vendors do not document their internal filters, and the delays here are whole cycles. The fieldbus can have jitter (below), the drives' own loops have none.
- The margins are measured with a tenth of the rated torque. Near standstill the motor's Coulomb friction (smoothed over 0.5 rad/s) damps the loop at that amplitude, so the margins are larger with friction on; take the ones with friction off for a cruise.
- A gain that is fine at the nominal values can be unstable when rotor inertia, belt stiffness or inductance are off. That was found on the EXCT-30 config, whose velocity gain was lowered from 1.4 to 0.6 for it (and later to 0.45 for the margins above). Run `sensitivity` after tuning.

**Take the settings to the drive.** The gains and filters above are config keys in the simulator's own units. `sim-cli parameters MACHINE` lists, for each motor, the settings of the config as resolved (the parts applied, a motor's own `[drive.<id>]` over the shared one) with the SINAMICS parameter that takes each and its value in that parameter's unit:

```
sim-cli parameters t-gantry --config crates/machine-t-gantry/exct-30.toml
motor,key,value,unit,parameter,name,parameter_value,parameter_unit,basis
```

The columns `motor,key,value,unit` are the config's; `parameter,name,parameter_value,parameter_unit` the drive's (the name as the Siemens document prints it); `basis` is `printed` where the parameter's quantity and unit are the document's and the conversion only changes the unit (Nms/rad stays, 0.02 s is 20 ms), `derived` where the relation is worked out here from what the document prints, and `none` where there is no parameter (the parameter columns are empty; a number is never guessed). The family comes from the config's drive part: an S210 converter of `converters_s210.csv` or an S120 Motor Module of `motor_modules_s120.csv` (`--drive`, or `[parts] drive`); `--family s120|s210` names it where the config has none. A config without a catalogue drive, or with another maker's, is refused with a message that names the two families (the S210 New generation, the 6SL5310 converters, is not in the document and is refused too). Rotary servo motors only: a linear motor's gains have other units (N s/m), a stepper or an induction motor has no such cascade. A setting whose effect is off in the config (the notch, the speed filter, the monitoring settings) was not used by the simulation and has no row. One line on the error stream says that the list is an aid to be checked against the drive's own firmware version: the numbers come from Siemens' SINAMICS S120/S150 List Manual 07/2018 (LH1) and the S210 Operating Instructions 09/2022, the pages are in `catalog/siemens/parameters_s120.meta.toml` and `parameters_s210.meta.toml`. The app shows the same list under Config file (Drive parameters for commissioning), Python has `parameters`, MCP `drive_parameters`.

| Config key | S120 servo | S210 | Conversion |
| --- | --- | --- | --- |
| `velocity_kp_nm_s_rad` | p1460 (Nms/rad) | p1460 | unchanged: torque at the motor shaft per speed error at the motor shaft |
| `velocity_tn_s` | p1462 (ms) | p1462 | seconds × 1000 |
| `kv_1_s` | p2538 (1000 rpm) | none | p2538 = Kv / 16.667 (the manual prints the unit 1000 rpm; Kv in 1/s is 1000/60 times it, derived); needs the function module position control |
| `velocity_feedforward_factor` | p2534 (%) | none | × 100 |
| `precontrol_balance_s` | p2536 (ms) | none | seconds × 1000. Not p1429: that symmetrizes the speed setpoint of the speed controller for torque precontrol; the simulator lags the position setpoint |
| `current_tn_s` | p1717 (ms) | none | seconds × 1000 (Tn = L/R holds in the simulator's winding and the drive's alike) |
| `velocity_filter_s` | p1441 (ms) | p1441 | seconds × 1000 (a first-order low pass on the actual speed in both) |
| `notch_frequency_hz`, `notch_bandwidth_hz` | current setpoint filter 1: p1657 = 2 (general 2nd order filter), p1658 and p1660 = the frequency, p1659 = D, p1661 = 0; switch it on with p1656 bit 0 | none | D = bandwidth / (2 × frequency), from the manual's f_3dB = 2 D f_notch; the simulator's bandwidth is the −3 dB width of its second order notch. Filters 2 to 4 are p1662 to p1676 |
| `peak_torque_nm` | p1520 and p1521 (Nm) | p1520, p1521 | + and − the value; the drive's limit is constant where the simulator's also falls with the torque-speed curve |
| `max_speed_rad_s` | p1082 (rpm) | p1082 | × 60/(2π) |
| `off1_ramp_s`, `off3_ramp_s` | p1121, p1135 (s) | p1121, p1135 | the drive's ramp times run from the maximum speed p1082, the simulator's from the rated speed: p1121 = ramp × p1082 / rated speed |
| `pulse_off_speed_rad_s` | p1226 (rpm) | none | × 60/(2π) |
| `blocked_speed_rad_s`, `blocked_time_s` | p2175 (rpm), p2177 (s) | none | × 60/(2π); unchanged |
| `standstill_time_s` | p2543 (ms) | none | seconds × 1000; needs the function module position control |

No direct parameter, listed as `none`, and why: `current_kp_v_a` (the simulator's gain is that of its one winding, three times a phase's, and Siemens prints no convention for p1715 to convert to; the S210 documents p1715 in an alarm remedy only, no entry), `torque_filter_s` (a first-order lag of the torque setpoint: the current setpoint filters take a PT2 or a general filter, no PT1, and the S210 lists none; p1414 to p1416 filter the speed setpoint, a different place in the loop), `torque_feedforward_factor` (a servo has no weighting parameter: p1402.4 switches the torque precontrol on and the inertia, p0341 and p0342 with p1498 for the load, sets it; p1496 is for vector control only), `following_error_window_rad` and `standstill_window_rad` (p2546 and p2542 are in the drive's length units, which depend on the axis's setting p2506), `ss1_time_s` (p9652 is a Safety Integrated parameter, not read here), and on an S210 every key it has no row for: the S210 holds no position controller (its Kv is read-only, r5276; the position loop is in the controller above it), no current controller or current setpoint filter parameters were found in its documents, and no jerk or acceleration limits. The friction characteristic (p3820 and on) is not listed: it is ten (speed, torque) pairs of an array, which the config holds as its own lists. Other parameter numbers the documentation names are not settings of the tuned loops and have no row: the motor's winding resistance and inductance (p0350, p0356), the function modules (p0108, for example bit 6, DSC with spline) and the sign-of-life tolerance of a cyclic fieldbus (p0925).

An example by hand: with `drive.kv_1_s` 50 1/s on an S120, p2538 is 50 / 16.667 = 3.0; with a notch of 60 Hz and a bandwidth of 20 Hz, p1658 and p1660 are 60 Hz and p1659 is 20 / (2 × 60) = 0.167. `--set` goes on top of the resolved parts as in every command, so `--set drive.velocity_kp_nm_s_rad=0.3` shows 0.3 in the list, where a motor by name would have had its gain retuned.

### All loops at once

`margins` opens one loop and leaves the others closed. Where motors pull on the same thing, each loop can look good alone and the
machine still be close to the edge. `sim-cli coupled-margins MACHINE` measures all loops together, at every pose of the cycle:

- `mimo_stable`: 1 if the machine is stable with all loops closed.
- `mimo_disk_margin`, and as gain and phase `mimo_gain_margin` and `mimo_phase_margin`: by how much every loop may change at once, each in its
  own way, without the machine becoming unstable. Take these for a coupled machine.
- `mimo_common_gain_margin`, `mimo_common_phase_margin`: the same if all loops change alike.
- `mimo_sensitivity_peak`, `mimo_complementary_peak`: how much a disturbance is made larger at worst.

`ratings.min_disk_margin` sets the least that passes (0.67 is 6 dB and 37° in every loop); without it only stable or not is judged. In the
app: tab Commissioning; in Python `coupled_margins`, over MCP `stability_of_all_loops`. [How it is measured](model-reference.md#all-loops-together).

### Design your own controller on a linear model

`sim-cli linearise single-axis --out axis.m` writes the machine's mechanics about rest as ẋ = A x + B u, y = C x + D u: the motor torques in,
each motor's angle and speed and the tool's place and rate out, every state, input and output by name. In MATLAB or Octave the script
makes the matrices and `sys = ss(A, B, C, D, …)`; `--out axis.py` writes the same for NumPy. The app's button Linear model… (tab
Config file), Python's `linearise` and MCP's `linear_model` give the same.

- `--friction none` (default) leaves the friction out, and cogging with it: right for a machine that moves. `--friction stuck` keeps the
  contacts as the stiff springs they are for micrometres about rest. The file's head says which it is.
- `--pose 0.3` linearises somewhere else than at the start pose. A delta has another inertia at every place: write several.
- Gear play is taken as closed. The control loops are **not** in the matrices, since they are sampled and delayed; their gains and cycles
  stand beside them in `drives`.
- Check a design made with it on the full model afterwards (`step`, `margins`, `analyze`).

### Where the error comes from

`sim-cli error-budget single-axis` takes the tool's error apart at the cycle's worst stop and in the worst moment of a move: a row per
cause (play, belt, screw, gearbox twist, friction, ripple, following error, heat, pitch error, the stand …) with its sign, so that the
rows and the row `rest` add up to the error. The app shows the same as bars in the tab Design, "Where the error comes from".

- `calculated` is a second way to the same figure, from the parts' data without the run. Where the two are far apart, look closer.
- `lever` and `change` are a run with that value changed: `belt.stiffness_ea_n × 1.5: −20.3 µm`. The largest bar is not always the
  cheapest to shorten.
- `rest` is what the causes do to each other: friction that holds the belt stretched counts in both rows. It is shown and not shared out.
  With a large rest, trust the levers more than the shares.
- `random` rows (encoder steps, noise, swinging on at the stop) have no sign and are added in squares.
- On an arm the error is the way of the tool's point in space, whichever joint it comes from.
- With a `[tolerances]` table in the config the row `geometry` shows how far [the built machine](#how-exactly-the-machine-has-to-be-built) may stand off there. It is beside the sum: the simulated machine is exactly its drawing.

### Learn a repeated cycle's error away

A machine that repeats its cycle makes the same error every time. `sim-cli learn single-axis` corrects the setpoints after each pass by
what was wrong in it (iterative learning control) and prints the error after every pass, read three ways side by side.

- `--source encoder` (default) learns from the motors' encoders, which every machine has. They do not see the belt stretch, so the tool
  may stay as far off as before, or get worse; the columns `tool_…` show it. `--source scale` learns from a scale on the load, `--source
  tool` from the tool itself, which no machine can: the best there would be.
- `--gain`, `--cutoff-hz` and `--passes` set how much of the error a pass takes away, up to which frequency (500 Hz at most), and for how many passes. The
  program measures the loop first and lowers the frequency until every pass must shrink the error; a gain for which nothing does is
  refused. `--curve` prints what a pass leaves per frequency.
- A pass may still be worse than the one before, where a drive reaches its torque limit or play knocks. Then it learns lower from the best
  pass there was, and the best pass is the result.
- The checks are judged with the correction: a smaller error does not hide an overloaded gearbox. Exit code 1 where one fails.
- `--table FILE` writes the correction per axis over the cycle.
- Only for a cycle that is the same each time: parts at random, a belt without a fixed cadence and `effects.fieldbus_jitter` are refused.

The app has it in the tab Design ("Learn the cycle"), Python as `learn`, MCP as `learn_cycle`.

## Replay a drive trace and fit parameters

**What a trace is.** A CSV file with a header line. Needed columns, at the motor shaft:

| Column | Unit |
| --- | --- |
| `time` | s |
| `motor.<id>.angle_setpoint` | rad |
| `motor.<id>.angle` | rad |
| `motor.<id>.speed` | rad/s |
| `motor.<id>.torque` | N m |

`<id>` is `a` and `b` on the T-gantry and `m` on the single axis. A unit in brackets after a column name is ignored (`time[s]`), and so are other columns. So a file written by `sim-cli run` is a trace. One row per profile cycle (1 ms) reproduces the position setpoints exactly, and so do several: of rows that hold the same setpoint until the next cycle (up to 10 ms) the first counts. At least four rows; a shorter trace is refused.

**Replay.** The position setpoints of the trace are turned into tool poses and run through the simulator:

```text
$ sim-cli run single-axis --cycle --time 2.5 --set effects.payload=false --set mass.carriage_kg=5.5 --out measured.csv
$ sim-cli replay single-axis --trace measured.csv --set effects.payload=false --out overlay.csv
motor,torque_rms_nm,torque_peak_nm,following_error_rms_rad,following_error_peak_rad
m,2.284617e-2,1.009687e-1,4.657526e-4,2.979764e-3
```

The replay starts from the trace's own state, whatever the config's start pose: at rest at a pose before the first row, it runs up to the first row's position setpoint at the first row's measured speed (a smooth run-up of 0.25 s or more, within a quarter of each axis's acceleration limit), so a trace cut out of a longer motion replays without the jolt of a start from rest; behind the last row the motion carries on, it is not forced to rest. The setpoints of a trace are the drives': the config's input shaper and fieldbus, which lie before the drives, do not act on them a second time. The pose the run-up starts at has to be within the axes' ranges. Where the source records its setpoint in the same cycle as the position it is compared with (the simulator's trace holds the setpoint the drive worked with up to the row, the one of the cycle before), give the setpoint `time_offset_s` = one position cycle in the mapping, so that the following errors compare.

Here the "measured" machine is the simulator with a carriage 1.5 kg heavier than the config. The table gives, per motor, the RMS and the peak of the difference between measured and simulated torque and following error. `--out` writes both side by side, one line per row of the trace:

```text
time,motor.m.torque_measured,motor.m.torque_simulated,motor.m.speed_measured,motor.m.speed_simulated,motor.m.following_error_measured,motor.m.following_error_simulated
```

**Fit, stage 1: rigid values from a trace.**

```text
$ sim-cli fit single-axis --trace measured.csv --set effects.payload=false
quantity,of,config,fitted,standard_error,units
moved_mass_kg,x,9.698500e0,1.120454e1,2.235e-3,kg
viscous_friction_n_s_m,x,7.600666e1,7.590719e1,3.053e-2,N s/m
coulomb_friction_n,x,3.299810e1,3.310480e1,2.714e-2,N
constant_force_n,x,2.374531e-2,1.998067e-2,8.491e-3,N
presliding_stiffness_n_m,x,1.208306e6,8.974143e5,2.777e5,
Moved mass, axis x: +1.506 kg ± 0.002. Add this to the masses that move with the axis. The trace cannot tell load mass from rotor and pulley inertia.
Viscous friction, axis x: × 0.999 ± 0.000. Scale the viscous friction of the axis's guide and of the motor shafts by this factor; the trace cannot tell the two apart.
Coulomb friction, axis x: × 1.003 ± 0.001. Scale the Coulomb friction and stiction of the axis's guide and of the motor shafts by this factor; the trace cannot tell the two apart.
Constant force, axis x: -0.004 N ± 0.008. The measured axis needs this much more than the config gives: a weight, an incline or a cable pull the config lacks.
```

Per axis, a least-squares fit of force = mass × acceleration + viscous × speed + Coulomb × sign(speed) + constant. The same estimate is run on the trace (`fitted`) and on the config's own simulation of the same setpoints (`config`). The difference between the two is what the config is off by: here +1.506 kg, for a true 1.5 kg. The last column names each row's unit (the axis's own: kg m², N m s/rad and N m on a rotary axis). The advice lines go to the error stream. No config is edited.

Where the trace shows them, three rows of what the friction does beyond its sliding level follow, each estimated alike on the trace and on the replay: `held_force_n`, the force the axis holds at rest after its last motion (a friction smoothed through zero holds none, one that sticks holds what the loops wound up at the stop); `breakaway_force_n`, the friction at 1 to 5 % of the top speed while the speed falls towards a stop or a reversal, against the Coulomb value (above it where the friction rises towards rest); `presliding_stiffness_n_m`, from the travel over which the friction turns through zero at each reversal (Dahl's law: level · ln 2 / σ). They are compared, not advised: the guides' presliding state is `effects.slide_presliding` on the joint kit's slides, the LuGre bristles on the single axis and the gantries. The trace cannot tell the guides' friction from the motor's or a screw nut's: both act as a sign of the speed, so the fit gives their sum. A rigid fit needs the axis to move both ways (above). The three rows are there only where the trace tells them, in the CLI, in Python's `fit` and in the app alike: the held force after a stretch at rest of at least 0.1 s past its first 0.1 s that follows a motion; the breakaway force on at least ten windows (110 rows at 1 ms) of slow stretches towards a stop or reversal; the presliding stiffness from at least two reversals the trace resolves, and only where its standard error is below its value. On a machine whose friction has no presliding state (a Coulomb step smoothed over speed, LuGre bristles) the presliding row still reads, as a Dahl σ, how far the axis travels while its friction turns, the drive train's give and the loops' lag included: a value to compare with the replay's, not one to set. Not fitted in the motors' coordinates (the delta, the SCARA, the arm).

**Fit, stage 1 in the motors' coordinates: the delta, the SCARA, the arm.** Where the motors do not turn in proportion to the axes (the delta's arms), or the inertia a motor turns changes with the pose (a SCARA's or an arm's elbow; `trace::per_axis_fit` decides), `fit --trace` regresses the motor torques on the machine's own rigid model in regressor form, τ = Y(q, q̇, q̈) θ: per motor k, τ_k − τ_k,rigid = (θ_payload − 1) × (the payload's share of τ_k,rigid) + ΔJ_k q̈_k + b_k q̇_k + c_k sign(q̇_k) + τ0_k, the rigid torques from `Machine::rigid_motor_torque` at the trace's angles, speeds and accelerations (the acceleration from the angle, which an encoder measures far more precisely than the speed it differentiates). A trace that swings every axis at several frequencies (here a file of poses at times every 10 ms: the delta from its start pose ±0.2 m in x at 0.6 Hz and in y at 0.9 Hz, ±0.06 m up and down at 1.1 Hz, faded in and out over the first and last second, 8 s), of a delta with 4 kg of payload for the config's 3 and twice the joints' friction:

```text
$ sim-cli run delta-d3 --trajectory swing.csv --time 8 --out swing-trace.csv --set mass.payload_kg=4 --set joint.friction_coulomb_nm=0.6 --set joint.friction_viscous_nm_s_rad=0.1
$ sim-cli fit delta-d3 --trace swing-trace.csv
quantity,of,config,fitted,standard_error,units
payload_factor,payload,9.960955e-1,1.329596e0,2.859e-3,
added_inertia_kg_m2,1,1.197365e-6,1.088356e-6,2.884e-6,
viscous_friction_nm_s_rad,1,5.324031e-3,5.448679e-3,2.689e-5,
coulomb_friction_nm,1,1.073028e-1,1.223297e-1,5.996e-4,
constant_torque_nm,1,-1.216001e-3,-1.213786e-3,9.390e-4,
...
Payload: × 1.335 ± 0.003. Scale the payload's mass by this factor.
...
Coulomb friction at motor 1: +0.0150 N m ± 0.0006. Add this, at the motor shaft, to the Coulomb friction of the motor and its joint; the trace cannot tell it from gearbox losses.
...
```

The payload's factor is 1.330 / 0.996 = 1.335 for a true 4 / 3; the joints' Coulomb friction, doubled from 0.3 to 0.6 N m at the joint, is +0.015 N m at the motor behind the gearbox of 20 (0.3 / 20, the SP+ 100's teeth taken as loss-free with its no-load torque on), and comes out 0.0150 to 0.0155 ± 0.0009 on the three motors. (This trace has no noise; the test `the_delta_fit_finds_a_heavier_payload_and_more_joint_friction` fits the same motion with noise.) Pairs of values whose estimates correlate by more than 0.95 are named on the error stream (`Not told apart by this trace: ...`): only their sum is known. A factor on the rest of the rigid model (arms, platform) is not fitted: on the delta it was one with the motors' added inertias and constant torques. A rotor and its arm's own inertia about the joint are one added inertia. On strain wave gears (the SCARA's, efficiency 0.75) the losses grow with a heavier payload's torque and show as Coulomb friction on the joint that carries it.

**Links of an arm or a SCARA, and a payload that comes and goes.** On a machine built from a URDF chain the regressor also has per link the change of the rigid torques with its mass, first moment and inertia doubled (`link_mass_factor`) and with its first moment along x, y or z of its frame changed (`link_first_moment_x_kg_m`, ...), the link's other parameters kept; the torques are linear in each. Which of these a trace tells apart, the fit finds itself: it takes the payload's and the motors' values, then each link's, keeping a value only where no value's variance is then inflated by more than 100 (`identify::WEAK`) by the others'; every other one is folded into those before it and reported in what it combines (`fit-combined`), or as having no effect at all (`fit-no-effect`: a link's first moment along its own joint's axis). On the SCARA: arm 1's mass factor adds 0.3048 / 100² = 3.048e-5 kg m² to motor 1's inertia and nothing else; the quill's and the flange's enter the payload's with 1.5 / 3 and 1 / 3 (one mass on one axis). With arm 2 1.25 and the quill 1.5 times heavier than the config, the payload's value changes by + 0.445 ± 0.007, which those shares make 0.441. On the six-axis arm (gears rigid) link 2's mass factor is a value of its own: + 0.577 ± 0.013 for 1.2 times link 2 and 1.3 times link 3 (0.565 through the shares); with its gears elastic, as shipped, + 0.558 ± 0.025, the load put where each gear's twist holds it. With the shoulder held still it is folded, and named so. A payload picked or dropped during the trace is found in the torques and fitted before and after (`payload_step_s`): on the delta a pick at 3.5 s came out at 3.503 s, × −0.01 ± 0.01 before and × 0.99 ± 0.01 after; a pick at 2.5 s and a drop at 5.5 s in one trace at 2.489 and 5.502 s, × 0.006, 0.990, 0.007. On the fit per axis a step is the change of the payload's factor on each axis (`fit-axis-payload-step`). In the app's trace panel the links' rows carry the link's name, and the step its own row.

**Fit, stage 2: belt stiffness from a frequency sweep.**

```text
$ sim-cli sweep single-axis --from 50 --to 130 --count 30 --amplitude 1 --set belt.stiffness_ea_n=3.5e5 --out sweep.csv
$ sim-cli fit single-axis --sweep sweep.csv --amplitude 1
quantity,of,config,fitted,standard_error,units
resonance_hz,m,8.067307e1,7.222951e1,1.328e0,Hz
resonance_damping,m,9.815258e-2,1.021875e-1,,
Stiffness between motor and load: × 0.776 ± 0.033. Scale the belt stiffness by this factor. It holds only once the masses are right, so correct those first and sweep again.
```

The sweep file needs the columns `frequency_hz` and `gain_rad_s_per_nm` (motor torque to motor speed). `fit` runs the same sweep on the config, at the frequencies of the file, on motor `--sweep-motor N` (default 0) with `--amplitude NM` (default as for `sweep`), and compares where the dip is. Where the response has more than one dip (the T-gantry has four, near 21, 55, 84 and 205 Hz), the one lowest in frequency is compared, in both. The "measured" belt here has 0.776 times the config's stiffness (350 000 N of 451 250 N); the fit says 0.776 ± 0.033. A sweep whose dip jumps, because the gearbox's backlash opens and closes from one frequency to the next, is refused: try another amplitude.

**Fit, stage 2 without a sweep: belt stiffness from the moves.**

```text
$ sim-cli run single-axis --cycle --time 3 --out cycle.csv --set belt.stiffness_ea_n=3.5e5 --set effects.payload=false --set axis.x.max_acceleration_m_s2=20 --set axis.x.max_jerk_m_s3=1000
$ sim-cli fit single-axis --trace cycle.csv --stiffness --set effects.payload=false
quantity,of,config,fitted,standard_error,units
...
stiffness_factor,belt.stiffness_ea_n,1.000000e0,7.724137e-1,7.468e-3,
ringing_rms_nm,belt.stiffness_ea_n,,2.579872e-2,,
ringing_left_rms_nm,belt.stiffness_ea_n,,1.154222e-3,,
...
Stiffness between motor and load, from the moves: × 0.772 ± 0.007. ...
```

`--stiffness` replays the trace with the belts' stiffness (`belt.stiffness_ea_n`, or the key `--stiffness-key` names) times a factor and takes the factor whose motor torques ring as the trace's do: torques less their mean over ±10 ms, least squares over all motors and rows; nine replays from 0.25 to 4, then parabolas through seven replays twice (24 in all, about 1 s on the single axis). The replay has the config's loops, filters and friction, which damp the ringing as they do on the machine. The standard error comes from the curvature of the sum of squares and from how far the replays scatter about the parabola, or from the factor without each of ten stretches of the trace in turn, if that is more. A gearbox with backlash makes it large: ramps as steep as the machine allows help most (on the single axis 20 m/s² and 1000 m/s³). The rows `ringing_rms_nm` and `ringing_left_rms_nm` are the ringing in the trace and what the fitted replay leaves of it. A trace whose moves do not ring the belt enough is refused, exit code 2: `No stiffness from this trace: its moves do not ring the load on its springs enough against the noise ...`, where the standard error is above a tenth of the factor or the best factor lies at an end of 0.25 to 4. On the single axis with noise a move of 2 mm at 1 m/s³ and 0.2 m/s² is refused; two moves of 0.8 m at the config's limits give 0.708 ± 0.015 for 0.7.

What the fit can and cannot recover:

| Recovered | Not recovered, or not told apart |
| --- | --- |
| Moved mass per axis (rotors and pulleys counted as mass at the axis) | Load mass from rotor and pulley inertia |
| Viscous friction per axis | Guide friction from motor shaft friction |
| Coulomb friction per axis | The belt's damping from friction (the damping of the dip includes friction and the gearbox) |
| Constant force per axis (weight, incline, cable pull) | A rotor from its arm or link on a delta, SCARA or arm: one added inertia per motor |
| One factor on the stiffness between motor and load, from a sweep or from the moves of a trace (`--stiffness`) | Which spring between motor and load is off: the factor counts all of them |
| On a delta, SCARA or arm: the payload's mass as a factor, per motor added inertia, viscous and Coulomb friction and constant torque at the shaft | A factor on the arms' and platform's masses (it is one with the motors' inertias and constant torques); friction from gearbox losses |
| | Drive delays and filters: per motor with `sim-cli identify` (below), not per axis |
| | Backlash, tooth stiffness, frame and Z-axis stiffness |

**Recording quality.** Keep fit and check recordings separate. The measurement study rejects repeated motor
data and reports the absolute RMS and peak residual plus the mean signed residual (model minus measurement).
The 10 % criterion and twice the RMS as an allowance are engineering assumptions. They do not give a confidence
level. Linear motors use `force_rms_n`, `force_peak_n`, `following_error_rms_m` and `following_error_peak_m`
for replay limits. Each limit applies to motors of the corresponding type.
On mixed machines give at least one limit of each type. Inapplicable cells are empty in CSV and NaN in Python.
When the first fit drops a parameter, the table can show the cosine between its weighted response and the
most similar retained one. Near +1 or −1 the two responses are nearly proportional. This pairwise diagnostic
alone cannot identify all dependencies between three or more parameters.

**Judging the twin.** `replay --tolerance NAME=LIMIT,...` states how far the replay may be from the trace: the names are the columns of the replay table (`torque_rms_nm`, `torque_peak_nm`, `following_error_rms_rad`, `following_error_peak_rad`), and only the limits you give are judged. The table is then one row per motor and limit, `motor,quantity,value,limit,result`, with `ok` or `FAIL` and the exit code 1 on a `FAIL` (see the exit codes above); without the option the table is the one shown above. `fit --within N` judges the fit: two columns `apart` (the distance between the fitted value and the config's, in standard errors, the "Apart" of the dataset report) and `result` are added, a row more than N standard errors apart says `FAIL`, and a row without a standard error or without a config value (the ringing rows, the payload steps) says `not judged`. Exit code 1 where a row fails.

```text
$ sim-cli replay single-axis --trace measured.csv --set effects.payload=false --tolerance torque_rms_nm=0.005,torque_peak_nm=0.02
motor,quantity,value,limit,result
m,torque_rms_nm,2.284617e-2,5.000000e-3,FAIL
m,torque_peak_nm,1.009687e-1,2.000000e-2,FAIL
```

**Writing a fit back.** `fit ... --write FILE` writes the config (the file of `--config` with the `--set` values and parts of the command line, else the machine's default) to FILE with every fitted quantity that is exactly one key of it set to the fitted value, and `bounds.KEY = [value - K * error, value + K * error]` beside it, K from `--sigmas K` (2 by default: about 95 % of a normal error). A bound is pulled in where the machine would refuse it (a stiffness must stay above 0). Today that is the factor on the stiffness of `--stiffness` (value = the config's value times the factor, error likewise). The payload's factor of a joint fit (`payload_factor`) is not written: on a cycle that picks and places, the trace holds the payload part of the time and the factor is a share of that time as much as of the mass (the delta's cycle run with 4 kg against its 3 kg came out at 0.69 ± 0.27 times the config's). The other quantities are the trace's values of what several keys make up (the moved mass of an axis is carriage and payload and whatever else moves; a friction that the guide and the motor share), so no single key can take the difference without a guess of how it splits; each is listed on the error stream with that reason and not written. A key that a named part (`[parts]`) sets is not written either, because the part would overwrite it. Nothing is written where the fit failed or nothing can be written, and FILE is overwritten only where you name it (name the input config to update it in place). The comments of a written file are not kept, and its keys come in alphabetical order within their tables (the values are the same). `verdicts --bands` reads the written bounds like any others. Not for `fit --dataset`.

Limits for this task:

- **The gripper.** A trace does not say when a payload comes and goes, so a cycle trace is replayed with the payload as the config starts it. A cycle trace of a machine that grips, fitted against a config with the payload on, comes out wrong: the single axis's own default cycle, recorded for 3 s, fits as −0.83 kg. Record without payload, or switch it off as above.
- `start.pose` of the config has to be where the trace starts.
- An axis that the trace does not move in both directions is not fitted (`Axis x: not fitted. The trace has to move it in both directions.`). One direction cannot tell Coulomb friction from a constant force.
- A wrong friction shows as a few percent of wrong mass and the other way round, because of gearbox losses. Change the config and fit again.
- The stiffness factor holds only once the masses are right.
- A sweep with a small amplitude finds no dip when friction is on. A sweep at 0.05 N m gives `No stiffness fitted: the measured sweep or the config's own shows no dip with both flanks inside the swept range.` That is a failure like any other: `fit` ends with exit code 2, after writing what a trace gave. The sweep also has to contain the dip and both its flanks. Its frequencies have to be above zero.
- All of this was tested on traces the simulator made, with added noise. No trace of a real drive has been read.

**Vendor traces.** `replay`, `fit` and `identify` take `--map FILE` beside `--trace FILE`: a mapping that says which signals of an export of a SINAMICS (Startdrive), TwinCAT Scope or CODESYS trace, or of any CSV, are the position setpoint, position, speed, torque and torque setpoint, and how to convert their units (LU, increments, mm, 1/min, %, ‰) to rad, rad/s and N m at the motor shaft. Read are:

| Format | Export | What it rests on |
| --- | --- | --- |
| `sinamics` | Trace in Startdrive / TIA Portal, "Export measurement" as CSV | Siemens does not describe the layout of the CSV file; it is assumed. Its own format `.ttrecx` is not described and is not read. |
| `twincat` | TwinCAT 3 Scope View, export as CSV with the full header | The layout of real exports of Scope 3.4. `.svdx` is not described and is not read. |
| `codesys` | CODESYS trace as `.trace`, `.txt` or `.trace.csv` | Real exports of an environment built on CODESYS V3.5 SP20. |
| `csv` | any other table | |

Separators (comma, semicolon, tab) and a decimal comma are recognised, and so are units in `[..]` or `(..)` after the name, a line of units, header lines above the table, counters that wrap (`wrap`), and signals with a sample time or a time offset of their own (`time_offset_s`). A template with one block per format is in [datasets/template/map.toml](../datasets/template/map.toml).

**Identification without a config.**

```text
sim-cli identify --trace trace.csv --map map.toml --out report.csv --overlay compare.csv
```

fits one motor's drive train from its own trace: total inertia, viscous, Coulomb and (where the trace shows it) Stribeck friction, the LuGre presliding stiffness, a constant torque, and the lag and dead time from torque setpoint to torque and from position setpoint to position. With `--from HZ --to HZ` (a trace with a noise excitation), `--sweep FILE` or `--step-from S --step-to S --motor-inertia KGM2` (a torque step) also stiffness and damping between motor and load as a two-mass model. Every value with its standard error and 95 % interval, and how well each model reproduces the trace. Which test moves to record, at which sample rate, and how to read the result: [Measuring a drive train](measurement-procedure.md). Measured datasets are published in [datasets/](../datasets/README.md) and checked with `sim-cli check-dataset DIR`.

### How sure are the fitted values?

`fit` gives one best value with a standard error. `posterior` gives the range each value can have and which values the recording cannot tell apart. It replays the recording with many combinations from the ranges you name and keeps those that come close to it more often. In `datasets/isw-ball-screw-axis`:

```text
$ sim-cli posterior screw-axis --config machine.toml --trace s-profile-v300.csv --map map.toml --parameter slide.friction_coulomb_n=20:400 --parameter slide.friction_viscous_n_s_m=0:3000 --parameter mass.carriage_kg=300:600 --steps 120 --draws draws.csv
kind,name,prior_low,prior_high,config,low_5,median,high_95,learned,holds
parameter,slide.friction_coulomb_n,2e1,4e2,9.77e1,1.443542e2,1.783364e2,2.045803e2,0.829,
parameter,slide.friction_viscous_n_s_m,0e0,3e3,7.23e2,3.440326e2,4.644761e2,5.885424e2,0.914,
parameter,mass.carriage_kg,3e2,6e2,4e2,3.347838e2,3.582015e2,3.862674e2,0.805,
Rows of channel 1: 6219 / 71 independent ones
The recording tells these two mostly together, correlation of slide.friction_coulomb_n, slide.friction_viscous_n_s_m: -0.93
Independent draws, and moves taken: 117 (61 %)
```

- `low_5` to `high_95` holds the middle 90 % of what is left. `learned` near 0: the recording says nothing about that value.
- A strong correlation: only the combination is known. Do not take one median without the other, and record a motion that tells them apart, such as several speeds for Coulomb and viscous friction.
- `--predict N` runs the machine's cycle with N of the combinations. Each verdict then has a range of margins and the share of combinations that hold the limit (`holds`). `--draws FILE` writes the combinations.
- Few independent draws (far below 100) or few moves taken (far below 20 %): raise `--steps`.
- It costs `--walkers` times `--steps` replays: here 1920, about ten minutes on eight cores.

The ranges hold for the machine as the config models it. Where a law of the model does not fit, the values bend to make up for it: with medians from such a run three of this axis's recordings came out better and three worse (docs/validation.md). So check fitted values on a recording that took no part. Python: `ks.posterior`.

### How exact is my model?

`sim-cli measure my-machine --plan runs` writes two runs and a page of instructions: `fit`, slow and fast moves of each axis on its own, and
`check`, the same axes at other speeds. Drive both on the real machine, without a payload, and record position setpoint, position, speed and torque of each motor. Then

```bash
sim-cli measure my-machine --trace fit.csv --check check.csv --write matched.toml --report accuracy.pdf
```

matches friction and masses to the first recording and says how far the model's torques are off on the second, which it has not seen, before and
after. `--map` reads a drive's own export, as for `fit`. A constant pull on a motor, by a cable or a spring, is found and named with its size. Above 10 % of a recording's peak torque
the model fails, and where the check got worse nothing is written. The report ends with whether the cycle's torque reserve covers twice that error. How the axes act on
each other is only tried with a recording that moves them together: add your own cycle, driven empty, as another `--check`. In the app: tab
Commissioning; in Python `measuring_runs` and `measure`. [measurement-procedure.md](measurement-procedure.md) says how to measure well.

A recording cannot tell which of two masses that move together is wrong: the first takes the change, the others are named. Springs are not
matched; for resonances measure a frequency response. On a hexapod the evaluation takes many minutes. The method was tried on simulated recordings of machines
made heavier on purpose, without noise, and not yet on a real machine's.

### The real leg lengths and zero points

For deltas, hexapods and other machines whose accuracy hangs on their dimensions: `sim-cli calibrate delta-linear --plan 40 --out poses.csv` writes tool poses
to drive to. Measure each with a laser tracker or a measuring arm, fill in the measured columns, and

```bash
sim-cli calibrate delta-linear --poses poses.csv --write calibrated.toml --report calibration.pdf
```

gives each leg's own length, the joints' places and every motor's zero with their standard errors, and the position error before and after. A
fifth of the poses is kept out of the fit and only checked. The measuring device's own frame is found too; `--known-frame` says it is the machine's. Arms are measured in tool coordinates too. One bad
reading spoils every value: a pose far off the others is named. Where the poses kept out did not get better, nothing is written. A dimension the
poses cannot tell from another is named, not guessed. The config has one length for all legs and takes their mean; the single lengths and the zeros belong into your controller. **Add** a zero to the encoder's angle: true angle = encoder's angle + zero. A change smaller than its own standard error is named: it may be nothing but noise. Lengths and angles count by how well each was measured. Not found: skewed joints, deflection under load, and lengths from a URDF file (their zeros
are). In the app: tab Commissioning; in Python `calibration_poses` and `calibrate`, over MCP `calibrate_geometry`.

## See where torque and energy go

Six views take one effect apart instead of leaving it in the torque trace: where each motor's torque goes, where the energy of a cycle goes, what each guide's friction does, how warm windings, gearboxes and guides get, what each belt section carries, and what one effect changes when it is switched off. How each figure is computed is in the [model reference](model-reference.md#effect-views).

**Torque breakdown.** `--breakdown FILE` writes, per motor, the peak and the RMS over the analysed pass of the four parts of its torque, and of the torque itself:

```text
$ cargo run -q --release -p sim-cli -- analyze t-gantry --breakdown breakdown.csv
$ cat breakdown.csv
motor,part,peak_torque_nm,rms_torque_nm,torque_unit
a,inertia,3.944933e-1,9.184195e-2,N m
a,gravity,1.390654e-1,1.211371e-1,N m
a,friction,3.329708e-1,2.335440e-1,N m
a,rest,8.726200e-2,1.156734e-2,N m
a,torque,7.830811e-1,2.859826e-1,N m
b,...
```

- **inertia**: what accelerates every moved mass, and the rotors and pulleys turning with the load.
- **gravity**: what holds the load against its weight. On the T-gantry each motor holds (m_z + m_runs) g r / (2 i) = 0.139 N m, one up, one down, m_runs the 0.13 kg of the belt's vertical runs.
- **friction**: guides, motor shafts and brakes, gearbox losses, idlers, cable chain.
- **rest**: everything else, mostly the belt and gearbox: the load lagging behind the motors on the belt, ringing, backlash. Also ripple and cogging, tooth meshing, the process force and the end stops.

At every moment the four parts add up to the motor torque. Their peaks and RMS values do not: they come at different times. A rest that is large against the torque means the belt or the gearbox is doing a lot of the work; on the rigid model it is nearly zero.

**Energy budget.** `--budget FILE` writes where the energy drawn from the supply over the pass went, in joules and as a share of the supply:

```text
$ cargo run -q --release -p sim-cli -- analyze t-gantry --budget budget.csv
$ cat budget.csv
item,energy_j,share
supply,4.521755e2,1.000000
copper.a,1.063429e1,0.023518
copper.b,9.395859e0,0.020779
emf.a,2.740780e1,0.060613
emf.b,2.511804e1,0.055549
resistor,0.000000e0,0.000000
discharge,0.000000e0,0.000000
line_module,9.043509e0,0.020000
power.guide_x,5.243811e1,0.115969
power.guide_z,1.901667e1,0.042056
...
power.shaft_a,3.176587e1,0.070251
power.shaft_b,3.176582e1,0.070251
power.gearbox_a,1.177991e2,0.260516
power.gearbox_b,1.177917e2,0.260500
power.belt,1.947305e-3,0.000004
...
windings,-5.465294e-7,-0.000000
capacitors,-8.203424e-4,-0.000002
energy.kinetic,6.650769e-7,0.000000
energy.potential,1.280238e-6,0.000000
energy.elastic,-1.343740e-6,-0.000000
payload,-2.206481e-4,-0.000000
unaccounted,-6.332159e-5,-0.000000
```

| Item | What |
| --- | --- |
| `supply` | Energy from the supply. With `effects.dc_link` what the rectifier (or the line module) drew from the line into the DC link; without, what the drives drew less what they fed back |
| `copper.<motor>` | Copper loss in each winding |
| `emf.<motor>` | Only where `drive.back_emf_constant_v_s_rad` differs from the torque constant: the magnet and iron loss that follows from it, (kE − kt) · i · ω; on a stepper the detent, which its magnets give and take back |
| `resistor` | The braking resistor (with `effects.dc_link`) |
| `discharge` | With `effects.dc_link`: what the DC links of drives switched off lost through their bleeders (`ratings.dc_link_discharge_time_constant_s`), which the rectifier drew back; 0 while the drives are on |
| `mains` | With `effects.regenerative_supply`: what the line module fed back into the mains |
| `line_module` | With `effects.dc_link`: what the rectifier or line module lost of what it drew (2 % on the T-gantry), and with `effects.regenerative_supply` also of what it fed back |
| `power.<place>` | Each loss of the machine: guide friction per guide, idlers, cable chain, shaft friction and brake per motor, gearbox per motor, belt damping, frame and Z guide damping, end stops, and `power.other` for ripple, cogging, tooth meshing and the process force (these can give energy as well as take it) |
| `windings`, `capacitors` | What the windings' inductance and the DC link capacitors hold more at the end than at the start |
| `energy.kinetic`, `.potential`, `.elastic` | What the machine holds more at the end of the pass than at the start; near zero for a repeating cycle |
| `payload` | Energy that left with the payload put down, less what came with the one picked up |
| `obstacles` | With `effects.crash` and a moving obstacle: the work the moving obstacles pushed with, negative as they put it in |
| `crash` | With `effects.crash`: the work the obstacles' pushes took out of the machine (what their damping lost and their springs hold) |
| `unaccounted` | What the rows leave of the supply. Below 0.1 % of it on every config, the loss-free ones included. The electrical side alone (supply against copper, resistor, mains, line module, windings, capacitors and the work of the torques on the shafts) is checked to a millionth of the supply: the winding current is integrated together with the mechanics |

On the default T-gantry the gearboxes take half the supply, the guides a sixth, the motor shafts a seventh and the `emf` rows a ninth; windings and rectifier take a few percent each, the belt's damping almost nothing and the braking resistor nothing.

**Friction per guide and joint.** The app draws, per guide (and per joint of an arm, as a torque in N m over its angular speed in rad/s), the friction force of steady sliding over the speed (Coulomb level, viscous part and the Stribeck rise towards standstill) at the guide load of the moment, and the point where the guide is now. A point off the curve is a guide that is not sliding steadily: breaking away, reversing, or held. The command line has no such view; `sim-cli run` writes the same signals (`axis.<id>.friction_speed`, `_coulomb`, `_viscous`, `_stiction`, `_load_scale`).

The torque parts, the loss powers and the energy parts are signals too, so `sim-cli run` writes them, the scopes of the app can show them and a PLC can read them.

**Temperatures.** The app draws the temperature rise of each motor winding over the scopes' window and, with the effect "Gearbox and guide heating" (`effects.part_heating`, off by default) on, of each gearbox and guide. Each of these warms with its own loss (`power.gearbox_*`, `power.guide_*`) through a thermal resistance, with a time constant and up to a rated rise, all three in `[thermal]` of the config. The table gives each one's rise now, where it settles when the analysed cycle repeats for long (for a part: thermal resistance times its mean loss), its rated rise and the share of the rating where it settles, marked "(above the rating)" over 100 %. The share is that of the settled rise, because the rise now is a few percent of it for many minutes; the checks `gearbox-thermal` and `guide-thermal` judge the same settled rise. On a direct drive (EXCT-30: gearbox ratio 1) there is no gearbox to warm; its `power.gearbox_*` is the coupling's damping and is labelled so. In the 3D view the motor housings, gearboxes, the carriage and (T-gantry) the Z axis take the colour of their rise against their rated rise: blue cold, yellow at half, red at the rating, magenta above it; the view draws this scale. With the default time constants of 20 to 40 minutes, a minute of the scopes shows a slow climb; to watch a part settle, shorten its time constant. With the effect "Temperatures act on friction, gearbox losses and belt stiffness" (`effects.thermal_feedback`, off by default) the parts warm the same way and feed back: a guide's viscous friction follows the viscosity of its lubricant (0.28 of it at 30 K above 20 °C), a gearbox loses less as its oil thins (a 95 % gearbox has 96.8 % at 30 K, with half its loss taken as viscous), and the belt's stiffness follows the ambient temperature, a little. The values are in `[thermal_feedback]`: the ambient temperature, the reference temperature the config's friction and efficiency hold at, the lubricant's viscosity slope, the viscous share of the gearbox's loss and the belt's loss of stiffness per kelvin. It replaces `effects.temperature`, whose two hand-set factors are not used while it is on. Over one cycle of seconds the parts barely warm with the default time constants of 20 to 40 minutes, so the cycle's figures move only where the ambient differs from the reference; to see a part settle where its loss and its heat flow balance, shorten its time constant. The command line writes the rises with `run` (signals `motor.<id>.winding_temperature`, `temperature.<part>`).

**Belt teeth and spans.** With `effects.belt_tooth_jump` (off by default) the belt's teeth climb out of a motor pulley's grooves when the pull there exceeds what the slack side's tension holds them in with (`belt.tooth_jump_factor` times the teeth in mesh times pitch over radius, times the slack side's tension: where both sides share the pull evenly, about 1.5 times the pretension with the defaults), and the belt slides one tooth on, or back. The signals `pulley.<motor>.tooth_jumps` count the jumps and `pulley.<motor>.tooth_slip` is how far the belt has slipped over the pulley; `power.tooth_jump` is what the jumps take, in the energy budget. Any jump in the cycle fails `belt-tooth-jump`. With `effects.belt_span_vibration` (off by default) each free span of the belt has its first sideways frequency, sqrt(tension / mass per metre) / (2 · length), as a signal `belt.span.<i>.frequency`, and `belt.span_detuning` says how far the closest of them is from what the drive excites: the tooth mesh (belt speed over pitch) and the motors' ripple and cogging. `belt-span-resonance` fails where a span runs within `ratings.belt_span_resonance_band` (10 %) of an excitation while the axes move at a steady speed. Only the frequencies are computed, not how far a span swings.

**Belt sections.** Per section the tension (the pretension dashed) and the stretch in mm over the scopes' window, and a table of both now with the tension allowed (`ratings.belt_max_tension_n`) and the share of it. The rating is not drawn: at five times the pretension it would flatten the lines. The stretch is the section's length less its unstretched belt, so a section at pretension is stretched too (0.18 mm on 0.3 m at 300 N and EA = 5·10⁵ N). The 3D view colours each section by the same tension: the belt's own dark grey at pretension, towards red above it (red at twice the pretension), towards blue below it (blue when slack); the view draws this scale with its numbers. `sim-cli run` writes the signals `belt.<i>.tension` and `belt.<i>.stretch`.

A comparison uses the on run's clock within the common time interval. The off run is interpolated linearly.
The CLI reports the sample counts and time span on standard error. Invalid clocks, no overlap or a drive trip
cannot yield a successful cycle comparison.

**An effect on and off.** `compare --effect NAME` runs the analysed pass of the cycle twice, with `effects.NAME` on and off, whatever the config has it at, and writes the chosen signals side by side, once per millisecond; `--differences FILE` writes the peak and the RMS of on less off per signal:

```text
$ cargo run -q --release -p sim-cli -- compare t-gantry --effect guide_friction --signal motor.a.torque --signal motor.b.torque --out compare.csv --differences diff.csv
$ head -3 compare.csv
time[s],motor.a.torque.on[N m],motor.a.torque.off[N m],motor.b.torque.on[N m],motor.b.torque.off[N m]
0,4.338834790e-2,8.700283961e-2,-1.393724446e-1,-1.123783171e-1
0.001,4.325381729e-2,8.703229087e-2,-1.393194156e-1,-1.122197710e-1
$ cat diff.csv
signal,unit,peak_difference,rms_difference
motor.a.torque,N m,1.055117e-1,4.672877e-2
motor.b.torque,N m,1.003155e-1,4.625140e-2
```

Without `--signal` every signal is written. In the app, the part "Effect on and off" of the effect views picks the effect and one quantity of the scopes (torque, speed, following error, ...), runs the comparison in the background on the config as it is, and overlays both runs: on solid, off dashed in the same colour, one colour per axis or motor, with a table of the difference. An effect that changes the cycle's timing (corner blending, input shaping) is compared only over the time both passes have.

## Inject faults and wear

A part can fail, wear or drift while the simulation runs: a guide that loses its lubrication, a belt that parts, a motor that loses magnet flux, an encoder that sticks, a mains that sags, a payload that is heavier than the controller thinks. The controller is not told (unless `fault_options.controller_knows`), so the run shows what the machine does and what the drives' monitoring makes of it.

```text
$ sim-cli faults single-axis
part	kind	result
motor.m	magnet_loss	ok
motor.m	current_limit	ok
...
cooling	fouling	error-fault-needs-effect: effects.part_heating
```

In the app the Parameters tab has a Faults section: each fault of the config with its severity, start and ramp, Remove, and a choice of part and kind to add; a fault the machine cannot take is refused with the reason and the config stays as it was.

`faults MACHINE` lists every part and kind the machine takes (with the `--set` or `--config` of the run); `ok` where this config takes it, else the reason: an effect to switch on, a config value the machine lacks, or a failure the machine has no model for (`error-fault-not-modelled`: a second broken rod on the four-arm delta).

**Broken parts.** `link.<n>` of the arms (six-axis, SCARA, palletiser, arm on track) takes `bent`, `crack` and `link_break`, the palletiser's `bar.2` `bar_break`, the deltas' `rod.<n>` `rod_break` (D3, D4, linear, H4), the D3's and D4's `arm.<motor>` `arm_break`, and a cable robot's `cable.<n>` `anchor_shift` and `spooling`. A break comes from severity 0.5 up and does not heal by itself (injected into a running simulation, severity 0 makes the machine whole again, but not a rod that has fallen while the platform is still loose from another break); what comes off falls freely to the floor (the bottom of the working range) and is drawn. On its way it hits obstacles and the other parts of the machine, slides off them or comes to lie on them; the machine does not feel its push, and no collision check sees it. The drives go on, as the controller does not know: whether one trips is up to its monitoring (`effects.drive_monitoring`), and as shipped it mostly does not. A drive watches its own motor, and with a rod or a link gone the motor still follows, often with less load: its following error stays below 0.1 rad on the arms and mostly below 0.8 rad on the deltas, the window is 1 rad. The torque band (`drive.torque_band`, off by default) sees more: at 0.3 it trips on the linear delta 0.01 s and on the D3 0.35 s after a break at 0.3 s, at 0.1 on the six-axis arm and the palletiser within 0.02 s, each quiet on the healthy cycle; the SCARA's lost link and a lost rod of the D4 or the H4 it does not find. `fault_options.controller_knows` is refused with a break: there is no plan for a machine that no longer reaches its poses.

```
$ sim-cli run delta-d3 --cycle --time 1 --fault rod.1:rod_break:1:0.3 --out trace.csv
$ sim-cli run palletiser --cycle --time 2 --fault link.3:link_break:1:0.5 --out trace.csv
```

```text
$ sim-cli run single-axis --cycle --time 1.5 --set effects.drive_monitoring=true --fault guide:friction:1:0.5 --out trace.csv
Fault: configured (part kind, severity now from start) guide friction, 1.00 from 0.5000 s
Fault: no drive monitor tripped on it
```

`--fault PART:KIND[:SEVERITY[:START_S]]` (severity 1 and start 0 where left out; it may repeat) injects the fault. It is an entry of the config's `[[fault]]` list: faults of one part and kind there and those of `[maintenance]` all act together (two friction faults multiply), whatever their order. The report names, per fault, the monitor that caught it and how long after the start, or says none did. A fault the machine cannot take stops the run with the reason and changes nothing. The severity is 0 (healthy) to 1 (as bad as the kind goes) and the law that turns it into a change of the part is in [`faults.toml`](../crates/sim-components/faults.toml) and `wear.toml`, replaced per config by `[fault_law.NAME]`; the shipped laws are estimates, see [what is not validated](validation.md#what-is-not-validated).

**What tells a fault.** `sim-cli diagnose MACHINE --fault ...` runs two passes of the cycle with the faults and without them and names the signal that differs most (each motor's torque, current, speed and following error, each axis's position; the RMS of the difference over the healthy signal's range), and where in it to look: a pattern in a motor's load that comes back so many times per revolution, with its frequency at the run's top speed, or a stretch of the travel where the load differs every time the axis passes. Where the fault has a geometry of its own (a bearing's ball pass, a dent's place) the last lines give what it predicts, to compare. That geometry is an example (`[fault_law]`: a 6205 bearing, a planetary stage with an 18-tooth sun), not the part in your machine: enter yours before you compare it with a measured spectrum. In the app the button Diagnose in the Faults section does the same, in Python `diagnose`, over MCP `diagnose_faults`; `--report FILE.pdf` (or .html) writes it as a report. No recording of a real machine is read: for that there are `replay` and `identify`.

```text
$ sim-cli diagnose single-axis --fault bearing:inner_race
Shows it best (difference as a share of the healthy signal's range): motor.m.following_error (RMS: healthy 3.6219e-3 rad, faulty 4.7213e-3 rad, difference 3.0808e-3 rad; 14.7 %)
Look at this motor's load for a pattern that comes back per revolution (order, frequency at the run's top speed, its height at the motor's shaft, its share of what the speed and the acceleration do not explain): 5.42 × m (216.7 Hz), 1.801e-1 N m, 83 %
The geometry in [fault_law] gives this order or a multiple of it (by default an example, not this machine's part: a 6205 bearing, a planetary stage with an 18-tooth sun; enter your own): 5.415 × m (216.7 Hz)
Next: motor.m.current (RMS: healthy 3.7515e-1 A, faulty 4.3815e-1 A, difference 7.8114e-2 A; 5.7 %)
Next: motor.m.torque (RMS: healthy 3.9958e-1 N m, faulty 4.6638e-1 N m, difference 8.2945e-2 N m; 5.7 %)
```

If neither a pattern nor a place stands out it says so: a change of level (more friction, a weaker motor) has none, a load that changes in some other way is called not clear, and one below what a drive reads its current to too small. A motor that turns only a revolution or two in the cycle (a delta's arms) seldom shows a pattern; a longer or steady move shows it better. Two axes that move together cannot be told apart by place, and a fault whose tooth comes round once in the whole travel looks like a place. It compares a simulation with itself; on a real machine the healthy run is a measurement taken when it was new.

**Recordings to teach a detection.** `sim-cli faults MACHINE --dataset FOLDER` writes labelled recordings, to train and to test a program that recognises faults. `--samples N` machines (10) are drawn from the config's `[bounds]`; each runs its cycle healthy and again with each fault of `--fault`, or without one with every fault the config takes, at each share of its severity in `--severities 0.5,1`. `--onset` lets the fault begin somewhere within the recording, `--time` and `--sample-s` set its length (two passes of the cycle) and the distance of its samples (1 ms), `--seed` draws other machines.

```text
$ sim-cli faults single-axis --set effects.sensor_noise=true --set effects.drive_monitoring=true \
      --samples 4 --severities 0.5,1 --dataset recordings
Recordings: 852
Kinds of fault this config does not take (the reasons are in dataset.toml): 81
Recordings a drawn machine refused (the reasons are in runs.csv): 8
Recordings whose fault no reading shows (difference below 0.001 in runs.csv); no detection can learn them: 175
```

The folder has `runs/00000.csv` and on, a recording each: the time, per motor what its drive reads (angle setpoint and the encoder's angle, speed setpoint and speed, torque setpoint, the current sensors' current, voltage, DC link voltage), and last the label, `fault.severity`, which is 0 until the fault begins. `runs.csv` has a line per recording: the machine it is of (`draw`), the fault's part, kind, severity and start, what tripped the drives and when, how far the readings are from the healthy run of the same machine (`difference`, over the healthy signal's range, and in which signal), and every value the machine was drawn with. `dataset.toml` says what it was made with, the columns, and the faults left out with the reason. That run takes 22 s and 260 MB. Python has it as `ks.fault_dataset`; the app and the MCP server do not have it.

What to mind: the recordings of one `draw` are the same machine, so split into training and test by `draw`, never by recording, or a detector is praised for knowing the machine. Switch `effects.sensor_noise` on, without it a detector learns from digits no drive has. Look at `difference` first: a brake that no longer closes does not show in a cycle that never closes it. The laws that turn a severity into a change are examples as long as `[fault_law]` holds none of your own. `crates/sim-py/examples/fault_detection.py` is a worked example ([Python module](python.md#datasets-of-faults)).

**Faults at one place.** A dent in the rail, dirt, a broken belt cord, a rack tooth: `--set 'fault=[{part="guide", kind="dent", position_m=0.3}]'` says where along the axis; without `position_m` it is the middle of the travel. `belt:bald_spot` (a stretch without teeth, which slips only on the pulley) and `belt:tracking_off` (a belt that runs off to its flange) take it too.

**Belts, guides and screws that are not true.** `belt:flange_rub`, `belt:contaminated`, `idler:runout` and `screw:bent` show in the motor's torque or in the carriage's place, a bent screw only near its critical speed. `guide:play` and `guide:rail_bowed` show across the travel, on the axes the guide carries; a machine with one linear axis refuses them. `gearbox:ratcheting` lets a strain wave gear jump whole teeth under too much torque.

**Motors, drives and the supply.** `motor.m:turn_short`, `motor.m:transistor_open`, `motor.m:hall_stuck`, `motor.m:current_offset` and, on an induction motor, `motor.m:rotor_bar_broken` make the torque swing with the motor's electrical angle; `sim-cli diagnose` names the order the pole pairs give. `motor.m:ground_short` switches the drives off at once. `motor.m:drive_fan_stopped` takes minutes to show. `brake:engages_late` lets a vertical axis fall before it holds. `supply:phase_loss`, `supply:mains_high`, `supply:regen_failed`, `dc_link:resistor_undersized` and `dc_link:resistor_fouled` need the DC link simulated (`effects.dc_link`); a fault that lacks its effect names it.

**Sensors, switches and the control's clock.** `load_encoder:dirt` puts the axis off beyond the dirty place. `reference_switch.x:moved` puts it off everywhere, from the next homing on (the start, or an enable); with `reference_switch.x:lost` the drives stay off. `limit_switch.x:lost` lets an axis run on, and needs the switches in the config (`limit_switch.overtravel_m`). `motor.m:temperature_sensor_low` needs a trip to miss (`drive.motor_temperature_trip_rise_k`). `fieldbus:plc_slow`, `fieldbus:clock_drift` and `motor.m:sync_lost` make the setpoints late. On the winder `dancer:sensor_drift` moves the dancer off its middle.

**Loose parts.** `pulley:slip`, `pinion:slip`, `coupling:slip` and `gearbox:teeth_stripped` pass a limited torque and slide above it; `clamp:slip` lets the belt out at the carriage, `clamp:plate_loose` lets its plate slide between its screws, `web:slip` floats the web over the winder's roller. `pulley:bore_wear`, `screw:nut_loose`, `screw:bearing_play` and `joint:pin_wear` are play. What has slipped stays slipped: the motor's encoder does not see it, so the tool ends beside its target until the axis is homed again (`load_encoder` sees it). The heat of the sliding is the energy budget's row `fault`. `--fault pulley.a:slip:0.5` loosens one drive only. The values at severity 1 are estimates in [the config reference](config-reference.md#fault-fault_options-and-fault_law).

**Base, frame and floor.** `base:not_level`, `frame:warmed` and, with `effects.base_compliance`, `floor:vibrates` work on every machine. The drives do not see the first two: the tool is off in the room, or the motors hold a slope. `stop:moved` shows only where an axis reaches its stop, `hose:stiff` and `hose:snagged` in the torque of an arm's joint.

**Arms, deltas and cable robots.** `link.2:bearing_play`, `joint:bolts_loose`, `link.2:tube_filled` and `link.2:yields` (a crash bends the link, and it stays bent) are an arm's. A delta takes `arm.<motor>:length_error` and, per rod, `rod.1:bent`, `rod.1:joint_worn`, `rod.1:joint_seized`, `rod.1:springs_weak` and `rod.1:joint_released`; a cable robot `cable.<winch>:slack`, `stretched`, `frayed`, `pulley_detached` and `caught`. `sim-cli faults MACHINE` lists the names your machine has.

**Grippers and what they hold.** `gripper:cup_leaks`, `gripper:supply_low`, `gripper:jaws_worn` and `gripper:spring_weak` need the gripper's values in `[gripper]`; a part that asks for more than is left falls. `payload:slips` lets a part slide that stands on its tool (`payload.product.support = "stands"`); the signal `fault.part_slid` says how far. `payload:stuck` keeps it in the gripper. `valve.<cylinder>:stuck` holds a pneumatic valve where it is.

**Wear of the whole machine.** `maintenance.level` (0 well kept, 1 neglected) or `maintenance.hours` (the age; 20 000 h is a life) puts every kind of wear the machine has values for at that severity at once. A neglected machine draws more energy for the same cycle and ends up further from its setpoints.

**Into a running simulation.** From Python `sim.inject_fault(part, kind, severity)` (the fault begins now; a refused one raises with the reason and changes nothing), `ks.faults(config)` lists the table and `ks.fault_run(config, ...)` returns the report; the MCP server has `list_faults`, `inject_fault` (an entry of the session's config list, as `--fault`: it layers, so a repeat compounds and severity 0 does not clear), `clear_faults` and `run_with_faults`. A PLC writes `PART:KIND[:SEVERITY[:START_S]]` to the OPC UA node `command.fault` (a refusal is in `status.refused`); an FMU has the string input `command.fault` (its START_S on the importer's clock; one before the experiment's start counts as that start). A fault injected so (Python, OPC UA, FMU) replaces the injected fault of its part and kind that started before it, from its start, so the same fault again does not compound and severity 0 clears it (one injected to start earlier does not cancel one still to come); the faults of the config and of `[maintenance]` stay and act together with it (`fault[].injected` in the [config reference](config-reference.md#fault-fault_options-and-fault_law)).

All keys: [`[[fault]]`, `[fault_options]` and `[fault_law]`](config-reference.md#fault-fault_options-and-fault_law); the models and their checks: [Fault injection](model-reference.md#fault-injection).

## Record raw signals, switch the drives off

```text
$ sim-cli run single-axis --cycle --time 2.5 --out trace.csv
```

Writes every signal as CSV, one column per signal with its unit in the header (`axis.x.position[m]`, `motor.m.torque[N m]`, ...).

| Option | Effect |
| --- | --- |
| `--move a,b` | A point-to-point move to this pose, all axes synchronised |
| `--cycle` | Run the configured cycle |
| `--trajectory FILE`, `--path FILE [--time-optimal]` | See [Run a path](#run-a-path-and-read-path-error) |
| none of these | The machine stands at its start pose |
| `--time SECONDS` | Simulated time. Default 2 |
| `--every STEPS` | Write every N-th base step (a whole number from 1). Default 16, which is one row per millisecond |
| `--disable-at SECONDS` | Switch the drives off at that time |
| `--stop-at SECONDS [--stop-category 0\|1\|2]` | Stop the machine at that time in that stop category (0 without it; see [emergency stop](#how-far-does-it-travel-after-an-emergency-stop)) |

The signals:

| Signal | Unit | Meaning |
| --- | --- | --- |
| `time` | s | Simulated time |
| `payload` | 0 to 1 | The share of the payload the machine carries: 1 attached, 0 not, rising over the gripper's close time and falling over its open time with `effects.gripper_time` (the controller's share: the crane and the joint arm take the load as a step when the gripper is done) |
| `axis.<id>.position`, `.velocity` | m, m/s | Tool position and speed (on the T-gantry in X: of the tool tip over the floor, which is the carriage on the beam plus `frame.deflection` plus `axis.x.tool_deflection`) |
| `axis.<id>.position_setpoint`, `.velocity_setpoint`, `.acceleration_setpoint` | m, m/s, m/s² | The controller's setpoints, after input shaping and before the fieldbus delay, as the last profile cycle set them |
| `setpoint_age` | s | How long ago, at the sample, the profile cycle set those setpoints (0 to one cycle): the plan now is position + (velocity + acceleration · age / 2) · age, what the [tool position error](model-reference.md#tool-position-error) is measured against |
| `axis.<id>.following_error` | m | Motor following errors transformed to the tool axes |
| `motor.<id>.angle`, `.speed` | rad, rad/s | Motor shaft, before the gearbox |
| `motor.<id>.torque`, `.torque_command` | N m | Torque from the winding current, and the velocity loop's setpoint for it after the torque limit |
| `motor.<id>.current`, `.voltage`, `.electrical_power` | A, V, W | Winding |
| `motor.<id>.winding_temperature` | K | Temperature rise of the winding |
| `motor.<id>.dc_link_voltage`, `.braking_resistor_power` | V, W | DC link. With `effects.shared_dc_link` the same for every motor |
| `motor.<id>.speed_command`, `.following_error`, `.angle_setpoint` | rad/s, rad, rad | Position loop; the setpoint is the one the loop compared with (fine interpolation, balancing) |
| `motor.<id>.torque_feedforward`, `.torque_feedback`, `.speed_from_position` | N m, N m, rad/s | The velocity loop's output in its two parts, feedforward (rigid or inertia model, friction) and PI controller, and the position loop's share of the speed command (Kv times the following error) |
| `gearbox.<motor id>.output_torque` | N m | Torque at the gearbox output, on the pulley. What the checks `pulley-torque`, `gearbox-peak` and `gearbox-continuous` judge |
| `belt.<n>.tension` | N | Tension of belt section n |
| `axis.<id>.belt_stretch` | m | Tool position minus what the pulley angles say |
| `axis.<id>.friction` | N | Guide friction force |
| `belt.slack_time` | s | Seconds any belt section has spent without tension, counted up |
| `pulley.<id>.radial_load` | N | Pull of the belt on the pulley shaft |
| `axis.<id>.guide_load` | N | Load on the guide |
| `frame.deflection` | m | Frame deflection in X (T-gantry) |
| `axis.x.tool_deflection` | m | Tool tip against the carriage in X (T-gantry) |

**Drives off.** With `--disable-at` the drives give no torque from that time. The motor holding brakes engage (`effects.holding_brake`, on both machines, in the elastic and in the rigid model):

```text
$ sim-cli run t-gantry --move 0.5,0.2 --time 1.5 --disable-at 0.5 --out disable.csv
```

In that run the Z axis is at 0.2275 m at 0.498 s, moving, and rests at 0.2245 m at 1.498 s: a brake that engages at speed slips with its torque (`motor.brake_torque_nm`) and no more until the axis stands. With `--set effects.holding_brake=false` it sinks on at about 0.2 m/s and is at 0.0036 m at 1.498 s, just above the lower end of its travel. A move or cycle under way is dropped, not resumed. While the drives are off their windings cool (with `effects.winding_heating`, by the factor e every `motor.thermal_time_constant_s`), and a DC link above the bus level, after a trip, discharges through its bleeder with `ratings.dc_link_discharge_time_constant_s` (130 s, an estimate) down to the bus level.

## Connect a PLC over OPC UA

```sh
cargo run --release -p sim-opcua -- t-gantry --port 4840 --lang en
```

This prints `OPC UA server listening at opc.tcp://127.0.0.1:4840/` and the folder of its certificates (`Certificates in ...\pki: ...`), and runs the machine in real time until stopped. The machine name (or `--machine-file`), `--config`, `--set` and `--trajectory` as `sim-cli` reads them, `--port` (default 4840), `--lang`, `--host` (default 127.0.0.1), `--cycle-ms` (default 10) and the security options `--pki`, `--trust-all`, `--user`, `--user-cert` and `--renew-certificate` are the only arguments. A machine the simulator does not have, a config, port, language, address or cycle it cannot read and any other word are refused with a message and exit code 2. PLCopen function blocks per axis, the real-time pacing and its measurement, TwinCAT and CODESYS examples and the soak test are in [PLC virtual commissioning](plc.md).

| Property | Value |
| --- | --- |
| Endpoint | `opc.tcp://127.0.0.1:PORT/` |
| Security | None, and Basic256Sha256, Aes128_Sha256_RsaOaep and Aes256_Sha256_RsaPss with Sign and with SignAndEncrypt; anonymous unless `--user` or `--user-cert` (see [Security](plc.md#security)) |
| Namespace | `urn:kinematics-simulation` |
| Node ids | Strings in that namespace, as in the table below |
| Update rate | Every signal is published once per tick of the simulation loop: 100 times a second at the default `--cycle-ms 10` |

| Node | Type | Access | Meaning |
| --- | --- | --- | --- |
| `signal.<signal id>` | Double | read | Every signal of the [signal table](#record-raw-signals-switch-the-drives-off), e.g. `signal.axis.x.position`, `signal.motor.a.torque` |
| `command.target.<axis id>` | Double | write | Target of the next point-to-point move, e.g. `command.target.x`. Reads the planned position until it is written |
| `command.move` | Boolean | write | `true` starts the move to the targets |
| `command.setpoint.<axis id>` | Double | write | Streamed position setpoint. The simulator interpolates towards it over `profile.setpoint_interval_s`. Reads the setpoint the controller follows |
| `command.cycle` | Boolean | write | `true` starts the cycle, `false` stops it after the segment under way |
| `command.disable` | Boolean | write | `true` switches the drives off; brakes engage |
| `command.enable` | Boolean | write | `true` switches the drives on again |
| `command.stop_category` | Int32 | write | 0, 1 or 2 stops the machine in that stop category (see [emergency stop](#how-far-does-it-travel-after-an-emergency-stop)); reads −1 until written |
| `command.path` | String | write | A path in the text of a path file (see [Run a path](#run-a-path-and-read-path-error)), one piece per line. Reads back what was written |
| `command.fault` | String | write | A fault to inject from now on as `PART:KIND` or `PART:KIND:SEVERITY` (the parts and kinds are those of `sim-cli faults`). One the machine cannot take (an effect off, a value missing, a failure that is not modelled) is shown in `status.refused` and changes nothing. The same text again is not a second fault. An injected fault replaces the injected fault of the same part and kind that started before it, from its start (severity 0 clears it); the config's own faults stay. `:START_S` as a fourth word sets the start (s of the simulation's clock). |
| `command.path_time_optimal` | Boolean | write | `true` plans the path as fast as the motors allow (as `--time-optimal`), `false` within the axis limits (the default) |
| `command.run_path` | Boolean | write | `true` plans `command.path` from where the machine stands and runs it |
| `status.busy` | Boolean | read | A move, a path or the cycle is under way, or a path is being planned |
| `status.planning`, `status.behind` | Boolean | read | A path is being planned beside the loop; the loop cannot keep up with real time ([what a client sees then](plc.md#when-the-loop-falls-behind-or-stops)) |
| `status.refused` | String | read | Key of the last refused command, or empty |
| `status.cycle_s`, `status.cycle_period_s`, `status.jitter_max_s`, `status.jitter_rms_s`, `status.overruns`, `status.cycles`, `status.realtime_factor`, `status.steps`, `status.client_*`, `command.reset_pacing` | | read (reset: write) | The real-time pacing and the clients' read and write intervals, as [PLC virtual commissioning](plc.md) describes them |

How commands behave:

- The servo loops stay inside the simulator. The PLC sends targets or position setpoints, not torque.
- Numbers may be written as Double, Float, SByte, Byte, Int16, UInt16, Int32, UInt32, Int64 or UInt64 (64-bit integers up to 2^53). Anything else is answered with `BadTypeMismatch`.
- Setpoints of several axes written within the same 10 ms are taken together as one setpoint.
- An axis that is not written stays where it is. `command.target.<axis id>` reads the planned position until it is written, and again once the move it was written for has been commanded. `command.setpoint.<axis id>` reads the setpoint the controller follows, which is the planned position whenever no setpoint is on its way. So after a move or a cycle, a write to one axis does not send the others back to where they were before.
- A path is written first and then started: write `command.path` (and `command.path_time_optimal`) together with `command.run_path`, or before it. Written together, `command.path` and `command.path_time_optimal` count in whichever order they come in the write: the path run is the one written last. The commands of one write are carried out in the order written, and the path is planned when its turn comes, from where the machine stands then (after a `command.enable` written before it, for example), exactly as `sim-cli run --path` plans it, and runs in real time.
- `status.refused` holds a key such as `error-busy`, `error-target-out-of-range`, `error-setpoint-too-far` or `error-disabled`. For a path: `opcua-error-path-line` (a line that cannot be read), `error-path` (e.g. an arc on a machine with one axis), `error-path-first-arc`, `error-path-range` (outside the stroke), `error-path-long` (more than ten million poses), `error-path-torque`, `error-cycle-limits`, `error-path-tension`, `error-path-guide`, `error-path-rating`, `error-path-singular`, `error-path-collision` and `error-path-self-collision` (time-optimal only), `error-busy`, `error-disabled`. It stays until a command of the same kind (move, path, setpoint, cycle start, stop, disable, enable) is accepted. Accepted commands of another kind, such as a stream of setpoints, leave it.
- A streamed setpoint is refused while a move or the cycle runs.
- A setpoint further from the last one (or, with none on its way, from where the axis stands) than the axis travels at its speed limit in one `profile.setpoint_interval_s` (8 mm for the T-gantry's X axis) is refused with `error-setpoint-too-far` and not carried out. A PLC that has fallen further behind catches up with a move. A stream of one setpoint per interval is followed at its own speed, up to the speed limit; a setpoint that comes early finds the axis short of the last one and is followed that much faster.
- If the host cannot keep up with real time, the simulation falls behind instead of piling up work.

Limits for this task:

- **Not tested against a real PLC.** The client in the tests is written with the same library as the server. Interoperability with Siemens, Beckhoff or CODESYS clients, their data types, security settings and cycle jitter are untested.
- The server binds to one address (127.0.0.1 unless `--host` names another) and serves the config it was started with (`--config`, `--set`); the config cannot be changed while it runs.
- One user name (`--user`) or user certificates (`--user-cert`), no user accounts beyond those; no methods.
- Paths: `status.refused` names the key, not the line that could not be read. Poses at times run only from `--trajectory` at the start; there is no node for them. A path is planned beside the running simulation (`status.planning`): until it runs, the machine stands and counts as busy, for a long time-optimal path up to minutes.
- The server writes its keys into a folder `pki` in the working directory, or the one `--pki` names.

## Use the model in Simulink / Modelica via FMI

```sh
cargo build --release -p sim-fmi                                   # the FMU's binary, target/release/sim_fmi.dll
sim-cli fmu t-gantry --config crates/machine-t-gantry/exct-30.toml --out exct30.fmu
```

`fmu` writes the machine with its config (the default, or `--config`, `--motor`, `--supply`, `--gearbox` and `--set` as for every command) as an FMI 2.0 Co-Simulation FMU. The FMU runs the same simulation as `sim-cli run`: drives, controller, every switched-on effect. Import it in Simulink (FMU block), OpenModelica (`File > Import > FMU`, or `importFMU`), Dymola (`File > Import > FMU`) or any other FMI 2.0 tool; a controller or PLC model there sends the position setpoints and reads back the signals. FMI 2.0 is the default because every one of those tools imports 2.0 Co-Simulation; `--fmi 3` writes an FMI 3.0 Co-Simulation FMU instead, with the same variables and the binaries under `binaries/<architecture>-<system>` (for example `binaries/x86_64-windows`). The app's button FMU… (tab Config file) writes the same FMU, in the background, and the Asset Administration Shell with it. [FMI export](fmi.md) describes both versions, the FMU state, the derivatives, why there is no Model Exchange, how the FMUs were validated and how to import them.

What is in the FMU:

| File | Content |
| --- | --- |
| `modelDescription.xml` | The variables below, generated from the machine's signal list and config, with units and descriptions in the language of `--lang` |
| `resources/config.toml` | The config as given on the command line, catalogue parts filled in |
| `resources/model.txt` | Machine id and language |
| `binaries/win64/sim_fmi.dll` | The simulator. One binary for every machine; the resources say which machine it runs |

By default `fmu` takes the binary built next to `sim-cli` (`target/release/sim_fmi.dll`, on Linux `libsim_fmi.so`); without it, it stops and says how to build it. `--binary FILE` names it instead and may repeat: a `.dll` goes to `binaries/win64`, a `.so` to `binaries/linux64`, a `.dylib` to `binaries/darwin64` (the extension in any case: `SIM_FMI.DLL` is stored as `sim_fmi.dll`); two for the same platform are refused. An FMU for Windows and Linux is made by building `sim-fmi` on Linux (`cargo build --release -p sim-fmi`) and passing both files: `--binary sim_fmi.dll --binary libsim_fmi.so`. A machine file (`--machine-file`) goes into the FMU as `resources/machine.toml`, and the FMU builds its machine from it.

| Variable | Type | Causality | Meaning |
| --- | --- | --- | --- |
| `time` | Real | independent | Simulated time, s, from the start time of the experiment. Declared in the FMI 3.0 model description only; FMI 2.0 leaves it out of the list, where it is implicit (importers such as OpenModelica's refuse it without a start value, which FMI 2.0 forbids it), and its value reference 0 still answers |
| every other signal of the [signal table](#record-raw-signals-switch-the-drives-off) | Real | output | E.g. `axis.x.position`, `motor.a.torque`, `belt.1.tension`, with its unit |
| `command.setpoint.<axis id>` | Real | input | Position setpoint, as `command.setpoint.<axis id>` over OPC UA. Start value: the start pose |
| `command.enable` | Boolean | input | `false` switches the drives off (brakes engage), `true` on again. Start value `true` |
| `command.cycle` | Boolean | input | Turning `true` starts the configured cycle, turning `false` stops it at the end of its segment |
| `command.target.<axis id>`, `command.move` | Real, Boolean | input | `command.move` turning `true` moves to the targets (start value: the start pose) |
| `command.path`, `command.path_file`, `command.trajectory_file`, `command.run_path` | String, String, String, Boolean | input | `command.run_path` turning `true` plans the path (the text of a path file, or the file named) from where the machine stands and runs it; with `command.trajectory_file` set, it runs that file of poses at times (as `sim-cli run --trajectory` reads it) instead |
| `command.stop_category` | String | input | How `command.enable` turning `false` stops the drives: "0" (start value) takes the torque off at once, "1" brakes on the quick-stop ramp, "2" brakes and holds with the torque on (see [emergency stop](#how-far-does-it-travel-after-an-emergency-stop)) |
| `command.fault` | String | input | A fault to inject from now on at the next communication point, `PART:KIND[:SEVERITY[:START_S]]` as `sim-cli faults` lists them; a new text is a new fault. One the machine cannot take is a warning and changes nothing (see [fmi.md](fmi.md)). An injected fault replaces the injected fault of the same part and kind that started before it, from its start (severity 0 clears it); the config's own faults stay. `START_S` is the start in s of the importer's clock (that of `fmi2SetupExperiment`'s start time). |
| `command.mode.<motor id>`, `command.torque.<motor id>`, `command.velocity.<motor id>` | String, Real, Real | input | The drive's mode, "position" (start value), "velocity" or "torque", and its speed or torque setpoint from your own controller ([below](#test-your-own-controller)) |
| `time_optimal` | Boolean | parameter | `true` times paths as fast as the motors allow (as `--time-optimal`), `false` (start value) within the axis limits |
| `machine` | String | parameter | The machine id |
| `config_file` | String | parameter | A config file to use instead of the one in the FMU; empty (the start value) for the one in the FMU |
| `effects.<name>` | Boolean | parameter | Each effect switch, start value as in the config; a value set here wins over the config file's |

The names are the signal ids as in the CSV columns (naming convention "flat"). The value reference of a variable is its place in the list, `time` counted as 0 (`command.stop_category` and `command.fault` come last, after the effects, so that the others keep theirs).

How a step works:

- The FMU steps by itself in its base step `sim.dt_s` (62.5 µs in the shipped configs) with its own integrator. A communication step that is not a whole multiple of it is refused (`fmi2Error`, with a message), as is a step from another time than where the simulation stands, a time or step size that is not a finite number, and a step of more than 4294967295 base steps (about 3 days of simulated time at 62.5 µs). `fmi2SetupExperiment` refuses a start time, and a stop time or tolerance it is told is defined, that is not a finite number. Nothing is interpolated. Outputs are read from initialisation mode on, as FMI 2.0 has it; `fmi2GetReal` before is refused.
- At the start of each communication step a changed setpoint input goes to the controller as one setpoint, which it interpolates towards over `profile.setpoint_interval_s` (10 ms), exactly as a PLC's setpoint over OPC UA. The communication step should therefore be that interval: it is the step size of the model description's default experiment. With shorter steps each new setpoint starts a new interpolation from where the last one had got to, which follows the stream with some lag; with `profile.setpoint_interval_s` set to the communication step in the config the two agree.
- A setpoint the controller refuses (too far for one interval, `error-setpoint-too-far`; outside the stroke) is logged as a warning, the step runs without it, and `fmi2DoStep` returns `fmi2Warning`. An axis whose input is not set stays where the controller has it.
- Parameters can be set until initialisation ends. A config file that changes the list of signals or their units is refused when initialisation ends, with the first signal that differs: export a new FMU for that config.
- Its signals are bit for bit those of `sim-cli run` with the same setpoints at the same times (tested).
- After a DC-link overvoltage trip with a braking resistor too small for the braking energy, `command.enable` set back to `true` right away trips again, and again, until the axis coasting after the trip has stopped: its kinetic energy still flows into the DC link as soon as the drives brake it. Observed 7 to 57 trips again over 6 to 60 ms before the link settles at the bus level and the drives stay on. That is the physics of an undersized resistor, not a defect of the FMU; wait until the axis stands, or size the resistor (`sim-cli verdicts`).

Limits for this task:

- Checked with fmpy and OMSimulator (validation against the FMI schema, simulation compared with `sim-cli run`; [FMI export](fmi.md#validation) has the commands). Run in OpenModelica 1.27.1 through OMSimulator (FMI 2.0; its Modelica import takes Model Exchange only); import into Simulink or Dymola is untested.
- Co-Simulation only, no Model Exchange ([why](fmi.md#why-there-is-no-model-exchange)). An FMU state holds a snapshot of the simulation and is set at once; a serialized one replays every step since initialisation, so setting it takes as long as simulating up to it ([FMU state](fmi.md#fmu-state)). The directional derivatives are zero, because the outputs depend on no input directly. No asynchronous steps.
- Inputs are position setpoints and the cycle, move and path triggers ([FMI export](fmi.md#cycle-moves-and-paths)); a setpoint input once set takes the axes over from a cycle, move or path. Torque and speed setpoints per motor go in through torque and velocity mode ([Test your own controller](#test-your-own-controller)); the current loop stays inside the FMU.
- Messages and descriptions in one language, the one of `--lang` when the FMU was written.
- A 64-bit Windows binary unless a Linux one is added as above; no 32-bit binaries.

## Test your own controller

The built-in drive closes the position, velocity and current loops itself. To try a control law of your own on the
simulated mechanics, put a drive in torque mode (your torque replaces its velocity loop's output) or velocity mode
(your speed replaces its position loop's output), as a real servo drive offers them; the torque limit, current loop,
winding and DC link stay in, so the current, voltage and thermal limits are true.

- In Python: `sim = ks.Sim(cfg)`, then per cycle of your controller `out = sim.step(torque=[...], time=0.001)` with the
  signals of the step's end in `out`; `sim.analyze()` and `sim.verdicts()` judge the run as the built-in drive's
  ([Python module](python.md#test-your-own-controller); the example `crates/sim-py/examples/own_controller.py` runs a
  PD against the built-in cascade).
- In Simulink or Modelica: the FMU's inputs `command.mode.<motor id>` ("torque" or "velocity") and
  `command.torque.<motor id>` / `command.velocity.<motor id>` ([FMI export](fmi.md#your-own-controller-torque-and-velocity-mode)).

Switching mode does not make the torque jump where the drive's loops take over; while a drive is out of position mode
the cycle, moves, paths and setpoints are refused.

## Use the app

```sh
cargo run --release -p sim-app
```

`sim-app --machine-file FILE` starts with a machine defined in a file ([machine files](machine-files.md)), `sim-app --catalog DIR` reads the catalogue from a directory instead of the built-in one. `sim-app --set path=value` (repeatable) starts with any config value changed, by its dotted path and with the value in TOML syntax, as `sim-cli --set` takes it: `cargo run --release -p sim-app -- --set mass.payload_kg=3.0`. It applies after `--machine-file`; a key the config does not have, a value of another type or one the machine refuses (outside its range) stops the start with the command line's message. "Save" then writes the value in place, keeping the file's order and comments.

The app remembers its language, theme, the 3D view's quality, motion blur, smoothing, ray tracing and part colours, the sound and its volume, whether all of the view's controls are shown, what stands round the machine, your CAD folder, the rpm and mm switches, the speed and the config or machine file last opened (or saved; a JSON machine file too, which "Save" still never writes TOML over) with its machine, in `settings.toml` in the app's folder (`KinematicsSimulation`) of the user's config folder (`%APPDATA%` on Windows, `$XDG_CONFIG_HOME` or `~/.config` on Linux, `~/Library/Application Support` on macOS); `SIM_APP_SETTINGS=FILE` names another file. The environment and the command line win over what is stored: `SIM_APP_LANG`, `--machine-file`, `--set`. Without either, the language is the system's (`LC_ALL`, `LC_MESSAGES` or `LANG` on Linux and macOS; English on Windows). A settings file that cannot be read or is of another version is ignored with a message and kept as it is: nothing is saved to it until it is fixed or deleted (deleted, the next start begins afresh and saves a new one); a stored config file that is gone gives a message and the default machine. A run with `SIM_APP_SCREENSHOT` neither reads nor writes the file unless `SIM_APP_SETTINGS` is set.

The window has a bar on top (machine, language, run controls, units, theme and the tightest checks), the 3D view in the middle, the setup on the left (motion, effects, parameters, config file), the tools on the right (analysis, effect views, search, path, trace, frequency response, tuning, runs, torque & error, loop response) and the scopes at the bottom. The tables below go through the controls by what they do; the panel each is in follows from that layout.

**3D view.** Each part is drawn as what its id in the scene says it is, at its true size: motors with ribs, a flange, an encoder cap and a connector, planetary gearboxes, toothed pulleys with their flanges, racks and pinions with involute teeth in the pitch the config gives, robot arms as painted castings with covers and a round tool flange, aluminium profiles with T-slots and end caps, guide rails, bolted plates, rods with ball joints, laid ropes, motor cables and air hoses in one smooth line with their glands, connectors and fittings, cable chains link by link with what they carry. What a machine handles looks like what is made in its size: a machined block, a flat pouch, a taped carton from 0.1 m on every side, a wooden crate from 0.9 m, always with a green strap, and a drawn gripper holds it. What of a frame stands still is joined as it would be built: steel welded with gussets and, on the floor, on base plates with anchors, profiles held by bolted angles. Their materials (anodised aluminium, machined and ground steel, painted castings, rubber) reflect as measured metals do, and the studio they mirror is made by the app. These details are drawn, not designed: no weld, bolt or plate is calculated. None of it changes the simulation. The junction boxes the cables end in, a stacker crane's racks with their totes and a hydraulic axis's power unit are drawn for the picture too; the unit's tank, motor, pump and accumulator are as large as the config's flow, pressure and gas ask for. From so far away that it is thinner than a pixel and a half, a rod, rope or cable is drawn that wide and the fainter for it, so that it neither breaks up nor glitters. Pulleys, motor shafts and idlers turn. The belt is one toothed band that runs round them with its teeth in the pitch the config gives (`belt.tooth_pitch_m`; 5 mm where it gives none), and the pulleys have as many; near the camera each tooth is a solid as high as the pitch asks for; the grey marks on it, 40 mm apart, show its travel from afar. Belt sections shift to red above pretension and to blue below. Labels show each motor's speed in rpm and each axis position. Where labels crowd, a motor's keeps its place first, then the machine's other values, then forces and travel limits. A label stands beside the machine where there is room, never over another label, at most 165 pixels from its point (a thin line ties it back), and stays there while the machine moves. Eight are written at most, without the forces and travel limits you switch on: with more, only the motors' are, and the others, like one with no room left, are small dark dots at their points that show the label while the pointer is on them. A machine whose fixed parts hang in the air (a delta's base plate) stands on a plain grey stand, and one that hangs just over the floor on feet; an axis that is a bare beam is set up 0.35 m high: they are drawn like the floor, are no part of the machine or its model, and cannot be picked. Drag with the left mouse button to orbit, with the right or middle button to pan, use the wheel to zoom; the camera glides to where you send it and does not overshoot. It turns round the point of the machine you take hold of, and zooms to what is under the pointer. On a touch screen one finger turns, two pan and pinch, and a trackpad's pinch zooms. A gamepad turns with the left stick, pans with the right one and zooms with the triggers; a 3D mouse (SpaceMouse; on Windows) moves the camera all ways at once, as long as the window has the keyboard. "Saved views" keeps the camera's place by a name, for each machine, with the settings: V keeps one, 1 to 9 show them. Double-click a part to bring the camera to it, and empty space to see the whole machine again. "Turntable" turns the camera slowly round the machine for showing it. A drag that starts on a panel leaves the camera alone, and as long as you have not moved the camera, it frames the machine anew when the window, a panel or the machine changes, with everything its axes reach in view. When a path is planned (the Path part of the right panel), the view draws the planned path as a wide yellow line where the tool will go, and over it in a thinner light blue line the path the tool tip really travels once the machine runs it. The view's controls colour that travelled path by the tool's speed or by its path error: its distance from the path the plan drew (the setpoints the drives follow), the same distance whose peak the path's analysis gives as its path error. Until 14 November it was measured from the plan's newest setpoint, which moves once per profile cycle (1 ms) while the tool moves on, and read up to the speed times the cycle too high (1.09 mm where the analysis gave 0.76 mm, on a square of the T-gantry). "Fixed scale" sets the scale's top by hand, so that two runs read alike; with the path error, "Tolerance" draws points further off red. The timeline under the view scrubs the recorded scenes: the travelled path ends at the time shown, and the compared run (the ghost) is shown at that time too. "Forces" draws the machine's force arrows in red and, round the axis of each turning motor, its torque at the time shown in violet, with the values. "Plan" also draws a pale line where the plan had the tool before. While the machine runs its cycle and no path, a line shows the tool's way over the time window of the scopes, fading at its end, and coloured by the speed where the controls say so (by the path error only on a path). A part that touches an obstacle turns red, and a part a fault of the config acts on turns reddish from the fault's start, with the fault written at it (faults of what the view does not show, such as the supply, are not marked). Four switches among the view's controls help to read it: "Axes" draws the machine's x (red), y (green) and z (blue) in the bottom left corner as the camera sees them; "Grid" draws a grid on the floor in cells of 1, 2 or 5 times a power of ten, whose size in mm is written beside it; "Travel" draws, for each axis that moves the tool in the view, the line it travels from its lower to its upper limit (the other axes where the machine started), with the limits written at its ends; "Orthographic" draws without perspective, so that the Front, Side and Top buttons give true elevations. All four start off. "Quality" sets how much the view asks of the graphics card: low draws one plain shadow map, for a laptop; medium, the default, adds soft shadows that widen away from what casts them (as under a softbox), the shade in corners and where parts meet, a glow on highlights, and draws see-through bodies that overlap in their right order; high has smoother shadows, the machine mirrored in the floor and smoother edges (2.25 times the pixels). On an RTX 5080 at 2560 x 1440 the graphics card needs about 0.5, 1.2 and 2.7 ms a picture for them. The choice is kept with the settings. A computer without a graphics card of its own (one that draws with the processor or its built-in graphics) starts at low until you pick another. While the simulation is paused and nothing is touched, the window redraws only about four times a second (and at once on any input), so that it takes next to no processor or graphics time; it draws every frame while the simulation runs, the timeline replays, the camera glides or turns, the view is recorded or a background job is under way. The motor cables of a gantry built from a machine file run in energy chains beside its beam and its bridge, those of fixed motors along the beam to a box. The rack between the camera and a stacker crane is left out, so the crane can be seen from both sides.

**What moves, and how.** Every part stands and turns where the machine's kinematics have it: motors and gearboxes swing with the arm they sit on, screws, rollers, drums and pulleys turn with their axis, and the belt's teeth stand in the gaps of the pulleys. The view draws a picture between the two scenes of the simulation around its moment (the simulation tells one every 5 ms of running time, in slow motion as many to a second), a fortieth of a second behind the newest, so that a move looks even whatever the frame rate. The timeline and its slow replay mix the recorded scenes in the same way: up to 1000 of them over the time window of the scopes, fewer of a machine with very many parts (about 100 MB at most). A mark on a shaft that goes more than an eighth of a turn from one picture to the next fades and is gone at a quarter: it would otherwise seem to stand or to turn back, as a wheel does in a film.

**Fast motion.** Two switches among the view's controls, kept with the settings, for the live view only (a film has its own shutter). "Motion blur", off at first, blurs what moves as a camera does whose shutter is open for half of each picture. The teeth of a pulley or a belt and the thread of a screw that pass by more than half their pitch from one picture to the next are then drawn as their mean over a turn: a smooth body with a haze round it as dense as the teeth fill the ring, a belt as a smooth band. Drawn at their momentary angles they would seem to stand still or to run backwards. "Smooth over time", off at first, smooths the edges over the last pictures and not within one: thin rods and lines flicker less, and at high quality the graphics card draws less than half the pixels. A little sharpening after takes back what the mean softens. Thin ropes and cables that move get paler for it, which is why it is off. It needs perspective and medium or high quality.

**Ray tracing while the machine moves.** "Ray tracing" works out the light of the view by following rays on the graphics card: the soft shadows of a wide lamp, light thrown from part to part, parts and floor that mirror one another. It needs a card and driver with ray queries (on an NVIDIA card: RTX); elsewhere the switch is grey and its tooltip says why. It is built on Bevy's `bevy_solari`, which its makers call experimental. A few light paths a pixel are grainy, so the app averages them over the last 20 pictures at most and over neighbouring pixels of the same face: a fast shadow or reflection lags a little, and a fine pattern inside a reflection is lost. See-through bodies, belts' colours, lines and marks are drawn without its light or without being mirrored right. The orthographic view and a section are drawn without it. The floor is a little brighter than without it, since it mirrors more at a flat angle. For a still picture, *Ray-traced picture* in the export needs no graphics card and is more exact.

**Stress and warmth in the parts.** "Parts show" colours each part by what goes on inside it, from blue (nothing) to red (the top of the scale, beside the view's legend; it grows in round steps and stays). The colours show what the model computes and nothing more; a part of which it knows nothing is grey. What each needs:

| Shown | Where | Needs |
|---|---|---|
| Stress: bending over the beam's length and height | X beam of the T-gantry | `effects.beam_sag` or its mode, and `beam.section_modulus_m3` |
| Stress: pull and bending about both axes | members of a stand | `[[stand.member]]`; their twist is left out, as in the stand's check |
| Stress: pull or push, the same all over the rod | rods, legs, connecting rods and links of deltas, hexapods, tripod, parallel SCARA, slider-crank and toggle presses; cables of the cable robots, rope of the overhead crane | the part's `[[section]]`, which these machines ship with; a pair of parallel rods shares its force alike |
| Stress: pull, bending and twist | links of an arm | the tubes of `[link_bending]`, not the effect: from the forces and moments that hold and move the bodies behind. With `effects.link_bending` on, the bending of the links' own swinging instead, without the pull. Along a link the moment runs in a straight line. Not for an arm with parallelogram bars |
| Stress: bending along and across | mast of the stacker crane | `effects.mast_flex` (on as shipped) |
| Temperature: winding, slot insulation, stator and housing in a motor drawn cut open | every motor | `effects.motor_thermal_nodes`; the flange has the housing's temperature, the model has none of its own for it |
| One temperature for the whole part | motors without those nodes, heated gearboxes and guides | `effects.winding_heating`, `effects.part_heating` |
| Settled temperature ("warmth, settled") | motors; gearboxes and guides with `effects.part_heating` | an analysis of the cycle: what it settles at after hours, at once and standing still |

The stress is the equivalent stress (von Mises) of the cross-section as a beam. The peaks at joints, bolts and notches are not in it. Bending leaves the middle of a beam unstressed, which is why it stays blue between two coloured edges.

**Sound.** "Sound of the machine" in the settings makes audible what turns and switches; it is off at first, has its volume beside it, and is silent while the simulation is paused. The frequencies are computed: the motor's torque ripple and cogging from its orders, the drive's pulse frequency with its side lines one electrical frequency away and its double, the gearbox's teeth meshing, the belt's teeth on the pulley, the balls in a screw's nut, and the noise of the motor's bearings round the frequency the balls pass the outer race at; a holding brake and a valve are heard when they switch. In slow motion they are as much lower. How loud each part is follows the current and the speed by an estimate (`crates/sim-app/sound.toml`): the sound says nothing about the machine's sound pressure level.

**Force arrows.** "Forces" shows on every machine what its model computes, at the place it acts and in its direction: the pull of belts, ropes, cables and webs, the forces in rods, legs and joints, the push of a screw, a rack or a linear motor, the load on the guides, the contact of a cam, a press or a tool, and what holds the payload. An arrow's length grows with the force's order of magnitude (0.03 m at 10 N, 0.2 m at 1000 N). The violet arrow round a motor's shaft points the way its rotor would speed up under the torque. A rotary table has no force to show, only its motor's torque.

**Deflections.** The factor by which deflections are drawn larger holds for all that bends, stretches, twists or sags in the machine's model, and for the tool's mark, its path and the arrows with it.

**What is only drawn.** Motor cables, hoses, cable chains, couplings, bearing blocks, brackets and limit stops are there to show a real machine; the model does not know them. They are in the CAD export, but no check of obstacles, clearance or the machine's own parts counts them. Their sizes follow from the parts beside them where the config gives none.

**Around the machine.** Four switches among the view's controls (under "More") put the machine where it will stand; all are off at first, and the app remembers them. None is part of the model: nothing collides with them, and they are neither picked, measured nor exported. They stand clear of everything the axes reach.

- **Hall**: a factory hall with walls, windows, steel columns, a gate, a roof with lamps and a yellow line on the floor. The walls between the camera and the machine are left out.
- **Control cabinet**: 800 mm wide, 500 mm deep, 2.1 m high, behind the machine. It is not sized from the drives; the commissioning tab has their parts list.
- **Guard fence**: 2 m high, round all the machine reaches, at the safety distance the study "Safety distance" works out for the protective device set in the commissioning tab. Switching it on starts the study; the distance is written beside the switch. While there is none, or after the config has changed, no fence is drawn. It is no proof of safety.
- **Person**: 1.75 m tall, beside the machine, to see its size by.

**Looking into the machine.** These are among the view's controls, on a key and in the command palette; none changes the simulation.

- **Section** (X) cuts the machine open: what lies on one side of a plane across x, y or z is not drawn, and the cut faces are closed and hatched. A slider moves the plane; "Other side" takes the other half away. Shadows and exports are cut too.
- **Measure** (M) reads, between two places you click, the distance, its share along x, y and z and the angle between the faces or axes there (a click near a corner takes the corner, on the round of a cylinder its axis counts), or with "Parts" the smallest distance between two parts' surfaces as they are drawn. The reading goes with the parts while the machine moves. The clearance to obstacles in the calculation uses the simpler boxes of the collision check and can be a little smaller. Esc puts the tool away.
- **Hide and show alone.** Click a part, then H hides it, I shows it alone, Shift+H shows all again. A hidden part is simulated and checked as before.
- **Follow the tool** (F): the camera comes to within 2.5 m of the tool and goes with it, so that even an overhead crane's hook is easy to see, and you can still turn, zoom and pan.
- **Reach** shows all the places the machine can take its tool to as a see-through body, within its axes' travel, its working envelope and its joints' stops, coloured like the workspace map. The surface is right to about the distance written beside it. It is worked out in the background.
- **Legends** beside the view say what the colours of temperature, belt tension, load and reach stand for.

**Pictures and videos.** "Picture or video" (Ctrl+E) makes them in the background, up to 8192 pixels a side; the app stays usable, a bar shows the progress and Cancel stops it and keeps nothing.

- A *picture* is what the view shows now, as the mean of 64 pictures with smooth edges and soft shadows. It takes seconds. "Transparent background" leaves floor and room out. "Depth of field" keeps sharp what the camera turns round (a double click on a part sets it) and softens what is nearer and further away; for the ray-traced picture too, and only with perspective.
- A *ray-traced picture* follows the light path by path on the processor, with the same parts, materials, lamps and section: true shade, shadows and reflections between the parts, and no graphics card needed. It shows the machine without labels. Four times as many paths halve the grain; 1920 x 1080 with 128 paths takes some 20 to 40 s on eight fast cores. It leaves some processors to the app.
- A *video* simulates the motion anew for each picture and is not recorded from the screen, so it is even whatever the computer. Fast parts blur as in a camera: each picture is the mean of several moments while the shutter is open. MP4 and WebM files need the program ffmpeg, which is not part of the app; numbered PNG files do not. At 3840 x 2160 with 16 moments a picture takes 2 to 3 s on a fast graphics card, so 10 s at 60 pictures a second take about half an hour; 1280 x 720 is some eight times as fast.

"Record" in the view's controls takes the view as you use it instead, 30 or 60 pictures a second ("Settings" has the choice), as numbered PNG files. When it stops, ffmpeg makes them into an MP4 file, or Blender where only that is installed; without either the pictures stay. A picture the computer was too busy for is held by the one before, so the video keeps real time.

**Two runs side by side.** "Compare" runs a second simulation of the same machine that has one thing otherwise, and draws it see-through: an effect switched the other way, one value changed (`drive.kv_1_s = 40`), a variant of the open project, or another config file. It starts where the machine stands, or runs its cycle with it, takes the same commands, and the two are kept in step. The text at its tool says what is otherwise and how far the two tools are apart at that moment, in mm, however much larger the deflections are drawn. Where the two have not yet taken a command together, no distance is given.

The same without a window, for scripts; the program ends when the file is written:

```
sim-app --export-picture delta.png --machine delta-d3 --size 3840x2160 --view 35,20 --at 0.4 --no-marks
sim-app --export-picture gantry.png --machine-file my-gantry.toml --traced --samples 512
sim-app --export-video delta.mp4 --machine delta-d3 --seconds 2 --speed 0.25 --fps 60 --samples 16
```

`--view` is degrees round the machine and up from the horizon, `--transparent` leaves the background out of a PNG file, `--depth-of-field` softens a picture before and behind what the camera is set on, `--samples` is the moments of a video's picture or the light paths of a ray-traced one, and `--set` changes config values first. A video whose file ends in `.png` becomes a folder of numbered pictures.

**Your own CAD files.** Pick a part: "Choose a file …" draws it from a `.glb`, STEP or STL file, for this part or for all of its kind, turned and placed to match the part's box; "Turn x, y, z" turns it by quarters, "Simple shape" takes it away. Only the picture changes: the calculation and the collision checks keep the config's sizes. "X-ray" makes such parts see-through.

For a motor or gearbox the config names from the catalogue, the picked part also shows its order number, a button to the maker's page with its CAD data and "My CAD folder …". The app loads nothing from the net itself: the makers do not let their files be passed on, and most want you to sign in or accept their terms, so you load the file in your browser. Unpacked into your CAD folder, it is found by the order number in its name and drawn in place of the simple shape on every machine that has the part. A motor is laid by its shaft and flange as the catalogue has them; a file without that shaft and flange is another part's and is refused with a message. How names are matched is in [machine files](machine-files.md#meshes-for-the-3d-view) too. What is written to the config, which files are read and which are refused is in [machine files](machine-files.md#meshes-for-the-3d-view).

**What the window waits for.** Nothing long is worked out by the part of the app that draws the window. A machine or file you pick, a lesson, a proposal and a change in the schematic are made ready in the background: the machine shown runs on until the other one takes its place, a turning mark in the top bar says so, and Cancel beside it keeps the machine shown. Edits made and runs started meanwhile are not taken, since they would go with it, and a message says so; a stop still acts at once. The tables and pictures worked out from the config (the workspace map, the friction curves, the parts list, the body of what the motors can do, the segments' planned times) show the values from before a change until the new ones are there, with the same mark. While a target, a fault or a slider is dragged, only its newest place counts: those passed over in between are not simulated. The analyses use all processors but three (half of them where there are fewer than six) and give way to the window, the drawing and the simulation. "Frame times" among the view's switches shows how long the last 600 frames took: the median, what 95 % and 99 % of them stayed within, and the longest, for the whole frame, the window's work with its three parts (simulation data, panels, 3D scene), and the drawing.

**Left panel, top to bottom:**

| Control | Does |
| --- | --- |
| Machine | Switches machine. Restarts the simulation with that machine's default config. Where the config has edits that no file has (the mark "modified" under the bar), it asks first: Save writes the config to the file the config field names (to one the file dialog asks for where the field is empty) and then switches, Discard switches, Cancel stays. The same question comes when the window is closed, and when a config or machine file is opened over such edits ("Open" and "Open…"): there "Save" writes the file the config was last opened from or saved to (the file dialog asks where there is none, or where it was a JSON machine file), never the file about to be opened, which is then opened |
| Undo, Redo (top of the left panel) | Take the last edit of the config back and do it again, also by Ctrl+Z and Ctrl+Y or Ctrl+Shift+Z while no text field has the keys: every edit of a parameter, an effect switch, a part named, a "Set a value" and the optimiser's settings applied is one step, the last 50 are kept, and a drag on a value is one step, not one per frame. The simulation restarts on the config as before, as after any edit. "modified" shows while the config differs from the file it was opened from or saved to, or from the machine's default; undoing back to it clears it |
| Language | English or Deutsch, switchable while running |
| Pause / Resume | Stops and continues the simulation |
| Speed (1 = real time) | Simulated seconds per real second, 0.01 to 10, on a logarithmic slider. It is a request: a slow computer or a heavy machine model falls behind it and does not pile up work |
| rpm, mm (top bar) | One choice of units for every plot and for the tables of the runs and the operating points: motor speeds in rpm in place of rad/s, lengths in mm in place of m. Off, the scopes scale an SI unit by a prefix to a readable size (µm, mm) |
| Light (top bar) | The light theme in place of the dark one, for the panels and the studio around the machine. Colours with a meaning (planned, travelled, over a limit, warm) stay the same |
| View: Front, Side, Top, Angled | Camera presets |
| More… / Less (view) | Opens or folds the view's other controls (the overlays, mode, compare, path colours and exaggeration) below the presets. They start folded; the app keeps the choice. The first row has the presets, Record and the quality |
| Motion: one target per axis | Target of the next move |
| Move to target | Point-to-point move, all axes synchronised |
| Start cycle | Runs the configured cycle until stopped |
| Stop after segment | Finishes the segment under way, then stays. There is no fast stop |
| Disable drives / Enable drives | Drives off (brakes engage) and on again |
| Messages | Everything the app says: refused commands and config values, files that could not be opened or written, jobs that ended. At the top of the left panel on every tab, the newest first, with their number when there are several and a Clear button |
| Effects | One checkbox per `[effects]` switch. Takes effect at once, without a restart |
| Parameters | Every numeric config value, grouped by table. Drag to change; applied to the running simulation. A value the simulation refuses is reported under Messages and taken back. Hovering a value or its name shows its dotted config path (the key `--set` takes). "Filter" lists only the values whose name or path holds what is typed (any case); the groups with a match open. Once a value differs from the machine's default, "Changed from the default" lists each as it was and is. At the top, "Set a value: key = value" takes any key of the config, as `--set` does (`mass.payload_kg = 3.0`, `effects.crash = true`, `parts.motor = "1FK2104-4AF"`), applied with Set or Enter; a key the config does not have, a value of another type or a value the simulation refuses is answered right below the field with the command line's message, and the config stays as it was |

**Scopes and tools:**

| Control | Does |
| --- | --- |
| Time window [s] | Seconds of history the scopes show, 0.2 to 60 |
| Freeze | Keeps the traces in the window as they are; the simulation runs on. Only the window is kept, so a larger window afterwards shows no more |
| Export CSV | Writes every signal over the visible window to a file the system's dialog asks for, named `traces-<date>_<time>.csv` to start with, in the background (a minute of the six-axis arm is some hundred megabytes of text); a message says when it is written |
| Live, Runs (scopes' bar) | Live: the scopes of the running machine. Runs: the kept runs (see Runs below) as plots per quantity, each motor in its colour and each run in its own line (solid, dashed, dotted), and under each the runs less the reference on the reference's time. All share one time axis and cursor |
| Keep window as run | Keeps what the scopes show (every signal over the window) as a run |
| Save as SVG…, Save as PNG… | A right click on a plot (scopes, runs, trace against replay, operating points, path, the effect views' plots) saves it: as SVG, drawn as the sizing report draws its plots, or as PNG, a picture of the plot as the window shows it. Not yet on the frequency response, tuning, friction and optimiser plots |
| Runs | Runs kept side by side, at most eight (the oldest goes): every analysed cycle and every path that was run (judged, with their checks), the measured trace and its replay, the scopes' window ("Keep window as run"), the compared run beside the machine ("Keep ghost as run", while it is on), and the cycle of another config: "Changes" takes values as `--set` does, separated by `;` (`parts.motor = "1FK2208-4AF"; drive.velocity_kp = 0.2`), "Config file" a config or machine file of any machine to start from (empty: the config shown), and "Record cycle" runs it in the background. A run of the same machine, kind and label as one kept takes its place. Each run can be shown or hidden, made the reference, or forgotten. "Key figures" lists them side by side: duration, checks passed and failed, per motor peak and RMS torque, peak speed, peak and RMS following error, RMS torque of the rated torque, peak torque of the drive's peak torque and the electrical energy drawn net, and the tool's peak and RMS position error; after the runs' columns, one per other run with its value less the reference's ("Δ" and the run's label; on the checks' row, its failed checks less the reference's). Runs of different machines are compared by quantity: a motor's torque, speed and following error by its place in the machine's list (motor 1 with motor 1), the tool's position error as the length of the axes' following errors in metres. The time of each run counts from its start |
| Scopes (heading) | Which quantities are plotted |
| Config file: File, Open, Save | A file name, typed in. "Open" loads it as a config of the machine shown, as `--config FILE` does: it replaces the running config and restarts the simulation, as switching machine does. A config of another machine (one the machine shown refuses and another reads) switches to that machine and opens it there. A file that cannot be read or that no machine takes (a misspelt key, a value out of range) is answered under Messages, and the running config stays. "Save" writes the config as it is now, every change of the Effects and Parameters panels and of the part names included. Where only values were changed, the file keeps the comments and the layout of the file the config was read from (the opened file, or the machine's default config); where an array was changed it is written plainly, without comments. Switching machine empties the file field, and "Save" does not write over a file that holds another machine's config: it says so under Messages and leaves the file as it is; nor over a machine file (one with a `[machine]` table) unless the config was opened from that file. Every file the app writes (a config, the settings, a report, a CSV, a plot) is written to a temporary file beside it and renamed over it, so a failed write leaves the old file whole |
| Config file: Open…, Save as… | The same with the system's file dialog, which starts where the field points. The window waits while the dialog is open |
| Config file: New machine… | A guided start for a machine of your own from one of the 22 machine files in `machines/`: belt axes and portals, screws, racks, linear motors, deltas, a SCARA, a scissor lift. The dialog asks the template's dimensions (those of its `[design]`, on which masses and belts hang), masses and payload and the axes' highest speed and acceleration, each with its unit and the range it accepts; a value out of its range is marked red and Create stays off. Motor, supply, gearbox, drive, belt and axis are picked from the catalogue lists (empty: the template's own). "Create and open" opens the machine as a machine file is opened, not yet in a file: "Save as…" writes it. Every other value stays the template's, an [estimate] unless its comment says [catalogue] |
| Config file: Schematic… | The machine file as boxes (motor, gearbox, pulley, belt section, axis, body, guide, ...) and lines between them; the values of the box picked stand beside it. See [Build a machine without text](#build-a-machine-without-text). A machine that comes with the program has no schematic: start with New machine… |
| Config file: Build on in 3D | The same machine file built on in the 3D view: pull the ends of its axes, click a carriage and put an axis on it |
| Config file: Motor article, Supply, Gearbox, Drive article, Belt, Axis, Use parts | The parts `[parts]` of the config names, shown as the config has them. Beside each field a "Catalogue" list of the articles that fit what is named before it (the supply's motors and drives, the motor's gearboxes, the standard belts as profile and width, the axes), narrowed by typing in it; picking one puts it in the field, which can still be typed in. "Use parts" names what is typed there in the running config, as `--motor`, `--supply`, `--gearbox`, `--drive`, `--belt` and `--axis` do and as "Use" of the motor search does: a motor by its article number (`1FK2104-5AK`), the supply `230v`, `400v` or `s120`, a gearbox as size-frame-ratio (`NRK070-04-5`), a drive by its article number (`6SL3210-5HE11-5UF0`), a belt as profile-width (`AT5-25`), an axis by name (`EXCT-30`, `ELZI-40`); an empty field names none. A name the catalogue does not have is refused under Messages; a config without `[parts]` gets the table |
| Analysis: Analyse and judge the cycle | The cycle analysis and the verdicts, as three tables: the figures of the machine (cycle time, path error, off target while dwelling, lowest belt tension, slack time, radial load, guide load, guide life), the load on each motor (peak, RMS and cubic-mean torque, winding rise, energy drawn and fed back, the braking resistor's energy and mean power, highest DC link voltage) and one row per check A figure that is only worked out with its effect on (the braking resistor and the highest DC link voltage with `dc_link`, the mains with `regenerative_supply`, the stator and housing rise with `motor_thermal_nodes`, the drive's thermal image with `drive_overload`) reads "–" while that effect is off, and the pointer on it says which switch it needs; so does a life or the belt's tooth load where the machine or config gives no rating or load for it, instead of a 0 that would read as computed. |
| Analysis: with error bands, samples | Ticked, "Analyse and judge the cycle" also runs the cycle with every value of `[bounds]` at its low and its high bound (two more cycles per value) and adds a fourth table: per check the lowest and the highest value, the worst-case result and "Runs passed [%]". The same as `sim-cli verdicts --bands`. With a number above 0 in the field "samples" beside the tick box, the cycle is instead run that often with all values of `[bounds]` between their bounds at once, and the table is headed "The checks with all uncertain values between their bounds at once". The same as `--bands --samples N`; the app always uses seed 1. With "worst corner" (only together with the error bands) it also searches per check for the worst corner of the bounds and shows a table of the worst value, the limit there, the result and the values at their high and at their low bound. The same as `--bands --worst`; it takes many more cycles |
| Analysis: operating points | After "Analyse and judge the cycle": one chart per motor (small multiples), each from that motor's own drive: the motor torque over the motor speed once per millisecond of the cycle, coloured from the start of the cycle (dark blue) to its end (light rose), over the peak curve (dashed: the peak torque, faded or field-weakened as the drive model gives it, sampled at 241 speeds), the rated S1 torque (dotted, both ways up to the rated speed), the voltage limit at the lowest DC link voltage of the cycle (red: what the winding's R, L and kE leave at that voltage, `DriveParams::voltage_limited_torque`) and the drive's current limit (red dashed, `ratings.drive_max_current_a` times Kt). The large marker is the RMS point: the RMS torque at the mean absolute speed. Below it the same points as a table that scrolls. The same as `sim-cli analyze --points`. There is no S3 line: no catalogue the simulator reads gives S3 data |
| Torque & error | The views of one kept run, the reference (picked in the list at the top, or made the reference in Runs; "Keep window as run" keeps the scopes' window for them). Torque over speed per motor: as the operating points above, with the points of every shown run in its own marker over the reference run's charts. Tool position error ([the one definition](model-reference.md#tool-position-error), as in the run figures and the analysis): normal (across the path, the contour error) and tangential (along it, positive when the tool lags) in m, the plan at that moment less where the tool really is (belt stretch and sag included, unlike the drives' encoder-side following error), split against the direction of their speed setpoints; for an analysed cycle or path also the analysis's distance to the drawn path each millisecond (dotted); the tolerance of the 3D view's coloured path as a red band; a histogram of the error across the path; the angle error apart on a machine with axes in rad. Torque split, stacked: per motor its torque to inertia, gravity, friction and the rest (belt, coupling, process) added one by one, the last line being the motor torque; and the velocity loop's feedforward against its feedback (the PI part). Utilisation: per motor in % of each limit over time: torque of what is available at its speed, current (q and d) of the drive's limit, both nodes of the drive's overload image of its trip level (with `effects.drive_overload`), winding and housing rise of the rated rise (with `effects.winding_heating`), DC link voltage of its overvoltage trip with the braking threshold dotted (with `effects.dc_link`). Spectrum: of each motor's following error and torque over the run (Hann window, the newest power of two of samples, amplitudes on a log scale) with the machine's resonances (`Machine::modes` at the start pose) as amber lines, and per motor the following error's spectrogram (frames of 256 ms every 128 ms). Scrubbing the timeline draws the tool's error at that moment in the 3D view as an arrow from the path to the tool, as many times longer as the deflections |
| Effect views | Opens when a cycle has been analysed; its own button "Analyse and judge the cycle" does the same as the Analysis part's. "Where each motor's torque goes": per motor a plot over the scopes' time window of the four parts of its torque (inertia, gravity, friction, belt and the rest) and, dashed, the torque itself, which they add up to; it shares the scopes' time axis and cursor. "Torque parts over the analysed cycle": per part and motor the peak and the RMS, as `sim-cli analyze --breakdown` writes them. "Energy budget of the analysed cycle": the supply, every loss and store that is not exactly zero, and what is not accounted for, in J and in percent of the supply, as `--budget` writes it, and below it the same as a flow diagram: from the supply (and any store that gave energy back) on the left to what the electrical side lost (copper, braking resistor, mains) and the shaft work in the middle, and from the shaft work on to what the machine lost or stored (guides, shafts, gearboxes, dampers, kinetic and potential energy) on the right, each band as wide as its energy; a bar too thin for its name has it in its tooltip. "Friction per guide": per guide the friction force of steady sliding over the speed (solid) and its Coulomb, viscous and stiction parts (dashed) at the guide load of the moment, the point where the guide is now, and a table of the speed, the three parts, the force and the load factor now. "Temperatures": the rise of each winding and, with gearbox and guide heating on, of each gearbox and guide over the scopes' window, the table of now, where each settles on the analysed cycle, its rated rise and the share of the rating where it settles, and the colour scale of the 3D view. "Belt sections": tension (pretension dashed) and stretch per section, the table of both now, and the belt's colour scale. "Effect on and off": an effect, a quantity and "Compare"; both runs overlaid, off dashed, and per line the peak and RMS of the difference. Above each plot, its lines' names in their colours. See [See where torque and energy go](#see-where-torque-and-energy-go) |
| Analysis: Sensitivity | The eight parameters with `[bounds]` that the cycle depends on most |
| Analysis: Optimise the cycle | The optimiser; with "error bands" ticked, its result has to pass in the bands too (the rows below the settings say how fast it got on the config as written and what that fails there). Below the table the front of energy per cycle against cycle time, the result marked. "Apply these settings to the running machine" puts its result into the config |
| Motor search | Supply (230v, 400v, s120, s210new-230v/-400v or another maker's, e.g. beckhoff-400v), how the article numbers start (empty: every motor of the catalogue) and optionally a gearbox series such as `NRK` or `NRK070`; ticked, "Every axis of the catalogue" tries each motor on every catalogue axis of the machine's kind as well (`--axes`). "Search" runs every such motor on the cycle and lists them, passing ones first, cheapest first (installed mass stands in for the price), with gearbox, axis, the mass of motor and gearbox, the installed mass, and the check nearest to its limit or the reason a motor or an axis was not run. "Use" in a row names that motor, its supply, its gearbox, its drive and its axis in `[parts]` of the running config. The same as `sim-cli search` "Article number starts with" shows an example where empty; "Gearbox series" takes a series typed (a size prefix such as `NRK070` too) or picked from the list beside it (the catalogue's makers and their tables; empty keeps the config's gearbox, the ratio sweep's list likewise); "Rank by" picks one criterion from a list, and the field beside it takes a weighted mix. |
| Design | "Why does the cycle take this long?", the best order of the jobs, the best place of the task with a map, and a machine for a task: the task as fields or a task file, the machines to try, and three proposals with their dimensions, parts and checks, the best compromises of weight against time, and "Open as machine". The first machines that do the task are shown as soon as there are any, while the search goes on; Cancel keeps the best of what was simulated. See [from a task to a machine](#from-a-task-to-a-machine-and-why-a-cycle-takes-as-long-as-it-does) |
| Path | A file name, typed in. "Lines, arcs and splines" is a path file, planned within the axis limits or, ticked, "As fast as the motors allow"; "Poses at times" is a trajectory file. "Plan, run and analyse" plans the path from where the machine's setpoint stands (its first pose is the live setpoint: the simulation of its own stands its tool one rest sag off it, so that its setpoint is there), analyses it on a simulation of its own (duration, deviation by transition curves, path error, tool position error, loads, checks), draws the planned path as a plot in the panel and as a line in the 3D view, and has the machine in the 3D view run it. The same as `sim-cli analyze --path` or `--trajectory`. Below the tables, the path's operating points over the torque-speed curves, as for the cycle (`--points` with `--path`). On the delta, the workspace map: a horizontal slice at the height the slider sets, from the travel range to half its width beyond each side, each point coloured by the condition number of the Jacobian (1 dark, the rated `ratings.max_condition_number` light, red beyond it); faint where the arms reach but the machine does not go (outside the working envelope, beyond a joint's stop, above `workspace.max_condition_number`), empty out of reach; the frame is the travel range, and the pointer shows the condition number under it |
| Trace, Mapping | A file name, typed in, and for a vendor's export its mapping file (as `--map` takes it; empty for a trace in the simulator's columns). "Replay and fit" replays the drive trace and shows per motor how far the simulation is from it (torque and following error, RMS and peak), per axis the fitted mass, friction and constant force next to the config's (on the delta, the SCARA and the arm the payload's factor and per motor added inertia, friction and constant torque), with what to change in the config; ticked, "Belt stiffness from the moves" adds the factor on the belts' stiffness (`fit --stiffness`, some twenty replays more); and per motor what the trace says by itself: inertia, friction, the loops' lags, each with its standard error and 95 % interval, and how well each model reproduces the trace. The same as `sim-cli replay`, `fit --trace` and `identify --trace`. The config's start pose has to be where the trace starts. Below, "Trace against replay": motor torque, motor speed and following error at the motor over the time, the trace solid and the simulation dashed, one colour per motor. "Export CSV" there writes them to a file the system's dialog asks for (`replay-overlay-<date>_<time>.csv` to start with), the same file as `sim-cli replay --out` Under the overlay, the residual: measured less simulated, per motor for the torque and the following error, on the overlay's time axis and cursor. |
| Frequency response of the mechanics | From, to, frequencies and torque amplitude as `sim-cli sweep` takes them (5 to 500 Hz, 120, and 1.5 N m or 40 % of the drive's peak torque where that is less, at the start). "Measure every motor" measures the open-loop response from each motor's torque to its speed, as `sim-cli sweep --motor N` does for one: gain in dB and phase over the frequency, one line per motor, and per motor the dip where the load swings on the belt (resonance and damping ratio of the dip lowest in frequency; empty where the range does not hold a dip with both its flanks). The defaults show it on every motor of the default machines. Before, they did not: the amplitude was 0.05 N m, at which stiction holds the motors, not the range. Switching machine or opening a config sets the amplitude to that config's default unless another one was typed |
| Frequency response: Measured response, taken on, Fit the belt stiffness | A file as `sim-cli sweep` writes it (the columns `frequency_hz` and `gain_rad_s_per_nm`), measured on the motor ticked with the torque amplitude above. "Fit the belt stiffness" runs the config's own response at the file's frequencies and shows resonance and damping ratio of both, and what to change in the config: the factor on the belt stiffness. The same as `sim-cli fit --sweep FILE --sweep-motor N --amplitude A` |
| Tuning: Measure step and frequency response | Step response and closed-loop response of one axis, with rise time, overshoot, settling time and bandwidth; below them the modes the machine reports over that axis's stroke, with the shaper frequencies dashed |
| Loop response: Measure the velocity loops | Measures every motor's velocity loop as `sim-cli margins` does (the same measurement, refined around resonances), in the background on a copy of the machine: a progress bar counts the points measured of those planned (the refinement adds to them), and "Cancel" stops it. Per motor (picked at the top): crossover, phase margin, gain margin and peak sensitivity, green where the loop is stable and red where not; a Bode plot of magnitude and phase with the open loop L, the closed loop T = L / (1 + L) and the plant from the motor's air-gap torque to its speed (in dB of 1 rad/s per N m: the mechanics with friction, without current loop, filters and delays), the phase margin marked at the crossover and the gain margin where the phase crosses −180°, the machine's resonances at the start pose as grey dotted lines, and the input shaper's frequencies (amber) and the notch filter's (pink) dashed where they are on; under it the Nyquist plot of L where \|L\| is at most 4, with the critical point −1 and the unit circle. With friction on, the plant leads at low frequencies: at a tenth of the rated torque the friction's bristles hold the axis like a spring (the single axis +47° at 10 Hz); without friction it lags by 90°, an inertia |
| Scope plots | One plot per quantity, one line per axis or motor; a motor has one colour in every plot of the app (the scopes, the operating points, the sweep, the runs). Setpoints are dashed in the colour of their actual value. Shared time axis and cursor; min, max, span and RMS per trace, the names in their colours below the plot (no legend over the lines); units switch to mm and µm by themselves unless rpm or mm is picked in the top bar. A long window is drawn with the lowest and highest sample of each of 3000 stretches, so a peak one sample wide still shows |

### Settings, shortcuts and where files go

**Settings** (the cog in the top bar, or Ctrl+,) has the text size from 85 % to 250 %, a second palette for colour blindness, the decimal
comma for other programs, and the folders. All of it is kept in `settings.toml`.

**Files.** Recordings go to `Kinematics Simulation` in your videos folder, exports and reports to the same name in your documents, as the
system names these folders; "Other folder…" picks one of your own for both, and "Back to the usual folders" undoes that. The file dialogs
start there, and a message about a written file has an "Open folder" button. A folder that cannot be written to is said, and nothing is
recorded. If the app is started from its own folder, as the installed shortcut does, a file name typed without a folder means your documents.

**Numbers.** In German the window shows a decimal comma. Every number field takes 1,5 and 1.5 in both languages, and thousands with a space
(1 234.5), or 1.234,5 and 1,234.5. What could be two numbers is refused with a message, and the old value stays: 1.234 in the
German window, 1,234 in the English one. Config and machine files, and "Set a value" with a list or a text, are TOML and keep the point. "Decimal
comma in CSV files and copied text" is for an Excel set to German: 1,5 and semicolons between the columns. A trace written like that is read again.

**Copying.** Ctrl+C, Ctrl+X and Ctrl+V work in every text field. "Copy table" under a table, "Copy" at the messages, and "Copy all values" and
"Copy values here" (right click on a plot) copy text with tabs, which a spreadsheet puts into its cells.

**Keys.** F1 lists them. In a text field the keys belong to the field.

| Key | Does |
| --- | --- |
| Ctrl+S, Ctrl+Shift+S | Save the config to its file; save it to another one |
| Ctrl+O, Ctrl+N | Open a file; New machine… |
| Ctrl+Z, Ctrl+Y or Ctrl+Shift+Z | Undo, redo |
| Space | Run or pause; while the timeline shows the past: play or stop |
| Esc | Close a dialog; else let go of what is picked |
| F1, Ctrl+, | Help, settings |
| Tab, Shift+Tab, Enter, arrows | To the next control and back, press it, change a slider |
| Left, right | One recorded picture back or on, with the mouse over the 3D view |
| X, M, F | Section, measuring tool, camera follows the tool: on or off |
| H, I, Shift+H | Hide the part clicked in the view, show it alone, show all again |
| Ctrl+E | Make a picture or video of the view |

**Without telling colours apart.** The verdicts carry a sign beside their colour (✔ passes, ⚠ close to its limit or to be looked at,
✖ over its limit), in the panels and in the 3D view. "Colours for colour blindness" picks ten colours that stay apart with red, green or blue
blindness as well, and puts a shape on every line of the plots and beside its name. Every control has a name for a screen reader
(tested in the panels' accessibility tree; not tried with a screen reader yet).

**After a crash.** What you changed and did not save is kept as a draft two seconds after you stop changing it, and every 15 seconds while you
go on. A proper end leaves none. After a crash the next start offers it: "Restore" opens the work as it was, not yet saved; "Discard" deletes
it; "Later" asks again next time. Your own file is never written to. A crash also writes a log with version, system, machine, the last
actions and where it happened; names of your folders are left out as far as possible, but read it before you send it to anybody. Drafts and logs are in the folder of the
settings, not in the one for exports ("Drafts and crash logs" in the settings opens it). A calculation that crashes in the background is told and logged,
and the app goes on. A crash inside a system driver leaves no log; the draft is there all the same.

**From a terminal.** `sim-app --help` and `sim-app --version` print and end. On Windows the app opens no console window; started from a terminal it
writes to that one. If it cannot start, it says so there, or in a message box where there is no terminal.

### Cursors, formulas and a window for the plots

**Cursors.** Tick "Cursors" in the scopes' bar: two lines, A and B, stand in every plot. Drag them, type their times, or right click a plot and take
"Cursor A here". Under each plot stand for each line the value at A and at B, the difference, the slope, and between the two the lowest and highest value,
mean, RMS and integral ("Copy table" beside the times takes those of all lines). They are worked out from every sample, not from the points drawn, with straight lines from sample to sample. While the
simulation runs the cursors stay at their times, and once these have left the window the figures are "–": freeze the scopes first.

An undefined sample breaks the line, including in the saved plot. If either cursor needs that sample for interpolation
or the interval crosses it, the figures show “–” and the copied cells are empty. With cursors off, the window statistics
use only finite samples. A gap here means a recorded invalid value. A longer interval between two valid timestamps still
uses linear interpolation.

**Formulas.** Tick "Formulas" and "Add a formula": a name and a text such as

```text
motor.a.torque * motor.a.speed
mean(axis.x.following_error; 1) * 1000
integral(max(motor.a.torque * motor.a.speed; 0))
```

"Insert" lists the functions and the machine's signals. There are `+ - * / ^`, brackets, `pi`, and `abs sqrt sin cos tan asin acos atan exp ln sign min max`,
by time `derivative` and `integral` (from the left edge of the window), and `mean(value; seconds)`, the mean over so many seconds about each
moment. Two values are parted by a semicolon. Signals are in SI units, whatever the plots show. The unit is worked out too: torque times
speed is W, its integral J. Metres added to newtons, or a function that does not exist, is an error named with its place, and marked in the text. A moment
without a value (the root of a negative number) is left out of the line. Formulas are kept in the settings for every machine; one that
names a signal the machine shown does not have says so and draws nothing. They are the last columns of "Export CSV".

**A window for the plots.** "Own window" in the scopes' bar moves the plots to a second window, for another screen. Everything in it works as
before. Closing it, or "Bring them back", puts them under the view again. While it is closed it costs nothing.

**Reading dense torque-speed charts.** Each time slice keeps paired observations at the lowest and highest speed and
torque in each group of samples. The display draws up to 4,000 points per motor and run, the PDF and SVG up to 800 per
series. The RMS marker uses all simultaneous samples before thinning. Hollow diamonds mark the smallest signed vertical
clearance to each drawn envelope, including the largest overrun. Lines are interpolated between plot vertices.
Use numerical checks for sizing. Zoom into at most 6,000 scope samples to see the original values.

**Inspecting motion.** X-ray marks actual tool samples with small crosses through parts. The 1:1 control resets
exaggeration. With "Draw less sharply when needed" on, the high-quality 3D view is drawn with fewer pixels while something moves
and the graphics card needs more than 90 % of a 60th of a second for a picture, by its own clock: 5 % fewer along
each axis after every eight such pictures, down to 55 %, and a step more again after 60 pictures that would leave it
room. Lamps, shadows and reflections stay as they are, so nothing jumps. When the
processor is what a picture waits for, fewer pixels would not help and nothing changes. At rest the view is drawn in full.
Simulation steps, recordings and export quality stay unchanged. The frame table counts misses of the 60 Hz budget and the longest consecutive run of misses.

### Build a machine without text

Start with "New machine…" and open "Schematic…" or "Build on in 3D". Both change the same machine file, and what you change in one is
in the other; Undo and Redo take back every step, and "Save as…" writes the file with its comments.

- **Schematic.** Drag boxes, zoom with Ctrl and the wheel. A box picked shows its values: numbers, what it is connected to, and for
  motors, gearboxes and drives the catalogue. "Add part" adds a box, "Add axis" a whole axis (belt, ball screw, rack or turning)
  with its motor, drive train, guide and body on the carriage you name, level or upright. "Save axis…" keeps an axis with all its
  values as a file, to put it on another machine ("From a file…").
- **In the 3D view.** A ball sits at the end of every straight axis. Pull it: the stroke goes by whole centimetres, stops at the
  farthest target of the cycle and catches at another axis's stroke; belt, masses and gains follow by the machine's
  [laws of size](machine-files.md#laws-of-size). Click a carriage, then "Add axis", to put one on it.
- **Half a machine.** While something is missing the last whole machine keeps running, and the box that lacks something is marked with
  what it lacks ("axis z has no drive").

An axis whose drive is shared with another (an H-bot, a T-gantry) cannot be taken off alone; deltas and scissor lifts stand alone
in a file, and an arm of joints grows and shrinks at its last joint.

### What the tool can do in a pose

"More…" on the view has "Tool can": speed, acceleration, force or stiffness. The blue body around the tool reaches as far in every
direction as the motors can in that pose at their highest speed and the highest torque they and their drives give (the drive's highest current counts), less what the gearing loses; the pale ellipse is the textbook's. A sentence says
how the ways compare. A flat body is a weak direction, and near a singularity the body collapses. `sim-cli capability <machine>
--pose 0.2,0.4` writes the same numbers. The body tells what the motors could do for a moment, without friction: what gearbox and belt
may carry and the heat are the verdicts' matter. Cable robots show speed and stiffness only.

### Guided lessons

"Learn: ten short lessons" above the machines of the simple mode lists ten short ones of three to five steps: axis and motor, gear ratio, inertia ratio, swinging belts, jerk and
shaper, feedforward, singularity, why parallel is fast, backlash, and why a motor gets warm. Each step runs the real simulation on
one of the machines, marks the parts it is about in cyan and shows the values it speaks of; the last step is a small task with a
slider. Your own machine is put aside while a lesson runs and is back when it ends. Every number a lesson claims is
recalculated by a test. A lesson is a file in `lessons/` with its texts in the app's language files (`lesson-<name>-...`).

### Modes, the coloured path, the workspace's quality and the error bands

**Modes at the pose** (top of the Tuning tab). "Find the modes" asks the machine for its modes at the pose its setpoint stands at and lists them: the frequency and damping the machine reports (the ones the input shaper takes; most machines take the drive as holding the motor, so these are the modes with the pulley held), the same mode in the linearised model, where the shape comes from, and the kinds of stiffness that hold at least 5 % of its strain energy (belt, gearbox, guide, frame, base, link). Where the machine gives a shape of its own (`Machine::mode_shape`, the lowest mode on most), that one is shown; for every other mode the shape is the eigenvector of the small-motion problem of the elastic model at that pose: the machine's equations are differentiated by central differences at rest, their torques held, its gears in contact (no play, lost motion or hysteresis: at rest a gear stands in its play, joined to nothing), on their K1 (a gear wound up by a weight stands on K2 or K3: the six-axis arm's lowest mode would come out at 9.1 Hz for the reported 7.1) and without friction, as the reported modes have them, with the rotors held (the states that move a motor's angle or speed kept at rest) or, for a single joint's two masses, free. Which of its modes is the reported one is told by the shape, not by the frequency: inverse iteration starts from the shape the machine reckons with itself (`Machine::mode_shapes`), and the mode it finds counts where at least 90 % of its kinetic energy is in that shape (the modal assurance criterion weighted with the masses, over the coordinates both have; on the shipped machines at least 94 %), it swings at all (a friction's slope at rest only damps) and its frequency is within 5 % of the reported one. Its own frequency and damping are in the column "Linearised". "None within 5 %" there says that the linearised model has no such mode at that frequency; the shape shown is then the one the machine itself reckons with. On the shipped machines that is the H4's tool turning on its amplifier's spring (76.46 Hz), a mode of that part alone with the slide held, while in the model at rest the tool stands in the amplifier's play. The winder's and the overhead crane's modes are given without shapes; those alone are matched by frequency. The stiffness shares come from the reported frequency: each kind's stiffnesses in the config are made 10 % stiffer and the share is twice the change of ln f over ln 1.1 (Rayleigh), so they add up to 1 where every stiffness the mode lives in is one of these kinds. "Show" swings that mode in the 3D view, at one swing a second and as large as the exaggeration slider says, with its frequency by the tool; "Show" again goes back to the machine's own mode. On the single belt axis the two-mass mode (carriage against pulley and rotor) comes out with the frequency and the motor-to-carriage amplitude of the hand calculation of three masses on two springs (`the_belt_axis_two_mass_mode_has_the_hand_calculated_shape`). The same as CSV: `sim-cli modes MACHINE --shapes` writes per mode the reported and linearised frequency and damping, the shape's source (`machine`, `linearised` or `none`; the linearised frequency and damping are empty where that model has no such mode), the stiffness shares and the shape, per state its real and imaginary part.

![The mode list on the T-gantry, its second mode swinging](images/app-modes.png)

**The path coloured by what happened on it** (Path tab, under the planned path's plot). After "Plan, run and analyse", "Path coloured by" colours the path the analysis ran in the 3D view along its length, once per millisecond at the tool's place: by the path error (the distance to the path the analysis measured, the values of `path_error_series`), the tool position error (to where the plan is at that moment, [as defined](model-reference.md#tool-position-error)), the speed, each motor's utilisation (its torque over what its drive gives at that speed, 100 % on the torque-speed curve) or the highest belt tension. The scale shows the lowest and the highest value along the path, the worst point is marked red in the view, and its button reads out every quantity there; the slider "Along the path", or a click on the path in the 3D view, reads them out at any other point, marked cyan. "nothing" draws the planned and the travelled path as two plain lines as before.

![The corner path on the T-gantry coloured by its path error, the worst point read out](images/app-coloured-path.png)

**Workspace map by acceleration** (Path tab). The map, for every machine that tells the condition number of its kinematics (the deltas, the parallel SCARA, the arms in tool space, the hexapod, the cable robots; the linear delta since 15 November 2026), is coloured by the condition number or by the largest acceleration the motors can give the tool there in its worst direction: with T = A a + g the rigid model's motor torques, motor k holds |g_k| + |A_k . d| a, over what its gearing passes on, up to the highest torque it and its drive give, so the acceleration in every direction is the smallest (T_peak,k - |g_k|) / |A_k| (the weight is held). Dark where the machine does best, light where it does worst, for both. The pointer shows both numbers. `sim-cli workspace MACHINE [--z V] [--points N]` writes the map as CSV: the first two axes, condition number, whether the machine goes there, acceleration in m/s². `--report FILE.pdf` (or .html) writes the share of the travel range reached, the worst condition number and the least acceleration; Python has `workspace`, MCP `workspace_map`. The slice is at `--z`, the value of the third axis in its unit (a `--z` outside its range is refused), named on the error stream (`Workspace map: the slice at ry = 0.0000 rad` on the tripod). The two columns carry the axes' ids, with the unit where it is not m: `x,y` on a machine moving its tool in x, y and z, `z,rx_rad` on the tripod, whose map is its height against a tilt (before 13 December 2026 those columns were called x and y, and `--z` a height). The map's other axes (beyond the first three) stand at the middle of their ranges, as the app's (`shapes::slice_pose`). At the linear delta's centre both numbers are those of the hand calculation (`the_workspace_map_has_the_hand_calculated_condition_and_acceleration_at_the_linear_deltas_centre`).

![The linear delta's workspace map by the acceleration in the worst direction](images/app-workspace-acceleration.png)

**Error bands drawn on the traces** (Analysis tab, under the bands' table). "Run the bounds" runs the cycle with each bounded value at its low and at its high bound, one at a time (as `verdicts --bands` does; a bound whose low is its high runs nothing), keeps each motor's torque and following error and each belt section's tension, and draws per signal the envelope of those runs, from the lowest to the highest value at each millisecond, as a grey band under the nominal trace. Their operating points are drawn as a grey cloud under the cycle's own on the torque-speed charts. The bands are of the bounds one at a time, not of the samples (`--samples`).

![Torque, following error and belt tension of the single axis with the envelope of its bounds runs](images/app-bands.png)

The right panel scrolls as a whole, and each of its parts (Scopes, Config file, Analysis, Effect views, Motor search, Path, Trace, Frequency response of the mechanics, Tuning) folds away under its heading. A part opens by itself when its result arrives. The tables are laid out for the panel's default width: long names wrap, and numbers have four digits.

The buttons of these parts run in the background on simulations of their own, with the config as it is at that moment; a spinner stands in for the button meanwhile, with a bar of the runs done of those planned (it grows as the job plans more) and a "Cancel" button. Cancelling stops the job within the time of the runs already started (a single simulation run is not interrupted, the motor search's and the kinematics comparison's candidates included), says so in the message strip, and leaves the earlier results as they were. Switching the machine and opening another config or machine file cancel the jobs under way in the same way; an edit of a parameter does not, since the result is still shown, marked as computed for an earlier configuration. A cycle analysis or a run of the checks with bands that leaves a value that is not finite (the loop is unstable or diverges, or a winding heats up without end) says so once in the message strip. The running machine is not disturbed. A result is not redone when a parameter changes afterwards. It is marked "computed for an earlier configuration" instead, and nothing of it is applied to the changed config: "Apply these settings", "Use" and the run of a planned path answer with a message then (take the change back, or compute again). Naming a motor with "Use" does not outdate the search it came from, so another row can be tried after it; naming an axis of the axis search does, as the search ran on the config's own axis otherwise.

A file that is missing or cannot be read, a line of it that cannot be read, a supply the catalogue does not have and a search that finds no motor, or no gearbox of the series that fits one, are answered under Messages. So is a path that the machine cannot run because it has moved since the plan was made, or is busy.

A drive that trips on DC link overvoltage is reported under Messages, once per trip, for the running machine and for an analysed cycle or path. "Enable drives" brings the drives back.

What the running machine does with a change:

- A changed `gearbox.ratio` or `geometry.pulley_radius_m` rebuilds the machine's state at the tool's pose and speed, with belts and gears as they are at rest there. The belt tensions stay within some percent of what they were. The linear delta keeps its belts' stretch, its couplings' torque and its guides' friction as they were instead: at speed its belts carry 34 N more than at rest. So do, on a changed ratio, the arms, the slides and the other machines of driven joints: their gears' twist, a mast's lean and the links' bend stay as they are, and only the motors take on the new angle (the stacker crane's mast, set upright on the way, swung anew by 0.43 mm).
- A change to the input shaper (its switch, frequency, damping, or following the pose) is taken when the planned motion next stands still, so the setpoint does not jump. A cycle without a dwell and without a gripper action never stands still; there the change waits for Stop.
- A cycle that loses segments while it runs goes on within the segments it has.

Messages: one that only repeats the last one is not added. If the simulation or a background computation ends unexpectedly, a message says so; choosing the machine again starts the simulation anew. If the window stalls for more than ten seconds of simulated time, the scopes lose the samples before that.

Limits for this task:

- The app starts with the machine's default config; another one, such as the EXCT-30 config `crates/machine-t-gantry/exct-30.toml`, is opened under Config file. Values are changed with `--set` at the start or in the parameter panel.
- A number of a named part that is changed in the parameter panel is overwritten again.
- Not in the app, only on the command line: a sensitivity run over tables without `[bounds]`.
- The search table shows the tightest check only; peak torque and winding rise of a candidate are in `sim-cli search`, or in the cycle analysis after "Use".
- File names of paths, traces and measured frequency responses are typed; only the config file has a file dialog. A relative name is relative to the directory the app was started in.
- The lines of the planned and the travelled path in the 3D view were not checked on screen by a person.
- A path is analysed from where the machine stands when the button is pressed. A machine that is moving then will refuse the run.
- The base time step `sim.dt_s` cannot be changed while running.
- The mouse handling was not checked by a person. Screenshots of the window in both languages were.
- Desktop only.

## Check a result and reproduce it

```text
sim-cli inventory single-axis --out inputs.csv
sim-cli verdicts single-axis --evidence checks.toml --out checks.csv
sim-cli numerics single-axis --converge 0.01 --out convergence.csv
sim-cli uncertainty single-axis --sigma drive.kv_1_s=0.01 --sigma drive.velocity_kp_nm_s_rad=0.00001 --correlation drive.kv_1_s,drive.velocity_kp_nm_s_rad=-0.5
sim-cli analyze single-axis --balance balance.csv
sim-cli report single-axis --numerics --out study.pdf
sim-cli faults single-axis --campaign --category 1
sim-cli stop single-axis --gear-envelope --points 8
sim-cli margins t-gantry --corners belt.damping_n_s_m,belt.stiffness_ea_n,gearbox.stiffness_nm_rad
```

The app records its cycle plot during the same simulation that computes the loads. For repeating cycles it shows the second pass at approximately 1 ms intervals. Thermal convergence can require more passes for the reported limits. A configured path records its own trajectory including the final rest. A drive trip retains the diagnostic peaks without saving a partial cycle.

* `inventory` lists individual numbers and switches, including list indices, after catalogue resolution. Tags on a list apply to every element. The columns `low` and `high` are the declared bounds of scalar inputs. A value within them can still be wrong. To audit the source files, run `cargo run -p sim-components --example source_inventory > inputs.jsonl` in a checkout. The records cover numerical inputs, annotations, candidate code lines for review and the maintained register of assumptions. Code hits require human interpretation.
* `verdicts --evidence checks.toml` adds `--numerics` automatically. The record keeps each nominal result at full precision, its unit, limit source, notes and numerical error, the input provenance, effects left out and reasons for missing checks. `failed` takes precedence over `open`. Both give exit code 1. An empty set, a missing applicable check or an unresolved pass stays open. `model_pass` covers the model and checks actually run. It gives no empirical validation. `--bands` adds the ranges over individual bounds or samples. The numerical error applies only to the nominal run. `--worst` needs a separate command. Use `bundle` to include input files.
* `numerics --converge 0.01` keeps the controller clocks and halves the mechanical and electrical integration step. It compares three successive levels, checks the effect of taking every second sample and reports the finest run. The stopping target is an estimated error of at most 1 % for every result and an unambiguous limit decision. A zero needs zero absolute error. At most five halvings and 1000 substeps are allowed. An unresolved row gives exit code 1. Richardson extrapolation requires a consistent order near four. The alternative spread of runs and the encoder floor are empirical indicators.
* `uncertainty` takes user-supplied standard deviations in the units of the keys. The numbers above only illustrate the syntax. Omitted correlations are zero. With the correlation matrix R and signed responses g per standard deviation, the standard uncertainty is √(gᵀRg). The program rejects inconsistent matrices. Each column uses the central difference at half a standard deviation. Compare it with the difference at a full standard deviation in `slope_change` and check the midpoint shift in `curvature`. Discontinuities, contact changes and nearly flat derivatives can make this approximation unreliable. Use a sweep as well. A missing response stays unresolved.
* `--balance` reports energy residuals, changes in momentum and angular momentum, and the impulse on the support derived from external forces and gravity. The frame origin defines the moments. A changing mass or compliant base prevents a fixed-frame support result. The first-moment residual compares ∫p dt with the change in ∑mr. Neither the support impulse nor a small residual independently validates a real machine.
* `faults --campaign` runs each brake, selected encoder and sensor failures and bus faults separately, at full severity from startup. The intermittent PLC case alternates equal windows of slow and normal service. Frame jitter uses the configuration. The output retains refusals. `stop --gear-envelope` repeats all three stop categories at velocity and energy maxima and on the specified grid. Add `--bands` for individual bounds and `--corners` for simultaneous endpoints of two to six selected parameters. The largest observed torque and least reserve can occur in different runs. Missing emergency ratings remain undecided.
* `margins --corners` includes the individual bounds, the named corners, all poses and payload states, with friction as configured and also off. `tune --bands` verifies and, if necessary, reduces gains after the nominal search. `tune --corners` adds the joint endpoints to that verification. The results only cover the evaluated states. For a reproducible archive use `bundle` and verify it with `rerun`. To limit automatic parallelism set `SIM_ANALYSIS_THREADS` to a positive integer before starting the process. The desktop app sets its own budget.

### Milling: force, power and chatter

`sim-cli milling --study examples/milling/slot-7075.toml --chart chart.csv`

says what a cut takes from the spindle and from which depth it chatters. The study file names the tool, the cut, the
material's force coefficients (as Ktc and Kte, or as Kienzle's kc1.1 and mc) and the response of the tool's tip along
the feed (x) and across it (y): modes, or a CSV from an impact test with the columns
`frequency_hz,real_m_n,imaginary_m_n`. No material's value is built in, and each needs its source.

- `mean_force_along`, `mean_force_across`, `peak_force`, `mean_torque`, `peak_torque`, `power`, `removal`: the cut with a
  tool that does not vibrate. `[spindle]` with `torque_nm` and `power_w` has the last torque and the power judged.
- `depth` against its limit by the averaged coefficients (Altintas and Budak), and `depth_in_time` against the limit
  worked out in time, tooth by tooth. For a slot the two agree. For a narrow cut trust the second: the first misses the
  chatter that repeats every second tooth. A failing depth makes the exit code 1.
- `best_speed` and `depth_limit_there`: the chart's speed that takes off the most without chatter.
- `--chart` writes the limit for every speed of `[chart]`.

With a machine and `--along` or `--across`, how that machine gives way at its tool, its control loops closed, is added
to the tip's response:

`sim-cli milling t-gantry --study cut.toml --along x`

That matters where the machine's own modes lie near the teeth's frequency, so for a robot or a light gantry with a slow
spindle; the 4 kHz modes of a small end mill do not see it. `depth_in_time` needs modes alone and is left out then. The
machine's own cycle under the cutting force is another question: put the mean force into its `[process]` table.

Measured against (nothing fitted): a slot in 7075-T651, least depth 0.38 mm worked out, 0.30 mm measured, chatter
frequency within 2.6 % ([validation](validation.md#milling)). Leave a margin of that size. Not in the model: the spindle's
modes changing with its speed (the lobes of that measurement stand 2 to 5 % lower in speed) and the flank's rubbing,
which steadies slow cuts.

### Component studies from a cycle

`sim-cli component single-axis --study examples/component-study.toml --out parts.csv`
runs the configured cycle, then the 17 component cases in the [worked example](../examples/component-study.toml).
Copy the tables you need. Give each a distinct `id`, its `model`, a `source` naming the test, drawing or data sheet
and all of that model's inputs in the indicated units. The example constants are chosen for hand calculation.
The command rejects duplicate identifiers, missing fields, unknown fields, wrong signal units and non-finite results.

A number can instead name a cycle quantity in quotes. Use `cycle.duration` (s), `belt.min`, `belt.max`, `bearing.peak`
(N, where reported) and `motor.0.peak`, `motor.0.rms`, `motor.0.speed` (N m and rad/s, or N and m/s on a linear
motor). Motors are numbered from zero. The same prefix takes `current` (RMS A), `winding_rise`, `housing_rise` (K),
`energy_in` and `regenerated` (J). Check availability and the underlying model switches before interpreting a zero.
Each CSV row carries the resolved inputs, source, SI unit, equation and status `unvalidated`. Use
`sim-cli bundle result component single-axis --study examples/component-study.toml --out parts.csv` followed by
`sim-cli rerun result` to archive and compare the numerical output.

| Model | Scope |
| --- | --- |
| cantilever | Bare uniform beam under small deflections. Static tip load and torque, up to 32 clamped-free bending and circular-shaft torsion modes. Shape at the requested station relative to the tip. No tip inertia or shear deformation. |
| span | Instantaneous tension and pinned span modes with distributed bending stiffness. The input line density is per current length. A slack span has no reported frequencies. |
| rotor | Couple from precession of an axially spinning rigid rotor and the corresponding bearing force pair. |
| friction, grip | Static threshold, Stribeck sliding force or slip following a step in load. Positive relative acceleration drives slip in the positive direction. Slip stops being tracked at the jaw edge. |
| mesh | One harmonic of stiffness at a specified mesh phase, flank play, work rate from the change in stiffness and the loop area of a parallel spring-slider over a symmetric twist cycle. |
| bearing, electric | Running loss terms at a specified operating point. Viscous drag uses a reference torque. Electrical loss uses equivalent resistances for the given current convention, fixed flux and energy per switching event. |
| ball_bearing | Rolling, sliding and contact seal friction by the published SKF model, from the series, size, loads, speed and grease. Deep groove (`series` such as "60", "62", "63", "618") and single-row angular contact bearings ("72B", "73B", "72AC", "73AC", "angular"). `seals` is "none", "RSL", "RSH" or "RS1" (both sides). Grease or oil-air only, no oil bath drag. `radial_n` and `axial_n` act on this one bearing. |
| guide | Drag of a profile rail guide, the makers' μW plus the seals of its carriages. The catalogue prints the seal drag (`seal_drag_n` in the guide tables). Below a tenth of the static rating the grease outweighs μW. |
| tooth_mesh | Load-dependent loss of an involute pair (`mate = "wheel"`) or of a pinion on its rack (`mate = "rack"`): Ohlendorf's loss factor times Schlenk's coefficient of friction. Without bearings, seals and churning. |
| thermal_pair | Two insulated bodies with constant capacities and conductance. Linear modulus and expansion over the supplied temperature interval only. |
| gas, oil | Closed polytropic gas and local hydraulic chamber dynamics with entrained gas and leakage. Absolute pressures. No results below the specified vapour pressure. |
| stop | Constant approach acceleration up to contact, then free compression against a spring and damper. Separation at zero force. Rebound is unavailable if the stroke runs out. |
| fit, wear | Worst radial fit with symmetric dimensional limits and tilt. Uniform Archard wear and one constant-amplitude damage fraction on the supplied power-law curve. |

These are separate component calculations. They do not feed a second load into the machine solver.
To use a computed friction in a machine, enter it in the config's own field, such as `slide.friction_coulomb_n` or
`rack.efficiency`, and name the study as its source. Combining
independent cycle peaks does not establish that they occur together. The reported stress range, wear parameters,
material law range and component identification need independent evidence.

### Comparing engineering choices

~~~text
sim-cli search single-axis --series 1FK2104 --alternatives shortlist.csv --out candidates.csv
sim-cli from-cad assembly.step --mates-m 0.0001 --out fits.csv
sim-cli project history examples/project --out history.csv
sim-cli why single-axis --set mass.payload_kg=30 --responses trials.csv --out cycle.csv
~~~

* `--alternatives` keeps the nondominated passing configurations with complete objectives. It minimises installed mass, cycle energy and duration. Add `--prices FILE` to include price and exclude unpriced rows. The last score is the largest normalised distance to the best of each objective. Inspect estimates and the full candidate table before selecting a drive.
* `--mates-m` gives a search tolerance in metres. Inspect the indicated shaft and bore in the CAD tab. Axial overlap and radial clearance are geometric evidence only. A matching pair could also be fixed. A changed geometry prompts before discarding assignments. Check the STEP units and any box approximation for an open solid.
* `history FOLDER [BASE]` compares today's resolved parameters, by default to the first variant. An empty field marks an absent input. The project log is separate and in file order. It does not reconstruct past files. The app shows the differences under the variant table. Missing ratings and checks left to a separate stop study can leave a result open. An offer with open requirements does not pass.
* `--responses` compares the same failed check and motor across completed single-change trials. Review both limits, the individual check and the whole cycle. In the 30 kg example a belt section goes slack (`belt-least-tension`), and none of the single changes tried, less speed, acceleration or jerk among them, prevents it: the cycle still fails. This measures a response in the model. It cannot prove the cause of an observed fault.

### Signal contract and inspection views

~~~text
sim-cli run single-axis --channels signals.toml --every 16 --time 0.1 --out samples.csv
sim-cli run single-axis --expect-channels signals.toml --every 16 --time 0.1 --out repeat.csv
~~~

The TOML file binds ordered signal IDs, units, label keys, the resolved configuration hash, base step, stride and sampling period. A mismatch stops the second command before it opens the output. Index zero is time. Output indices match the FMI value references, with independent time implicit in FMI 2. A communication step can cover multiple base steps. A matching interface establishes compatibility. Use the source record and a bundle to identify the build, inputs and commands.

Open the additional view controls for the following inspections.

* Use **Engagement** to see a rotating witness, belt wraps and the geometric pitch point. Tooth ticks require a known tooth count. These are schematic indicators. Flank shape and local contact pressure are outside this display.
* **Load path** draws paired axial stress arrows at the member ends. Tension points outwards and compression inwards. Forces in N and moments use the separate force overlay. The thermal and stress keys grow brighter with increasing values. Grey indicates no model data. The energy diagram gives average power in W over the analysed cycle, including returned energy. Percentages require positive net supply.
* **Pull out** translates a group along an axis. A reference line indicates the installed position. Measurements restore that position. The section can follow the tool at a signed offset. The inset follows the same simulated instant from four directions. The mode view can hold a selected phase. Azimuth runs from +x towards +y. Vertical lines have no azimuth. Mesh measurements are subject to tessellation and displayed deformation.

## Shaft attachments, force paths and numerical evidence

Start with the [single axis](../crates/machine-single-axis/default.toml). Append the
[attachment example](../examples/coupling.toml) to a copy and save it as `axis-load.toml`.
The example deliberately uses synthetic parameters. Check the actual geometry, material,
support, excitation, duty and temperature range before replacing an actual load. A load
already present on the machine would count twice.

```sh
sim-cli inventory single-axis --config axis-load.toml --missing
sim-cli run single-axis --config axis-load.toml --cycle --time 0.1 --channels channels.toml --out trace.csv
sim-cli verdicts single-axis --config axis-load.toml --evidence checks.toml
```

- Add `--errors errors.csv` to compare each emitted signal at its own instant at the configured step and at three fixed resolutions. This measures integration sensitivity. Peaks between samples and model bias remain outside its scope.
- `inventory --missing` compares numeric entries to the registered template, including optional
  examples. It can read an incomplete file. A clean comparison alone says nothing about whether
  the chosen model includes every relevant effect. Construction checks required effect parameters.
- Add a `[[validity]]` table for each documented calibration interval. Give `path`, inclusive
  `min` and `max`, and a nonempty `source`. Use the config's units. These are validity limits.
  The intervals in `[bounds]` describe input variation. An out-of-range resolved value stops the run.
- Each `[[coupling]]` connects one additional load to a motor counted from zero. Specify `source`,
  `motor`, `radius_m` (m/rad, or 1 for a linear motor), `mass_kg`, `stiffness_n_m` and
  `damping_ns_m`. Every entry in `[coupling.effects]` has an `enabled` switch. Omit unused elements.
  Reaction torque acts at every integration stage, including coasting. Changing an attachment or
  the layout of an explicit field path requires reopening the model. The equations are in the
  [model reference](model-reference.md#shaft-attachments).
- An attachment starts in static equilibrium: an `alignment.offset_m` or a charged cylinder gives no
  torque step at t = 0.
- `modes` lists the attachments' own frequencies with the rotors held, `linearise`, `margins` and
  `coupled-margins` have their states, and the plan, the feedforward and `capability` their inertia.
  The brake checks and `safety` add the steady load of a cylinder and of `grip.external_n`. Friction, drag and
  the generator are left to the drives' loops: neither the plan nor the feedforward knows them.
  The acceleration and workspace maps leave attachments out.
- The times of `grip` (`close_s`, `release_s`) count from the start of each pass of the cycle, warm-up passes
  included, or from the start of a path. `release_s` must be at least `close_s` + 2 `ramp_s`. A grip
  still closed when its pass ends opens within `ramp_s`. With `carry_over = true` it stays closed until its `release_s`,
  into the next pass. A pass that ends before `close_s` is an error.
- `damage` needs `specific_sliding`: how far the flanks slide per metre they roll (no unit, 0 to 10; 0 at the pitch
  point, larger towards tip and root). `max_wear_m` and `max_damage` are optional limits for
  the wear depth and the damage index over `ratings.required_life_h`: `verdicts` judges `attachment-wear` and
  `attachment-damage` against them, and lists them as not judged without a limit.
- In the app, enable axial forces for the signed force in each `[[field_path]]`. Specify the
  ordered `parts`, their zero-based occurrence `indices`, and a series `force_signal` in N.
  Only use an equal through-force where there is no intervening branch, inertia or external load.
  The temperature view also accepts a homogeneous bar with insulated sides, uniform heat per metre
  and two absolute end temperatures in K. The colour shows the rise above `reference_k`.
  It is a steady one-dimensional solution at the current end temperatures. The drawn centreline
  locates the samples. The configured length enters the equation.
- Inspect `coupling.0.valid`, the net shaft work and the cycle energy balance. The attachment's
  work includes energy stored and passed on. Summing its internal losses into that balance again
  would double count. `coupling.0.stored` and the loss signals close the attachment's own ledger.
- Stiff parts are integrated in finer steps by themselves, up to 256 parts of a step. A stiffer one is
  refused with `error-coupled-step`. A run that leaves the range of a temperature, pressure, volume or damage index,
  that makes energy from nothing or comes to a value that is no number has no result: every
  command ends with exit code 2 and names the attachment, the value and its range. `run` keeps the rows up to there.
  Machines without attachments have the last two checks as well.
  Reduce the step and repeat near reversals, impacts or stiff contacts: a stable run is not yet an exact one.
- For each nominal cycle figure and check, read `numerical_method` and `sampling_error` beside
  the value and its unit. `unchanged` means equal sampled runs. `richardson` uses the observed
  order, `spread` uses the observed variation and `unresolved` means the runs could not decide.
  `not_evaluated` indicates absent evidence. `run_has_uncertain_inputs` refers to the whole run.
  `empirical_validation` requires separate measured data. A stable numerical value can still
  describe the wrong machine.

Use `bundle` and `rerun` for repeatable CLI runs. Keep the input tree self-contained.
The manifest records input checksums and a time for dated outputs. Project operations are limited
to `check`, `history` and `offer`. Preserve the original bundle independently to detect tampering.
For concurrent native analyses, set `SIM_ANALYSIS_THREADS` per process and
`SIM_ANALYSIS_TOTAL_THREADS` consistently across processes sharing the temporary directory.

For STEP assemblies, `sim-cli from-cad assembly.step --connections-m 0.0001` groups solid
occurrences connected by candidate cylinder pairs or overlapping opposing faces. The smallest
solid index names a group. Inspect the contributing faces in the CAD tab. Axial stops, radial
interference and plane contacts are hypotheses. Confirm the joints, limits and load paths before
building a machine. Truncated searches report an incomplete result.
