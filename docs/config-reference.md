# Config reference

One TOML file per machine. Units are in the key names. The key list below was generated from the three shipped configs, so every key they have is here:

| Short | File | Machine |
| --- | --- | --- |
| T | [`crates/machine-t-gantry/default.toml`](../crates/machine-t-gantry/default.toml) | T-gantry, made-up mid-size machine with real parts: Siemens 1FK2104-4AF, gearbox NRB080-04-5, drive 6SL3210-5HE10-4UF0, belt AT5-25 |
| E | [`crates/machine-t-gantry/exct-30.toml`](../crates/machine-t-gantry/exct-30.toml) | T-gantry: Festo EXCT-30 with Siemens 1FK2205-4AF. Each value marked `[catalogue]` or `[estimate]` in the file |
| S | [`crates/machine-single-axis/default.toml`](../crates/machine-single-axis/default.toml) | Single belt axis with the T-gantry's motor, gearbox, drive and belt |
| D | [`crates/machine-delta-d3/default.toml`](../crates/machine-delta-d3/default.toml) | Delta picker D3, sized like the Autonox RL3-1200-3kg with Siemens 1FT2105-4AF (the 1FK2105-4AF Autonox names, as a 1FT2 for the SP100 precision gearbox). Each value marked `[catalogue]` or `[estimate]` in the file. Its keys are in [their own section](#delta-picker-d3) |
| D2 | [`crates/machine-delta-d2/default.toml`](../crates/machine-delta-d2/default.toml) | Planar delta picker D2, sized like the Codian D2-800-S020 with Siemens 1FT2105-4AF and the SP100 gearbox. Each value marked `[catalogue]` or `[estimate]` in the file. Its keys are in [their own section](#delta-picker-d2) |
| Parallel SCARA | [`crates/machine-parallel-scara/default.toml`](../crates/machine-parallel-scara/default.toml) | Parallel SCARA: the D2's five-bar in the horizontal plane with a Z stroke on a ball screw and a tool turn at the plate. Each value marked `[catalogue]` or `[estimate]` in the file. Its keys are in [their own section](#parallel-scara) |
| C | [`crates/machine-delta-d3/conveyor.toml`](../crates/machine-delta-d3/conveyor.toml) | The D3's default with a [`[conveyor]`](#conveyor) table: it picks from a belt conveyor instead of running the Adept cycle. So do the conveyor examples beside the T-gantry's, the D2's, the D4's and the linear delta's defaults (`crates/machine-t-gantry/conveyor.toml`, `crates/machine-delta-d2/conveyor.toml`, `crates/machine-delta-d4/conveyor.toml`, `crates/machine-delta-linear/conveyor.toml`) |
| D4 | [`crates/machine-delta-d4/default.toml`](../crates/machine-delta-d4/default.toml) | Four-axis delta picker D4: the D3 with a turning tool on a telescopic shaft, sized after the ABB IRB 360 with its fourth axis. Each value marked `[catalogue]` or `[estimate]` in the file. Its keys are in [their own section](#delta-picker-d4) |
| H4 | [`crates/machine-delta-h4/default.toml`](../crates/machine-delta-h4/default.toml) | Quattro-type four-arm delta H4: four arms at 90°, a plate in two parts that slide against each other and turn the tool through a rack, a pinion and a gear stage; sized near the Omron Quattro s650H class (1300 mm across, 6 kg) with Siemens 1FK2105-6AF. Each value marked `[catalogue]` or `[estimate]` in the file. Its keys are in [their own section](#quattro-type-delta-h4) |
| L | [`crates/machine-delta-linear/default.toml`](../crates/machine-delta-linear/default.toml) | Linear delta, sized like the Festo EXPT-95 with Siemens 1FK2205-2AF. Each value marked `[catalogue]` or `[estimate]` in the file. Its keys are in [their own section](#linear-delta) |
| H | [`crates/machine-hexapod/default.toml`](../crates/machine-hexapod/default.toml) | Hexapod on six electric cylinders, generic proportions with Siemens 1FK2105-4AF. Each value marked `[catalogue]` or `[estimate]` in the file. Its keys are in [their own section](#hexapod) |
| TR | [`crates/machine-tripod/default.toml`](../crates/machine-tripod/default.toml) | Tripod (3-RPS tilting table) on three electric cylinders, generic proportions with Siemens 1FK2104-4AF and Hiwin 20-10K3-FDC screws. Each value marked `[catalogue]` or `[estimate]` in the file. Its keys are in [their own section](#tripod) |
| HR | [`crates/machine-hexapod-rotary/default.toml`](../crates/machine-hexapod-rotary/default.toml) | Hexapod on six cranks (6-RSS), a small motion base with Siemens 1FT2104-5AF and SP100-04-50. Each value marked `[catalogue]` or `[estimate]` in the file. Its keys are in [their own section](#hexapod-with-rotary-actuators) |
| CP, CS | [`crates/machine-cable-robot/config/`](../crates/machine-cable-robot/config/) | Planar (4 cables) and spatial (8 cables) cable robots, generic proportions with Siemens 1FK2105-4AF. Each value marked `[catalogue]` or `[estimate]` in the file. Their keys are in [their own section](#cable-robots) |
| W | [`crates/machine-wafer-handler/default.toml`](../crates/machine-wafer-handler/default.toml) | Wafer handler: an R-theta-Z arm of two equal links in the horizontal plane, its forearm and effector coupled to the shoulder by bands at 2:1 and 1:2, on a column that turns and lifts; sized as an atmospheric handler for 300 mm wafers with Siemens 1FK2103-2AH. Each value marked `[catalogue]` or `[estimate]` in the file. Its keys are in [their own section](#wafer-handler) |
| OC | [`crates/machine-overhead-crane/config/crane.toml`](../crates/machine-overhead-crane/config/crane.toml) | Overhead crane of 250 kg: bridge, trolley and hoist on Siemens 1FK2104-6AF and 1FK2106-4AF with S210, the load swinging on an elastic rope. Each value marked `[catalogue]`, `[estimate]` or `[hand]` in the file. Its keys are in [their own section](#overhead-crane) |
| MT | [`crates/machine-mover-track/default.toml`](../crates/machine-mover-track/default.toml), [`flying.toml`](../crates/machine-mover-track/flying.toml) | Six movers on a closed track of two 1 m straights and two 180° clothoid curves, sized as a Beckhoff XTS (AT2000 modules, AT9014 movers); `flying.toml` runs its flying-process cam. Each value marked `[catalogue]` or `[estimate]` in the file. Its keys are in [their own section](#movers-on-a-closed-track-machine-mover-track) |
| ST, IL | [`machines/stepper-axis.toml`](../machines/stepper-axis.toml) and [`stepper-servo-axis.toml`](../machines/stepper-servo-axis.toml), [`machines/induction-lift.toml`](../machines/induction-lift.toml) | Machine files with a stepper motor (a NEMA 23 stepper on a small belt axis, and a Festo EMMT-ST under control on the same axis) and an induction motor (a 1.5 kW four-pole motor on a frequency converter, gearbox 10, vertical belt lift). [estimate] values. Their own keys are in [motor kinds](#motor-kinds) |

The **In** column says which configs have the key. "T E" means the key exists on the T-gantry only; "S" on the single axis only; "E" in the EXCT-30 config only. A key marked for one machine is not read by the other.

The **Source** column says where a value of this kind normally comes from:

- *datasheet*: published by the vendor of the part
- *estimate*: not published; a guess of the right order, to be bounded in `[bounds]` and replaced by a measurement
- *measurement*: can only be had from the machine
- *choice*: a setting, not a property of the machine

The config itself is the authority: every number in a shipped one has a tag in its comments that says which it is
(`[catalogue]`, `[derived]`, `[cad]`, `[requirement]`, `[chosen]`, `[estimate]` or "placeholder", see
[where a value comes from](integrations.md#where-a-value-comes-from)), and a test refuses one without.

## Rules

- `format_version = 1` is required. An older file is read as this version writes it: values that got a new name are renamed, ones no longer
  used left out, ones the machine has come to need set to what the simulation did before, and each change is named on the error stream.
  `sim-cli upgrade FILE` writes the file in its new form, comments kept. A file of a newer version is refused: update the program.
- A config has to be complete. There are no built-in defaults for a missing key: a key that the machine reads and the file lacks is refused (`Configuration value is missing: ...`). Only `[ratings]` entries, `[parts]`, `[bounds]`, `obstacles`, `[conveyor]` and `drive.braking_module` (off) may be left out, and `effects.thermal_warm_start` and `effects.drive_current_limit` (off: a config written before 13 November 2026), and `effects.field_weakening`, `drive_overload`, `motor_thermal_nodes`, `iron_loss`, `magnet_temperature` and `braking_resistor_heating` (off: a config written before 14 November 2026), whose keys are read only with them on, and `effects.drive_monitoring` (off) with the `[drive]` keys from `fault_reaction` to `torque_band` (the values of the shipped files).
- A config file (`--config`) may not have a key that the machine's default config lacks: it is refused by name (`Configuration has a value this machine does not know: ...`), so a misspelt key cannot pass for the default's value. `[bounds]` has its own check, and `ratings.pulley_max_torque_nm` is the one rating no default config has, and `[conveyor]` the table none has. A name in `[parts]` has to be text.
- `--set path=value` and the app's parameter panel can only change values that exist, and cannot change their type. An integer is accepted where a float is expected. Whether a key is a count or a float is the type it has in the machine's built-in config, not how the number was typed: `carriage_kg = 4` in a file is the float 4.0 (so `--set mass.carriage_kg=4.5` and bounds such as `[3.5, 5]` work), while counts (`sim.substeps`, delays in cycles) are integers and take whole numbers only. A table set as a whole (`--set "start={pose=[0.1]}"`, a Python `cfg["start"] = {...}`) has its keys checked like a file's: a key the config lacks is refused by name, with the nearest key named. A machine file (TOML or JSON) takes the type from the registered machines' tables, so a JSON file's `4` for a float key is 4.0.
- Most physical values must be strictly positive (masses, radii, stiffnesses, cycle times, friction levels). A zero there is refused as out of range.
- Values that may be zero must not be negative: the payload, dampings, viscous and shaft friction, backlash, belt pretension and belt mass, the gearbox's inertia, idler and cable chain values, feedforward factors, the blend time, the path tolerance, the start temperature rise.
- `gearbox.efficiency`, `profile.torque_reserve` and `profile.tension_reserve` are above 0 and at most 1; `motor.ripple_fraction` and `profile.shaper_damping` are from 0 to below 1; `drive.no_load_speed_rad_s` is above `drive.rated_speed_rad_s`.
- Free in sign: forces (`process.*`, `belt.tooth_force_n`, `motor.cogging_nm`), `geometry.incline_deg`, the two drops of the Z axis, the ripple and cogging orders.
- NaN and infinity are refused for every number, and so is a number larger than 1e15 or (zero aside) smaller than 1e-15 in size, in its SI unit: a slip of the exponent. `start.pose` has one position per axis within its range, and a cycle segment's `dwell_s` is finite and not negative.
- Every refusal names the key (`Configuration value is out of range: gearbox.backlash_rad`). Most values are checked whether or not their effect is switched on.
- Loop cycle times must be whole multiples of `sim.dt_s`, and `drive.current_cycle_s` must equal it. `drive.position_cycle_s` may equal `velocity_cycle_s` (DSC) and `profile.cycle_s` may be longer than it: with `effects.fine_interpolation` the drive interpolates between profile cycles.
- A changed config can be applied to a running simulation (the app does), except `sim.dt_s`. That includes `profile.cycle_s` while a motion is under way: the controller counts its own profile cycles and converts what it has stored in them, so the setpoint goes on from where it is. Switching `effects.belt_stretch` while an axis moves carries the tool's position and speed over into the other model. So does a changed `gearbox.ratio` or `geometry.pulley_radius_m`: the state is rebuilt at the tool's pose and speed, with belts and gears as they are at rest there. A changed input shaper (switch, frequency, damping, following the pose) is taken when the plan next stands still. A cycle that loses segments while it runs goes on within those it has, and ends if none is left.

## Top level

| Key | In | Unit | Meaning |
| --- | --- | --- | --- |
| `format_version` | T E S | – | Format of the file: 1; an older one is upgraded as it is read |
| `scene.meshes_dir` | every machine | – | Read by the app's 3D view only: a directory, relative to the config or machine file (or absolute), in which `<part id>-<number>` or `<part id>`, as `.glb`, `.step`, `.stp` or `.stl`, is the CAD model of the part with that id. A part without a file, and a config without the key, are drawn as simple shapes. In no shipped config; a file or the parameter field may add it (`scene.meshes_dir = "meshes"`). Not followed to another computer, a device or through a link. See [machine files](machine-files.md#meshes-for-the-3d-view) |
| `scene.meshes` | every machine | m, deg | Read by the app's 3D view only: a list of tables, each the CAD file of a part: `part` (its id), optionally `number` (which of the parts with this id, from 1; without it all), `file` (`.glb`, STEP or STL, at most 100 MB, relative to the config or machine file, or a full path on this computer), and optionally `scale` (metres per unit of the file; 0.001 for STL, else 1), `turn_deg` (about the view's x, y (up) and z, in this order; [0, 0, 0]) and `shift_m` (from the part's middle to the file's origin; [0, 0, 0]). Another key in an entry is refused with a message. It comes before `scene.meshes_dir`. In no shipped config; the app writes it when a file is chosen for a part. See [machine files](machine-files.md#meshes-for-the-3d-view) |
| `obstacles` | T E S D | – | Obstacles in the work area: a list of boxes with their edges along the axes of the 3D view (scene coordinates, m: x right, y into the depth, z up), each a table with `name` (text), `centre_m` and `size_m` (three numbers each, the sizes above 0), and optionally its contact `stiffness_n_m` (above 0, [estimate] 1e7: a steel fixture on a machine bed, some 10 N/µm; [bounds] 1e6 to 1e8) and `damping_n_s_m` (not negative, [estimate] 1e4: near critical for a few kilograms), which push back on a part in it with `effects.crash`; `motion` makes it move from `centre_m`: `{ at_s, shift_m, repeat }`, places (three numbers each, m, from the centre) at rising times (s), straight between them, at rest before the first and after the last, or with `repeat = true` over and over (the last place is then the first); or `{ velocity_m_s, length_m, pitch_m, start_m }`, a belt it rides on: a box every `pitch_m`, each going `length_m` at that velocity and coming in again at the start, the first `start_m` (0) along at time 0. With `wait = true` each move of the cycle starts only when its way is free of it; another key in an entry is refused. `[]` in all four files: no obstacles, and nothing changes. Write `obstacles = [{ name = "fixture", centre_m = [...], size_m = [...] }]`, or `[[obstacles]]` tables at the end of a file without the `obstacles = []` line. A config without the key has none. The tool is where the 3D view draws it: T and E at (`geometry.span_min_m` + x, −0.05, z − `stroke_z_m` − `span_min_m` − 0.042), S at (`span_min_m` + x, −0.03, 0.06), D at (x, y, z). What can hit an obstacle, the clearance kept (`profile.min_clearance_m`) and the crash are in the [model reference](model-reference.md#obstacles-and-crash) |

## `[sim]`

| Key | In | Unit | Meaning | Source |
| --- | --- | --- | --- | --- |
| `dt_s` | T E S | s | Base time step. Also the current-loop cycle. 62.5 µs in all configs | choice |
| `substeps` | T E S | – | RK4 sub-steps per base step. A whole number, at most 1000. 2 to 4 in the shipped configs | choice |
| `step_tolerance` | T E S | – | The error up to which a base step is taken whole instead of in `substeps`, as a share of the largest size each state has had ([model reference](model-reference.md#whole-steps-where-the-error-allows-them)). 0, or a config without the key (one from before 24 December 2026): always in `substeps`. 3e-3 in the shipped configs, 1e-2 for the palletiser and the dual SCARA, 1e-3 for the T-gantry, 1e-4 for the stepper machine files | choice |

## `[parts]`

Parts by name from the catalogue. The catalogue values of a named part replace the numbers the file has for it when the config is loaded. `""` names none. What each part sets is listed in the [user guide](user-guide.md#check-a-real-catalogue-machine).

| Key | In | Meaning |
| --- | --- | --- |
| `motor` | T E S | Article number of a motor, e.g. `"1FK2205-4AF"`: for `"230v"` and `"400v"` one of [`catalog/siemens/motors_s210.csv`](../catalog/siemens/motors_s210.csv); for `"s120"` a 1FK7 or 1FT7 of `motors_s120.csv` (with its data sheet in `motors_s120_electrical.csv`) or a 1FK2 or 1FT2 of `motors_1fk2_s120.csv`, `motors_1ft2_s120.csv`. E names its motor; T and S name none |
| `motor_supply` | T E S | `"230v"` or `"400v"`: the S210 data at that supply; `"s120"`: the motor on a SINAMICS S120 at 400 V (DC link 540 V); `"s210new-230v"`, `"s210new-400v"`: the S210 data with the new 6SL5310 converters; `"<vendor>-<volts>v"` another maker's motors and drives at that line voltage (`beckhoff-400v`, `beckhoff-480v`, `br-400v`, `kollmorgen-240v`, `kollmorgen-400v`, `lenze-400v`, `mitsubishi-200v`, `mitsubishi-400v`, `rexroth-400v`, `sew-400v`, `yaskawa-200v`, `yaskawa-400v`; DC link 1.35 times the line voltage). See [the catalogue](catalogue.md#other-makers). `"400v"` in all configs |
| `motor_brake` | T E S | `true`: the motor with its holding brake, the catalogue's inertia and weight with brake (a motor without brake data in the catalogue keeps its bare rotor, named under `estimated` as `motor-brake`). `true` in every shipped config whose motor has a brake; may be left out (false) |
| `motor_encoder` | T E S | The encoder ordered with the motor (`encoders_1fk2_1ft2.csv`): `"AS22DQC"` or `"AM22DQC"` (22 bit), for a 1FT2 also `"AS26DQC"` or `"AM26DQC"` (26 bit); sets `drive.encoder_counts_per_rev`. `""` keeps the config's; may be left out |
| `gearbox` | T E S | A gearbox as size-frame-ratio, e.g. `"NRK070-04-5"`, from the three `gearbox_*.csv` files. On a single axis it moves the guide's share of the drive's friction characteristic to its ratio and efficiency, as `axis` does to its guide and pulley (alone, or after a named axis). None named in any config |
| `drive` | T E S | Article number of an S210 converter ([`converters_s210.csv`](../catalog/siemens/converters_s210.csv)) or an S120 Motor Module ([`motor_modules_s120.csv`](../catalog/siemens/motor_modules_s120.csv)). Sets `ratings.drive_rated_current_a` and `drive_max_current_a`. An S210 converter also sets `dc_link_overvoltage_v` and, unless it is a 3 AC converter on the `"230v"` supply (external resistor required), `braking_resistor_continuous_w` and `_peak_w` ([`braking_s210.csv`](../catalog/siemens/braking_s210.csv)); a `braking_threshold_v` at or above its trip level becomes the midpoint between its highest line peak and the trip. An S120 Motor Module sets `dc_link_capacitance_uf` (half per axis for a Double). E names its converter, `"6SL3210-5HE11-5UF0"`; T and S name none |
| `belt` | T E S | A belt as profile-width, e.g. `"AT5-25"`, from [`megadyne/belts.csv`](../catalog/megadyne/belts.csv) (T5, AT3, AT5, AT10, MTD3, MTD5, MTD8; a width between the standard ones is interpolated). Sets `belt.stiffness_ea_n`, `belt.mass_kg_m`, `belt.tooth_pitch_m` and, where the config has them, `ratings.belt_max_tension_n`, `belt_width_mm` and the tooth load table. None named in any config |
| `axis` | T E S | An axis by name: `"EXCT-15"`, `"EXCT-30"`, `"EXCT-100"` ([`festo/belt_axes.csv`](../catalog/festo/belt_axes.csv)) or a Bahr axis as series-size, e.g. `"ELZI-40"`, `"ELZ-60S"` ([`bahr/belt_axes.csv`](../catalog/bahr/belt_axes.csv); not the XY gantries ELZU and not the DLZPVI). An X/Z gantry needs a config with `geometry.stroke_z_m`, a single axis one with `geometry.stroke_m`. Sets pulley radius, belt, teeth in mesh, the pulley's torque rating and the moved masses, and for a single axis its no-load torque over the pulley radius as the guide's sliding and (moved by as much) breakaway friction, and on a single axis the guide's share of the drive's friction characteristic (`drive.friction_feedforward_torque_nm`, where `friction_feedforward_model` is `"characteristic"` and the characteristic is not all zeros) moved with it: at each speed w of the characteristic (F_c + c_v w r / i) r / (i η) of the new sliding level and pulley less that of the old (c_v the guide's `viscous_n_s_m`, i and η the gearbox's), as the shipped characteristics are worked out, with the config's gearbox (a gearbox named in `parts.gearbox` too then moves it to its own ratio and efficiency; until 14 December 2026 it stayed at the config's); an X/Z gantry's two motors share the X guide and keep theirs; keeps the strokes (an EXCT takes the shortest Z stroke offered that holds the config's) and refuses a stroke the axis does not have. None named in any config: E's numbers are those `"EXCT-30"` gives |
| `coupling` | in none | A coupling between a motor without a gearbox and what it turns (`gearbox.ratio` 1), e.g. `"ROBA-ES-24-98ShA"` ([`mayr/couplings.csv`](../catalog/mayr/couplings.csv)): stiffness, inertia, torque and speed limits; also a motor's own (`[parts.<id>]`) |
| `brake` | in none | A holding brake on the motor, e.g. `"ROBA-stop-M-8-891.10"` ([`mayr/holding_brakes.csv`](../catalog/mayr/holding_brakes.csv)): least holding torque, delays, its rotor's inertia on the motor's; also a motor's own, then with the motor named there too |
| `pinion`, `rack` | in none | Pinion and rack of `[rack]`, e.g. `"PK1-2-22H-090"` and `"NRS20-6B1000-R1"` ([`neugart/`](../catalog/neugart)); a rack that does not fit the pinion is refused |
| `valve` | in none | The valve of every pneumatic cylinder, e.g. `"VUVS-L20-M52-MD-G18-F7"` ([`festo/valves.csv`](../catalog/festo/valves.csv)) |
| `cup`, `ejector` | in none | Suction cups (`"VAS-30-1/8-NBRx4"`: four) and ejector (`"VN-07-H"`) of a gripper of `kind = "vacuum"` ([`festo/`](../catalog/festo)) |
| `bearing` | in none | The bearing of the belt pulleys, e.g. `"6205-C"` ([`schaeffler/deep_groove_bearings.csv`](../catalog/schaeffler/deep_groove_bearings.csv)) |
| `chain` | in none | A roller chain in the belt's place, e.g. `"08B-1"` ([`iwis/roller_chains.csv`](../catalog/iwis/roller_chains.csv)) |
| `scale` | in none | A linear encoder beside the axes, e.g. `"LIC-4113-3UM"` ([`heidenhain/`](../catalog/heidenhain/linear_encoders.csv), [`renishaw/linear_encoders.csv`](../catalog/renishaw/linear_encoders.csv)): `drive.load_encoder_step`, `accuracy.scale_*`, and the two effects on |
| `cable_chain` | in none | A cable chain, e.g. `"2400.02.250.0"` ([`igus/cable_chains.csv`](../catalog/igus/cable_chains.csv)): `[cable_chain]`'s mass and run, and the effect on |
| `buffer` | in none | A shock absorber ahead of the end stops, e.g. `"MC3325EUM-1"` ([`ace/shock_absorbers.csv`](../catalog/ace/shock_absorbers.csv)): `hard_stop.buffer_*` |
| `screw_bearing` | in none | The thrust bearing of `[screw]`, e.g. `"BEAS 020052-2RS"` ([`skf/screw_bearings.csv`](../catalog/skf/screw_bearings.csv)): `screw.bearing_*` |
| `rope` | in none | The wire rope of a crane or cable robot, e.g. `"S14-6-1770"` ([`certex/wire_ropes.csv`](../catalog/certex/wire_ropes.csv)): stiffness, mass and breaking load |
| `pulley` | in none | The timing belt pulley on the motors' shafts, e.g. `"ZRS-26-5M-25"` ([`optibelt/timing_pulleys.csv`](../catalog/optibelt/timing_pulleys.csv)): `geometry.pulley_radius_m`, `pulley.inertia_kgm2`, `ratings.belt_teeth_in_mesh` |
| `safety_device` | in none | The light curtain or laser scanner of `safety` and `performance`, e.g. `"MICS3-AAAZ90AZ1P01"` ([`sick/safety_devices.csv`](../catalog/sick/safety_devices.csv)): `safety.device`, `detection_capability_m`, `device_response_s`, `supplement_z_m`, `stop_input.pfh_per_h` |
| `safety_relay` | in none | The safety relay of the same, e.g. `"3SK1121-1AB40"` ([`siemens/safety_relays.csv`](../catalog/siemens/safety_relays.csv)): `safety.controller_response_s`, `stop_logic.pfh_per_h` |

With `motor.kind` `"stepper"` or `"induction"`, `motor` names one of [`festo/stepper_motors.csv`](../catalog/festo/stepper_motors.csv) or [`siemens/induction_motors_1le1003.csv`](../catalog/siemens/induction_motors_1le1003.csv), whatever `motor_supply` says; a motor of another kind is refused. What each part sets and what it leaves to an estimate: [the catalogue](catalogue.md#couplings-brakes-pinions-valves-and-the-rest).

The parts go in in the order axis, belt, gearbox, motor, drive, then coupling, brake, pinion, rack, valve, cup, ejector, bearing, chain, scale, cable chain, buffer, screw bearing, rope. A part by name other than the drive also retunes `drive.velocity_kp_nm_s_rad`: the gain is scaled by the square root of (ratio of the inertia the motors turn) × (ratio of the rotor inertias, the gearbox's own included), new over old. The reference is the config's own numbers as the file has them before the part goes in, so a config states its gain for the rotor, gearbox and masses it has as numbers, whichever part it names. A motor by name sets `drive.bus_voltage_v` to the DC link voltage of its supply and scales `ratings.braking_threshold_v` and `ratings.dc_link_overvoltage_v` with it. The gearbox is put in before the motor, so the motor's peak torque is capped with the ratio in effect.

`[parts]` is not shown in the app's parameter panel, which shows numbers only; the app's part fields and the "Use" button of a row of its motor search set it. A gain edited there is the gain for the config's own numbers; with a part named, the simulation runs with the retuned value.

## `[effects]`

One switch per effect. "Default" is the value in T, E and S; where they differ it says so. Keys marked "T E" do not exist in the single-axis config.

**Mechanics**

| Switch | In | Default | What it models |
| --- | --- | --- | --- |
| `gravity` | T E S | on | Gravity on the Z axis and payload (T-gantry) or along an inclined axis (single axis) |
| `payload` | T E S | on | The payload mass, attached and released by the cycle. Off: no payload at all |
| `gripper_time` | none | off | The gripper takes its time to grip and let go (`[gripper]`): the dwell lasts at least that long, and the machine takes the payload's mass over linearly over that time, from none to all when gripping and back when letting go, where without it the mass comes or goes as a step on arrival. On in `scissor-lift.toml` (the load set down on and lifted off the platform); a config may add it with the table |
| `gripper_dynamics` | `gripper-portal.toml` | on there; absent: off | The gripper as a moving body (`[gripper]`): jaws that run onto the part or cups that are evacuated, their force building up, the part swinging on their give and slipping where friction does not hold it, and all of it pushing the machine back. Needs `gripper_time`; the gripping times come from the model |
| `payload_swing` | arms | off | The payload hangs on a pivot at the flange and swings (`arm.payload_swing_*`): two joints no motor drives, their damper's loss `power.payload_swing`, their angles `swing.1.angle`, `swing.2.angle` |
| `bar_rocking` | arms with a parallelogram rod | off | The forearm the rod turns rocks on the rod's axial spring k c² as a joint of its own (`arm.bars_axial_stiffness_n_m`, `bars_carries`, `bars_axial_damping_n_s_m`): passive, after the motors' joints and before a swinging payload's, its angle `bar.rocking`, its damper's loss `power.bar_rocking`; `bar_elasticity`'s series spring is then off. A config without it has it off |
| `belt_stretch` | T E S | on | The elastic model: belt sections as springs, pulleys and motor shafts as separate states. **Off selects the rigid reference model**, in which belt damping, slack, tooth stiffness, backlash, gear stiffness, the frame mode, the leaning Z axis and the holding brakes have no effect |
| `belt_damping` | T E S | on | Damping on the stretch rate of each belt section |
| `belt_slack` | T E S | on | Belt tension cannot go below zero |
| `belt_mass` | T E S | on | Belt mass: lumped on the pulleys (exact where every run moves at pulley speed, the single axis), summed run by run on the T-gantry and in the machine files whose spans give their speeds over ground |
| `belt_tooth_stiffness` | T E S | off | The teeth in mesh on a driven pulley give way, as a spring in series with each belt section |
| `belt_material_damping` | T E S | off | Damping in proportion to a section's stiffness (`belt.damping_time_s`) instead of one constant. Needs `belt_damping` on |
| `guide_friction` | T E S | on | LuGre friction in the linear guides; in a machine file also a screw nut's preload drag, a linear motor's attraction on its guide and a rotary's bearing friction (`friction_coulomb_nm`, `friction_viscous_nm_s_rad` of its node, see [machine files](machine-files.md#screws-racks-linear-motors-and-rotary-tables)) |
| `load_dependent_friction` | T E S | on | Friction levels scale with the guide load |
| `bristle_damping_fade` | the configs with LuGre guides (`[friction_*]`, `[friction]` with `bristle_damping_n_s_m`) | on; absent: off | The guides' bristle damping σ₁ fades with the speed, σ₁ exp(−(v / (v_s / 10))²) (Olsson 1996): it damps the bristles where they hold and keeps the friction passive where they slide; a constant σ₁ above b F_c / (F_s − F_c) (60 N s/m on the single axis, 1500 shipped) gives energy back when the contact breaks away fast (from 1e4 m/s²; see the [model reference](model-reference.md)). On in every shipped config and the New machine templates, for that passivity. A config without the key (every one written before 13 December 2026) keeps the constant σ₁ and its results; add `bristle_damping_fade = true` to its `[effects]` for the passive model |
| `motor_friction` | T E S | on | Coulomb and viscous friction on the motor shafts |
| `gearbox_backlash` | T S on, E off | | Backlash as a dead zone. Off in E: direct drive |
| `gearbox_efficiency` | T S on, E off | | Torque loss in the direction of power flow. Off in E: direct drive |
| `gearbox_mesh_friction` | T | on in the joint kit and the cable robots; off (absent) elsewhere: a config without it has it off. Off on the T-gantry, whose light pulleys the friction sticks to the housing faster than the base step resolves | The efficiency's loss as a friction in the mesh, in proportion to the torque the gear passes, against the motion at any speed and sticking at rest inside its band (see the [model reference](model-reference.md#gearbox)); the back-driving efficiency follows as 1 / (2 − η). Off: the faded factor. Elastic models only |
| `gearbox_drag` | T E S D | on (since 24 December 2026) where the gearbox has a figure for it; off where it has none and on couplings | The gearbox's no-load running torque at its input over speed and temperature (`gearbox.no_load_*`, Palmgren's (ν n)^(2/3)); `gearbox.efficiency` then holds at `gearbox.efficiency_torque_nm`, and the efficiency falls at part load, slow and cold (see the [model reference](model-reference.md#gearbox)). Never on a coupling (ratio 1) |
| `motor_stiction` | T E S D | on (since 24 December 2026) | The motor shaft breaks away at `motor.friction_breakaway_nm` and falls to its Coulomb level along a Stribeck curve. Needs `motor_friction` |
| `slide_presliding` | the joint kit's slides (screw, rack, linear motor, the SCARA's quill) | off; on in the measured ball screw's `datasets/isw-ball-screw-axis/machine.toml` | The guides' friction (with a screw nut's preload drag and a linear motor's attraction friction) is a presliding state (Dahl's law, `slide.presliding_stiffness_n_m`) in place of the smoothed Coulomb step: it holds a load within its level at rest without creeping and turns over within a presliding travel at a reversal; its level the breakaway force `slide.friction_breakaway_n` at rest, falling to the Coulomb level over `friction_stribeck_m_s` (see the [model reference](model-reference.md#slide-presliding-friction)). Needs `joint_friction`. A config without the key has it off |
| `film_friction` | the joint kit's slides (screw, rack, linear motor, the SCARA's quill) | off | The guides' viscous friction grows with the speed to the power 2/3, as the drag of rolling elements in their lubricant does (Palmgren), in place of in proportion to it; `slide.friction_viscous_n_s_m` then holds at `slide.friction_film_speed_m_s` (see the [model reference](model-reference.md#slide-friction-of-the-lubricants-film)). Needs `joint_friction`. A config without the key has it off |
| `screw_lead_efficiency` | every machine with a ball screw (`[screw]`: the joint kit's screw axis and SCARA, hexapod, tripod, parallel SCARA, wafer handler) | off; on in the measured ball screw's `datasets/isw-ball-screw-axis/machine.toml` | The screw's efficiency from its lead angle β = atan(lead / (π d)) and the balls' friction `screw.friction_coefficient` μ (THK): (1 − μ tan β) / (1 + μ / tan β), in place of `screw.efficiency`, which is a catalogue's lumped figure holding the nut's preload drag that the model drags apart (`screw.preload_n`). Acts on the whole force the screw passes, inertial force included, η driving and 1 / η driven back. Needs `gearbox_efficiency`. A config without the key has it off |
| `screw_stiffness_with_position` | every machine with a ball screw (`[screw]`: the joint kit's screw axis and SCARA, hexapod, tripod, parallel SCARA, wafer handler; `[screw_*]` of the machine files) | on; off in the measured ball screw's `datasets/isw-ball-screw-axis/machine.toml` (its fit was made with the far end's stiffness) | The screw's axial stiffness follows the nut: the shaft between the fixed bearing and the nut, E A / a (fixed-fixed a (L − a) / (E A L)), with a = \|s − `screw.fixed_bearing_at_m`\| (s the nut's place, the rotor's angle over the ratio), in series with the nut and the bearings, in the dynamics, the modes and the equilibrium at a pose; the rotor feels the place's own T² c′ / 2 from the spring's energy. The screw's damper keeps its ratio `screw.axial_damping_ratio` there (c ∝ √k), with the gear's damper in series laid out anew. Off, the softest place's stiffness for the whole stroke. Acts only with `joint_elasticity`. A config without the key has it off |
| `thermal_growth` | none | off | The positioning accuracy test (`sim-cli accuracy`) only: the screw or belt of each axis in [`[accuracy]`](#accuracy) grows with its temperature, the real position the encoder's plus expansion × (rise) × (x − fixed end). Applied to the tool pose at rest, not fed back into the dynamics. Not with `load_encoder`. In no shipped config; a config may add it (absent: off) |
| `lead_error` | none | off | The positioning accuracy test only: each axis in `[accuracy]` adds its lead (pitch) error table `lead_error` to the real position. As `thermal_growth`, not fed back and not with `load_encoder`. In no shipped config (absent: off) |
| `scale_error` | none | off | The positioning accuracy test with `load_encoder` only: every axis in metres has the linear encoder's own error, ± `accuracy.scale_error_m` over any `accuracy.scale_error_length_m` and ± `accuracy.scale_interpolation_error_m` on top. A catalogue encoder (`parts.scale`) switches it on. In no shipped config (absent: off) |
| `gearbox_lost_motion` | T E S D | on (since 24 December 2026) where the gearbox has a figure for it; off in the crank and cam family, whose press ram's acceleration needs the crank's jerk, which jumps where the flanks part at the play's edge | The flanks take the load over `gearbox.lost_motion_band_rad` beyond the backlash, the stiffness rising from 0, and a hysteresis `gearbox.hysteresis_rad` (a Dahl friction state per gearbox: see the model reference) |
| `transmission_error` | every machine with a gearbox but the winder, whose gears are rigid ratios | off: an axis's own error is known only once it is measured. | The unloaded output stands off the rotor's angle over the ratio by a sum of sines over the output's angle, `gearbox.transmission_error_*` (see the model reference). Without orders, as shipped but on the rack, it changes nothing; on rigid gears (`joint_elasticity` off) neither |
| `gearbox_stiffness_curve` | T E S D | off | A strain wave gear's three-segment stiffness, K1 (`stiffness_nm_rad`) to T1, K2 to T2, K3 beyond (`gearbox.stiffness_*`), as Harmonic Drive gives it |
| `torque_ripple` | T E S | on | Torque ripple (proportional to torque) and cogging (independent of it) |
| `tooth_meshing` | T E S | on | A small periodic force at the tooth-pass frequency |
| `frame_compliance` | T E | on | One spring-mass mode of the frame in X: the portal's posts swaying under its beam, coupled to the belt both ways |
| `base_compliance` | every machine and machine file | off | The base the whole machine stands on gives way ([`[base]`](#base)): up to six spring-mass directions under the motors' reactions and the moving masses, the tool moving with it. In series with `frame_compliance` |
| `base_reaction` | every machine and machine file | off | With `base_compliance`: two-way. The machine feels the base's acceleration (its motors see the sway and hold against it), base and machine solved together; the base's energy is in `energy.*` and its damping in `power.*` (`power.base`). Off: one-way, the base sways under the machine; but where an obstacle can push (`effects.crash` with `obstacles`) the base is two-way whatever this says |
| `z_axis_bending` | T E | off | The Z axis bends as a cantilever from the carriage (`tool_flex.z_axis_bending_stiffness_nm2`), in series with its guide's give; with `tool_flex` off it only bends. Elastic model |
| `beam_sag` | T E | on (since 24 December 2026) | The X beam sags under the carriage and the Z axis as a simple span ([`[beam]`](#beam)), quasi-static, lowering the tool. Elastic model |
| `beam_vertical_mode` | T E | off | The beam's first vertical mode with the carriage on it as one more coordinate ([`[beam]`](#beam)): rests at the `beam_sag` value, driven by the Z axis's acceleration and by the carriage's weight moving along the beam; supersedes `beam_sag`. Elastic model |
| `tool_flex` | T E | on | The Z axis leans against the carriage; the reported X position is the tool tip. In a machine file the body its `machine.lean` node names leans (elastic model), off in `machines/t-gantry.toml` as compared with its crate |
| `belt_run_offset` | T E | off | With `tool_flex`: the belt's upper vertical runs reach the clamp `tool_flex.belt_offset_m` to either side of the Z axis's line, so the guide's tilt lengthens one and shortens the other; their tension difference turns the lean and their stretch holds it. Off: on the line. In machine files through `machine.lean`'s `belt_offset_m`. Elastic model |
| `idlers` | T E | off | Inertia and bearing friction of the five idlers |
| `gantry_yaw` | T E | off | Read by machine files only: the bridge of a `machine.gantry` node yaws, one more coordinate held by its drives, belts and joints' spring (values in `[gantry]`, see [machine files](machine-files.md#a-gantry-that-yaws-and-tools-on-rotary-axes)); signals `gantry.<id>.yaw`, `.sync_error`, `.moment`, check `gantry-sync`. On in `machines/dual-gantry.toml`, off in the H-bot, CoreXY and rack gantry files, so that earlier results stay as they were; the crates have no such bridge |
| `cable_chain` | T E S | off | A cable chain whose moving mass grows with x, plus drag. On an inclined single axis the moving run is lifted too |
| `process_force` | T E S | off | A force on the tool (single axis: the carriage) while the cycle dwells and along the feed moves of a program (`[process]`) |
| `frame_stretch` | the crank and cam machines (read by the toggle press) | on | The press frame stretches under the press force, a spring in series with the part (`frame.stretch_stiffness_n_m`): the ram stops short of the links' bottom by F / k, signal `frame.deflection`, check `frame-deflection` |
| `hard_stops` | T E S | on | Spring-damper stops beyond both ends of each stroke |
| `holding_brake` | T E S | on | Motor holding brakes that act while the drives are disabled, in the elastic and in the rigid model |
| `brake_delay` | T E S | off | The holding brakes engage `brake.engage_delay_s` after they are asked to hold (the torque off, or the end of a category 1 stop) and release `brake.release_delay_s` after they are asked to let go; a hanging axis sags while its brake engages. Off: at once in the simulation; the studies `stop` and `safety` and the mains outage of `networks` count the delay all the same and say so. Optional in a config file (off) |
| `temperature` | T E S | off | Scale factors on friction and belt stiffness, set by hand in `[temperature]`; not used while `thermal_feedback` is on |

**Drive and control**

| Switch | In | Default | What it models |
| --- | --- | --- | --- |
| `velocity_feedforward` | T E S | on | Speed setpoint added to the position loop's output |
| `torque_feedforward` | T E S | on | Rigid-model torque (inertia and gravity, no friction) added to the velocity loop's output |
| `fine_interpolation` | T E S D | on | Between profile cycles the drive runs the position setpoint on from the last setpoints as pos + v t + a t²/2, as it runs the speed feedforward on as v + a t: a SINAMICS drive's fine interpolation, which the position loop needs when it runs faster than the profile (DSC: `drive.position_cycle_s` down to `velocity_cycle_s`, `profile.cycle_s` the controller's IPO cycle of 2 to 8 ms). Off, the setpoint is held for the profile cycle as a position loop closed in the controller sees it, and its steps reach the torque (4 ms IPO: single axis 2.1x the peak torque). On in the shipped configs, where it changes nothing: their position and profile cycles are equal. A config without the switch has it off. See the [model reference](model-reference.md#fine-interpolation-and-precontrol) |
| `friction_feedforward` | T E S D | see text | The drive adds friction to the torque feedforward: with `drive.friction_feedforward_model = "characteristic"` the characteristic `drive.friction_feedforward_*` at the speed setpoint (S120 p3820-p3839, recorded by the drive at constant speeds, p3845), with `"machine"` the friction of the machine's own model along the plan, held where the plan stops. On with `"machine"` in most shipped configs, where the tool follows better with it (the table in [validation](validation.md#friction-feedforward-in-the-shipped-configs)). On with the characteristic in the flying saw (its carriage's friction at the motor) and the winder (0 N m, so it changes nothing). Off on the H4 (its turn follows worse) and the machine files `induction-lift` (no gain), `pneumatic-axis` (further off the path, settles worse) and `stepper-axis` (open loop: it changes nothing) |
| `load_encoder` | T E S D | off | The position loop closes on a load-side scale (S120 direct measuring system), the tool axes measured in steps of `drive.load_encoder_step` and turned into motor angles by the rigid kinematics; the speed loop stays on the motor encoder. The following error is then the load's: belt stretch and gear twist are inside the loop. Off in the shipped configs |
| `encoder_resolution` | T E S | on | The position is measured in whole encoder counts; speed is the difference of positions |
| `velocity_filter` | T E S | on | First-order low-pass on the measured speed |
| `torque_filter` | T E S | on | First-order low-pass on the torque setpoint |
| `notch_filter` | T E S | off; on in the flying saw (300 Hz, 250 Hz wide) | A notch on the torque setpoint. In `machine-crank-cam` each machine's own: the first key of its file, which follows `config/common.toml`'s `[effects]` table |
| `torque_limit` | T E S | on | The torque setpoint is limited to the peak torque and the torque-speed curve |
| `drive_current_limit` | T E S D | on | The drive gives no more than its maximum output current `ratings.drive_max_current_a`: the torque setpoint is held to the torque of that current where it is below the motor's limit, with the velocity loop's anti-windup, so a cycle that asks more lags behind (see the [model reference](model-reference.md#drive-current-limit)). Nothing is held without the rating. On in the shipped configs (the joint machines' `common.toml` and the machine files too); it changes nothing there, as every shipped drive gives more than its motor takes. Off, the drive's maximum current is only judged (`drive-peak-current`) |
| `field_weakening` | T E S D | on; off in the hexapod, the tripod, the hexapod with rotary actuators, the cable robots, the crane and the machine files `dual-gantry`, `five-axis`, `five-axis-table`, `portal-c`, `scissor-lift`, `stepper-axis`, `stepper-servo-axis`, `induction-lift`; absent: off | The motor as a permanent-magnet synchronous motor in d-q axes (`motor.pole_pairs`, `d_inductance_h`): above base speed the drive sets a negative d current within the voltage and current circles, and the torque-speed curve follows from the model instead of fading between rated and no-load speed (see the [model reference](model-reference.md#field-weakening)). On in most shipped configs since 14 November 2026 (a 1FK2 by name brings a winding worked out of Siemens' short-circuit braking table; a 1FK7 or 1FT7 its data sheet's). Off, the curve fades linearly between rated and no-load speed, which on the shipped 1FK2205-4AF at 400 V leaves 1.6 N m at 500 rad/s where the d-q model gives 17.8 N m |
| `drive_overload` | T E S D | off | The drive's thermal image (i²t, `ratings.drive_overload_time_constant_s`): once it reaches the level at which the drive has given its maximum current for `drive_max_current_time_s` from the rated load, the drive's current limit falls to its base load current `drive_base_load_current_a` until the image is back at the rated current's; in two nodes since 14 November 2026, the slow heat sink and the fast chips on it (`ratings.drive_chip_share`, `drive_chip_time_constant_s`; a share of 0 is the one node); judged by `drive-overload` (see the [model reference](model-reference.md#drive-overload)). Off in the shipped configs |
| `motor_thermal_nodes` | T E S D | off | With `winding_heating`: the motor's heat in three nodes, winding, stator and housing, surroundings (`motor.winding_resistance_share`, `winding_time_constant_s`); the settled rise `motor-thermal` judges is the winding's and the same as the one node's (see the [model reference](model-reference.md#motor-thermal-nodes)). Off in the shipped configs |
| `iron_loss` | T E S D | on; off in `machines/stepper-axis.toml` and `stepper-servo-axis.toml`; absent: off | With `winding_heating`: the stator's iron loss, R (I_0² − I_N²) at the rated speed (what Siemens' rated data leave of the copper loss at the stall current `motor.stall_current_a`), with `motor_thermal_nodes` that over 1 − s (s `motor.winding_resistance_share`: the winding sees that share of the housing's heat), times (speed / rated speed)^1.5, heats the motor (the housing's node with `motor_thermal_nodes`); the copper loss then reaches the rated rise at the stall current, not the rated one. A servo's shaft is dragged against the motion by the speed losses, T_N (ω/ω_N)^0.5 with T_N what the printed rated point leaves, k_t I_N (with saturation) − `drive.rated_torque_nm` − the motor's own friction at the rated speed (at least 0), so the shaft gives the printed rated torque at the rated current and speed; also with the drive disabled (the shaft power is the air-gap power less the drag's; the budget books it in the `emf` row). The two are different numbers on purpose: on the 1FK7/1FT7 rows with a printed resistance the drag's power at the rated speed is a median 2.9 times R (I_0² − I_N²) (iron and bearings heat the winding less than its copper does). Signal `motor.<id>.iron_loss`, `MotorLoad::iron_loss` (with `motor_thermal_nodes` the 1 / (1 − s) heat). An induction motor's is a value of its own, `motor.rated_iron_loss_w` at the rated voltage and frequency, over the stator flux's square and (frequency / rated)^1.5; the converter feeds it, and it drags nothing. On in the shipped configs but the stepper files (no change where a config's stall current is its rated current) |
| `magnet_temperature` | T E S D | off | With `winding_heating`: the magnets' flux, and so torque constant and back-EMF, change with the motor's temperature by `motor.magnet_temperature_coefficient_1_k` per kelvin from the catalogue's value at the rated rise (a cold motor has about 12 % more). The drive's back-EMF feedforward keeps the catalogue's. Off in the shipped configs |
| `braking_resistor_heating` | T E S D | on; absent: off | With `dc_link`: the braking resistor's temperature, one heat capacity with `ratings.braking_resistor_time_constant_s` that settles at `braking_resistor_rated_rise_k` at its continuous power; signal `motor.<id>.braking_resistor_temperature`. On in the shipped configs (a signal only; nothing trips on it) |
| `back_emf` | T E S | on | Back-EMF of the turning rotor in the winding |
| `voltage_limit` | T E S | on | The winding voltage is limited to sqrt(3/2) times the DC link voltage |
| `winding_heating` | T E S | on | The winding warms with its copper loss and its resistance rises with it |
| `part_heating` | T E S | off | Each gearbox and guide warms with its loss power, as one thermal mass with the values of `[thermal]`. Only computed and shown (signals `temperature.<part>`, the thermal view, the 3D colours), unless `thermal_feedback` is on |
| `thermal_warm_start` | T E S D | on | The cycle analysis (`analyze`, `verdicts`, the search, the optimiser, the app's analysis) measures its pass with the windings (`winding_heating`) and, with `thermal_feedback`, the gearboxes and guides at the rises they settle at on the cycle, iterated from cold to a fixed point within 0.1 K, at most 4 warm passes; not a physical effect but how the analysis starts (see the [model reference](model-reference.md#thermal-warm-start)). Nothing to do where nothing that warms acts back on the run. On in the shipped configs (the joint machines' `common.toml` and the machine files too), as sizing should judge a machine that has run for a while. Off, the analysis starts from cold |
| `thermal_feedback` | T E S | off | Guide friction and gearbox losses (in a machine file a worm stage's efficiencies too) follow the parts' temperatures, the belt's EA the ambient temperature (`[thermal_feedback]`, see the [model reference](model-reference.md#temperature-feedback)). Warms the parts as `part_heating` does, whether that is on or not. Replaces `temperature`: its hand-set factors are not used while this is on. Off by default, so that earlier results stay as they were |
| `belt_tooth_jump` | T E S | off | Elastic model: the belt's teeth climb out of a driven pulley's grooves when the effective pull there exceeds `belt.tooth_jump_factor` · `ratings.belt_teeth_in_mesh` · pitch / radius times the slack side's tension, and the belt slides over the pulley until it falls into the next groove (a jump) or back. Signals `pulley.<motor>.tooth_jumps`, `.tooth_slip`, `power.tooth_jump`; check `belt-tooth-jump`. Needs `belt_mass`. See the [model reference](model-reference.md#belt-tooth-jump). Off by default |
| `belt_span_vibration` | T E S | off | The first sideways mode of each free belt span, a string at its section's live tension (signals `belt.span.<i>.frequency`), against the tooth mesh and the motors' ripple and cogging (`belt.span_detuning`); check `belt-span-resonance` against `ratings.belt_span_resonance_band` at steady speed. Signals and a check only. Off by default |
| `belt_wrap` | T E S | off | The teeth in mesh on each driven pulley from the angle the belt wraps it at the pose, found from the places of the pulleys and idlers (in a machine file their `at_m` and `clockwise` along the sections' routes, see [machine files](machine-files.md#the-belts-wrap-and-a-leaning-axis); off in `machines/t-gantry.toml`): wrap · r / `belt.tooth_pitch_m`, in place of `ratings.belt_teeth_in_mesh`, in the tooth-jump law (the climb-out limit becomes `belt.tooth_jump_factor` · wrap) and the tooth load (the smallest wrap of the pass). In these machines the spans leave the motor pulleys level at every pose: half a turn, 12.6 teeth (T S) and 10 (E). See the [model reference](model-reference.md#belt-wrap). Off by default, so that earlier results stay as they were |
| `torque_saturation` | T E S | on | The torque constant falls towards the maximum current |
| `drive_delay` | T E S | on | Computation delay of the current and the velocity loop, in whole cycles |
| `dc_link` | T E S | on | A simulated DC link per drive with capacitance, braking chopper, resistor and overvoltage trip, built from `[ratings]`. Off, the DC link voltage stays at `drive.bus_voltage_v` and the braking checks are estimates |
| `shared_dc_link` | T E S | off | With `dc_link`: the drives of the machine share one DC link (one Line Module, as on a SINAMICS S120). What a braking motor feeds back a motoring one draws. The link has the capacitance of all drives together (each brings `ratings.dc_link_capacitance_uf`), one chopper with one braking resistor of the `[ratings]` powers, and one trip; every motor reports the same voltage and resistor power. Switched on while the machine runs, links that differ put their energies together. Changes nothing on a machine with one drive. An S120 Motor Module by name switches it on, an S210 converter off |
| `regenerative_supply` | T E S | off | With `dc_link`: a regenerative supply (an Active Line Module, as on a SINAMICS S120). Above the bus level it feeds the DC link's energy back into the mains, up to `ratings.line_module_max_power_w`, of which `ratings.line_module_efficiency` arrives there; the braking resistor takes only what is beyond that power. Reported as energy fed back into the mains and as line module loss (analysis, budget, `analyze` column `mains_energy_j`, the app), and judged by `line-module-continuous` and `line-module-peak`. Off by default, so that earlier results stay as they were |
| `fieldbus_delay` | T E S | off | The motor setpoints reach the drives some profile cycles late |
| `fieldbus_jitter` | T E S | off | Each frame of motor setpoints takes from 0 to `profile.fieldbus_jitter_cycles` more cycles than the delay, evenly and pseudo-random from `drive.noise_seed` (every run the same); the drives use the newest frame that has arrived, so a late frame leaves them the one before. Works with or without `fieldbus_delay`. Off by default, so that earlier results stay as they were |
| `sensor_noise` | T E S | off | Gaussian noise on the measured position and current, repeatable from a seed |
| `crash` | T E S D | off | The obstacles of `obstacles` push back on a part that goes into them, with their contact stiffness and damping, with the drives on or off: the axes in contact are blocked, the others go on until the drives' monitoring (`drive_monitoring`) trips them (see the [model reference](model-reference.md#obstacles-and-crash)). Contacts are found and reported whether it is on or not; off, the machine moves through the obstacle. Changes nothing without obstacles. Off by default, so that earlier results stay as they were |
| `drive_monitoring` | T E S D | off | Each drive watches its following error, its following error at standstill, whether it is held at its torque limit at low speed, and optionally its torque against the model's (the `[drive]` keys from `fault_reaction` on); the first that trips stops all drives, each by its fault reaction. Changes nothing until a drive trips, which no shipped cycle does. Optional in a config file (off: a config written before 14 November 2026). Off by default, so that earlier results stay as they were |
| `cylinder_friction` | files with cylinders | on | The cylinders' seal friction, a Stribeck curve rising with the chambers' pressure (`friction_*` of the cylinder's table, see "A machine file's pneumatic cylinders") |
| `cylinder_cushion` | files with cylinders | on | The cylinders' end-position cushions: within `cushion_length_m` of an end the chamber exhausts through the bleed screw alone. Off, the piston runs into its elastic end stops at the throttled speed |
| `cylinder_reaction` | files with cylinders | on; absent: on | What a cylinder's stroke does to the machine: a cylinder that pushes along a linear axis that carries it, and every one on a compliant base (`base_compliance`), pushes its carrier back and feels the carrier's acceleration. Off, it rides without acting back |
| `cylinder_entrained_air` | files with a hydraulic cylinder | on | The air entrained in the oil (`entrained_air_share`), which softens it. Off: the liquid's own bulk modulus |
| `cylinder_supply_dynamics` | files with a hydraulic cylinder | on | The hydraulic supply's pressure as pump, accumulator, relief valve and line make it. Off: it stands at its set value |

**Motion planning**

| Switch | In | Default | What it does |
| --- | --- | --- | --- |
| `corner_blending` | T S off, E on | | The next cycle segment starts while the current one is still braking |
| `input_shaping` | T S off, E on | | Input shaper (`profile.shaper_type`, `zvd` by default; `zv`, `zvdd`, `ei`, `ei2`) on the setpoints of the axes in `profile.shaper_axes` (all where empty) |
| `shaper_follows_pose` | T E S | off | With `input_shaping`: the shaper takes its frequency from the resonance the machine reports for the planned pose, and a second shaper (`profile.shaper2_frequency_hz` above 0) that of the machine's second mode there (`sim-cli modes`); one the machine does not report stays as configured. The T-gantry reports up to four modes (carriage, Z axis, frame, lean), the single axis one |

## `[geometry]`

| Key | In | Unit | Meaning | Source | Effect switch |
| --- | --- | --- | --- | --- | --- |
| `pulley_radius_m` | T E S | m | Effective radius of the motor pulleys. E: half Festo's effective diameter of 31.82 mm | datasheet | always |
| `stroke_x_m` | T E | m | Stroke of X; the axis runs from 0 to this value | datasheet | always |
| `stroke_z_m` | T E | m | Stroke of Z | datasheet | always |
| `stroke_m` | S | m | Stroke of the single axis | datasheet | always |
| `incline_deg` | S | deg | Incline of the single axis. 0 is level, 90 is vertical; gravity pulls towards −x | choice | `gravity` |
| `span_min_m` | T E S | m | Shortest free belt span. Sets the lengths of the belt sections | estimate (from a drawing) | `belt_stretch` |
| `z_com_drop_m` | T E | m | Centre of mass of the Z axis below the carriage at z = 0; it rises with z. Arm of the tilting moment | estimate | `load_dependent_friction`, `tool_flex` |
| `guide_spacing_m` | T E | m | Distance between the guide blocks that take the tilting moment | estimate (from a drawing) | `load_dependent_friction` |
| `z_tool_drop_m` | T E | m | Tool tip below the carriage at z = 0; it rises with z | estimate | `tool_flex` |

## `[mass]`

| Key | In | Unit | Meaning | Source | Effect switch |
| --- | --- | --- | --- | --- | --- |
| `carriage_kg` | T E S | kg | Carriage. On the T-gantry it moves in X only. E: chosen so that the simulator needs the torque Festo's formula gives | datasheet | always |
| `z_axis_kg` | T E | kg | The vertical axis without payload. It moves in X and Z. E: the mass Festo's formula holds against gravity | datasheet | always |
| `payload_kg` | T E S | kg | Payload, attached and released by the cycle | choice | `payload` |
| `guide_carriages_kg` | | kg | Optional: the part of `carriage_kg` that is the guide set's carriages. A guide set named as axis (`parts.axis = "HGH25CAx4"`) puts its carriages' mass (per carriage times their number) in its place in `carriage_kg`, and here. Absent = 0: the carriage holds no guide carriages, and the named ones are added | catalogue (named guide) | always |

## `[belt]`

| Key | In | Unit | Meaning | Source | Effect switch |
| --- | --- | --- | --- | --- | --- |
| `stiffness_ea_n` | T E S | N | Specific stiffness EA. A section of length L has the stiffness EA / L. E: from 0.045 % elongation at 300 N | datasheet | `belt_stretch` |
| `pretension_n` | T E S | N | Tension of the belt at rest without load | estimate, measurement | `belt_stretch` |
| `damping_n_s_m` | T E S | N s/m | Damping of every section on its stretch rate, whatever its length | estimate | `belt_damping` (not with `belt_material_damping`) |
| `mass_kg_m` | T E S | kg/m | Belt mass per length | datasheet (estimate in E) | `belt_mass` |
| `tooth_pitch_m` | T E S | m | Tooth pitch | datasheet | `tooth_meshing` |
| `tooth_force_n` | T E S | N | Amplitude of the tooth-meshing force | estimate | `tooth_meshing` |
| `tooth_mesh_stiffness_n_m` | T E S | N/m | Stiffness of the teeth in mesh on one driven pulley | estimate | `belt_tooth_stiffness` |
| `damping_time_s` | T E S | s | A section damps with its stiffness times this time | estimate | `belt_material_damping` |
| `tooth_jump_factor` | T E S | – | k of the climb-out law: the teeth jump when the effective pull exceeds k · z_m · p / r times the slack side's tension; 1 / the tangent of an effective flank angle (flank, friction and the tooth's give together). 2.4: a pulley drive with 10 of 25 teeth in mesh jumps at 1.5 times its pretension of effective pull (E, 10 of 20 teeth: 1.58), between the makers' rule of a pretension at least the effective pull and the slack side going slack at twice the pretension | estimate, bounds 1.2 to 4.8 (runs only with the effect) | `belt_tooth_jump` |

## `[friction_x]` and `[friction_z]`

One table per linear guide. `[friction_z]` exists on the T-gantry only (T E). On the single axis `[friction_x]` is its one guide.

| Key | In | Unit | Meaning | Source | Effect switch |
| --- | --- | --- | --- | --- | --- |
| `coulomb_n` | T E S | N | Coulomb (sliding) friction level, at the nominal guide load | estimate, measurement | `guide_friction` |
| `stiction_n` | T E S | N | Breakaway level. A value below `coulomb_n` counts as `coulomb_n` | estimate, measurement | `guide_friction` |
| `viscous_n_s_m` | T E S | N s/m | Viscous friction | estimate, measurement | `guide_friction` |
| `stribeck_m_s` | T E S | m/s | Speed over which the level falls from stiction to Coulomb. On the T-gantry `friction_x.stribeck_m_s` also sets how the cable chain's drag fades out at rest | estimate | `guide_friction` |
| `bristle_stiffness_n_m` | T E S | N/m | LuGre bristle stiffness σ₀ | estimate | `guide_friction` |
| `bristle_damping_n_s_m` | T E S | N s/m | LuGre bristle damping σ₁ | estimate | `guide_friction` |
| `preload_n` | T E S | N | Guide preload. The friction levels scale with (preload + load) | estimate | `load_dependent_friction` |
| `seal_drag_n` | | N | Optional: the part of `coulomb_n` and `stiction_n` that is the guide carriages' seals. A guide set named as axis (`parts.axis`) puts its seals' drag (HIWIN's printed maximum of two end seals per carriage, times the carriages; a guide row that prints none, Rexroth's and THK's, leaves the levels as they are) in its place in both levels, and here; in `[friction]` of the linear delta and in `[slide]` (`friction_coulomb_n`, `friction_breakaway_n`) alike where the config has no `[friction_x]`. Absent = 0: the levels hold no seal drag, and the named one is added | catalogue (named guide) | `guide_friction` |

Festo gives the friction of the EXCT only as a graph of torque over speed, so all of these are estimates in E.

## `[motor]`

| Key | In | Unit | Meaning | Source | Effect switch |
| --- | --- | --- | --- | --- | --- |
| `rotor_inertia_kgm2` | T E S | kg m² | Rotor inertia, the motor's alone. The gearbox's own inertia is `gearbox.inertia_at_input_kgm2` | datasheet | always |
| `friction_coulomb_nm` | T E S | N m | Coulomb friction on the motor shaft | estimate | `motor_friction` |
| `friction_viscous_nm_s_rad` | T E S | N m s/rad | Viscous friction on the motor shaft | estimate | `motor_friction` |
| `friction_smoothing_rad_s` | T E S | rad/s | Speed over which the Coulomb step is smoothed. On the T-gantry it also smooths the idlers' bearing friction | choice | `motor_friction` |
| `friction_breakaway_nm` | T E S D | N m | The shaft's breakaway torque at rest (seals and bearings). 1.5 times `friction_coulomb_nm` in every shipped config; a value below the Coulomb level counts as that level | estimate, bounds the Coulomb level to twice it | `motor_stiction` |
| `friction_stribeck_rad_s` | T E S D | rad/s | Speed over which the level falls from breakaway to Coulomb, exp(−(ω / ω_st)²). 2 | estimate, bounds 0.5 to 10 | `motor_stiction` |
| `ripple_fraction` | T E S | fraction | Torque ripple as a fraction of the torque | estimate | `torque_ripple` |
| `ripple_order` | T E S | 1/rev | Ripple periods per motor revolution | datasheet (poles and slots) | `torque_ripple` |
| `cogging_nm` | T E S | N m | Cogging torque amplitude | estimate | `torque_ripple` |
| `cogging_order` | T E S | 1/rev | Cogging periods per revolution | datasheet | `torque_ripple` |
| `torque_constant_nm_a` | T E S | N m/A | Torque per current. Also the back-EMF constant, unless `drive.back_emf_constant_v_s_rad` gives another. E: static torque 6 N m over stall current 4.7 A | datasheet | always (`back_emf` for the EMF) |
| `resistance_ohm` | T E S | Ω | Winding resistance of the equivalent winding. Siemens does not publish it for the 1FK2: worked out of its braking table (`siemens/winding_derived.csv`) | derived, bounds -9 / +17 %; datasheet where published | always |
| `inductance_h` | T E S | H | Winding inductance. Not published for the 1FK2 either | derived, as the resistance | always |
| `thermal_time_constant_s` | T E S | s | Thermal time constant of the winding. E: 31 min | datasheet | `winding_heating` |
| `pole_pairs` | T E S D | – | Pole pairs: the electrical speed per shaft speed, and with the torque constant the flux linkage ψ = k_t / p. 4 in the shipped configs. Siemens publishes it for the 1FK7 and 1FT7 (a motor by name sets it), not for the 1FK2 | estimate, bounds 3 to 5; catalogue for a 1FK7 or 1FT7 by name | `field_weakening` |
| `d_inductance_h` | T E S D | H | d-axis inductance as the winding has it (three times the phase value); `inductance_h` is the q axis's. The shipped configs and a 1FK7 or 1FT7 by name take it equal to `inductance_h` (surface magnets) | derived; bounds ±20 % | `field_weakening` |
| `winding_resistance_share` | T E S D | share | The winding's share of the thermal resistance to the surroundings; the rest is the stator and housing's. 0.3 | estimate, bounds 0.2 to 0.5 | `motor_thermal_nodes` |
| `winding_time_constant_s` | T E S D | s | Thermal time constant of the winding against the stator and housing, below `winding_resistance_share` times `thermal_time_constant_s`. 60 s | estimate, bounds 20 to 120 | `motor_thermal_nodes` |
| `stall_current_a` | T E S D | A | Stall current I_0: the static torque is k_t I_0. With `effects.iron_loss` the copper loss at it brings the winding to its rated rise, and the S1 check `motor-s1` starts at k_t I_0. A motor by name sets it; the rated current where the motor is an estimate (no iron loss then) | catalogue (by name); estimate | `iron_loss`, analysis |
| `s1_curve_speed_rad_s`, `s1_curve_torque_nm` | T E S D | rad/s, N m | Optional. The maker's printed S1 curve as points, the two arrays of the same length (at least two), speeds rising from 0 or above, torques not negative. The `motor-s1` verdict and the torque-speed chart read the torque linearly between them (the first below the first speed, the last beyond the last). Absent: the straight line from k_t I_0 to the rated point, as before | none | digitised from the maker's graph |
| `magnet_temperature_coefficient_1_k` | T E S D | 1/K | The magnets' flux per kelvin, −0.0012 (NdFeB loses about 0.12 % of its remanence per kelvin) | estimate, bounds −0.0013 to −0.0009 | `magnet_temperature` |
| `rated_current_a` | T E S | A | Rated current (RMS): the current at which the winding settles at the rated temperature rise. T S: the catalogue's 1.19 A. E: the catalogue's 3.75 A at 400 V. A motor by name sets the catalogue's own figure, which is up to 18 % above rated torque over the static torque constant | datasheet | `winding_heating`; `motor-thermal` always |
| `rated_temperature_rise_k` | T E S | K | Temperature rise the winding settles at with the rated current. Also the limit of `motor-thermal` | datasheet | `winding_heating`; the verdict always |
| `start_temperature_rise_k` | T E S | K | Temperature rise at the start of a simulation | choice | `winding_heating` |
| `max_current_a` | T E S | A | Maximum current. Where saturation is referred to, and with saturation on the limit of the current setpoint | datasheet | `torque_saturation` |
| `torque_constant_at_max_current_nm_a` | T E S | N m/A | Torque constant at the maximum current. Must not exceed `torque_constant_nm_a`. E: 18 N m at 15.1 A | datasheet | `torque_saturation` |
| `brake_torque_nm` | T E S | N m | Torque each motor's holding brake holds while the drives are disabled; it slips beyond. The most the brake ever gives, also when it engages at speed | datasheet (estimate in E) | `holding_brake` |

## `[brake]`

The holding brakes' timing, one for all brakes of a machine. In every shipped config and machine file that has a holding brake; optional in a config file (0).

| Key | In | Unit | Meaning | Source | Effect switch |
| --- | --- | --- | --- | --- | --- |
| `engage_delay_s` | T E S | s | From the moment the brakes are asked to hold until they hold (a spring-applied brake's closing time). 0.03 in all files, bounds 0.01 to 0.06 | estimate: the Siemens motor data in `catalog/` gives no brake times | `brake_delay` |
| `release_delay_s` | T E S | s | From the moment the drives come on until the brakes let go (opening time); meanwhile the drive holds against the brake. 0.06 in all files, bounds 0.03 to 0.15 | estimate, as above | `brake_delay` |

## `[gearbox]`

Between motor shaft and pulley. Stiffness, damping and backlash are given at the output side. In E this is the coupling: ratio 1, no backlash, no loss.

| Key | In | Unit | Meaning | Source | Effect switch |
| --- | --- | --- | --- | --- | --- |
| `ratio` | T E S | – | Motor revolutions per pulley revolution | datasheet | always |
| `efficiency` | T E S | fraction | Efficiency at full load | datasheet | `gearbox_efficiency` |
| `backlash_rad` | T E S | rad | Backlash at the output. T S: 2.04e-3 rad, the 7 arcmin of the NRB080-04-5 | datasheet | `gearbox_backlash` |
| `stiffness_nm_rad` | T E S | N m/rad | Torsional stiffness | datasheet (estimate in E) | `belt_stretch` |
| `tooth_skip_rad` | S | rad | Optional: the rotor angle by which the input jumps ahead of the flanks when the fault `gearbox`/`tooth_skip` strikes, one tooth of the input pinion (2π / 20 teeth); bounded 0.1 to 0.6 | estimate | `belt_stretch` |
| `damping_nm_s_rad` | T E S | N m s/rad | Torsional damping | estimate | `belt_stretch` |
| `inertia_at_input_kgm2` | T E S | kg m² | The gearbox's own inertia at its input. It turns with the rotor and is added to `motor.rotor_inertia_kgm2` in the model. 0 in all three configs; a gearbox by name sets the catalogue value | datasheet | always |
| `efficiency_torque_nm` | T E S D | N m | The output torque at which `efficiency` holds: the rated torque, where makers give "efficiency at full load" (T S: 110, the NRB080's; D2 D3 H4: 259, the SP+ 100's T2N; the joint kit's strain wave gears their rated torque). With the drag, the teeth's efficiency is what is left of `efficiency` there | datasheet | `gearbox_drag` |
| `no_load_torque_nm` | T E S D | N m | No-load running torque at the input at `no_load_speed_rpm` and 20 °C. T S: 0.275 (the NRB080, one stage: Neugart's PLE080 class); D2 D3: 0.93 (WITTENSTEIN SP+ 100 MF two stages, i = 20, T012); D4: 0.2 (PLE080 two stages); the arm 0.5 and SCARA 0.2 (read off Harmonic Drive's chart, sizes 32 and 25 at 2000 r/min); 0 on a coupling | datasheet, bounds the maker's range or ±20 to 25 % | `gearbox_drag` |
| `no_load_speed_rpm` | T E S D | r/min | Input speed at which `no_load_torque_nm` holds. 3000 (2000 for the strain wave gears) | catalogue convention | `gearbox_drag` |
| `lost_motion_band_rad` | T E S D | rad | Twist beyond the backlash over which the flanks' stiffness rises from 0 to `stiffness_nm_rad`. 1.454e-4 (half an arcmin) for the planetary gearboxes, 0 for strain wave gears and couplings | estimate, bounds 0 to 1 arcmin | `gearbox_lost_motion` |
| `hysteresis_rad` | T E S D | rad | Width of the hysteresis loop at zero torque, 2 T_h / K1. 2.9e-4 (1 arcmin) for the strain wave gears, 5.8e-4 at ratio 50 (Harmonic Drive's hysteresis loss); 1.454e-4 for the belt machines' planetary gearboxes and the SP+ 100 of D2 and D3 (half an arcmin; WITTENSTEIN publishes none) | datasheet (strain wave), estimate, bounds 0 to 1 arcmin | `gearbox_lost_motion` |
| `hysteresis_stiffness_factor` | T E S D | – | Optional. Dahl's stiffness at a reversal of the hysteresis loop (how fast the friction torque builds up when the twist turns round) over `stiffness_nm_rad`. Absent: 1 (no maker publishes the loop's shape at a reversal; a measured loop sets it) | optional, default 1 | `gearbox_lost_motion` |
| `transmission_error_orders` | every config with a gearbox but the winder's | – | Orders n of the transmission error Σ A sin(n s + p), per turn of the gearbox's output. In `rack.toml`: the pinion's 1, 2, 3 and its teeth's; `[]` in the others; a strain wave gear's first is twice its ratio (`kuka-iiwa14.toml` 320, `franka-fr3.toml` 240) | measured on another rack drive | `transmission_error` |
| `transmission_error_amplitudes_rad` | `rack.toml` | rad | Their amplitudes A at the output, one per order | measured on another rack drive | `transmission_error` |
| `transmission_error_phases_deg` | `rack.toml` | deg | Their phases p, one per order | 0 | `transmission_error` |
| `mesh_stiffness_factor` | T E S D | – | Optional. The mesh friction's presliding stiffness (the bristle against the housing) over `stiffness_nm_rad`. Absent: 1 (K1; no maker publishes a gear's presliding) | optional, default 1 | `gearbox_mesh_friction` |
| `stiffness_t1_nm`, `stiffness_t2_nm` | T E S D | N m | The knees T1 and T2 of the three-segment stiffness. Harmonic Drive's Table 43, ratio 80 and up: 29 and 108 (size 32), 14 and 48 (size 25). A planetary gearbox: both at its rated torque | datasheet | `gearbox_stiffness_curve` |
| `stiffness_k2_nm_rad`, `stiffness_k3_nm_rad` | T E S D | N m/rad | K2 between the knees, K3 beyond. 1.1e5 and 1.2e5 (size 32), 5.0e4 and 5.7e4 (size 25). A planetary gearbox: both `stiffness_nm_rad` | datasheet | `gearbox_stiffness_curve` |

## `[pulley]`

| Key | In | Unit | Meaning | Source |
| --- | --- | --- | --- | --- |
| `inertia_kgm2` | T E S | kg m² | Inertia of one motor pulley, without the belt. Estimate in E | datasheet |

## `[frame]`

T-gantry, and machine files whose `machine.frame` names these values. With `effects.frame_compliance`: the beam and its mounting as one mass on a spring in X.

| Key | In | Unit | Meaning | Source |
| --- | --- | --- | --- | --- |
| `mass_kg` | T E | kg | Modal mass of the frame | estimate, measurement |
| `stiffness_n_m` | T E | N/m | Stiffness of the frame in X | estimate, measurement |
| `damping_n_s_m` | T E | N s/m | Damping of the frame mode | estimate, measurement |

## `[tool_flex]`

T-gantry, and machine files whose `machine.lean` node names these values (`machines/t-gantry.toml`). With `effects.tool_flex`: the guide of the Z axis gives way sideways and in tilt.

| Key | In | Unit | Meaning | Source |
| --- | --- | --- | --- | --- |
| `lateral_stiffness_n_m` | T E | N/m | Sideways stiffness of the Z guide | estimate |
| `tilt_stiffness_nm_rad` | T E | N m/rad | Tilt stiffness of the Z guide | estimate |
| `damping_n_s_m` | T E | N s/m | Damping of the leaning motion | estimate |
| `z_axis_bending_stiffness_nm2` | T E | N m² | With `effects.z_axis_bending`: the Z axis's bending stiffness E I. Its centre of mass h below the carriage gives way h³ / (3 E I) more, and the tool at h_t moves h² (3 h_t − h) / (6 E I) per newton there. An aluminium profile of about 60 × 40 mm: 1.4e4; bounds 0.7e4 to 2.8e4 | catalogue |
| `belt_offset_m` | T E | m | With `effects.belt_run_offset`: how far the belt's two upper vertical runs (sections 1 and 3) reach the clamp to either side of the Z axis's line: the guide's tilt θ lifts one run's end and lowers the other's by it times θ, the moment (T₁ − T₃) times it on the lean. The pulleys' diameter: 0.04 m (EXCT-30 0.0318 m). In machine files the lean node's `belt_offset_m` names it | choice |

## `[beam]`

T-gantry. With `effects.beam_sag`: the X beam as a simple span between the posts; carriage, Z axis and payload, m g, sag it under the carriage at a from the left post by m g a² b² / (3 E I L), b = L − a (L³ / (48 E I) per newton in the middle), and the tool is that much lower. That is quasi-static; with `effects.beam_vertical_mode` the beam's first vertical mode with the carriage on it is a coordinate of its own (in the middle of the default gantry 59.72 Hz with a stiff belt; on the default belt the Z axis's own mode on it, 79 Hz, rides on the beam through −m_z and the belt's vertical runs and the two couple to about 51 and 130 Hz: M = [[14.563, −7.128], [−7.128, 7]] kg in (w, z), K = diag(2.050·10⁶, 1.73·10⁶) N/m; higher towards the posts): mass m_c + m_z + M and the belt's runs riding on it (0.128 kg of vertical runs and a third of the tilting horizontal ones, 0.069 kg; their weight, 0.232 kg, sags the beam with `beam_sag` too), stiffness the span's `1 / span_compliance`, M = ∫ μ φ² for the span's static shape (17 μ L / 35 in the middle).

| Key | In | Unit | Meaning | Source |
| --- | --- | --- | --- | --- |
| `span_m` | T E | m | Span between the posts. T: the motors at `geometry.span_min_m` beyond each end of the stroke, 1.3; E: Festo's drive heads 1354 mm apart | T geometry, E CAD |
| `carriage_at_zero_m` | T E | m | The carriage's distance from the left post at x = 0. T 0.15, E 0.177 (the stroke in the middle) | T geometry, E estimate |
| `bending_stiffness_nm2` | T E | N m² | The beam's E I. T: item's 80 × 80 mm light profile, 93842; E: 7.3e5, bounds 4.7e5 to 1.8e6 | catalogue (T), estimate (E) |
| `mass_kg_m` | T E | kg/m | With `effects.beam_vertical_mode`: the beam's mass per metre, for the mode's modal mass. T 5.33 (the same profile), E 13.5 | catalogue (T), derived (E) |
| `damping_ratio` | T E | | With `effects.beam_vertical_mode`: the mode's damping ratio ζ with the carriage and the Z axis on the beam, c = 2 ζ √(k (m_c + m_z + M)). A bolted aluminium structure: 0.01; bounds 0.003 to 0.03 | estimate |

## `[base]`

Every machine and machine file. With `effects.base_compliance` the frame or stand under the whole machine is a rigid body on springs: each direction with a stiffness above 0 is a state of its own (`sim_components::base`, model reference "Compliant base"). Directions in the frame of the tool pose's x, y, z (the slides' x along their axis); a tilt turns about `pivot_m`. Off in every shipped config: the values are typical, not measured. Signals `base.<x|y|z|rx|ry|rz>` (m, rad). With `effects.base_reaction` the coupling is two-way (model reference "Compliant base"), with the signal `power.base` (W), and `mass_kg` (`inertia_*_kgm2`) has to be more than what the machine moves on the base along that direction.

| Key | Unit | Meaning |
| --- | --- | --- |
| `pivot_m` | m | The point the base tilts about, (x, y, z) in the tool pose's frame: where the tool would be at that pose, an axis the machine lacks at 0. On the T-gantry (0, 0, 0) is the tool's tip at x = z = 0, 0.7 m (`geometry.z_tool_drop_m`) under the carriage; on the flying saw it is at the carriage's height |
| `mass_kg` | kg | Everything that sways with the base, the machine on it included: the frequency of a direction is sqrt(k / M) / 2π |
| `inertia_x_kgm2`, `inertia_y_kgm2`, `inertia_z_kgm2` | kg m² | The same about the axes through the pivot, for the tilts. With `effects.base_reaction` (and where an obstacle can push) it must be more than the machine's own at its start pose, else the config is refused; the machine's products of inertia come on top |
| `stiffness_x_n_m`, `stiffness_y_n_m`, `stiffness_z_n_m` | N/m | Translation stiffness; 0 rigid |
| `tilt_stiffness_x_nm_rad`, `tilt_stiffness_y_nm_rad`, `tilt_stiffness_z_nm_rad` | N m/rad | Tilt stiffness; 0 rigid |
| `damping_ratio_x`, `_y`, `_z`, `_rx`, `_ry`, `_rz` | – | Damping ratio of each direction, c = 2 ζ sqrt(k M); 0.02 (welded steel) in all configs |

The shipped values, all estimates with `[bounds]` (stiffness ÷ 2.5 to × 2.5, mass 0.6 to 1.6 times, damping 0.01 to 0.05):

| Machines | Base | Values |
| --- | --- | --- |
| D2, D3 (and its conveyor config), D4, H4, linear delta, parallel SCARA, `planar-delta.toml` | A welded steel picker frame with the robot, 300 kg | x, y 2.7e6 N/m (15 Hz), z 1.9e7 N/m (40 Hz); tilts rigid |
| T-gantry, EXCT-30, the gantry machine files, hexapod | The stand under the gantry with it, 150 kg | x, y 2.4e6 N/m (20 Hz), z 1.5e7 N/m (50 Hz); tilts rigid |
| Single axis, screw, rack and linear motor axes, `single-axis.toml` | The machine bed, 100 kg | along the axis 2.5e6 N/m (25 Hz); the rest rigid |
| Rotary table; the cable robots and the crank and cam machines (the same values) | The table's stand, 20 kg m² about z | twist 7.1e5 N m/rad (30 Hz) |
| Six-axis arm | The pedestal, 60 kg m² about the floor in tilt, 10 about z | tilts 1.5e6 N m/rad (25 Hz), twist 6.3e5 N m/rad (40 Hz) |
| SCARA | The column and its table, 30 kg m² in tilt, 5 about z | tilts 1.1e6 N m/rad (30 Hz), twist 3.2e5 N m/rad (40 Hz) |

## `[gantry]`

Machine files whose `machine.gantry` node names these values (`machines/dual-gantry.toml`, and the H-bot, CoreXY and rack gantry files with the effect off). With `effects.gantry_yaw`: the bridge's yaw. The node may name any keys; these are the shipped files'.

| Key | In | Unit | Meaning | Source |
| --- | --- | --- | --- | --- |
| `width_m` | files | m | Distance between the bridge's two sides (its guides, where its drives are) | geometry |
| `inertia_kgm2` | files | kg m² | The bridge's own inertia about a vertical axis through its centre, without the bodies that move across it | estimate, bounds |
| `stiffness_nm_rad` | files | N m/rad | What holds the yaw beside drives and belts: the bridge's joints on its carriages and their guide blocks | estimate, bounds |
| `damping_nm_s_rad` | files | N m s/rad | Damping of the yaw | estimate, bounds |
| `sync_tolerance_m` | dual gantry | m | The synchronisation error (width times yaw) check `gantry-sync` allows; 0.1 mm | choice |
| `sync` | dual gantry | – | How the gantry's two drives keep in step (read where its node names two drives, the first the master, whether or not the bridge yaws): `"plain"` each follows the common setpoint; `"master_slave"` the slave's position loop follows the master's actual position; `"cross_coupled"` the synchronisation error goes back to both speed commands with `sync_gain_1_s` ([machine files](machine-files.md#a-gantry-that-yaws-and-tools-on-rotary-axes)). `"plain"` as shipped | choice |
| `sync_gain_1_s` | dual gantry | 1/s | With `sync = "cross_coupled"`: the gain k of the synchronisation error on both speed commands; Kv1 Kv2 / (Kv1 + Kv2) halves the yaw of unequal loops at a steady speed. 25 as shipped (unused there) | choice |

## `[idler]`

T-gantry, and machine files whose `machine.idler` nodes name these values. With `effects.idlers`: the four carriage idlers and the one at the bottom of the Z axis, all alike. The table has to be present and `radius_m` positive even with the effect off.

| Key | In | Unit | Meaning | Source |
| --- | --- | --- | --- | --- |
| `inertia_kgm2` | T E | kg m² | Inertia of one idler | estimate |
| `radius_m` | T E | m | Radius at which the belt runs | estimate |
| `friction_nm` | T E | N m | Bearing friction torque of one idler | estimate |

## `[cable_chain]`

With `effects.cable_chain`: the chain is fixed at the x = 0 end, so half of every metre the carriage travels joins the run that moves with it. On the single axis with an incline, the weight of that run pulls along the axis like the carriage's.

| Key | In | Unit | Meaning | Source |
| --- | --- | --- | --- | --- |
| `mass_kg_m` | T E S | kg/m | Mass of the chain with its cables per length | estimate |
| `length_at_zero_m` | T E S | m | Length of chain that moves with the carriage at x = 0 | estimate |
| `drag_n` | T E S | N | Constant drag force against the motion in X | estimate |
| `cables_kg_m` | none | kg/m | Optional, read by `parts.cable_chain`: the mass per metre of the cables and hoses in the chain. Absent: the filling the maker's clearance height is stated for | none |
| `min_bend_radius_m` | none | m | Optional, read by `parts.cable_chain`: the tightest bend the cables bear; a chain that bends tighter is refused | none |

## `[process]`

With `effects.process_force`: a force on the tool tip (single axis: on the carriage) while the cycle dwells. On a program (`--path`) the same force acts along the moves at a feed (G1, G2, G3, a RAPID move at a speed, a KRL LIN or CIRC at `$VEL.CP`), and with it the three of the path's own directions below. Rapids, moves at the axes' limits, a path file and a program's dwells have none; the result says so where no move of the path has a feed.

| Key | In | Unit | Meaning | Source |
| --- | --- | --- | --- | --- |
| `force_x_n` | T E S | N | Force on the tool in X. May be negative | choice |
| `force_z_n` | T E | N | Force on the tool in Z (positive is upwards) | choice |
| `force_<axis>_n` | machine files | N | Force on the tool along each axis of a machine file (`force_y_n` on the H-bot, the CoreXY and the portal). Read only with the effect on | choice |
| `force_tangential_n` | T E S | N | Optional, in no shipped file: 0. Along a feed move, against the motion (a cutting force) | choice |
| `force_normal_n` | T E | N | Optional, in no shipped file: 0. Along a feed move, to the left of the motion as the path reads its arcs (the first axis to the right, the second up); refused on a single axis | choice |
| `force_axial_n` | E | N | Optional, in no shipped file: 0. Along a feed move, on the third linear axis (positive is upwards); refused with fewer than three | choice |

## Motor kinds

`motor.kind` chooses the motor each drive turns (see [model reference](model-reference.md#stepper-motor)). Without it, or with `"servo"`, the permanent-magnet servo motor of the rest of this page, bit for bit as before. The keys below are read only for their kind, and any config may have them (`analysis::RATINGS_BEYOND_DEFAULT`). The servo's keys stay required for every kind (the stepper and the induction motor read `resistance_ohm`, `inductance_h`, `torque_constant_nm_a`, `rated_current_a`, `max_current_a`, the thermal and the drive's keys as said below; the rest is read and not used).

| Key | In | Unit | Meaning | Source |
| --- | --- | --- | --- | --- |
| `motor.kind` | ST IL | – | `"servo"` (default), `"stepper"` or `"induction"` | choice |
| `motor.rotor_teeth` | ST | – | Stepper: rotor teeth N, 50 for a 1.8° motor (4 N full steps a turn) | datasheet |
| `motor.detent_torque_nm` | ST | N m | Stepper, with `effects.detent_torque`: the detent torque's amplitude, 4 N periods a turn | estimate (a few % of the holding torque), bounds |
| `motor.pull_out_speed_rad_s`, `motor.pull_out_torque_nm` | in none | rad/s, N m | Stepper: the maker's torque curve, two lists of equal length with rising speeds. The verdict `motor-peak` then allows at most this torque at a speed, and at most what the circuit gives. A stepper by name with a printed curve sets them | datasheet |
| `effects.detent_torque` | ST | – | Stepper: the detent torque on (`false` or absent: off) | choice |
| `drive.stepper_control` | ST | – | Stepper: `"open_loop"` (default: a step and direction drive) or `"closed_loop"` (an encoder on the shaft, field-oriented under the speed and position loops; `current_kp_v_a` = L / T, `current_tn_s` = L / R; see [model reference](model-reference.md#closed-loop-stepper)). Closed loop reads neither `microsteps` nor `stepper_current_a` | choice |
| `effects.standstill_current_reduction` | ST | – | Open-loop stepper: the drive lowers its current while the step generator stands (`false` or absent: off). Refused closed loop, where the current follows the torque anyway | choice |
| `drive.standstill_current_share` | ST | – | With it: the share of `stepper_current_a` left at standstill, over 0 up to 1 | estimate (a drive's setting), bounds |
| `drive.standstill_delay_s` | ST | s | With it: the time without a step before the current is lowered, at least 0 | estimate (a drive's setting), bounds |
| `ratings.stepper_torque_reserve` | ST | – | Closed-loop stepper: the least share of its torque-speed curve the cycle has to leave free (check `stepper-torque-reserve`; no key: not judged) | estimate (0.2), bounds |
| `drive.microsteps` | ST | – | Stepper, open loop: microsteps per full step, a whole number up to 4096 | choice |
| `drive.stepper_current_a` | ST | A | Stepper, open loop: the current vector's amplitude the drive sets, sqrt 2 times a phase's current in a full step. The holding torque is `torque_constant_nm_a` times it; `rated_current_a` (the same kind of amplitude) is where the winding settles at its rated rise. Every stepper rating here (`stepper_current_a`, `rated_current_a`, `max_current_a`, the drive's `ratings.drive_*_current_a`) is judged as that vector amplitude, a phase's peak current: phase peak, and a datasheet RMS value must be multiplied by √2 (a motor by name comes converted); a datasheet that gives RMS amperes per phase needs them multiplied by sqrt 2 (a catalogue's A/phase of a sine-driven winding is RMS, a chopper's current setting often a peak). For a stepper `resistance_ohm`, `inductance_h` and `torque_constant_nm_a` are a phase's, the supply is `drive.bus_voltage_v` | datasheet's A/phase, choice |
| `motor.rated_voltage_v`, `motor.rated_frequency_hz` | IL | V, Hz | Induction: the name plate's line-to-line voltage and frequency. Its rated speed is `drive.rated_speed_rad_s` (rated slip against the synchronous speed), its rated torque `drive.rated_torque_nm`, its pole pairs `motor.pole_pairs` | datasheet |
| `motor.rotor_resistance_ohm`, `magnetizing_inductance_h`, `stator_leakage_inductance_h`, `rotor_leakage_inductance_h` | IL | Ω, H | Induction: the equivalent circuit per phase (star); the stator resistance is `resistance_ohm` | datasheet where the maker gives it, else estimate, bounds |
| `motor.rated_iron_loss_w` | IL | W | Induction, needed with `effects.iron_loss`: the iron loss at the rated voltage and frequency. A motor by name brings it, with the stator's resistance lowered to match: 20 % of its printed losses at full load, the average of common motors (15 to 25 %) | estimate, with bounds |
| `drive.induction_control` | IL | – | Induction: `"foc"` (field-oriented, under the speed and position loops; `current_kp_v_a` = sigma L_s / T, `current_tn_s` = sigma L_s / R_sigma) or `"vf"` (open loop) | choice |
| `drive.vf_boost_v` | IL | V | Induction, V/f: the line-to-line voltage at 0 Hz | choice |
| `drive.vf_slip_compensation` | IL | – | Induction, V/f: raise the frequency by the rated slip times the estimated torque over the rated torque | choice |
| `drive.slip_compensation_filter_s` | IL | s | Optional, induction V/f with slip compensation: the time constant of the filter on the estimated torque. Absent: the rotor's time constant L_r / R_r, as before | choice |

## A motor's own tables

In a machine file and on the arms, `[motor.<id>]`, `[gearbox.<id>]`, `[drive.<id>]`, `[ratings.<id>]`, `[strain_wave.<id>]`, `[joint.<id>]` and `[parts.<id>]` give the motor
`<id>` its own values over the shared tables, key by key; each key has to be one the shared table has, with its meaning,
unit and mark there. `[parts.<id>]` takes `motor`, `motor_supply`, `gearbox` and `drive` (not `belt` or `axis`, which
are the machine's). A motor with parts of its own and no `drive.<id>.velocity_kp_nm_s_rad` gets that gain retuned for
them as `[parts]` retunes the shared one (from the shared gain, by its own inertia and rotor; `drive.<id>.kv_1_s`
lowered with it where its position loop needs it, see [user guide](user-guide.md#check-a-real-catalogue-machine)); one
the config gives stays. See [machine files](machine-files.md#motors-that-differ). The portal of `machines/xyz-portal.toml`
has them for its Z motor, the arms' configs for their wrists (`[motor.4]` to `[motor.6]` on the six-axis arm, joints 3 and 4 on the SCARA) and the palletiser for each of its joints. A config of a registered machine may give a motor its own tables though the default config has none for it (a seventh joint).

## A machine file's screws, racks, linear motors and strain wave gears

In a machine file, each `screw`, `rack`, `linear_motor` node and each `rotary` node's `strain_wave` names a table of
its values by its path (any name: `[screw_z]` in `machines/screw-portal.toml`, `[rack_x]` in
`machines/rack-gantry.toml`). That table is laid out as the joint kit's `[screw]`, `[rack]`, `[linear_motor]` or
`[strain_wave]` (the tables below; every key is required there as in the kit; the models in
[mechanisms](mechanisms.md)), and is checked against that layout key by key. A screw's and a rack's dimensions and
ratings are what its maker's catalogue lists for the article ([catalogue] where one is named, estimates in the
shipped files); efficiency, stiffness, preload and the load ratings of an unnamed size are [estimate] and have
`[bounds]` entries, as `screw_z.efficiency = [0.85, 0.95]` and `rack_x.stiffness_n_m = [6.0e7, 1.5e8]`. A rotary
node's axis takes its limits in rad (`[axis.<id>]` below).

The same tables, under their own names, are read by the joint kit (`crates/machine-joint-kit/config/`), the hexapod,
the tripod, the parallel SCARA, the wafer handler, the flying saw and the mover track. Each key is required where its
table is read, unless it says otherwise.

### `[screw]`

A ball screw (`transmission::BallScrew`) coupled straight to its motor. Read by the joint kit's screw axis
(`screw.toml`), the SCARA's quill (`scara.toml`, `scara-tool.toml`), an arm's prismatic joint without `[rack]`, the
hexapod's and the tripod's legs, the parallel SCARA's quill, the wafer handler's lift, the measured ball screw
(`datasets/isw-ball-screw-axis/machine.toml`) and as `[screw_z]` the machine files `screw-portal`, `portal-c`,
`five-axis` and `five-axis-table`. `parts.axis` with a ball screw by name (`catalog/hiwin/ball_screws.csv`) sets lead,
both diameters and both load ratings, and where the row has them the nut's stiffness, preload, efficiency and `max_dn`;
length and mounting stay the config's. Its signals are `screw.<id>.speed`, `.dn`, `.damage_rate_pos` and
`.damage_rate_neg` (each nut half's), and with the ratings of the thrust bearing `.bearing_load`, `.bearing_damage_pos`
and `.bearing_damage_neg` (each ball set's).

Values in the order screw axis (HIWIN's nut 25 x 20) / SCARA and parallel SCARA (15 x 20) / hexapod (25 x 10) / tripod
(20-10K3-FDC) / wafer handler (15 x 10) / `[screw_z]` of the machine files (15-10K3-FDC-3) / measured ball screw
(40 x 40). Since 24 December 2026 the shipped screws are HIWIN's: diameters, lead, load ratings and d n are read from
`catalog/hiwin/ball_screws.csv` ([catalogue]), the preload is HIWIN's light one, 3 to 5 % of Ca ([chosen]), and the nut's stiffness the
printed one at that preload (HIWIN's M38); the bearings, the efficiency and the damping stay [estimate]. Of the measured
screw only the nominal diameter and the length have a source.

| Key | Unit | Meaning | Default |
| --- | --- | --- | --- |
| `lead_m` | m | Travel per turn of the screw; the ratio is 2π / lead | 0.02 / 0.02 / 0.01 / 0.01 / 0.01 / 0.01 / 0.04 |
| `nominal_diameter_m` | m | Nominal diameter d: the shaft's inertia (a solid steel cylinder of it), the lead angle atan(lead / (π d)), d n | 0.025 / 0.015 / 0.025 / 0.02 / 0.015 / 0.015 / 0.04 |
| `root_diameter_m` | m | Root diameter: the section for the shaft's stiffness, critical speed and buckling load; at most the nominal diameter | 0.021744 / 0.012324 / 0.022324 / 0.017324 / 0.012869 / 0.012869 / 0.0337 |
| `length_m` | m | Between the bearings (from the fixed bearing to the free end with `fixed-free`): the stroke, the nut and the run-outs | 1.0 / 0.3 / 0.35 / 0.35 / 0.4 / 0.45 / 1.8 |
| `mounting` | – | The shaft's ends: `"fixed-free"`, `"supported-supported"`, `"fixed-supported"` or `"fixed-fixed"`; sets the factors of the critical speed and the buckling load, and with `"fixed-fixed"` the shaft's stiffness over the nut's place | fixed-supported / fixed-free / fixed-supported / fixed-supported / fixed-free / fixed-supported / fixed-supported |
| `efficiency` | – | Above 0 and at most 1: a catalogue's lumped efficiency, driving and driven back. Replaced by the lead's efficiency with `effects.screw_lead_efficiency` | 0.9 in all; bounds 0.85 to 0.95 (screw axis, hexapod, tripod, machine files, measured screw) |
| `friction_coefficient` | – | With `effects.screw_lead_efficiency` (read only then): the balls' rolling friction μ, η = (1 − μ tan β) / (1 + μ / tan β); a screw that locks itself driven back is refused. THK's general value | 0.003 (not in the machine files); bounds 0.002 to 0.01 |
| `nut_stiffness_n_m` | N/m | The nut's axial stiffness, in series with the shaft and the bearings | 2.889e8 / 1.156e8 / 3.113e8 / 2.428e8 / 1.965e8 / 1.965e8 / 1e9; bounds 2.17e8 to 3.61e8 (screw axis), 2.34e8 to 3.89e8 (hexapod), 1.47e8 to 2.46e8 (machine files), 5e8 to 2e9 (measured) |
| `bearing_stiffness_n_m` | N/m | The fixed bearing's axial stiffness, in the same series | 7.5e8 / 4e8 / 7.5e8 / 5e8 / 4e8 / 3e8 / 1e9; bounds 5e8 to 1e9 (screw axis, hexapod), 3e8 to 8e8 (tripod), 2e8 to 4.5e8 (machine files), 5e8 to 2e9 (measured) |
| `stiffness_ea_n` | N | Optional: the shaft's stiffness E A in tension, which over the length between nut and bearing is the third spring of the series. Without it E = 206 GPa times the area at `root_diameter_m` | none shipped |
| `fixed_bearing_at_m` | m | With `effects.screw_stiffness_with_position` (read only then): the joint's travel at which the fixed bearing stands; the nut is \|q − it\| from the bearing. [estimate] at the motor, half the run-out (`length_m` less the stroke) before the stroke's start | −0.1 / −0.05 (SCARA, quill travelling down), 0.25 (parallel SCARA, motor on the plate above) / −0.075 / −0.075 / −0.05 / 0.375 (motor above the Z stroke) / −0.54 |
| `axial_damping_ratio` | – | Optional, 0 where absent, below 1: the damping ratio ζ of the mass behind the nut on the screw's axial spring k (nut, bearings, guides), a damper c = 2ζ √(k m) across the screw's spring alone, k at the softest place (with `effects.screw_stiffness_with_position` the ratio holds wherever the nut is: c follows √k, and the gear's damper in series is laid out anew there), m the mass the screw moves without the payload; the gearbox's damper bridges its own spring, the two in series (`transmission::Converter`) | 0.04 in all; bounds 0.02 to 0.06 (where the stiffnesses have bounds). [estimate] Hosseinkhani, PhD thesis, University of Waterloo 2013, Table 3.5: the axial mode of a ball screw drive at 865 rad/s, ζ 0.04 |
| `preload_n` | N | The nut's preload, at least 0: its drag torque K F l / (2π), K = 0.05 / sqrt(tan β) (THK), with `effects.guide_friction` or `joint_friction`, and the loads on the nut's two halves the life is reckoned from (ISO 3408-5:2006, 7.1.3 with the operating preload 0.6 F; the halves' lives combined by 7.2.3, Eq. (39.1)) | 503 / 247 / 618 / 443 / 365 / 365 / 1953; bounds 0.7 and 1.3 times it, 1000 to 4000 (measured) |
| `dynamic_load_rating_n` | N | Ca, for each nut half's life L10 = (Ca / (fw F))³ 10⁶ turns, the halves combined by ISO 3408-5's Eq. (39.1); `screw-life` against `ratings.required_life_h` | 16769 / 6178 / 12356 / 11082 / 9120 / 9120 / 40000; bounds ±10 % (screw axis, hexapod, machine files), 30000 to 60000 (measured) |
| `static_load_rating_n` | N | C0a: `screw-static` holds the axial force within C0a over `static_safety_factor` | 42071 / 12317 / 33048 / 26086 / 19319 / 19319 / 80000 |
| `load_factor` | – | fw on the load in the life: smooth running without shocks, 1.0 to 1.2 in the makers' tables | 1.2 in all |
| `static_safety_factor` | – | See `static_load_rating_n` | 2 in all |
| `critical_speed_factor` | – | `screw-speed`: the screw's speed within this share of its first bending mode's speed (makers ask 0.8) | 0.8 in all |
| `buckling_safety_factor` | – | `screw-buckling`: the axial force (pulling too) within Euler's buckling load over this | 2 in all |
| `max_dn` | mm r/min | `screw-dn`: d n allowed for the nut's ball return, d in mm; 0 judges none | 220000; measured 160000 |
| `bearing_dynamic_load_rating_n`, `bearing_static_load_rating_n`, `bearing_preload_n`, `bearing_max_speed_rpm` | N, N, N, 1/min | Optional: the bearing that takes the thrust, as `parts.screw_bearing` brings it. `screw-bearing-life` (each ball set's share of the force and the preload over C, cubed, the sets combined as the nut's halves) against `ratings.required_life_h`, `screw-bearing-static` against C0 / `static_safety_factor`, `screw-bearing-speed`; a speed of 0 judges none | in none |

### `[rack]`

A pinion on a rack (`transmission::RackPinion`) behind the joint's gearbox. Read by the joint kit's rack axis
(`rack.toml`), the arm on a track (`arm-on-track.toml`, `arm-on-track-tool.toml`, see [arms](#arms-six-axis-arm-scara-palletiser-arm-on-a-track)),
the flying saw (`flying-saw.toml`, `flying-saw-cam.toml`) and as `[rack_x]` the machine files `rack-gantry` and
`dual-gantry`. All shipped files have the same values: Neugart's pinion PK1-2-27H-115 ([catalogue]
`catalog/neugart/pinions_pk1.csv`; until 24 December 2026 30 teeth of no maker), the mesh [estimate], with the same bounds. Signal `rack.<id>.feed_force`.

| Key | Unit | Meaning | Default |
| --- | --- | --- | --- |
| `module_m` | m | Normal module m | 0.002 |
| `teeth` | – | The pinion's teeth z; its pitch radius m z / (2 cos β) | 27 (28.648 mm, 180 mm per turn) |
| `helix_angle_deg` | ° | Helix angle β, at least 0 and below 45 | 19.5283 |
| `pressure_angle_deg` | ° | Optional: normal pressure angle α_n, above 0 and below 45; the separating force F tan(α_n) / cos(β) in the radial load on the gearbox's shaft (`ratings.shaft_max_radial_load_n`) | absent in all: 20 (DIN 867) |
| `efficiency` | – | Above 0 and at most 1: the mesh's efficiency, driving and driven back | 0.97; bounds 0.95 to 0.98 |
| `stiffness_n_m` | N/m | The mesh and the rack's mounting along the travel | 1e8; bounds 6e7 to 1.5e8 |
| `damping_ratio` | – | Optional, 0 where absent, below 1: the damping ratio ζ of the mass behind the pinion on the mesh's spring k, a damper c = 2ζ √(k m) across that spring alone, as the screw's `axial_damping_ratio` | 0.026; bounds 0.01 to 0.05. [estimate] Franco, Beudaert, Erkorkmaz, J. Manuf. Mater. Process. 4 (2020) 33, Fig. 4b: 2.6 % at 35 Hz, the mode a rack and double-pinion drive's servo sees (carriage rocking and ram bending; none is published for the mesh alone) |
| `backlash_m` | m | At least 0, along the travel | 0 (a preloaded dual pinion) |
| `pinion_inertia_kgm2` | kg m² | The pinion's inertia | 1.89e-4, [estimate] a solid disc of its 0.46 kg |
| `rated_feed_force_n` | N | The pair's permissible feed force; `rack-feed-force` holds the force on the teeth within it over `service_factor` | 9590 |
| `service_factor` | – | Application factor K_A for smooth running | 1.25 |

### `[linear_motor]`

An ironcore linear motor (`transmission::LinearMotor`): the forcer on the carriage, the magnets along the axis; its
force constant, resistance and the rest are the drive's `[motor]` values, read with N for N m and m for rad. Read by the
joint kit's linear motor axis (`linear-motor.toml`) and the mover track (each mover's magnet plate over the coils). A
linear motor by name (`parts.motor`) sets `attraction_force_n` and `pole_pitch_m` where its catalogue row has them.
On the linear motor axis the Beckhoff AL8043-0G's (catalogue); on the mover track [estimate].

| Key | Unit | Meaning | Default |
| --- | --- | --- | --- |
| `attraction_force_n` | N | At least 0: the magnetic attraction between forcer and magnets, a load on the guides (`axis.x.guide_load`, the guide ratings); on the mover track what holds a mover on its rollers against the centrifugal force in a curve | linear motor axis 1350, printed as 1250 to 1350; mover track 300 (200 to 450) |
| `pole_pitch_m` | m | The cogging repeats once per this length (`motor.cogging_order` is replaced by 2π / pitch). For a motor from the catalogue north to north, and `motor.pole_pairs` is then the electrical angle per metre, 2π / pitch | 0.024; mover track 0.012 (bounds 0.01 to 0.025) |
| `guide_friction_coefficient` | – | At least 0: with `effects.joint_friction` the guides' Coulomb friction (and with presliding their breakaway) rises by this times the attraction | 0.005; bounds 0.003 to 0.01 (axis), 0.002 to 0.01 (mover track) |

### `[strain_wave]`

The life of a strain wave gear by Harmonic Drive's method (`transmission::StrainWave`): L10 = Ln (Tr / Tav)³ (nr /
nav), Tav the cubic mean of the output torque weighted with the input speed, nav the mean input speed; `strain-wave-life`
against `ratings.required_life_h`, signal `strain_wave.<id>.damage_rate`. Read by the arms (one gear per joint,
`[strain_wave.<k>]` per joint over it, see [a motor's own tables](#a-motors-own-tables)) and by the rotary table with
`table.gear = "strain-wave"` (as shipped). All [estimate].

| Key | Unit | Meaning | Default |
| --- | --- | --- | --- |
| `rated_torque_nm` | N m | Tr, the rated output torque at the rated input speed | six-axis arm (`arm.toml`, `arm-tool.toml`, `arm5-tool.toml`, `arm7-tool.toml`, the arm on a track) and table 137 (size 32), the arm's `[strain_wave.4]` to `[strain_wave.6]` 34; SCARA 67, its `[strain_wave.2]` 63 and `[strain_wave.4]` 5.4; palletiser 688, its `[strain_wave.4]` 51, catalogue |
| `rated_input_speed_rpm` | r/min | nr, 2000 in the catalogues | 2000 |
| `rated_life_h` | h | Ln: 7000 h for CSF, 10000 h for CSG and SHG; a Harmonic Drive gearbox by name sets it, and `rated_torque_nm`, from the catalogue | arms, SCARAs and table 7000 (CSF), palletiser 10000 (CSG) |

### `[worm]`

A worm gear (`transmission::WormGear`) at the rotary table, read with `table.gear = "worm"` (`table.toml` ships
`"strain-wave"`, so it is not read as shipped); the ratio is the gearbox's. With `effects.gearbox_efficiency` its
efficiency tan γ / tan(γ + ρ′), ρ′ = atan(μ / cos α_n), replaces `gearbox.efficiency`, and tan(γ − ρ′) / tan γ is the
back-driving one; a worm that locks itself (back efficiency not positive) is refused. [estimate] in `table.toml`,
no bounds.

| Key | Unit | Meaning | Default |
| --- | --- | --- | --- |
| `lead_angle_deg` | ° | Lead angle γ, above 0 and below 45 | 8 |
| `friction_coefficient` | – | μ on the flanks, at least 0 | 0.04 |
| `pressure_angle_deg` | ° | Normal pressure angle α_n, at least 0 and below 45 | 20 |
| `motor_axis` | – | Optional: the worm motor's axis (x, y, z fixed to the base, across the table's axis z, any length but 0), the one its rotor's spin is about; absent: x | (1, 0, 0) |

## A machine file's pneumatic cylinders

Each `[[machine.cylinder]]` node names the table of its values by `values` (`[cylinder_z]` in
`machines/pneumatic-axis.toml`); every key is required, and a file with cylinders has the effect switches
`effects.cylinder_friction` (the seals' friction), `effects.cylinder_cushion` (the end-position cushions) and
`effects.cylinder_reaction` (its push on what carries it). A cylinder with
oil is at the end of this section. The model is "Pneumatic cylinder" in [model-reference.md](model-reference.md). Shipped values: a Festo DSBC-32-100 PPV
([catalogue] from `catalog/festo/cylinders_dsbc.csv`), a VUVG-L10 valve whose C and b Festo does not print ([estimate]
from its nominal flow), the rest [estimate] with `[bounds]`.

| Key | Unit | Meaning | pneumatic-axis |
| --- | --- | --- | --- |
| `piston_diameter_m`, `rod_diameter_m` | m | Bore and rod; A1 = π D²/4, A2 = A1 − π d²/4 | 0.032, 0.012 |
| `stroke_m` | m | Stroke, 0 retracted | 0.1 |
| `moved_mass_kg` | kg | Piston, rod and what is fixed to the rod | 0.5 |
| `payload_kg` | kg | On the rod while the gripper holds it (effects.payload) | 0.5 |
| `incline_deg` | deg | Extending direction above the horizontal; −90 extends downwards | −90 |
| `dead_volume_cap_m3`, `dead_volume_rod_m3` | m³ | Each chamber's volume at its own end of the stroke, the tube to the valve included | 8e-6, 8e-6 |
| `supply_pressure_bar` | bar | Supply, gauge | 6 |
| `ambient_pressure_pa`, `ambient_temperature_k` | Pa, K | The atmosphere; the supply and the walls are at this temperature | 101325, 293.15 |
| `heat_transfer_w_k` | W/K | α A between each chamber's air and its wall; 0 adiabatic, large isothermal | 0.3 |
| `seal_leak_c_dm3_s_bar` | l/(s bar) | Leak past the piston seal from the chamber of higher pressure to the other, laminar, ṁ = ρ0 C (p1 − p2); 0 a tight seal | 0 |
| `valve` | – | `"5/2"`, `"5/3"` (closed centre) or `"proportional"` (a 5/3 valve that opens as far as it is told, with the keys below) | "5/2" |
| `valve_c_dm3_s_bar`, `valve_b` | l/(s bar), – | The valve's ISO 6358 sonic conductance and critical pressure ratio (b below 0.95) | 0.87, 0.3 |
| `valve_switch_time_s` | s | From a command to the spool's switch; not used by a proportional valve | 0.007 |
| `tube_c_dm3_s_bar`, `tube_b` | l/(s bar), – | The tube and fittings between valve and cylinder | 1.0, 0.4 |
| `throttle_extend_c_dm3_s_bar`, `throttle_retract_c_dm3_s_bar`, `throttle_b` | l/(s bar), – | Meter-out flow controls: the rod side's (sets the extend speed) and the cap side's (retract) | 0.15, 0.2, 0.3 |
| `cushion_length_m` | m | Length of the end-position cushion at each end; at most half the stroke | 0.017 |
| `cushion_bleed_c_dm3_s_bar`, `cushion_bleed_b` | l/(s bar), – | The cushion's bleed screw | 0.05, 0.3 |
| `stop_stiffness_n_m`, `stop_damping_n_s_m` | N/m, N s/m | The elastic end stops behind the cushions | 1e6, 500 |
| `friction_coulomb_n`, `friction_coulomb_n_bar` | N, N/bar | The seals' sliding friction and its rise with the chambers' mean gauge pressure | 10, 2 |
| `friction_stiction_ratio`, `friction_stribeck_m_s`, `friction_viscous_n_s_m`, `friction_smoothing_m_s` | –, m/s, N s/m, m/s | Breakaway over sliding (at least 1), the Stribeck speed, viscous friction, the smoothing through zero speed | 1.5, 0.01, 20, 0.002 |
| `load_force_n` | N | A process force on the rod against extending | 0 |
| `sensor_band_m`, `sensor_delay_s` | m, s | The end sensors switch this near the end, after this delay | 0.002, 0.005 |
| `start` | – | `"retracted"` or `"extended"`: where it rests at the start, its valve driving it there | "retracted" |
| `rated_cushion_energy_j` | J | The cylinder's maximum impact energy (check `cushion-energy`) | 0.4 |
| `load_factor_limit` | – | Check `load-factor` | 0.7 |
| `compressor_energy_kwh_m3` | kWh/m³ | The compressor's electrical energy per m³ of air (ANR) | 0.12 |

With `valve = "proportional"` the table also has these, and a cylinder that is a tool axis (`tool_axis = true` in its
node) those of its position loop. The model is "Servo pneumatics" in [model-reference.md](model-reference.md); shipped in
`machines/servo-pneumatic-axis.toml`. A Festo MPYE by name (`parts.valve`) brings C, b, bandwidth and hysteresis from the
catalogue and the last two as estimates.

| Key | Unit | Meaning | servo-pneumatic-axis |
| --- | --- | --- | --- |
| `valve_bandwidth_hz` | Hz | Where the spool follows with −3 dB, the data sheet's limit frequency | 95, catalogue |
| `valve_damping_ratio` | – | The spool's damping ratio | 0.7, estimate |
| `valve_hysteresis` | – | Width of the play between command and spool, as a share of the full travel, below 0.5 | 0.004, catalogue |
| `valve_overlap` | – | How far the spool moves off its centre before an edge opens, as a share of the travel, −0.5 to 0.5; negative: an underlap, all four edges a little open at the centre | 0.1, read from the catalogue's curve |
| `control_cycle_s` | s | Cycle of the position loop | 0.0005 |
| `encoder_step_m` | m | Step of the piston's position encoder, 0: none | 1e-5 |
| `loop_frequency_hz` | Hz | How fast the loop closes the position (its pole) | 10 |
| `loop_damping` | – | The damping ratio the loop gives the piston on its air springs | 0.35 |
| `velocity_filter_s` | s | Time constant of the filter behind the speed taken from the encoder | 0.003 |
| `standstill_window_m` | m | Within this of a setpoint at rest the valve stays at its centre, until the piston is twice that away; 0: it always controls | 1e-4 |
| `settle_time_s` | s | How long the setpoint has rested when the rest error counts (`cylinder-accuracy`) | 0.2 |
| `position_tolerance_m`, `following_tolerance_m` | m | Limits of `cylinder-accuracy` and `cylinder-following` | 5e-4, 0.01 |
| `valve_use_limit` | – | Limit of `cylinder-valve`: the largest opening the loop asks for, 1 the valve fully open | 0.9 |
| `sensitivity_limit` | – | Limit of `cylinder-stability`, the peak of the loop's sensitivity over the stroke | 2 |

With `medium = "oil"` (absent: `"air"`) the cylinder is hydraulic. It has the keys of both tables but the flows, cushions, heat
transfer and compressor of the air (`valve_c_dm3_s_bar`, `valve_b`, `valve_switch_time_s`, `tube_*`, `throttle_*`, `cushion_*`,
`rated_cushion_energy_j`, `heat_transfer_w_k`, `seal_leak_c_dm3_s_bar`, `compressor_energy_kwh_m3`), needs
`valve = "proportional"`, and has these. The model is "Hydraulic cylinder" in [model-reference.md](model-reference.md); shipped
in `machines/hydraulic-axis.toml` with a Rexroth CDT3 cylinder, 4WRPEH valve and A10VSO pump and a HYDAC accumulator.

| Key | Unit | Meaning | hydraulic-axis |
| --- | --- | --- | --- |
| `bulk_modulus_pa`, `entrained_air_share` | Pa, – | The liquid's bulk modulus and the share of its volume that is air at ambient pressure (below 0.2) | 1.6e9, 0.005, estimates |
| `gas_exponent` | – | Polytropic exponent of the bubbles and the accumulator's gas, above 1 | 1.4 |
| `valve_flow_l_min`, `valve_flow_drop_bar` | l/min, bar | The valve's nominal flow and its pressure drop per edge | 40, 35, catalogue |
| `valve_rod_share` | – | The rod side's edges against the cap side's: 1, or 0.5 for a 2:1 spool | 0.5, catalogue |
| `valve_laminar_bar` | bar | Below this drop an edge's flow is laminar | 1, estimate |
| `seal_leak_l_min_bar` | l/(min bar) | Laminar leak past the piston seal, 0 a tight one | 0 |
| `supply_pressure_bar` | bar | The pump controller's set pressure, gauge | 100 |
| `pump_flow_l_min`, `pump_band_bar`, `pump_lag_s`, `pump_efficiency` | l/min, bar, s, – | Full flow, the rise over which the controller takes it back, its lag, the overall efficiency | 27, 4, catalogue; 0.05, 0.85, estimates |
| `relief_pressure_bar`, `relief_flow_l_min_bar` | bar, l/(min bar) | Where the relief valve opens (at least the set pressure and the band) and its flow per bar above | 120, 5 |
| `accumulator_volume_m3`, `accumulator_precharge_bar` | m³, bar | The accumulator's gas volume and its precharge, gauge; 0 m³: none | 1e-3, 80 |
| `line_volume_m3` | m³ | Oil in the pressure line | 3.4e-4, estimate |
| `rated_pressure_bar`, `rated_speed_m_s` | bar, m/s | Limits of `cylinder-pressure` and `cylinder-speed` | 160, 1, catalogue |
| `supply_dip_limit`, `suction_limit` | – | Limits of `cylinder-supply` (share of the set pressure) and `cylinder-suction` (share of the ambient pressure) | 0.1, 0.5 |
| `buckling_length_m`, `buckling_limit` | m, – | The rod's free length for Euler's load, and the share of it `cylinder-buckling` allows | 0.5, 0.286 |

A cylinder that is a tool axis has its travel from its stroke and its speed, acceleration and jerk from
`[axis.<id>]`, as every other axis.

`sim.dt_s / sim.substeps` must be small enough for the cylinder's stiffest rate (`error-cylinder-unstable` says which
and how small): a dead volume below about 1 cm³ with these flows, or very stiff stops, ask for more sub-steps.

## `[hard_stop]`

With `effects.hard_stops`: a spring and a damper at both ends of each stroke that act only beyond it.

| Key | In | Unit | Meaning | Source |
| --- | --- | --- | --- | --- |
| `stiffness_n_m` | T E S | N/m | Stiffness of a stop | estimate |
| `damping_n_s_m` | T E S | N s/m | Damping of a stop | estimate |
| `buffer_stroke_m`, `buffer_stiffness_n_m`, `buffer_damping_n_s_m` | none | m, N/m, N s/m | Optional: a shock absorber ahead of each stop, over its own stroke; the stop itself acts beyond it. `parts.buffer` brings it | none |
| `buffer_energy_j`, `buffer_mass_min_kg`, `buffer_mass_max_kg` | none | J, kg, kg | Needed with a buffer: the energy per stroke (`buffer-energy`) and the effective mass it takes (`buffer-mass`) | none |

## `[temperature]`

Applied only with `effects.temperature` on, and not with `effects.thermal_feedback`, which computes what these set by hand. A cold machine has more friction and a stiffer belt.

| Key | In | Unit | Meaning | Source |
| --- | --- | --- | --- | --- |
| `friction_scale` | T E S | factor | On the Coulomb, stiction and viscous levels of the guides | choice |
| `belt_stiffness_scale` | T E S | factor | On `belt.stiffness_ea_n` | choice |

## `[thermal]`

With `effects.part_heating`. Each gearbox and guide is one thermal mass behind a thermal resistance to the air: under a steady loss P its temperature rise settles at resistance × P, with the time constant (see the [model reference](model-reference.md#thermal-model-and-view)). The rated rise is the limit of the checks `gearbox-thermal` and `guide-thermal` (judged only with the effect on), where the 3D view's heat colour reaches red and what the thermal view's share is of. Estimates: no maker of the parts in the configs publishes them. T and S: a size 60 to 70 planetary gearbox (surface about 0.04 m² at 15 W/(m² K) gives 1.7 K/W; 1.5 kg of steel and aluminium, about 800 J/K, gives 20 minutes) and a size 15 ball guide with its rail and the aluminium profile the rail is bolted to: the carriage runs over the whole stroke and spreads its heat along the rail, so about 0.35 m² of profile at 10 W/(m² K) (still air and radiation) with a fin efficiency of about 0.6 gives 0.5 K/W, and about 5 kg of aluminium and steel (5 kJ/K) 40 minutes. The first estimate, the carriage with a piece of rail at 2 K/W, put the guides of two of the three shipped configs above their rated rise (EXCT-30 X guide 101 K, single axis 50 K, against 40 K; default T-gantry 16.8 K). E: the same values; the EXCT has no gearbox (ratio 1: `[gearbox]` is the coupling), so no gearbox warms and its gearbox values are only there for a gearbox put in.

| Key | In | Unit | Meaning | Source | Bounds (T S E) |
| --- | --- | --- | --- | --- | --- |
| `gearbox_resistance_k_w` | T E S | K/W | Thermal resistance of a gearbox to the air | estimate | 0.8 to 3.0 |
| `gearbox_time_constant_s` | T E S | s | Thermal time constant of a gearbox | estimate | 600 to 2400 |
| `gearbox_max_rise_k` | T E S | K | Rated rise of a gearbox: 90 °C on the housing at 40 °C around | derived (typical maker limit) | none: a limit, like `[ratings]` |
| `guide_resistance_k_w` | T E S | K/W | Thermal resistance of a guide (rail and the profile it is bolted to) to the air. 0.5 | estimate | 0.25 to 1.0 |
| `guide_time_constant_s` | T E S | s | Thermal time constant of a guide. 2400 | estimate | 1200 to 4800 |
| `guide_max_rise_k` | T E S | K | Rated rise of a guide: 80 °C at 40 °C around | choice (typical maker limit) | none |

With `effects.part_heating` (or `thermal_feedback`, which warms the parts too) the resistances move the two thermal checks and have bands; the time constants move no verdict unless the feedback is on. Without either effect nothing depends on these values, and their bounds get no runs: `verdicts --bands` and the sensitivity leave them out.

## `[thermal_feedback]`

With `effects.thermal_feedback` (see the [model reference](model-reference.md#temperature-feedback)). The config's friction, efficiency and belt stiffness hold at the reference temperature; the machine stands at the ambient temperature; each gearbox and guide is warmer by its rise (`[thermal]`). Without the effect nothing depends on these values, and their bounds get no runs.

| Key | In | Unit | Meaning | Source | Bounds (T S E) |
| --- | --- | --- | --- | --- | --- |
| `ambient_c` | T E S | °C | Temperature of the air around the machine (not the drive's: see `drive_ambient_c`). 20 | estimate | 10 to 40 |
| `reference_c` | T E S | °C | Temperature at which the config's friction, gearbox efficiency and EA hold. 20, as gearbox makers quote their no-load torque at 20 °C | catalogue convention | none |
| `viscosity_slope_k` | T E S | K | B of the lubricant's viscosity, exp(B (1/T − 1/T_ref)). 4000: a mineral oil ISO VG 68 (68 and 8.7 mm²/s at 40 and 100 °C); VG 32 gives 3470, VG 220 4730 | estimate | 3470 to 4730 |
| `gearbox_viscous_loss_share` | T E S | – | Share of a gearbox's loss (1 − η) that is churning and bearing drag and follows the viscosity; the rest, tooth friction, stays. 0.5. No maker publishes it. In E only for a gearbox put in. Taken as 0 with `effects.gearbox_drag`, whose no-load torque is that share | estimate | 0.25 to 0.75 |
| `seal_viscosity_exponent` | T E S D | – | m of the motor shaft's seal friction (`motor.friction_coulomb_nm`, `friction_breakaway_nm`) over the gearbox's lubricant, (ν / ν_ref)^m at the gearbox's temperature. 0.33 | estimate | 0 to 0.5 |
| `belt_stiffness_coefficient_1_k` | T E S | 1/K | How much of its EA the belt loses per kelvin above the reference: the polyurethane softens, the steel cords (about 2.5e-4 per K) carry the load. 3e-4. The belt is taken at ambient | estimate | 0 to 1e-3 |

## `[axis.x]` and `[axis.z]`

Limits of the motion planner per tool axis. `[axis.z]` exists on the T-gantry only (T E).

| Key | In | Unit | Meaning | Source |
| --- | --- | --- | --- | --- |
| `max_velocity_m_s` | T E S | m/s | Highest planned speed | choice, within the datasheet |
| `max_acceleration_m_s2` | T E S | m/s² | Highest planned acceleration | choice, within the datasheet |
| `max_jerk_m_s3` | T E S | m/s³ | Highest planned jerk | choice |
| `max_velocity_rad_s`, `max_acceleration_rad_s2`, `max_jerk_rad_s3` | machine files | rad/s, rad/s², rad/s³ | The same for a rotary axis of a machine file (one a `rotary` node turns), in place of the m keys | choice, within the datasheet |

E stays below Festo's limits of 5 m/s and 50 m/s², which hold "under ideal conditions".

## `[drive]`

One drive per motor, all with the same settings. The parameter numbers of a SINAMICS S120 servo or S210 that take these settings, converted to their units, are what `sim-cli parameters` lists (tables `catalog/siemens/parameters_s120.csv` and `parameters_s210.csv`; the [user guide](user-guide.md#tune-gains-and-use-input-shaping) says which settings have no parameter and why).

| Key | In | Unit | Meaning | Source | Effect switch |
| --- | --- | --- | --- | --- | --- |
| `current_cycle_s` | T E S | s | Current loop cycle. Must equal `sim.dt_s` | datasheet | always |
| `velocity_cycle_s` | T E S | s | Velocity loop cycle | datasheet | always |
| `position_cycle_s` | T E S | s | Position loop cycle | datasheet | always |
| `current_delay_cycles` | T E S | cycles | Current-loop cycles between computing the voltage and it acting. Whole number, 0 to 1000 | choice | `drive_delay` |
| `velocity_delay_cycles` | T E S | cycles | Velocity-loop cycles between computing the torque setpoint and it acting | choice | `drive_delay` |
| `kv_1_s` | T E S | 1/s | Position gain Kv | choice | always |
| `velocity_kp_nm_s_rad` | T E S | N m s/rad | Velocity loop gain Kp. 0.029 in T, 0.05 in S (tuned with `sim-cli margins --bands` for at least 35° phase and 6 dB gain margin in every bounds run, with friction as configured and off; with friction off T keeps 41.0° and 17.2 dB, S 44.7° and 12.5 dB), 0.45 in E (tuned the same way: at least 44.0° and 10.3 dB, with friction off 38.4° and 9.6 dB). Stated for the rotor, gearbox and masses the config has as numbers; a part by name retunes it from there (see [`[parts]`](#parts)) | choice | always |
| `velocity_tn_s` | T E S | s | Velocity loop integral time Tn | choice | always |
| `velocity_feedforward_factor` | T E S | factor | Weight of the velocity feedforward | choice | `velocity_feedforward` |
| `torque_feedforward_factor` | T E S | factor | Weight of the torque feedforward | choice | `torque_feedforward` |
| `torque_feedforward_model` | T E S D | `"rigid"` or `"inertia"` | What the torque feedforward is. `rigid`: the rigid model's inverse dynamics, inertia, gravity and the speed terms of a kinematics that is not linear, coupled between the motors: what a controller with a dynamic model (SIMOTION, a robot controller) sends. `inertia`: one moment of inertia per motor, the rigid model's at `start.pose` (its own acceleration, the others standing), times the motor's acceleration setpoint: what a drive does with speed/torque precontrol and the load's inertia set (S120 p1498), as most commissionings of a single axis or a gantry leave it; gravity is left to the speed loop's integrator. `rigid` in the shipped configs; a config without the key has it | choice | `torque_feedforward` |
| `friction_feedforward_speed_rad_s`, `friction_feedforward_torque_nm` | T E S D | rad/s, N m | The friction characteristic: torques at rising speeds above 0, linear between the points, from (0, 0) to the first, held beyond the last, with the sign of the speed setpoint. `[10.0]`, `[0.0]` in the shipped configs (none recorded), but the flying saw's `[0.314, 188.5]`, `[0.591, 1.441]`: its guides' and motor's friction through rack and gearbox, by hand | measurement | `friction_feedforward` |
| `friction_feedforward_model` | T E S D | | Which friction `effects.friction_feedforward` adds: `"characteristic"`, the points above; `"machine"`, in their place the friction of the machine's own model along the plan (guides, motor shaft, gearbox drag, joints, idlers, cable chain; see the [model reference](model-reference.md#fine-interpolation-and-precontrol)). A config without the key takes the characteristic | choice | `friction_feedforward` |
| `precontrol_balance_s` | T E S D | s | The position setpoint passes a first-order lag of this time constant before the position loop compares it, so that it arrives with the motor that the speed feedforward moves through the closed speed loop (S120 p2536, the PT1 of the position controller's speed precontrol; its dead time p2535 is not modelled; p1429 is the speed controller's symmetrizing for torque precontrol, not this). Typically the speed loop's equivalent time constant, a few ms, with 100 % speed feedforward. The following error is then the one against the balanced setpoint. 0 (off) in the shipped configs and where a config lacks the key | choice | always |
| `load_encoder_step` | T E S D | m, rad | The step of the load-side scales, in each tool axis's unit; 0 is an ideal scale. 1e-6 in the shipped configs | datasheet | `load_encoder` |
| `current_kp_v_a` | T E S | V/A | Current controller gain. Kp = L / T gives the current loop the time constant T | derived | always |
| `current_tn_s` | T E S | s | Current controller integral time. Tn = L / R | derived | always |
| `bus_voltage_v` | T E S | V | The DC link voltage: the level the rectifier holds the DC link at. The winding gets sqrt(3/2) times it at most, because the model's one winding carries the RMS phase current and its voltage times that current is the power of all three phases. T S E: 540 V, 661 V at the winding. A motor by name sets 540 V or 325 V | datasheet | `voltage_limit`, `dc_link` |
| `overmodulation` | T E S D | – | Bool: the winding's voltage limit is the fundamental of the six-step (square) wave: 2√3/π = 1.103 times the space-vector limit of a three-phase bridge (servo, induction motor), 4/π times the sinusoidal limit of a stepper's H-bridges. The model then carries the fundamental only, without the harmonics' current ripple and loss; the linear fade (field weakening off) moves its speeds to the higher voltage. false in the shipped configs; absent: false | choice | `voltage_limit` |
| `peak_torque_nm` | T E S | N m | Highest torque of motor and drive. E: the 12.5 N m the EXCT-30 allows at the pulley; the motor could give 18 N m | datasheet | `torque_limit`; analysis always |
| `rated_torque_nm` | T E S | N m | What the motor can give continuously. The analysis reports the RMS torque over it (`thermal_utilisation`); the winding's heating rests on `motor.rated_current_a` | datasheet | analysis |
| `rated_speed_rad_s` | T E S | rad/s | Full torque up to this speed. 314 rad/s is 3000 r/min | datasheet | `torque_limit`; analysis always |
| `no_load_speed_rad_s` | T E S | rad/s | The torque-speed curve falls linearly from the rated speed to zero here. E: 469 rad/s | datasheet, or sqrt(3/2) × DC link voltage over the back-EMF constant | `torque_limit`; analysis always |
| `back_emf_constant_v_s_rad` | T E S D | V s/rad | Optional, servo motors: the back-EMF per speed of the model's one winding (√3 times the line-to-line RMS voltage constant a datasheet prints), where it is not the torque constant. Absent or 0: equal to `motor.torque_constant_nm_a`. The shipped 1FK2 and 1FT2 have the derived one, a tenth above the torque constant (which is at 100 K of rise). It forms the back-EMF in the winding equation and the voltage limits; the torque stays with the torque constant, and the difference (k_e − k_t) i ω is booked as its own loss row of the energy budget (`emf.<motor>`). A motor by name sets the catalogue's printed constant. Not read for a stepper or an induction motor | datasheet | `back_emf` |
| `max_speed_rad_s` | T E S D | rad/s | The highest speed the motor may turn at. E: 628.3 rad/s, the 1FK2205-4AF's 6000 r/min [catalogue]; elsewhere [estimate] the no-load speed, where the torque-speed curve ends. A motor by name sets the catalogue's: the S210 table's mechanical limit, the converter's for a 1FK2 or 1FT2 on S120, the lower of the two for a 1FK7 or 1FT7. The time-optimal plan turns each motor up to it along its torque-speed curve; `check_limits` warns of axis limits beyond it; the verdict `motor-speed` judges the peak speed against it. Per motor in `[drive.<id>]` where the file has the key there. Not in `[bounds]`: a limit, not a property to measure | datasheet | time-optimal plan, `check_limits`, `motor-speed` |
| `encoder_counts_per_rev` | T E S | counts | Encoder resolution. 1048576 is 20 bit, 4194304 is 22 bit | datasheet | `encoder_resolution`, `sensor_noise` |
| `velocity_filter_s` | T E S | s | Time constant of the speed filter | choice | `velocity_filter` |
| `torque_filter_s` | T E S | s | Time constant of the torque setpoint filter | choice | `torque_filter` |
| `notch_frequency_hz` | T E S | Hz | Centre of the notch; 0: no notch for this motor (in its `[drive.<id>]`, where the notch is on for another; `sim-cli tune` sets it so) | choice | `notch_filter` |
| `notch_bandwidth_hz` | T E S | Hz | Width of the notch | choice | `notch_filter` |
| `encoder_noise_counts` | T E S | counts | Standard deviation of the noise on the measured position | estimate | `sensor_noise` |
| `current_noise_a` | T E S | A | Standard deviation of the noise on the measured current | estimate | `sensor_noise` |
| `noise_seed` | T E S | – | Seed of the noise and of the fieldbus jitter. A whole number, not negative. Each motor has a stream of its own, and the jitter one more | choice | `sensor_noise`, `fieldbus_jitter` |
| `fault_reaction` | T E S D | – | With `effects.drive_monitoring`: how the drive stops when the drives trip. `"off1"` ramps the speed setpoint down on `off1_ramp_s` (S120 OFF1, p1121), `"off3"` on `off3_ramp_s` (OFF3, p1135), `"sto"` takes the torque off at once (the motor coasts), `"current_limit"` brakes at the torque limit (OFF3 with no ramp). Per motor as `[drive.<id>]`. `"off3"` in all files | choice | `drive_monitoring` |
| `off1_ramp_s` | T E S D | s | OFF1 ramp: the time from the rated speed to standstill; 0 brakes at the torque limit. 1.0 in all files. The drive's p1121 is the time from its maximum speed p1082 (`sim-cli parameters` converts) | choice | `drive_monitoring` |
| `off3_ramp_s` | T E S D | s | OFF3 ramp, the same. 0.1 in all files, a fast stop as commissioned. Also the ramp of a category 1 stop (`sim-cli run --stop-category 1`, `sim-cli stop`), whatever `fault_reaction` is | choice | `drive_monitoring`, stops |
| `ss1_time_s` | T E S D | s | A category 1 stop takes the torque off after this long at the latest, also when a motor still turns, as SS1's timer (p9652). 0.5 in all files. Optional in a config file (no limit). A setting: no `[bounds]` | choice | stops |
| `pulse_off_speed_rad_s` | T E S D | rad/s | Once its ramp is down, the drive takes its pulses off below this speed (p1226). 2.09 (20 r/min); 0.02 m/s on a linear motor | choice | `drive_monitoring` |
| `following_error_window_rad` | T E S D | rad | The drive trips when its following error (at the motor) is beyond this (p2546). 1.0; 0.005 m on a linear motor. A setting, not a physical value: no `[bounds]` | choice | `drive_monitoring` |
| `standstill_window_rad` | T E S D | rad | Once the setpoint has stood still `standstill_time_s`, the drive trips when its following error is beyond this (p2542). 0.1; 0.0005 m on a linear motor | choice | `drive_monitoring` |
| `standstill_time_s` | T E S D | s | How long the setpoint stands still before the standstill window applies (p2543). 1.0 | choice | `drive_monitoring` |
| `blocked_speed_rad_s` | T E S D | rad/s | A motor slower than this while its velocity loop asks for more than the torque limit counts as blocked (F07900, p2175). 12.57 (120 r/min); 0.05 m/s on a linear motor | choice | `drive_monitoring` |
| `blocked_time_s` | T E S D | s | A blocked motor trips after this long (p2177). 3.0 | choice | `drive_monitoring` |
| `torque_band` | T E S D | – | The drive trips when its torque is further from the torque the model expects (its torque feedforward, before its weight) than this share of its peak torque, as a robot controller detects a collision; 0 off. 0 in all files. With `drive.torque_feedforward_model = "inertia"` the feedforward has no gravity, so the expected torque also holds what the rigid model needs to hold the planned pose (its torque at rest there, worked out with the setpoints): a held load is expected and does not trip the band, a lasting extra load does. The expected torque also has the friction: what the machine's own friction model takes of the motor's torque at the machine's state (`motor.<id>.torque_friction`), so the guides' breakaway and presliding, the shaft's Stribeck curve and the gearbox's mesh friction count as they act through a start or a reversal; on a machine that does not report that signal, the friction at the planned speed (the friction feedforward's characteristic where the drive has one, else the machine's steady model) | choice | `drive_monitoring` |
| `motor_temperature_trip_rise_k` | – | K | The rise of the winding's temperature over the surroundings, by its sensor, at which the drive switches off, with `effects.winding_heating`. In no file: without it the drive has no temperature sensor to go by | – | `winding_heating` |
| `braking_module` | T E S D | on/off | The axes brake through one braking resistor for all, as an S120 line-up through its Braking Module: `verdicts` judges the sum of their braking power against `ratings.braking_resistor_continuous_w` (the mean of the sum) and `_peak_w` (the peak of the summed power, step by step), once for the machine. Off in all four files: each axis has a resistor of its own, as an S210, and is judged alone. A drive by name sets it: on for an S120 Motor Module, off for an S210. Optional in a config file (off) | choice | `verdicts` |

## `[limit_switch]`

The limit switches beyond both ends of every axis's travel. The section is optional and in no shipped file. An axis that passes one while it moves outwards trips the drives, whatever `effects.drive_monitoring` is; it can be driven back in. On a machine whose axes do not go linearly with its motors (a delta, a cable robot) the switches sit on the motors' travel.

| Key | Unit | Meaning |
| --- | --- | --- |
| `overtravel_m` | m | How far beyond the travel's ends the switches of the linear axes sit |
| `overtravel_rad` | rad | The same of the rotary ones, and of the motors' travel at the gearbox's output |

## `[[balancer]]`

Optional, with `effects.balancer = true`: counterweights, gas springs and springs that carry part of what an axis holds. The belt
axis, the T-gantry's Z, the joint machines (screw, rack, linear motor, table, SCARA and arms) and machine files take them; a
machine that cannot is refused by `effects.balancer`. The model: [model reference](model-reference.md#weight-balancers).

| Key | Unit | Meaning |
| --- | --- | --- |
| `axis` | | The axis it helps by its id (`z`), on a joint machine the joint's (`2`). |
| `kind` | | `counterweight`, `gas_spring` or `spring`. |
| `mass_kg` | kg | The counterweight's mass. |
| `ratio` | | How far it goes per metre of the axis, 1 where left out; negative where the axis's plus direction is down. |
| `carried_by` | | The axes that carry the counterweight along; on the T-gantry `["x"]`. |
| `force_n` | N | A gas spring's force pushed out (makers' F1, at 20 °C); a spring's preload. |
| `progression` | | A gas spring's force pushed in over its force pushed out (makers' x, 1.2 to 1.5). |
| `stiffness_n_m` | N/m | A spring's rate. |
| `stroke_m` | m | Its travel: a gas spring needs it, a spring is judged by it (`balancer-stroke`). |
| `released_at_m` | m | Where the axis stands with the spring fully out. |
| `temperature_c` | °C | The gas's, 20 where left out: the force goes with the absolute temperature. |
| `friction_n` | N | Of the rope's pulleys or the rod's seal, 0 where left out. |
| `lever_m`, `level_rad` | m, rad | On a turning joint: the counterweight's lever, and the joint's position with the lever level. |
| `lever_m`, `anchor_m`, `dead_centre_rad`, `released_length_m` | m, rad | On a turning joint: a spring between a point `lever_m` from the joint on the arm and one `anchor_m` from it on the frame; the position with both in line; its length fully out. A gas spring pushes, a spring pulls. |

Checks: `balancer-stroke`, `balancer-rope` (the counterweight's acceleration against g: its rope goes slack), and
`brake-holds-alone` (`motor.brake_torque_nm` against the torque at rest without the balancer, worst corner of the strokes).
With the balancer working, and on every other machine, `brake-reserve` judges the brake (`safety.brake_reserve`).

## `[stand]`

Optional, with `effects.base_compliance = true`: the stand under the machine as members, in place of the stiffnesses and masses of
`[base]`. `sim-cli stand` and the app write one.

| Key | Unit | Meaning |
| --- | --- | --- |
| `carries` | | The nodes the machine is bolted to. |
| `machine_centre_m`, `machine_mass_kg`, `machine_inertia_kgm2` | m, kg, kg m² | The machine's own fixed parts: centre of mass, mass, moments of inertia about it. |
| `damping_ratio` | | Of every mode of the machine on its stand; `sim-cli stand` writes 0.02 [estimate]. |
| `joint_stiffness_nm_rad` | N m/rad | How stiff a screwed corner is; left out: perfectly stiff, which real corners are not. |
| `[[stand.node]]` | | `id`, `at_m`, and `fixed` (bolted down), `pinned` (on a foot) or `mass_kg` (something mounted there). |
| `[[stand.member]]` | | `from`, `to`, and `profile` (a catalogue name such as `"8 80x80"`) or `tube_mm = [height, width, wall]` with `material` `"steel"` or `"aluminium"`; `turn_deg` turns it about its length. |

`[[section]]` names what the drawn rods and ropes carry their force over, for the stress the 3D view shows in them; it is no
part of the physics and judges nothing (`[[strength.strut]]` does). `part` is the drawn part's id (`forearm`, `rod`, `upper-link`,
`lower-link`, `cable`, `rope`), with one of `round_mm = [outer, inner]` (inner 0: solid), `tube_mm`, `profile` as above, or
`area_mm2` for a rope's metal or fibres alone.

Checks: `stand-first-mode` against `ratings.stand_min_frequency_hz` and `stand-stress` against `ratings.stand_max_stress_pa`. A
beam by name (`parts.beam`, the same profiles) sets the T-gantry's bending stiffness, section modulus and mass per metre; `beam-deflection` and
`beam-stress` judge it against `ratings.beam_max_deflection_m` and `ratings.beam_max_stress_pa`.

## `[strength]`

Optional: the parts that carry the machine's forces and what they bear. The simulation is not changed by it; every run is judged, and
`sim-cli strength` lists every part. A part names the signals that load it (the header of `sim-cli run MACHINE --time 0.01` has them all), so any force a machine
reports can be put on any part. Every value is the design's own: mark estimates `# [estimate]`. How it is worked out:
[model reference](model-reference.md#strength).

| Key | Unit | Meaning |
| --- | --- | --- |
| `[[strength.strut]]` | | A bar under a force along it: a rod, a post, a cylinder's rod, a screw. |
| `id`, `force` | | Its name; the signal of the force along it, N. |
| `compression` | | The sign of the force that presses it: `"positive"`, `"negative"`, or `"either"` (left out: either). |
| `length_m`, `effective_length_factor` | m, – | Its length and how its ends are held: 1 hinged at both (left out), 0.7 one clamped, 0.5 both clamped, 2 one end free. |
| `round_mm`, `tube_mm`, `profile` | mm | One of them: `[outer, inner]` diameter, `[height, width, wall]`, or a catalogue profile's name; `material` `"steel"` or `"aluminium"` with the first two, or `young_modulus_pa`. A screw: its core diameter. |
| `yield_strength_pa`, `safety_factor` | Pa, – | Of the material; asked for against buckling and yielding. |
| `buckling_curve` | | Steel: `"a0"`, `"a"` (hollow, finished hot), `"b"`, `"c"` (left out: solid, or hollow formed cold), `"d"`; aluminium: `"class-a"` (6000 alloys aged artificially, T5 or T6; left out for a catalogue profile) or `"class-b"` (T4 and 5000 alloys; left out otherwise). |
| `[[strength.weld]]` | | A weld, a hole or a notch judged by its nominal stress: `force` / `area_m2` + `moment` / `modulus_m3` + `stress` (a signal that is a stress), the moment also with the other sign for the other side, and `shear` / `shear_area_m2`. |
| `detail_category_pa`, `shear_category_pa` | Pa | The stress range it bears 2 million times: the detail category of EN 1993-1-9 (tables 8.1 to 8.10) or the FAT class of the IIW. |
| `curve` | | `"en"` (left out), `"iiw"`, or for aluminium `{ aluminium = [m1, m2] }`, the slopes that stand with the detail category in EN 1999-1-3 (63-4,3: m1 = 4.3; a weld's m2 = m1 + 2); not with `shear`. |
| `reversing` | | `true` where the signal is a size whose direction may turn round (a resultant force): every peak then swings to both sides. |
| `max_stress_pa` | Pa | Optional: the highest √(σ² + 3 τ²) allowed at any moment. |
| `[[strength.bolt]]` | | The bolts of a joint, all alike; the highest loaded one is judged. |
| `size`, `grade`, `count` | | `"M8"` (coarse thread, M3 to M30), `"8.8"`, `"10.9"` or `"12.9"`, how many. |
| `axial`, `tension` | | The signal of the force that pulls the joint apart, shared by all bolts, and its sign (`"positive"`, `"negative"`, `"either"`). |
| `moment`, `moment_arm_m` | m | A signal that tilts the joint; the outermost bolt gets moment / arm. For n bolts on a circle of radius R the arm is n R / 2. |
| `transverse`, `joint_friction`, `friction_faces`, `slip_safety_factor` | – | A signal of the force across the bolts, carried by friction: the coefficient of the faces, how many rub (1), the safety asked for. |
| `thread_friction`, `tightening_factor` | – | Friction in the thread; highest over lowest preload of the way of tightening: with a torque wrench 1.4 to 2.0, the higher the less the friction is known (VDI 2230, as Bossard prints it). |
| `load_factor`, `settling_loss_n` | –, N | The share of the working load the bolt takes, and the preload lost as the faces bed in. |
| `max_preload_n` | N | Optional: tightened to less than 90 % of the proof stress. |
| `strength.fatigue_safety_factor` | – | γ_Mf of EN 1993-1-9:2005, table 3.1 (recommended 1.0 to 1.35; national annexes set their own); needed where a detail category is given. |
| `strength.stand_detail_category_pa` | Pa | Optional: the detail category (EN 1993-1-9) of the ends of the stand's steel members. |
| `strength.stand_aluminium_category_pa`, `strength.stand_aluminium_slopes` | Pa, – | The same for its aluminium members, every catalogue profile among them: the category of EN 1999-1-3 and its slopes `[m1, m2]`. Once one is given, every material in the stand needs its own. |

Fatigue is judged over `ratings.required_life_h`. With a `[stand]`, `ratings.stand_min_buckling_factor` is the least factor on the loads
before the stand buckles or a member gives way sideways (left out: 1, the limit itself).

Checks, each a share of what the part bears: `strut-buckling`, `strut-tension`, `weld-static`, `weld-fatigue`, `bolt-stress`,
`bolt-opening`, `bolt-slip`, `bolt-fatigue`, `stand-buckling`, `stand-lateral-buckling`, `stand-fatigue`. `verdicts` gives the worst part
of each.

```toml
[strength]
fatigue_safety_factor = 1.35 # [estimate]

[[strength.strut]]
id = "rod"
force = "rod.1.force"        # a signal of your machine
length_m = 0.8
round_mm = [14.0, 10.0]
young_modulus_pa = 70e9      # [estimate]
yield_strength_pa = 250e6    # [estimate]
safety_factor = 3.0
```

## `[payload.product]`

Optional: what the payload is, so that a run tells whether it tips, slips or peels off its cup.

| Key | Unit | Meaning |
| --- | --- | --- |
| `base_m` | m | Its base: `[width, depth]`, or one number, a round one's diameter. |
| `centre_height_m` | m | Its centre of mass above the base. |
| `support` | | `"stands"` (on a tray, a table, a mover) or `"suction"` (under a cup). |
| `friction_coefficient` | | Between product and support, for one that stands. |

Checks: `product-tip` and `product-slip`, times `ratings.product_safety_factor`; under a cup `gripper-hold` takes the tilting
moment at `gripper.lever_m` too.

## `[payload.liquid]`

Optional: the payload is an open vessel of liquid (see [Liquids](model-reference.md#liquids)).

| Key | Unit | Meaning |
| --- | --- | --- |
| `shape` | – | `"cylinder"` with `radius_m`, or `"box"` with `size_m = [x, y]`, m |
| `fill_m`, `freeboard_m` | m | How deep it is filled, and how far the rim is above that |
| `density_kg_m3` | kg/m^3 | Of the liquid. Its mass has to fit into `mass.payload_kg`, which is what the motors carry: a payload lighter than its liquid, one of 0 kg too, is refused |
| `damping` | 1 | The damping ratio of every mode, from 0 to below 1. An estimate belongs into `[bounds]`: water in a bare cup hardly damps, 0.005 to 0.02 [estimate] |
| `shape_moves` | true/false | The input shaper takes the liquid's frequency too, of the kind `profile.shaper_type`, on the axes x and y; also with `effects.input_shaping` off. The moves take up to a period longer. False where left out |

Check: `liquid-spill`. The liquid swings against the machine that carries it, as long as `effects.payload` is on; with it off only the wave is worked out.

## `[space]`

Optional: the room the machine has to fit into, a box with sides along x, y and z, by `centre_m` and `size_m` (m). Judged by
`fits-space` over the whole cycle, on the machine's drawn parts. Less than 1 mm beyond a wall counts as touching it [estimate].

## `[contact]` and `[force_control]`

Optional: a workpiece the tool pushes on, and the control of the force (see [Pressing and fixed stops](model-reference.md#pressing-and-fixed-stops)).

| Key | Unit | Meaning |
| --- | --- | --- |
| `contact.axis`, `contact.direction` | –, 1 or -1 | The axis in m it stands on, and which way the tool moves into it |
| `contact.position_m` | m | Where its face is on that axis |
| `contact.stiffness_n_per_m`, `contact.damping_ns_per_m` | N/m, N s/m | How it pushes back. An estimate belongs into `[bounds]`: the control's margin is judged at the high end |
| `contact.curve` | m, N | In place of the stiffness: points `[travel, force]`, rising, from (0, 0) on, joined by lines. It pushes back along the same curve: no permanent deformation |
| `force_control.source` | – | `"sensor"`, or `"current"`: from the motors' torque less the weight's, so with the friction's error |
| `force_control.gain_m_per_ns` | m/(N s) | K_f: the speed per newton the force is short |
| `force_control.sensor_delay_s`, `force_control.sensor_noise_n` | s, N | With a sensor: how late it reads, and the standard deviation of its noise |
| `force_control.tolerance_n` | N | How near the force has to come for the hold to begin, and to be at its end (`press-force`) |

Checks: `press-force`, `press-travel`, and with their ratings `press-overshoot` and `press-margin`.

## `[ratings]`

What the parts allow. `sim-cli verdicts` judges a cycle against these. **A rating that is left out is not judged.** With `effects.dc_link` the capacitance, the braking threshold, the resistor's peak power, the trip level and the discharge time constant are required, because the simulated DC link is built from them (with `effects.regenerative_supply` also the line module's maximum power and efficiency), and the threshold has to lie between `drive.bus_voltage_v` and `dc_link_overvoltage_v`. `verdicts` refuses a threshold at or below `drive.bus_voltage_v` with the effect off as well: it would leave the capacitors a negative room.

| Key | In | Unit | Meaning | Judged by | Source in the shipped configs |
| --- | --- | --- | --- | --- | --- |
| `belt_max_tension_n` | T E S | N | Allowable belt tension. E: 2140 N. Festo publishes no allowable belt tension for the EXCT. It states the 5 mm pitch, the steel cords, the 30 mm width and the stretch of the belt: 0.045 % at 300 N, which is 667 kN per unit strain. Megadyne's Megalinear handbook lists for 5 mm pitch steel-cord polyurethane belts, at 4 mm/m stretch: T5 840 N at 25 mm and 1060 N at 32 mm (about 250 kN per unit strain at 30 mm), AT5 1805 N at 25 mm and 2275 N at 32 mm (about 535 kN). Festo's belt is somewhat stiffer than AT5 with standard steel cords and far stiffer than T5, so the limit is the AT5 figure between the two widths: 2140 N at 30 mm. The figures were read from the handbook itself (average values for open-ended belts, a quarter of the breaking strength); that Festo's belt has cords of that class is concluded from the stretch, not stated by Festo. The teeth give way before the cords do: that is judged by `pulley_max_torque_nm`. | `belt-tension` | catalogue (T S: 1805 N, AT5-25), estimate (E) |
| `belt_min_tension_n` | T E S | N | Lowest tension allowed. Below it the teeth can jump | `belt-least-tension` | choice (0) |
| `settling_tolerance_m` | T E S | m | How far the tool's place (its axes in m) may be from its target in the second half of a dwell | `settling` | choice |
| `max_stopping_distance_m` | none | m | How far the tool may travel after a stop at the worst moment of the cycle or path (`sim-cli stop`: the farthest it gets from where it was at the trigger, over the axes in m). Fails too where a stop has not ended within its horizon (see the model reference). Any config may add it | `stopping-distance` (in `sim-cli stop`, not in `verdicts`) | – |
| `max_stopping_angle_rad` | none | rad | As `max_stopping_distance_m` on a machine without an axis in m (the tool distance is then in rad). Any config may add it | `stopping-distance` (in `sim-cli stop`) | – |
| `brake_max_work_j` | none | J | The work a holding brake may take by slipping in one emergency stop, from its data sheet (permissible friction or switching work; `ratings.<motor>.brake_max_work_j` for one motor's own). No table in `catalog/` prints it, so without the key the work is given and not judged. Any config may add it | `brake-work` (in `sim-cli stop`, not in `verdicts`) | – |
| `max_positioning_error_m` / `max_positioning_error_rad` | none | m / rad | The largest positioning accuracy A of the axes in m (`sim-cli accuracy`); on a machine without an axis in m the axes in rad against the `_rad` key. 0 or absent: not judged. Any config may add it | `positioning-accuracy` | – |
| `max_repeatability_m` / `max_repeatability_rad` | none | m / rad | The largest repeatability R, chosen as the positioning limit above | `positioning-repeatability` | – |
| `settling_tolerance_rad` | arms, table, D4, cable-spatial | rad | How far the tool's turn (its axes in rad: an arm's joints or orientation, the SCARA's and the D4's c, the table) may be from its target then, apart from the place: metres and radians are not added. Any config may add it | `settling-angle` | arm 3 mrad in joints, 5 mrad in tool space; SCARA 1 mrad (2 in tool space); table 0.2 mrad; palletiser and D4 5 mrad; cable-spatial 2 mrad; estimates |
| `tracking_tolerance_m`, `tracking_tolerance_rad` | none | m, rad | How far the tool may be from where its setpoint is at the same moment while it moves (lagging along the path counts), its place and its turn each on its own. Any config may add them; without, the tracking is reported, not judged | `tracking`, `tracking-angle` | none shipped: a limit is the process's |
| `gripper_safety_factor` | any | 1 | With a vacuum gripper in `[gripper]`: the cup's hold A p_hold is divided by this before the most the held part asks is judged against it. Any config may add it; without it the hold is not judged | `gripper-hold` | none shipped; vacuum makers ask 2 for vertical lifts and 4 for sideways moves, estimate |
| `pulley_max_torque_nm` | E | N m | Allowable torque at the pulley. Also caps the peak torque of a motor by name, and the time-optimal plan keeps `profile.torque_reserve` of it at the gearbox output | `pulley-torque` | datasheet (Festo: 12.5 N m) |
| `gearbox_rated_torque_nm` | T S | N m | Gearbox rated (continuous) torque at the output. A gearbox by name sets it | `gearbox-continuous` | catalogue (T S: Siemens NRB080, ratio 5, 110 N m; the D2, D3, H4 and parallel SCARA 259 N m, the hexapod on cranks 277 N m: WITTENSTEIN SP+ 100 MF's T2N) |
| `gearbox_max_torque_nm` | T S | N m | Gearbox maximum torque at the output. A gearbox by name sets it. The time-optimal plan keeps `profile.torque_reserve` of it at the output (where the machine reports `gearbox.<motor>.output_torque`) | `gearbox-peak` | catalogue (T S: NRB080, ratio 5, 176 N m; SP+ 100 MF: T2B 347 N m) |
| `gearbox_max_input_speed_rpm` | T S | r/min | Highest speed at the gearbox input. Set by a gearbox by name from the Apex, Harmonic Drive, Neugart and WITTENSTEIN files; not in the Siemens files | `gearbox-input-speed` | catalogue (T S: 7000 r/min, the NRB080's n1max,G for motor frame 04, section 7.1 of the planetary gearbox configuration manual 01/2023) |
| `gearbox_rated_input_speed_rpm` | none; the deltas D2, D3 and H4 (`planar-delta.toml` too) and the rotary hexapod | r/min | The gearbox's thermal input speed n1N: the mean input speed it may run at the rated torque (WITTENSTEIN "permitted average input speed n1N at T2N and 20 °C", Neugart's n1N / n1D, Apex's "nominal input speed", Harmonic Drive's "limit for average input speed"; Siemens' n1av,G for the NRB/NRK is not in the catalogue's files). Judged against the cycle's heat-equivalent input speed (mean \|n1\|^(5/3), dwells included)^(3/5), the steady speed at which the gear's drag, M0 ∝ n^(2/3) (Palmgren; see the gearbox drag in the model reference), makes the same heat (since 14 December 2026; before, the time mean of \|n1\|). It is never below the time mean WITTENSTEIN ("incl. pause time"), Harmonic Drive and Siemens average, so it judges more strictly than they do; Apex leaves its pauses out, and its mean can lie on either side (the single axis's reference cycle: Apex 1909.9, this 1919.6, the time mean 1736.2 r/min). It weighs the drag alone, not the loss that grows with the torque, and no ambient: the makers rate n1N at T2N and 20 °C (WITTENSTEIN), Neugart at S1; a warmer place is not charged, and below T2N the gearbox may run faster, which this does not credit. A gearbox by name sets it where its row prints it, whether or not the config had the key; otherwise the old gearbox's value stays (`gearbox-ratings-kept`). Any config may add it | `gearbox-thermal-speed` | catalogue (SP+ 100 MF two stages: 3100 r/min at 20, 3500 r/min at 50) |
| `shaft_max_radial_load_n` | T E S | N | Radial load the belt may put on a pulley shaft; in a machine file and on the arm on a track also what a rack's pinion may put on the gearbox's output shaft (`rack.<motor>.radial_load`; the track's 1600 N, its NRB080's). Set by a gearbox by name from the Apex, Neugart and WITTENSTEIN files (`max_radial_force_n`); not in the Siemens or Harmonic Drive files; not published by Festo. Judged against the pass's peak radial load, so a maximum force belongs here | `gearbox-radial-load` | catalogue (T S: 1600 N, the NRB080's FR,max, Table 7-14 of the configuration manual 01/2023), estimate (E) |
| `guide_max_load_n` | T E S | N | Highest load on a guide (on the arm on a track: its four blocks' set, C0 over 2 of four HGH20CA, 73360 N, catalogue). The time-optimal plan keeps the guides' loads in the rigid model within it where the machine gives them (T-gantry, single axis) | `guide-load` | catalogue (T S), estimate (E) |
| `guide_carriages` | | – | Optional: the carriages of the guide set, a whole number of at least 1, which the catalogue's guide search (`search --axes`) sizes the set with. Absent = 4 (two rails with two carriages each); a value that is not a whole number of at least 1 is refused when the config is loaded | – (the search) | absent |
| `guide_rail_length_m` | | m | Optional: the rails' length, which the catalogue's guide search takes the installed weight from. Absent = the stroke plus two carriage lengths | – (the search's cost) | absent |
| `guide_moment_x_nm`, `guide_moment_y_nm`, `guide_moment_z_nm` | L | N m | Optional: the guide's highest moments about the column, the tangential and the outward axis (Festo's Mx, My, Mz); an absent one leaves that moment out of the equivalent load, and with an offset of the rods' joints the verdicts say so | `guide-load`, `guide-life` | catalogue: 36, 97, 97, Festo's data sheet of the EGC-80-TB-KF (556814), My and Mz 97 to 228 by the slide, the lower ends |
| `guide_dynamic_load_rating_n` | T E S | N | Dynamic load rating C of the life estimate L10 = (C / P)³ · 50 km, on rollers (C / P)^(10/3) · 100 km (`guide_rollers`) (on the arm on a track: four HGH20CA, 108400 N, catalogue) | `guide_life_km` of `analyze`; in hours `guide-life` | catalogue (T S), estimate (E) |
| `guide_rollers` | all | – | Optional, false: the guides run on rollers. Their life is (C / P)^(10/3) · 100 km (ISO 14728-1), C the rating for 100 km as the catalogues give it for rollers; with balls (C / P)³ · 50 km. The mean load takes the same exponent. A guide set by name is on balls and sets it to false | `guide-life` | choice |
| `required_life_h` | T E S | h | The life bearings, gearbox, gearing and guide are to last. 20000 h in all three, the life Siemens rates its planetary gearboxes' planet bearings for | `pulley-bearing-life`, `gearbox-life`, `gearbox-gearing-life`, `motor-bearing-life`, `guide-life` (each passes at or above it) | choice |
| `bearing_reliability_percent` | T E S | % | Reliability of the two bearing lives: the life factor a1 of ISO 281 turns their L10 (90 %) into the life this share of bearings reaches (0.64 at 95 %, 0.25 at 99 %). 90 to 99.95; 90 in all three, which leaves the lives as they were | `pulley-bearing-life`, `gearbox-life` | choice |
| `pulley_bearing_load_rating_n` | T E S | N | Dynamic load rating C of the bearing that takes the belt's pull on a pulley shaft, for the rating life (C / P)³ · 10⁶ / (60 n) h. T S: 3670 N, the output bearing of their Siemens NRB080 (650 N for 30000 h at 100 r/min, Table 7-14 of the planetary gearbox configuration manual 01/2023; the NRB060 would allow 340 N, the NRB120 1500 N). E: 9500 N for two deep-groove ball bearings of about 5.85 kN that share the pull (a pair lasts as one bearing of 1.62 C) | `pulley-bearing-life` | catalogue (T S); estimate (E), bounds 8000 to 12000 N |
| `bearing_lubricant_viscosity_mm2_s` | T E S | mm²/s | Kinematic viscosity ν of the pulley shaft bearing's lubricant at operating temperature, for a_ISO of ISO 281:2007 (L_nm = a1 · a_ISO · L10): κ = ν / ν1, ν1 = 45000 · n^−0.83 · D_pw^−0.5 below 1000 r/min, 4500 · n^−0.5 · D_pw^−0.5 above. 60: a grease of ISO VG 100 base oil at about 50 °C. This and the next three go together: with none of them a_ISO is 1, with some but not all `verdicts` refuses the config by the missing key | `pulley-bearing-life` | estimate, bounds 30 to 120 |
| `bearing_contamination_factor` | T E S | – | Contamination factor e_C of ISO 281:2007, Table 13 (mean diameter below 100 mm): 1 extreme cleanliness; 0.8 to 0.6 high (bearings sealed and greased for life); 0.6 to 0.5 normal; 0.5 to 0.3 slight; 0.3 to 0.1 typical; 0.1 to 0 severe; 0 very severe contamination. 0 to 1, others refused. 0.7 | `pulley-bearing-life` | estimate, bounds 0.6 to 0.8 |
| `pulley_bearing_fatigue_limit_n` | T E S | N | Fatigue load limit C_u of the pulley shaft bearing. Where the maker gives none, ISO 281's approximation for ball bearings below 100 mm, C_u = C0 / 22. T S: 83.4 N from the NRB080's C (C0 = 0.5 C = 1835 N). E: 259 N for the pair of 6002 (C0 2.85 kN each) | `pulley-bearing-life` | estimate, bounds 64 to 103 (T S), 200 to 320 (E) |
| `pulley_bearing_mean_diameter_mm` | T E S | mm | Mean diameter D_pw of the pulley shaft bearing, (bore + outer) / 2, for ν1. T S: 31 mm (20 × 42); E: 23.5 mm (15 × 32) | `pulley-bearing-life` | estimate, bounds 26 to 37 (T S), 20 to 28 (E) |
| `motor_bearing_load_rating_n` | in none | N | Dynamic load rating C of the motor's own bearings, where the belt's pulley sits on the motor shaft and `gearbox.ratio` is 1: their rating life (C / P)³ · 10⁶ / (60 n) · a1 with the pulley shaft's radial load. Siemens gives no C for the 1FK2, only the radial force allowed for 25000 h at a speed: C = F · (25000 · 60 · n / 10⁶)^(1/3), the 1FK2205's 13104 N from 1000 N at 1500 r/min, 20 mm from the shoulder (`catalog/siemens/motor_bearings_1fk2.csv`). No shipped config has it: their belts pull on a gearbox output or Festo's drive head. A config file may add it (like `pulley_max_torque_nm`) | `motor-bearing-life` | estimate from the catalogue |
| `gearbox_gearing_wohler_exponent` | T E S | – | Exponent k of the gearing's Wöhler line through Siemens' figures, `gearbox_max_torque_nm` (M2max) for at most 30000 output revolutions and no damage at or below `gearbox_rated_torque_nm` (M2N): a torque M between allows 30000 · (M2max / M)^k output revolutions, and Palmgren–Miner sums the damage over the cycle. 8.7: the tooth root's S-N slope of case-hardened gears in ISO 6336-3, ln(3000) / ln(2.5). No figure where the cycle stays at or below M2N. In E not used: no gearbox | `gearbox-gearing-life` | estimate, bounds 6.6 to 10 |
| `gearbox_reference_speed_rpm` | T E S | r/min | Output speed at which a planetary gearbox's planet bearings last 20000 h at the rated torque, for Siemens' life formula. T S: 353 r/min, the NRB080 with ratio 5 (Table 7-15). A gearbox by name sets it where its row has n2B (Siemens' SP100), with `gearbox_life_reference_torque_nm`; else it stays. In E not used: no gearbox and no `gearbox_rated_torque_nm` | `gearbox-life` | catalogue |
| `gearbox_life_reference_torque_nm` | in none | N m | The torque M2N the maker states `gearbox_reference_speed_rpm` at, from the same sheet, for the planet bearings' life only; without it the life takes `gearbox_rated_torque_nm`. A motor's own n2B (`[ratings.<id>]`) takes its own value or the rated torque its own view has before a gearbox named for it alone replaces that, never the shared `gearbox_life_reference_torque_nm`. Set in the D2, the D3, their conveyor configs, the H4, the parallel SCARA, `delta-d3.toml` and `planar-delta.toml`: 347 N m, Siemens' rated torque of the SP100-05-20 (Table 6-61) with its n2B 59 r/min (Table 6-74), while `gearbox_rated_torque_nm` is WITTENSTEIN's T2N, 259 N m; A gearbox by name sets it with n2B where its row has n2B; where not, it is set to the config's rated torque before the gearbox's replaces it, so the config's pair stays one sheet's | `gearbox-life` | catalogue |
| `belt_tooth_load_rpm`, `belt_tooth_load_n_cm` | T E S | r/min, N/cm | Two arrays of the same length, speeds rising: the specific tooth load the belt's teeth allow per cm of width and tooth in mesh, at the pulley's speed; interpolated, held beyond the ends. Megadyne's table for open-ended AT5 (MEGALINEAR handbook 02.2026, page 52). Not in the parameter panel (arrays) | `belt-tooth-load` | catalogue |
| `belt_width_mm` | T E S | mm | Belt width. E: 30 mm (Festo); T S: 25 mm | `belt-tooth-load` | catalogue |
| `belt_service_factor` | T E S | – | Factor on the effective pull at the pulley. 1.4, Megadyne's factor for low shock loads (Table 4 of the handbook) | `belt-tooth-load` | choice |
| `belt_teeth_in_mesh` | T E S | – | Teeth in mesh on a driven pulley; at most 12 count, as the handbook says. 10 in all three (half of the EXCT-30's 20-tooth pulley). With `effects.belt_tooth_jump` also z_m of the climb-out law (see `belt.tooth_jump_factor`). Not used with `effects.belt_wrap`, which counts them from the wrap | `belt-tooth-load` | estimate, bounds 6 to 12 (T S), 7 to 12 (E) |
| `drive_rated_current_a` | T E S | A | Rated output current of the drive, against which the RMS motor current of the cycle is judged. A drive by name sets it. E: 5 A, its converter 6SL3210-5HE11-5UF0; T S: 1.2 A, the S210 converter 6SL3210-5HE10-4UF0 | `drive-current` | catalogue |
| `drive_max_current_a` | T E S | A | Maximum output current of the drive, against which the peak motor current is judged; with `effects.drive_current_limit` also the limit of the simulated current and, through the torque constant, of the time-optimal plan's torque. E: 19 A; T S: 4.2 A | `drive-peak-current` | catalogue |
| `drive_base_load_current_a` | T E S D | A | With `effects.drive_overload`: the current the drive falls back to once its thermal image trips, below `drive_rated_current_a`. A drive by name sets it: an S120 Motor Module's from the catalogue; 0.85 of an S210 converter's rated current, which Siemens does not publish (the share of the S120 Motor Modules up to 30 A). 0.85 of the rated current in the shipped configs | `drive-overload` | catalogue (S120 by name); estimate, bounds 0.8 to 0.9 of the rated current |
| `drive_ambient_c` | none | °C | Temperature of the air around the drive (the cabinet's air inlet; not `ambient_c`, which is the machine's and feeds the motor's, gearbox's and belt's thermal models). Rated conditions where the key is absent: 40 °C. A drive by name (S210 converter, S120 Motor Module) derates its rated and base load current by the factor of the vendor's table for the conditions: S210 by altitude and ambient together (operating instructions Table 12-9: 40 to 50 °C; an altitude takes the row "up to" the next table altitude, the ambient is linear between the columns), S120 booksize 2.67 % per K above 40 °C up to 55 °C. Refused, naming the key: below 0 °C, above 50 °C (S210) or 55 °C (S120), and above 45 °C at 16 kHz (S120). Any config file may add it; `--set` reaches it only where the file has it. A drive of another maker named by part has no derating data and is refused when a condition is set; a config that names no drive part (in `[parts]` or a motor's `[parts.<id>]`) has a hand-entered drive, which the keys cannot derate: `sim-cli` refuses the condition there (`error-drive-derating-none`, naming the key), except in `search`, whose candidates bring their drives; `sim-app` and the Python module do not check it yet. The factors multiply (S120: altitude, ambient, pulse frequency); Siemens does not say how they combine, so this is the simulator's assumption on the safe side. Siemens does not say whether the maximum current is derated either: `drive_max_current_a` is left as printed (an open point), so `drive-peak-current` is not derated. The search lists `drive-derating` under `estimated` when a factor other than 1 was applied | `drive-current`, `drive-overload` | catalogue (`derating_s210.csv`, `derating_s120.csv`) |
| `drive_altitude_m` | none | m | Installation altitude of the drive above sea level; rated conditions where absent: 1000 m. S210: the table of altitude against ambient temperature; S120: 10 % per 1000 m above 1000 m (Siemens' alternative of 5 K lower ambient per 1000 m is not implemented; the C/D-type manual also prints 3.5 K per 500 m, which disagrees). Refused above 4000 m. Same notes as `drive_ambient_c` | `drive-current`, `drive-overload` | catalogue |
| `drive_pulse_frequency_hz` | none | Hz | Pulse frequency of the drive; rated where absent: 4000 Hz (S120 booksize) or 8000 Hz (S210). The S210's is fixed: any other value is refused. S120: 100 % up to 4 kHz, then by the module group's curve (3 to 132 A and Double: 60/40/30 % at 8/12/16 kHz; 200 A: a line to 40 % at 12 kHz, 30 % at 16 kHz); refused above 16 kHz or not above 0. Same notes as `drive_ambient_c` | `drive-current`, `drive-overload` | catalogue |
| `drive_overload_time_constant_s` | T E S D | s | With `effects.drive_overload`: time constant of the drive's thermal image. 10 s | `drive-overload` | estimate, bounds 2 to 60 |
| `drive_max_current_time_s` | T E S D | s | With `effects.drive_overload`: how long the drive gives its maximum current from the rated load; sets the image's trip level r² − (r² − 1) exp(−t / τ), r = max over rated current. 0.25 s | `drive-overload` | estimate, bounds 0.1 to 1 |
| `drive_chip_share` | T E S D | share | With `effects.drive_overload`: the chips' share of the power unit's rise, the fast node of the two-node image; 0 for one node. 0.3 | `drive-overload` | estimate, bounds 0 to 0.5 |
| `drive_chip_time_constant_s` | T E S D | s | With `effects.drive_overload`: time constant of the chips' node. 1 s | `drive-overload` | estimate, bounds 0.1 to 5 |
| `belt_span_resonance_band` | T E S | share | With `effects.belt_span_vibration`: how close a span's first sideways mode may come to an excitation of the drive at steady speed, as a share of the mode. 0.1: belt makers ask to keep the two apart without a figure; 10 % is the separation usually kept from a resonance | `belt-span-resonance` (passes at or above it) | choice |
| `dc_link_capacitance_uf` | T E S | µF | DC link capacitance of one drive. Siemens gives none for the S210's converters: 185 µF per kW of rated power, from our own measurement on a converter of 0.75 kW (139 µF, 113 to 164), so T S: 74 µF (0.4 kW), E: 278 µF (1.5 kW) | `dc-link-energy` | estimate, bounds half to double: another size need not follow the measured one's share per kW |
| `braking_threshold_v` | T E S | V | DC link voltage at which the chopper switches the braking resistor in. 770 V in all three. A motor by name scales it with the DC link voltage | `dc-link-energy` | estimate, bounds 750 to 790 V |
| `braking_resistor_continuous_w` | T E S | W | Continuous power of the braking resistor. A drive by name sets it (S210) | `braking-resistor-continuous` | catalogue (the converter's internal resistor: T S 50 W, E 100 W) |
| `braking_resistor_peak_w` | T E S | W | Peak power of the braking resistor. The simulated resistor never takes more. A drive by name sets it (S210) | `braking-resistor-peak` | catalogue (T S 1.2 kW, E 5.7 kW) |
| `braking_resistor_time_constant_s` | T E S D | s | With `effects.braking_resistor_heating`: the resistor's thermal time constant. 60 s; Siemens gives duty cycles (`braking_s120.csv`), not this | none (signal) | estimate, bounds 20 to 300 |
| `braking_resistor_rated_rise_k` | T E S D | K | With `effects.braking_resistor_heating`: the resistor's rise at its continuous power. 200 K | none (signal) | estimate, bounds 100 to 300 |
| `dc_link_overvoltage_v` | T E S | V | DC link voltage at which the drive trips. 820 V in all three. A motor by name scales it with the DC link voltage; an S210 converter by name sets its trip level (410 V on 1 AC, 820 V on 3 AC), an S120 Motor Module the Active Line Modules' 820 V (`dc_link_trip_s120.csv`, booksize equipment manual) | `dc-link-overvoltage` (only with `effects.dc_link`) | catalogue |
| `dc_link_undervoltage_v` | – | V | With `effects.dc_link`: DC link voltage below which the drive takes its pulses off (`monitor-undervoltage`), the others stop by `drive.fault_reaction`. In no file: without it the drives run on whatever is left. Siemens S210 330 V on 400 V, S120 Motor Modules 380 V | none (trip) | – |
| `dc_link_discharge_time_constant_s` | T E S | s | With `effects.dc_link`: time constant R C with which a disabled drive's DC link discharges through its bleeder and the drive's own consumption, down to the bus level the rectifier holds. 130 s in all three: Siemens asks to wait 5 minutes after switching off for the DC link to discharge, taken as 600 V falling to 60 V, 300 s / ln 10. Required with `effects.dc_link`. No cycle uses it, so its bounds get no runs | none | estimate, bounds 30 to 300 s |
| `line_module_rated_power_w` | T E S | W | With `effects.regenerative_supply`: rated power of the line module. 16 kW, the smallest S120 Active Line Module 6SL3130-7TE21-6AA4 in [`line_modules_s120.csv`](../catalog/siemens/line_modules_s120.csv) | `line-module-continuous`: the mean power through it, drawn and fed back | catalogue |
| `line_module_max_power_w` | T E S | W | With `effects.regenerative_supply`: the most it feeds back; the simulated line module never feeds back more. 35 kW, the same module's maximum power. Required with the effect | `line-module-peak`: the highest power through it either way | catalogue |
| `drive_power_loss_w` | any | W | What the drive's electronics turn to heat at its rated current, as its maker prints it; set by a catalogue drive. In the energy from the supply and the cabinet's heat, whatever the current. Left out or 0: `cabinet.drive_loss_idle_w` + `cabinet.drive_loss_w_per_a` · I_RMS | `supply-power` | Siemens' tables |
| `max_mean_power_w` | any | W | Optional. The most mean power the machine may draw from the supply over the cycle | `supply-power` | the task (`max_power_w` of a task file) |
| `press_max_overshoot` | any | share | Optional. How far the pressing force may go over its setpoint | `press-overshoot` | – |
| `press_min_phase_margin_deg` | any | deg | Optional. The least phase margin of the force control on the stiffest workpiece its `[bounds]` allow; 45 is usual | `press-margin` | – |
| `line_module_efficiency` | T E S | fraction | With `effects.dc_link`: the line module's (or an S210's rectifier's) efficiency both ways: of what it draws from the line that share arrives in the DC link, of what it feeds back (`effects.regenerative_supply`) that share arrives in the mains; the rest is its loss (budget row `line_module`). Above 0, at most 1. 0.98 from the catalogue's 0.28 kW loss at 16 kW; at the small powers of these machines a guess. Required with `dc_link` since 14 November 2026; its bounds get runs only with it | none | estimate, bounds 0.95 to 0.99 |
| `housing_max_rise_k` | T E S | K | Optional. The housing's highest rise that the utilisation chart (`charts-housing`) holds its rise against, with `effects.motor_thermal_nodes`. Absent: the winding's rated rise `motor.rated_temperature_rise_k`, as before | none | |

When a catalogue motor of another supply goes into a config, the threshold and the trip level keep their ratio to the DC link voltage; the capacitance stays, and the resistor's powers come with a drive by name. See the [user guide](user-guide.md#check-a-real-catalogue-machine).

## `[accuracy]`

Read by the positioning accuracy test (`sim-cli accuracy`, `sim_components::accuracy`) with `effects.thermal_growth` or
`effects.lead_error` on, and ignored with both off; with `effects.load_encoder` on only the `scale_*` keys are read, by
`effects.scale_error`. In no shipped config; any config
may add it (`analysis::RATINGS_BEYOND_DEFAULT`). Without the table no axis grows or has a lead error. The test and its
verdicts (`ratings.max_positioning_error_m`, `max_repeatability_m` and their `_rad` keys) are in the
[user guide](user-guide.md#how-accurate-and-repeatable-is-an-axis).

| Key | Unit | Meaning | Default |
| --- | --- | --- | --- |
| `screw_expansion_per_k` | 1/K | Linear expansion of a ball screw, taken by the entries with `drive = "screw"` | absent: 11.5e-6, hardened bearing steel (EN 1.3505 / 100Cr6; makers give 11 to 12e-6) |
| `belt_expansion_per_k` | 1/K | Linear expansion of a toothed belt along its length, taken by the entries with `drive = "belt"` | absent: 11.5e-6, [estimate] that of its steel cords; no belt maker gives one (a glass fibre cord about 5e-6, an aramid one about −2e-6) |
| `scale_error_m`, `scale_error_length_m` | m | The linear encoder's accuracy grade ±a and the length it holds over (1 m at HEIDENHAIN); over a longer travel it grows with it | absent; needed with `scale_error` |
| `scale_interpolation_error_m` | m | The encoder's error within a signal period, ±, on top | absent; needed with `scale_error` |
| `axes` | – | A list of tables, one per tool axis that grows or has a lead error; another key in an entry is refused (`accuracy.axes.<key>`) | absent: none |
| `axes[].axis` | – | Required: the id of a tool axis (`"x"`, `"z"`, ...) | – |
| `axes[].drive` | – | `"screw"` or `"belt"`: which expansion it takes | absent: `"screw"` |
| `axes[].fixed_end` | axis unit | Where the axis does not grow from (a screw's fixed bearing, a belt axis's home) | absent: 0 |
| `axes[].rise_k` | K | A temperature rise of the screw or belt the config gives, added to the heated part's | absent: 0 |
| `axes[].heated_part` | – | The id of one of the machine's heated parts (`effects.part_heating`; the gearbox and guide ids of the [thermal view](model-reference.md#thermal-model-and-view)), whose rise is added during the test; without part heating its rise stays 0 | absent: none |
| `axes[].lead_error` | axis unit | Rows `[position, error]`, positions rising: the error is linear between rows and that of the nearest row beyond them | absent: none |

The real position is the one the motor encoder holds plus expansion × (`rise_k` + the heated part's rise) × (x −
`fixed_end`) plus the table's error at x (`thermal_growth` adds the first term, `lead_error` the second).

## `[profile]`

| Key | In | Unit | Meaning | Source | Effect switch |
| --- | --- | --- | --- | --- | --- |
| `cycle_s` | T E S | s | Cycle of the profile generator. Can be changed while a motion is under way | choice | always |
| `fieldbus_delay_cycles` | T E S | cycles | Whole profile cycles between the controller computing the motor setpoints and the drives using them. 0 to 1000 | datasheet, measurement | `fieldbus_delay` |
| `fieldbus_jitter_cycles` | T E S | cycles | The most whole profile cycles a frame can take beyond the delay; each frame takes 0 to this many, evenly. 0 to 1000; 1 in all three files | measurement | `fieldbus_jitter` |
| `setpoint_interval_s` | T E S | s | Setpoints from the PLC are interpolated over this interval. A whole multiple of `cycle_s` | choice | always (OPC UA) |
| `blend_time_s` | T E S | s | How long before the end of a cycle segment the next one may start | choice | `corner_blending` |
| `shaper_frequency_hz` | T E S | Hz | Resonance the input shaper is set to | measurement, or the machine's own figure | `input_shaping` |
| `shaper_damping` | T E S | fraction | Damping ratio of that resonance. From 0 to below 1 | choice, measurement | `input_shaping` |
| `shaper2_frequency_hz` | T E S | Hz | A second resonance: a second ZVD shaper at this frequency is convolved with the first, so that both are suppressed; each move then takes both periods longer. Not negative; 0 for none (T S). E: 17.5 Hz, the peak of the tool's response, so that the worst corner of the bounds passes `settling` (0.095 mm against 0.115 mm with the 25 Hz shaper alone). With `effects.shaper_follows_pose` it follows the machine's second mode instead, where the machine reports one | measurement (`sim-cli sweep`), or the machine's own figure | `input_shaping` |
| `shaper2_damping` | T E S | fraction | Damping ratio of the second resonance. From 0 to below 1 | choice, measurement | `input_shaping`, with `shaper2_frequency_hz` above 0 |
| `shaper_type` | all | – | The shaper of the first and second resonance: `"zv"`, `"zvd"`, `"zvdd"`, `"ei"` (extra-insensitive) or `"ei2"` (two-hump EI); `"zvd"` in every file (as before 14 November 2026). Their weights and what each leaves at ±20 % are in the [model reference](model-reference.md#input-shaper) | choice | `input_shaping` |
| `shaper_ei_tolerance` | all | fraction | The vibration the EI shapers allow, V: EI leaves V at its frequency, the two-hump EI humps of V either side. Above 0, below 1; 0.05 in every file | choice | `input_shaping`, with `ei` or `ei2` |
| `shaper_axes` | all | – | The axes (ids) the first and the second shaper act on; `[]` (in every file) for all | choice | `input_shaping` |
| `shaper_modes` | all | – | Further resonances, each a shaper convolved with the others on its axes: `[{ frequency_hz = 40.0, damping = 0.02, type = "ei", axes = ["z"] }]`, `type` (else `shaper_type`) and `axes` (else all) may be left out. Frequencies above 0, dampings from 0 to below 1. They keep their frequency with `shaper_follows_pose`. `[]` in every file | measurement (`sim-cli modes`, `sweep`) | `input_shaping` |
| `shape` | all | – | The shape of moves (`MoveTo`, cycle segments, the conveyor's are S-curves): `"s-curve"` (seven segments), `"sin2"` (Bestehorn's sin², a = (π/2) v / T_ramp), `"poly345"` or `"poly4567"` (VDI 2143, no cruise). A `[[cycle.segment]]` may name its own. `"s-curve"` in every file | choice | always |
| `deceleration_ratio` | all | fraction | Braking within this share of the axes' acceleration limits; the S-curve and sin² then brake on a ramp of their own, a polynomial law keeps the lower limit. Above 0, at most 1; 1 in every file | choice, measurement (a drive that brakes into a small DC link) | always |
| `vertical_axis` | all | – | The axis that lifts against gravity, by id (`"z"`), with `-` before it where up is its minus direction (`"-z"`); `""` (in every file) for none | the machine | always |
| `up_acceleration_ratio` | all | fraction | The share of the vertical axis's acceleration limit it has for an acceleration upwards (the motor lifts the weight as well); downwards the full limit. Above 0, at most 1; 1 in every file | estimate: (F / m − g) / (F / m + g) of the axis's force and moved mass | always, with `vertical_axis` |
| `trajectory_spline` | all | – | The curve `Command::Trajectory` runs through its poses (an imported trajectory, a planned path, a segment's via points): `"c2"` (in every file), the cubic spline whose acceleration is continuous at every pose, or `"hermite"`, the cubic with the slopes of the neighbours as before 14 November 2026, whose acceleration steps at each pose | choice | always |
| `torque_reserve` | T E S | fraction | Share of the torque-speed curve a time-optimal path may use, and of the torque of the drive's maximum current (`ratings.drive_max_current_a`, with `effects.drive_current_limit` or without since 15 November 2026), of the gearbox's and pulley's torque rating at the output (`ratings.gearbox_max_torque_nm`, `pulley_max_torque_nm`) and of a machine part's force rating (a screw's axial force, a rack's feed force). Beside it the plan takes each motor's friction at the speed it turns off its room: the shaft's (`motor.friction_coulomb_nm`, `friction_viscous_nm_s_rad` with `effects.motor_friction`), the gearbox's drag (`gearbox.no_load_torque_nm` with `effects.gearbox_drag`), on machine files the guides' (`[friction_*]` with `effects.guide_friction`) and on the joint machines the joints' (`joint.friction_*`, `slide.friction_*` with `effects.joint_friction`). The plan also keeps the gearbox's input speed, the braking resistor's peak power and a screw's speed rating, less at least 1 % of each speed rating, more for a velocity loop that follows less closely and for an elastic drive train (see the model reference). Above 0, at most 1 | choice | `--time-optimal` |
| `tension_reserve` | T E S | fraction | Share of the room between the belt tension that holds the tool and `ratings.belt_max_tension_n` / `belt_min_tension_n` (each less `tension_margin_n`) that a time-optimal path may use in the plan's rigid model. 0.5 in all three files: a change of acceleration quick against the belt's period makes a lightly damped belt overshoot by up to the change itself, so the full model swings up to twice the rigid model's dynamic tension (0.8 let the default T-gantry pass a 330 N rating by 1.4 N at 100 m/s³ and go slack at 1000 m/s³). Above 0, at most 1. Without a tension rating the belt is no limit of the plan | choice (E: estimate) | `--time-optimal` |
| `tension_margin_n` | T E S D | N | Taken off both belt tension ratings before `tension_reserve`, for the guide friction the belt pulls, which the loss-free rigid model leaves out: the X guide's coulomb friction plus its viscous friction at the axis' top speed (T 15 + 20 · 0.8 = 31 N, E 20 + 20 · 2.5 = 70 N, S 15 + 20 · 1.0 = 35 N; D 0, no belt). At least 0. A path whose holding tension alone is beyond a rating less the margin is refused | choice | `--time-optimal` |
| `time_optimal_margin` | all | – | 1.0. The share of every limit the time-optimal plan may use, on top of the reserves: it multiplies `torque_reserve`, `tension_reserve`'s room, the speed ratings (motor, gearbox input, screw) and the braking resistor's peak power; 0.9 plans at 90 % of them. Above 0 and at most 1. Left out (an older machine file): 1 | choice | `--time-optimal` |
| `time_optimal_cycle_limits` | all | – | true. A time-optimal cycle (`cycle_timing`) or path (`--time-optimal`) keeps the limits judged over the whole cycle as well: motor-thermal, motor-s1, drive-current, gearbox-continuous, the gearboxes' lives and thermal speed, the lives of strain wave gears, guides, screws and pulley bearings, with `effects.part_heating` the gearboxes' and guides' rises, and the braking resistor's mean power. Where one would fail, the motors get less torque or speed until it passes; where none can pass (the load alone is too much for a motor) it is refused (`error-cycle-limits`). A path counts as run again and again with 0.3 s of rest. A cycle with a cam or a conveyor is not judged so. false: only the limits at each point of the path; the cycle may then overheat a motor. Left out (an older machine file): true | choice | `--time-optimal` |
| `min_clearance_m` | T E S D | m | The least clearance the machine keeps from every obstacle of `obstacles` (surface to surface, between the obstacle and the parts that can hit one): the check `collision` judges the run's least clearance against it, and a time-optimal path that comes nearer is refused (`error-path-collision`). The same clearance between the machine's own parts that are not joined, where `min_own_clearance_m` is not given. Also, for `sim-cli optimise` and the app's optimiser: how far the tool has to stay beyond the farther of pick and place (along the last axis, the side the lift goes to) while it traverses between them. The optimiser lowers each lift, traverse and lower of the cycle to this, and rounds its corners through a via point only where the planned path keeps it (less the path tolerance). Not negative. T 0.3 and E 0.17: the lifts as configured (no obstacle is known); S 0 (no lift); D 0.025, its 25 mm lift | choice, or the height of an obstacle | `optimise` |
| `min_own_clearance_m` | T E D | m | Optional. The least clearance between the machine's own parts that are not joined at a guide, hinge or bearing: the check `self-collision` judges the run's least against it, and a time-optimal path that brings two parts nearer is refused (`error-path-self-collision`). A contact fails whatever the value. Not given: `min_clearance_m` counts, as before 26 December 2026; a machine file that has a lift's height there needs this key, or its designed gaps (some 10 mm between a carriage and a beam) fail. Not negative. T, E and D 0: only a contact fails | choice | `verdicts` |
| `path_tolerance_m` | T E S | m | How far a planned path may leave the lines, arcs and splines of its file, so that transition curves can take it from a line into an arc at speed, and a spline's end can be eased to the curvature of the line or arc it meets. The deviation is L² / (24 r) for curves of length L at an arc of radius r, 0.01728 dk l² for a spline eased over l against a step dk of the curvature, and is reported. Not negative; 0 (in all three files) plans the path as given | choice | `--path`, and the app's Path |
| `corner_tolerance_m` | T E S D | m | How far a planned path may leave a corner between two lines (the direction turns by more than 1 mrad) to round it instead of stopping there, as a CNC's G642 or a robot's zone: a curve from d before the corner to d after it that leaves and arrives in the lines' directions with no curvature at either end (no step in any axis's acceleration), d such that the curve is nowhere further than this from the two lines (d = 16/3 of it at a right angle, where the curve's tightest radius is sqrt(2) d / 3 = 2.51 times it), at most half of either line. Applies to paths (`--path`, the app, OPC UA) and to cycle segments with via points. A corner next to an arc or a spline is rounded too, by a quintic from d back along the piece before to d on along the one after that keeps both pieces' directions and curvatures there (G2), d found so that its deviation is the tolerance (for a right angle next to a wide arc again about 16/3 of it). A turn of nearly half a circle and a corner on more than six axes stay stops. Each corner takes the d up to that one that is the quickest, or stays a stop where that is quicker (at a low jerk limit), so a larger tolerance does not make a path slower (but for up to 1 % where a smaller one happens to fit better, and on paths of more than 100 pieces). A chain of short lines, as a CAM writes a curve, is laid as one smooth curve within the tolerance. At least 0; 0 in every shipped file: corners are stopped at | choice | none |
| `feed_override` | all | – | 1.0. The factor on the programmed feed of the moves of a program (`--path`, the app's Path, `Sim::plan_program`): G1, G2 and G3 at F, a RAPID move's speed, a KRL LIN or CIRC's `$VEL.CP`. G0 rapids, `vmax`, PTP and robot CSV have no feed and are not scaled; the axes' limits still cap every move, so a factor above 1 never takes a move past them. Above 0 and at most 2: this simulator's limit (Sinumerik's and LinuxCNC's override switches go to 200 %), not a vendor figure. 1 plans exactly as without it. A planning value: read when the config is loaded, not changed by OPC UA while the simulation runs. No shipped file has it: a config adds it, or `--set profile.feed_override=0.5` sets it, and without it the factor is 1. A program's G64 P and G61 set the corner tolerance (`corner_tolerance_m`) from their block on, see the [user guide](user-guide.md#programs-g-code-and-robot-programs) | choice | `--path` |
| `cycle_timing` | T E S D | text | How the cycle's segments are timed: `"axis_limits"` (the S-curves within `[axis.*]`, and a segment with via points by `path::plan`), or `"time_optimal"` (each segment rest to rest as fast as the motors allow, `path::plan_time_optimal`: the motors' torque-speed curves within `torque_reserve`, the gearbox's and pulley's ratings, the belt's tensions, the guides' load rating and the jerk limits, the straight way as a line and a segment with via points along its path). With `"time_optimal"` the config is refused (`profile.cycle_timing`) where a segment's straight way cannot be planned so from the segment before, and corner blending (`profile.blend_time_s`) does not apply. `analyze`, `verdicts`, `search` and `optimise` then judge the cycle at the motors' limits. `"axis_limits"` in every shipped file | choice | none |

## `[bounds]`

Low and high bound of the values that are estimates. The table mirrors the config: where the config has `[friction_x] coulomb_n = 15.0`, `[bounds]` has `friction_x.coulomb_n = [10.0, 20.0]`, in the unit of the value. Used by `sim-cli verdicts --bands`, by `sim-cli sensitivity` and by the app's sensitivity ranking.

- A bound on a key the config does not have is refused.
- A bound has to be two numbers with low ≤ high.
- A test holds every bound around its value (`the_bounds_of_every_config_bracket_their_values`).
- Arrays are not shown in the parameter panel, so bounds cannot be edited in the app.
- A bound follows a part named in `[parts]` (or by `--motor`, `--supply`, `--drive`, ...): where the part puts its own value in place of the config's, the bound is scaled by the same factor, the part's value over the config's (a bound of a value that was 0 stays as written). So a band written for the config's own motor and drive keeps its width relative to the value around the named part's: EXCT-30's braking threshold has bounds of 750 to 790 V around its 770 V on a 540 V bus; a 230 V motor and drive by name scale the threshold and the bounds with the bus. Before, the bounds stayed absolute and `verdicts --bands` aborted there (`out of range: ratings.braking_threshold_v`), and the DC link capacitance and base load current bands stayed those of the config's drive.

Every `[estimate]` of a shipped config has bounds, and every catalogue or derived value with bounds lies within them
(the test `every_estimate_has_bounds_around_it`). A list cannot have bounds, so no list is an estimate: it is chosen or
derived. A setting, a limit somebody chose, a dimension of the design and a zero that means "none" are `[chosen]`, not
estimates: nobody can measure them wrong. A range says how far a machine built like the config may lie from it. It is
the same for all values of a class unless the comment beside the value gives a better reason:

| Class | Range | Why so wide |
| --- | --- | --- |
| Friction (guide, shaft, joint, rope, bristles, breakaway) | ÷ 2 to × 2 | Grease, temperature and running-in change the same bearing's drag two to three times; a cold machine has 1.5 times the friction |
| Damping (coefficients) and buffers' damping | ÷ 2 to × 2 | Nobody prints it; measured machines of one kind scatter by this |
| Modal damping ratios | 0.01 to 0.05 (a beam 0.003 to 0.03, a screw 0.02 to 0.06) | Welded and bolted steel frames; a bare beam has less |
| Contact, buffer, joint and frame stiffness | ÷ 2 to × 2; the foundation ÷ 2.5 to × 2.5 | Bolted joints and the floor take most of the give, and no drawing has them |
| Stiffness of a gearbox a maker prints | −20 % to +20 % | Harmonic Drive calls its values reference values and the least about 80 % of them; a planetary gear's printed value is taken the same way |
| Damping of a gearbox | × 0.4 to × 2 | As damping; the low end is a gear that runs dry |
| Masses of parts not drawn yet | ÷ 1.5 to × 1.5 | The same part in aluminium or steel, with or without its screws and cables |
| Moments of inertia, except those derived from a shape | ÷ 2 to × 2 | Mass times radius squared: both are guessed |
| Winding resistance out of Siemens' braking table | −9 % to +17 % | The scatter of the derivation (`catalog/siemens/winding_derived.meta.toml`) |
| Holding brake a maker does not print | −20 % to +40 % | The tolerance Mayr prints for its brakes (`catalog/mayr/holding_brakes.csv`) |
| Efficiency | half to twice the loss | The loss is the measured quantity, not the efficiency |
| Thermal resistance and time constants | ÷ 2 to × 2 | Mounting surface and moving air |
| DC link capacitance | ÷ 2 to × 2 | One measured converter, scaled by the rated power: 139 µF at 0.75 kW, 185 µF/kW |
| Load a part may carry, no maker's figure | ÷ 1.5 to × 1.5 | A bearing or screw one size smaller or larger |
| Cogging per turn | 24 to 72 | 12 or 9 slots at 8 poles: their least common multiple |
| Motor data of no maker | −20 % to +25 % | The next smaller and larger motor of a series |
| Encoder noise | ÷ 4 to × 4 | No drive maker prints it |

Several values together are worse than each alone: `sim-cli margins --corners` and `sim-cli verdicts --bands` try them.
A bound on a value whose effect is off costs no run where `PATH_EFFECTS` (`analysis/bands.rs`) knows the effect.

## `[start]`

| Key | In | Unit | Meaning |
| --- | --- | --- | --- |
| `pose` | T E S | m | Tool pose the simulation starts at, at rest: one position per axis. T: `[0.1, 0.35]`, E: `[0.1, 0.2]`, S: `[0.1]`. A path, a trajectory and a replayed trace have to start here |

## Delta picker D3

The D3's config ([`machine-delta-d3/default.toml`](../crates/machine-delta-d3/default.toml)) has the tables every machine has as T and S have them: `[sim]`, `[parts]`, `[motor]`, `[gearbox]`, `[thermal]` (gearbox values only), `[thermal_feedback]`, `[drive]`, `[ratings]` (without the belt, pulley and guide ratings), `[profile]`, `[bounds]`, `[start]`, `[[cycle.segment]]`, and the effects of the drives and the controller. It has no belt, guide, pulley, frame, idler, cable chain, process force or `[temperature]`. Its own keys:

`[effects]`

| Key | Meaning | Default |
| --- | --- | --- |
| `joint_elasticity` | The gearboxes twist (stiffness, damping, backlash): motor and arm are two bodies per joint. Off: the rigid reference model (the switch that `belt_stretch` is on the belt machines) | true |
| `forearm_inertia` | Each forearm pair a rigid rod with its mass and rotational inertia (m/6 at each end, 2m/3 at its middle: exact for a slender rod), and the rods' spin about their own axes as the pair's plane turns (`mass.forearm_rod_spin_inertia_kgm2`; one switch, as it is the rest of the same rigid body's inertia). Off: the lumped model, `mass.forearm_elbow_share` at the elbow, the rest at the platform | true |
| `link_elasticity` | The upper arms bend (`[upper_arm]`): in the plane they turn in, the elbow turns against the arm's root on a spring and damper; out of it, the elbow moves along its axis on the tube's lateral spring and damper. The platform rings after a move. The stiffnesses are estimates | false |
| `arm_tube_inertia` | With `link_elasticity`: the arm tube's own share of the bending modes, in a cantilever's static deflection shape, the mode consistent with the springs (its tube as much of `mass.upper_arm_kg` as `upper_arm_inertia_kgm2` allows a uniform tube, the rest a hub on the axis: 33/140 of its mass, 33/140 m L_a² of its inertia and 3/8 m L_a of its first moment move from the root to the elbow, the cross term 11/40 m L_a² θ' δ' of its kinetic energy joins the root to the elbow; 33/140 of its mass moves with the elbow out of the plane), and the elbow block's twist as the arm bends out of its plane (`mass.elbow_twist_inertia_kgm2` and the forearms' share at the rods' ends, times (1.5 / L_a)²) | false |
| `joint_friction` | Friction in the arms' joints at the base, `[joint]` | true |
| `hard_stops` | The stops at the ends of the arms' angle range, `[joint]` | true |
| `gravity`, `payload`, `motor_friction`, `gearbox_backlash`, `gearbox_efficiency`, `torque_ripple`, `holding_brake` | As on the other machines | true |

`[geometry]` (all estimates, bounded)

| Key | Unit | Meaning | Value |
| --- | --- | --- | --- |
| `base_radius_m` | m | Centre of the base to a shoulder axis, R | 0.2 |
| `platform_radius_m` | m | Centre of the platform to a forearm pair's centre, r. The equations use e = R − r | 0.05 |
| `upper_arm_m` | m | Upper arm, shoulder axis to elbow, L_a | 0.4 |
| `forearm_m` | m | Forearm, elbow to platform (the parallelogram's centre line), L_b. Longer than the upper arm | 0.95 |
| `forearm_spacing_m` | m | Distance of the two rods of a pair; for the 3D view only | 0.1 |

`[workspace]`

| Key | Unit | Meaning | Value, source |
| --- | --- | --- | --- |
| `radius_m` | m | Radius of the working cylinder; also the x and y axis ranges ±radius | 0.6, catalogue (Autonox: Ø1200) |
| `top_z_m` | m | Height of its top, negative below the shoulder plane; the upper end of the z axis range | −0.675, estimate (the bottom sphere's centre on the shoulder plane) |
| `height_edge_m` | m | Its height at the edge | 0.2, catalogue |
| `height_centre_m` | m | Its height at the centre, at least the edge's: the bottom is a sphere through both; the lower end of the z axis range is top less this | 0.386, catalogue (Autonox: approx. 386, sphere R1060.74) |
| `max_condition_number` | – | A target whose Jacobian has a higher condition number is refused (`error-delta-singularity`) | 10, estimate |

`[mass]` (all estimates but the payload, bounded)

| Key | Unit | Meaning | Value |
| --- | --- | --- | --- |
| `upper_arm_kg` | kg | An upper arm without the elbow block: its carbon tube (50 x 2 mm, 0.187 kg) and the hub that clamps it on the gearbox (0.344 kg) | 0.531 |
| `upper_arm_cg_m` | m | Its centre of mass from the shoulder axis | 0.0704 |
| `upper_arm_inertia_kgm2` | kg m² | Its inertia about the shoulder axis (the tube's m L²/3 and the hub's m r²/2) | 0.0103 |
| `elbow_kg` | kg | The elbow block with its ball studs, at the arm's end | 0.3 |
| `forearm_pair_kg` | kg | A pair of forearm rods with their ball cups | 0.5 |
| `forearm_elbow_share` | share | The share of a pair's mass counted at the elbow, the rest at the platform (0 to 1), with `effects.forearm_inertia` off. 2/3 matches the rod's inertia about its end (Codourey, Olsson) | 0.6667 |
| `forearm_rod_spin_inertia_kgm2` | kg m² | Each rod's inertia about its own axis, with `effects.forearm_inertia`. A carbon tube 20 × 1.5 mm of 0.15 kg: m (r_o² + r_i²) / 2 = 1.29e-5; bounds 0.6e-5 to 2.6e-5 | 1.3e-5, estimate |
| `elbow_twist_inertia_kgm2` | kg m² | With `effects.arm_tube_inertia`: the elbow block's inertia about the arm's normal through it. An aluminium block of 0.3 kg, 0.1 m across: m w² / 12 = 2.5e-4; bounds 1.2e-4 to 5e-4 | 2.5e-4, estimate |
| `platform_kg` | kg | The platform with its flange | 1.2 |
| `payload_kg` | kg | Payload, with `effects.payload` | 3.0, catalogue (Autonox rated payload) |

`[upper_arm]` (with `effects.link_elasticity`; estimates, bounded)

| Key | Unit | Meaning | Value |
| --- | --- | --- | --- |
| `bending_stiffness_nm_rad` | N m/rad | The arm's bending as a turn of the elbow about the shoulder: 3 E I / L_a (a cantilever's tip deflection F L³ / (3 E I) over L_a). A carbon tube 50 × 2 mm, E 100 GPa: 65250; bounds 40000 to 100000 | 65000 |
| `bending_damping_nm_s_rad` | N m s/rad | Its damping, about 2 % of critical at the platform's sideways mode; bounds 2 to 10 | 5.0 |
| `lateral_stiffness_n_m` | N/m | The arm's bending out of the plane it turns in, as a move of the elbow along its axis: 3 E I / L_a³ (the same round tube): 407800; bounds 250000 to 620000 | 400000 |
| `lateral_damping_n_s_m` | N s/m | Its damping, about 2 % of critical with the elbow's share of mass (0.47 kg with the rods); bounds 6 to 30 | 15.0 |

`[joint]` (read by the rotary joint component; estimates)

| Key | Unit | Meaning | Value |
| --- | --- | --- | --- |
| `friction_coulomb_nm` | N m | Coulomb friction of an arm's joint, at the arm, with `effects.joint_friction` | 0.3 |
| `friction_viscous_nm_s_rad` | N m s/rad | Viscous friction of the joint | 0.05 |
| `friction_smoothing_rad_s` | rad/s | The Coulomb step is smoothed with tanh over this speed | 0.01 |
| `min_angle_deg`, `max_angle_deg` | ° | The stops: arm angle, 0 horizontal and positive down. A target that asks an arm beyond them is refused (`error-delta-joint-stop`); with `effects.hard_stops` a spring and damper act beyond them | −55, 95 |
| `stop_stiffness_nm_rad`, `stop_damping_nm_s_rad` | N m/rad, N m s/rad | The stops' spring and damper | 2e4, 20 |

`[axis.x]`, `[axis.y]`, `[axis.z]`: the tool's speed, acceleration and jerk limits along x, y and z, as for the other machines' axes: 3 m/s, 50 m/s², 2500 m/s³ (estimates; Autonox publishes none).

`[ratings]`: one more rating, judged on any machine that reports the signal `kinematics.condition`:

| Key | Unit | Meaning | Judged by | Value |
| --- | --- | --- | --- | --- |
| `max_condition_number` | – | The highest condition number of the Jacobian the cycle may reach | `singularity` | 5, estimate (a design rule; the working range has up to 3.6) |

D's values of the shared tables: motor 1FK2105-4AF at 400 V (catalogue: rotor 2.6 kg cm² with its brake, 1.07527 N m/A, 15 N m peak, 4.6 N m rated at 3000 r/min, 18 A and 4.35 A, 37 min; winding R and L derived from the catalogue), gearbox WITTENSTEIN SP+ 100 MF, two stages (catalogue: ratio 20, 94 %, 106570 N m/rad, 0.70 kg cm² at the input; backlash 2.25 arcmin, estimate, bounds 1.5 to 3), converter 6SL3210-5HE11-5UF0 (5 A, 19 A), DC link capacitance and chopper threshold estimates as the EXCT-30's, the converter's internal braking resistor (100 W, 5.7 kW) and trip level (820 V) from `braking_s210.csv`, `settling_tolerance_m` 0.5 mm (an estimate of the positioning accuracy of the class, Festo EXPT ±0.5 mm; the cycle settles at 0.17 mm; with the 9 arcmin of the NRB080-05-20 it had until 14 November 2026 it settles at 0.60 mm and fails), `gearbox_reference_speed_rpm` 59 (catalogue), `gearbox_gearing_wohler_exponent` 8.7 (estimate, bounds 6.6 to 10), the velocity loop 0.22 N m s/rad, 0.03 s with 0.1 ms filters (tuned with `sim-cli margins delta-d3 --bands`). Its cycle is the Adept cycle 25/305/25 mm with stops at the corners and 35 ms gripper dwells, one pass = one place and one pick; `profile.min_clearance_m` is its 25 mm lift, `start.pose` above the place position (near the edge of the range one arm carries little of the weight and its velocity loop cannot be measured), `mass.forearm_elbow_share` bounded 0.5 to 0.667. The suite's loss-free configs (`suite_configs`) set `workspace.top_z_m` to −0.85, see the [model reference](model-reference.md#delta-picker-d3).

## Delta picker D2

The D2's config ([`machine-delta-d2/default.toml`](../crates/machine-delta-d2/default.toml)) has the D3's tables and keys, with these differences. The tool pose, `start.pose` and the cycle's targets are (x, z); there is no `[axis.y]`.

| Key | Unit | Meaning | Value, source |
| --- | --- | --- | --- |
| `geometry.base_radius_m`, `platform_radius_m`, `upper_arm_m`, `forearm_m` | m | As on the D3, in the x-z plane: the shoulder axes at x = ±R | 0.15, 0.05, 0.4, 0.7, estimates (the whole range reachable with condition numbers up to 1.56) |
| `geometry.forearm_spacing_m` | m | The rods of a pair apart along y; for the 3D view only | 0.1 |
| `workspace.half_width_m` | m | Half the width of the working range; also the x axis range ±half width. In place of the D3's `radius_m` | 0.4, catalogue (Codian: 800 mm) |
| `workspace.top_z_m` | m | Height of its top below the shoulder axes; the upper end of the z axis range | −0.4, choice |
| `workspace.height_edge_m`, `height_centre_m` | m | Its height at the edges and at the centre; the bottom is an arc through both | 0.25 choice, 0.477 catalogue (Codian: 477 mm) |
| `mass.upper_arm_kg`, `upper_arm_cg_m`, `upper_arm_inertia_kgm2`, `elbow_kg`, `forearm_pair_kg`, `forearm_elbow_share`, `platform_kg` | | As on the D3, the tube 60 x 2.5 mm (the share only with `effects.forearm_inertia` off) | 0.922, 0.0607, 0.0159, 0.4, 0.6, 0.6667, 1.0, estimates |
| `mass.payload_kg` | kg | Payload | 5, catalogue (Codian D2-800-S020) |
| `effects.forearm_inertia` | | Each forearm pair a rigid rod with its rotational inertia, exact for a slender rod in the plane; off (or not named), the lumped model (`mass.forearm_elbow_share`) | true |
| `joint.min_angle_deg`, `max_angle_deg` | ° | The stops | −60, 85, estimates |
| `gearbox.backlash_rad` | rad | Backlash of an arm's gearbox | 6.545e-4 (2.25 arcmin), estimate, bounded 1.5 to 3 arcmin: the SP+ 100 MF with reduced backlash, as the D3's. With the 9 arcmin of an NRB080-05-20 the cycle fails `settling` (0.65 mm against 0.5 mm) |

The motor, drive, ratings, axis limits (3 m/s, 50 m/s², 2500 m/s³ along x and z) and loop gains are the D3's, the velocity gain but for 0.24 N m s/rad (the D3's: 0.22).

## Parallel SCARA

The parallel SCARA's config ([`machine-parallel-scara/default.toml`](../crates/machine-parallel-scara/default.toml)) has
the D2's tables and keys with the D2's values, laid in the horizontal x-y plane, with these differences. The tool pose,
`start.pose` and the cycle's targets are (x, y, z, c) with both extra axes on, (x, y, z) or (x, y, c) with one, (x, y)
with none: switching an axis off needs the cycle's targets and `start.pose` changed with it.

| Key | Unit | Meaning | Value, source |
| --- | --- | --- | --- |
| `effects.forearm_inertia` | | Each forearm pair a rigid rod with its rotational inertia, exact for a slender rod in the plane; off, the D2's lumped model (`mass.forearm_elbow_share`) | true |
| `geometry.forearm_spacing_m` | m | The rods of a pair apart along z (the joints' axis); for the 3D view only | 0.1 |
| `workspace.near_y_m` | m | The range's near edge, y in front of the shoulder axes; the upper end of the y axis range. In place of the D2's `top_z_m` | −0.4, choice |
| `workspace.depth_edge_m`, `depth_centre_m` | m | The range's depth at the edges and at the centre; the far edge is an arc through both. In place of the D2's `height_edge_m`, `height_centre_m` | 0.25 choice, 0.477 catalogue (the D2's) |
| `mass.upper_arm_inertia_kgm2` | kg m² | The arm's tube and hub about its joint | 0.0159, estimate |
| `mass.upper_arm_kg`, `mass.upper_arm_cg_m` | kg, m | The arm tube's mass and its centre's distance from the joint; its weight is out of the plane, so only the frame's momentum (a base's tilt under it) takes them | 0.922, 0.0607 (the same tube and hub), estimates |
| `z_axis.enabled` | | The Z stroke at the plate: axis z, motor 3 | true |
| `z_axis.unit_kg` | kg | What the plate carries for it: housing, screw, Z motor with brake | 2.95, estimate (the motor's 1.55 kg catalogue) |
| `z_axis.carriage_kg` | kg | What the screw lifts: quill, flange, gripper (the payload is added while held) | 1.0, estimate |
| `slide.*` | | The Z carriage's stroke (0.2 m), friction and stops, as for the screw axis | estimates, the SCARA's quill |
| `screw.*` | | The Z stroke's ball screw (16 x 20, fixed-free, 0.3 m), as for the screw axis; its checks `screw-*` | estimates, the SCARA's |
| `tool_turn.enabled` | | The tool's turn about z: axis c, motor 4 | true |
| `tool_turn.unit_kg` | kg | What the plate carries for it: C motor with brake and its gearbox | 2.43, catalogue (1FK2103-2AH 1.55 kg, NRB060-03-8 0.88 kg) |
| `tool_turn.inertia_kgm2`, `payload_inertia_kgm2` | kg m² | Quill, flange and gripper about the tool's axis; the payload's, while held | 2e-3, 8.33e-3 (5 kg, 100 x 100 mm), estimates |
| `tool_turn.friction_coulomb_nm`, `friction_viscous_nm_s_rad`, `friction_smoothing_rad_s` | | The quill's spline and bearings (effects.joint_friction) | 0.02, 1e-4, 0.01, estimates |
| `axis.y.*` | | The plate's limits along y | 3 m/s, 30 m/s², 2500 m/s³ |
| `axis.x.max_acceleration_m_s2`, `axis.y.max_acceleration_m_s2` | m/s² | 30, not the D2's 50: the plate carries 12.8 kg against the D2's 6.4 kg; at 50 the arms' gearboxes see 235 N m of their 192 N m | choice |
| `axis.z.*` | | The stroke's limits | 0.9 m/s (2700 r/min on the 20 mm lead), 15 m/s², 1000 m/s³, choice |
| `axis.c.*` | | The turn's range and limits: no stops, the range is the controller's | ±360°, 30 rad/s, 600 rad/s², 30000 rad/s³, the D4's |
| `[motor.3]`, `[motor.4]` | | The Z and C motors over `[motor]` | 1FK2103-2AH at 400 V (catalogue), resistance and inductance estimates as the D4's tool motor |
| `[gearbox.3]` | | The Z motor's coupling: ratio 1, nothing warms | estimates |
| `[gearbox.4]` | | The turn's gearbox | NRB060-03-8, ratio 8 (catalogue) |
| `[drive.3]`, `[drive.4]` | | The Z and C drives over `[drive]` | 1.95 N m peak, 0.59 rated (catalogue); velocity gain 0.032 (Z, behind a speed filter of 0.6 ms of its own: behind the shared 0.1 ms the screw's axial mode rang at the peak torque; C, 20 ms behind 1.2 ms), at least 40.6 degrees and 6.4 dB over every bound, friction on and off; retuned on 27 December 2026 for the catalogue's rotors with brakes |
| `drive.velocity_kp_nm_s_rad`, `velocity_tn_s` | | The arms' velocity loop | 0.33, 80 ms: the D2's 0.25 and 30 ms leave arm 2 at 31° phase margin with the heavier plate |
| `[ratings.3]`, `[ratings.4]` | | The S210 6SL3210-5HE10-4UF0's currents and braking resistor; the turn's gearbox | catalogue |

Without `effects.gravity` the Z motor holds nothing either.

## Linear delta

The linear delta's config ([`machine-delta-linear/default.toml`](../crates/machine-delta-linear/default.toml)) has the tables every machine has as T and S have them: `[sim]`, `[parts]`, `[motor]`, `[gearbox]` (here a coupling of ratio 1), `[pulley]`, `[hard_stop]`, `[temperature]`, `[thermal]`, `[thermal_feedback]`, `[drive]`, `[ratings]` (with the guide, pulley-bearing and tooth-load ratings of the EGC-80; no gearbox ratings), `[profile]`, `[bounds]`, `[start]`, `[[cycle.segment]]`, the belt's `[belt]` keys the [belt sections](model-reference.md#belt-sections) read (no tooth meshing or tooth jump), and the effects of the drives and the controller. It has no frame, idler, cable chain or process force. Its own keys:

`[effects]`: `belt_stretch` (off: the rigid reference model), `rod_inertia` (each rod pair a rigid rod with its rotational inertia; off, `mass.rod_carriage_share`), `belt_damping`, `belt_slack`, `belt_mass`, `belt_tooth_stiffness`, `belt_material_damping`, `guide_friction`, `load_dependent_friction` (the guides' levels follow their load across the rail at rest: the rods' pull and, on an inclined column, the carriage's weight across it), `part_heating` (the three guides warm with their loss, and the gearboxes where a config has some; off as shipped), `thermal_feedback` (each guide's viscous friction and each gearbox's efficiency follow its temperature; off as shipped), `belt_pulley_conduction` (with `part_heating`: each belt also gives heat to its two pulleys through the half wrap on each; on as shipped, which moves no figure while `part_heating` is off), `motor_friction`, `gearbox_backlash`, `gearbox_efficiency`, `torque_ripple`, `temperature`, `hard_stops` (the carriages' stroke ends), `holding_brake`, as on the single axis; the shipped values as there, `belt_tooth_stiffness`, `belt_material_damping` and `temperature` off.

`[geometry]` (estimates, bounded but the stroke and the stop)

| Key | Unit | Meaning | Value |
| --- | --- | --- | --- |
| `column_radius_m` | m | Centre of the frame to a carriage's joint line, R | 0.52 |
| `plate_radius_m` | m | Centre of the plate to a rod pair's centre, r. The equations use e = R − r | 0.07 |
| `rod_m` | m | Rod length, carriage joint to plate joint (the parallelogram's centre line), L | 1.1 |
| `rod_spacing_m` | m | Distance of the two rods of a pair; for the 3D view only | 0.08 |
| `rod_joint_along_m`, `rod_joint_outward_m`, `rod_joint_tangent_m` | m | Where the rod pairs' joints stand from the guide's centre, along the column, outward (away from the axis) and tangentially. The pull's moments about the guide's centre are Mx (about the column), My (tangential axis), Mz (outward axis), signals `carriage.<id>.guide_moment_x/y/z`; with the ratings `guide_moment_x_nm`, `_y_`, `_z_` they enter the equivalent load P = F + `guide_max_load_n` · Σ\|M\|/M_max, the guide's load, its verdict and its friction's load. So far off that the friction would load the guide with more friction than it is (a jam), the config is refused by the key. 0: the force through the centre | 0, 0, 0, estimates (the EGC-80's ball studs' standoff is not in the sources) |
| `column_incline_deg` | ° | The columns' lean from the vertical, positive with their tops towards the axis, negative away from it; below 60° either way. The carriage's place (`carriage_top_m`, `stroke_m`) is then its travel along the column, its joint standing at that times cos α; `column_radius_m` is measured at z = 0. Not an estimate: a choice of design, no bound | 0 (upright; Festo gives no angle for the EXPT) |
| `carriage_top_m` | m | The carriages' upper stop: their joints' travel along the column from z = 0 (upright: the joints' height) | 0.0 |
| `stroke_m` | m | The carriages' stroke below it | 0.7 |
| `pulley_radius_m` | m | Drive pulley radius (EGC-80-TB: 90 mm per revolution) | 0.014324 |
| `span_min_m` | m | Shortest free belt span between a carriage and either pulley | 0.1 |

`[workspace]`

| Key | Unit | Meaning | Value, source |
| --- | --- | --- | --- |
| `radius_m` | m | Radius of the working cylinder; also the x and y axis ranges ±radius | 0.475, catalogue (Festo EXPT-95: Ø950) |
| `top_z_m`, `bottom_z_m` | m | Its top and bottom, the z axis range | −1.12, −1.22: 100 mm, catalogue (EXPT nominal height); where it hangs an estimate |
| `max_rod_angle_deg` | ° | A target where a rod stands at a larger angle to its column (upright: from the vertical) is refused (`error-delta-linear-rod-angle`) | 60, estimate (the range needs up to 57.2) |
| `max_condition_number` | – | A target whose Jacobian has a higher condition number is refused (`error-delta-singularity`) | 10, estimate (the range has up to 3.98) |

`[mass]` (estimates but the payload, bounded)

| Key | Unit | Meaning | Value |
| --- | --- | --- | --- |
| `carriage_kg` | kg | A carriage (EGC-80 slide) with its ball studs | 1.3 |
| `rod_pair_kg` | kg | A pair of rods with their ball cups | 0.35 |
| `rod_carriage_share` | share | The share of a pair's mass counted at its carriage, the rest at the plate (0 to 1), with `effects.rod_inertia` off (or not named) | 0.5 |
| `plate_kg` | kg | The plate (front unit without rotary drive) | 0.8 |
| `payload_kg` | kg | Payload, with `effects.payload` | 1.0, catalogue (EXPT rated load at the highest dynamics) |

`[friction]`: each carriage's guide, the keys of the single axis's `[friction_x]`, its values. With `load_dependent_friction` a guide's load is the one it carries while moving, solved with the carriages' acceleration (the friction changes the acceleration that loads the guide; settled by rounds, each about 0.015 of the last); the load scales the bristles' stiffness and damping with the levels, so the steady friction is the load factor times the levels plus the viscous part.

`[belt]` `specific_heat_j_kg_k` 1500 J/(kg K) and `convection_w_m2_k` 15 W/(m² K), estimates (polyurethane with steel cords; a moving belt in still air), bounded 1200 to 1800 and 8 to 25: with `effects.part_heating` each column's belt is a thermal part heated by its damping loss (`power.belt_<k>`), its capacity the mass per metre (`belt.mass_kg_m`) times the loop's length (the sections' geometric length) times `specific_heat_j_kg_k`, its resistance to the air 1 / (h A) with A = 2 × `ratings.belt_width_mm` × the loop's length (both sides): 0.126 kg, 189 J/K and 0.96 K/W at the shipped 1.8 m loop and 19.3 mm, a time constant of 3 minutes. With `effects.belt_pulley_conduction` (on as shipped) in parallel the conductance into its two pulleys through the half wrap on each, 2π r w k / (t/2) with `belt.thickness_m` 3 mm and `thermal_conductivity_w_m_k` 0.2 W/(m K), estimates (PU with steel cords, 0.17 to 0.25 for PU), bounded 2.5 to 3.5 mm and 0.15 to 0.3: 0.2316 W/K beside the air's 1.0422 W/K, so 0.785 K/W and 148 s; the pulleys at the air's temperature, the contact's own resistance left out; `thermal.belt_max_rise_k` 60 K, estimate (polyurethane belts are rated to about 80 °C at 20 °C around). `[thermal]` (with effects.part_heating): `guide_resistance_k_w` 0.5 K/W, `guide_time_constant_s` 2400 s, `guide_max_rise_k` 40 K, estimates as the single axis's guide (the heat goes into the rail and the column's EGC-80 profile, about 0.35 m² at 10 W/(m² K), fin efficiency 0.6; about 5 kJ/K), bounded 0.25 to 1 K/W and 1200 to 4800 s; `gearbox_resistance_k_w` 1.5, `gearbox_time_constant_s` 1200, `gearbox_max_rise_k` 50 as the delta picker's, read only where a config has a gearbox (ratio not 1), so not bounded.

`[ratings]` of the EGC-80-TB-KF (Festo, "Toothed belt axes EGC-TB-KF", 2024/01):

| Key | Unit | Meaning | Value, source |
| --- | --- | --- | --- |
| `pulley_max_torque_nm` | N m | The axis's driving torque (`pulley-torque`) | 5, catalogue (max. driving torque, page 12; the max. feed force 350 N is the same at the 28.65 mm pulley). Was 10, an estimate |
| `guide_max_load_n` | N | Each guide's highest load across the column (`guide-load`, per carriage) | 3050, catalogue (Fy max = Fz max for 5000 km, page 16) |
| `guide_dynamic_load_rating_n` | N | C of the guide life L10 = (C / P)³ 50 km (`guide-life`, per carriage, at the carriage's speed) | 14157, from the same figure: 3050 (5000 / 50)^(1/3); Festo's 100 km figure (11236 N, page 17) gives 14156 |
| `pulley_bearing_load_rating_n` | N | C of the bearing that takes the belt's pull on the drive shaft (`pulley-bearing-life`) | 5000, estimate (Festo publishes neither bearing nor radial load; a 6002 of the pulley's size has about 5.9 kN), bounded 3000 to 10000 |
| `belt_tooth_load_rpm`, `belt_tooth_load_n_cm` | r/min, N/cm | The belt's specific tooth load (`belt-tooth-load`) | [0, 3333], [15.1, 15.1], estimate: what gives Festo's 350 N with 12 teeth in mesh on the 19.3 mm belt, 350 / (1.93 · 12), up to the axis's 5 m/s |
| `belt_width_mm` | mm | Belt width | 19.3, catalogue (page 13) |
| `belt_service_factor` | – | Factor on the effective pull | 1.0, estimate (Festo's 350 N is already the limit), bounded 1.0 to 1.4 |
| `belt_teeth_in_mesh` | – | Teeth in mesh on the drive pulley (the method counts at most 12) | 15, half the 30-tooth pulley (90 mm / 3 mm pitch) |

The guide's moments (Mx, My, Mz) are not judged.

L's values of the shared tables: motor 1FK2205-2AF at 400 V with brake (catalogue: rotor 4.0 kg cm², 1.241379 N m/A, 10.8 N m peak, 3.0 N m rated at 3000 r/min, 9.5 A and 2.5 A, 29 min, brake 8 N m; R and L derived from the catalogue; the High Dynamic 1FK2104-5AF, 0.65 kg cm², left the velocity loop ringing near 450 Hz against about 6 kg cm² of load), a coupling of ratio 1 (3000 N m/rad, estimate as the EXCT-30's), converter 6SL3210-5HE11-0UF0 (3 A, 10.9 A; its internal braking resistor 50 W, 3 kW, 820 V), belt EA 6e5 N and 300 N pretension (estimates as the EXCT-30's), `settling_tolerance_m` 0.5 mm (catalogue: EXPT positioning accuracy), `belt_max_tension_n` 1000, `pulley_max_torque_nm` 5 (catalogue, EGC-80) and `shaft_max_radial_load_n` 1500 (estimate), `ratings.max_condition_number` 5, the velocity loop 0.25 N m s/rad, 0.012 s with 0.2 ms filters (tuned with `sim-cli margins delta-linear --bands`). Its cycle is the D3's Adept cycle 25/305/25 mm at the top of the range; `start.pose` above the place position.

## Delta picker D4

The D4's config ([`machine-delta-d4/default.toml`](../crates/machine-delta-d4/default.toml)) has the D3's tables and keys with the D3's values, but for the arms' `gearbox.backlash_rad` (8.727e-4, 3 arcmin, estimate, bounded 2 to 4 arcmin: a reduced-backlash precision planetary; the NRB080-05-20's 9 arcmin fail `settling`, 0.70 mm with the tool's 10). The tool pose, `start.pose` and the cycle's targets are (x, y, z, c), c in rad. These keys are its own:

| Key | Unit | Meaning | Value, source |
| --- | --- | --- | --- |
| `effects.shaft_mass` | – | The shaft's weight share at the platform (on the arms) and its spin inertia at the tool | on |
| `effects.shaft_torsion` | – | The shaft twists in series with the tool's gearbox (with `joint_elasticity`) | on |
| `effects.tool_gearbox_body` | – | The tool gearbox's output is a body of its own, `tool.gearbox_output_inertia_kgm2`, between the gearbox's spring and the shaft's (two more states; needs `joint_elasticity` and `shaft_torsion`, else ignored): the gearbox's own motion (1.5 kHz, overdamped by its 5 N m s/rad) next to the tool's 41 Hz, the gearbox keeping its own damping; the body's J / ratio² leaves the inertia at the input. Off: the two springs are one in series (with `gearbox_lost_motion` the shaft stretches over the band too) | off |
| `effects.telescope_friction` | – | The telescope's sliding friction along the shaft, a force on the platform that the arms take | on |
| `axis.c.min_angle_deg`, `max_angle_deg` | ° | The controller's range of the tool's turn (the machine has no stops) | −360, 360, choice |
| `axis.c.max_velocity_rad_s`, `max_acceleration_rad_s2`, `max_jerk_rad_s3` | rad/s, rad/s², rad/s³ | The turn's limits | 30, 600, 30000, choice (ABB publishes none; 30 rad/s is the motor's 240 rad/s behind ratio 8) |
| `motor.4.rotor_inertia_kgm2`, `torque_constant_nm_a`, `rated_current_a`, `thermal_time_constant_s`, `max_current_a`, `torque_constant_at_max_current_nm_a` | | The tool turn's motor over `[motor]` | 4.3e-5, 1.0672269, 1.19, 1980, 4.2, 0.8928571, catalogue (Siemens 1FK2104-4AF at 400 V with holding brake) |
| `motor.4.resistance_ohm`, `inductance_h` | Ω, H | Its winding | 23.94, 0.137, derived from the catalogue, the resistance bounded 21.79 to 28.01 |
| `motor.4.friction_coulomb_nm`, `friction_viscous_nm_s_rad` | N m, N m s/rad | Its bearings' friction (`effects.motor_friction`) | 0.02, 8e-5, estimates (1.5 % of the static torque), bounded 0.01 to 0.04 and 4e-5 to 1.6e-4 |
| `motor.4.brake_torque_nm` | N m | Its brake | 3.3, catalogue |
| `gearbox.4.ratio`, `efficiency`, `stiffness_nm_rad`, `inertia_at_input_kgm2` | | The tool's gearbox over `[gearbox]` | 8, 0.97, 8250.592, 8.8e-6, catalogue (Siemens NRB060-04-8) |
| `gearbox.4.backlash_rad` | rad | Its backlash | 2.909e-4 (1 arcmin), estimate, bounded 0.5 to 2 arcmin (catalogue: 10 arcmin) |
| `gearbox.4.damping_nm_s_rad` | N m s/rad | Its damping (replaced by the shaft's with `shaft_torsion`) | 5, estimate, bounded 2 to 10 |
| `drive.4.peak_torque_nm`, `rated_torque_nm`, `rated_speed_rad_s`, `no_load_speed_rad_s` | | Its drive over `[drive]` | 3.75, 1.27, 314.159, 542.7685, catalogue (1FK2104-4AF; no-load speed √(3/2) · 540 V over the back-EMF constant 1.2185 V s/rad) |
| `drive.4.velocity_kp_nm_s_rad`, `velocity_tn_s`, `kv_1_s`, `current_kp_v_a` | | Its loops | 0.054, 0.02, 80, 547.8: tuned with `sim-cli margins delta-d4 --bands` (at least 47.1°, 10.35 dB, 27 December 2026; on 26 November, with 0.05, the 0.081 `catalog::with_motor_part` retunes to kept 34.6°, 5.4 dB), the shorter integral time and higher position gain for `settling`; the current loop's L over 0.25 ms as the shared |
| `ratings.4.gearbox_rated_torque_nm`, `gearbox_max_torque_nm` | N m | The tool gearbox's limits, judged by the common `gearbox-*` checks of motor 4 | 18, 29, catalogue (NRB060-04-8) |
| `ratings.4.gearbox_reference_speed_rpm` | r/min | Its planet bearings' reference speed (`gearbox-life`) | 821, catalogue (NRB060-04-8, n2B) |
| `ratings.4.drive_rated_current_a`, `drive_max_current_a`, `braking_resistor_continuous_w`, `braking_resistor_peak_w` | A, W | Its S210 converter | 1.2, 4.2, 50, 1200, catalogue (6SL3210-5HE10-4UF0) |
| `ratings.4.drive_base_load_current_a` | A | Its base load current (`effects.drive_overload`) | 1.02, estimate (0.85 of rated), bounded 0.95 to 1.08 |
| `tool.inertia_kgm2` | kg m² | Flange and gripper about the tool's axis | 2e-3, estimate, bounded 1e-3 to 4e-3 |
| `tool.payload_inertia_kgm2` | kg m² | The payload about the tool's axis (with `effects.payload`) | 5e-3, estimate (3 kg, 100 × 100 mm), bounded 2.5e-3 to 1e-2 |
| `tool.friction_coulomb_nm`, `friction_viscous_nm_s_rad`, `friction_smoothing_rad_s` | | The tool bearing's friction (`effects.joint_friction`) | 0.02, 1e-4, 0.01, estimates; the first two bounded |
| `tool.gearbox_output_inertia_kgm2` | kg m² | The tool gearbox's output (planet carrier and flange: a steel disc of 50 mm × 15 mm, m r²/2 = 7.2e-5, and the carrier), with `effects.tool_gearbox_body`; a share of `gearbox.4.inertia_at_input_kgm2`, refused above ratio² times it | 1e-4, estimate, bounded 7.2e-5 (the disc alone) to 2e-4 |
| `shaft.upper_joint_z_m` | m | Height of the upper cardan joint on the base's axis | 0, estimate, bounded ±0.05 |
| `shaft.lower_joint_offset_m` | m | The lower cardan joint above the platform's centre | 0.05, estimate, bounded 0.03 to 0.08 |
| `shaft.min_length_m`, `max_length_m` | m | Shortest and longest the telescope can be; beyond: `error-delta-shaft-stroke` | 0.6, 1.1, estimates, bounded |
| `shaft.max_cardan_angle_deg` | ° | Largest bend of a cardan joint; beyond: `error-delta-cardan-angle` | 45, estimate, bounded 40 to 50 |
| `shaft.mass_kg`, `platform_share` | kg, – | The shaft's mass and the share of it the platform carries | 1.4, 0.5, estimates, bounded |
| `shaft.spin_inertia_kgm2` | kg m² | Tube, shaft and joints about the shaft's axis, at the tool | 1.29e-4, estimate, bounded 9e-5 to 1.8e-4 |
| `shaft.torsional_stiffness_nm_rad`, `torsional_damping_nm_s_rad` | N m/rad, N m s/rad | The shaft's twist (`effects.shaft_torsion`) | 500, 0.075, estimates, bounded 250 to 1000 and 0.03 to 0.2 |
| `shaft.slide_friction_n`, `slide_friction_viscous_n_s_m`, `slide_friction_smoothing_m_s` | N, N s/m, m/s | The telescope's sliding friction (`effects.telescope_friction`) | 5, 2, 0.005, estimates; the first two bounded |

The fourth motor has tables of its own, `[motor.4]`, `[gearbox.4]`, `[drive.4]`, `[ratings.4]`, over the shared ones as in a machine file (`catalog::motor_config`): its joint, its drive and its verdicts read them, and `sim-cli search delta-d4 --motor-id 4` sizes it alone. A key left out is the shared one. The arms share `[motor]` and `[gearbox]` unless an arm has tables of its own: `[motor.1]` to `[motor.3]`, `[gearbox.1]` to `[gearbox.3]` and `[parts.1]` to `[parts.3]` over the shared ones (a key left out is the shared one), each arm's joint and modes taking its own. Until 14 November the fourth motor was the arms' 1FK2105-4AF with their drive, judged against their gearbox's ratings, and `[tool_gearbox]` with `ratings.tool_gearbox_max_torque_nm` (check `tool-gearbox-peak`) stood for its gearbox; a config with those keys now fails as having unknown keys: rename `[tool_gearbox]` to `[gearbox.4]` and the rating to `ratings.4.gearbox_max_torque_nm`.

## Quattro-type delta H4

The H4's config ([`machine-delta-h4/default.toml`](../crates/machine-delta-h4/default.toml)) follows the D3's section by
section: `[geometry]` (with `plate_radius_m` for the D3's `platform_radius_m`), `[workspace]`, `[mass]`, `[joint]`,
`[motor]`, `[gearbox]`, `[thermal]`, `[thermal_feedback]`, `[axis.x]` to `[axis.z]`, `[drive]`, `[ratings]`,
`[profile]`, `[bounds]`, `[start]` and the Adept cycle, with its own values: four arms of 500 mm, forearms of 1100 mm,
working range 1300 mm across, 250 mm high at the edge and 450 mm at the centre (top 750 mm below the shoulders), 6 kg
payload; motor 1FK2105-6AF at 400 V (catalogue: rotor 3.5 kg cm² with its brake, 1.19403 N m/A, 24 N m peak, 6.6 N m rated, 5.6 A
rated, 24 A maximum), gearbox WITTENSTEIN SP+ 100 MF, two stages, ratio 20, with the 19 mm clamping hub (catalogue:
94 %, 106570 N m/rad, 0.70 kg cm², 259 N m rated (T2N), 347 N m maximum (T2B), 6500 r/min, n1N 3100 r/min; at most
3 arcmin with the reduced-backlash option: backlash 2.25 arcmin, an estimate, bounded 1.5 to 3 arcmin, as the D3's; until
14 December 2026 the NRB120-05-20, whose 9 arcmin the config had replaced by an invented 3, and which failed settling at
its 4 arcmin bound), converter 6SL3210-5HE12-0UF0 (7 A, 24 A; its internal braking resistor 100 W, 6 kW), the velocity
loop 0.48 N m s/rad, 0.06 s with 0.1 ms filters (tuned with `sim-cli margins delta-h4 --bands`: at least 48.7°, 9.35 dB, 27 December 2026). Its upper arms bend as the D3's do with
`effects.arm_bending` (off as shipped, `[upper_arm]`). The tool pose, `start.pose` and the cycle's targets are
(x, y, z, c), c in rad. These keys are its own:

| Key | Unit | Meaning | Value, source |
| --- | --- | --- | --- |
| `effects.amplifier_compliance` | – | The tool turns on the amplifier's spring (rack, pinion and gear stage twist), a body of its own; off, it turns with the slide times the ratio | on |
| `effects.amplifier_backlash` | – | With `amplifier_compliance`: the amplifier's play at the tool, a dead band in its spring | on |
| `effects.arm_bending` | – | The upper arms bend as the D3's do with `link_elasticity`: in the plane they turn in, the elbow turns against the arm's root on a spring k_b = 3 E I / L_a and damper; out of it, the elbow moves along its axis on the tube's lateral spring k_l = 3 E I / L_a³ and damper, E I from the tube's keys. The tube stays with the root, the elbow block and the forearms' share move with the elbow; the plate rings after a move | off |
| `effects.arm_tube_inertia` | – | With `arm_bending`: the tube's own share of the bending modes in a cantilever's static deflection shape, the mode consistent with the springs, its tube as much of `mass.upper_arm_kg` as `upper_arm_inertia_kgm2` allows a uniform tube (the rest a hub on the axis): 33/140 of its mass, 33/140 m L_a² of its inertia and 3/8 m L_a of its first moment move with the elbow, the cross term 11/40 m L_a² θ' δ' of its kinetic energy joins the root to the elbow; out of the plane 33/140 of its mass moves with the elbow, and the elbow block twists by 1.5 y / L_a (`mass.elbow_twist_inertia_kgm2` and the forearms' share at the rods' ends) | off |
| `mass.elbow_twist_inertia_kgm2` | kg m² | With `effects.arm_tube_inertia`: the elbow block's inertia about the arm's normal through it. The 0.35 kg block, 0.1 m across: m w² / 12 = 2.9e-4; bounds 1.5e-4 to 6e-4 | 2.9e-4, estimate |
| `upper_arm.tube_outer_diameter_m`, `tube_wall_m`, `youngs_modulus_pa` | m, m, Pa | With `effects.arm_bending`: the arm tube, round: I = π (D⁴ − (D − 2 s)⁴) / 64, k_b = 3 E I / L_a, k_l = 3 E I / L_a³. A carbon tube 60 × 2.5 mm, E 100 GPa (the class's 6 kg payload on a 0.5 m arm): E I = 18699 N m², k_b = 112195 N m/rad, k_l = 448781 N/m; bounds 50 to 70 mm, 2 to 3 mm, 70 to 135 GPa; a wall over half the diameter is refused | 0.06, 0.0025, 1e11, estimates |
| `upper_arm.bending_damping_nm_s_rad` | N m s/rad | Its damping in the plane: 2 % of critical at the plate's sideways bending mode with the roots held (33.3 Hz at the centre 950 mm down); bounds 8 to 42 | 21.0, estimate |
| `upper_arm.lateral_damping_n_s_m` | N s/m | Its damping out of the plane, about 2 % of critical with the elbow's share of mass (0.58 kg with the rods' middles, 139.6 Hz); bounds 8 to 40 | 20.0, estimate |
| `geometry.plate_radius_m` | m | From a plate part's centre to each of its two forearm pairs (both parts alike) | 0.07, estimate, bounded 0.06 to 0.08 |
| `geometry.forearm_spacing_m` | m | The rods of a pair apart along the elbow's axis: for the 3D view, the check of the machine's own parts and, with `effects.arm_tube_inertia`, the rods' share of the elbow's twist inertia. At the plate's corners the rods of two arms on different plate parts end √2 (`plate_radius_m` − spacing / 2) apart, less two rods' radii: 28.4 mm at the plate radius's low bound, and the slide moves them only apart (100 mm until 14 December 2026: 14.3 mm at 70 mm, 0.1 mm at 60 mm) | 0.06, estimate |
| `geometry.carriage_drop_m` | m | How far the carriage's centre (pinion, gear stage, flange; drawn 80 × 80 × 50 mm) hangs under the plane of the rods' plate-end joints, the racks under the plate parts; the tool's bar and the payload hang under it. For the 3D view and the check of the machine's own parts: at ±180° the slide moves each plate part 104.7 mm along its diagonal, its rods' ends past the carriage's centre, and 60 mm leaves 60 − 25 − 7 = 28 mm under every rod's end over the whole turn. The masses stay at the tool's point: the plate does not tilt, so a part moved along the vertical changes neither the moved mass nor the inertia about the tool's axis. Until 14 December 2026 the carriage was drawn in that plane (−14 mm at the cycle's quarter turn) | 0.06, estimate |
| `mass.plate_part_kg` | kg | Each of the two plate parts, without the forearms' share | 0.7, estimate, bounded 0.5 to 1.0 |
| `mass.carriage_kg` | kg | The carriage between the parts at the tool's point: pinion, gear stage, flange | 1.0, estimate, bounded 0.7 to 1.4 |
| `plate.pinion_radius_m` | m | Pitch radius of the pinion between the two racks; the tool turns by `gear_ratio` h / `pinion_radius_m` | 0.04, estimate, bounded 0.038 to 0.042 |
| `plate.gear_ratio` | – | The gear stage between the pinion and the tool | 1.2, estimate, bounded 1.1 to 1.3 (30 rad/m with the pinion: ±180° are h = ±104.7 mm) |
| `plate.amplifier_stiffness_nm_rad`, `amplifier_damping_nm_s_rad` | N m/rad, N m s/rad | The amplifier's twist at the tool (`effects.amplifier_compliance`): the tool and payload ring at 76.5 Hz on it, 159 Hz without the payload | 3000, 0.25 (2 % of critical), estimates, bounded 1500 to 6000 and 0.1 to 0.5 |
| `plate.amplifier_backlash_rad` | rad | The amplifier's play at the tool (`effects.amplifier_backlash`) | 2.909e-4 (1 arcmin), estimate, bounded 0.5 to 2 arcmin |
| `tool.inertia_kgm2` | kg m² | Flange, gripper and the gear stage, about the tool's axis | 3e-3, estimate, bounded 1.5e-3 to 6e-3 |
| `tool.payload_inertia_kgm2` | kg m² | The payload about the tool's axis (with `effects.payload`) | 1e-2, estimate (6 kg, 100 × 100 mm), bounded 5e-3 to 2e-2 |
| `axis.c.min_angle_deg`, `max_angle_deg` | ° | The tool's turn: the controller's range, and so the plate's slide | −180, 180, choice |
| `axis.c.max_velocity_rad_s`, `max_acceleration_rad_s2`, `max_jerk_rad_s3` | rad/s, rad/s², rad/s³ | The turn's limits | 30, 300, 15000, choice |

The ratio kappa = `gear_ratio` / `pinion_radius_m` is a trade: the tool's inertia counts in the slide times kappa², and
the arms' twist and backlash count in the turn times kappa. At 60 rad/m (pinion 25 mm, stage 1.5, the first choice) the
slide weighed 47 kg and the drives' loops, tuned for the rotors, let a turn of 1.5 rad overshoot by 0.27 rad and ring at
6 Hz, growing; at 30 rad/m it settles in about 0.3 s.

## Arms (six-axis arm, SCARA, palletiser, arm on a track)

The configs of `urdf-arm` ([`config/arm.toml`](../crates/machine-joint-kit/config/arm.toml)), `scara`
([`config/scara.toml`](../crates/machine-joint-kit/config/scara.toml)), `palletiser`
([`config/palletiser.toml`](../crates/machine-joint-kit/config/palletiser.toml)) and `arm-on-track`
([`config/arm-on-track.toml`](../crates/machine-joint-kit/config/arm-on-track.toml)) have these keys. The arm, the SCARA
and the arm on its track are shipped with tool space off, so the axes are the joints as before; the palletiser with it
on. [`config/arm-on-track-tool.toml`](../crates/machine-joint-kit/config/arm-on-track-tool.toml) is the arm on its track
in tool space.
[`config/scara-tool.toml`](../crates/machine-joint-kit/config/scara-tool.toml) and
[`config/arm-tool.toml`](../crates/machine-joint-kit/config/arm-tool.toml) are the same configs with it on, a start pose
and a cycle of straight lines in tool space (and their settling tolerances for the place and the turn of the tool);
[`config/arm5-tool.toml`](../crates/machine-joint-kit/config/arm5-tool.toml) and
[`config/arm7-tool.toml`](../crates/machine-joint-kit/config/arm7-tool.toml) the five-axis and the seven-axis example arm
in tool space; [`config/franka-fr3.toml`](../crates/machine-joint-kit/config/franka-fr3.toml) and
[`config/kuka-iiwa14.toml`](../crates/machine-joint-kit/config/kuka-iiwa14.toml) two real seven-axis arms (each figure's
source: [mechanisms](mechanisms.md#two-real-seven-axis-arms)). See [mechanisms](mechanisms.md#tool-space).

| Key | Unit | Meaning | Value, source |
| --- | --- | --- | --- |
| `arm.urdf_file` | – | The chain's bodies, joints, masses and inertias: a path to a URDF file (no xacro), or `"builtin:six-axis"`, `"builtin:scara"`, `"builtin:five-axis"`, `"builtin:seven-axis"`, `"builtin:palletiser"`, `"builtin:arm-on-track"`, `"builtin:franka-fr3"`, `"builtin:kuka-iiwa14"` for the files in `crates/machine-joint-kit/urdf/`; a file that cannot be read is refused | arm and `arm-tool` six-axis; SCARA scara; palletiser palletiser; arm on a track arm-on-track; `arm5-tool` five-axis; `arm7-tool` seven-axis; choice |
| `kinematics.redundancy` | – | In tool space with the numerical inverse (not the SCARA's closed form): what a redundant arm (one joint more than tool axes) spends its spare joint on. `"home"` keeps the joints nearest `kinematics.home_joints`; `"joint_limits"` nearest the middles of their ranges, each joint's offset weighed by (narrowest range / its range)², off their stops. Another value is refused | `"home"` in all that have it (the arm, the palletiser, the arm on a track and the tool-space configs; not the SCARA's); choice |
| `kinematics.orientation_from` | – | In tool space with the numerical inverse: what the turns rx, ry, rz are counted from, the flange's orientation at zero joints (`"zero"`) or at `kinematics.home_joints` (`"home"`: an arm that works half a turn from its zero, where the rotation vector jumps). Absent: `"zero"`. Another value is refused | `"zero"`; `kuka-iiwa14` `"home"`; choice |
| `arm.payload_inertia_kgm2` | kg m² | The payload's inertia about its centre in the URDF's tip frame: xx, yy, zz, xy, xz, yz. With `effects.payload` | arm 0.03125, 0.01625, 0.025 (a 6 kg box of 0.1 x 0.2 x 0.15 m); SCARA 0.004375, 0.004375, 0.00375 (3 kg, 0.1 m across and high); palletiser 0.41667, 0.75, 0.86667 (a 20 kg carton of 0.6 x 0.4 x 0.3 m); estimates |
| `arm.joint_coupling` | – | The URDF's joints as sums of the motors' joints, one row per URDF joint, one factor per motor (a parallelogram); `[]` one motor per URDF joint | `[]`; palletiser rows (1,0,0,0), (0,1,0,0), (0,−1,1,0), (0,0,−1,0), (0,0,0,1): its geometry, choice |
| `arm.bars_on`, `arm.bars_turns_with`, `arm.bars_pin_m`, `arm.bars_mass_kg`, `arm.bars_com_m`, `arm.bars_inertia_kgm2` | –, –, m, kg, m, kg m² | Optional: the parallelogram's bars (or any rigid piece the URDF leaves out) as bodies of their own. Bar i is pinned on the link of the URDF joint `bars_on[i]` (1-based) at `bars_pin_m` (x, y, z in that link's frame, three per bar; empty: its origin) and stays parallel to the link of `bars_turns_with[i]`, turning with it (empty: with the link it is pinned on, a rigid piece of that link, merged into it); its points move at the pin's speed plus that link's turn (a palletiser's rod: pinned on the forearm's lever, parallel to the upper arm). Its mass, its centre from the pin (x, y, z) and its inertia about its centre (xx, yy, zz, xy, xz, yz, six per bar; the array may be empty: 0), both in the frame of the link it turns with. With `effects.link_bending` a bar pinned before a bent link that turns with a body beyond it holds that body's turn against the link's bend in its plane (see the model reference). All empty: no bars | palletiser: the crank and the rod of its forearm's parallelogram (`[1, 3]`, `[3, 2]`, 6 and 8 kg), estimates; the other arms `[]` |
| `arm.bars_axial_stiffness_n_m`, `arm.bars_carries` | N/m, – | With `effects.bar_elasticity` (off as shipped; a config without it has it off): each bar's axial stiffness k (0: rigid) and the motor joint (1-based, 0: none) whose turn it carries on the lever c of its pin's distance from its link's joint: k c² in series with that joint's gearbox, K = 1 / (1 / k_g + 1 / (k c²)), in the dynamics, the held modes and the planner's trains (the gearbox's damper and a stiffness curve's upper segments unchanged) | palletiser: 0 and 2.14e8 (the rod a 1 m steel tube of 8 kg), 0 and 3; estimate |
| `arm.bars_axial_damping_n_s_m` | N s/m | With `effects.bar_rocking`: each bar's axial damper c_a, c_a c² on the rocking (the one bar with an axial stiffness is the rod; it needs a crank, a bar pinned before the forearm that turns with it). Without the switch not read | palletiser: 0 and 7.35e3 (1 % of critical with the crank held); the other arms `[]`; estimate |
| `arm.four_bar_ground_on`, `four_bar_ground_pin_m`, `four_bar_crank_on`, `four_bar_crank_pin_m`, `four_bar_normal`, `four_bar_lengths_m`, `four_bar_masses_kg`, `four_bar_branch` | –, m, –, m, –, m, kg, – | A planar four-bar the URDF leaves out: the follower's pivot on a link (1-based; 0: none), the crank point on another, the loop's plane's normal in the pivot's link's frame, the coupler's and the follower's lengths and masses (uniform rods), the loop's branch (±1). The loop's point from its closure, its rates from the loop's Jacobian; with `effects.link_bending` its pins move with the modes (a loop at a dead point at zero joints refused there) | 0 (none) in every config |
| `worm.motor_axis` | – | With `table.gear = "worm"`: the worm motor's axis (x, y, z, fixed to the base, across the table's axis z, any length but 0), the one its rotor's spin (the frame's momentum) is about; a planetary gear's rotor spins about z with the table, a strain wave gear's against it | x (1, 0, 0), an estimate |
| `arm.payload_swing_stiffness_nm_rad`, `arm.payload_swing_damping_nm_s_rad` | N m/rad, N m s/rad | With `effects.payload_swing`: the spring and damper per axis of the payload's pivot at the flange | arm and SCARA 20, 0.5 (bounds 10 to 40, 0.2 to 1); palletiser 120, 3 (60 to 240, 1 to 6, its carton at 1.6 to 1.8 Hz); estimates |
| `kinematics.tool_space` | – | On: the axes are the flange's pose (`kinematics.tool_axes`), `start.pose` and the cycle's targets too; off: the motors' joints | arm, SCARA off; palletiser on; choice |
| `kinematics.tool_axes` | – | Of "x", "y", "z", "rx", "ry", "rz" in that order: the tool's axes, as many as motors or one fewer (redundant); "j1" ahead of them makes the first joint's position an axis of its own (a track: [mechanisms](mechanisms.md#an-arm-on-a-track)). ["x", "y", "z", "rz"] on a SCARA chain is its closed form with the axis c | arm all six; SCARA x, y, z, rz; palletiser x, y, z, rz; five-axis x, y, z, rx, ry; arm on a track "j1" and all six; choice |
| `kinematics.elbow` | – | SCARA only: "right" (joint 2 counter-clockwise from the stretched arm) or "left" | "right", choice |
| `kinematics.home_joints` | rad | Numerical inverse only: the joint pose whose branch the inverse keeps, which the solver starts from where the last solution does not get there, and which a redundant arm stays nearest | arm 0, 0.4, 0.2, 0, 0.97, 0 (flange 0.99 m out, 0.83 m up, pointing down); palletiser 0, 0.2, 0.3, 0; choice |
| `workspace.tool_min`, `tool_max` | m, rad | In tool space: each axis's range, x, y, z in m, the turns in rad (from the flange's orientation at zero joints); poses in it out of reach or beyond a joint's stop are refused | SCARA 0.15 to 0.6, −0.45 to 0.45, 0 to 0.2, −3 to 3; arm 0.5 to 1.2, −0.6 to 0.6, 0.3 to 1.1, then −0.6 to 0.6, 0.97 to 2.17, −0.6 to 0.6 (pointing down ±0.6 rad); palletiser 1 to 1.8, −0.7 to 0.7, 0.6 to 1.6, −1.7 to 1.7; choice |
| `workspace.max_condition_number` | – | In tool space: a target whose Jacobian has a higher condition number is refused (`error-arm-singularity`); SCARA: of d(x, y)/d(joints 1, 2); others: of the tool's axes, the turns times the flange's distance from joint 2 at the home; also the warm-started inverse's guard | SCARA 25 (11° of elbow), arm 30, palletiser 30, choice (design rules) |
| `axis.x`, `axis.y`, `axis.z`: `max_velocity_m_s`, `max_acceleration_m_s2`, `max_jerk_m_s3` | m/s, m/s², m/s³ | In tool space: the flange's limits along each axis | SCARA 1, 5, 200 (z 0.8, 8, 400); arm 0.9, 4, 80; palletiser 1.2, 4, 40; choice |
| `axis.c` (SCARA), `axis.rx`, `axis.ry`, `axis.rz`: `max_velocity_rad_s`, `max_acceleration_rad_s2`, `max_jerk_rad_s3` | rad/s, rad/s², rad/s³ | In tool space: the turn's limits | SCARA 4, 30, 1000; arm 1.5, 8, 150 (2 rad/s with every axis at its limit asked 373 rad/s of a motor); palletiser rz 2.5, 10, 100; choice |
| `axis.j7` | rad/s, ... | Read only where the URDF has a seventh joint | 3, 20, 400, choice |
| `track.block_spacing_m`, `track.rail_spacing_m` | m | `[track]`: the first joint is a carriage on four guide blocks, this far apart along the rails and the rails this far apart; their load from the chain's reaction at that joint, the most loaded block's times four (`axis.j1.guide_load`, the guide verdicts with `ratings.guide_max_load_n` and `guide_dynamic_load_rating_n`). Only where the first joint slides along its frame's x | arm on a track 0.4, 0.5 (bounds 0.3 to 0.5, 0.4 to 0.6), estimates |
| `track.rack_side`, `track.rack_lever_m` | 1, m | Which side of the carriage's centre line the rack is on (+1 or -1 along the carriage's y) and how far its line is from it. The helical pinion's separating force loads the blocks' F_y by `rack_side` times that force; the drive's push F_x at the lever adds `rack_side · rack_lever_m · F_x` to the yaw moment M_z on the blocks. A config without them has +1 and 0, as the loads were counted before | arm on a track +1, 0, estimates |
| `[rack]`, `[slide]` in an arm's config | – | A prismatic joint runs on a pinion on the `[rack]` (as the rack axis's) behind its own gearbox, ratio `arm.gear_ratios`', with the `[slide]` friction and stops; without `[rack]`, on the `[screw]`. `ratings.shaft_max_radial_load_n` judges the pinion's radial load on the gearbox shaft | arm on a track: the rack axis's rack and guides, 4 m stroke; 1600 N, its NRB080's |
| `[motor.<k>]`, `[drive.<k>]`, `[gearbox.<k>]`, `[strain_wave.<k>]`, `[ratings.<k>]`, `[parts.<k>]` | – | A joint's own motor, drive, gear and ratings over the shared tables, k = 1, 2, ... (see [a motor's own tables](#a-motors-own-tables)) | arm: joints 4 to 6 the 1FK2104-5AF on a 6SL3210-5HE10-8UF0 (catalogue), a size-20 strain wave gear (25000 N m/rad, 40 N m rated, 49 and 76 N m ratings; estimates); SCARA: joints 3 and 4 the 1FK2104-5AF; palletiser: joints 1 to 3 the 1FK2106-4AF on a 6SL3210-5HE15-0UF0, the flange the 1FK2104-5AF |

These are choices and design rules, not properties of a part, so they have no `[bounds]` (the swing's spring and damper
have theirs).

`effects.link_bending` (in all joint kit configs, acting on the arms only, the slides and the table refuse it on, as do the
crank-cam machines and the mover track, which have the key too; off as shipped) and `[link_bending]` (in the
arms' configs): each link from its joint to the next joint (the flange after the last) bends as a cantilever, in the
plane its joint turns it in; its own URDF mass spread along it, everything beyond at its tip. One-way each bend has two
modes, a Ritz pair over the static shapes under a tip force and a tip moment (its first within 0.48 % of the exact
beam's frequency, the static sag exact); two-way one coordinate, which the second shape follows, as exact in both. Signals `link.<n>.bend` (m, the first
mode's tip deflection), `link.<n>.bend_2` (one-way, the second mode's coordinate), `link.<n>.bend_static` and `link.<n>.bend_across_static` (two-way, the tip's static deflection beside the coordinate's, in and across the joint's plane), `link.<n>.bend_across`,
`link.<n>.bend_across_2` (m) and `link.<n>.twist` (rad) for the other directions. Estimates: cast aluminium. `effects.link_bending_reaction` (in the same configs, off as shipped;
acts only with `effects.link_bending`): the bending acts back on the joints, joints, gearboxes and links one coupled
system, the bending's energy and its damping (`power.link_bending`) in the machine's; off, the bending is one-way.

| Key | Unit | Meaning | Value, source |
| --- | --- | --- | --- |
| `outer_diameter_m` | m | Per joint, the link as a round tube: its outer diameter; 0 keeps the link rigid. A link along its joint's axis (the arm's base column) does not bend in that plane | arm 0, 0.14, 0.12, 0.1, 0.08, 0; SCARA 0.12, 0.1, 0, 0; estimates |
| `wall_m` | m | Per joint, the tube's wall | arm 0, 0.008, 0.008, 0.006, 0.005, 0; SCARA 0.008, 0.006, 0, 0; estimates |
| `youngs_modulus_pa` | Pa | E of all links: cast aluminium 7e10; bounds 6.5e10 to 7.2e10 | 7.0e10, estimate |
| `damping_ratio` | – | Of every link's mode; bounds 0.01 to 0.05 | 0.02, estimate |
| `directions` | – | The directions each link deflects in, each its first mode: `in_plane` (bending in the plane its joint turns it in), `out_of_plane` (bending across that plane), `torsion` (twisted about its length) | `["in_plane"]` |
| `shear_modulus_pa` | Pa | G of all links, read with `torsion`: cast aluminium 2.6e10; bounds 2.4e10 to 2.7e10 | 2.6e10, estimate |

## Slider-crank, rotary knife, flying saw, disc cam (`machine-crank-cam`)

Beside each machine's config in `crates/machine-crank-cam/config/` lies `<id>-cam.toml`, the same config (`common.toml`
and the machine's file) with `cam.run = true` and nothing else changed (a test keeps it so): a whole config that runs
the cam as its cycle, `sim-cli verdicts <id> --config crates/machine-crank-cam/config/<id>-cam.toml`.

What the eight machines of `machine-crank-cam` (slider-crank, rotary knife, flying saw, disc cam, toggle press with crank or screw, Geneva
drive, cam indexer) read beside `[motor]`, `[gearbox]`, `[drive]`, `[ratings]` and the rest (the
crank and the knife a `[joint]` as the rotary table's, the saw a `[slide]` and `[rack]` as the rack axis's). Formulas in
[mechanisms](mechanisms.md#crank-and-cam-mechanisms-machine-crank-cam). `effects.process_force` switches the press force and the
cuts (on in all three); `effects.frame_stretch` (in the crate's `common.toml`, read by the toggle presses alone, on) the
press frame's stretch under the press force.

| Key | Unit | Meaning | Mark |
| --- | --- | --- | --- |
| `crank.radius_m`, `rod.length_m` | m | Crank radius r and rod length l (l > r) | [estimate] |
| `crank.inertia_kgm2` | kg m² | The crank disc and shaft about their axis | [estimate], [bounds] |
| `crank.motion` | – | With `cam.run`: `"constant"` (one turn per stroke at constant speed) or `"cam"` (`[[cam.segment]]` or `cam.table_file`) | choice |
| `crank.strokes_per_min` | 1/min | The master's speed with `cam.run`: master periods per minute | choice |
| `rod.mass_kg`, `rod.crank_end_share` | kg, – | The rod's mass and the share of it at the crank pin (0 to 1); the rest moves with the slider | [estimate], [bounds] |
| `slider.mass_kg` | kg | The slider (ram) | [estimate], [bounds] |
| `slider.incline_deg` | ° | The guide from the crank towards the slider against the horizontal, −90 to 90 (−90: a ram below the crank) | choice |
| `mass.payload_kg` | kg | With `effects.payload`: the die on the ram, the knife bars at the knife's radius, the saw on the carriage | [estimate], [bounds] |
| `process.distance_m`, `process.force_n` | m, N | The press force over the ram's distance from the bottom dead centre, linear between the points, 0 outside them | [estimate] |
| `process.smoothing_m_s` | m/s | The press force fades in between this ram speed and twice it | choice |
| `ratings.rod_max_force_n`, `ratings.slider_guide_max_load_n`, `ratings.crank_bearing_max_load_n` | N | The verdicts `rod-force`, `slider-guide-load`, `crank-bearing-load` | [estimate] |
| `knife.radius_m`, `knife.inertia_kgm2`, `knife.knives` | m, kg m², – | Knife radius (the blade's tip), the roll's inertia, blades on the roll (a whole number) | [estimate], inertia [bounds] |
| `knife.sync_angle_deg` | ° | The synchronous zone ± about each cut (2 × it below the blade pitch) | choice |
| `knife.format_length_m` | m | Web per cut (more than the zone, 2 R α) | choice |
| `knife.transition_law`, `saw.return_law` | – | `"3-4-5"`, `"4-5-6-7"`, `"cycloid"` or `"harmonic"` | choice |
| `web.speed_m_s`, `material.speed_m_s` | m/s | The master's speed with `cam.run` | choice |
| `cut.angle_deg`, `cut.force_n` (knife) | °, N | The cut's force at the blade's tip over the angle from the cut | [estimate] |
| `cut.position_m`, `cut.force_n` (saw) | m, N | The cut's force on the carriage along the material over the way into the window | [estimate] |
| `saw.home_m` | m | Where the carriage waits; home + stroke within `slide.stroke_m` | choice |
| `saw.cut_length_m`, `saw.cut_window_m` | m | Material per cut, and the window the carriage runs with it while cutting; L > 2 v² / a + W | choice |
| `saw.sync_acceleration_m_s2` | m/s² | The mean acceleration to the material's speed (peak 1.5 times it) | choice |
| `cam.run` | true/false | The controller runs the cam as the cycle instead of `[[cycle.segment]]`. Off in the shipped configs | choice |
| `joint.stop_min_deg`, `joint.stop_max_deg` | ° | Optional, on the crank, the knife, the disc cam and the indexers, whose joint turns on and has no stops of its own (`joint.min_angle_deg`, `max_angle_deg` are the axis range the cycle and paths use; a cam runs the joint on past it and ramps it down there when taken away): end stops (`effects.hard_stops`, `joint.stop_stiffness_nm_rad`, `stop_damping_nm_s_rad`) at these angles, either alone; absent, none | choice |
| `indexer.stations` (Geneva drive, cam indexer) | – | The table's stations n, a whole number (at least 3 on the Geneva drive, 2 on the cam indexer): one index of 2π / n per turn of the driver | 6 in both, [estimate] |
| `indexer.crank_radius_m` (Geneva drive) | m | The crank's radius a to its pin; the wheel's centre distance C = a / sin(π / n). The index runs over (n − 2) / (2 n) of the driver's turn | 0.06, [estimate] |
| `indexer.index_angle_deg` (cam indexer) | ° | The cam's turn over which it moves the turret by the modified sine (VDI 2143), below 360; it holds the turret by its dwell ridge over the rest | 120, [estimate] |
| `indexer.roller_pitch_radius_m` (cam indexer) | m | The turret's rollers' pitch radius r_p: the contact force along the turret's tangent is the wheel's torque over it | 0.08, [estimate] |
| `indexer.driver_inertia_kgm2` | kg m² | The driver about its axis: the Geneva's crank with its pin and locking disc, the indexer's cam | Geneva 0.01 (bounds 0.008 to 0.012), cam 0.06 (0.03 to 0.12), [estimate] |
| `indexer.wheel_inertia_kgm2` | kg m² | The Geneva wheel or the turret with its rollers; it turns with the table's angle φ(θ), and the locking disc or the cam holds it in the dwell | Geneva 0.02, [derived]; cam 0.02 (bounds 0.015 to 0.025), [estimate] |
| `indexer.locking_play_rad` | rad | At least 0: the locking disc's (the dwell ridge's) play against the wheel; the index error in the dwell is half of it at `table.station_radius_m` (`table.index_error`) | Geneva 2e-4 (bounds 1e-4 to 3e-4), cam 5e-5 (2e-5 to 1e-4), [estimate] |
| `indexer.turns_per_min` | 1/min | The driver's speed with `cam.run` (one turn, one index, per master period) | 60 in both, choice |
| `table.inertia_kgm2` (indexers) | kg m² | The table with its fixtures, the parts apart | 0.49, [derived]: a steel plate of 400 mm and 25 mm |
| `table.station_radius_m` (indexers) | m | Where the parts (`mass.payload_kg`, 3 kg: six of 0.5 kg; bounds 2 to 4) sit; the radius the index error and the settling tolerance are measured at | 0.2, [estimate] |
| `table.stiffness_nm_rad`, `table.damping_ratio` (indexers) | N m/rad, – | The table's shaft against the held wheel: the mode the table rings in after each index, ω_n² = k / J (table and parts), damping ratio ζ; a passive joint of its own with `effects.table_twist` | Geneva 8e5 (bounds 4e5 to 1.6e6), cam 2e5 (1e5 to 4e5); 0.03 (0.01 to 0.06), [estimate] |
| `ratings.indexer_max_contact_force_n` (indexers) | N | Verdict `indexer-contact-force` (signal `indexer.contact_force`): the pin's or the roller's load | Geneva 1500 (a stud-type track roller of 22 mm), cam 2000 (a cam follower of 26 mm), [estimate] |
| `ratings.index_max_error_m` (indexers) | m | Verdict `index-accuracy` (signal `table.index_error`): the index error at the station radius in the dwell | 5e-5, [estimate] |
| `ratings.index_settling_tolerance_m` (indexers) | m | Required: the band at the station radius the table's ring has to settle into after an index (signal `table.settling_time`) | 1e-5, [estimate] |
| `ratings.index_max_settling_s` (indexers) | s | Verdict `index-settling`: how long the table may ring beyond that band after an index (15 % of the dwell at 60 indexes a minute) | 0.1, [estimate] |
| `indexer.cam_radius_m` (cam indexer) | m | Optional: the cam's radius where the rollers touch. With it the contact force along the normal is the tangential force over cos α, tan α = r_p φ' / R_c (signal `indexer.pressure_angle`); absent, α = 0. 0.10 in the shipped config (bounds 0.08 to 0.125): the peak contact force 2.1 % more | [estimate] |
| `effects.table_twist` (the two indexers) | true/false | The table's twist on its shaft is a passive joint of its own, so the ring acts back on the driver (signal `table.twist`, the index error adds it, its damper's loss `power.table_twist`); off: the ring is worked out beside the dynamics (the same ring to 0.2 %). Its mode is among the machine's modes (`sim-cli modes`). Off as shipped; the other crank-cam machines refuse it on | choice |
| `cam.ramp_s` | s | The master's sin² ramp from rest to speed and back | choice |
| `cam.table_file` (crank) | – | A CSV cam table (master, slave[, slope], a header and `#` lines skipped; the last row closes the period); `""`: the segments | choice |
| `[[cam.segment]]` `master`, `slave`, `law` (crank) | rad | One segment: master span, slave rise, law (`linear`, `dwell`, `3-4-5`, `4-5-6-7`, `cycloid`, `harmonic`) | choice |
| `disc.base_radius_m` (disc cam) | m | The disc's base circle r_b, where the follower stands at lift 0 | [estimate] |
| `disc.inertia_kgm2` (disc cam) | kg m² | The disc and its shaft about their axis | [estimate], [bounds] |
| `disc.turns_per_min` (disc cam) | 1/min | The disc's speed with `cam.run` (its master turns it one turn per period) | choice |
| `disc.table_file`, `[[disc.segment]]` `master`, `slave`, `law` (disc cam) | rad, m | The lift law over one turn of the disc: as `[cam]`'s table or segments; the spans add up to 2 pi, the rises to 0 | choice |
| `follower.mass_kg` (disc cam) | kg | The follower, its slide and roller, the tool on it apart (`mass.payload_kg`) | [estimate], [bounds] |
| `follower.roller_radius_m`, `follower.offset_m` (disc cam) | m | The roller's radius, and the follower's axis off the disc's centre (lowers the pressure angle on the rise where positive) | [estimate] |
| `follower.spring_n_m`, `follower.spring_preload_n` (disc cam) | N/m, N | The return spring that holds the roller on the disc, and its force at the base circle | [estimate], [bounds] |
| `effects.follower_lift_off` (disc cam) | true/false | The follower may leave the disc: its gap g to the cam is a passive joint, the contact a one-sided spring and damper (compression only, so the force on the disc is never negative), the guide's friction acts; the damper's and the friction's power is the loss `power.follower_contact`; signals `follower.gap` (negative: pressed in), `follower.off_disc` (the contact carries nothing). Off as shipped: the roller stays on the disc; the other crank-cam machines refuse it on | choice |
| `follower.roller_width_m`, `follower.contact_damping_ratio` (disc cam, with `effects.follower_lift_off`) | m, – | The roller's width for its steel line contact (Palmgren: d = 3.84e-5 Q^0.9 / l^0.8, mm and N; 0.014, a stud-type track roller of 30 mm, bounds 0.012 to 0.016) and the damper as a share of critical damping with the follower's mass and the contact's stiffness at its depth (0.5, bounds 0.3 to 0.7) | [estimate] |
| `follower.guide_friction_n` (disc cam, with `effects.follower_lift_off`) | N | The guide's Coulomb friction against the follower's speed (tanh over 1 mm/s; bounds 2 to 10) | [estimate] |
| `ratings.disc_max_contact_force_n`, `ratings.disc_max_pressure_angle_deg` (disc cam) | N, ° | The verdicts `disc-contact-force` (the roller's load) and `disc-pressure-angle` (30° for a translating follower) | [estimate] |
| `toggle.upper_link_m`, `toggle.lower_link_m` (toggle press) | m | The links between the top pivot and the knee, and the knee and the ram (lower ≥ upper) | [estimate] |
| `toggle.upper_link_mass_kg`, `toggle.lower_link_mass_kg`, `toggle.lower_link_knee_share` (toggle press) | kg, kg, – | The links' masses (the upper a uniform bar about its pivot) and the share of the lower one at the knee; the rest moves with the ram | [estimate], masses [bounds] |
| `toggle.trunnion_distance_m`, `toggle.travel_at_dead_centre_m` (`toggle-press-screw`) | m | The screw's trunnion from the stretched knee, level with it; the nut's travel from its end stop where the links stand stretched (≤ `slide.stroke_m`) | [estimate] |
| `toggle.nut_mass_kg` (`toggle-press-screw`) | kg | The nut with its pin block, moving with the knee | [estimate], [bounds] |
| `toggle.screw_swing_mass_kg`, `toggle.screw_swing_centre_m`, `toggle.screw_swing_inertia_kgm2` (`toggle-press-screw`) | kg, m, kg m² | What swings on the trunnion (motor, coupling, housing, screw): mass, centre along the screw (negative behind the trunnion), inertia about the trunnion (≥ mass · centre²) | [estimate], [bounds] |
| `toggle.strokes_per_min` (`toggle-press-screw`) | 1/min | With `cam.run`: the master's speed, strokes per minute | choice |
| `[screw]`, `[slide]`, `[axis.nut]` (`toggle-press-screw`) | – | The ball screw, the nut's travel with its friction and end stops, and its limits, as the screw axis's `[screw]`, `[slide]` and `[axis.x]`; the shaft must reach the nut at the end of its stroke | [estimate], [bounds] |
| `crank.angle_at_dead_centre_deg` (toggle press) | ° | The crank's angle from the rod where the links stand stretched, the rod level there (0 to 180, 0 excluded): 90 across the rod, towards 180 in line with it | [estimate] |
| `rod.mass_kg`, `rod.crank_end_share` (toggle press) | kg, – | As the slider-crank's; the rest moves with the knee | [estimate], [bounds] |
| `ram.mass_kg` (toggle press) | kg | The ram on its gibs, the die apart (`mass.payload_kg`) | [estimate], [bounds] |
| `frame.stretch_stiffness_n_m` (toggle press) | N/m | With `effects.frame_stretch`: the frame between the top pivot and the bed under the press force, a spring in series with the part | [estimate], [bounds] |
| `process.distance_m`, `process.force_n`, `process.smoothing_m_s` (toggle press) | m, N, m/s | The press force over the ram's height above the bottom dead centre; it acts while the ram moves down or stands and fades out over the smoothing speed as it rises | [estimate], choice |
| `ratings.rated_press_force_n` (toggle press) | N | The press's rated force, what frame and links are built for: the verdict `press-capacity` holds the press force within min(it, the crank's torque over x') | [estimate] |
| `ratings.link_max_force_n`, `ratings.rod_max_force_n`, `ratings.frame_max_deflection_m` (toggle press) | N, N, m | The verdicts `upper-link-force` and `lower-link-force` (links and pins), `rod-force`, `frame-deflection` | [estimate] |

All four have `[axis.crank]`, `[axis.knife]`, `[axis.x]` or `[axis.disc]` with `max_velocity_*`, `max_acceleration_*` and
`max_jerk_*` as every machine; with `cam.run` the cam's peaks at the master's speed are checked against them when the
config is applied (`limit-cam-speed`, `limit-cam-acceleration`, `limit-cam-jerk`) and judged as verdicts of the cycle
(`cam-speed`, `cam-acceleration`, `cam-jerk`, per slave axis). A new master speed under a running cam (another
`web.speed_m_s`, say) ramps the master from its speed to the new one over `cam.ramp_s` by the same sin² ramp, from where
it stands.

## Hexapod

The hexapod's config ([`machine-hexapod/default.toml`](../crates/machine-hexapod/default.toml)) has the tables of the
ball screw axis (`[parts]`, `[effects]`, `[thermal]`, `[thermal_feedback]`, `[profile]`, `[sim]`, `[screw]`, `[gearbox]`
here a coupling of ratio 1, `[motor]`, `[drive]`, `[ratings]`, `[bounds]`, `[start]`, `[[cycle.segment]]`) with the same
meanings; one motor, coupling, screw and drive per leg, all alike. The screw is a 25 x 10 (`lead_m` 0.01, `length_m`
0.35, estimates, bounded as the axis's); `drive.velocity_kp_nm_s_rad` 0.32. On 26 December the minimum over
2,124 motor checks was 57.62° and 6.96 dB. The sweep includes each bound, the eight combinations of axial damping,
nut stiffness and platform mass, cycle stop poses, and runs with and without friction. At the previous gain of 0.36,
leg 5 gave 5.03 dB when three low limits coincided. The nominal dwell error rose from 1.273 to 1.405 µm.
`profile.vertical_axis` "z". The tool pose, `start.pose` and the targets are x, y, z (m), rx,
ry, rz (rad, a rotation vector); `[axis.x]`, `[axis.y]`, `[axis.z]` take `max_velocity_m_s`, `max_acceleration_m_s2`,
`max_jerk_m_s3` (0.2, 3, 100, estimates), `[axis.rx]`, `[axis.ry]`, `[axis.rz]` the same in rad (0.8, 10, 400,
estimates). Its own effect: `rotor_gyroscopic` (off as shipped, since on it moves the default cycle's peak torques by up to 0.034 %; each leg's rotor, spinning along its leg, turns with it and pushes the platform by the couple F = J i q' (u × u') / L at its joint, which does no work; off, the spin is in the frame's momentum only; a config without the key has it off). Effects as on the ball screw axis: `joint_elasticity` (each leg's coupling, screw, nut and bearings
stretch; off: the rigid reference model), `joint_friction` (the rod's guide and the nut's preload), `hard_stops` (the
legs' stroke ends), the gearbox and motor effects; shipped as there. Its own keys (all estimates; the masses and the
legs' friction bounded):

| Key | Unit | Meaning | Value |
| --- | --- | --- | --- |
| `hexapod.base_radius_m` | m | Circle of the base joints | 0.4 |
| `hexapod.base_half_angle_deg` | ° | A base pair's joints sit at 120 k ± this | 15 |
| `hexapod.platform_radius_m` | m | Circle of the platform joints (also the length the condition number weighs turns by) | 0.2 |
| `hexapod.platform_half_angle_deg` | ° | A platform pair's joints sit at 120 k ± (60 − this) | 10 |
| `leg.closed_length_m` | m | A leg retracted, joint to joint | 0.45 |
| `leg.stroke_m` | m | Its stroke (the joint's range, its stops) | 0.2 |
| `leg.friction_coulomb_n`, `friction_viscous_n_s_m`, `friction_smoothing_m_s` | N, N s/m, m/s | The rod's guide and seal (`effects.joint_friction`), plus the nut's preload drag | 20, 60, 0.002 |
| `leg.stop_stiffness_n_m`, `stop_damping_n_s_m` | N/m, N s/m | Buffers at the stroke's ends (`effects.hard_stops`) | 2e6, 2000 |
| `leg.mass_kg` | kg | A leg: body, motor, rod and nut | 4 |
| `leg.platform_share` | – | The share of it that is the rod part on the platform joint; the rest is the body part on the base joint | 0.3 |
| `leg.base_part_centre_m`, `leg.base_part_inertia_kgm2` | m, kg m² | The body part: its centre's distance from the base joint along the leg, its inertia about the centre across the leg (the part swings with the leg; 0, 0: no swing) | 0.1, 0.058, estimates, bounded |
| `leg.platform_part_centre_m`, `leg.platform_part_inertia_kgm2` | m, kg m² | The rod part: its centre's distance from the platform joint towards the base, its inertia about the centre across the leg (0, 0: a point at the joint) | 0.175, 0.012, estimates, bounded |
| `mass.platform_kg` | kg | The platform | 25 |
| `mass.platform_inertia_kgm2` | kg m² | Its inertia about its centre, x, y, z (the legs' parts are separate bodies) | 0.4, 0.4, 0.7 |
| `mass.payload_kg` | kg | Payload at the centre (`effects.payload`) | 30 |
| `mass.payload_inertia_kgm2` | kg m² | The payload's inertia about the platform centre, x, y, z (platform frame; turns with the platform; with `effects.payload`). 0: a point mass | 0, 0, 0 |
| `workspace.tool_min`, `tool_max` | m, rad | The tool's box, the axes' ranges | −0.06, −0.06, 0.44, −0.08, −0.08, −0.12 to 0.06, 0.06, 0.54, 0.08, 0.08, 0.12 |
| `workspace.max_joint_angle_deg` | ° | Steepest leg against the base's or the platform's normal; beyond: `error-hexapod-joint-angle` | 40 |
| `workspace.max_condition_number` | – | Of the Jacobian, turns weighed by the platform radius; beyond: `error-hexapod-singularity` | 20 |

## Tripod

The tripod's config ([`machine-tripod/default.toml`](../crates/machine-tripod/default.toml)) has the hexapod's tables
with the same meanings, one motor, coupling, screw and drive per leg, all alike: the screw a Hiwin 20-10K3-FDC
(catalogue: diameters, lead, load ratings, nut stiffness, d n; `length_m` 0.35 and the rest estimates), the motor a
1FK2104-4AF on an S210 6SL3210-5HE10-4UF0 (catalogue; its winding derived from the catalogue's
short-circuit braking table, the current loop at 0.25 ms), the coupling 6000 N m/rad (estimate);
`drive.velocity_kp_nm_s_rad` 0.03 (`sim-cli margins tripod`, against the legs' axial modes damped through the nut:
at least 57.6° and 19.14 dB at the cycle's poses, 48.9° and 18.43 dB across the bounds (27 December 2026); friction off,
on 28 November, before the rotors had their brakes, 57.7° and 12.54 dB, across the bounds 36.3° and 10.64 dB; 0.1 left
6.9° and 2.20 dB). The cycle carries the part through its three tilts and puts it off at the level pose. The tool pose,
`start.pose` and the targets are z (m), rx, ry (rad: R = Rx(rx) Ry(ry) Rz(g), the turn g dependent); `[axis.z]` takes
`max_velocity_m_s`, `max_acceleration_m_s2`, `max_jerk_m_s3` (0.2, 2, 50, estimates), `[axis.rx]`, `[axis.ry]` the same in
rad (0.5, 5, 200, estimates); `profile.vertical_axis` "z". Its own keys and those that differ from the hexapod's (all
estimates; the masses, the legs' friction and force bounded):

| Key | Unit | Meaning | Value |
| --- | --- | --- | --- |
| `tripod.base_radius_m` | m | Circle of the base joints (revolute about its tangent), at 0, 120, 240° | 0.3 |
| `tripod.platform_radius_m` | m | Circle of the platform joints (spherical), at the same angles; also the length the condition number weighs tilts by | 0.2 |
| `leg.closed_length_m`, `stroke_m` | m | A leg retracted, joint to joint; its stroke (the joint's range, its stops) | 0.45, 0.2 |
| `leg.friction_coulomb_n`, `friction_viscous_n_s_m`, `friction_smoothing_m_s` | N, N s/m, m/s | The rod's guide and seal (`effects.joint_friction`), plus the nut's preload drag | 15, 40, 0.002 |
| `leg.stop_stiffness_n_m`, `stop_damping_n_s_m` | N/m, N s/m | Buffers at the stroke's ends (`effects.hard_stops`) | 2e6, 2000 |
| `leg.mass_kg`, `platform_share` | kg, – | A leg: body, motor, rod and nut; the share that is the rod part on the platform joint (the rest is the body part on the base joint) | 3, 0.3 |
| `leg.base_part_centre_m`, `leg.base_part_inertia_kgm2` | m, kg m² | The body part: its centre's distance from the base joint along the leg, its inertia about the centre across the leg (the part swings with the leg; 0, 0: no swing) | 0.1, 0.044, estimates, bounded |
| `leg.platform_part_centre_m`, `leg.platform_part_inertia_kgm2` | m, kg m² | The rod part: its centre's distance from the platform joint towards the base, its inertia about the centre across the leg (0, 0: a point at the joint) | 0.175, 0.0092, estimates, bounded |
| `leg.max_force_n` | N | The feed force the cylinder allows; judged by `tripod-leg-force` | 1500 |
| `mass.platform_kg`, `platform_inertia_kgm2` | kg, kg m² | The platform; its inertia about its centre, x, y, z (the legs' parts are separate bodies) | 20; 0.35, 0.35, 0.65 |
| `mass.payload_kg` | kg | Payload (`effects.payload`) | 40 |
| `mass.payload_offset_m` | m | Its centre in the platform frame, from the platform centre | 0.05, 0, 0.1 |
| `mass.payload_inertia_kgm2` | kg m² | Its inertia about its centre, x, y, z (platform frame) | 0.6, 0.6, 0.6 |
| `workspace.tool_min`, `tool_max` | m, rad | The tool's box (z, rx, ry), the axes' ranges; the forward kinematics starts at its centre (tilts within ±1 rad) | 0.5, −0.2, −0.2 to 0.58, 0.2, 0.2 |
| `workspace.max_revolute_angle_deg` | ° | A leg's swing at its base joint from the base's normal; beyond: `error-tripod-revolute-angle`, judged by `tripod-revolute-angle` | 30 |
| `workspace.max_cone_angle_deg` | ° | A leg against the platform's normal at its spherical joint; beyond: `error-tripod-cone-angle`, judged by `tripod-cone-angle` | 35 |
| `workspace.max_condition_number` | – | Of the Jacobian, tilts weighed by the platform radius; beyond: `error-tripod-singularity` | 5 |
| `ratings.parasitic_tolerance_m` | m | The pose's error against the pure tilt (`platform.pose_error`) the cycle may reach; judged by `tripod-parasitic`, left out: not judged | 0.005 |

## Hexapod with rotary actuators

The config of `hexapod-rotary` ([`machine-hexapod-rotary/default.toml`](../crates/machine-hexapod-rotary/default.toml))
has the tables of the delta picker D3 for its drives (`[parts]`, `[effects]`, `[thermal]`, `[thermal_feedback]`,
`[profile]`, `[sim]`, `[joint]` for each crank's bearing and stops, `[gearbox]`, `[motor]`, `[drive]`, `[ratings]`,
`[bounds]`, `[base]`, `[brake]`) with the same meanings; one motor, gearbox and drive per crank, all alike: the
1FT2104-5AF on an S210 6SL3210-5HE10-8UF0 and the SP100-04-50 (ratio 50, 106570 N m/rad, 0.54 kg cm² at the input,
catalogue; backlash 2.25 arcmin, estimate). `drive.velocity_kp_nm_s_rad` 0.090 (37.19° and 9.75 dB minimum over 4512 rows of the single bounds and joint extremes of gearbox damping, crank inertia and platform mass, 26 December 2026), `velocity_tn_s` 0.05; `profile.vertical_axis` "z". The tool pose, `start.pose` and the
targets are x, y, z (m), rx, ry, rz (rad, a rotation vector), as on the hexapod; `[axis.x]` to `[axis.z]` 0.3 m/s,
4 m/s², 40 m/s³, `[axis.rx]` to `[axis.rz]` 0.6 rad/s, 5 rad/s², 100 rad/s³ (estimates; the linear jerk reaches the acceleration in
0.1 s, a swing of the platform's lowest mode on the gearboxes, some 10 Hz). `joint.min_angle_deg`,
`max_angle_deg` are the cranks' stops (−100, 50; the working range needs −92 to 38). `no_load_torque_nm` 0.5 is an estimate (no catalogue figure for
this ratio). Its own keys (all estimates; the masses bounded):

| Key | Unit | Meaning | Value |
| --- | --- | --- | --- |
| `platform.base_radius_m` | m | Circle of the crank axes' centres | 0.5 |
| `platform.base_half_angle_deg` | ° | A base pair's crank axes sit at 120 k ± this | 5 |
| `platform.platform_radius_m` | m | Circle of the platform joints (also the length the condition number weighs turns by) | 0.3 |
| `platform.platform_half_angle_deg` | ° | A platform pair's joints sit at 120 k ± (60 − this) | 5 |
| `crank.length_m` | m | Crank, axis to the ball joint's centre | 0.2 |
| `crank.axis_turn_deg` | ° | Each crank axis (horizontal) is the base radius turned by ± this, mirrored in a pair | 30 |
| `crank.branch` | – | `"out"`: the closed form's minus root, the tip away from the pair's partner; `"in"`: the plus root | "out" |
| `crank.mass_kg`, `cg_m`, `inertia_kgm2` | kg, m, kg m² | The crank's mass, its centre of mass from the axis, its inertia about the axis | 2, 0.08, 0.02 |
| `rod.length_m` | m | Rod, ball joint to ball joint | 0.55 |
| `rod.mass_kg` | kg | A rod with its ball joints, taken as a uniform rod (a sixth at each end, two thirds at its middle) | 0.4 |
| `rod.outer_diameter_m`, `wall_m`, `youngs_modulus_pa` | m, m, Pa | The rod's tube, for its Euler load π² E I / L² | 0.02, 0.002, 7e10 |
| `mass.platform_kg`, `platform_cg_m`, `platform_inertia_kgm2` | kg, m, kg m² | The platform, its centre of mass (platform frame, from the joints' centre) and its inertia about it, x, y, z | 35, (0, 0, 0.05), (1.5, 1.5, 2.8) |
| `mass.payload_kg`, `payload_cg_m`, `payload_inertia_kgm2` | kg, m, kg m² | The payload (`effects.payload`), as the platform | 80, (0, 0, 0.3), (5, 5, 2) |
| `workspace.tool_min`, `tool_max` | m, rad | The tool's box, the axes' ranges | −0.08, −0.08, 0.34, −0.15, −0.15, −0.2 to 0.08, 0.08, 0.46, 0.15, 0.15, 0.2 |
| `workspace.min_dead_centre_margin_deg` | ° | Least angle of a crank from its dead centre; nearer: `error-rss-dead-centre` | 10 |
| `workspace.crank_joint_max_angle_deg`, `platform_joint_max_angle_deg` | ° | The ball joints' limits: the rod out of the crank's plane, against the platform's normal; beyond: `error-rss-ball-joint`; also the verdicts' limits | 35, 40 |
| `workspace.min_rod_clearance_m` | m | Least distance between two rods' axes; nearer: `error-rss-rods-cross` | 0.03 |
| `workspace.min_body_clearance_m` | m | Least distance of a rod's axis from the platform's and the base's hexagon edges (the edges at its own joints apart); nearer: `error-rss-rods-cross-body`; 0: no check | 0.02, choice |
| `workspace.max_condition_number` | – | Of the inverse Jacobian, turns weighed by the platform radius; beyond: `error-rss-singularity` | 30 |
| `ratings.crank_dead_centre_margin_deg` | ° | Verdict `crank-dead-centre`: the rod's angle from the crank's tangent at most 90° less this | 20 |
| `ratings.rod_buckling_safety_factor` | – | Verdict `rod-buckling`: the rod's compression at most its Euler load over this | 3 |

## Cable robots

The configs of `cable-planar` and `cable-spatial` ([`machine-cable-robot/config/`](../crates/machine-cable-robot/config/),
`common.toml` and the machine's own file) have the tables of the ball screw axis but `[screw]` and `[slide]`, with
`[gearbox]` a planetary gearbox 5:1 at each winch (Siemens NRB080, catalogue: 0.98, 7 arcmin, 34377.5 N m/rad, bounded) and
`profile.vertical_axis` "z". The tool pose is x, z (m) for the planar one, x, y, z (m), rx, ry, rz (rad, a rotation
vector) for the spatial one; the `[axis.<id>]` tables as on the hexapod (planar 1.5 m/s, 10 m/s², 500 m/s³; spatial 1,
8, 400 and 1 rad/s, 10, 400; estimates). `ratings.settling_tolerance_m` is 0.3 mm (planar) and 1 mm (spatial), a
requirement of their size (estimate). Effects:

| Switch | Default | What it models |
| --- | --- | --- |
| `cable_stretch` | on | The cables stretch (EA / l) and go slack, each winch's gearbox twists: platform, drums and rotors are bodies of their own. **Off selects the rigid reference model**: the cables keep their length, the motors turn with them |
| `cable_damping` | on | With `cable_stretch`: the cables' material damping, `cable.specific_damping_n_s` / l |
| `cable_inertia` | off | With `cable.mass_per_m_kg`: the cable runs along itself at the drum's speed, all of `winch.capacity_m` a mass at the cable beside the drum's J / r², and each straight span swings across itself with its anchor, ρ l_f / 3 (1 − u uᵀ) there with its velocity terms; in the frame's momentum the cable on the drum turns with it (the paid-out cable's momentum left out, as its mass is) |
| `winch_friction` | on | Friction of the winches' bearings and the pulleys, at the cable |

The gearbox, motor and drive effects as on every machine (`hard_stops`: an empty and a full drum). Own keys (all
estimates, values planar / spatial; bounded where they are a part's property):

| Key | Unit | Meaning | Value |
| --- | --- | --- | --- |
| `platform.spatial` | – | Six degrees of freedom; off: a point in the x-z plane (no `anchors_m`, `inertia_kgm2`) | false / true |
| `platform.mass_kg` | kg | The carriage or platform | 3 / 4 |
| `platform.payload_kg` | kg | Payload, a point mass at the centre (`effects.payload`) | 2 / 4 |
| `platform.inertia_kgm2` | kg m² | Spatial: its inertia about its centre, x, y, z | – / 0.03, 0.03, 0.05 |
| `platform.anchors_m` | m | Spatial: each cable's anchor on the platform, in its frame (the planar one's meet at its centre) | – / the corners of 200 x 200 x 100 mm |
| `frame.exits_m` | m | Each cable's pulley, where the cable runs onto it (the swivel point); 4 or 8 entries, one per winch and motor | the corners of 2 x 1.6 m / of 2 x 1.6 x 1.8 m |
| `frame.winch_directions` | – | The direction from each pulley to its winch (its swivel axis); the pulley faces the frame's centre at rest | up for the top pulleys, down for the bottom ones |
| `frame.run_lengths_m` | m | With `effects.cable_inertia`: how far each drum sits from its pulley's swivel point along the winch's direction (one per cable). The run's cable runs at the drum's speed, the cable paid out is lifted from the drum's height to the pulley's (ρ g h l, h = −r a_z), and the frame carries the cables' mass and momentum. Replaces `winch.drop_m` (until 22 November) | 0.15 each, estimate |
| `frame.winch_spin_axes` | – | The axis each winch's drum and rotor turn about (one row per cable): their spin (J w) is in the frame's load. Empty: horizontal and square to the cable's direction at the winch | [] |
| `pulley.radius_m` | m | The pulleys' radius | 0.025 / 0.03 |
| `cable.ea_n` | N | The cable's EA: a cable of free length l is a spring of EA / l | 1e5 / 3e5 |
| `cable.specific_damping_n_s` | N s | Its damping times its free length: c = this / l (`effects.cable_damping`) | 60 / 150 |
| `cable.breaking_load_n` | N | Its breaking load | 4000 / 10000 |
| `cable.safety_factor` | – | The band's top is the breaking load over this (the rating of `cable-max-tension`) | 10 |
| `cable.min_tension_n` | N | The band's bottom, the least tension that keeps a cable taut (`cable-min-tension`); with the top, the band the time-optimal plan keeps each cable's tension within (`profile.tension_reserve` of the room) | 10 / 20 |
| `cable.reference_tension_n` | N | The pretension the distribution keeps the tensions nearest to | 120 / 250 |
| `cable.mass_per_m_kg` | kg/m | The cable's own mass: half the weight of its free span hangs on the platform, and the cable sags (its stiffness Ernst's modulus E / (1 + (w l_h)² E A / (12 T³)), see the mechanisms); 0 or left out: both left out | 0.003 / 0.010 |
| `winch.drum_radius_m` | m | The drum's radius: the lever behind the gearbox | 0.025 / 0.03 |
| `winch.drum_inertia_kgm2` | kg m² | The drum's inertia | 2e-4 / 4e-4 |
| `winch.capacity_m` | m | The cable a drum holds: its stops at 0 and here | 5 |
| `winch.friction_coulomb_n`, `friction_viscous_n_s_m`, `friction_smoothing_m_s` | N, N s/m, m/s | Bearings and pulley at the cable (`effects.winch_friction`) | 2, 1 / 3, 2; 0.002 |
| `winch.stop_stiffness_n_m`, `stop_damping_n_s_m` | N/m, N s/m | The stops (`effects.hard_stops`) | 1e6, 1000 |
| `workspace.tool_min`, `tool_max` | m, rad | The tool's box, the axes' ranges; poses in it outside the wrench-feasible workspace are refused (`error-cable-wrench-infeasible`) | −0.6, 0.3 to 0.6, 1.3 / −0.4, −0.3, 0.8, −0.035 (each turn) to 0.4, 0.3, 1.4, 0.035 |

## Wafer handler

The wafer handler's config ([`machine-wafer-handler/default.toml`](../crates/machine-wafer-handler/default.toml)) has the
tables every machine has (`[sim]`, `[parts]`, `[motor]`, `[gearbox]`, `[thermal]`, `[thermal_feedback]`, `[drive]`,
`[ratings]`, `[profile]`, `[brake]`, `[base]`, `[bounds]`, `[start]`, `[[cycle.segment]]`) and the effects of the drives
and the controller. Motors 1 (the column's turn) and 2 (the upper arm) share `[motor]`, `[gearbox]` and `[drive]`; motor
3 (the lift) has its coupling in `[gearbox.3]` and its velocity loop in `[drive.3]`. The tool pose, `start.pose` and the
cycle's targets are (r, theta, z): the wafer centre's distance from the column's axis (m), the effector's direction (rad),
the lift (m). Its own keys:

| Key | Unit | Meaning | Value, source |
| --- | --- | --- | --- |
| `effects.joint_elasticity` | | The gearboxes of motors 1 and 2 and the Z stroke's coupling and screw twist (two bodies per joint; the column rings on its screw and coupling at 321 Hz with the rotor held); off, the rigid model | true |
| `effects.band_elasticity` | | The bands in the links stretch: the forearm and the effector on the bands' springs; off, rigid bands | true |
| `geometry.link_m` | m | Both links' length, shoulder to elbow and elbow to wrist (equal, or the bands would not keep the wrist on the radial line) | 0.32, estimate |
| `geometry.effector_m` | m | The effector's length from the wrist to the wafer centre | 0.18, estimate |
| `workspace.min_reach_m`, `max_reach_m` | m | The r axis's range; both must lie within the upper arm's stops and the condition number | 0.04, 0.78, choice |
| `workspace.max_condition_number` | | Targets where 1 / sin(phi) passes this are refused (near the full extension) | 5, choice |
| `mass.column_inertia_kgm2` | kg m² | What turns with the column: its head, motor 2 and its gearbox, the shoulder pulley | 0.05 (bounds 0.03 to 0.08), estimate |
| `mass.upper_arm_kg`, `mass.upper_arm_inertia_kgm2`, `mass.upper_arm_centre_m` | kg, kg m², m | The upper arm's mass, inertia about its own centre (a uniform bar, m L² / 12) and the centre's distance from the shoulder | 1.5 (bounds 1.2 to 1.8), 0.0128, 0.16, estimates |
| `mass.forearm_kg`, `mass.forearm_inertia_kgm2`, `mass.forearm_centre_m` | kg, kg m², m | The forearm's, the centre's distance from the elbow | 1.2 (bounds 0.9 to 1.5), 0.01024, 0.16, estimates |
| `mass.effector_kg`, `mass.effector_inertia_kgm2`, `mass.effector_centre_m` | kg, kg m², m | The effector's (fork, pads, wrist pulley), the centre's distance from the wrist | 0.4 (bounds 0.3 to 0.6), 0.004, 0.12 (bounds 0.1 to 0.14), estimates |
| `mass.payload_kg`, `payload_inertia_kgm2` | kg, kg m² | The wafer, its centre at `geometry.effector_m`, and its inertia about its axis | 0.1276, 1.4355e-3: 300 mm, 775 µm of silicon, catalogue (SEMI M1) |
| `elbow_band.pulley_radius_m` | m | The band in the upper arm: the elbow pulley's radius (the shoulder pulley's is twice it) | 0.03, estimate |
| `wrist_band.pulley_radius_m` | m | The band in the forearm: the wrist pulley's radius (the elbow pulley's is half of it) | 0.035, estimate |
| `elbow_band.`, `wrist_band.span_stiffness_n_m` | N/m | A span's stiffness, E A over its length | 9.4e5 (0.15 × 10 mm spring steel over 0.32 m), estimate |
| `elbow_band.`, `wrist_band.span_damping_n_s_m` | N s/m | A span's damping, while it holds tension | 750 (about 5 % of critical on the forearm's mode), estimate |
| `elbow_band.`, `wrist_band.pretension_n` | N | Each span's tension at rest; a span goes slack once k s passes it | 150, estimate |
| `wafer.hold` | | `"pads"` (friction, the wafer's weight), `"vacuum"` (vacuum pads) or `"edge"` (an edge grip), for `wafer-slip` | `"pads"` |
| `wafer.friction_coefficient` | | The pads' friction on the wafer | 0.3, estimate |
| `wafer.vacuum_area_m2`, `vacuum_pa` | m², Pa | With `"vacuum"`: the pads' area and vacuum, A p pressing the wafer on | 3e-4, 6e4, estimates |
| `wafer.edge_grip_acceleration_m_s2` | m/s² | With `"edge"`: the in-plane acceleration the grip holds | 9.81, estimate |
| `joint.*` | | The column's joint: friction, stops at ±200° | estimates |
| `[joint.2]` | | The upper arm's stops over `[joint]`: `min_angle_deg`, `max_angle_deg` from the radial line; between 0 and 180 degrees | 10, 110, estimates |
| `z_axis.carriage_kg` | kg | What the screw lifts besides the links, the effector and the wafer (the column, motors 1 and 2) | 8, estimate |
| `slide.*`, `screw.*` | | The lift's guides (0.3 m stroke) and ball screw (16 x 10), as for the screw axis | estimates |
| `axis.r.*`, `axis.theta.*`, `axis.z.*` | | The axes' limits; `axis.theta.min_angle_deg`, `max_angle_deg` the turn's range | 0.8 m/s, 1.5 m/s², 15 m/s³; ±190°, 4 rad/s, 36 rad/s², 360 rad/s³ (the turn at r = 0.05 m); 0.25 m/s, 2 m/s², 40 m/s³; sized against `wafer-slip` |
| `ratings.wafer_slip_safety_factor` | | The hold at rest over this is the limit of `wafer-slip` | 1.2, estimate |
| `ratings.direction_tolerance_rad` | rad | `effector-direction`: how far the effector may turn out of its radial line while it dwells | 5e-4, estimate |
| `ratings.band_max_pretension_share` | | `elbow-band-slack`, `wrist-band-slack`: the most a span may lose or gain of its pretension | 0.5, estimate |
| `ratings.settling_tolerance_m`, `settling_tolerance_rad` | m, rad | The hand-off: the wafer centre's r and z, and theta | 1.5e-4, 2e-4, estimates |

Without `effects.gravity` the pads hold nothing (`wafer-slip`'s limit 0) and the Z motor holds nothing either.

## Winder with dancer (`machine-winder`)

The winder's config ([`machine-winder/default.toml`](../crates/machine-winder/default.toml)) has the common tables
(`[parts]`, `[effects]`, `[thermal]`, `[thermal_feedback]`, `[profile]`, `[sim]`, `[base]`, `[brake]`, `[motor]`,
`[drive]`, `[ratings]`, `[bounds]`, `[start]`, `[[cycle.segment]]`) with the same meanings; both rolls have the same
motor, gearbox (`gearbox.ratio`, `inertia_at_input_kgm2`, `efficiency`, `efficiency_torque_nm`, `no_load_torque_nm`,
`no_load_speed_rpm`) and drive. Its one axis is the line position, `[axis.web]` (`max_velocity_m_s` the line speed,
`max_acceleration_m_s2`, `max_jerk_m_s3`), over the stretch of the roll `roll.run_from_m` to `run_from_m + run_m` (0 has
the unwind full, the roll's capacity π (r_f² − r_c²) / h the rewind). A cycle segment's `payload` hangs the weight on the
dancer (`true`) or takes it off. Model in [model-reference.md](model-reference.md#winder-with-dancer). Its own keys:

| Key | Unit | Meaning | Shipped |
| --- | --- | --- | --- |
| `effects.web_stretch` | true/false | The web's spans stretch, carry their strain and go slack (off: the rigid model, an inextensible web) | true |
| `effects.web_damping` | true/false | The web's material damping, `web.damping_time_s` | true |
| `effects.dancer_friction` | true/false | The dancer slide's and its roller's friction | true |
| `effects.tension_taper` | true/false | The tension setpoint falls over the rewind's radius by `web.taper` | true |
| `effects.gearbox_efficiency`, `gearbox_drag`, `motor_friction`, `hard_stops` (the dancer's end stops), `holding_brake`, `brake_delay`, `gravity`, `payload` | true/false | As on every machine; with `thermal_feedback` the gearboxes' efficiency and drag follow their temperature | true; `gearbox_drag`, `brake_delay` false |
| `web.thickness_m`, `width_m`, `density_kg_m3` | m, m, kg/m³ | The web: each turn adds the thickness to a roll's radius | 50e-6, 0.4, 1390 (PET), estimate; the density as wound bounds 1250 to 1400 (air between the layers) |
| `web.modulus_pa` | Pa | Young's modulus: EA = E h w | 4e9, estimate, bounds 3.5e9 to 5e9 |
| `web.damping_time_s` | s | The material damping, EA times it per unit of strain rate | 2e-4, estimate, bounds 1e-4 to 5e-4 |
| `web.tension_n` | N | The tension setpoint at the rewind's core, T0 | 100 |
| `web.taper` | – | k of the taper T0 (1 − k (1 − r_c / r)), 0 to below 1 | 0.3 |
| `roll.core_radius_m`, `full_radius_m` | m | Both rolls' core (outside) and full radius | 0.045, 0.15 |
| `roll.core_inertia_kgm2` | kg m² | Core, shaft and chuck about the roll's axis | 0.01, estimate, bounds 0.006 to 0.015 |
| `roll.wound_tension_n` | N | The tension the unwind roll was wound at: its web comes off at that strain | 100 |
| `roll.run_from_m`, `roll.run_m` | m | The stretch of the roll the line position runs over: from this much web on the rewind, this long; within the capacity | 0, 6 |
| `span.unwind_m`, `span.rewind_m` | m | The spans' length from each roll to the dancer roller with the dancer in the middle | 1.0, 1.0 |
| `mass.dancer_kg` | kg | Slide and roller, moving with the dancer | 4, estimate, bounds 3 to 6 |
| `mass.payload_kg` | kg | A weight the cycle hangs on the dancer (`effects.payload`), taken off by the cylinder's force setpoint | 2 |
| `dancer.roller_radius_m`, `roller_inertia_kgm2` | m, kg m² | The dancer roller | 0.04, 2e-3 (bounds 1.5e-3 to 3e-3) |
| `dancer.air_spring_n_m` | N/m | The cylinder's air spring: its force falls by k y as the dancer goes down | 1000, estimate, bounds 500 to 3000 |
| `dancer.stroke_m` | m | The dancer's travel from the middle to its end stops | 0.05 |
| `dancer.friction_coulomb_n`, `friction_viscous_n_s_m`, `friction_smoothing_m_s` | N, N s/m, m/s | The slide's friction (`effects.dancer_friction`) | 3, 20, 0.005 |
| `dancer.roller_friction_coulomb_nm`, `roller_friction_viscous_nm_s_rad`, `roller_friction_smoothing_rad_s` | N m, N m s/rad, rad/s | The roller's bearings | 0.02, 1e-4, 0.5 |
| `dancer.stop_stiffness_n_m`, `stop_damping_n_s_m` | N/m, N s/m | The end stops (`effects.hard_stops`) | 1e6, 2000 |
| `dancer.position_loop` | true/false | The dancer's position loop trims the unwind's speed | true |
| `dancer.trim_kp_1_s`, `trim_tn_s`, `trim_max_m_s` | 1/s, s, m/s | Its PI: trim = −(Kp y + Kp / Tn ∫ y dt), held to ± the most | 5, 1, 0.2 |
| `ratings.web_max_tension_n`, `web_min_tension_n` | N | The verdicts `web-tension` (the highest span tension) and `web-slack` (the lowest, as the minimum over it) | 250, 30 |
| `ratings.dancer_max_travel_m` | m | The verdict `dancer-travel` | 0.04 |
| `ratings.max_inertia_ratio` | – | The verdict `inertia-ratio`: the full roll's inertia at the motor over rotor and gearbox input | 15 |

The two speed loops have their own gains: `drive.velocity_kp_nm_s_rad` (1.2) for the rewind on its core at the shipped
stretch, `[drive.unwind]` `velocity_kp_nm_s_rad` (3.0) for the unwind on its full roll, ten times the inertia at the
motor. A roll's inertia at the motor changes 45-fold from core to full; a run elsewhere on the roll needs its gains set
for the radii there (near the roll's end the two swap), as the drive model does not adapt them to the roll's inertia.

The verdicts `torque-at-full-roll` and `torque-at-core` judge against `drive.peak_torque_nm`, `speed-at-core` against
`drive.max_speed_rad_s` and `tension-torque-at-full-roll` against `drive.rated_torque_nm`; a rating left out is not
judged. With `effects.part_heating` both gearboxes warm (`thermal.gearbox_*`); with `effects.thermal_feedback` their
efficiency and drag follow it (`[thermal_feedback]`; the seals' exponent and the belt's coefficient are read and not
used). The torque at each gearbox's output (`gearbox.<motor>.output_torque`) is judged against
`ratings.gearbox_max_torque_nm` and `gearbox_rated_torque_nm` as on every geared machine, and the planet bearings' life
(`gearbox-life`) with `ratings.gearbox_reference_speed_rpm` 695 r/min at `gearbox_life_reference_torque_nm` 65 N m,
Siemens' values of the NRB080-06-7 the config has (equipment manual 04/2025, Table 6-15).

## Overhead crane

The config of `overhead-crane` ([`machine-overhead-crane/config/crane.toml`](../crates/machine-overhead-crane/config/crane.toml))
has the common tables (`[parts]`, `[effects]`, `[thermal]`, `[thermal_feedback]`, `[profile]`, `[base]`, `[sim]`,
`[motor]`, `[gearbox]`, `[drive]`, `[ratings]`, `[brake]`, `[bounds]`, `[start]`, `[[cycle.segment]]`) with the same
meanings. Its three motors have the ids `bridge`, `trolley` and `hoist`: the shared `[motor]`, `[gearbox]`, `[drive]` and
`[ratings]` are the bridge's (the shared `[motor]` and `[drive]` the trolley's too), and `[gearbox.trolley]`,
`[motor.hoist]`, `[gearbox.hoist]`, `[drive.hoist]`, `[ratings.hoist]` give the others their own values over them
(`catalog::motor_config`; a `[drive.trolley]` would do so for the trolley's drive). The tool pose is
the hook as the drives place it (the bridge's x, the trolley's y, the load's height z; m), `[axis.x]`, `[axis.y]`,
`[axis.z]` their limits (0.8, 0.6, 0.25 m/s; 0.4 m/s²;
2 m/s³; estimates); `[workspace]` `tool_min`, `tool_max` the box it may be in. `profile.vertical_axis` is "z",
`profile.shaper_axes` ["x", "y"], `effects.shaper_follows_pose` on (the shaper follows the sway's period of the rope's
length; `effects.input_shaping` itself off, on with `--set effects.input_shaping=true`). A segment's `payload` is whether
the hook holds the load once the segment has arrived. Model in [mechanisms.md](mechanisms.md#overhead-crane-machine-overhead-crane).
Its own keys (estimates, each with a `[bounds]` entry where it is a part's property):

| Key | Unit | Meaning | Shipped |
| --- | --- | --- | --- |
| `effects.rope_stretch` | true/false | The rope stretches (EA / l) and goes slack. **Off selects the rigid reference model**: the rope keeps its free length, its tension the constraint force (it may push) | true |
| `effects.rope_damping` | true/false | With `rope_stretch`: the rope's material damping, `rope.specific_damping_n_s` / l | true |
| `effects.guide_friction` | true/false | The bridge's and the trolley's wheels roll against `crane.rolling_coefficient` times their load | true |
| `effects.rope_mass` | true/false | The rope's own mass `rope.mass_per_m_kg_m`: its inertia (a straight rope whose material runs off the sheave at the drum's speed, its velocity linear down to the hook, and the rope wound on the drum) and weight in the equations of motion, so the tension at the drum is the load's plus the rope's weight; `rope.tension` is the drum's end, `rope.shortfall` the hook's | false |
| `effects.hook_block` | true/false | The hook block (`crane.hook_mass_kg`) hangs on the rope and the payload under it on a sling of `crane.sling_length_m`, swinging on its own (a spherical double pendulum); the sling a rope of the main rope's `rope.ea_n` and `rope.specific_damping_n_s` that goes slack (a load standing on the floor under a lowered hook block, a bounce); the load signals are the payload's, `load.sling_angle` | false |
| `effects.joint_elasticity` | true/false | The three drives are elastic: the gearbox's stiffness, damping and backlash (`[gearbox]`) between the motor's rotor (a state) and the wheel or drum | false |
| `effects.bridge_skew` | true/false | The bridge a rigid girder on two end carriages with a drive each (the bridge's command shared equally), the wheels' lateral stiffness holding the skew; signals `bridge.skew_angle`, `bridge.travel_a/b`, `bridge.torque_a/b` | false |
| `crane.floor_friction_coefficient` | – | With `effects.floor_contact`: Coulomb friction of the standing load on the floor (smoothed over `rolling_smoothing_m_s`) | 0.3 |
| `crane.hook_block_friction_coefficient` | – | With `effects.hook_block` and `effects.floor_contact`: Coulomb friction of the hook block rubbing along the payload's faces (smoothed over `rolling_smoothing_m_s`) | 0.3 |
| `crane.sling_length_m` | m | With `effects.hook_block`: the sling from the hook block to the load's centre of mass. With `effects.floor_contact` a pick with the hook block higher over the floor (`crane.floor_height_m`) than this is refused | 1.0 |
| `crane.bridge_gauge_m`, `bridge_wheelbase_m` | m | With `effects.bridge_skew`: the rails' distance and an end carriage's wheelbase | 5.6, 2.0 |
| `crane.bridge_wheel_lateral_stiffness_n_m` | N/m | With `effects.bridge_skew`: the lateral stiffness of one carriage's wheels; the girder's yaw is held with k b^2 / 2 per rad | 2e6 |
| `crane.bridge_skew_damping_ratio` | – | With `effects.bridge_skew` and `effects.guide_friction`: the flanges' damping of the yaw, as a share of the critical | 0.05 |
| `rope.mass_per_m_kg_m` | kg/m | With `effects.rope_mass`: the rope's mass per metre (0.0035 d^2 for a steel wire rope of d mm: 0.126 for 6 mm) | 0.126 |
| `effects.floor_contact` | true/false | The load stands on the floor until the rope carries it (one-sided contact with Coulomb friction `crane.floor_friction_coefficient`, also on the rigid rope): a fast lift shows the rope's snatch, setting down with a slack rope leaves the load standing; signal `load.floor_force`. Off: the load hangs from the start | false |
| `crane.floor_height_m` | m | With `effects.floor_contact`: the hook's height when the load stands on the floor (the payload's box under it) | 0.5 |
| `crane.rope_exit_height_m` | m | Where the rope leaves the trolley's sheave, over the floor | 5.0 |
| `crane.bridge_mass_kg`, `trolley_mass_kg`, `hook_mass_kg` | kg | Girder with end carriages and its drive; trolley with the hoist; hook block | 600, 120, 15 |
| `crane.payload_kg` | kg | The load on the hook, with `effects.payload` and a segment's `payload` | 250 |
| `crane.bridge_stroke_m`, `trolley_stroke_m` | m | Travel between the buffers, from 0 | 10, 5 |
| `crane.bridge_wheel_radius_m`, `trolley_wheel_radius_m` | m | The driven wheels: the lever behind each gearbox | 0.08, 0.05 |
| `crane.rolling_coefficient` | – | Travel resistance as a share of the wheel load (5 to 7 N/kN with rolling bearings) | 0.006 |
| `crane.rolling_smoothing_m_s` | m/s | The speed over which the rolling resistance builds up from rest (tanh) | 0.005 |
| `crane.stop_stiffness_n_m`, `stop_damping_n_s_m` | N/m, N s/m | The rails' buffers (`effects.hard_stops`) | 1e6, 2000 |
| `crane.residual_sway_max_m` | m | Verdict `residual-sway`: the load's sway amplitude at a dwell at most this | 0.05 |
| `hoist.drum_radius_m`, `drum_inertia_kgm2`, `capacity_m` | m, kg m², m | The drum: the lever behind the hoist's gearbox, its inertia, the rope it holds | 0.08, 0.05, 6 |
| `hoist.stop_stiffness_n_m`, `stop_damping_n_s_m` | N/m, N s/m | Stops at an empty and a full drum | 1e6, 2000 |
| `hoist.brake_safety_factor` | – | Verdict `hoist-brake`: the rope's torque at the hoist's motor at most `motor.hoist.brake_torque_nm` over this | 1.6 |
| `rope.ea_n` | N | The rope's stiffness EA (a 6 mm 6x19 steel wire rope) | 1.44e6 |
| `rope.specific_damping_n_s` | N s | Its damping times its free length, so c / l | 1660 |
| `rope.breaking_load_n`, `safety_factor` | N, – | Verdict `rope-max-tension`: the tension at most their quotient | 20000, 4.5 |
| `rope.min_tension_n` | N | Verdict `rope-min-tension`: the tension never below this (no slack rope) | 50 |

## Movers on a closed track (`machine-mover-track`)

The config of `mover-track` ([`machine-mover-track/default.toml`](../crates/machine-mover-track/default.toml)) has the
tables of the joint kit's linear motor axis (`[parts]`, `[effects]`, `[thermal]`, `[thermal_feedback]`, `[profile]`,
`[sim]`, `[slide]`, `[linear_motor]`, `[gearbox]`, `[motor]`, `[drive]`, `[ratings]`, `[base]`, `[brake]`, `[bounds]`,
`[start]`, `[[cycle.segment]]`) with the same meanings, one motor and drive per mover, all alike: `[motor]` is the coils
under one mover, read in N for N m and m for rad (100 N peak, 30 N continuous, 4 m/s on 48 V [catalogue], Beckhoff XTS
AT2000 and AT9014; force constant 10 N/A, resistance 1 Ω, inductance 2 mH [estimate]; `rotor_inertia_kgm2` 0.2 is the
magnet plate's mass), `[gearbox]` the plate's mount on the body (ratio 1, 2e7 N/m, bounds 1.5e7 to 5e7, [estimate]),
the DC link the movers' shared 48 V supply (`effects.shared_dc_link` on). The tool pose, `start.pose` and the cycle's
targets are each mover's distance along the loop's centre line (m), unwrapped. [`flying.toml`](../crates/machine-mover-track/flying.toml)
is the same config with `track.cycle = "flying"`, `cam.run = true` and its start poses. Model in
[mechanisms](mechanisms.md#movers-on-a-closed-track-machine-mover-track). Its own keys (MT: `default.toml`; flying:
`flying.toml` where it differs):

| Key | Unit | Meaning | Default |
| --- | --- | --- | --- |
| `track.straight_m` | m | Each of the two straights, a whole number of modules | 1.0 |
| `track.module_m` | m | A motor module (segment) of a straight; each curve is one segment | 0.25, [catalogue] AT2000-0250 |
| `track.curve_radius_m` | m | The radius R of each 180° curve's arc, between its clothoids | 0.1303 (bounds 0.125 to 0.1335), [estimate]: with the clothoids the curve is 267 mm across, [catalogue] |
| `track.clothoid_m` | m | At least 0 and below π R: the length of the clothoid at each end of a curve, over which the curvature rises linearly; a curve is π R + this long | 0.1 (bounds 0 to 0.15), [estimate] |
| `track.cycle` | – | The cam the controller runs with `cam.run`: `"index"` (every mover one station pitch, the loop over the movers, on and standing there) or `"flying"` (each mover in turn synchronous with a conveyor over the process, back round the loop for the rest) | `"index"`; flying `"flying"` |
| `track.index_rate_hz` | 1/s | `"index"`: indexes per second | 1.5, choice |
| `track.index_share` | – | `"index"`: the share of a period the index takes, below 1; the movers stand at their stations for the rest | 0.6, choice |
| `track.index_law` | – | `"index"`: the move's law, `"3-4-5"`, `"4-5-6-7"`, `"cycloid"` or `"harmonic"` (VDI 2143) | `"4-5-6-7"`, choice |
| `track.conveyor_speed_m_s` | m/s | `"flying"`: the conveyor's speed, the cam's master | 1.0, choice |
| `track.product_pitch_m` | m | `"flying"`: the products' pitch on the conveyor; one mover goes round once per movers × pitch of conveyor | 0.3, choice |
| `track.process_length_m` | m | `"flying"`: how far a mover runs synchronous with the conveyor; below movers × pitch and below the loop | 0.3, choice |
| `track.return_law` | – | `"flying"`: the law of the return round the loop, blending into the synchronous run at both ends; laws as `index_law` | `"4-5-6-7"`, choice |
| `cam.run`, `cam.ramp_s` | –, s | The controller runs the track's cam instead of `[[cycle.segment]]`; the master comes up to speed in `ramp_s` | false, 0.5; flying true |
| `mass.mover_kg` | kg | A mover's body without its magnet plate (the plate is `motor.rotor_inertia_kgm2`) | 0.451 (bounds 0.42 to 0.48): [catalogue] 651 g of the AT9014 with its plate, less the plate's [estimate] 0.2 kg |
| `mass.payload_kg` | kg | What each mover carries (`effects.payload`) | 0.6, [catalogue] the AT9014's life test |
| `mass.centre_offset_m` | m | How far outside the centre line the body's and payload's mass centre runs: in a curve on R + e at v (1 + e k), its mass m (1 + e k)²; the plate stays on the centre line | 0 (the drawn mover is 35 mm out) |
| `mover.length_m` | m | The body's length along the track: the gap between neighbours is the distance along the centre line less it; start poses closer than it are refused | 0.07, [catalogue] AT9014-x070 |
| `mover.wheelbase_m` | m | At least 0: the rollers' spread; the body follows the curvature's mean over it | 0.05 (bounds 0.03 to 0.07), [estimate] |
| `mover.magnet_length_m` | m | The magnet plate's length over the coils: a mover's current is shared among the segments by the plate's length on each | 0.06 (bounds 0.05 to 0.07), [estimate] |
| `slide.friction_coulomb_n`, `friction_viscous_n_s_m`, `friction_smoothing_m_s` | N, N s/m, m/s | The rollers' rolling resistance and drag (`effects.joint_friction`), to which `linear_motor.guide_friction_coefficient` times the attraction is added | 0.1 (bounds 0.05 to 0.3), 0.5 (0.1 to 2.0), 0.002, [estimate] |
| `slide.friction_breakaway_n`, `friction_stribeck_m_s`, `presliding_stiffness_n_m` | N, m/s, N/m | With `effects.slide_presliding` (off) | 0.15, 0.001, 1e6, [estimate] |
| `slide.friction_film_speed_m_s` | m/s | Above 0, with `effects.film_friction` (off): the speed at which the 2/3-power drag equals `friction_viscous_n_s_m` times the speed. Optional without the switch. In every slide config of the joint kit | 0.5, [chosen] |
| `slide.stroke_m`, `stop_stiffness_n_m`, `stop_damping_n_s_m` | m, N/m, N s/m | Read, not used: a closed track has no ends | 1.0, 2e6, 2000 |
| `linear_motor.*` | | The plate's attraction to the coils (it holds the mover against the centrifugal force), the pole pitch and the rollers' friction from the attraction: see [`[linear_motor]`](#linear_motor) | 300 N, 0.012 m, 0.005, [estimate] |
| `segment.thermal_resistance_k_w` | K/W | Each segment's thermal resistance to the surroundings; it warms with the copper loss of the movers' currents in it (`segment.<j>.temperature_rise`) | 2 (bounds 1 to 4), [estimate] |
| `segment.thermal_time_constant_s` | s | Its thermal time constant | 600 (bounds 300 to 1200), [estimate] |
| `axis.s1` to `axis.s6`: `max_velocity_m_s`, `max_acceleration_m_s2`, `max_jerk_m_s3` | m/s, m/s², m/s³ | One table per mover (up to `axis.s7`): its limits. The cams are not held to them | 3, 30, 2000, [choice] (the motor's 4 m/s [catalogue]) |
| `start.pose` | m | One position per mover, 1 to 7 movers, rising, each at least `mover.length_m` ahead of the one before and all within one loop | 0.125 and on by the station pitch 0.503116; flying 0.3, 0.6, 0.940636, 1.553169, 2.36553, 2.978063 |
| `ratings.settling_tolerance_m` | m | As every machine's (`settling`) | 3e-5 |
| `ratings.station_tolerance_m` | m | `station-settling`, per mover, with the index cam only: how far a standing mover may be off its station | 1e-5, [catalogue] AT20xx repeatability ±0.01 mm |
| `ratings.min_gap_m` | m | `mover-gap`: the least gap between neighbours | 0.002, [catalogue] AT20xx |
| `ratings.segment_max_current_a` | A | `segment-current`: the highest current in a segment, the sum of its movers' shares | 48, [catalogue] AT2000 peak |
| `ratings.segment_max_rise_k` | K | `segment-temperature`: the rise a segment's loss, averaged over about a pass, settles at | 40 (bounds 30 to 60), [estimate] |
| `ratings.mover_guide_max_load_n` | N | `mover-guide-load`, per mover: the rollers' load sqrt((F_a − m v² k)² + (m g)²) | 500 (bounds 300 to 800), [estimate] |
| `ratings.mover_max_liftoff_ratio` | – | `curve-holding`, per mover: the share m v² k / F_a of the attraction the centrifugal force may take (at 1 the mover lifts off) | 0.7 (bounds 0.5 to 0.9), [estimate] |

The movers' ratings are optional: one left out is not judged.

## Stacker crane, belt conveyor, planar motor, two SCARA arms

These four machines of the joint kit have its common tables (`[parts]`, `[effects]`, `[thermal]`, `[thermal_feedback]`,
`[profile]`, `[sim]`, `[motor]`, `[gearbox]`, `[drive]`, `[ratings]`, `[brake]`, `[base]`, `[bounds]`, `[start]`, `[[cycle.segment]]`)
with the same meanings; a motor's own values stand in `[motor.<k>]` and the like. Where a value is from, and why an estimate is what
it is, stands beside it in the file. The machines in [mechanisms](mechanisms.md#storage-and-retrieval-machine-stacker-crane),
the models in the [model reference](model-reference.md#stacker-crane-belt-conveyor-planar-motor-two-scara-arms-joint-kit).

### `stacker-crane`

[`machine-joint-kit/config/stacker-crane.toml`](../crates/machine-joint-kit/config/stacker-crane.toml): motor 1 travels, 2 hoists, 3 moves the fork. All keys below are estimates or design choices.

| Key | Unit | Meaning | Shipped |
| --- | --- | --- | --- |
| `effects.mast_flex` | true/false | The mast bends; off, it is rigid | true |
| `mass.chassis_kg`, `mast_top_kg`, `lift_carriage_kg`, `fork_middle_kg`, `fork_top_kg`, `payload_kg` | kg | Chassis with drives and cabinet, the mast's top, the lift carriage, the fork's two moving tables, the tote | 280 (bounds 220 to 340), 30 (bounds 20 to 45), 110 (bounds 90 to 130), 12 (bounds 9 to 16), 10 (bounds 7 to 14), 50 |
| `mast.height_m`, `lift_foot_m` | m | The mast's height and the lift carriage's lowest place on it | 9, 0.7 |
| `mast.mass_per_m_kg_m`, `second_moment_m4`, `depth_m`, `youngs_modulus_pa` | kg/m, m⁴, m, Pa | Its section, its depth along the aisle and its steel | 45.97, 7.575e-05, 0.3, 2.1e+11 |
| `mast.damping_ratio` | – | Of the mast's sway | 0.01 (bounds 0.005 to 0.02) |
| `mast.permissible_stress_pa` | Pa | `mast-stress` | 7.8e+07 (bounds 6e+07 to 1.2e+08) |
| `travel.stroke_m` | m | The travel's way | 20 |
| `travel.friction_coulomb_n`, `friction_viscous_n_s_m`, `friction_smoothing_m_s` | N, N s/m, m/s | The travel's friction (`effects.joint_friction`) | 105 (bounds 60 to 180), 15 (bounds 5 to 40), 0.005 |
| `travel.stiffness_n_m`, `damping_ratio`, `efficiency` | N/m, –, – | The travel's converter: its spring (with `effects.joint_elasticity`) and what it settles by, its damping ratio, its efficiency | 1.5e+07 (bounds 8e+06 to 3e+07), 0.05 (bounds 0.02 to 0.1), 0.98 (bounds 0.96 to 0.99) |
| `travel.stop_stiffness_n_m`, `stop_damping_n_s_m` | N/m, N s/m | Its stops (`effects.hard_stops`) | 200000, 10000 |
| `travel.wheel_radius_m`, `wheelbase_m`, `driven_wheel_share` | m, m, – | The driven wheel, the distance between the wheels and the share of the weight on the driven one | 0.08, 3, 0.65 |
| `travel.adhesion_coefficient` | – | `wheel-adhesion`: the highest force over load of the driven wheel | 0.3 (bounds 0.25 to 0.45) |
| `hoist.stroke_m` | m | The hoist's way | 8 |
| `hoist.friction_coulomb_n`, `friction_viscous_n_s_m`, `friction_smoothing_m_s` | N, N s/m, m/s | The hoist's friction (`effects.joint_friction`) | 60 (bounds 30 to 100), 40 (bounds 10 to 80), 0.005 |
| `hoist.stiffness_n_m`, `damping_ratio`, `efficiency` | N/m, –, – | The hoist's converter: its spring (with `effects.joint_elasticity`) and what it settles by, its damping ratio, its efficiency | 1.6e+06 (bounds 1.2e+06 to 2.4e+06), 0.03 (bounds 0.01 to 0.06), 0.96 (bounds 0.93 to 0.98) |
| `hoist.stop_stiffness_n_m`, `stop_damping_n_s_m` | N/m, N s/m | Its stops (`effects.hard_stops`) | 200000, 4000 |
| `hoist.drum_radius_m` | m | The belts' drum | 0.038 |
| `fork.stroke_m` | m | The fork's way | 0.75 |
| `fork.friction_coulomb_n`, `friction_viscous_n_s_m`, `friction_smoothing_m_s` | N, N s/m, m/s | The fork's friction (`effects.joint_friction`) | 40 (bounds 20 to 80), 30 (bounds 10 to 60), 0.005 |
| `fork.stiffness_n_m`, `damping_ratio`, `efficiency` | N/m, –, – | The fork's converter: its spring (with `effects.joint_elasticity`) and what it settles by, its damping ratio, its efficiency | 1e+06 (bounds 500000 to 2e+06), 0.05 (bounds 0.02 to 0.1), 0.92 (bounds 0.88 to 0.96) |
| `fork.stop_stiffness_n_m`, `stop_damping_n_s_m` | N/m, N s/m | Its stops (`effects.hard_stops`) | 100000, 1000 |
| `fork.pinion_radius_m` | m | The pinion under the middle table; the top one goes twice as far | 0.02 |
| `fork.max_sway_m` | m | `fork-sway`: how far the lift carriage may be off its bay while the fork is out | 0.005 |

### `belt-conveyor`

[`machine-joint-kit/config/belt-conveyor.toml`](../crates/machine-joint-kit/config/belt-conveyor.toml). All keys below are estimates or design choices; `belt.max_sag` is DIN 22101's 1 %.

| Key | Unit | Meaning | Shipped |
| --- | --- | --- | --- |
| `effects.belt_slip`, `load_slip`, `accumulation` | true/false | The belt creeps and slips on the drum; the goods slip on the belt; goods held at a stop drag on it | true, true, true |
| `mass.payload_kg` | kg | The goods on the belt (`effects.payload`) | 60 |
| `belt.length_m`, `width_m`, `mass_per_m2_kg_m2` | m, m, kg/m² | Between the drums' axes; the belt's width and weight | 8, 0.5, 2.6 (bounds 1.8 to 3.5) |
| `belt.stiffness_n`, `pretension_n` | N | E A, and the tension of each strand at rest | 400000 (bounds 250000 to 600000), 1500 (bounds 1400 to 2000) |
| `belt.permissible_tension_n_m`, `max_sag` | N/m, – | `conveyor-tension` (per metre of width) and `belt-sag` (sag over the rollers' distance) | 8000 (bounds 6000 to 12000), 0.01 |
| `belt.incline_deg`, `run_m` | deg, m | The slope, up along s, and how far the goods run | 0, 5.6 |
| `drum.radius_m`, `inertia_kgm2`, `tail_inertia_kgm2` | m, kg m² | The drums, alike in radius | 0.08, 0.087 (bounds 0.06 to 0.12), 0.087 (bounds 0.06 to 0.12) |
| `drum.wrap_deg`, `friction_coefficient` | deg, – | The arc of contact α and the friction μ of the belt on the drum | 180, 0.35 (bounds 0.3 to 0.45) |
| `drum.grip_damping_ratio` | – | The damping ratio of the belt on its elastic grip on the drum | 1.0 (bounds 0.3 to 2.0) |
| `drum.max_grip_share` | – | `drum-grip` | 0.77 |
| `drum.coupling_stiffness_nm_rad`, `coupling_damping_ratio` | N m/rad, – | The coupling between gearbox and drum | 20000 (bounds 10000 to 40000), 0.05 (bounds 0.02 to 0.1) |
| `rollers.mass_kg`, `pitch_m`, `return_pitch_m` | kg, m, m | A roller's turning part; the rollers' distance on the carrying side and under the returning strand | 2.5 (bounds 1.8 to 3.2), 0.25, 1.5 |
| `rollers.friction_coefficient`, `secondary_factor`, `friction_smoothing_m_s` | –, –, m/s | DIN 22101's f and C | 0.02 (bounds 0.016 to 0.027), 4.5 (bounds 3.5 to 5.5), 0.005 |
| `load.length_m`, `friction_coefficient`, `friction_smoothing_m_s` | m, –, m/s | How much of the belt the goods lie on, and their friction on it | 1.8, 0.4 (bounds 0.3 to 0.6), 0.002 |
| `load.presliding_stiffness_n_m` | N/m | How stiffly the goods stick to the belt before they slip | 500000 (bounds 100000 to 2000000) |
| `load.max_grip_share` | – | `load-grip` | 0.8 |
| `accumulation.held_kg`, `friction_coefficient` | kg, – | The goods at the stop and their sliding friction | 40, 0.3 (bounds 0.2 to 0.4) |
| `cam.run`, `ramp_s`, `pitch_m`, `period_s`, `motion_share`, `law` | –, s, m, s, –, – | With `run` the belt goes one way, a pitch per period, instead of `[[cycle.segment]]` | false, 0.5, 1.8, 5.6, 0.75, 4-5-6-7 |

### `planar-motor`

[`machine-joint-kit/config/planar-motor.toml`](../crates/machine-joint-kit/config/planar-motor.toml): motors 1 to 3 read N and m, 4 to 6 N m and rad. Size, masses, payload, gaps and angles are [catalogue], the coils
[estimate].

| Key | Unit | Meaning | Shipped |
| --- | --- | --- | --- |
| `mass.body_kg`, `payload_kg` | kg | The mover without its magnets, whose mass is `motor.rotor_inertia_kgm2`, and what it carries | 0.23 (bounds 0.2 to 0.26), 0.6 |
| `mover.side_m`, `thickness_m` | m | The mover | 0.118, 0.00985 |
| `mover.min_gap_m`, `max_gap_m` | m | `mover-gap`: the least air under a corner; the highest it floats at | 0.0005, 0.004 |
| `mover.max_tilt_rad`, `max_turn_rad` | rad | The ranges of rx, ry and rz | 0.04, 0.1396 |
| `mover.drag_n_s_m` | N s/m | Eddy currents in the floor (`effects.joint_friction`) | 0.1 (bounds 0.02 to 0.5) |
| `mover.stop_stiffness_n_m`, `stop_damping_n_s_m` | N/m, N s/m | The floor's rim, the floor and, tilted, the mover's edge on it | 100000 (bounds 30000 to 300000), 100 (bounds 30 to 300) |
| `load.size_m` | m | The payload, a box in the middle of the mover | [0.1, 0.1, 0.06] |
| `motor.torque_constant_nm_a`, `motor.<k>.torque_constant_nm_a` | N/A, N m/A | Of the drives along x and y, k = 3 upwards, 4 to 6 about the axes, at the reference gap: one upwards of kz goes with kz/√2 along the floor and kz times a quarter of the side about the axes, so that the six drives lose what the coils lose | 2.12132; 3, 0.0885 |
| `coils.reference_gap_m`, `wavelength_m` | m | Where the constants hold, and the magnets' period λ | 0.001, 0.03 (bounds 0.025 to 0.04) |
| `coils.max_power_w` | W | `coil-power` | 250 (bounds 150 to 400) |
| `floor.tile_m`, `x_m`, `y_m` | m | The coil tiles and the floor | 0.24, 0.96, 0.48 |

### `dual-scara`

[`machine-joint-kit/config/dual-scara.toml`](../crates/machine-joint-kit/config/dual-scara.toml) has the keys of the [arms](#arms-six-axis-arm-scara-palletiser-arm-on-a-track), `[arm]` for each of the two alike.
`workspace.tool_min` and `tool_max` have eight values, the first arm's x, y, z, c and the second's; `[axis.x]` to `[axis.c]` are the first flange's limits, `[axis.x2]` to `[axis.c2]` the second's.

| Key | Unit | Meaning | Shipped |
| --- | --- | --- | --- |
| `arms.spacing_m` | m | The distance of the two arms' feet | 0.5 |

## `[[cycle.segment]]`

The cycle is a list of segments, run in order and repeated. All three configs have one. It cannot be edited in the parameter panel; `--set "cycle.segment = [{...}, ...]"` replaces it whole (TOML inline tables), and so does "Apply" of the app's optimiser where it changed the cycle's lifts.

| Key | Unit | Meaning |
| --- | --- | --- |
| `target` | m | Tool pose to move to, one position per axis, inside the strokes |
| `dwell_s` | s | Time to stay there. Rounded to whole profile cycles. With input shaping the dwell starts when the shaped setpoint has arrived |
| `payload` | true/false | State of the gripper once the segment has arrived (with input shaping: once the shaped setpoint has): `true` picks up or keeps the payload, `false` releases it. With `effects.gripper_time` the state is reached when the gripper is done (`[gripper]`), the payload's mass taken over or given back linearly over the gripper's time |
| `shape` | – | Optional, in no shipped file. The shape of this segment's move, as `profile.shape`, which it replaces for this segment |
| `via` | m | Optional, in no shipped file. Via points, each one position per axis inside the strokes: the segment then runs a path planned within the axis limits (`path::plan`, with the transition curves of `profile.path_tolerance_m` and the rounded corners of `profile.corner_tolerance_m`; with `profile.cycle_timing = "time_optimal"` as fast as the motors allow) instead of the straight move: a line to the first via point, a smooth curve (spline) through the others, and a line from the last to `target`. With via points straight above pick and place and one between, a lift, traverse and lower without a stop; the optimiser writes such segments. One via point is two lines with a stop between. The path is planned from the segment before's target when the config is read, and refused (`cycle.segment[i].via`) where it cannot be planned or leaves the strokes. A segment with via points does not blend (`corner_blending`) with the one before. The first segment of a run starts from the start pose; were its path refused from there, it runs the straight move |
| `corners_m` | m | Optional, in no shipped file; with `via`. The via points are then joined by lines (to the first, between them and from the last to `target`), and their corners rounded within this tolerance in place of `profile.corner_tolerance_m`: the optimiser writes it for a lift whose two corners it rounds, and for a way round obstacles that the router found (`route.rs`: via points on straight lines through the free axes, the tolerance the largest of corner, corner/2, corner/4, 0 that keeps the clearance and the machine's own parts apart) (via points the two corners at the lift's height, the tolerance 3/16 of the height above the lowest the clearance allows, so that the curves start there). At least 0 |
| `valves` | – | Optional; a machine with pneumatic cylinders (`machines/pneumatic-axis.toml`). Commands to cylinders' valves by the cylinder's id, given once the segment has arrived, as the gripper acts: `{ z = "extend" }`, `"retract"` or `"centre"` (the closed centre of a 5/3 valve; a 5/2 valve stays where it is). The valve switches after its own delay. An unknown id or command is refused (`cycle.segment[i].valves`) |
| `wait` | – | Optional, with cylinders. End-position sensors the segment's dwell waits for, `["z.extended"]` or `"z.retracted"`: the dwell counts from when all of them report (each after its sensor delay), so the next segment, an X move say, starts only with the cylinder there. A sensor that never reports holds the cycle there |
| `torque_limit` | share, 0 to 1 | Optional. Each drive gives at most this share of its peak torque on the way and in the dwell, counted about the torque that holds the weight there. While it is in force the drive's own monitoring (following error, standstill, blocked, torque band) waits |
| `until`, `contact_error_m` | –, the axis's unit | Optional, with `torque_limit`: `until = "contact"` ends the segment at a fixed stop, once the tool lags its setpoint by more than `contact_error_m` on an axis and has stood for 10 ms [estimate]. The dwell counts from there, still pushing with the limited torque; the next segment starts from where the tool stands. A target reached without a stop fails `press-travel` |
| `press` | table | Optional, needs [`[force_control]`](#contact-and-force_control). Once the segment has arrived it presses: `{ force_n, approach_m_s, max_travel_m, hold_s }`: the force, the highest speed it is approached with, how far the setpoint may go on from the target, and how long the force is held from when it is first within `force_control.tolerance_n`. The dwell counts after that |

T and E: lower, dwell (grip), lift, traverse, lower, dwell (release), lift, traverse back; six segments. S: a shuttle between x = 0.9 and x = 0.1 with a dwell of 0.1 s at each end; two segments.

## `[path]`

A path in place of the cycle, optional and in no shipped file: `sim-cli verdicts`, `search` and `optimise --path FILE` (and Python's `path=`) put it into the config, and a config file may have it itself. With it every analysis of the cycle (`analyze` without a motion, `verdicts`, `search`, `optimise`, `sensitivity`, the bands) plans this path from where the machine stands and measures its run (the plan and 0.3 s of rest, repeated with `effects.thermal_warm_start` as a cycle is) instead of the segments, which stay in the file unused. Without the table, or with an empty `program`, the cycle runs as before.

| Key | Unit | Meaning |
| --- | --- | --- |
| `file` | text | The file name the program was read from: its extension picks the reader (`.nc` G-code, `.src` KRL, `.mod` RAPID, else a path file or robot moves as CSV), as `--path` picks it |
| `program` | text | The text of the path file or program |
| `time_optimal` | true/false | Timed as fast as the motors allow (`--time-optimal`); else within the axis limits. Left out: false |

## `[program]`

Optional and in no shipped file; read with `[path]`. On a machine whose tool space has an orientation (axes x, y, z, rx, ry, rz) a robot program's speed (KRL `$VEL.CP`, RAPID's TCP speed) is the tool centre's, the position alone, and the reorientation is limited on its own: a move takes the longer of the tool centre's distance over its speed and the angle between the two orientations over this rate. A move that only reorients runs at it. G-code keeps its feed rule.

| Key | Unit | Meaning |
| --- | --- | --- |
| `orientation_speed_rad_s` | rad/s | How fast a robot program turns the tool. Left out: 500 degrees per second (8.7266 rad/s), the default of ABB RAPID's `v_ori` |
| `frame_origin_m` | m | Where the zero point of a path file, program or drawing lies in the machine's coordinates, [x, y, z] (`--frame`). Left out: at the machine's own |
| `frame_turn_rad` | rad | How the file's coordinates are turned about the machine's x, then y, then z axis, [rx, ry, rz]. Left out: not |
| `dxf_unit_m` | m | Metres per unit of a drawing. Left out: as its `$INSUNITS` says; a drawing without it is refused |
| `dxf_join_m` | m | Ends of a drawing's edges this near are one point. Left out: 1e-5 |
| `dxf_speed_m_s` | m/s | Speed along a drawing's contours. Left out: the axes' limits |
| `dxf_lift_m` | m | How far the third axis lifts between two contours. Left out: 0 |

## `[[fault]]`, `[fault_options]` and `[fault_law]`

Fault injection (draft, see [the plan](https://github.com/Sparkz400/KinematicsSimulation/blob/main/docs/development/fault-implementation-plan.md)): a part of the machine fails, wears or
drifts while the simulation runs. In no shipped config; a file or `--set 'fault=[{...}]'` may add them. A machine lists the
parts that can fail and the kinds of failure it models for each (`Machine::fault_parts`); a fault naming another is
refused (`error-fault-unknown-part`, `error-fault-unknown-kind`), and so is one whose model needs an effect that is off
(`error-fault-needs-effect`, naming the switch).

| Key | Unit | Meaning |
| --- | --- | --- |
| `fault` (array of tables) | – | One entry per fault, below |
| `fault[].part` | – | The part's id, as the machine lists it. Required |
| `fault[].kind` | – | The kind of failure, as the machine lists it for that part. Required |
| `fault[].severity` | – | 0 (healthy) to 1 (as bad as the kind goes). Default 1 |
| `fault[].start_s` | s | When it begins: simulated time since the `Sim` was made. The cycle analyses run warm-up passes first and keep counting, so a fault that is to be in the measured pass begins at 0 or at the end of the warm-up. Default 0 |
| `fault[].ramp_s` | s | How long the severity takes to grow from 0 to its value. Default 0, a step |
| `fault[].pattern` | – | `"steady"` (default), or `"intermittent"`: on for `duty` of each `period_s` from the start; refused for a part that breaks off |
| `fault[].period_s`, `fault[].duty` | s, – | Of an intermittent fault; the duty above 0 and at most 1, default 0.5 |
| `fault[].position_m` | m (rad) | Where along its axis a fault sits that acts at one place of the travel (`guide/dent`, `belt/cord_break`, ... below); by default the middle of the travel. Refused with any other kind |
| `fault[].injected` | true/false | Written by an injection into a running simulation (`command.fault` of the OPC UA server and the FMU, Python's `Sim.inject_fault`), and kept in a saved config and an FMU state: an injected fault replaces the injected fault of its part and kind that started before it, from its start, so the same fault injected again does not compound and an injected severity 0 clears it; of these the one with the latest start up to now is in force, in whatever order they were injected (one injected to start earlier does not cancel one still to come). Default false: faults of the list and of `[maintenance]` of one part and kind all act together (two friction faults multiply), whatever their order, and an injection does not replace them |
| `fault_options.controller_knows` | true/false | Off (default): the controller plans (feedforward, the friction it expects, the torque it watches) with a machine built without the faults, as a controller that has not been told. On: with the faulted machine |
| `fault_law.<name>` | – | The law that turns a severity into a change of a part, in place of the shipped one (`crates/sim-components/faults.toml`, each an [estimate]): `guide_friction_at_full`, the factor on a guide's friction at severity 1 (shipped 5); `magnet_loss_at_full`, the share of a motor's flux gone (0.4); `current_limit_at_full`, the share of the torque limits left (0.5); `encoder_offset_at_full_rad`, the encoder's error in rad at the motor (0.2); and the other laws of the tables below, each by its name |

**What comes loose** (a connection that slips at a limit or has play; every machine with such a part, on its elastic model: a rigid one refuses with `belt_stretch`, `joint_elasticity`, `cable_stretch` or `web_stretch`). A part followed by a motor's id (`pulley.x`) or, for `clamp`, a belt section's number (`clamp.2`) loosens that one alone.

| Part | Kind | Model | Law (shipped value at severity 1) |
| --- | --- | --- | --- |
| `pulley` | `slip` | the motor pulley turns on its shaft above the law's share / severity of the motor's peak torque (at the motor; times the ratio at the output) | `clamp_torque_share_at_full` (0.05) |
| `pinion` | `slip` | a rack's pinion likewise | `clamp_torque_share_at_full` |
| `coupling` | `slip` | a coupling's hub likewise, on any drive with a shaft | `clamp_torque_share_at_full` |
| `gearbox` | `teeth_stripped` | a gearbox (ratio not 1) rides over its stripped teeth likewise | `teeth_torque_share_at_full` (0.02) |
| `gearbox` | `ratcheting` | a drive with a `[strain_wave]` gear of ratio 30 and more: above the law's share / severity of the motor's peak torque the teeth part, pass `ratcheting_torque_riding` (0.2) of that on their way and catch again at the next mesh, π / ratio of the output on | `ratcheting_torque_share_at_full` (0.5) |
| `belt` | `bald_spot` | the belt slips on the motor pulley as above, but only while the stretch without teeth at `position_m`, `bald_spot_width_m` (30 mm) long, lies on it | `bald_spot_torque_share_at_full` (0.05) |
| `clamp` | `plate_loose` | severity × law of play between the belt's clamping plate and the carriage; it needs `geometry.pulley_radius_m` | `clamp_plate_play_at_full_m` (0.5 mm) |
| `clamp` | `slip` | the belt's end on the carriage pays belt out above the law's share / severity of the pretension; needs `belt.pretension_n` above 0 | `belt_clamp_share_at_full` (0.5) |
| `web` | `slip` | the web slides on the winder's dancer roller where its spans' pulls differ by more than exp(π μ), μ the law's friction / severity | `web_friction_at_full` (0.005) |
| `pulley` | `bore_wear` | severity × law of play between shaft and pulley | `pulley_play_at_full_rad` (0.01 rad) |
| `screw` | `nut_loose` | severity × law of play between nut and carriage | `nut_play_at_full_m` (0.2 mm) |
| `screw` | `bearing_play` | severity × law of axial play in the fixed bearing | `bearing_play_at_full_m` (0.1 mm) |
| `joint` | `pin_wear` | severity × law of clearance in the pins or balls between arm (leg, crank) and rod, as play at the drive over the arm's length: parallel SCARA, deltas, hexapods, tripod | `pin_clearance_at_full_m` (0.2 mm) |
| `telescope` | `worn` | severity × law of play in the splines of a delta's telescopic shaft, about the shaft | `telescope_play_at_full_rad` (0.0087 rad) |
| `cardan` | `worn` | the same in its cardan joints | `cardan_play_at_full_rad` (0.0052 rad) |

The signals `fault.active_count`, `fault.severity_max`, `fault.tripped`, `fault.energy` and `fault.part_slid` (how far the part has slid on its tool, m) are always there (0 without faults).
What setting a fault takes out of the machine's stored energy (a part that is softer or gone) and the friction heat of a loose connection that slips are the budget's row `fault`.
On the command line `--fault PART:KIND[:SEVERITY[:START_S]]` (severity 1 and start 0 where left out; may repeat) is the same as `--set 'fault=[{part=..., kind=..., ...}]'`. `sim-cli faults MACHINE` (with the `--set` or `--config` of the run) lists every part and kind the machine takes, each with `ok` where this config takes it, else the refusal key (`error-fault-needs-effect` with the switch to turn on, `error-fault-needs-value` with the config keys it lacks), tab-separated.

The **fault report** says, per fault (configured, or injected at run time: `fault[].injected`), what it did: on the error stream of `run`, `analyze` and `verdicts` (for `verdicts` from one extra run of the config as it is, not of the bands), one line for the fault (part, kind, severity now, start) and one for what the drives made of it: caught by which monitor on which motor and how long after the fault began (the time to detection) with the stopping distance per axis and when the machine stood, or "no drive monitor tripped on it", or "the run ended before it began". Only a drive's monitoring (`effects.drive_monitoring`, off in the shipped configs) can catch a fault, and the protections that are always on (a ground fault, the motor's temperature with `drive.motor_temperature_trip_rise_k`, the switches of `[limit_switch]`); the trip is shown against every fault already begun, as the monitor cannot say which it saw. A fault the drives cannot feel (a sheared drive train, a torn belt: each drive still tracks its own motor) stays uncaught, which is what the report is for.

Built so far. **Every machine's drives** take faults on the part `motor.<id>` (the motor ids of the machine's signals), which belong to the controller's drive and motor, not to the machine: they need no effect switch, and the controller keeps its own parameters, so it does not know of them (it still counts on the catalogue's torque constant and limits).

| Part | Kind | Model |
| --- | --- | --- |
| `motor.<id>` | `magnet_loss` | a share of the magnet flux is gone, severity × `magnet_loss_at_full`: the motor makes `1 - share` of the torque for its current and puts out as much less back-EMF, so the drive needs more current for the same torque; refused on a stepper or induction motor (`motor.kind`), whose models have no magnet flux |
| `motor.<id>` | `current_limit` | the torque limits are scaled by `1 - severity (1 - current_limit_at_full)`: a drive that derates, a supply that cannot give its current |
| `motor.<id>` | `encoder_offset` | the motor encoder reads severity × `encoder_offset_at_full_rad` too much, so the position loop holds the motor that angle short of the setpoint (at the tool, over the ratio) |
| `motor.<id>` | `amplifier_dead_band` | the inverter's dead zone: the torque the drive gives is its demand less severity × `dead_band_at_full` of the peak torque towards zero, so a vertical axis holds with the integrator wound up by that much |
| `motor.<id>` | `encoder_freeze` | from severity 0.5 the motor encoder keeps its last reading; with `pattern = "intermittent"` it is a dropout, stuck for the duty of each period. The loop, reading a motor that stands still, drives it away, and the drive usually trips on the overshoot |
| `motor.<id>` | `phase_open` | a stepper's phase A is open from severity 0.5: its current setpoint is 0, so the motor has the torque of phase B alone, none where the drive's vector points along A and the whole holding torque where it points along B: it holds in some positions and misses steps through the others. An induction motor loses phase a (single-phasing): the converter goes on putting out its voltage, of which only the part across b and c reaches the winding, the current is the one of a single-phase machine, the torque has no starting mean (a rotor at rest does not start) and under load a mean of forward minus backward field with a ripple at twice the frequency; no phase-loss monitoring is simulated, so a field-oriented drive swings around a mean far from its demand (see `docs/model-reference.md`). Refused on a servo, whose winding is one lumped current. `current_limit` scales the amplitude of its current vector: half the current, half the holding torque, and the steps a load beyond it makes it miss |
| `motor.<id>` | `encoder_noise` | noise on the reading with the standard deviation severity × `encoder_noise_at_full_rad` |
| `motor.<id>` | `encoder_eccentricity` | an error once per revolution of the motor, severity × `encoder_eccentricity_at_full_rad` × sin(angle) |
| `motor.<id>` | `eccentric_load` | rotary motors: a torque on the shaft once per revolution, severity × `eccentric_load_at_full` (0.25) of the motor's peak torque × sin(angle) (an eccentric pulley or rotor, a bent screw, a worn seat); the drive has to work against it, and its work on the machine is the energy budget's row `fault` |
| `motor.<id>` | `phase_lost` | a servo's phase weak or open, at the torque's level (one lumped current, no three-phase model): the torque for a current goes with 1 - s sin²(p θ), s severity × `phase_lost_at_full` (1), p the pole pairs. Refused on a stepper and an induction motor, which have `phase_open` |
| `motor.<id>` | `commutation_offset` | the rotor angle the drive commutates by is off by severity × `commutation_offset_at_full_rad` (0.5 electrical): cos of it is left of the torque for a current. Servos and closed-loop steppers |
| `motor.<id>` | `loop_gain_low` | the velocity loop's gain falls to `loop_gain_left_at_full` (0.3). Not for open-loop drives |
| `motor.<id>` | `winding_resistance_up` | the winding's resistance rises to `winding_resistance_up_at_full` (2) times: more copper loss and voltage for the same current |
| `motor.<id>` | `resolver_mismatch` | the reading is off by severity × `resolver_mismatch_at_full_rad` (0.0015) × sin(2 p θ), twice per electrical revolution (sine and cosine of unequal amplitude on a resolver with the motor's pole pairs) |
| `motor.<id>` | `encoder_resolution_loss` | the reading comes in steps of severity × `encoder_step_at_full_rad` (0.003068, 2048 a turn) |
| `motor.<id>` | `turn_short` | severity × `turns_shorted_at_full` (0.05) of one phase's turns are shorted: their EMF drives a current through them that brakes the rotor and heats the winding, and the phase makes that much less of the torque; on a servo it needs `motor.pole_pairs` |
| `motor.<id>` | `ground_short` | from severity 0.5 the winding touches the frame: the drive trips in that step (monitor "ground fault"), whatever `effects.drive_monitoring` is, and again at every enable |
| `motor.<id>` | `rotor_bar_broken` | an induction motor's rotor has 1 + severity × `rotor_bar_resistance_at_full` (0.3) of its resistance along one axis: the torque swings at twice the slip. Refused on the others, which have no bars |
| `motor.<id>` | `phases_swapped` | from severity 0.5 two phases of the cable are crossed: an open-loop stepper and an induction motor turn the other way round; a servo and a closed-loop stepper get -cos(2 p θ) of the torque and shake |
| `motor.<id>` | `transistor_open` | a servo's phase misses severity × `transistor_open_at_full` (1) of the half waves of one sign. Refused on a stepper and an induction motor, which have `phase_open` |
| `motor.<id>` | `hall_steps`, `hall_stuck` | from severity 0.5 a servo commutates by three Hall sensors in place of its encoder: steps of 60 degrees electrical, cos of up to 30 degrees of the torque; with one sensor stuck a sixth of a turn has no torque and two sixths a half |
| `motor.<id>` | `loop_gain_high` | the velocity loop's gains rise to `loop_gain_up_at_full` (3) times: the loop may ring. Not for open-loop drives |
| `motor.<id>` | `current_gain_low`, `current_gain_high` | the current loop's gains fall to `current_gain_left_at_full` (0.3) or rise to `current_gain_up_at_full` (4) times. Not for an induction motor under V/f |
| `motor.<id>` | `current_offset`, `current_gain` | phase a's current sensor is off by severity × `current_offset_at_full` (0.05) of the rated current, or reads severity × `current_sensor_gain_at_full` (0.1) too much: the drive makes a torque that swings once, or twice, per electrical turn. Not under V/f |
| `motor.<id>` | `gate_glitch` | once, when it starts: the inverter puts the whole DC link on the winding for severity × `gate_glitch_at_full_s` (50 µs); with `pattern = "intermittent"` again in each period |
| `motor.<id>` | `drive_fan_stopped` | the drive's heat sink has 1 + severity × `drive_sink_resistance_added` (2) of its thermal resistance: it warms with the square of the current (`drive_sink_share` 0.6 of the derating temperature at the rated current with the fan, `drive_sink_time_constant_s` 300) and takes the current limit to nothing within `drive_sink_derating_band` (0.2) above that temperature |
| `motor.<id>` | `overload_early` | the drive's overload image trips at `overload_room_left_at_full` (0.5) of the room it has above the rated load; it needs `effects.drive_overload` |
| `motor.<id>` | `temperature_sensor_high`, `temperature_sensor_low` | the winding's sensor reads severity × `temperature_sensor_off_at_full_k` (40 K) too much or too little, so the drive trips too soon or lets the winding cook; it needs `effects.winding_heating` and `drive.motor_temperature_trip_rise_k` |
| `motor.<id>` | `sync_lost` | this drive's clock runs apart from the controller's by severity × `clock_drift_at_full` (1e-4) of a cycle in each: its setpoint comes later and later by up to a cycle, and then right again |

**The load-side scale and the fieldbus** (every machine):

| Part | Kind | Model | Needs |
| --- | --- | --- | --- |
| `load_encoder` | `dirt` | the scale loses lines at one place, severity × `scale_dirt_lost_at_full` (0.2 mm, or rad) over `scale_dirt_width` (0.02) at `position_m` (without it the middle of the travel) of `axis`: beyond it the axis reads that much too little | `load_encoder` |
| `load_encoder` | `offset` | the scale reads severity × `load_encoder_offset_at_full` (in the tool axes' units, m or rad) too much on every axis, so the position loop holds the tool that far short of the setpoint | `load_encoder` |
| `fieldbus` | `frame_loss` | each frame of setpoints is lost with the probability severity × `frame_loss_at_full`: the drives keep the frame before, and the clock since the last fresh setpoint runs on (they extrapolate from it) | – |
| `fieldbus` | `latency` | every frame takes round(severity × `latency_cycles_at_full`) profile cycles more, on top of `fieldbus_delay_cycles` and the jitter | – |
| `fieldbus` | `plc_slow` | the controller has a new setpoint only every n-th cycle, n = round(1 + severity × (`plc_slow_cycles_at_full` (4) - 1)): the drives keep the one before | – |
| `fieldbus` | `clock_drift` | `sync_lost` above, of every drive alike | – |
| `reference_switch.<axis>` | `moved` | the switch the axis is homed on sits severity × `reference_switch_moved_at_full_m` (1 mm; `_rad` 0.005) further on: from the next homing (the start, or an enable) every position reads that much too little, and the axis goes that much too far | – |
| `reference_switch.<axis>` | `stuck` | from severity 0.5 it is pressed all the time: the axis takes the place it stands at for the lower end of its travel | – |
| `reference_switch.<axis>` | `lost` | from severity 0.5 it never comes: the drives stay off after the next homing | – |
| `limit_switch.<axis>` | `moved` | both ends' switches sit severity × `limit_switch_moved_at_full_m` (50 mm; `_rad` 0.2) further in | `limit_switch.overtravel_m`, `_rad` |
| `limit_switch.<axis>` | `stuck` | from severity 0.5 it is pressed all the time: any movement of the axis trips the drives | as above |
| `limit_switch.<axis>` | `lost` | from severity 0.5 it never comes: the axis runs on | as above |

`<axis>` is an axis's id where the axes go linearly with the motors, else a motor's (a delta's arms).

**The payload, the process and the air** (every machine; they rebuild the machine's config values, see the model reference):

| Part | Kind | Model | Needs |
| --- | --- | --- | --- |
| `payload` | `mass_error` | the plant's payload weighs `1 + severity × payload_mass_at_full` times the configured mass; the controller still believes the configured one | `payload` |
| `payload` | `cog_shift` | the payload's centre of gravity is `1 + severity × cog_shift_at_full` times as far from the platform's centre as the config says (`mass.payload_offset_m`); refused on a machine that has no such value (today the tripod alone) | `payload` |
| `payload` | `drop` | from severity 0.5 the payload is gone from the plant while the controller goes on thinking it holds it; its energy is booked in the row `fault` | `payload` |
| `payload` | `slips` | the friction under a part that stands on its tool (`payload.product.support = "stands"`, a wafer on its pads) falls to `pad_friction_left_at_full` (0.3): the part slides where the tool asks for more, and is off it after `part_lost_at_m` (20 mm); the signal `fault.part_slid` says how far. Refused with `effects.gripper_dynamics`, where the part hangs in the grip | `payload` |
| `payload` | `stuck` | severity × the payload stays in the gripper when it lets go | `payload` |
| `gripper` | `cup_leaks` | a torn lip lets in `cup_leak_at_full` (3) times the generator's flow at its end vacuum p_v: the cup keeps p_v / (1 + 3 severity). What asks more of the cup or the jaws than they hold falls, until the next grip. With `effects.gripper_dynamics` this and the three below act in the simulated gripper, which says what slips and what is lost | `payload`, a `[gripper]` of kind `"vacuum"` with all its values |
| `gripper` | `supply_low` | the generator's end vacuum falls to `vacuum_left_at_full` (0.3) | the same |
| `gripper` | `jaws_worn`, `spring_weak` | the jaws' friction falls to `jaw_friction_left_at_full` (0.3), their force to `gripper_force_left_at_full` (0.3) | `payload`, a `[gripper]` of kind `"mechanical"` with `grip_force_n` and `friction_coefficient` |
| `process` | `force_spike` | every `process.force*` value is `1 + severity × process_force_at_full` times what the config says; for a spike use an intermittent `pattern` with a short duty | `process_force` |
| `ambient` | `rise` | `thermal_feedback.ambient_c` is severity × `ambient_rise_at_full_k` higher on the plant (the controller expects the configured air) | `thermal_feedback` |
| `ambient` | `drop` | `thermal_feedback.ambient_c` is severity × `ambient_drop_at_full_k` (25) lower: cold grease | `thermal_feedback` |

**Base, frame and floor** (every machine):

| Part | Kind | Model | Needs |
| --- | --- | --- | --- |
| `base` | `not_level` | the machine stands severity × `level_error_at_full_rad` (0.005) out of level about x and about y: its weight has a part along its axes, which the controller does not know of | – |
| `frame` | `warmed` | the frame is severity × `frame_warmed_at_full_k` (15 K) warmer than its foot and grows by `frame_expansion_1_k` (12e-6, steel) over `frame_half_width_m` (0.5) and `frame_height_m` (1.5): the tool is that far off in the room | – |
| `floor` | `vibrates` | the floor swings along x, y and z at up to severity × `floor_speed_at_full_m_s` (2 mm/s), `floor_vibration_hz` (10) times a second | `base_compliance` |

**Wear** (every machine, `crates/sim-components/wear.toml`): a rule per kind scales the config values it finds by key (`*` any run of characters, `?` one) by `1 + severity × (law - 1)`, in steps of 0.05, and the machine is rebuilt from the scaled config, so what a machine derives from a value follows it; the controller keeps the values it was built with (it is not told, unless `fault_options.controller_knows`). A machine with none of the values refuses the fault (`error-fault-needs-value`, naming the keys), and so does one where none of the effects that make the model read them is on (`error-fault-needs-effect`).

| Part | Kind | Values scaled | Law (shipped factor at severity 1) | Needs one of |
| --- | --- | --- | --- | --- |
| `friction` | `lubrication_loss` | Coulomb, stiction, breakaway and viscous friction of guides, motors, joints, slides, legs, tools, cylinders, dancers, idlers | `friction_at_full` (3) | `guide_friction`, `motor_friction`, `joint_friction`, `cylinder_friction`, `dancer_friction`, `telescope_friction` |
| `belt` | `pretension_loss` | `belt.pretension_n`, the bands' | `belt_pretension_left_at_full` (0.4) | `belt_stretch`, `belt_slack`, `band_elasticity`, `belt_damping` |
| `belt` | `softening` | `belt.stiffness_ea_n`, the bands' span stiffness | `belt_stiffness_left_at_full` (0.7) | `belt_stretch`, `belt_slack`, `band_elasticity` |
| `gearbox` | `backlash_growth` | `gearbox.backlash_rad` (and per gearbox), `gearbox.hysteresis_rad` | `gearbox_backlash_at_full` (3); a backlash of 0 stays 0 | `gearbox_backlash` |
| `gearbox` | `stiffness_loss` | `gearbox.stiffness_nm_rad`, `_k2_`, `_k3_` (and per gearbox) | `gearbox_stiffness_left_at_full` (0.6) | `gearbox_backlash`, `gearbox_stiffness_curve`, `joint_elasticity`, `gearbox_lost_motion`, `shaft_torsion` |
| `gearbox` | `efficiency_loss` | `gearbox.efficiency` (and per gearbox) | `gearbox_efficiency_left_at_full` (0.9) | `gearbox_efficiency` |
| `screw` | `preload_loss` | `screw.preload_n` | `screw_preload_left_at_full` (0.3) | – |
| `screw` | `nut_wear` | nut and support stiffness | `screw_stiffness_left_at_full` (0.5) | `screw_stiffness_with_position` |
| `screw` | `drag_up` | `screw.friction_coefficient` | `screw_friction_at_full` (3) | `screw_lead_efficiency` |
| `rack` | `stiffness_loss` | `rack.stiffness_n_m`, `rack_?.stiffness_n_m` | `gearbox_stiffness_left_at_full` | – |
| `rack` | `backlash_onset` | adds to `rack.backlash_m`, `rack_?.backlash_m` (a backlash that starts from 0 has nothing to scale) | `rack_backlash_onset_m` (0.2 mm added) | `gearbox_backlash` |
| `gearbox` | `backlash_onset` | adds to `gearbox.backlash_rad` (and per gearbox) | `gearbox_backlash_onset_rad` (6e-4 rad, 2 arcmin, added) | `gearbox_backlash` |
| `belt` | `hardening` | stiffness up (`belt_stiffness_up_at_full`, 1.3) and damping down (`belt_damping_left_at_full`, 0.6) | two laws | `belt_stretch`, `belt_slack`, `band_elasticity` |
| `belt` | `over_tension` | the pretension up | `belt_pretension_up_at_full` (1.5) | `belt_stretch`, `belt_slack`, `band_elasticity`, `belt_damping` |
| `guide` | `friction` | a guide's Coulomb, stiction and viscous friction; `guide.x` names the axis (a key is the axis's when its first segment ends in `_x` or a segment is `x`) | `guide_friction_at_full` (5) | `guide_friction` |
| `spring` | `fatigue` | the force of a follower's spring and its preload, a dancer's air spring | `spring_left_at_full` (0.6) | – |
| `indexer` | `play_growth` | adds to `indexer.locking_play_rad` | `locking_play_onset_rad` (0.002 rad added) | – |
| `belt` | `tooth_wear` | the pull at which the teeth climb out (`belt.tooth_jump_factor`) and the teeth's stiffness in series with the belt (`belt.tooth_mesh_stiffness_n_m`); by hand on the upright single axis the worn teeth let go of 25.889 kg where the healthy ones hold 28.5765 kg | `tooth_jump_factor_left_at_full` (0.6), `tooth_mesh_stiffness_left_at_full` (0.5) | `belt_tooth_jump` |
| `motor` | `commutation_error` | adds to `motor.ripple_fraction`: a torque-level ripple at the motor's `ripple_order` (a servo has one current, not phases; the stepper's and the induction motor's phases are `phase_open`) | `commutation_ripple_added` (0.15 added) | `torque_ripple` |
| `motor` | `brake_wear` | `motor.brake_torque_nm` times the law (a worn or oiled lining holds less: the disabled vertical axis slides) | `brake_torque_left_at_full` (0.4) | `holding_brake` |
| `motor` | `cogging_up` | `motor.cogging_nm` (damaged magnets, an eccentric rotor) | `cogging_up_at_full` (3) | `torque_ripple` |
| `cylinder` | `seal_leak` | adds to `cylinder_?.seal_leak_c_dm3_s_bar` (a new key, 0 for a tight seal): air passes from the chamber of higher pressure to the other, ṁ = ρ0 C Δp | `seal_leak_added` (0.02 l/(s bar)) | – |
| `cylinder` | `oil_seal_leak` | the same of a hydraulic cylinder: adds to `cylinder_?.seal_leak_l_min_bar` | `oil_seal_leak_added` (0.01 l/(min bar)) | – |
| `worm` | `self_locking_lost` | `worm.friction_coefficient` times the law (a worm that back-drives) | `worm_friction_left_at_full` (0.2) | – |
| `structure` | `loosening` | the base's, frame's, gantry's, arm's and tool flex's stiffness | `structure_stiffness_left_at_full` (0.7) | `base_compliance`, `frame_compliance`, `tool_flex`, `link_bending`, `arm_bending`, `joint_elasticity` |
| `cable_chain` | `stiffening` | `cable_chain.drag_n` | `cable_chain_drag_at_full` (3) | `cable_chain` |
| `cooling` | `fouling` | not a config value: every part that warms (`effects.part_heating`) gets its thermal resistance, and its time constant with it (the heat capacity stays), `1 + severity × (law - 1)` times as large | `cooling_resistance_at_full` (1.5) | `part_heating` |

**Failures with no half** (the same rule table, `discrete = true`): the whole change from severity 0.5 up, none below, so a ramp passes the middle and the part is gone. A part that stays in the model with a stiffness of 1e-4 (the model needs a positive one) is parted; a friction of 1000 times is seized (no drive here can turn against it). Such friction stops a part within microseconds; the step is cut finer for it while the fault lasts, up to 256 parts, and the run takes that much longer. They are not in the slider and each acts on every value of its machine that its keys find (a machine with two belts has both parted; `guide.x` or `joint.1` pick one by name where the config has a value per axis).

| Part | Kind | Values | Law |
| --- | --- | --- | --- |
| `belt` | `cut` | the belt's stiffness and damping to 1e-4, its pretension to 1e-6, the belt's energy is the row `fault` | `belt_cut_stiffness_left`, `belt_cut_pretension_left` |
| `band` | `cut` | the wrist and elbow bands, the same | `band_cut_stiffness_left`, `band_cut_pretension_left` |
| `rope` | `parted` | the crane's rope stiffness and damping to 1e-4 | `rope_cut_stiffness_left` |
| `cable` | `snap` | the cable robot's cables, all together (one cable by itself needs a per-cable stiffness the models do not have) | `rope_cut_stiffness_left` |
| `web` | `break` | the web's modulus to 1e-4 | `web_break_modulus_left` |
| `guide`, `gearbox`, `joint`, `idler`, `dancer` | `seized` or `stuck` | the Coulomb (and stiction, breakaway) friction of the guide, of the motor's bearing (the gearbox's input), of the joint, of the idler, of the dancer, times `seized_friction_at_full` (1000) | `seized_friction_at_full` |
| `screw` | `seized` | the nut's friction coefficient times 30 | `screw_seized_friction_at_full` |
| `belt` | `tooth_shear` | several teeth stripped: the pull at which the belt jumps to 0.15 of its value and the teeth in mesh to 0.5 (the upright single axis's threshold falls from 28.5765 kg to 9.786 kg); not in the slider | `tooth_shear_jump_factor_left`, `tooth_shear_teeth_in_mesh_left` |
| `coupling` | `shear` | the gearbox's and the shaft's torsional stiffness and damping to 1e-3 | `coupling_shear_stiffness_left` |

**Once per revolution, tooth or ball, and at one place of the travel** (every machine that has the part, `crates/sim-components/disturb.toml`). The turning ones act on the motor's shaft, n times per revolution of the motor (`gearbox.ratio` i between the motor and what it drives); their size is a share of the motor's peak torque. A selector names the motor (`bearing.m`); without one all motors have it. The orders come from the geometry in `[fault_law]`, each an [estimate] to be replaced by the part's own: the bearing's `bearing_balls` (9), `bearing_ball_diameter_m` (7.94 mm) and `bearing_pitch_diameter_m` (39.04 mm, a 6205), the planetary stage's `gear_planets` (3) and `gear_sun_teeth` (18), the screw's `screw_ball_diameter_m` (3.175 mm).

| Part | Kind | Times per motor revolution | Size at severity 1 |
| --- | --- | --- | --- |
| `bearing` | `outer_race`, `inner_race`, `ball`, `cage` | n/2 (1 ∓ d/D) = 3.585 and 5.415, D/d - d/D = 4.714, 1/2 (1 - d/D) = 0.398 | drag up to `bearing_ripple_at_full` (0.04) |
| `gearbox` | `broken_tooth` (sun), `broken_ring_tooth` | planets × (1 - 1/i), planets / i | a bump over a tenth of each period, `broken_tooth_at_full` (0.2) |
| `gearbox` | `pitting` | the tooth mesh, sun teeth × (1 - 1/i) | drag up to `pitting_ripple_at_full` (0.05) |
| `gearbox` | `wave_generator_worn`, `spline_ripple` | 2, the strain wave's ellipse | drag up to 0.04; a torque of `misalignment_at_full` (0.1) |
| `coupling` | `misaligned` | 2 | a torque of 0.1 |
| `pulley` | `eccentric`, `misaligned`, `foreign_body` | 1/i | a torque of 0.1; drag up to `flange_rub_at_full` (0.08); a bump of 0.2 |
| `belt` | `flange_rub` | the same at every angle | drag of `flange_side_friction_at_full` (0.03) of the pretension at the pulley's radius |
| `belt` | `contaminated` | the teeth of the pulley, 2π r / pitch / i | a torque of `tooth_mesh_ripple_at_full` (0.03) |
| `idler` | `eccentric`, `bearing` | 1/i × pulley over idler radius, and that times 3.585 | a torque of 0.1; drag up to 0.04 |
| `screw` | `pitting`, `ball_return`, `support_bearing` | a spot on the shaft passing the balls, the balls entering the return, the outer race, each / i | drag up to 0.05, 0.05, 0.04 |
| `screw` | `bent` | the same at every angle, by the speed | a shaft with a bow of severity × `screw_bow_at_full_m` (0.3 mm) swings out by e / √((1 − ρ²)² + (2 ζ ρ)²), ρ its speed over the critical one, ζ `screw_whirl_damping` (0.03), and takes the drag its damping makes of that; it needs `screw.root_diameter_m`, `length_m` and `mounting` |
| `roll` | `out_of_round`, `splice` | 1/i | a torque of 0.1; a bump of 0.2 |
| `brake` | `dragging` | the same at every angle | drag of `brake_drag_at_full` (0.15) of the brake's holding torque |

The others sit at `position_m` of an axis (`guide.x`; without a selector the axis or axes that have the part). They need a machine that takes a force at its carriage (`error-fault-needs-elastic` otherwise), the errors a drive train that gives too (`effects.belt_stretch`).

| Part | Kind | What it does | Size at severity 1 |
| --- | --- | --- | --- |
| `guide` | `dent`, `dry_zone`, `dirt` | friction F sin² over the spot | 10, 3, 4 times the guide's Coulomb friction over 20, 200, 80 mm |
| `guide` | `rail_step` | a jolt, against and then with the motion, no net work | 10 times the Coulomb friction over 10 mm |
| `cable_chain` | `snag` | friction F sin² | 20 times `cable_chain.drag_n` over 50 mm |
| `belt` | `cord_break`, `foreign_body` | the carriage stands E sin² ahead of its drive | 0.2 mm over 30 mm; 0.5 mm over 20 mm |
| `belt` | `tracking_off` | from `position_m`, where it runs true, the belt steers aside: it meets the flange after `tracking_touch_travel_m` (0.2 m) / severity of travel and has climbed it after as much again; the drag grows between the two | `tracking_jam_at_full` (2) times the pretension |
| `idler` | `runout` | the belt is longer and shorter by twice the throw, once per turn of the idler: the carriage gives way by the share of the loop on the side without it | a throw of `idler_runout_at_full_m` (0.2 mm) |
| `guide` | `play` | the other linear axes, which the guide's carriage bears, move within the clearance before the rail holds them | `guide_play_at_full_m` (50 µm) either way |
| `guide` | `rail_bowed` | the other linear axes stand E sin(π u) off over the travel | `rail_bow_at_full_m` (0.2 mm) |
| `linear_motor` | `chips` | friction F sin² | `chips_drag_at_full` (0.02) of the magnets' attraction over 30 mm |
| `rack` | `broken_tooth`, `segment_joint`, `pitch_error` | E sin² at the tooth; E more beyond the joint; E sin(2π x / P) all along | 0.3 mm and 0.1 mm over 6.7 mm; 0.05 mm with P = 0.5 m |
| `screw` | `lead_error` | E x, from `position_m` | 0.1 mm per metre |
| `stop` | `moved` | the end stop at the upper end of the axis's travel stands further in than it should (needs `hard_stops`) | `stop_moved_at_full_m` (50 mm), `_rad` (0.2) |
| `hose` | `stiff` | a turning axis's hose package pulls it back to `position_m` (rad; by default where it starts) like a spring | `hose_stiffness_at_full_nm_rad` (20) |
| `hose` | `snagged` | caught on something it holds the axis back beyond `position_m` alone | `hose_snag_stiffness_at_full_nm_rad` (500) |

**Parts of one machine.** `sim-cli faults MACHINE` lists them with what they need. `<n>` counts from 1.

| Part | Kind | Model | Law at severity 1 | Needs |
| --- | --- | --- | --- | --- |
| `link.<n>` (arms) | `tube_filled` | the link's mass and inertia | `link_filled_mass_at_full` (1.5 times) | – |
| `link.<n>` | `bearing_play` | worn bearings let the link tip across its joint's axis, to the side its load leans | `bearing_tilt_at_full_rad` (0.002) | – |
| `link.<n>` | `dented` | its bending stiffness | `dent_stiffness_left_at_full` (0.7) | `link_bending` |
| `link.<n>` | `yields` | above the moment of the law / severity at its joint it bends, against `link_yield_damping_nm_s_rad` (2000), and stays bent: a crash that leaves its mark | `link_yield_moment_at_full_nm` (300) | `joint_elasticity` |
| `joint` (arms) | `bolts_loose` | play of a link on its gearbox's flange, about the joint and across it | `link_bolt_play_at_full_rad` (0.004) | – |
| `bar.<n>` (arms with a bar) | `joint_loose` | the pins' clearance over the lever: play in the bar's rocking | `pin_clearance_at_full_m` (0.2 mm) | `bar_rocking` |
| `rod.<n>` (deltas with three pairs of rods) | `joint_seized` | its ball holds the platform's tilt by a moment | `joint_grip_at_full_nm` (1) | what `rod_break` needs |
| `rod.<n>` | `joint_worn` | the ball moves in its socket all round, and comes out above `worn_socket_hold_at_full_n` (400) / severity | `socket_play_at_full_m` (0.2 mm) | the same |
| `rod.<n>` | `springs_weak` | the socket lifts off the ball above the pull the springs have left, and is off it after `socket_depth_m` (5 mm) | `rod_springs_hold_at_full_n` (40) | the same |
| `rod.<n>` | `joint_released` | the rod is off its ball: the platform has five left, the rod hangs from its other end | – | the same |
| `rod.<n>` (also D2 and H4) | `length_error`, `bent` | made too long; bowed, so too short by (π b)² / 4 l and softer | `rod_length_error_at_full_m` (0.5 mm); `rod_bow_at_full_m` (10 mm), `rod_bending_stiffness_nm2` (52.7) | – or the same |
| `arm.<motor>` (deltas with arms) | `length_error` | an upper arm made too long | `arm_length_error_at_full_m` (0.5 mm) | – |
| `belt.<n>` (linear delta, T-gantry) | `cut` | one section of one belt | – | `belt_stretch` |
| `stop.<n>`, `stop.x`, `stop.y` (linear delta, crane) | `moved` | the stop of that carriage | `stop_moved_at_full_m` (50 mm) | `hard_stops` |
| `cable.<n>` (cable robot) | `slack` | its winch has paid out too much | `cable_paid_out_at_full_m` (10 mm) | `cable_stretch` |
| `cable.<n>` | `stretched` | longer for good, and softer | `cable_creep_at_full` (0.005), `cable_stretched_stiffness_left_at_full` (0.8) | the same |
| `cable.<n>` | `frayed` | fewer strands: softer, and it snaps above what is left of `cable.breaking_load_n` | `strand_stiffness_left_at_full` (0.7), `cable_strength_left_at_full` (0.3) | the same |
| `cable.<n>` | `pulley_detached` | from severity 0.5 the cable runs straight from its drum to the platform | – | the same |
| `cable.<n>` | `caught` | it hangs on something halfway, which holds a difference in pull | `cable_snag_grip_at_full_n` (200) | the same |
| `wheel.bridge`, `wheel.trolley`, `wheel.side_b` (crane) | `slip` | a greasy rail: the wheels pass the law's share / severity of the motor's peak torque; `side_b` the far side alone, with `bridge_skew` | `wheel_grip_share_at_full` (0.1) | – |
| `hook` (crane) | `caught` | the hook block hangs on something where it is | `hook_snag_stiffness_at_full_n_m` (5e5) | – |
| `tool` (T-gantry) | `loose_on_flange` | play of the Z axis with its tool before the lean's spring holds it | `tool_play_at_full_m` (0.2 mm) | `tool_flex` |
| `roll.unwind`, `roll.rewind` (winder) | `core_slip` | the roll slides on its shaft above a share of the web tension's torque at the full roll, `core_grip_share_sound` (3) falling to the law | `core_grip_share_at_full` (0.5), `core_stiffness_nm_rad` (2e4) | `web_stretch` |
| `brake.unwind`, `brake.rewind` (winder) | `stuck_open` | from severity 0.5 that roll's brake does not engage | – | `holding_brake` |
| `dancer` (winder) | `pressure_lost` | the air of the dancer's cylinder | `dancer_pressure_left_at_full` (0.1) | – |
| `cam` (disc cam) | `worn` | the lift falls short, in proportion to itself | `cam_wear_at_full_m` (0.3 mm) | – |
| `rod` (slider-crank) | `bearing_worn` | clearance in the pin at the slider, a stiff contact on either side | `crank_pin_clearance_at_full_m` (0.2 mm), `crank_pin_stiffness_n_m` (1e8), `crank_pin_damping_ratio` (0.1) | – |
| `toggle` (toggle press) | `pin_worn` | the same at the ram | the same | – |
| `valve.<cylinder>` (pneumatics) | `stuck` | from severity 0.5 the valve stays in the position it has, a proportional one at its opening | – | – |

**Parameters that are wrong** (rules of `wear.toml`, not in the maintenance slider, and the belt's build errors):

| Part | Kind | Values | Law | Needs one of |
| --- | --- | --- | --- | --- |
| `gearbox` | `wrong_ratio` | `gearbox.ratio` (per gearbox, or an arm's `arm.gear_ratios`; a ratio of 1 is a coupling and stays) from severity 0.5; the axis is homed where it stands. Refused on a stepper, and where all ratios are 1 | `wrong_ratio_factor` (0.8) | – |
| `belt` | `tooth_short`, `tooth_long` | the pretension by EA × `belt.tooth_pitch_m` over the loop, `belt_loop_per_travel` (2.2) times the longest travel; a long one keeps at least a twentieth | – | `belt_stretch`, `belt_slack`, `belt_damping` |
| `belt` | `tensioner_stuck` | the pretension by EA × `tensioner_stuck_strain` (2.75e-4) | – | the same |
| `belt.<section>` | `cut`, `pretension_loss` | machines from files: one section of a belt | `belt_pretension_left_at_full` (0.4) | `belt_stretch` |
| `screw` | `preload_high` | `screw.preload_n` | `screw_preload_up_at_full` (2) | – |
| `guide` | `block_seized` | Coulomb and stiction friction from severity 0.5 | `block_seized_friction_at_full` (10.75) | `guide_friction` |
| `web` | `slack` | `web.tension_n` | `web_tension_left_at_full` (0.3) | – |
| `cylinder` | `supply_low`, `cushion_failed` | the supply pressure; the cushion's bleed | `supply_pressure_left_at_full` (0.6), `cushion_bleed_up_at_full` (20) | –; `cylinder_cushion` |
| `cable`, `rope` | `frayed` | EA | `strand_stiffness_left_at_full` (0.7) | `cable_stretch`; `rope_stretch` |
| `winch` | `friction` | the winch's Coulomb and viscous friction | `friction_at_full` (3) | `winch_friction` |
| `telescope` | `jammed` | the telescope's slide friction from severity 0.5 | `seized_friction_at_full` (1000) | `telescope_friction` |
| `linear_motor` | `gap_closed`, `gap_opened` | the attraction on the guide; the motor's force constant and back-EMF with the root of it | `attraction_up_at_full` (1.3), `attraction_left_at_full` (0.7) | – |
| `web` | `wrinkled` | `web.modulus_pa` (the tension runs in the strips that are tight; the web's mass is all there) | `web_width_carrying_at_full` (0.5) | `web_stretch` |
| `stop` | `damaged` | the end stops' stiffness and damping | `stop_left_at_full` (0.1) | `hard_stops` |
| `joint_stop` | `moved` | the range a joint's stops leave (`joint.max_angle_deg`, a leg's or a dancer's stroke, a drum's capacity) | `stop_range_left_at_full` (0.8) | `hard_stops` |
| `crossbeam` | `bolts_loose` | the bridge's stiffness against going askew | `crossbeam_stiffness_left_at_full` (0.2) | `gantry_yaw`, `bridge_skew` |
| `upper_arm` | `dented`, `tube_filled` | a delta's upper arms: their bending stiffness; their mass and inertia | `dent_stiffness_left_at_full` (0.7), `link_filled_mass_at_full` (1.5) | `link_elasticity`, `arm_bending`; – |
| `guide` | `rail_sag` | `beam.bending_stiffness_nm2` (a rail that lost a support spans twice the length: 1 / 2³) | `rail_stiffness_left_at_full` (0.125) | `beam_sag`, `beam_vertical_mode` |

`pulley/misaligned` and `belt/flange_rub` push the pulley's bearing sideways by severity × `belt_side_load_at_full` (0.5) of its radial load, which counts in its equivalent load (`radial_load_equivalent`, and with it the bearing's life). The winder's `roll.unwind` and `roll.rewind` take `eccentric`: the roll's core sits severity × `roll_eccentricity_at_full_m` (1 mm) off its shaft, so the web winds up more and less once per revolution (needs `web_stretch`). `guide/play` and `guide/rail_bowed` are refused on a machine with one linear axis alone (`error-fault-needs-cross-axis`): nothing stands across it that could show them. The winder's `dancer` takes `sensor_drift`: its position sensor reads severity × `dancer_sensor_offset_at_full_m` (5 mm) too much, and the position loop trims the dancer that far to the other side (needs `dancer.position_loop`).

**The maintenance slider**: `maintenance.level` (0 well kept, 1 neglected), `maintenance.start_s` and `maintenance.ramp_s` (as a fault's) put every kind of wear above that has values and its effect on in the machine at that one severity, each through its own law. It is a list of faults like any other, in the fault report. Instead of `level`, `maintenance.hours` gives the age of the machine: the level is `(hours / life)^shape` (at most 1), with the life `service_life_h` (shipped 20 000 h: ball screw makers' design lives are 10 000 h for industrial machinery to 20 000 h for machine tools at L10, [MISUMI's selection](https://th.c.misumi-ec.com/book/THA_EconomySeries_e-catalog2025/files/basic-html/page1678.html), [THK](https://www.thk.com/eu/en/products/ball_screw/selection/0010/); planetary gearbox catalogues rate their service life at more than 20 000 h, e.g. [GAM](https://www.slideshare.net/slideshow/gam-inline-gearreducerscatalog/39777410), under stated load and speed, the bearings' L10 designed above 5 000 h at a service factor of 1 ([Design News](https://www.designnews.com/automation-motion-control/bearing-life-prediction-gearboxes-applied-overhung-loads)); belt makers give service factors and no life in hours; and the real life falls with the cube of the load) and the shape `wear_exponent` (1, linear; above 1 the machine stays good and then wears out fast), both [estimate]s that `maintenance.life_hours` and `maintenance.wear_exponent` replace for one config. `hours` together with `level` is refused. The cooling's fouling is part of the slider where `effects.part_heating` is on. No maker publishes the wear of a whole machine, so the laws are an assumption to replace with a measured service life.

**The supply the drives share** (every machine):

| Part | Kind | Model | Needs |
| --- | --- | --- | --- |
| `supply` | `mains_sag` | the mains, and with it the bus voltage the rectifier holds and the winding's voltage limit, at `1 - severity (1 - mains_sag_at_full)` (the controller sees its own bus voltage too: it is the drive's measurement) | – |
| `supply` | `mains_high` | the same upwards, to `mains_high_at_full` (1.15) times: the link stands nearer to the chopper's threshold and the overvoltage trip | – |
| `supply` | `phase_loss` | from severity 0.5 the rectifier has one line voltage left: it gives abs(sin 2π f t) of its peak, f `mains_frequency_hz` (50), and the capacitors feed the drives in between | `dc_link` |
| `supply` | `regen_failed` | from severity 0.5 the line module feeds nothing back: the braking energy goes to the capacitors and the braking resistor | `regenerative_supply` |
| `supply` | `outage` | from severity 0.5 the drives are disabled and every enable is undone while it lasts; the brake, where there is one, engages | – |
| `dc_link` | `capacitor_ageing` | the capacitance is `1 - severity (1 - capacitance_left_at_full)` of the rating: the same braking energy lifts the link higher, to the chopper's threshold sooner | `dc_link` |
| `dc_link` | `resistor_open` | from severity 0.5 the braking resistor takes nothing (its peak power is 0): past the threshold the voltage rises on to the overvoltage trip | `dc_link` |
| `dc_link` | `resistor_undersized` | the braking resistor has `1 - severity (1 - resistor_size_left_at_full)` (0.4) of its powers, peak and continuous | `dc_link` |
| `dc_link` | `resistor_fouled` | dust on it leaves it as much of its cooling, by `resistor_cooling_left_at_full` (0.4): it gets hotter and stays so for longer | `braking_resistor_heating` |
| `brake` | `engages_late`, `releases_late` | the holding brake takes severity × `brake_late_at_full_s` (0.1 s) longer to hold, or to let go: a disabled vertical axis falls before it holds, a drive already on pushes against it | `holding_brake` |
| `belt` | `tooth_skip` | single axis with `effects.belt_tooth_jump`: from severity 0.5 the belt slips one tooth pitch over the pulley, once (a restored run does not skip again); the strain it puts into the belt is booked as the `fault` row of the energy budget, and the belt may jump on by itself afterwards | `belt_tooth_jump` |
| `gearbox` | `tooth_skip` | a config with `gearbox.tooth_skip_rad` and `effects.belt_stretch` (the single axis): from severity 0.5 the input of the gear jumps once by that angle ahead of the flanks, the way the torque drives it; the springs see the twist they had, so no energy is booked, the carriage ends off by the angle over the ratio and the drive sees a step in the following error; the offset is in the run's memory (a restored run does not skip again) | `belt_stretch` |
| `segment.<n>` | `force_loss` | mover track: the severity itself is the share of the force constant the coils of segment n have lost (1 is dead); a mover gets `1 - loss` of the force for its current, the loss weighted by the share of its magnet plate over each segment, and the closed loop takes more current for it | – |
| `cable.<n>` | `snap` | cable robot with `effects.cable_stretch`: from severity 0.5 cable n pulls and weighs nothing and holds no energy; the others carry the platform or lose it | `cable_stretch` |
| `cable.<n>` | `anchor_shift` | cable robot: cable n's pulley on the frame gives way towards the frame's middle by severity × `cable_anchor_shift_at_full_m` (0.03 m) | `cable_stretch` |
| `cable.<n>` | `spooling` | cable robot: cable n lies on its own turns, the drum's radius larger by severity × `drum_radius_added_at_full` (0.08); the cable is right at the start pose and off by that share of what the drum has paid out since | `cable_stretch` |
| `link.<n>` | `bent` | arms (joint kit): a kink of severity × `link_bend_angle_at_full_rad` (0.02) in link n's middle; all beyond it is turned and shifted, the joints stand where the controller wants them | – |
| `link.<n>` | `crack` | arms: link n's bending stiffness at `1 - severity (1 - crack_stiffness_left_at_full)` (0.5), and where the nominal bending stress at its root passes `crack_fracture_stress_at_full_pa` (8e7) / √severity it breaks as below | `link_bending` |
| `link.<n>` | `link_break` | arms: from severity 0.5 link n is broken at `link_break_at` (0.5) of its length; what is beyond, payload too, falls | – |
| `bar.2` | `bar_break` | palletiser: from severity 0.5 the rod that holds the forearm is gone and the forearm turns freely about the elbow | `bar_rocking` |
| `rod.<n>` | `rod_break` | D3, D4, linear delta (n = 1 to 6), H4 (1 to 8), rods 2 k - 1 and 2 k on arm or column k: from severity 0.5 the rod falls. The H4's plate stays held (one rod only; a second is refused); the others' platform is a rigid body on the rods left, springs of `rod_axial_stiffness_n_m` (5e6) with `rod_axial_damping_n_s_m` (200) | – |
| `arm.<motor id>` | `arm_break` | D3, D4: from severity 0.5 the upper arm is broken at `link_break_at` of its length; the rest falls with both its rods | – |
| `brake` | `stuck_open` | from severity 0.5 the holding brake never engages: a disabled vertical axis falls | `holding_brake` |
| `brake` | `stuck_closed` | from severity 0.5 the holding brake stays engaged with the drives on: it drags at every speed, and the drive pushes against it with the brake torque | `holding_brake` |

On the machines:

| Machine | Part | Kind | Model | Needs |
| --- | --- | --- | --- | --- |
| single axis | `guide` | `friction` | Coulomb, stiction and viscous friction of the guide times 1 + severity (`guide_friction_at_full` - 1) | – |
| T-gantry | `guide.x`, `guide.z` | `friction` | the same, on that guide only | – |
| T-gantry | `belt.1`, `belt.2`, `belt.3` | `cut` | the belt section tears at severity 0.5 and over (no half): it pulls on nothing and holds no energy; the energy it held is booked in the row `fault`. Section 2 carries the Z axis; the slack law (`belt_slack`) must stay on, else the two other sections hold the Z axis up in compression | `belt_stretch` |
| D3 and every spatial delta of a machine file | `drive.<motor id>`, e.g. `drive.1` | `shear` | the drive train shears at severity 0.5 and over: its gearbox passes no torque either way, the arm is free (gravity, its joint's friction and stops), the motor turns on its own, held only by its brake; the spring's energy is booked in the row `fault` | `joint_elasticity` |

## `[conveyor]`

Picking from a moving belt conveyor (goal 3), for every machine whose tool axes are Cartesian positions: the deltas D3, D2 (x and z only: a belt along x), D4 and the linear delta, and the gantries. Only in C and the conveyor examples beside the other machines' defaults (T-gantry: a belt at 0.1 m/s, a part every 5.0 s, its pass about 3.6 s; D2, D4, linear delta: 0.3 m/s, a part every 1.0 s, each picking all 60 a minute); no default config has the table, and a config without it runs its `[[cycle.segment]]` as before. With it (and `enabled = true`) the cycle (`--cycle`, `analyze`, `verdicts`, the app's cycle) is one pass per part instead of the segments, which stay in the file unused: from rest above the place to above the part, meeting it with the belt's speed; down onto it, the grip moving with it, up; to above the place, down, the release (moving with a second belt, if the place is on one), up; and, from a moving place, to rest above it. How each move is planned, and what is a pick or a miss, is in the [model reference](model-reference.md#picking-from-a-conveyor). All keys are choices of the process, not properties of the machine: no `[bounds]`. Poses and directions are tool coordinates, one value per axis (0 on the D4's rotation).

| Key | Unit | Meaning | C |
| --- | --- | --- | --- |
| `enabled` | true/false | The cycle picks from the belt; `false` runs `[[cycle.segment]]` | true |
| `direction` | – | Along the belt, one value per axis; scaled to length 1, not all 0 | [1, 0, 0] |
| `speed_m_s` | m/s | The belt's speed, not negative (0: parts stand where they come) | 0.3 |
| `ramp_s` | s | The belt reaches its speed this long after the start, at a constant acceleration (0: at once). Parts are picked during the ramp too, met where they are with their speed then | 0 |
| `origin` | m | The grip pose of a part where it enters the belt, belt position 0 | [−0.5, 0.25, −0.8] |
| `length_m` | m | The belt's length from the origin, above 0; the 3D view draws it and the parts on it | 1.0 |
| `pitch_s` | s | Parts pass the origin at n `pitch_s` + each of `arrivals_s`, n = 0, 1, …; above 0 | 1.0 |
| `arrivals_s` | s | The times within a pitch, at least one, each from 0 to below `pitch_s` | [0.0] |
| `window_m` | m | The stretch along the belt from the origin in which a grip may run, [start, end], 0 ≤ start ≤ end ≤ `length_m`. A part the tool would meet before the start is waited for; one whose grip would end beyond the end is missed | [0.3, 0.8] |
| `lift` | m | Added to a grip or place pose for the pose above it, which the tool comes from and lifts to | [0, 0, 0.05] |
| `grip_s`, `release_s` | s | How long the tool moves with the part while the gripper closes, and with the place while it opens; the payload is attached at the end of the grip and let go at the end of the release | 0.035, 0.035 |
| `place` | m | The place pose | [0, −0.3, −0.8] |
| `place_direction`, `place_speed_m_s` | –, m/s | A second belt the place lies on, as `direction` and `speed_m_s`; speed 0: a fixed place | [1, 0, 0], 0 |
| `tracking_tolerance_m` | m | The verdict `pick-tracking`: the most the tool may be from the part along the belt during a grip, above 0 | 0.001 |

**`[conveyor.source]`** (optional; every key of it is needed where it is there): where the parts come and how they lie. Without it they come by `pitch_s` and `arrivals_s`, all in the same place.

| Key | Unit | Meaning |
| --- | --- | --- |
| `arrival` | – | `"pattern"`: by `pitch_s` and `arrivals_s`; `"random"`: at random (Poisson) with the pattern's mean gap, `pitch_s` / the number of `arrivals_s` |
| `min_gap_s` | s | With `"random"`: the least time between two parts, below the mean gap; the rest of the gap is exponentially distributed |
| `seed` | – | A whole number; the same seed gives the same parts on every computer |
| `spread` | m, rad | One value per axis: a part lies anywhere within ± this of the grip pose, evenly |
| `camera_error` | m, rad | One value per axis: the tool goes to where the camera sees the part, within ± this of where it lies; `pick-tracking` counts only along the belt |
| `kinds` | – | Kinds of parts, `[{ name = "a", share = 3.0, place = [0.1, -0.3, -0.8] }]`: how often each comes beside the others, and where it is placed (`place = []`: at `conveyor.place`); `[]`: one kind |

The results: `analyze` says the picks a minute (60 / the measured pass's time, one part per pass), the tracking error and the parts missed a minute on its error stream; `verdicts` judges `pick-tracking` against `tracking_tolerance_m` and `parts-missed` (parts a minute that pass the window unpicked) against 0.

## `[gripper]`

The gripper of the `[[cycle.segment]]` cycle, with `effects.gripper_time` (in `scissor-lift.toml`; any config may add the switch and the table, and a config without them grips and lets go at once on arrival, the payload's mass a step). Where a segment changes the gripper's state, its dwell lasts at least the gripper's time (rounded up to whole profile cycles), and over that time the machine carries a share of the payload's mass that rises linearly from 0 to 1 while it grips and falls from 1 to 0 while it lets go; the gripper counts as holding once it is done. The machines whose payload is a mass take the share (the machine files, the joint kit's arm, slide and table, the deltas, the hexapods, the tripod, the SCARA, the cable robots, the movers, the wafer handler, the winder, the crank and cam mechanisms); the overhead crane's sling and a joint arm's swinging payload (`effects.payload_swing`) come and go as a step when the gripper is done. No default time is assumed: without the table the mass is a step. A conveyor's pass keeps its own `grip_s` and `release_s`. The model is in the [model reference](model-reference.md); the verdict `gripper-hold` needs `kind = "vacuum"` with the cup's keys and `ratings.gripper_safety_factor`, and is given without `effects.gripper_time` too. Where a product hangs under a cup (`[payload.product]`) and one of them is missing, the checks that were not judged name it.

On a gripper of kind `"vacuum"`, `parts.cup` and `parts.ejector` put a catalogue cup (`"VAS-30-1/8-NBRx4"`: four of them) and ejector (`"VN-07-H"`) in: the cup's area and volume, the ejector's flow, vacuum and venting flow. The hose's volume is not in the cup's: add it with `--set gripper.cup_volume_m3`.

| Key | Unit | Meaning | Example (estimate) |
| --- | --- | --- | --- |
| `kind` | – | `"mechanical"` (jaws) or `"vacuum"` (a cup and a vacuum generator) | `"vacuum"` |
| `close_s`, `open_s` | s | Jaws: the time to close and to open, from the gripper's data sheet (a pneumatic parallel gripper of 16 to 25 mm stroke: 30 to 80 ms) | 0.05, 0.04 |
| `cup_volume_m3` | m³ | Vacuum: the volume evacuated, the cup and its hose to the generator (a 30 mm bellows cup and 0.5 m of 4 mm hose: about 2e-5, bounds 1e-5 to 4e-5) | 2.0e-5 |
| `generator_flow_m3_s` | m³/s | The generator's suction flow (a small ejector: 10 to 20 l/min, 1.7e-4 to 3.3e-4) | 1.67e-4 |
| `vacuum_pa` | Pa | The vacuum it reaches, as a pressure difference to the air (ejectors: 60 to 90 kPa) | 80000 |
| `holding_pressure_pa` | Pa | The vacuum switch's level at which the grip counts as made and the move starts, below `vacuum_pa` | 60000 |
| `vent_flow_m3_s` | m³/s | The flow that vents the cup (an ejector pulse: about four times the suction flow) | 6.67e-4 |
| `release_pressure_pa` | Pa | The vacuum at which the part is let go, below `vacuum_pa` | 10000 |
| `cup_area_m2` | m² | The cup's effective area (30 mm: 7.07e-4) | 7.07e-4 |
| `friction_coefficient` | – | The cup's friction on the part sideways (rubber on dry sheet metal 0.5, on oily 0.1 to 0.2); the jaws' for the faults of `gripper` | 0.5 |
| `grip_force_n` | N | Jaws: the force of each jaw. Only the faults `gripper/jaws_worn` and `gripper/spring_weak` read it, and refuse without it | 60 |

With `effects.gripper_dynamics` the table also has the keys below (as shipped in `machines/gripper-portal.toml`, all of them
[estimate]); `close_s` and `open_s` are then not read. The model is "The gripper as a moving body" in the
[model reference](model-reference.md#the-gripper-as-a-moving-body).

| Key | Unit | Meaning | gripper-portal |
| --- | --- | --- | --- |
| `jaw_drive` | – | Jaws: `"pneumatic"` or `"electric"` | "pneumatic" |
| `jaw_mass_kg`, `jaw_travel_m`, `jaw_friction_n` | kg, m, N | Of each jaw: its mass with the finger, its way from open to the part, its dry friction | 0.08, 0.005, 3 |
| `jaw_clearance_m` | m | Off the part by this the gripper counts as open; below the travel | 0.002 |
| `finger_stiffness_n_m`, `finger_damping_ratio` | N/m, – | The give of a finger with its pad along the grip, and of the open end stop | 1e5, 0.3 |
| `grip_force_n` | N | Force per jaw at which the grip counts as made and the move starts | 40 |
| `piston_area_m2` | m² | Pneumatic: force on one jaw per pressure, the lever or wedge ratio in it | 1e-4 |
| `chamber_dead_volume_m3` | m³ | Pneumatic: each chamber's dead volume with its tube | 3e-6 |
| `supply_pressure_bar`, `valve_c_dm3_s_bar`, `valve_b` | bar, l/(s bar), – | Pneumatic: supply (gauge), and C and b of the valve with its tube | 6, 0.3, 0.3 |
| `drive_speed_m_s`, `drive_force_n` | m/s, N | Electric: speed of a jaw and highest force on it | 0.05, 60 |
| `leak_flow_m3_s` | m³/s | Vacuum: leak past the lips at the ejector's vacuum | 0 |
| `friction_coefficient`, `lever_m` | –, m | Jaws and cups: friction on the part, and the lever that holds it against turning | 0.4, 0.01 |
| `part_inertia_kgm2` | kg m² | The part's moments of inertia about its centre, x, y, z | 8.6e-4 each |
| `part_centre_m` | m | How far its centre lies below the grip, at least 0 | 0.03 |
| `stiffness_lateral_n_m`, `stiffness_axial_n_m` | N/m | Give of the grip as the part feels it, along x and y, and along z | 1e5, 1e5 |
| `stiffness_tilt_nm_rad`, `stiffness_twist_nm_rad` | N m/rad | Tilting about x and y, turning about z | 200, 200 |
| `compliance_damping_ratio` | – | Damping ratio of the part in each of these directions, at least 0 | 0.05 |
| `lose_slip_m` | m | A part that has slipped this far is lost | 0.01 |

The checks `part-slip` and `part-placed` need `ratings.part_slip_tolerance_m` and `ratings.part_place_tolerance_m` (m).

With the example the cup grips in 0.12 ln(80/20) = 0.166 s, lets go in 0.03 ln 8 = 0.062 s and holds 42.4 N. The example values are typical of vendors' catalogues (Festo, Schmalz, Piab) but not taken from one.

## `[tolerances]`

Optional: how exactly the machine is made and fitted, for `sim-cli tolerances`, the app's tab Commissioning, Python, MCP, and a bar in the
[error budget](model-reference.md#error-budget), which only a config with this table has. The simulation itself stays the machine of the drawing. A key left out has the
value below (`crates/sim-components/src/practice.toml`), an estimate that the result names as such.

| Key | Default | Meaning |
|---|---|---|
| `class` | `"m"` | Lengths without a tolerance of their own: the class `"f"`, `"m"`, `"c"` or `"v"` of ISO 2768-1 for the length's size (0.2, 0.5, 1.2, 2.5 mm from 120 to 400 mm). The standard's table ends at 4 m (class f at 2 m, class v starts above 3 mm): beyond it the last value grows with the length, an estimate the result names |
| `distribution` | `"normal"` | `"normal"`: the tolerance is three standard deviations. `"uniform"`: every value between its ends is as likely |
| `angle_rad` | 0.0029 | Angles of the config, ± |
| `joint_place_m` | 0.0005 | How far a joint is off its place, ±: a robot's against the one before and its flange against the last joint, along x, y and z, where the config has no lengths because a URDF file has them; on the legs of a parallel machine (arm's axis or carriage, elbow, platform joint) in the directions in which no length of the config places it |
| `zero_m`, `zero_rad` | 0.0001, 0.0003 | How exactly an axis is set to its zero, ±: a slide, and a joint at its output side |
| `pitch_m_per_m` | 0.000167 | Pitch error of screw, rack, belt or scale per travel from zero, ±. The default is a rolled screw of class C7, 0.05 mm in 300 mm; a ground C3 has 0.008 mm |
| `squareness_rad` | 0.0002 | Straight axes out of square with each other, and a joint's axis out of its direction, ±: a robot's, and on a parallel machine that of an arm or a carriage's rail |
| `straightness_m_per_m` | 0.000015 | How far an axis runs out of a straight line, from peak to peak per length of its travel. The default is the rail alone, class Normal |
| `[[tolerances.of]]` | none | A dimension's own tolerance: `key`, its path in the config (`"geometry.rod_m"`, one of a list as `"geometry.offset_m[2]"`), and `plus_minus` in the unit of that key. A key that moves no tool is refused |

## Safety, wiring and cabinet

`[safety]`, `[wiring]`, `[mains]`, `[supply_24v]` and `[cabinet]` are optional: `sim-cli safety`, `stop`, `electrics` and `networks`, the app's tab Commissioning, Python and MCP read them, the
simulation does not. A key left out has the value below (`crates/sim-components/src/practice.toml`), an estimate unless the row says otherwise, and the result
names it with its value. `--bands` draws the estimates between the bounds of the same file, or those of the config's `[bounds]`.

| Key | Default | Meaning |
|---|---|---|
| `safety.device` | `"light-curtain"` | `"light-curtain"`, `"scanner"` (a level field), `"two-hand"` or `"guard"` (interlocked, without locking) |
| `safety.edition` | `"2010"` | The edition of ISO 13855: `"2010"` or `"2024"` |
| `safety.detection_capability_m` | 0.014 | The smallest object the device sees (its resolution d); at most 0.07, with the 2024 edition 0.12 |
| `safety.field_height_m` | 0.3 | Height of a scanner's field over the floor, at most 1 m and at least 15 (d - 0.05 m) |
| `safety.guard_reach_m` | 0.85 | How far a hand reaches through the guard's opening (ISO 13857); the default is an arm to the shoulder, for openings of 40 to 120 mm. 0: no openings |
| `safety.curtain_top_m` | 0.0 | Height of a light curtain's upper edge over the floor, at least 0.9; 0: not given, reaching over it is not judged and the result says so |
| `safety.hazard_height_m` | 0.0 | Height of the hazard zone's upper edge; 0: not given, the height that asks for most counts and the result says so |
| `safety.supplement_z_m` | 0.0 | What the makers of the device and of the measuring instrument ask for on top |
| `safety.device_response_s`, `safety.controller_response_s`, `safety.drive_response_s` | 0.015, 0.03, 0.01 | Response times, added to the machine's own stop |
| `safety.stop_category` | 1 | 0, 1 or 2 (IEC 60204-1), as `sim-cli stop --category` |
| `safety.distance_m` | 0.0 | The distance as mounted, which is then checked; 0: none |
| `safety.standstill_speed_m_s`, `safety.standstill_speed_rad_s` | 0.01, 0.01 | The speed below which an axis stands: 10 mm/s, the safe low speed of presses, also for `sim-cli stop` |
| `safety.standstill_window_m`, `safety.standstill_window_rad` | 0.001, 0.001 | How far an axis that has turned round may swing on its belt and brake and still stand, from one turning point to the next, as a drive's safe operating stop (SOS) watches a place (estimate). 0: it moves until its swing is slow too |
| `safety.brake_reserve` | 1.3 | How many times gravity's torque a holding brake has to hold (`brake-reserve`; DGUV FBHM-005) |
| `safety.brake_torque_low_share` | 0.8 | The share of its torque a holding brake is sure to have where `[bounds]` says nothing about it |
| `wiring.motor_cable_length_m` | 10.0 | One value, or a list with one per motor |
| `wiring.motor_cable_mm2` | 0.0 | The motor cable's cross-section, one or a list; 0: chosen |
| `wiring.max_voltage_drop` | 0.05 | The supply cable's highest drop, as a share of the line voltage (IEC 60204-1 recommends at most 5 %) |
| `wiring.method` | `"C"` | How the cables lie: `"B1"`, `"B2"`, `"C"` or `"E"` (IEC 60204-1) |
| `wiring.ambient_c`, `wiring.cables_together` | 40.0, 1 | The air around the cables (at most 60 °C) and how many loaded ones are bundled (at most 14) |
| `wiring.line_voltage_v`, `wiring.phases` | 400.0, 3 | The supply between two lines, 1 or 3 phases |
| `wiring.supply_cable_length_m`, `wiring.supply_cable_mm2` | 20.0, 0.0 | The supply cable; 0 mm²: chosen |
| `wiring.power_factor` | 0.65 | Of the rectifier, without a choke |
| `wiring.line_choke`, `wiring.power_factor_with_choke` | false, 0.9 | A line or DC link choke, and the power factor with it |
| `wiring.precharge_ohm` | 50.0 | The resistor each drive charges its capacitors through at switching on |
| `wiring.motor_cable_max_m` | 50.0 | The longest motor cable of a drive whose limit the catalogue does not have |
| `wiring.supply_short_circuit_ka`, `wiring.breaker_capacity_ka` | 10.0, 10.0 | The short-circuit current where the supply cable begins, and what the breaker there can switch off |
| `wiring.breaker_let_through_a2s` | 55000.0 | The heat the breaker lets through at a short circuit, A²s |
| `wiring.motor_ambient_c`, `wiring.altitude_m` | 40.0, 1000.0 | The air around the motors (at most 55 °C) and the height above sea level (at most 4000 m) |
| `wiring.other_power_w` | 200.0 | What else hangs on the supply |
| `mains.dip_share`, `mains.dip_s` | 0.8, 0.02 | `sim-cli networks`: a voltage dip the machine has to run on through, the share left and how long, at most 10 s (IEC 60204-1) |
| `mains.interruption_s` | 0.003 | How long the drives have to run on without mains (IEC 60204-1) |
| `mains.outage_detection_s`, `mains.outage_stop` | 0.02, true | How long the control takes to notice an outage, and whether it then stops every axis on its ramp (a category 1 stop) |
| `mains.undervoltage_share` | 0.61 | The DC link voltage the drives switch off below, of that without load, where the config has no `ratings.dc_link_undervoltage_v` (Siemens S210: 330 V of 540 V) |
| `supply_24v.rated_current_a` | 0.0 | The 24 V supply; 0: the smallest of [`power_supplies_24v.csv`](../catalog/siemens/power_supplies_24v.csv) that suffices, with its data |
| `supply_24v.overload`, `supply_24v.boost`, `supply_24v.short_time` | 1.15, 1.5, 3.0 | Of a supply given by its rated current: what it limits a lasting overload to, what it gives for 5 s and for 25 ms, times the rated current |
| `supply_24v.hold_up_s`, `supply_24v.least_input_share` | 0.015, 0.8 | Of such a supply: how long it holds up at the rated current without mains, and the least share of the mains voltage it runs on |
| `supply_24v.buffer_s` | 0.0 | What a buffer module or a DC UPS adds to that time |
| `supply_24v.voltage_v`, `supply_24v.tolerance` | 24.0, 0.03 | The voltage set, and by which share it may be lower |
| `supply_24v.protection` | `"electronic"` | What switches each branch off: `"electronic"`, `"breaker-b"` or `"breaker-c"` |
| `supply_24v.controller_a`, `supply_24v.drive_a`, `supply_24v.valve_a`, `supply_24v.other_a` | 2.0, 1.2, 0.1, 1.0 | Currents at 24 V: the controller, each drive's electronics, each valve (one per cylinder and one for the gripper), contactors and sensors |
| `supply_24v.controller_cable_m`, `drives_cable_m`, `valves_cable_m`, `other_cable_m` | 2.0, 2.0, 10.0, 10.0 | The branches' longest cables; `_mm2` in place of `_m`: the cross-section, 0 chosen |
| `supply_24v.controller_least_v`, `drive_least_v`, `valve_least_v`, `other_least_v` | 19.2, 20.4, 21.6, 20.4 | The least voltage each works on |
| `supply_24v.controller_bridges_s` | 0.005 | How long the controller runs on without 24 V |
| `supply_24v.brake_opening_a`, `supply_24v.brake_holding_a` | 1.2, 0.35 | A holding brake's current as it opens and as it is held open, one value or one per motor |
| `supply_24v.brake_least_v`, `supply_24v.brake_pull_in_v` | 21.6, 16.0 | The least voltage at the brake its data hold for, and the one it does not open at any more |
| `supply_24v.brake_coil_c` | 120.0 | The brake coil's temperature, °C, at which `brake.release_delay_s` and the two voltages above hold (Kendrion's permanent magnet brakes: 90 % of the voltage and 120 °C). `brake_opening_a` is the cold coil's current, at 20 °C |
| `supply_24v.brake_core_mm2` | 1.5 | The brake's cores in the motor cable (`wiring.motor_cable_length_m`) |
| `cabinet.width_m`, `cabinet.height_m`, `cabinet.depth_m` | 0.8, 1.0, 0.3 | The cabinet's size |
| `cabinet.placement` | `"wall"` | `"free"` or `"wall"` |
| `cabinet.heat_transfer_w_m2k` | 5.5 | Heat through painted sheet steel, as the cabinet makers calculate |
| `cabinet.ambient_c`, `cabinet.max_inside_c` | 30.0, 40.0 | The air around the cabinet, and the warmest its inside may get |
| `cabinet.other_heat_w` | 50.0 | The heat of what is not a drive |
| `cabinet.breaker_derating_1_k` | 0.006 | What a circuit breaker loses of its rated current per kelvin of the cabinet's air above 30 °C (ABB S 200 S: about 6 % per 10 K); colder air gives nothing back |
| `cabinet.resistor_inside` | false | Whether the braking resistors are in the cabinet |
| `cabinet.drive_loss_idle_w`, `cabinet.drive_loss_w_per_a` | 25.0, 10.0 | The heat of a drive without a printed loss (`ratings.drive_power_loss_w`): at rest, and per ampere of its RMS current; in `supply-power` too |

## Stop function

`[stop_function]`, `[stop_input]`, `[stop_logic]` and `[stop_output]` are optional and read by `sim-cli performance`, the app's tab Commissioning, Python and
MCP: the performance level of the stop (ISO 13849-1:2023). All defaults are estimates.

| Key | Default | Meaning |
|---|---|---|
| `stop_function.severity` | `"S2"` | `"S1"` slight, `"S2"` severe injury or death |
| `stop_function.exposure` | `"F2"` | `"F1"` seldom or short, `"F2"` often or long |
| `stop_function.avoidance` | `"P1"` | `"P1"` possible under conditions, `"P2"` hardly possible |
| `stop_function.operations_per_hour`, `hours_per_day`, `days_per_year` | 10.0, 16.0, 250.0 | How often the function is asked for; with B10d it gives the mean time to a failure |
| `stop_input.pfh_per_h` | 0.0 | The maker's dangerous failures per hour; 0: from the five keys below |
| `stop_input.category` | `"4"` | `"B"`, `"1"`, `"2"`, `"3"` or `"4"`; output `"3"` |
| `stop_input.mttfd_years` | 100.0 | Mean time to a dangerous failure of one channel's part, one or a list; 0: none |
| `stop_input.b10d_cycles` | 0.0 | Cycles until 10 % of a wearing part failed dangerously, one or a list; 0: none; output 1.3e6, a contactor at nominal load |
| `stop_input.dc_avg` | 0.99 | Diagnostic coverage, a share; output 0.9 |
| `stop_input.ccf_points` | 65 | Points against a common cause (Annex F; 65 are needed from category 2 on) |
| `stop_input.test_channel_mttfd_years` | 0.0 | Category 2 only: mean time to a dangerous failure of the channel that tests; it has to be more than half the tested channel's. 0: not known, and the part has no level |
| `stop_input.tests_per_demand` | 100.0 | Category 2 only: tests per demand; 100 also for a test on demand that is done before the hazard. From 25 up to 100 the failures count 1.1 times, below 25 the part has no level |
| `stop_input.fault_exclusion` | false | Every dangerous fault of the part is excluded, with reasons you document: no failures are counted, and the function reaches PL d at most |

`[stop_logic]` and `[stop_output]` have the same keys; their defaults are the input's except where a row says otherwise.

## Contact with a person

`[body_contact]` is optional and read by `sim-cli contact`, the app's tab Commissioning, Python and MCP: how fast the tool may hit a person.
It is an estimate, no replacement for the measurement.

| Key | Default | Meaning |
|---|---|---|
| `body_contact.area_m2` | 0.0 | What of the tool touches first, m²; 0: not given, and the pressure is not judged. The machine's other parts are judged by the force alone |
| `body_contact.mass` | `"inertia"` | What the machine weighs in the hit: from its own masses at each pose, or `"half"`: `moving_mass_kg` / 2 + `tool_mass_kg` + the payload held |
| `body_contact.moving_mass_kg` | 0.0 | With `"half"`: all that moves of the machine without its load; it has to be given |
| `body_contact.tool_mass_kg` | 0.0 | With `"half"`: the tool, where the payload is not all that hangs on the flange |

`[[body_contact.region]]`, one or more, are judged alone in place of the ten built-in regions, `neck`, `back-shoulders`, `chest`,
`abdomen`, `pelvis`, `upper-arm`, `lower-arm`, `hand`, `thigh` and `lower-leg`. A row with one of these names keeps the built-in value of every
key it leaves out. The built-in values are public ones (DGUV information sheet FB HM-080, August 2017, table A.2, the values for a clamped
hit doubled for a free one as its note says; stiffness and mass from arXiv 2311.13814, table 1).

| Key | Meaning |
|---|---|
| `name` | The region's name |
| `force_n` | The force a short, free hit may reach there |
| `pressure_pa` | The pressure it may reach; left out, it is not judged |
| `stiffness_n_m` | The region's spring constant |
| `mass_kg` | The mass of the body part that gives way |

## Tool changer

`[tool_changer]` is optional; the cycle's segments take and put down its tools
([model reference](model-reference.md#a-tool-changer)). It needs `effects.payload = true` and is refused with
`effects.gripper_dynamics`, `effects.payload_swing`, `[payload.liquid]`, `[[fault]]`, `[conveyor]` and
`profile.cycle_timing = "time_optimal"`, which change the payload, or plan with one payload, in a way of their own.

| Key | Meaning |
|---|---|
| `tool_changer.couple_s` | How long it takes to couple and to let go, s; the machine stands that long, or its `dwell_s` where that is longer |
| `tool_changer.max_force_n`, `tool_changer.max_moment_nm` | Optional: the maker's rated force and moment at the coupling's middle; without one it is not judged |
| `[[tool_changer.tool]]` `name`, `mass_kg` | The tool's name and mass |
| `centre_m` | Its centre of mass from the coupling's middle, at the tool point's axes, m |
| `inertia_kgm2` | Its three moments of inertia about that centre and those axes |
| `part_centre_m` | Optional: where it holds the part's centre of mass; left out, the config's own payload centre |
| `[[cycle.segment]]` `tool` | `"name"`: this tool is on once the segment has arrived; `""`: none is. Left out, it stays as it was. The cycle starts with the last segment's |

## `design.toml`

Not part of a config: the dimensions `--resize` and the search `sim-cli design` may change on a machine and what of its config
hangs on each, next to its crate's config. A value is multiplied by 1 − share + share · r^power, r the dimension's new
over its old value.

| Key | Meaning |
| --- | --- |
| `stays` | The numbers beside the scaled ones that hang on no dimension; a test looks that none is forgotten. |
| `[[dimension]]` | One dimension: `key`, its config value, and `min` and `max`, the range it may take [estimate]. |
| `scales` | What hangs on it: `key`, `power` and `share`, the part of the value that follows (1 where left out). Its `[bounds]` follow in proportion. |
| `[[range]]` | A value that bounds the working range and follows the reach: `key`, and `with`, the dimensions whose sum it goes in proportion to. |
| `[[weight]]` | What the design search counts as the machine's structure: `key`, a mass in the config, and `count`, how many there are; `times` names a length for a mass per metre. |
| `[[sum]]` | A value that is the sum of dimensions, such as an arm's reach: `key`, and `of`, the keys it adds up. |

The T-gantry, the single axis and the delta machines (three arms, linear, four axes, four arms) have one. A machine file brings
its own as `[design]`, `[[design.dimension]]` and so on (`machines/xyz-portal.toml`).

## `simple.toml`

Not part of a config: what a machine built into the app offers the app's simple mode, next to its crate's config
(`simple.toml`, or `simple/<machine>.toml` where a crate has several machines). The card's texts are in the machine's
translation files: `machine-<id>-simple` (its plain name), `-simple-what` and `-simple-for`. A machine file has none; it gets
the sliders for time and pause.

| Key | Meaning |
| --- | --- |
| `use` | The group of the machine's card: `move`, `pick`, `heavy`, `turn` or `process`. |
| `parts_per_cycle` | Parts one cycle handles, for the parts per hour; 0: it handles none, and cycles per hour are shown. |
| `faults` | The faults of "Break something" as `"part/kind"` (see [`[[fault]]`](#fault-fault_options-and-fault_law)), put in at severity 1. |
| `[start]` | Config values, by their dotted keys in quotes, the simple mode starts with in place of the shipped ones: for a machine whose shipped cycle fails a check, so that the first press on Start shows one that passes. The overhead crane switches its sway control on (`"effects.input_shaping" = true`). |
| `[[slider]]` | One slider, in the order shown. |
| `kind` | What it is, for its label and explanation: `weight`, `distance`, `height`, `turn`, `length`, `force`, `tension`, `time` or `pause`. |
| `unit` | The unit shown: `m`, `mm`, `kg`, `g`, `s`, `°`, `N` or `kN`. |
| `min`, `max` | The slider's range in that unit (not for `time`). [estimate] in every file: from a light task to beyond what the shipped drives can do. |
| `key` | The config value it sets, in SI units. A list keeps its shape: its largest entry gets the value, the others follow in proportion. |
| `per_unit` | How much of the config's value one unit (m, kg, N, rad) is; 1 by default. |
| `with` | Config values scaled along with `key`, in proportion. |
| `axis` | In place of `key`: the slider sets how far the cycle goes along this axis. Its targets, and the start pose where it lies on the way, are stretched about their middle and kept within the axis's travel. |
| `slowest`, `fastest` | For `time`: the range, as paces against the shipped config. A pace p sets every axis limit: speeds times p, accelerations times p², jerks times p³, so that a move takes 1/p of its time. |

A `pause` slider scales all dwells of the cycle in proportion; it shows the longest.
