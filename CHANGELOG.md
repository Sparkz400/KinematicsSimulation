# Changelog

All notable changes to this project are documented here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and the project uses
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). Details, test names and the numbers behind each
item are in [PROGRESS.md](docs/development/PROGRESS.md).

## [Unreleased]

### Added

- Cycle-wide velocity-loop margin checks at individual parameter bounds with `margins --all-poses` and Python.
- Gearbox peak loads, trigger conditions and brake timing in stop studies. Emergency ratings are checked where known.
- Source-clock and replay analysis for the ISW measurements, including signed bias and recording identity.
- Zoom to original scope samples, markers at the closest operating points, X-ray tool samples and adaptive quality.
- A rack and pinion axis and a robot gearbox as measured (ISW Stuttgart): backlash in the replay and the fit, gearbox friction by
  load, speed and oil temperature, transmission error (`effects.transmission_error`, on every machine with an elastic gearbox), and the remaining ball screw recordings.
- `sim-cli posterior`: what a recording says about uncertain values, as probabilities, and what that makes of the cycle's verdicts.
- `sim-cli component`: bearing, guide and gearbox friction calculated from the parts' data.
- `sim-cli milling`: cutting force, spindle power and the depth from which a cut chatters, on a machine or a measured tool tip.
- Two real seven-axis arms, Franka FR3 and KUKA iiwa 14, checked against MuJoCo.
- `sim-cli faults --dataset` and `kinematics_sim.fault_dataset`: labelled recordings of faults, of what the drives read, on machines
  drawn from the config's bounds.
- `kinematics_sim.gym`: every machine as a Gymnasium environment. New in Python for own controllers: `Sim.readings`, `Sim.axes`,
  `Sim.motors`, `Sim.enabled` and `Config.drawn`.
- [datasets/RESULTS.md](datasets/RESULTS.md): how far the simulation is from each measured machine, made by a test.
- `sim-cli export MACHINE --out FILE`, also in the app, Python and MCP: Excel, 3MF, MuJoCo (MJCF), URDF and a ROS 2
  package, a JointTrajectory, KUKA KRL, ABB RAPID and G-code. `cad` writes 3MF; every table can be written as `.xlsx`.
- G-code: helix, drilling cycles G73, G81, G82, G83 with G80, G98 and G99. KRL and RAPID: waits and loops with fixed
  counts; KRL reads declared points.
- Process forces along, across and beside the path during feed moves: `process.force_tangential_n`,
  `process.force_normal_n`, `process.force_axial_n`.
- Catalogue: electric cylinders (Festo), light curtains and laser scanners (SICK), safety relays and 1FW3 torque motors
  (Siemens), timing belt pulleys (Optibelt), worm gearboxes (WITTENSTEIN); `--pulley`, `--safety-device`,
  `--safety-relay`. `parts` sums the CO2 of your own price list.
- The brake's friction work per stop: `stop` prints it, and the check `brake-work` judges it with
  `ratings.brake_max_work_j`.
- Attachments: their modes, verdicts on wear and damage, and `carry_over` for a part held into the next pass.
- 3D view: robot arms as castings with covers, payloads as cartons, crates and pouches, racks and belts with meshing
  teeth, a neutral studio with a concrete floor, surfaces that vary in roughness and wear.
- 3D view: a compared run is drawn as the real machine, with the distance at the tool, and may be a variant, a file or
  one other value. Zoom to the pointer, saved views, touch gestures, SpaceMouse on Windows (untested), depth of field
  for stills, recordings at 30 or 60 pictures a second.
- Browser page: floor, shadows, materials and detailed parts; forces and torques with values; keyboard control.
- `sim-cli contact`: how fast the tool may hit a person, by body region, and the cycle time when held to it. An estimate
  for the layout, no replacement for the measurement on the finished machine.
- `contact` judges the machine's other parts too (`contact_part_speed`): an elbow or a turning tool can hit faster than the tool
  point. Arms posed by their joints (the SCARA and the six-axis arm) are judged; they were refused.
- `export` writes machine files whose axes stand on each other (portals, H-bot, single axes) for MuJoCo and ROS 2; they were
  refused.
- A process force on a path whose moves have no feed acts nowhere: the result says so.
- `sim-cli cell`: several robots in one space, their least distance and their waits for shared zones.
- Tool changer: the tools' masses, the coupling time, and the checks `tool-coupling-force` and `tool-coupling-moment`.
- Tasks turn a part between pick and place (`pick_deg`, `place_deg`, `payload_inertia_kgm2`).
- Every machine judges whether its own parts can meet, or says why they cannot; `profile.min_own_clearance_m`.
- Every estimate in a shipped config has bounds with a reason; a test refuses one without.
- Packages and a Python wheel for Linux on ARM64, a Python wheel for macOS on Intel.

### Changed

- The shipped machines have catalogue motors, gearboxes and strain wave gears in place of made-up ones, and a DC link
  sized by the drive's power: their results move. Three keep a generic motor, as no catalogue row fits.
- `verdicts` needs about a quarter less processor time over all machines.
- A machine file has at most 12 axes, 16 motors and 16 belt sections.
- A trajectory's or cycle's `damage` needs `specific_sliding`, and grip times count from the start of each pass:
  existing configs with attachments may need a change.
- `analyze` says when the drives tripped and exits with 1. A run whose figures are no longer finite exits with 2.
- Words that a command does not take are refused with a hint. Reports are written only as `.pdf`, `.html` or `.htm`.
  `--option=value` works.
- Flow control in KRL and RAPID that depends on the running program is refused with its line; it was left out silently.
- Files over 1 GiB, and text over 256 MiB, are refused.

### Fixed

- OPC UA: a tick of the simulation could take up half of a client's write, so `command.run_path` written together with
  `command.path` ran the path from before. A write is now taken up whole.
- A motor whose table in a machine's default names a few values refused every other value the motors share.
- Stop and safety studies count the holding brake's engagement delay in every stop category, and say so.
- `safety.hazard_height_m = 0` counts as not given.
- Derating by air and altitude is judged on the continuous torque and the winding's rise, not on the peak torque.
- `capability` and the workspace map keep the drive's current, the speed limit and the transmission's loss.
- The time-optimal plan no longer slows a path for belt pulley bearings that last longer the faster they run. Its margin
  on a gearbox's torque applies to what the motion adds, not to the held load: a crane's hoist plans within it.
- The crane and the cable robots report `gearbox.<id>.output_torque`.
- A DC link shared by drives of different size has the sum of their capacitances, not the first one's for each.
- `--bands` on the planar motor stopped with an error. Goods on a clocked belt jumped where the belt starts again.
- Velocity gains retuned over every bound on six machines (flying saw, rotary knife, parallel SCARA, wafer handler and others).
- The 3D view on a slow or software-rendered card: frames piled up in memory until it ran out and the picture stayed
  black. At most two are under way now.
- Limits of a machine file's screws and racks read "not stated", though the file names their source.
- A line cut into pieces took up to 16 % longer when a machine began it from rest: its weight holds it some 0.1 mm off the
  start pose, which made a kink at the first point.
- A line or an arc cut into pieces took longer than the whole one. A larger corner tolerance could take longer than a
  smaller one.
- Motors with a holding brake have the rotor with the brake: some 45 configs left it out (1FK2105-4AF 2.6 instead of
  1.7 kg cm2). Peak torques rise by some 3 %, on light machines by up to a fifth; no verdict turned.
- `fit` with a sweep took another resonance's dip where the right one lay at the edge of the range. It now says so.
- `fit` with a sweep no longer reads a stiffness from a dip that jumps as the gearbox's backlash opens and closes.
- A cutting force set while `effects.process_force` is off is named among what the result leaves out.
- An error in a path file names its line; it said line 0.
- `fit --stiffness` stated errors several times too small on axes with backlash. It takes them from ten stretches of
  the trace and refuses more often.
- Stiff attachments on a shaft no longer diverge.
- Errors in configs and machine files name the file and the line. Trajectories with semicolons and decimal commas read.
- The card's memory grew with every machine opened. The view changed its lamps while the machine moved.
- The six-axis arm hung in a frame round its column.
- The wafer handler and the parallel SCARA forgot their gearboxes' hysteresis in a snapshot. The schematic lost an axis's
  bounds when it was put back.
- `--bands` and `sensitivity` no longer vary values of effects that are off.
- `compare --effect` and `faults --fault` list what they take. The size limit on files holds in FMI, OPC UA and Python too.
- A short program could hang the planner or fill the memory: absurd coordinates, pecks, dwells and nested loops are refused.
- A tripped drive or disjoint clocks could give a misleading cycle comparison. Comparisons now use the shared
  time interval and preserve timestamp precision. Cursor measurements and plotted lines respect missing data.
- Linear drives use force and linear displacement units in replay results and tolerances. Mixed machines expose
  both sets of columns. A measurement cannot validate itself by reusing its own recording.

## [1.2.1] - 2026-12-26

### Added

- Five machines: `hydraulic-axis` (cylinder, servo valve, pump, accumulator), `planar-motor`, `belt-conveyor`, `stacker-crane`, `dual-scara`.
- How far the numerics may have each figure wrong: `sim-cli numerics`, `--numerics` on `verdicts`, also in the app and on the browser page. The cycle runs again with the step halved twice; a check whose margin is smaller than that error is "undecided".
- Every result names the effects of the real machine it leaves out, with their size where it can be worked out.
- Every number in a shipped config says where it comes from (`[catalogue]`, `[cad]`, `[derived]`, `[chosen]`, `[estimate]`); a test refuses one that does not.
- Catalogue: linear encoders (HEIDENHAIN), cable chains (igus), shock absorbers (ACE), screw bearings (SKF), wire ropes (Certex).
- The time-optimal cycle and path also keep bearing lives and the motors' settled warmth.
- MuJoCo as an independent check of the hexapod, the tripod, the five-bar, the cable robots and the new machines.
- 3D view: continuous cables and hoses, cable chains with links, metals with their grain, mitred and welded frames, foot plates; hall, control cabinet, guard fence and person to switch on.
- 3D view: stress and temperature as a gradient on the part; motion blur; smoothing over several pictures; ray tracing while the machine moves on cards that can (experimental); the machine's sound from its speeds, teeth and pulse frequency (its loudness is an estimate).
- Makers' CAD: a button opens the maker's page for the chosen part, and files in your own folder are matched by order number.
- Simple mode and the design search show a first result early and refine it.
- Browser page: motor search, bands, PDF report, simple mode, Cancel, and a mark on results older than the config.
- MCP: `machine_file` and `machine_toml` load machines of your own.
- `effects.forearm_inertia`: a parallel SCARA's forearms count as rods, not as two masses at their ends.
- `cabinet.breaker_derating_1_k`, `stand_aluminium_*`, `buckling_curve`, `sim.step_tolerance`.
- `sim-cli networks`, also in the app, the report, Python and MCP (`supply_networks`): the mains and the 24 V network over the cycle. Voltage dip, all axes at once, outage with a guided stop; 24 V supply, fuses, cables, short circuits, holding brakes that open late or close while moving.
- `ratings.dc_link_undervoltage_v`: a drive whose DC link gets lower switches off, also in a normal run (`mains_sag`).
- Catalogue: `siemens/power_supplies_24v.csv`, five SITOP PSU8200.
- `sim-cli stop --worst`, also in the app, Python (`stopping`) and MCP (`stopping_time`): the longest and the farthest stop within the bounds of payload, friction and brakes, and which values gave them. `sim-cli safety` takes this longest stop.
- `--bands` for `stop`, `safety`, `electrics` and `accuracy`, also in the app, the report, Python and MCP: the lowest and highest value of each row with everything uncertain between its bounds.
- `sim-cli performance`, also in the app, Python and MCP: the performance level the stop function needs and reaches (ISO 13849-1:2023, as far as a published article gives it: the standard itself was not at hand). An estimate, no proof.
- Safety distance: reaching over a light curtain (`safety.curtain_top_m`, `hazard_height_m`), the 2024 edition as far as public sources give it (`safety.edition`), a makers' supplement.
- The check `brake-reserve`: every holding brake that gravity loads, at the worst pose with payload, against its lowest torque over 1.3.
- `sim-cli electrics`: motor cable length against the drive's limit, the motors' torque by air and altitude, inrush, short circuit, disconnecting time and the cable that survives it, harmonics with and without a choke.
- `safety`, `stop`, `electrics` and `performance` name every setting that was not given, with the value taken.
- Catalogue: `siemens/motor_cable_lengths.csv`, the longest motor cables of S120 Motor Modules and S210 converters (230 V).
- `sim-cli tolerances`, also in the app (tab Commissioning), Python (`tolerances`) and MCP: how far the tool stands off by manufacture and assembly. Lengths by ISO 2768-1 class or one by one, zeros, pitch, squareness, straightness, a robot's joints; 2000 machines drawn, checked by a linear sum: mean, 95 % and 99.7 % per pose and over the workspace, and which tolerance matters most. New table `[tolerances]`.
- The error budget has a bar for these tolerances where the config has `[tolerances]`; it is in neither sum.
- `sim-cli line`: breakdowns (`mtbf_s`, `mttr_s`) and buffers between machines (`[[buffer]]`, `into`, `from`), in the quick way and the full simulation, with each machine's shares busy, down, blocked and starved, its availability and OEE. `examples/line-buffer.toml`.
- A swinging liquid pushes back on the machine that carries it.
- Optional key `screw.stiffness_ea_n`.
- `sim-cli full-physics`, also in the app, the report (`report --full-physics`), Python and MCP: the cycle with every physical effect on that the config has values for, against the config as it is; which checks change, what each effect does alone, what could not be switched on and why, and what rests on estimates.
- `sim-cli coupled-margins`, also in the app, Python and MCP: stability with all loops closed, the disk margin (every gain and phase changed at once), the sensitivity peaks of S and T. Limit `ratings.min_disk_margin`.
- `[strength]` in the config and `sim-cli strength`, also in the app, Python and MCP: struts against buckling, welds against fatigue (EN 1993-1-9:2005 or IIW), bolted joints (VDI 2230 style), the stand's members against buckling and fatigue. Eleven new checks; no shipped config has the section.
- Every result says what it was made with: git commit, hashes of config, catalogue and named files, the assumed values. In reports, beside `--out` as `<out>.source.toml`, in Python (`result.made_with`) and MCP; `sim-cli --version` names the commit.
- `sim-cli bundle` packs a result with all it was made from, `sim-cli rerun` runs it again and compares the figures. The run is held to the bundle's folder (full paths, drives, shares, `..` and links are refused before anything is opened); `bundle` lists every file it takes in.
- `sim-cli upgrade`: older configs, machine files, tasks, projects, lines and app settings are read as today's, each change is named, and the command writes the new form with the comments kept.
- Catalogue: stepper motors (Festo EMMT-ST, EMMS-ST, with Festo's torque curves), induction motors (Siemens 1LE1003, IE3), couplings and holding brakes (mayr), pinions and racks (Neugart), valves with C and b, suction cups and ejectors (Festo), deep groove ball bearings (Schaeffler), roller chains (iwis): twelve tables, 704 rows, each from a public document named with edition, page and URL.
- `[parts]` and the command line take `coupling`, `brake`, `pinion`, `rack`, `valve`, `cup`, `ejector`, `bearing` and `chain`; `motor` takes a stepper or an induction motor where `motor.kind` says so. A part the machine has no place for, or that does not fit, is refused with the reason.
- `sim-cli search MACHINE --part KIND` tries every part of a kind on the cycle; in the app "Other parts" on the search tab, in Python `search_parts`, in MCP `find_part`.
- The parts list (command line, app, sizing report) names what each part leaves to an estimate (column `estimated`).
- `motor.pull_out_speed_rad_s`, `motor.pull_out_torque_nm`: a stepper maker's own torque curve caps the pull-out check.
- Your own catalogue folder takes tables of the new kinds, checked for plausible values.
- Closed-loop stepper: `drive.stepper_control = "closed_loop"` runs a stepper motor field-oriented on its encoder, with its detent, its
  voltage limit over speed and, with `effects.field_weakening`, field weakening. Judged by `stepper-torque-reserve`. The Festo EMMT-ST
  motors bring the torque curves with and without field weakening from the maker's catalogue. `machines/stepper-servo-axis.toml` shows it.
- Current reduction at standstill of an open-loop stepper: `effects.standstill_current_reduction`, `drive.standstill_current_share`,
  `drive.standstill_delay_s`, with the holding torque it costs and the heat it saves.
- Servo pneumatics: a proportional 5/3 valve with a spool that moves (`valve = "proportional"`, the Festo MPYE by name) and a position
  loop on the cylinder, which can be a tool axis (`tool_axis = true`): cycles, plans and verdicts take it as any other. Checks
  `cylinder-following`, `cylinder-accuracy`, `cylinder-valve`, `cylinder-stability`. `machines/servo-pneumatic-axis.toml` shows it.
- A cylinder pushes back on the axis it lies along and on the base (`effects.cylinder_reaction`).
- Gripper dynamics: `effects.gripper_dynamics` moves the jaws (pneumatic or electric) or builds the vacuum up, lets the part swing on the give of
  fingers or cups, slip where friction does not hold it, and push the machine back. Checks `part-slip` and `part-placed`.
  `machines/gripper-portal.toml` shows it.
- Machine `toggle-press-screw`: a toggle press with its knee on the nut of a ball screw, with buckling, speed and life of the screw, the
  links' forces, the press capacity over the stroke and the frame's stretch.
- Fault simulation covers every row of the catalogue's chapters 1 to 6 (belts, gearboxes, screws and guides, motors, drives and supply,
  sensors), 42 rows more: a belt that rubs, runs off or has lost its teeth in one place, a strain wave gear that ratchets, a bent screw at its
  critical speed, guide play and bowed rails; shorted turns, a short to the frame, broken rotor bars, crossed phases, a dead transistor,
  Hall sensors; a lost mains phase, a high mains, a failed regeneration, a dusty or too small braking resistor, a drive without its fan,
  a late brake; reference and limit switches, a dirty scale, wrong current and temperature sensors, a slow controller, clocks that run apart,
  a drifting dancer sensor.
- `[limit_switch]` (`overtravel_m`, `overtravel_rad`) and `drive.motor_temperature_trip_rise_k`: limit switches and a motor temperature trip, both off
  without their keys.
- `sim-cli diagnose` names the order a winding's fault has by the pole pairs.
- Fault simulation covers every row of the catalogue's chapters 7 to 10 too (structure and joints, parallel machines, cranes, winders, cams, pneumatics,
  grippers, environment); 241 of its 257 rows are built, the other 16 are no physics fault. New: a machine off level, a warm frame, a shaking floor; end stops
  moved or crushed; worn bearings, loose bolts, dented, flooded and yielding links and stiff or snagged hoses on arms; bent, wrong, loose, seized and worn rods and
  arms on deltas; cables that are slack, stretched, frayed, off their pulley or caught; greasy crane wheels, a loose crossbeam, a caught hook; slipping roll cores,
  a dancer without air, a brake that stays open; worn crank and toggle pins and cams; leaking cups, weak generators and jaws, parts that slip or stick; stuck valves.
- The signal `fault.part_slid` (m, how far a part has slid on its tool) on every machine; the optional key `gripper.grip_force_n`, which only the jaws' faults read.
- An FMU state saved with 1.2.0 is refused: the format is 12.
- Force arrows on every machine whose model computes forces: belts, ropes, cables, webs, rods, legs, joints, guides, screw, rack and linear drives, cam and press contacts, the held payload.
- The view and its slow replay draw pictures between the simulation's scenes (`Scene.time`, `Scene::between`), up to 1000 recorded scenes, about 100 MB at most.
- Deflections are drawn enlarged by the exaggeration factor wherever a model computes one, and the tool's mark, its path, the CAD meshes and the arrows go with them.
- Motor cables, hoses, cable chains, couplings, bearing blocks, brackets, grippers and limit stops (`Part.visual`: drawn and exported, never part of a collision or clearance check).
- Machine files stand on their own stand as the shipped machines do; feet fill the gap of a few millimetres to a few centimetres under a base; an arm on a track has a cable chain beside the bed.
- `SIM_PICTURES`: pictures of every machine and machine file from two sides without a window (CONTRIBUTING.md).
- What breaks off meets the table, the obstacles and the machine's standing parts, slides with friction, comes to rest and stands on the floor the view draws.
- Section plane (X) with closed, hatched cut faces; measuring tool (M) for distances, angles and the clearance between two parts; hide, show alone and show all (H, I, Shift+H); the camera follows the tool (F) from within 2.5 m; the reach of the tool as a coloured see-through body; colour legends beside the view.
- "Picture or video" (Ctrl+E) and `sim-app --export-picture`, `--export-video`: pictures up to 8192 pixels a side, also without background, ray-traced pictures worked out on the processor, and videos (MP4 and WebM with ffmpeg, numbered PNG files without) whose fast parts blur as in a camera.
- CAD files for the parts of every machine: `.glb`, STEP or STL, chosen in the app for a part or all of its kind or named in the config (`scene.meshes`), with size, turn and place; they move with their part and are in the exports.
- A gate in the PR CI (`tools/work.sh`, job `work`): the work of a simulated second per machine, counted and not timed, against
  `crates/sim-machines/tests/work.txt`. The benchmarks run on every push to main again and also time `Sim::new`, a config
  change, time-optimal planning and a search on one and on all processors.
- Clipboard in the app: Ctrl+C, Ctrl+X and Ctrl+V in every text field; tables, messages and a plot's values are copied as text with tabs.
- Settings window (cog, Ctrl+,): text size 85 to 250 %, a second palette for colour blindness, decimal comma for CSV and copied text, the folder for recordings and exports with "Open folder".
- Drafts: unsaved work is kept while you work and offered at the next start after a crash. A crash writes a log.
- Shortcuts for save, save as, open, new, run/pause, help and settings; F1 lists them all.
- Screen readers (AccessKit on Windows, macOS and Linux): every control has a name and can be pressed.
- Scopes: two cursors with difference, slope, min, max, mean, RMS and integral; own formulas over the signals with their units, also in the CSV; a window of their own for the plots.
- `sim-app --help` and `--version`.
- Python: `diagnose`, `workspace`, `parts`, `transmission`, `compare_kinematics`, `tune`, `parameters`, `upgrade_text`.
- MCP: `diagnose_faults`, `workspace_map`, `parts_list`, `signals_of_run`, `effect_on_and_off`, `gear_ratio`, `compare_machines`, `tune_loops`, `loop_response`, `resonances`, `drive_parameters`, and from recordings in the operator's input folder `replay_recording`, `fit_recording`, `identify_drive_train`, `measure_machine`.
- App: FMU… (tab Config file) writes the machine as an FMI 2.0 or 3.0 FMU, alone or in an Asset Administration Shell, in the background and with cancel; what goes into it is listed first.
- App: Tune the loops (tab Commissioning), as `sim-cli tune`; the drive settings with their SINAMICS parameters (tab Config file), as `sim-cli parameters`.
- `sim-cli diagnose`, `parts` and `workspace` take `--report FILE.pdf` or `.html`.
- docs/integrations.md: which command of `sim-cli` the app, Python and the MCP server have under which name, or why not. Tests hold the table to the code.
- Documentation: the installation page, the model reference, the validation page and the measuring instructions in German (`docs/de/`), complete.
- Documentation: the measuring instructions say what is needed at the machine and which run gives which value; the crane, cable robot, time-optimal and shortcut sections of the English references match the code again.
- CI: `tools/check_docs.py` compares each German document with its English one (headings, tables, code, numbers) and checks every relative link and anchor under `docs/`.
- A machine from a CAD file: the app's tab From CAD reads a STEP file, faces clicked in the 3D view become joints, the solids' volumes masses;
  `sim-cli from-cad`, `cad_solids` and `from_cad` in Python do it from a file. Machines of the joint kit with `[scene] meshes_dir` are drawn with a mesh per link.
- `sim-cli safety`, the app's tab Commissioning, `safety` in Python and `safety_distance` over MCP: the distance of a light curtain, scanner, two-hand control or guard from the
  machine's own stopping time (ISO 13855:2010). An estimate for the layout, no safety proof.
- `sim-cli electrics`, also in the app, Python and MCP: motor cables, voltage drop, supply, fuse and the cabinet's warmth over the cycle.
- `sim-cli measure`, also in the app and Python: runs to drive on the real machine, friction and masses matched to the recording, and a report on how exact the model is.
- `sim-cli calibrate`, also in the app, Python and MCP: each leg's real length, joint places and motor zeros from measured tool poses.
- `sim-cli error-budget`, also in the app, Python and MCP: what the tool's error is made of, cause by cause, and what one change brings.
- `sim-cli learn`, also in the app, Python and MCP: a repeated cycle's error corrected pass by pass (iterative learning control).
- `sim-cli linearise`, also in the app, Python and MCP: the mechanics as a linear state-space model for MATLAB or Python.
- `sim-cli verdicts --explain`, also in the app, the sizing report, Python and MCP: each check's formula with this cycle's numbers.
- `[payload.liquid]`: an open cup or tray in the gripper, the check `liquid-spill` for the wave at its rim, and `shape_moves`, which
  lets the input shaper calm it.
- Pressing with a force and driving to a fixed stop: `[contact]`, `[force_control]`, and `press`, `torque_limit`, `until = "contact"` in
  a cycle's segment, with the checks `press-force`, `press-overshoot`, `press-travel` and `press-margin` and the signal
  `contact.force`.
- Projects: `sim-cli project`, the app's tab Project, `project_check` in Python and `check_project` over MCP: a folder with what the
  customer asked for and the variants tried, each held to each requirement, and the offer with logo, parts, prices and
  assumptions as PDF or HTML. A missing price stays open and the sum is called incomplete.
- `sim-cli cad`, the app's button CAD file…, `cad` in Python and `export_cad` over MCP: the machine's bodies as a STEP assembly or
  a GLB, by name, in place and in colour, for planning the room it takes. Not a manufacturing drawing.
- `sim-cli aas`, `aas` in Python, `export_shell` over MCP: the machine as an Asset Administration Shell (`.aasx`) with nameplate,
  technical data, parts and FMU, after the IDTA's templates of December 2026.
- FMUs carry the second they were written and, with `--author`, `--model-version` and `--licence`, who stands for them. Two exports of
  one machine are therefore no longer the same byte for byte; their GUID is.
- `--catalog-extra DIR`: your own motors, drives, gearboxes, axes and profiles over the catalogue, checked as the catalogue is
  and marked as own data in the parts list; `prices.csv` there, and a currency and a day in a price list.
- `--frame`, `program.frame_origin_m` and `program.frame_turn_rad`: where the workpiece of a path, program or drawing lies.
  G54, `\WObj` and `$BASE` without one are said and no longer passed over in silence.
- Drawings (`.dxf`) as paths: lines, arcs, polylines and splines joined to contours, run nearest first, with open ends said.
  The FreeCAD macro saves selected edges as a path file.
- Obstacles that move: from place to place, or as boxes on a belt (`motion`), and a cycle that waits for them (`wait`).
- `sim-cli line`, a section in the app's tab Design, `line` in Python and `line_of_machines` over MCP: several machines at the
  same belts with parts at random: parts missed with a confidence interval, how busy each machine is, shared zones, the
  distance between neighbours, and how many machines a stream needs.
- `[conveyor.source]`: parts at random, beside the belt's middle, of several kinds, seen by a camera with an error.
- `--resize key=value`: a dimension of a machine changed together with the masses, inertias, stiffnesses and dampings
  that hang on it, so far for the three-arm delta (`design.toml`).
- A parts list: `sim-cli parts` (with `--prices` the price of each line and the total), in the sizing report and in the app.
- The cycle as bars over the app's replay bar: click a segment to edit its target, rest, payload and valves, duplicate or
  remove it, drag it to another place; the bars show the planned and then the measured times.
- The four-axis and the Quattro-type delta's inverse dynamics are tested against independent Lagrangian derivations.

- `sim-cli design TASK.toml`, the app's tab Design and its simple mode's "I have a task": dimensions, place, pace and motors
  searched together; three proposals that do the task, to open as machines. Also `design` in Python and `design_machine` over MCP.
- `sim-cli why`, in the app, the sizing report, Python and MCP: what the cycle's time goes to and which single change helps.
- `sim-cli order` and `sim-cli place`: the best order of a cycle's jobs and the best place of its task.
- Checks `fits-space` (`[space]`) and `supply-power` (`ratings.max_mean_power_w`).
- Task files take several jobs, a room, forbidden boxes, limits for accuracy, life and power, a mounting and fixed dimensions.
- Laws of size (`design.toml`) for the single belt axis, the T-gantry, the linear, four-axis and four-arm deltas; a machine file
  brings its own as `[design]`, as the XYZ portal does.
- Counterweights, gas springs and springs on the axes (`[[balancer]]`, `effects.balancer`), with the checks `balancer-stroke`,
  `balancer-rope` and `brake-holds-alone` and the faults `balancer/lost` and `balancer/weak`.
- The stand under a machine out of profiles or tubes (`[stand]`), 165 profiles of item and Bosch Rexroth, `sim-cli stand`, the
  app's section *Stand and beam*, `stand` and `profile_choices` in Python, `stand_and_profiles` over MCP.
- The gantry's beam is judged by its deflection and stress; `parts.beam` names its profile.
- `[payload.product]`: whether the product tips, slips or peels off its cup.
- "New machine…" in the app starts from any of the 18 files in `machines/`, asking the dimensions their laws of size name.
- A schematic of a machine file in the app: boxes and lines to change, whole axes to add, take off, save and put on another machine;
  and building on in the 3D view, pulling the ends of the axes.
- Serial arms joint by joint in a machine file (`[[machine.joint]]`), `machines/scara.toml`, and `sim-cli urdf`, which writes
  such a file from a URDF.
- What the motors can do at the tool, as a body in the 3D view, `sim-cli capability`, `capability` in Python and
  `tool_capability` over MCP.
- Ten guided lessons in the app.

### Changed

- **Needed key:** `effects.iron_loss` asks for `motor.rated_iron_loss_w`.
- Gearbox drag, lost motion, stiction and the gantry's beam sag are on in the shipped configs that have values for them.
- The windings of the Siemens 1FK2 and 1FT2 are derived from the catalogue's braking table. In seven machines the resistance had been about half as large.
- Ball screws, profiles, pinions and pulleys of the shipped machines are catalogue parts with whole teeth; the EXCT-30's beam follows from Festo's outline and mass per metre.
- Struts and members buckle by the curves of Eurocode 3 and 9, with their initial bow; aluminium profiles fatigue by EN 1999-1-3.
- Stability margins count the whole loop with its delays: they are lower than reported before (the belt axis 56.6 instead of 81.6 degrees).
- The simulation takes whole steps where its error allows: two to four times faster on hexapods, cable robots and deltas.
- The view takes a half to a quarter of the time per picture, and no longer gets slower while the curves fill.
- CI starts jobs again that GitHub gave no runner; the mutation run uses the tests that cover each file.
- A machine counts as standing below 10 mm/s or 0.01 rad/s (`safety.standstill_speed_m_s`, `_rad_s`), no longer below a hundredth of each axis's speed limit. An axis that has turned round stands while it stays within `safety.standstill_window_m` / `_rad` (1 mm, 1 mrad, estimates) of that place, so ringing is not counted as travel.
- The line current is what the simulated rectifiers draw; without the DC link each drive counts by itself. The breaker is also judged by its bimetal over the pass.
- A drive without a printed loss counts with 25 W + 10 W/A instead of 5 % of its mean power. `cabinet.drive_loss_share` is gone: `drive_loss_idle_w`, `drive_loss_w_per_a`.
- A guard without a given opening counts with 0.85 m of reach, not 0.
- `cable-spatial` may turn by 0.035 rad instead of 0.05: beyond that a cable at the band's top (1000 N, 6 N m at the motor) asks more than its 8 N m brake holds with a reserve. The cycle's figures are unchanged.
- The findings' CSV has two more columns, `low` and `high`.
- `sim-cli line`: the CSV has the columns `down,blocked,starved,oee`; `--size` prints `loss_low,loss_high,runs,fits` in place of `loss_half_width`. Python: `line()["loss"]` and `["picks_per_min"]` are [mean, low, high] (were [mean, half width]).
- `--size` goes by a 99 % interval with 3 to 48 runs, and names lines it could not decide.
- The wave of a liquid has 40 modes in place of one: a hard start 1.91 instead of 1.84 times the steady height in a round vessel.
- A payload lighter than the liquid in it (0 kg too) is refused with `effects.payload` on.
- A file of a newer format is refused with the message to update the program.
- A stand's members now give way in shear too (Timoshenko), and stands are judged for buckling where `ratings.stand_min_buckling_factor` or `[strength]` is given.
- MCP: file settings are found in lists of any depth and in a task's `set` lines by the simulator's own reader (`named_files`), and a network path is refused without asking the computer it names.
- A name `builtin:...` that nothing built in has is an error; it was opened as a path before.
- `from-cad` writes the machine file and its meshes whole or not at all.
- A 1FK2205 by name sets `ratings.motor_bearing_load_rating_n` (the table was read by no command). It is judged only where a pulley sits on the motor shaft.
- The motor search on a stepper or induction axis tries those motors, each once whatever the supply.
- `sim-cli parts` has one more column, `estimated`, before `price`.
- Bending arms ring at the exact beam's frequency two-way too: within 0.5 % whatever the link carries (was up to 15.7 % high with a tip inertia).
- An obstacle's push acts on the part that touches, on every machine, and on all corners of a face that lies flat.
- A base that turns (`effects.base_reaction`) has its gyroscopic and centrifugal terms and turns with the inertia the machine has where it is. Where an obstacle can push, the base is always two-way.
- A gearbox's switch between driving and driven back without mesh friction is resolved without cutting the step.
- The crane refuses a pick its sling does not reach, before the run and at the grip, with a message.
- The tolerance study takes the joints on the legs of parallel machines (off their places, leaning) and a URDF arm's flange.
- A delta's platform that came loose is a turned box to the self-collision, not a level one.
- The winder's rolls are bodies an obstacle pushes on, also as they grow into one.
- The thermal warm start finds the fixed point of rises that act on each other, and names the place a machine stays at where the settled rise jumps.
- The end stops' loss is summed over the cut steps, so the energy budget closes when a machine falls on its stops.
- Base inertias of the six-axis arms, the palletiser, the arms on a track and the crane include the machine itself, so `effects.base_reaction` takes them; a base less than its machine is refused with the key named.
- The linear delta's guides have moment ratings (Festo EGC-80 data sheet 556814: 36 / 97 / 97 N m); offset rod joints without ratings are named as not judged.
- The turret ring's test model holds the rotor's Coulomb friction (describing function).
- Belts of machine files in the `y-z` plane are tested against the same belt lying in `x-y`.
- Medium and high quality: shadows are soft and widen away from what casts them; see-through bodies that overlap are drawn in their right order.
- `.glb` files are read by the app's own reader, no longer by Bevy's. Pictures (textures) in them are no longer drawn, which a message says; colour, metallic share and roughness are. Files compressed with Draco or with their numbers in a second file are refused.
- The simulation core is faster at the same step size: with every step sampled the palletiser about 4 times, the linear delta
  3, the hexapod, the tripod and the spatial cable robot 2.6, the hexapod on cranks and the planar cable robot 1.7, the arms 1.5 and the
  four-arm delta 1.4 times (release build). Signals stay within the noise of the encoder's resolution.
- A machine out of level and a base that acts back (`effects.base_reaction`) cost far less: 2 to 4 times the plain machine where measured (T-gantry, SCARA, delta, hexapod), not 20 to 90 times; the rotary hexapod some 6 times, a single cam up to 11.
- The resistive settling of a motor's winding is solved exactly within a step (servo and stepper; the induction motor as before).
- Analyses that need the nominal cycle of the same config (checks, bands, sensitivity, why, report, project) run it once.
- Packages, wheels and FMUs are built with the profile `ship` (fat LTO, one codegen unit).
- The app no longer stands still while it works something out: machines, files, lessons, proposals and schematic changes open in the background (the machine shown runs on, Cancel keeps it), and so are the workspace map, friction curves, parts list, ability body, segment times, modes, kept runs, the compared run and exports worked out.
- Dragging a target, a fault or a slider simulates only the newest place; an edit that changes nothing asks nothing of the simulation.
- The scopes' lines and statistics, the travelled path and what labels keep clear of are followed instead of worked out anew each frame.
- The analyses leave three processors free and run at a lower priority (Windows and Linux).
- While another machine is being opened, what would start on the one shown is refused with a message instead of being lost; a stop still works at once.
- "Frame times" among the view's switches: median, 95 %, 99 % and longest of the last 600 frames, split into the window's work (simulation data, panels, 3D scene) and the drawing; `SIM_APP_FRAMES` prints the same table.
- Recordings go to the user's videos folder and exports to the documents (or to the folder picked), no longer into the folder the app was started from.
- Number fields take 1,5 and 1.5 and refuse what could be two numbers; the German window shows a decimal comma. A number is taken when the field is left or Enter is pressed, no longer with each digit.
- Verdicts carry a sign beside their colour. Space runs and pauses the machine; while the timeline shows the past it plays that.
- On Windows the app opens no console window beside it; started from a terminal it writes there.
- Traces with semicolons and decimal commas are read (`replay`, `fit`, the app's Trace tab).
- The Windows programs and the FMI library have the C runtime linked in: the zip and the MSI no longer need the Visual
  C++ redistributable, which nothing installed. They carry a version resource (product, version, description).
- The .deb and the Linux tarball are built on Ubuntu 24.04 and run on Debian 13, Ubuntu 24.04 and newer (the .deb of
  1.2.0 installed on Ubuntu 26.04 only). The .deb names three X11 libraries the app opens at its start and that were
  missing in its dependencies.
- Releases carry `attestation.sigstore.json`, and their files are attested by the tag itself: `gh attestation verify FILE
  --repo ... --source-ref refs/tags/v<version>`.
- Machines with pneumatic cylinders run up to 7 times as fast: the steps are cut finer only where a cylinder meets or leaves its end stop, not all the time it rests there. Results move by up to 5e-5 of their value (the pneumatic axis's peak torque 0.492357 -> 0.492378 N m).

### Fixed

- The stop study judged only the first 60 s of a cycle without a word; the safety distance and the outage study took that over.
- Checks passed on what was never measured: an accuracy test without readings, a grip force where the part was never held.
- Mains power left out the drives' losses, and the cabinet's heat came out too low with feed-back into the mains.
- The linear motor's resistance was that of one phase: its copper loss was a third of what it is.
- Gearbox stiffness curves in six configs, and arm mass and stiffness of the deltas D3 and H4, described different parts.
- The time-optimal plan judged squared losses by a wrong limit; stop category 1 used a wrong torque; a path was not blended over a valve's segment; a dwell showed no progress.
- A replayed trace in whole encoder counts starts where the machine stands.
- Gear play: the gain at which a machine hammers in its play is found by runs in time, not by an estimate about 10 % off; the app's list of modes shows shape and frequency of the engaged gears; gears without play had no damping at zero twist.
- PLC server: planning no longer stops the real-time loop, and after a crash its values are marked bad instead of standing still.
- PLC server: RUSTSEC-2023-0071 (see [docs/plc.md](docs/plc.md)).
- Browser page: a run could mix two configs, and old results stayed after a change.
- Calibration: the note on the motor zeros said subtract; they are added to the encoder's angle.
- Calibration: metres and radians count by their own scatter, not as if 1 rad were 1 m; a change below its own standard error is named.
- Measuring runs: a constant torque is added to the replayed one and reported with its error; it hid smaller errors and was never reported.
- Error budget: the lever and the second way for the screw have the shaft in them; encoder steps and noise are no longer counted a second time in the swing at the stop.
- A URDF link that moves and has no mass is refused; it weighed 0 without a word.
- A machine file whose bodies nest the same rotary axes the other way round is refused; drawing it ended the program.
- The 3D view: the portals' heads, motors and tables no longer go through their own beam; gantry cables run in energy chains.
- The app's list of modes pairs shape and frequency by the shape, or says that there is none.
- A STEP file without a length unit is still read as millimetres, but the command line, the app and Python say so.
- One run of a line has no "± 0" any more, and runs that lost nothing give an upper bound.
- `gripper-hold` is judged without `effects.gripper_time` too, or names what is missing.
- A part key the file does not have yet is written below the others of its table when the app or the web page saves; before, the whole file was written without its comments.
- The new-machine dialog no longer shows belt and axis fields for a delta, which it did not use.
- A screw's shaft turns against the way its nut goes (right-hand thread). It was counted along it, so the reaction moment about the screw's axis had the wrong sign, and `effects.rotor_gyroscopic` with it: on every machine with screws or racks but the scissor lift.
- The masses, the belts, the outside force and the tool's point of a machine on a base lie in one frame, the tool pose's, on every machine and machine file: a tilting base has the right levers. Before, the T-gantry's masses stood 0.7 m too low against its tool, the parallel SCARA's arms 0.32 m, the flying saw's carriage 0.35 m too high, the rotary knife's cut had no lever, and a machine file's axis up a slope was taken in the room's directions.
- A mover track pulls its base evenly through a curve: the pull m v² / R came in pulses at the points of the curve's table, hit or missed by an evaluation.
- A spatial cable robot on a base that turns: what the base's turn does to the platform's own spin is in it.
- The tool point and its path in the 3D view go with a base that gives way as the parts do, on every machine (they stayed off the drawn flange on arms, slides, the H4 delta and the T-gantry).
- A base that turns feels a linear motor's forcer at its place on the slide; a machine file's linear motor has its forcer in what the base feels at all.
- The T-gantry's belt runs stand where their lengths have them: the bottom idler 0.65 m under the Z axis's point (was 0.08 m), the clamp 0.15 m above it (was at it). New key `clamp_at_m` of a machine file's body.
- The energy budget of a machine that runs onto an end stop closes: the toggle press's 0.6 % open at its stop is 0.01 %. The losses of a
  damper that takes hold at once are summed over the sub-steps, no longer taken at the base step's end.
- A part has a full attitude (`Part.rot`): motors, gearboxes, flanges and loads turn with the arm they sit on (serial arms, delta H4, hexapods, cable robots, inclined slides and cranks).
- Belt teeth ran over standing pulley teeth; pulleys, idlers, drums, screws and rollers now turn, teeth stand in the gaps.
- The disc cam, the indexer's cam and the Geneva wheel have their true outline; the roller touches the disc at every angle.
- The winder's web and the ropes and cables leave rolls, rollers and drums on their tangents.
- The torque arrow pointed against the acceleration on motors drawn with a reversed rotor (T-gantry, single axis and others).
- Motor cables end where a real one does (junction box on the base plate or the beam, or the floor), no longer in the air; the SCARA's motor cables no longer run by way of the tool.
- The floor of a machine whose lowest part is round lay up to 2 cm too low (a pulley's box turned with it), and a machine file with a belt could count as standing still as a whole: T-gantry's file, the induction lift and others had no stand.
- The rotary hexapod's six motors all stand outside its base, mirrored in pairs; three pointed inwards.
- A gantry's second rail has posts of its own.
- A machine file's belt ran slanting from the pulley to the body's middle and past its far pulley; it now runs along the guide to a clamp.
- Painted parts were bleached at medium and high quality (Bevy leaves the clear coat's normal at zero when it draws the shade in corners): the clear coat is gone, the colours are those of low quality.
- A config could make Windows sign in to another computer by naming a mesh there (`\\computer\share`): such names, devices and links are refused before anything looks for the file. A CAD file can no longer name other files, nor use up the memory.
- Signs the window's fonts lacked (→, ▾, ✕, the pause bars of the timeline) were empty boxes: the last fallback is now the font that has them.
- Cancelling a diagnosis ended one of its two runs only; the job went on to the end of the other.
- An FMI 3.0 FMU can be written with a universal macOS library, as the macOS package has it: each architecture goes to its own folder. It was refused.
- A small STEP file could make the reader run for minutes, take gigabytes or end the program; what a file names is counted now, not what it defines.
- A part that seizes (guide, joint, gearbox) comes to rest. Before, it trembled and booked up to 2.8 times the supply as losses nobody had supplied. While such a fault lasts the step is cut finer and the run takes longer.
- A refused fault names only switches the machine has.
- A DXF drawing with very many kinds of entities the reader skips, and a STEP file with very many solids it cannot
  read, no longer take a time that grows with the square of their number.
- With `effects.thermal_feedback` a run restored from a snapshot goes on bit for bit as the first did. The controller had the parts' temperatures of one step earlier, which no snapshot holds (differences up to some 1e-8 rad/s after 50 ms).

- MCP: `set_config_values` and `create_session` refuse a value the machine cannot have (a negative mass, a part table put in place of a whole one) with its reason and leave the session as it was; it was kept, and every later tool failed.
- MCP: a file name with a colon ("a.txt:b.html") is refused; on Windows it wrote into a hidden stream of another file.
- A DXF file that was cut off is refused; it ran with the part of the drawing it still had.
- `tune` refuses a phase margin outside 0 to 90 degrees and a gain margin below 0 dB.
- `aas`: names over 128 characters are cut, with the whole text as the description; the metamodel refused them.
- A command of an evidence bundle that crashes on Windows is no longer taken for its result.
- The pick-and-place task example and both user guides named a key that does not exist, `cycle.timing`; it is
  `profile.cycle_timing`.
- The sweep fit read a belt half as stiff as a fifth of its stiffness, because the second dip of the response was too faint to count.
- The design search left the losses of a drive chosen by name out of the energy (120 J where 253 J is right).
- Winder: a core that slips booked no heat for its damper (0.57 % of the supply open, now 0.001 %).
- T-gantry: a tool speed set on a sagging beam left out the slope of the beam.
- Replaying a drive's trace with several rows per controller cycle threw axes against their stops.
- PLC server: a start refused while a path is planned stays refused when the plan is there.
- Braking near the voltage limit no longer exceeds the motor's peak torque: in an abrupt stop the rack axis, the arm on a track,
  the winder and the stacker crane gave up to 1.9 times that.
- Loops retuned across every bound of their machines, friction on and off: parallel SCARA, D3 delta, screw-driven toggle press, hexapod on cranks.

## [1.2.0] - 2026-12-22

A simple mode for people who are new to machines, a 3D view drawn anew, far more faults to simulate with a diagnosis of
them, and time-optimal cycles that keep the thermal limits.

What to know when coming from 1.1.0:

- Cycle times, gains and following errors of shipped configs differ: velocity loops were retuned, the friction
  feedforward is on in most of them, and seven time-optimal machines are slower because they now keep the limits judged
  over the whole cycle.
- An FMU state saved with 1.1.0 is refused: the format is 9.
- Known limit: the margin sweeps judge the bounds at each machine's start pose. With `belt.damping_n_s_m` at its lower
  bound of 50 and the friction off, the T-gantry keeps 30.6 degrees of phase margin at other poses of its cycle, its
  conveyor config 33.5, against the 35 aimed for.
- Known limit: the margin search can miss a resonance damped far less than any shipped machine's (seen at 0.044 %).

### Added

- A simple mode in the desktop app for people who know little about machines: pick a machine by what it is for, set the
  task with two to five sliders in everyday units, press Start, and a traffic light with at most three plain sentences says
  whether it works, with time per round, parts per hour, energy, yearly power cost and accuracy (none at a red light). "Make it work" looks for a
  setting that passes (repairs, a stronger motor, a slower pace, the optimiser) and can be undone; parts break and are
  repaired by a click, and the result says first what the broken part does. New users start in it; a settings file from before keeps the expert's panels. Each machine supplies its card, sliders and faults (`simple.toml`,
  `MachineEntry::simple`). `control::CyclePlan` gives a cycle's planned time without running it.

- The 3D view draws a cut belt as cut: parted in its longest run, both ends hanging (drawn, not computed).
- Faults: parts that come loose. Slip at a torque or force limit (`pulley/slip`, `pinion/slip`, `coupling/slip`,
  `gearbox/teeth_stripped`, `clamp/slip`, `web/slip`; the friction's heat is the budget's row `fault`) and play
  (`pulley/bore_wear`, `screw/nut_loose`, `screw/bearing_play`, `joint/pin_wear`), on every machine with such a part and an
  elastic model, one drive alone with `pulley.<motor>`. The serialized FMU state is format 9 (it carries what has slipped).
- Faults: a connection that slides while its limit falls books the limit times the way (it was up to 30 % too much), the drive's
  Maxwell arm counts towards what a loose connection holds, the winder's web damping follows the sliding web, and an injected or
  cleared fault books the change of the machine's stored energy.

- The 3D view is drawn anew: parts in the shape their id names (motors with ribs, flange and connectors, planetary
  gearboxes, toothed belts and pulleys, slotted profiles, rails, bolted plates, rods with ball joints) in materials the
  app makes itself, in a studio with image-based light, soft shadows and a floor that fades into the background. A
  "Quality" setting (low, medium, high; kept; low to begin with on built-in graphics) decides what the graphics card is asked for. The camera glides, a double
  click brings it to a part, "Turntable" turns it round the machine. "Forces" also shows the motors' torques; parts that
  touch an obstacle or that a fault acts on are marked; in a cycle the tool's last seconds are drawn, by speed if wanted.
  The machine starts large and whole in the view and is framed again when it or the window changes, until you move the
  camera; its values are written beside it, not over it or each other; a machine that would hang in the air stands on a
  plain stand that is no part of it; the view's controls start as one row, and the app keeps the choice.
- Fault injection into a running simulation: `Sim::inject`, the Python `faults`, `fault_run`, `Sim.inject_fault` and
  `Sim.fault_report`, the MCP tools `list_faults`, `inject_fault`, `clear_faults` and `run_with_faults`, the OPC UA
  node `command.fault` and the FMU string input `command.fault` (`PART:KIND[:SEVERITY]`); `sim-cli faults MACHINE`
  lists what a machine takes. New wear rules `belt/tooth_wear`, `belt/tooth_shear`, `motor/commutation_error`,
  `motor/cogging_up`, `motor/brake_wear` and `cylinder/seal_leak` (a piston seal leak between a cylinder's chambers).
- Faults: a forced tooth skip (`belt/tooth_skip`) and a snap of one cable (`cable.<n>/snap`); the FMU state now carries the faults injected before it; the planning copy of the controller begins every step with the machine's memory (the palletiser's inverse-kinematics start), so a fault at severity 0 is bit for bit the healthy run; a fault run in Python is capped by its base steps.
- Faults: `segment.<n>/force_loss` for the coil segments of the mover track, and a Faults section in the app's Parameters tab (add, edit severity, start and ramp, remove; refused faults are said and leave the config as it was).
- Faults: `motor.<id>/eccentric_load` (a once-per-revolution load torque on the shaft, `eccentric_load_at_full` of the peak torque; its work is the budget's row `fault`) and `gearbox/tooth_skip` (the single axis; the input jumps one tooth, no energy booked). The panel keeps a fault's pattern when another one is removed.
- Faults that come back: once per revolution, tooth mesh or ball pass (`bearing`, `gearbox`, `coupling`, `pulley`, `idler`, `screw`, `roll`, `brake/dragging`) and at one place of the travel (`guide/dent`, `dry_zone`, `dirt`, `rail_step`, `cable_chain/snag`, `belt/cord_break`, `belt/foreign_body`, `rack/*`, `screw/lead_error`, with `position_m`); wrong parameters (`gearbox/wrong_ratio`, `belt/tooth_short`, `tooth_long`, `tensioner_stuck`, `ambient/drop`, one belt section `cut` or slack on machines from files, and more) and drive and encoder faults (`phase_lost`, `commutation_offset`, `loop_gain_low`, `winding_resistance_up`, `resolver_mismatch`, `encoder_resolution_loss`).
- Fault diagnosis: `sim-cli diagnose MACHINE --fault ...` and the button Diagnose in the app's Faults section name the signal that shows a fault best and the order, frequency or place where to look, or say that it is not clear or too small.
- Faults: structural failures. A link of an arm bent, cracked or broken (`link.<n>`), the palletiser's rod snapped
  (`bar.2/bar_break`), a rod or an upper arm of a delta broken (`rod.<n>/rod_break`, `arm.<id>/arm_break`: D3, D4, linear,
  H4), a cable robot's pulley shifted or a cable wound on its own turns (`cable.<n>/anchor_shift`, `spooling`). What breaks off
  falls and is drawn. An intermittent break is refused. A fault put into the config of a running simulation (as the app does) is
  booked in the energy budget's row `fault`; one injected keeps the friction's and the teeth's memory.
- `optimise` finds a way round obstacles for a move the straight line of which does not keep `profile.min_clearance_m`
  (`sim-components::route`, RRT-connect, several candidates ranked by planned time, verified against the verdicts);
  the way is listed as `cycle.segment[n].via_m`. The app's Parameters tab has an Obstacles editor (add, remove, name,
  centre, size). With the switch Click in the view to add a target, a click in the 3D view adds a segment to the cycle at
  the pose that puts the tool where the pointer looks (`sim-components::pick`). Targets can be inserted after any
  target and dragged by their sphere; "Find a way round" draws the ways in the view before "Use this way" takes them.
  The router makes the fastest way of each blocked move quicker by moving its via points (`route::polish`).
- `kinematics_sim.Sim(cfg, max_points=100_000)`: the operating points kept for plots are thinned evenly to that limit,
  and of the gripper's held samples only the one that asks most of the cup is kept, so a long co-simulation stays in
  bounded memory with the same columns and verdicts. The drive-overload samples (`effects.drive_overload`) still grow
  with the run: the repeating-cycle peak needs every one.
- The app's 3D view: switches Axes (a triad in the corner), Grid (a floor grid with its cell size), Travel (each axis's
  ends from its limits) and Orthographic (a camera without perspective; Front, Side and Top then give true elevations).
- `[scene] meshes_dir` names a folder of CAD meshes (`<part id>.glb`) relative to the config or machine file; a part
  without one keeps its drawn shape.
- Machine files: a span's `yaw_lever_m` and `yaw_lever_axes` put its belt run on a yawing gantry's yaw; the H-bot's and
  CoreXY's runs along the bridge carry it.
- Checks `tracking` and `tracking-angle`: the tool's error while it moves against `ratings.tracking_tolerance_m` and
  `ratings.tracking_tolerance_rad`, judged only where a config sets them (none shipped does, so no verdict moves).
- `crane.hook_block_friction_coefficient`: the hook block's friction along the payload's faces (default the floor's
  0.3, so no figure moves).

### Changed

- Catalogue: the Gates, Megadyne, HIWIN and Festo EGC / ELGA rows were compared with the vendors' PDFs value by value
  (no value wrong; the HIWIN page references were one too high and are corrected); THK could not be checked (site down).

- The friction feedforward from the machine's model is on in most shipped configs, where the tool follows better with
  it: new on the single axis (following error 194 um to 66 um), linear delta (661 um to 343 um), parallel SCARA, arms,
  palletiser, slider crank, toggle press, wafer handler and eight more machine files. The table for every config is in
  docs/validation.md. The search no longer passes the 1FK2104-6AF on the EXCT-30 (settling 0.117 mm against 0.1 mm).
  The peak distance off the path rises on some (parallel SCARA 0.71 mm to 1.04 mm).

- The time-optimal cycle and path keep the limits judged over the whole cycle too: winding temperature, S1, RMS current,
  gearbox torque and lives, mean braking power (`profile.time_optimal_cycle_limits`, on; false gives the plan as before).
  Seven machines' cycles that failed one now pass and take longer: linear motor axis 0.628 → 0.771 s, flying saw 0.822 →
  0.970 s, rack axis 1.174 → 1.326 s, rotary table 1.239 → 1.353 s, URDF arm 1.827 → 1.872 s, four-arm delta 0.677 →
  0.700 s, parallel SCARA 0.785 → 0.791 s. A load no speed is slow enough for is refused (`error-cycle-limits`).
- `search` says where a candidate passes a time-optimal cycle only by being slower: the column `unslowed_cycle_s` (CLI,
  Python), the result column in the app. The cycle time counts for the front, and `--rank-by time` orders by it.

- `sim-cli margins` and `tune` measure only the points of a velocity loop's response that decide a margin, told by a
  short sweep beforehand; the margins are the same, in a fraction of the time.
- Velocity loops retuned for 35 degrees and 6 dB with the friction off, at the cycle's poses and across the bounds: the
  parallel SCARA's Z (0.0443 behind 1 ms -> 0.042 behind 0.5 ms), the T-gantry conveyor example (0.037 -> 0.033), the
  hexapod (0.4 -> 0.36), the toggle press (0.25 -> 0.24), the delta D4's tool turn (0.05 -> 0.054) and the base turn and
  shoulder of the five- and seven-axis arms (as the six-axis arm's). Every verdict still passes.
- The app redraws only a few times a second while paused and untouched, and every frame while anything moves, a job
  runs or the window is used. Without CAD meshes, motors get a flange and shaft, long square bars a grooved profile.
- `sim-cli tune` also measures with the motor and guide friction off, so the gains it suggests keep the margins in
  both cases, as the shipped configs' sweeps require. The T-gantry conveyor example takes the default's gains.
- Margins are measured at each pose in the payload state the cycle has there (`margin_payloads`); `tune`'s notch and
  the app's hammering pose follow it.
- The time-optimal plan keeps back the speed share of each place's own pose, not the start pose's.
- Stops: the step is cut finer at a joint stop on every machine (was the joint machines and the linear delta only).
- The rocking forearm (`effects.bar_rocking`) moves the tool pose and is a free coordinate in an arm's trains and held
  modes, with its rod's damping in the modes' figures.
- Two-way link bending bends as the exact cantilever under its own weight and a static tip load (a static coordinate
  without inertia, signals `link.<n>.bend_static` and `link.<n>.bend_across_static`); its tool velocity includes the
  shift's rate.
- The screw portal and five-axis machine files sum their belt mass run by run (spans), as the other portals do.
- The T-gantry's obstacle push acts, with the Z axis's lean, on the elastic model's own coordinates, so whichever part
  touches (the payload, the Z axis's foot) is held; the step is cut four times finer under it (`Machine::push_substeps`).
  A compliant base's deflections are contact coordinates too, so the push reaches the base through the slopes of the
  part that touches.
- Gains retuned so that every pose keeps 35 degrees of phase margin without the payload too: the six-axis arm's
  `[drive.2]` velocity gain 0.15 -> 0.3, the arm on a track's `[drive.3]` 0.15 -> 0.3, the linear motor axis's
  8000 -> 6500 N s/m.
- The crane: a pick with the hook block inside the payload is refused at the grip (`Sim::pick_refused`); the hook
  block rubs along the payload's faces; a payload let go is a free body that falls, lands, rests on or under the hook
  block and is picked again where it lies, its energy in the machine's books.
- The wafer handler's trace fit takes its trains' twist (`twist_at`).
- The velocity loops' margins are measured without the encoders' rounding and noise, the speed still taken as the
  position difference per cycle: at high frequencies the test swing was under one count, so the mover track and the
  linear motor axis read the rounding (mover track now 13.2 to 17.3 dB gain margin, linear motor axis 23.90 dB with the
  payload at its new gain).
- The planner's orientation rates on a turning slerp are exact (closed form), not difference quotients.
- The FMU's saved state is format 9 and ends in a CRC-32; an earlier format is refused by name. A state is
  checked whole (start and sample times finite, one output per signal, value types, every controller vector against
  the machine) before anything is replaced.
- The cam table's periodic spline is solved in O(n) (cyclic tridiagonal), so a 9000-row table from the PLC builds in
  about a millisecond instead of stalling the simulation for a minute.
- App and `sim-cli` write every output, config, setting and export beside the target and move it into place; a failed
  write no longer truncates an existing file, and the temporary file is created only where no file is, so a file or
  link planted at its name is never written through.
- The search ranks with its sort keys computed once per candidate. One helper each for clamped table interpolation and
  for the equivalent load; `Sim::step` uses `advance_refined`.
- CI: the PyPI installs of the release and Python publish jobs are pinned by hash (fmpy for the FMU check, numpy and
  maturin), the FMU check runs without write permission, checkouts keep no credentials, a release tag is checked
  against `Cargo.toml`, the fuzz workflow's `seconds` input is validated, and `THIRD-PARTY-LICENSES.md` is checked to be
  current (it was regenerated). The MSI upgrades an installed build of the same version.
- A gear with mesh friction no longer cuts the step for the efficiency switch it does not use: holds against an
  obstacle on the arms and the palletiser run 2 to 4 times faster, with the same results.

### Fixed

- The cycle analysis gave the time and the energies of the whole measured span where a cycle repeats only every second or
  third pass (the overhead crane: 14.09 s for a cycle of 7.04 s), in the app, `sim-cli analyze`, Python and the web page;
  they are now those of one pass. The verdicts do not change. A cancelled analysis also ends within a cycle.

- A switch flipped in the running simulation set what the machine remembers back to its start where nothing else of it changed (a mover
  track's coil temperatures to 0 K, frictions' anchors).
- `Machine::trains` of a machine from a file with a tool centre point took its screws' stiffness at the tool's height instead of the
  slide's (portal-c: 25 % too soft in Z at the start pose); only the time-optimal planner's jerk room reads it.
- Catalogue: motors and drives of Beckhoff, B&R, Lenze, Mitsubishi, SEW, Yaskawa and Rexroth ctrlX checked row by row against the vendors' own documents (what, which edition and date in each file's `notes`); the Yaskawa SGM7A-10D (400 V) is now paired with the SGD7S-5R4D (was 3R5D), and the minimum external resistance of the SGD7S-210D/-260D (18 ohm) and -280D/-370D (14.25 ohm) is filled in. Kollmorgen and Rexroth MS2N could not be fetched and stay unchecked.

- Friction feedforward from the machine's model: it let go of the friction when the plan stopped, which a guide does
  not, so the axis stopped short (33 um on the single axis) and crept in over 100 ms. It now holds what the guide, the
  gearbox's teeth and the joints hold at rest (`Machine::planned_friction`). It also left out the gearbox's loss on the
  weight on the arms, the palletiser, SCARA, screw axis, H4, crane, parallel SCARA and wafer handler, and all friction
  of the scissor lift.
- Friction feedforward from the machine's model: on a machine with pneumatic cylinders it was 0 (the cylinders' wrapper
  dropped it). After an axis was moved in velocity or torque mode, or with the feedforward switched off and on again
  between two moves, it held the friction of the last planned way, whichever way the axis had come since.
- `fit`: rows next to a standstill counted by the chance sign of a motor's creep, which moved a fitted mass by a quarter of
  its standard error between a run's own columns and the same through a mapping. A speed below 1e-4 of the top has no sign.
- The winder judges its gearboxes' planet bearing life (`gearbox-life`): it rates n2B 695 r/min at 65 N m, an estimate
  from Siemens' NRB080 with ratio 7 (bounds 353 to 1600 r/min); both lives were "not judged" before.
- Ball screw life (`screw-life`): the two nut halves' lives are now combined as ISO 3408-5:2006, 7.2.3, Eq. (39.1)
  does, (L_1^(-10/9) + L_2^(-10/9))^(-9/10), each half's mean kept apart over the cycle; the halves' damages were
  added before, which gave up to 6.7 % less life (2^(-1/10) where both halves carry the same). The shipped screws'
  lives rise by 1.2 % to 7.2 %. The screw's signal `screw.<id>.damage_rate` is now one per half,
  `.damage_rate_pos` and `.damage_rate_neg`.
- The .deb requires `libc6 (>= <glibc of the build host>)`, so it no longer installs on a distro too old to run it; THIRD-PARTY-LICENSES.md also covers the macOS builds.
- Sizing verdicts: life figures shown use each motor's own ratings; the stop study fails a stop that ran into an end stop; the search flags gearboxes judged on the old gearbox's ratings (`gearbox-ratings-kept`; the app's search table now has a column "Estimated" with every such flag); the warm start sets the housing with the iron loss.
- The parallel SCARA's arm angle was NaN at the plate positions where the half-angle equation's leading coefficient vanishes (a circle across the shipped working range); it now shares the linkage code of the planar delta. `the_inverse_is_finite_where_the_half_angle_equations_leading_coefficient_vanishes` (machine-parallel-scara).
- Audit round 3, group C: a G-code program's total poses are bounded (`error-path-long`); injected faults of one part and kind replace each other in the config instead of piling up; Python's `fmu()` refuses `*_file` keys as the CLI does; the dataset check no longer reads a path before refusing it; FMI 3.0 Booleans accept any non-zero byte.
- A fault the controller holds (a drive's, the supply's, the fieldbus's, the load encoder's) injected again at severity 0 into a running simulation (FMU, OPC UA, Python, the app), or left out of a reconfigured config, stayed in force; it is now gone.
- A gearbox put in by name now also sets what the checks judge it by: a Harmonic Drive strain wave gear its rated torque
  and life (`strain_wave.rated_torque_nm`, `rated_life_h`, the latter a new catalogue column), and a gearbox of Apex,
  Neugart or WITTENSTEIN its highest input speed and radial force. Before, the life check of a strain wave gear used the
  config's old rating (the CSG17-8-100 on the arm on a track was judged at 137 N m instead of 31 N m, a life 86 times
  too long). A task file with `rate_per_min = 0` is refused; a path of thousands of pieces is timed in linear time.
- A drive that tripped on its monitoring (`effects.drive_monitoring`) fails the new check `drive-trip`, so a catalogue
  search no longer ranks it as passing; a cycle run ends at the trip instead of with `error-conveyor-unreachable`.
- A speed or torque setpoint that is NaN or infinite is refused (`error-setpoint-not-finite`) in every front end; the
  FMU reports a warning at the next step instead of latching full torque.
- A float key written as a whole number (`carriage_kg = 4`, also inside a table set as a whole and in a JSON machine
  file) is a float, not a count: its bands are no longer rounded, `--set key=4.5` works, and Save keeps the typed `4`.
- A table set as a whole (`--set "start={...}"`, `cfg["start"] = {...}`) has its keys checked; a misspelt one is refused
  with the nearest key named, also for a key that names a list.
- The MCP server checks every `*_file` value, also inside tables, before it assigns any, so a refused path is never
  opened.
- A belt section whose length reaches zero within the axes' strokes is refused; a scissor-lift file refuses gantry and
  tcp nodes; an axis or body listed twice in `axes` or `carries` is refused; `plane` written on one section only is
  compared with the default plane.
- OPC UA: writing false to `command.move`, `command.disable`, `command.enable` or `command.run_path` returns Good, as
  documented; MC_GearIn and MC_CamIn on an axis that is already a master are refused (ErrorID 9); node ids are built
  once and the cam table is published only when it changes; on Linux and macOS the pki `private` folder is 0700 and
  the key 0600.
- FMU: `SetString` refuses text that is not UTF-8; `GetBoolean` and `GetString` refuse reads before initialisation;
  `file://server/share/...` resources keep their network form and `file://localhost/...` and `file://C:/...` work;
  `command.run_path` plans through `Sim::plan_run` and reads the config only when the simulation is built, so an
  orientation speed not above 0 is refused on leaving initialisation.
- The app's Save refuses to overwrite a machine file (TOML or JSON) with a config not opened from it, and a machine file
  saved over itself keeps its comments. The tripped-run note names a monitoring trip too.
- `sim-cli`: a trace with no samples is refused instead of panicking; counts and indexes (`--runs`, `--count`, `--points`,
  `--motor`, `--sweep-motor`, `--samples`, `--seed`, `--every`) must be whole numbers in range, and ranges that make
  no sense are refused; `workspace --z` out of range is refused instead of clamped; `fmu` refuses a config naming a
  file it could not carry; `parameters --out` writes its file; `--out NUL` works.
- An infinite life (a part that does not wear out) passes without `verdict-not-finite`; a NaN utilisation ranks as the
  worst, not the nearest to passing.
- `kinematics_sim.fit` and the browser's fit give the payload-step rows `sim-cli fit` gives (one shared row builder);
  browser scopes of a long path are thinned while recording.
- The catalogue validator and loader refuse `nan` and `inf`; `tools/check_fmu.py` fails on NaN.
- The planar delta's inverse kinematics is exact where its half-angle equation's leading term vanishes (it returned
  NaN there).
- Margins: the phase margin is read at each crossover whichever way the loop crosses, and stability from the net
  Nyquist count, so a resonance crossing inside the unit circle after the phase passed -180 degrees no longer reads a
  stable loop as unstable (the six-axis arm's base turn at its backlash bound, the linear motor axis at its damping's
  low bound).
- The crane: a payload set down within the sling's length is picked where it lies, not taken as a new payload at the
  hook block's speed (that booked 0.013 J).

## [1.1.0] - 2026-11-25

### Reliability, usability, functions and speed (23 to 25 November)

The audit of 23 November and the work it asked for; each item was reviewed by experiment (a test that fails without
it). The physics audit of 21 and 22 November follows below it.

### Changed

- `sim-cli` exits with 1 when a judged row fails (`verdicts`, also with `--bands` and `--worst`, `margins`, `stop`,
  `accuracy`, `report`); 0 when all pass; 2 stays for usage and config errors. The table is printed in full first.
  Scripts that read the exit code of these commands as "ran through" must accept 1: the overhead crane's shipped
  config fails one check (its input shaper is off by default), and a worst case that fails under `--bands` counts.
- The MCP server refuses a config value that names a file (a key ending in `_file`, such as `arm.urdf_file` or a cam's
  `table_file`) unless it is empty, the machine's built-in value, or a file of at most 5 MB inside the folder the
  operator names in `KINEMATICS_SIM_MCP_IN_DIR`; the refusal does not tell whether the file exists. TOML text the
  server's own parser cannot read is refused before the core reads it; on Python 3.10, which has no TOML parser of
  its own, any TOML text that holds `_file` or an escape is refused.
- The optimiser's refusal of a cycle that fails as configured has a message of its own ("The cycle as configured
  already fails: ..."), no longer "Configuration value is out of range", and names the failing checks by their labels,
  each once (a linear motor's speed in m/s), in the app and at the command line.
- The web page's plain wheel scrolls the page; Ctrl + wheel (or a trackpad pinch) zooms the 3D view and the plots. On
  touch a vertical swipe scrolls past the view.
- The app's window title is "Kinematics Simulation"; its speed slider goes up to 10.
- The steps of the T-gantry (its default cycle 38 % faster), the spatial cable robot (18 to 36 %) and the rotary
  hexapod (6 %) are cheaper: no heap allocations in their derivatives and forward kinematics, the cranks' terms worked
  out once per call. Every output is unchanged.
- `drive.notch_frequency_hz = 0` is no notch for that motor (`effects.notch_filter` stays machine-wide).
- CI: the long sweeps of the loops' margins across the bounds run weekly and by hand, no longer on a push to main
  (since the margins are measured at every pose of the cycle they take hours), in fifteen groups of up to 6 hours.

### Added

- A result that is not finite (an unstable loop, or a winding that heats without end) is named: `sim-cli` says so on
  the error stream after `verdicts`, `stop` and `accuracy`, with a pointer to `sim-cli margins`; the app says it once
  per analysis.
- `sim-cli --version` and `-V`; `sim-cli help`, `help COMMAND` and `COMMAND --help` (one command to a line, a command's
  options, the topics `options`, `paths`, `units`); a usage error names the command's help in one line.
- Config errors at the command line name the nearest key of a misspelt one and show the value that is out of range,
  with the limit it broke wherever a shared reader refused it (above 0, not negative, finite and at most 1e15), in the
  machine, the drive model and the analyses; a check made elsewhere shows the value, a machine file's node path
  neither.
- Long analyses can be watched and stopped: `Progress`, `with_progress` and `Cancelled` in `sim_components::analysis`
  (every batch of runs counts into the job and stops taking runs once it is cancelled; a run already started is
  finished), `Job` and `Cancelled` in the Python module, a progress bar and a Cancel button for the app's long
  computations (checks with bands, sensitivity, optimiser, tuning, report, band traces, motor search, kinematics
  comparison). Switching the machine or opening another file stops the jobs under way.
- MCP server: a call given up at its timeout or cancelled by the client stops computing; its progress notices carry
  the time used of the timeout and the runs done of those planned; a panic of the core is an error of the tool, not
  the end of the server; at most 32 sessions (the least recently used is dropped) and limits on `runs`, `points` and
  `repeats`; `loop_margins` takes `top` and orders its rows worst first.
- App: messages at the top of the left panel on every tab; undo and redo of config edits (Ctrl+Z, Ctrl+Y), a
  "modified" mark and a Save / Discard / Cancel question before a machine switch or closing the window drops edits;
  language, theme, units, speed and the last config file are remembered between starts (`settings.toml` in the
  user's config folder, `SIM_APP_SETTINGS` for another file); the Parameters tab has a filter, the config path on
  hover, a list of the values changed from the default and catalogue drop-downs for motor, supply, gearbox, drive,
  axis and belt. Opening a config or machine file over unsaved edits asks first too; its Save writes the file the
  config was last opened from or saved to (the file dialog where there is none or it was a JSON machine file), never
  the one being opened. A JSON machine file is reopened at the next start.
- Web page: Shift + drag or a right or middle drag pans, a double click or "Fit" fits the view again, "+" and "−"
  zoom; on touch a sideways swipe turns the machine, and two fingers pinch, pan sideways and tilt (their vertical
  movement) without scrolling the page.
- `sim-cli tune MACHINE [--phase-margin DEG] [--gain-margin DB] [--no-notch]` (`sim_components::tune::velocity_loops`):
  each motor's largest velocity gain that keeps the least phase and gain margin over the cycle's poses at 35 degrees
  and 6 dB, the position gain with it, and a notch on a machine mode that holds the gain back; the margins before and
  after, ready-to-paste `--set` words, exit code 1 where the targets are not met; it can be watched and stopped as
  the other analyses. It looks at the poses, not across the bounds: `margins --bands` afterwards (the single axis's
  and the rotary knife's shipped gains are lower than `tune`'s because they hold over their bounds).
- `sim-cli parameters MACHINE [--family s120|s210]`: for each motor the SINAMICS S120 servo or S210 parameter that
  takes each drive setting (number, name, unit, the value converted), each marked as printed in a Siemens document,
  derived, or without a parameter; tables `siemens/parameters_s120.csv` and `parameters_s210.csv` with their pages.
  An aid for commissioning, to be checked against the drive's firmware.
- A twin can be judged: `sim-cli replay --tolerance NAME=LIMIT,...` (RMS and peak limits per signal) and `sim-cli fit
  --within N` (each fitted value at most N standard errors from the config) say `ok` or `FAIL` with exit code 1;
  `sim-cli fit --write FILE [--sigmas K]` writes the fitted belt stiffness and its K-sigma band (`[bounds]`) into a
  config. Lumped values (the moved mass, friction, the payload factor) are named and not written: no single key holds
  them. The written file keeps neither comments nor key order.
- `sim-cli search --prices FILE`: the user's own price list (`part_number,price`, in one currency of the user's
  choice; no vendor publishes prices) adds a `price` column, ranks by it, and names the part numbers it lacks; a
  candidate's price counts every motor's own parts, the axis by its screw and carriages; `--rank-by price`, also in
  mixes. The app and the Python module refuse a ranking by price (they take no price list yet).
- Drive derating: `ratings.drive_ambient_c`, `ratings.drive_altitude_m` and `ratings.drive_pulse_frequency_hz` derate
  the rated and base-load current of an S210 converter (Table 12-9 of its operating instructions) and of an S120
  Motor Module (altitude, ambient and pulse frequency multiplied, this simulator's assumption on the safe side; Siemens
  does not say how they combine). The maximum current is not derated (Siemens does not say). A condition beyond the
  documents' range, for another maker's drive or without a catalogue drive is refused; the search marks a derated
  drive as estimated. Tables `siemens/derating_s210.csv` and `derating_s120.csv`.
- G-code: `G4 P` dwell, `G61`, `G64`, `G64 P` (P0 = G64), and `profile.feed_override` (above 0, at most 2) on the
  programmed feed of G1, G2, G3 and of RAPID and KRL moves (not G0, never above the axes' limits); a change of mode
  stops at its corner. Where this differs from LinuxCNC is in the user guide.
- Verdict `self-collision`: the machine's own parts against each other in the run and in the plan, against
  `profile.min_clearance_m`. Parts in contact at the start pose count as joined (an arm's links by their order); a
  time-optimal path that brings two parts that close is refused; a machine with fewer than two parts says "not
  checked". On the H4 delta two neighbouring rods start within the clearance and are therefore not compared
  (`docs/model-reference.md`).
- Catalogue: Bosch Rexroth BSHP ball runner blocks (61 rows, C for 100 km as printed) and THK SHS and HSR guides (59
  rows), named as guide sets (`FNS25x4`, `SHS25Cx4`) and offered by the guide search; Festo ELGA-TB-KF-F1, -RF and
  -RF-F1 (`belt_axes_elga.csv` 16 rows) with the travel their loads are stated for, an RF slide screened on Festo's
  5000 km basis.
- `--set` (and the app, the Python module, the OPC UA server and the web page) adds a key a config file may have where
  this one has none: a motor's own `[drive.<id>]` value, ratings, the installation conditions, the feed override; a
  misspelt key is still refused with the nearest one.

### Fixed

- `--catalog DIR` refuses a table with a missing column or a short row, naming the file and the column or line; such
  a table made the program panic later. A blank line in a table is passed over.
- A machine file loaded again (a Python sweep, an FMU made in a loop, the CLI's second load) is the same entry; each
  load leaked an entry before.
- MCP server: `loop_margins` could cut off its worst row at the cap of 25.
- The dataset report's "Apart" table was empty since the fit table gained its units column.
- The S120's balancing of the speed precontrol is p2536, not p1429 (configs, docs); its ramps p1121 and p1135 run
  from the maximum speed p1082.

### Physics audit (21 and 22 November)

Details, measurements and the tests behind each item are in
[estimates-and-open-items.md](docs/development/estimates-and-open-items.md) sections 4 and 10 and in
[model-reference.md](docs/model-reference.md).

- Obstacle contact: every machine takes an obstacle's push on its contact coordinates (the tool, the crane's hook
  block or payload, the winder's dancer), through each machine's own equations, so a load behind a soft belt or gear
  stops at the face (F / k) instead of swinging on by the transmission's give; finer sub-steps while pushed, the push
  on a compliant base's coordinates once, the crash budget closing to 3e-5 of the supply or better.
- Numerics: a gearbox's switch between driving and driven back and a stiff joint stop are resolved by cutting the
  base step where they are stiffer than it (the model unchanged; default cycles bit-identical).
- Modes: each mode's damping from the damped eigenproblem; machine files report every mode with its damping; the
  app's mode list pairs a mode with the held-motor linearised model, never a friction pole; the five-bar's mode shape.
- Loop margins and backlash kicks over the cycle's poses (`sim-cli margins`, a row per pose), a describing-function
  margin across a gearbox's play (`play_margin_db`); the velocity and position loops of the T-gantry, URDF arm, arm on
  a track, palletiser and rotary knife retuned to keep 35 degrees and 6 dB at every pose.
- Screws: the stiffness at the nut in the fit's twist, the mesh bristle and the rest sag; the hysteresis behind a
  screw on the gear's own twist; the crane's second input shaper takes the upper sway, not the rope's bounce.
- Machine files: real belt loops with far idlers (XYZ, screw and C portals, five-axis, dual and rack gantries), a
  plane per belt, the T-gantry file equal to its crate in momentum and in the belt riding on the beam's mode.
- New effects (off as shipped where they move shipped figures): the T-gantry belt runs on the beam mode and beside the
  leaning Z axis (`effects.belt_run_offset`), the hexapod rotors' gyroscopic push (`effects.rotor_gyroscopic`), cable
  inertia, sway and drum geometry (`effects.cable_inertia`, `frame.run_lengths_m`), belt-to-pulley heat in the linear
  delta (`effects.belt_pulley_conduction`), the joint kit's parallelogram rod and crank, a general four-bar, bars on
  bending links, the rod's stiffness (`effects.bar_elasticity`) and the forearm rocking on it (`effects.bar_rocking`),
  one-way bends as a two-shape Ritz basis (within 0.5 % of the exact beam), the crane hook block's contact with the
  payload's top and sides, the stepper's detent while disabled or coasting, frame momentum for the mover track, the
  indexers and the scissor file.
- Fixed: the crane app path test depended on timing (judged now by the middle of one swing); a machine file's push
  counted twice on a compliant base; the PLC link reports a crash with ErrorID 8; run files without `setpoint_age`
  rebuild it from their timing.

### Added

- `effects.screw_stiffness_with_position` and `screw.fixed_bearing_at_m`: a ball screw's axial stiffness follows the
  nut (the shaft E A / a between the fixed bearing and the nut, in series with nut and bearings) in the dynamics, the
  modes and the equilibrium at a pose, with the nut's travel force T² c′ / 2 from the spring's energy. The wafer
  handler's column rings at 438 Hz with the nut 0.1 m from the bearing against 321 Hz at the far end. The screw's
  damper keeps its ratio `screw.axial_damping_ratio` along the stroke (c ∝ √k, the series dampers and the Maxwell
  arm laid out at the nut's place, the arm's store booked like the spring's): the column's damping 0.042 at 0.1 m
  where the far end's damper held gave 0.029.
- MCP server for LLM clients (`kinematics_sim.mcp`, the extra `kinematics-sim[mcp]` with `mcp>=2.3,<3`, the console
  script `kinematics-sim-mcp`; `uvx --from "kinematics-sim[mcp]" kinematics-sim-mcp`): 17 tools (machines, configs as
  named sessions with dotted-path get and set and a diff, sizing verdicts with margins, meanings and bands, cycle
  analysis, inline paths, catalogue search, optimiser, loop margins, accuracy, sensitivity, report and FMU), compact
  JSON with capped tables and a `notes` field with the limits, a timeout (`KINEMATICS_SIM_MCP_TIMEOUT_S`, 900 s) and
  progress; a resource with the model's limits and a prompt "size a motor". The report and the FMU are written only
  into an output folder the operator sets (`KINEMATICS_SIM_MCP_OUT_DIR`), never over a file unless
  `KINEMATICS_SIM_MCP_OVERWRITE=1`, the FMU's sim-fmi library from `KINEMATICS_SIM_FMI_BINARIES` or beside `sim-cli`. `docs/mcp.md` has the client
  configuration for Claude Desktop, Claude Code and Cursor, a worked example, and a section on using `sim-cli` from a
  coding agent with real outputs. `llms.txt` at the repository root and on the project site indexes the docs for
  LLMs. Python `ks.label(cfg, key)` gives a message key's text (a verdict's meaning). The Python package is now a mixed
  one (`crates/sim-py/python/kinematics_sim`, the native module inside it); `import kinematics_sim` is unchanged.
- Validation dashboard on the project site (`/validation/`): every check of `docs/validation.md` with the outcome of
  its tests in that run, a link to each test's source line and, where the test records them, the reference, the
  simulated value, the difference allowed and the margin left. Made by `tools/validation_dashboard.py` (standard
  library only) from the tables, nextest's JUnit file and the values the tests write with
  `sim_core::testkit::record_check` to the file `KS_VALIDATION_OUT` names (nothing without it). The rustdoc of the
  workspace is published under `/api/`. See `docs/dashboard.md`.
- Positioning accuracy and repeatability (`sim-cli accuracy`, Python `ks.accuracy`, `sim_components::accuracy`): each
  tool axis run through ISO 230-2's linear cycle (targets approached from below and above, `--points`, `--repeats`,
  `--dwell`), reported per target and per axis (B, R, E, M, A) and at the tool along ISO 9283 (AP, RP, vAP); verdicts
  `positioning-accuracy` and `positioning-repeatability` against the optional `ratings.max_positioning_error_m` and
  `ratings.max_repeatability_m`. Two optional effects for the axes of `[accuracy]`: `effects.thermal_growth` (screw
  11.5e-6 / K, belt 11.5e-6 / K [estimate], from a given rise and a heated part's) and `effects.lead_error` (a pitch
  error table); off where a config does not have them.
- `sim-cli fit --dataset DIR --report OUT`: one report of a dataset folder. Every trace recording replayed on the
  dataset's machine and config, the torque difference (RMS and worst sample, in N m and as a share of the peak) on the
  fit recording and on the checks, the free values fitted on the first recording against the config's with their
  standard errors, the config's `[bounds]`, each frequency response's resonance against the model's first mode; as
  Markdown, CSV and SVG plots. On the ISW ball screw it gives the figures of docs/validation.md.
- `datasets/RESULTS.md`, one row per dataset, generated from the reports by a test (`UPDATE_RESULTS=1` rewrites it),
  linked from the README's validation table.
- Dataset keys `machine.simulator` (the machine the recordings are replayed on) and `machine.set` (values on top of the
  config); a step-by-step contribution guide in docs/measurement-procedure.md (what to record, sample rates, layout,
  licence, metadata), a fuller `datasets/template`, and the GitHub issue form "Offer a measured dataset".
- `effects.screw_lead_efficiency` and `screw.friction_coefficient` (0.003, THK's general value): a ball screw's
  efficiency from its lead angle, (1 − μ tan β) / (1 + μ / tan β), in place of the catalogue's `screw.efficiency` that
  also holds the nut's preload drag, which the model drags apart. Off in every shipped config but the measured ISW
  bench's `machine.toml`; off keeps the old results to the bit.

### Changed

- The ISW ball screw bench (`datasets/isw-ball-screw-axis/machine.toml`): the screw's efficiency from its lead (0.990
  for 0.9) and the Coulomb friction fitted again on the S-profile (× 1.115: guides 97.7 N, nut preload 1953 N, motor
  shaft 0.293 N m). S-profile replay 5.3 → 4.6 % RMS, checks 13.3 → 13.1 % and 6.1 %; fitted moved mass 57 kg below
  the config's 549 kg (92 below 584 before); first mode unchanged at 137 Hz. The screw shaft's inertia and the
  efficiency on the inertial force, named as missing in 1.0.0's notes, were already modelled: docs/validation.md.
- Global sensitivity over a config's `[bounds]`: `sim-cli sensitivity <machine> --method morris|sobol [--samples N]
  [--seed S] [--result NAME] [--group TABLE]`, Python `ks.global_sensitivity` (module `sim_components::sensitivity`).
  Morris' elementary effects (μ*, μ, σ) as a cheap screening, Sobol' first-order and total indices (Saltelli sampling,
  Jansen estimators) with bootstrap 95 % intervals; per result (the verdicts' margins, peak and RMS torque, winding rise,
  path and dwell error) a ranked CSV and "measure these first" on the error stream; runs on all cores, deterministic for
  a seed. Checked on the Ishigami function and a linear model with known indices.
- The verdict `belt-slack` is now `belt-least-tension`: its value is the lowest belt tension, which has to stay above
  `ratings.belt_min_tension_n`, and a row "belt-slack,,169.8,0,ok" read as 169.8 of slack against none allowed.

### Release polish (session 12)

- Releases: `SHA256SUMS` over every file of the release, a GitHub build provenance attestation for each of them
  (zip, MSI, tarballs, .deb, FMUs) and for the Python wheels and sdist (`gh attestation verify FILE --repo ...`); a
  macOS build (one universal tarball, arm64 and x86_64, unsigned; the README says how to open it) and the darwin64
  binary in the FMUs, both left out with a warning when the macOS build fails.
- `.github/workflows/bench.yml`: the Criterion step and cycle benches of every machine on each push to main and by hand, compared
  with the last run on main by `tools/bench_compare.py`; a median over 15 % slower with the 95 % intervals apart gives
  a warning, never a failure.
- Every crate has `publish = false` (CI's `lint` checks it): the product ships as binaries, wheels and FMUs, not on
  crates.io (CONTRIBUTING.md).
- `examples/README.md` opens with a gallery of eight recipes, one per question users ask (will this motor do it, the
  cheapest motor, how fast a path can go, an E-stop, the energy, input shaping, a fit from a drive trace, an own
  controller in Python or through the FMU), each with its command, its output and what to read from it; the new
  `examples/fmu_controller.py` drives the FMU in torque mode with fmpy.
- Machines `geneva-drive` and `cam-indexer` (crate `machine-crank-cam`): a rotary indexing table of six stations
  stepped by a Geneva wheel (exact wheel angle, speed and acceleration, the acceleration step at the pin's entry and
  exit) or by a cam index drive with the modified sine; checks `indexer-contact-force`, `index-accuracy` (the lock's play
  in the dwell) and `index-settling` (the table's ring after each index).
- `kinematics.redundancy` for the URDF arms in tool space: `"joint_limits"` spends a redundant arm's spare joint on
  keeping the joints off their stops (the null space towards the middles of their ranges), `"home"` (as before) on
  staying near `kinematics.home_joints`.

### Changed

- Speed: the hexapod, the platform on cranks and the spatial cable robot run faster than real time on one core (2 s of
  their default cycles in 0.94, 1.39 and 1.48 s of processor time, from 1.33, 1.84 and 2.39 s). Their dynamics start
  the forward kinematics from the last call's pose (`Mechanism::memory` carries it for snapshots); the cable robot's
  elastic `forward` from its last pose and Jacobian. The cable robots' cycle figures are unchanged to 1e-9; the
  hexapods' move by up to 1.1e-4, as rounding-level changes of the pose move them anyway (docs/validation.md).
- App: a "Loop response" tab: per motor the Bode plot of the velocity loop (open loop, closed loop, and the plant from
  motor torque to speed) with the margins, the machine's resonances and the shaper's and notch filter's frequencies
  marked, and the Nyquist plot around -1; measured in the background with progress and cancel.
- `sim-cli margins` (and Python `margins`) measure at the machine's resonances too and refine the sweep where the loop
  or the plant changes fast (`analysis::refinement`), so a sharp resonance between two of the 60 points is not missed.

### App: layout at 1280 x 720, run differences

- The side panels no longer widen with what a tab holds: a combo box at the end of a wrapped row in the Search tab
  widened the tools panel from 430 to 524 pixels at 1280 x 720 (the effect views by 22, the German parameters the
  setup panel by 8), taken from the 3D view, and it stayed so. Their contents are now laid out in the panel's width.
- The 3D view's controls fold to their first row (presets, Record, "More…") where the view is under 500 pixels tall:
  at 1280 x 720 the opened controls covered half of the 418-pixel view. "More…" / "Less" opens and folds them.
- The runs tab's key figures have a column per kept run less the reference ("Δ" and its label; for the checks, the
  failed ones less the reference's).
- Lists in wrapped rows (motor search, move map, effect comparison) go to the next line where they do not fit.
- The camera frames the machine clear of the folded controls and the timeline (56 pixels at the top and bottom): the
  six-axis arm's top was under the controls and its base under the timeline.
- Window test `at_1280_by_720_the_panels_keep_their_widths_and_the_view_stays_free`.
- Machine `mover-track` (crate `machine-mover-track`): independent movers on a closed track of linear-motor segments, as
  Beckhoff XTS or B&R ACOPOStrak (six movers on two straights of 250 mm modules and two 180° clothoid curves, XTS data
  where published). Each mover a linear-motor joint with its own drive; lateral acceleration and jerk over the rollers'
  wheelbase (clothoid or constant radius), roller load and lift-off against the magnets' attraction, segment currents and
  heating from the movers' coil currents, the gap between movers. Two cam cycles: indexing through stations
  (`default.toml`) and a flying process synchronous with a conveyor (`flying.toml`). Checks `mover-guide-load`,
  `curve-holding`, `station-settling`, `mover-gap`, `segment-current`, `segment-temperature`.
- Machine `overhead-crane` (crate `machine-overhead-crane`): a single-girder overhead crane of 250 kg, bridge, trolley
  and hoist on Siemens 1FK2 and S210, the load a spherical pendulum on an elastic rope that goes slack
  (`effects.rope_stretch`, off the rigid rope; `rope_damping`, `guide_friction`); its sway acts back on both travel
  drives. Checks `rope-max-tension`, `rope-min-tension`, `residual-sway`, `hoist-brake`. The input shaper follows the
  sway's period of the rope's length (`resonance_hz`, `effects.shaper_follows_pose`); the default cycle (travel while
  lowering, back, pick, hoist) passes with it and leaves the load swinging without. Hand calculations (pendulum period, static
  stretch, the energy of a lift) and a SciPy reference of a trapezoidal trolley move.

## [1.0.0] - 2026-11-16

The release was cut on 14 November 2026 at 19c2ad1 and tagged on 16 November 2026; the three
blocks below (Added, Changed, Fixed) are the work merged on 15 November 2026 after the cut, in three waves: failing
tests fixed and independent cross-checks, then new models, actuators and app views, then new machines. The sections
after them are the release as cut.

### Added

- Machines `tripod` (crate `machine-tripod`): a 3-RPS platform on three electric cylinders (ball screw 20 x 10 on a
  1FK2104-4AF each), z and two tilts, its dependent shift and turn judged as `tripod-parasitic`; checks
  `tripod-leg-force`, `tripod-leg-stroke`, `tripod-revolute-angle`, `tripod-cone-angle`.
- Machine `wafer-handler` (crate `machine-wafer-handler`): an R-theta-Z arm of two links coupled by steel bands
  (`effects.band_elasticity`), dynamics by Kane's method; checks `wafer-slip` (pads, vacuum pads or an edge grip),
  `effector-direction`, `elbow-band-slack`, `wrist-band-slack`.
- Machine `toggle-press` (in `machine-crank-cam`): a crank-driven knuckle-joint press with a process force over the ram's
  height and the frame as a spring in series (`effects.frame_stretch`); checks `press-capacity`, `upper-link-force`,
  `lower-link-force`, `rod-force`, `frame-deflection`; `config/toggle-press-cam.toml` runs it by a cam.
- Machine `arm-on-track` (joint kit): the six-axis arm on an 80 kg carriage on a 4 m rack-and-pinion track, a seventh
  joint of the Newton-Euler chain; the carriage's four guide blocks loaded by the arm's reaction (`[track]`,
  `guide-load`, `guide-life`), a prismatic joint on a `[rack]`; tool space with the track as an axis of its own
  (`config/arm-on-track-tool.toml`).
- Machine `winder` (crate `machine-winder`): a PET web from an unwind roll over a dancer roller to a rewind roll, both
  centre-driven by a 1FK2206-2AF through a planetary gearbox on an S120 line-up; roll radius and inertia follow the wound
  length, two elastic web spans that go slack below zero tension, a dancer on a pneumatic cylinder, electronic gearing
  at the rolls' radii with tension and inertia feedforward, a taper over the rewind's radius and the dancer's position
  loop trimming the unwind. Checks `web-tension`, `web-slack`, `dancer-travel`, and per motor `inertia-ratio`,
  `torque-at-full-roll`, `torque-at-core`, `speed-at-core`, `tension-torque-at-full-roll`, which carry the cycle to
  both ends of the roll.
- Machine `hexapod-rotary` (crate `machine-hexapod-rotary`): a six-axis platform on six cranks (6-RSS), each turned by
  a 1FT2104-5AF through an SP100 gearbox, rods with ball joints at both ends; closed-form inverse and Newton forward
  kinematics, dynamics by virtual work; checks `crank-dead-centre`, `rod-buckling`, `crank-ball-joint`,
  `platform-ball-joint` per leg. `chain::inverse`, `chain::eigenvalues` and `chain::condition_number` are shared with
  the hexapod.
- Motor kinds (`motor.kind`): `"stepper"`, a two-phase hybrid stepper behind an open-loop step and direction drive
  (microsteps, detent torque with `effects.detent_torque`, lost steps kept; check `stepper-synchronism`, `motor-peak`
  against the pull-out curve), and `"induction"`, a d-q induction motor on a frequency converter with V/f or
  field-oriented control. `machines/stepper-axis.toml` and `machines/induction-lift.toml`. Torque mode is refused for
  the open-loop kinds (`error-open-loop`); Siemens' S1 check is made for servo motors only.
- A double-acting pneumatic cylinder beside servo axes (`[[machine.cylinder]]` in a machine file,
  `sim_components::pneumatic`): two chambers as gas volumes, ISO 6358 flow elements, a 5/2 or 5/3 valve, throttles,
  end cushions, seal friction; a cycle segment's `valves` and `wait` keys; checks `cushion-energy` and `load-factor`;
  `machines/pneumatic-axis.toml`; `catalog/festo/cylinders_dsbc.csv` (Festo DSBC, 32 to 125 mm).
- Stops (`Command::Halt`): categories 0, 1 and 2 of IEC 60204-1, holding brake delays (`effects.brake_delay`),
  `sim-cli stop` (the stop at the fastest moment of each axis, at the largest energy and on a grid; checks
  `stopping-distance` with `ratings.max_stopping_distance_m` and `stop-dc-link`), `sim-cli run --stop-at`, and stop
  inputs in the FMU (`command.stop_category`), Python (`Sim.stop`, `Sim.enable`) and OPC UA.
- Drive modes for an outside controller: torque and velocity mode per motor (`Sim::set_drive_mode`, bumpless), in the
  FMU (`command.mode.<motor>`, `command.torque.<motor>`, `command.velocity.<motor>`) and in Python
  (`kinematics_sim.Sim` with `step(torque=... | velocity=... | setpoint=...)`, `analyze()`, `verdicts()`): a run under
  your own controller gets the same analysis and verdicts as the built-in drive's. Example
  `crates/sim-py/examples/own_controller.py`.
- Compliant base two-way (`effects.base_reaction`, off): the machine feels the base's acceleration and tilt, base and
  machine solved together, the base's energy in the budget. The four-arm delta, the parallel SCARA, the crank-cam
  machines, the hexapod and the cable robots are mounted on the base as the others are.
- Link bending two-way and in every direction (`effects.link_bending_reaction`, off; `link_bending.directions` with
  `"out_of_plane"` and `"torsion"`, `link_bending.shear_modulus_pa`): the arms' link modes as coordinates of their own;
  coupled modes of joints and links.
- Arms report their joints' modes with the motors held (`JointMachine::held_modes`); `resonance_hz` is the lowest.
- Gearbox mesh friction (`effects.gearbox_mesh_friction`): the efficiency's loss as a friction that depends on the load
  and sticks at rest; on in the joint kit's and the cable robots' configs.
- Gripper time (`effects.gripper_time`, `[gripper]`, mechanical or vacuum) and the check `gripper-hold`
  (`ratings.gripper_safety_factor`).
- Friction feedforward from the machine's own model (`drive.friction_feedforward_model = "machine"`,
  `Machine::steady_friction` on every machine and in machine files), switched on where it helps (the table in
  docs/validation.md).
- Presliding friction of the slides (`effects.slide_presliding`, off): a Dahl state that holds a load at rest; the fit
  reports `held_force_n`, `breakaway_force_n` and `presliding_stiffness_n_m` where the trace tells them.
- The first measured data: `datasets/isw-ball-screw-axis`, three recordings and three velocity sweeps of the ball screw
  bench of ISW, University of Stuttgart (DaRUS, CC BY 4.0), with `tools/darus_ball_screw_to_csv.py`; compared in
  docs/validation.md, "Against measured data". Datasets may keep a machine config (`machine.config`).
- Independent references: the arms' rigid-body dynamics and flange pose against MuJoCo 4.0.1 (six URDF files, 60 states
  each); the D3's dynamics against a Lagrangian in SymPy and its mass split against a MuJoCo multibody model; the D2's
  and the linear delta's inverse dynamics against Lagrangians; the drive's closed loop on the single axis against a
  Python implementation written from the model reference, in four stages.
- Property tests (proptest) of configs, `--set`, machine files, programs, trajectories, cam tables, drive traces,
  mappings, vendor layouts, URDF and the FMI 2 and 3 C functions; a test that sets every number of every shipped config
  to bad values (`bad_numbers.rs`); fuzz targets (`fuzz/`, cargo-fuzz) with a weekly workflow; criterion benchmarks per
  machine (`crates/sim-machines/benches/simulate.rs`, not run in CI).
- The time-optimal plan keeps every limit a verdict judges at a point of the path: the drive's maximum current, the
  gearbox's input speed, the braking resistor's peak power, the machine's own parts (`Machine::rigid_checks`: screw
  speed, d n and axial force, rack feed force) and the joints' friction; `profile.time_optimal_margin`.
- App: mode shapes swung in the 3D view, the travelled path coloured by error, speed or utilisation, the workspace map
  by condition number or tool acceleration, error bands drawn over the cycle's traces; `sim-cli modes --shapes` and
  `sim-cli workspace`. The window tested by synthetic mouse, keyboard and resize input, without a screen
  (`sim-app/src/window_tests.rs`).
- Examples that run (`examples/`, `examples/README.md`), each command tested from the README.
- The documents as a searchable site (mdBook) under https://sparkz400.github.io/KinematicsSimulation/docs/, links checked
  by lychee.
- The Python package prepared for PyPI: metadata, `crates/sim-py/README.md`, a trusted-publishing workflow
  (`publish-python.yml`); the sdist carries the catalogue. Not published yet.
- `analysis::set_max_threads`; the optimiser's candidates of one step run side by side, with the same result on any
  number of threads.

### Changed

- CI: lint first, the tests built once and run in partitions, each check a job of its own; push runs only on main.
- Replay (`sim-cli replay`, `fit`, `identify`) starts from the trace's own state: a run-up to the first row's position
  and speed, none for a trace that starts at the config's own rest.
- The fit smooths over a shorter window where a trace's moves are too short for 40 ms, down to one period of the
  machine's lowest mode; on a run at one speed each way viscous and Coulomb friction are reported as one Coulomb value.
- The stiffness fit from a move refuses a trace whose ringing power is below 1.25 times what the fitted replay leaves.
- A machine built at rest is held where its tool stands, not where its motors' angles put it (`Controller::new`).
- Joint machines work out their setpoint slack when first asked (the seven-axis arm builds in 56 ms instead of 1.8 s);
  faster steps of the hexapod, the cable robots, the four-arm delta and the rigid chain, results bit for bit as before.
- The flying saw: friction feedforward from its carriage's friction; with the retuning below it comes to rest moving
  11.8 µm in 0.2 s after a long move instead of creeping 58 µm.
- Cable robots: the elastic forward kinematics is the platform's static equilibrium on the cables; the inverse asks the
  tension distribution's tensions.
- Crank and cam machines retuned so that their velocity loops keep 35 degrees and 6 dB across their bounds with friction
  off too: the rotary knife's Kp 0.25 -> 0.18 (its cycle's following error 8.86 -> 12.1 mrad), the toggle press's Kp
  0.3 -> 0.25 with kv 140; the flying saw gets a notch filter at 400 Hz (`effects.notch_filter` is now each crank-cam
  machine's own switch) and Kp 0.25, Tn 0.04 s, kv 57 1/s (at least 40.5 degrees and 11.98 dB; following error
  455 -> 366 µm).
- `kinematics_sim.optimise()` returns `dwell_angle_error_peak_rad` (before, after), as `sim-cli optimise` prints it.
- The app's delta and 3D-view pictures in docs/images are taken anew.

### Fixed

- A config number larger than 1e15 or (zero aside) smaller than 1e-15 in size is refused naming the key (below 1e-15 it
  is read as 0); `sim.substeps` above 1000 is refused; a format version that the reader refuses is refused when set.
- A drive started or enabled with a warm winding held its current with the cold resistance's voltage.
- G-code with a multi-byte letter, trajectory files with `inf` or `NaN`, cam tables with infinite values or overflowing
  slopes, KRL positions of `1e999`, a CODESYS export with an empty line above the numbers, mappings that overflow,
  URDF files with loops, huge or tiny axes or overflowing links: each refused instead of a panic, a hang or NaN.
- A program with a very slow feed is refused beyond ten million poses (`error-path-long`) instead of filling memory.
- The time-optimal search for a piece's top speed looped for ever where nothing above 0 fits (the planar delta's
  time-optimal cycle hung).
- Cable robots: no NaN motor angles, speed setpoints or following errors where a cable sat at the edge of its tension
  band or no pose fits the motor angles.
- The app: a drag from a panel turned the camera; no pan; a touchpad's wheel jumped the zoom; a resize left the machine
  out of view; the timeline's buttons and German texts ran out of the view; the travelled path was hidden behind the
  planned one; the app did not start after the merge of two branches.
- `check-dataset .` refused every dataset; the fit advised scaling viscous friction by -8.6 on a run at one speed.
- The tests that failed at the cut: the parallel SCARA's creep at rest and its state after a ratio change, the four-arm
  delta's tool turn after a ratio change and over OPC UA (its config keeps the tool on its spring), the CLI's energy
  budget read by column name; the cross-machine tests now judge turning axes in rad, allow the gears' twist under load
  (the palletiser in the model switch, tuning and ratio-change tests) and tell a ring-down from hunting; the app's tests
  wait for the app, not for a count of frames or the wall clock. The shaper test allows the torque a stuck gear mesh
  holds; the effect-switch test runs long cycles until their via point's corner has passed.

### Added

- `verdicts`, `search` and `optimise --path FILE [--time-optimal]` (and Python's `path=`): the path or program is
  judged, searched on and shortened in place of the cycle, through an optional `[path]` config table.
- Corners next to an arc or a spline are rounded within `profile.corner_tolerance_m` (G2), no longer stopped at; the
  optimiser tries a lift with its two corners rounded (`cycle.segment[i].corners_m`).
- The time-optimal plan takes each motor's shaft friction, gearbox drag and (machine files) guide friction off its
  torque at the planned speed (`Machine::rigid_friction`).
- G-code F is the speed along the path; RAPID speeds (`v100`, speeddata) and KRL `$VEL.CP` are read, and on arms in tool
  space RAPID's quaternions and KRL's A, B, C set the orientation.

- App search tab: every option of `sim-cli search` (maker, drives, rank by, one motor, duty mix), a candidates x checks
  heat map of the utilisations, cost against worst margin coloured by energy with the front, the best candidates'
  operating points on their torque-speed curves, and why each failing one fails; a ratio sweep view (inertia ratio and
  tightest check over the gear ratio or pulley radius, optimum and catalogue gearboxes marked) and a kinematics
  comparison of one task file. Path tab: maps of peak torque and following error from a grid of short moves.

- App tab "Torque & error" and report charts: per motor its own torque-speed chart (peak, S1, the voltage limit at
  the run's lowest DC link from R, L, kE and U_dc, the drive's current limit, points coloured by time, RMS point, several
  runs overlaid); the tool's error normal and tangential to the path with tolerance band and histogram, the angle error
  apart; the torque split stacked and feedforward against feedback; a utilisation timeline per motor; spectra and a
  spectrogram with the machine's resonances; the trace's residual; an error arrow in 3D at the scrub time
  (`sim_components::charts`, `DriveParams::voltage_limited_torque`, `CycleLoad::path_error_series`).
- Drive monitoring and fault reactions (`effects.drive_monitoring`, off by default): each drive trips on its
  following error window (S120 p2546), a standstill window (p2542/p2543), a motor blocked at its torque limit (F07900)
  and optionally a band around the expected torque, and every drive then stops by its own `drive.fault_reaction`
  (`off1`, `off3`, `sto`, `current_limit`; per motor as `[drive.<id>]`). `Controller::fault` reports the monitor, the
  drive, the time and each axis' stopping distance; `sim-cli run` and the app's messages say them.
- Capsules as collision bodies (`Machine::collision_capsules`, `sim_core::Capsule`) with an exact segment-to-box
  clearance; the D3's rods and arms and the D4's telescope are capsules.
- Obstacles take a contact `stiffness_n_m` and `damping_n_s_m`.

- Catalogue: gearboxes of WITTENSTEIN (SP+, TP+), Neugart (PLE, PLN, PLFE), Apex (PEII, AF) and Harmonic Drive (CSF,
  CSG, SHG); HIWIN ball screws (FDW, FDC, FSH) and guides (HG, EG); Siemens 1FN3 and Beckhoff AL8000 linear motors;
  Gates belts; Festo EGC/ELGA and Rexroth CKR single belt axes; motor shafts of Siemens, Beckhoff, SEW and Yaskawa.
  `search --gearboxes` takes a maker or series (`wittenstein-sp`), `search --axes` tries screws, guide sets and linear
  motors on screw, rack and linear motor machines; `catalog::gearboxes_for_motor` and `catalog::axes_for` for the search.

- Machines `hexapod` (crate `machine-hexapod`): a Stewart-Gough platform on six ball-screw cylinders, closed-form inverse
  and Newton forward kinematics, dynamics through the platform's twist, joint-angle, stroke and singularity limits, each
  leg's screw judged under the leg's force (buckling, static load, speed, life).
- Machines `cable-planar` and `cable-spatial` (crate `machine-cable-robot`): cable robots on 4 and 8 winches with pulley
  kinematics, a QP tension distribution within each cable's band, the wrench-feasible workspace
  (`error-cable-wrench-infeasible`), elastic cables (EA / l, `effects.cable_stretch`, `cable_damping`,
  `winch_friction`), natural frequencies on the cables, and the checks `cable-max-tension` and `cable-min-tension`.

- Dual-drive gantries in machine files keep their drives in step as master/slave or cross-coupled (`gantry.sync`,
  `gantry.sync_gain_1_s`), beside each drive following the common setpoint.
- Tool centre points over a rotary or tilting table (`machine.tcp` `table`, `table_pivot_m`): table/table and
  head/table five-axis machines; `machines/five-axis-table.toml`.
- A mechanical disc cam with a roller follower (`disc-cam`): lift law, pressure angle, contact force, checks
  `disc-contact-force` and `disc-pressure-angle`.
- Electronic cams: a new master speed under a running cam ramps to it; the cam's speed, acceleration and jerk are
  verdicts (`cam-speed`, `cam-acceleration`, `cam-jerk`); `config/<id>-cam.toml` beside each crank-cam machine runs its
  cam.
- PLCopen over OPC UA: MC_GearIn, MC_GearOut, MC_CamIn and MC_CamOut (states ContinuousMotion and SynchronizedMotion),
  with the client's cam table or the machine's own cam; ST examples `sim_sync.st`.

- FMI: inputs `command.cycle`, `command.target.<axis>` with `command.move`, and `command.path` / `command.path_file`
  with `command.run_path`, which start the cycle, a move and a path as `sim-cli run --cycle`, `--move` and `--path`
  do; log categories `logEvents`, `logStatusWarning`, `logStatusError`, `logAll` in the model description, switched by
  `fmi2SetDebugLogging` / `fmi3SetDebugLogging` (which did nothing before).
- FMI: an FMU state holds a snapshot of the simulation (`Sim::snapshot`, `Sim::restore`) and is set at once instead of
  replaying every step since initialisation; a serialized state still replays (format `sim-fmi state 2`).
- Python: `Config(machine_file=...)`, `sweep`, `optimise`, `fit` and `identify`, as the command line has them.
- CI: clippy of sim-py in the job "python", and the CAD mass tests (`tools/cad/test_cadmass.py`) with cadquery-ocp.
- Python: `step`, `bode`, `tuning`, `margins`, `modes`, `sensitivity`, `replay`, `compare`, `report`, `check_dataset`
  and `fmu`, `verdicts(bands=True, worst=True)` and `sizing(motor_id=...)` (with the column `winding_rise_k`), as the
  command line has them; every command of `sim-cli` is now a function.
- FMI: the parameter `time_optimal` (paths timed as `--time-optimal` does) and the input `command.trajectory_file`
  (poses at times, as `--trajectory`); `command.path_file` is read by its extension as `--path` reads it (G-code, KRL,
  RAPID, robot moves as CSV). `tools/check_fmu.py` checks a time-optimal path against `sim-cli run --path --time-optimal`.

- Search: the wide table (cycle time, energy per cycle, thermal and drive current utilisation, following and settling
  error, inertia ratio load/motor, failing checks, what the catalogue left to estimates, one `u_<check>` column per
  check), `--rank-by` (cost, margin, energy, error, thermal, inertia, drive or a weighted mix), the non-dominated front,
  `--drives paired|neighbours|all` (the next drive sizes by rated current), a duty mix (several `--config` with
  `--weights`: worst result per check, heat and energy over the mix) and `--robust N` (the best ones judged again at
  their worst corner). Python `sizing` gives the same columns and options.
- `sim-cli transmission`: a sweep of the gear ratio or pulley radius with the inertia ratio and the margins, the classic
  optimum, and the catalogue gearboxes around the best ratio.
- `sim-cli compare-kinematics TASK.toml --machines ...`: one tool-space pick-and-place task (examples/pick-place-task.toml)
  mapped onto each machine's cycle, unreachable poses refused with the reason, and the best combination per kinematics.

### Changed

- The operating points in the app are drawn per motor over that motor's own drive curves, sampled at 241 speeds; before,
  one drive's five corners stood for every motor.
- `effects.crash`: an obstacle pushes back on a part in it with its contact stiffness and damping, blocking the axes
  in contact, instead of stopping the whole machine dead and switching the drives off on 1 µm of creep; the drives'
  monitoring trips them. The budget's `crash` row is the work of the pushes, integrated with the motion. The contact
  record has the largest force and the impact energy.
- The conveyor's slats are drawn square across the belt however it runs.

- FMI: a serialized FMU state carries the simulation's snapshot as bytes (format `sim-fmi state 3`: the FMU's version,
  then `postcard` 1.1.3 over serde 1.0.229 derives on the snapshot's types in sim-core and sim-components) and is set
  at once, however long the simulation ran; it no longer replays every step. States of format 2 or of another version
  are refused with a message naming it.
- Python: `fit` and `identify` return what they found with the fits that found nothing in `errors`, where they raised
  at the first; `sizing` takes the config's own `parts.motor_supply` where `supply` is left out, as `search` does.

- A gearbox by name also sets its efficiency torque, no-load torque and stiffness curve where the config has the keys;
  `-r` after the name takes the reduced backlash. Siemens' SP100 is read, on 1FT2 motors only.
- A linear motor machine's search tries linear motors in place of rotary ones.

- The gearbox's hysteresis (`gearbox.hysteresis_rad`, `effects.gearbox_lost_motion`) is a Dahl friction state per
  gearbox instead of a friction on the twist's rate: it holds its torque at rest and is a spring at the small amplitudes
  of a frequency response (it locked the flanks there). On in the D2 and D3 configs and the delta machine files, half an
  arcmin [estimate]; the D3's velocity loop crosses over at 305 Hz (259 Hz without it).
- The gearbox's drag (`effects.gearbox_drag`) is booked as the gearbox's loss, not the motor shaft's, and with
  `effects.part_heating` warms the gearbox.
- The velocity loop's torque limit follows the DC link's voltage of the moment (with `effects.dc_link`): a sagging DC
  link limits the torque at speed.
- Catalogue: `siemens/motors_s210_oi.csv` from the S210 operating instructions 09/2022, with the 1FT2: six more 1FT2 of
  the S210 catalogue get a thermal time constant; `catalog_golden.txt` and `catalog_snapshot.txt` regenerated.

- The tool's ranges of a machine file's tool centre point are where the tip can be at every angle of the head (were
  the strokes widened by the tool's length, most of which a head cannot reach).
- The crank-cam machines' speed loops have Tn 0.01 s (the knife Kp 0.25), and tighter settling tolerances (0.3 mrad,
  0.3 mrad, 0.25 mm); the press's cam changes speed by 4-5-6-7 laws, within its jerk limit.

- FMI 2.0 log messages go to the logger as the format string with `%` doubled, not as an argument of `"%s"`, so loggers
  that print the format as it is (fmpy's Python callbacks) show the text.

- Gearbox no-load running torque over speed and temperature (`effects.gearbox_drag`, `gearbox.no_load_torque_nm`,
  `no_load_speed_rpm`; Palmgren's (nu n)^(2/3)) and with it an efficiency map that falls at part load, at speed and
  cold (`gearbox.efficiency_torque_nm`); catalogue values from Neugart, WITTENSTEIN and Harmonic Drive.
- Motor shaft breakaway along a Stribeck curve (`effects.motor_stiction`, `motor.friction_breakaway_nm`,
  `friction_stribeck_rad_s`); with `effects.thermal_feedback` the shaft's seals follow the gearbox's lubricant
  (`thermal_feedback.seal_viscosity_exponent`).
- Gearbox lost motion: a band over which the flanks' stiffness rises and a hysteresis (`effects.gearbox_lost_motion`,
  `gearbox.lost_motion_band_rad`, `hysteresis_rad`); Harmonic Drive's three-segment stiffness for strain wave gears
  (`effects.gearbox_stiffness_curve`, `gearbox.stiffness_t1_nm`, `_t2_nm`, `_k2_nm_rad`, `_k3_nm_rad`).
- `catalog/siemens/gearbox_sp.csv`: Siemens' SP100 precision planetary gearbox (WITTENSTEIN SP+ 100), two stages,
  with its reduced backlash (schema column `backlash_reduced_rad`).
- `search --gearboxes` offers gearboxes on a direct drive too (ratio 1), around each motor's classic optimum ratio,
  beside the motor without one.
- `gearbox-radial-load` is judged per motor against that motor's own `ratings.shaft_max_radial_load_n`; once for the
  machine only where no motor's shaft reports its own radial load.

### Changed

- Delta pickers D3 and D2 (and `machines/planar-delta.toml`): the SP100-05-20 with reduced backlash (typical
  2.25 arcmin, bounds 1.5 to 3) on the 1FT2105-4AF, with the new friction and gearbox effects on; the D2's velocity
  gain 0.24.

- Machine files: a linkage node of three arms is the spatial delta (`machines/delta-d3.toml`, the D3 crate's machine);
  a `scissor` node and `machines/scissor-lift.toml`, a two-stage scissor lift table on a ball screw; a rotary node's
  bearing friction (`friction_coulomb_nm`, `friction_viscous_nm_s_rad`, with `effects.guide_friction`); a rack
  pinion's radial load on the gearbox shaft (`rack.<motor>.radial_load`, checked as `gearbox-radial-load`);
  `effects.belt_wrap` beside a screw, rack, linear motor or rotary (`belt_wraps` gives NaN for a motor without a
  belt); a worm's efficiencies follow its temperature with `effects.thermal_feedback`.

### Changed

- The D2 and D3 crates are the linkage machines of `sim-netlist` read from their tables: one implementation for crate
  and file (the D3's model moved to `sim-netlist/src/spatial.rs`). A linkage's gearbox warmth is named after its
  loss, `gearbox_<motor>`.
- The 3D view draws a machine file's belts round their pulleys and idlers, from tangent to tangent.

- Motor model: `effects.iron_loss` (iron loss from Siemens' stall and rated data, on in the shipped configs),
  `effects.magnet_temperature` (torque constant over the magnets' temperature, off), `effects.braking_resistor_heating`
  (the braking resistor's temperature, on); the drive's thermal image in two nodes, heat sink and chips
  (`ratings.drive_chip_share`, `drive_chip_time_constant_s`); the d current follows its setpoint with the current loop's
  time constant. New checks `motor-s1` (RMS torque at the mean speed against the S1 curve) and `motor-speed` (peak
  speed against `drive.max_speed_rad_s`); new signals per motor `d_current`, `housing_temperature`,
  `drive_overload_image`, `drive_overload_chip`, `iron_loss`, `braking_resistor_temperature`.
- Catalogue: thermal time constants of the 1FK2 from the S210 operating instructions (`motors_s210_oi.csv`, with the
  230 V windings), the 1FK2/1FT2 encoders (`encoders_1fk2_1ft2.csv`), the S120 DC link trip (`dc_link_trip_s120.csv`);
  motor options `parts.motor_brake` and `parts.motor_encoder`; `drive.max_speed_rad_s` and `motor.stall_current_a` from
  the catalogue; a 1FK2's inductance estimated from Siemens' short-circuit braking table.

### Changed

- `effects.field_weakening` is on in the shipped configs: the torque-speed curve is the d-q model's at the voltage
  limit, not the linear fade from rated to no-load speed.
- The line module (or an S210's rectifier) loses `ratings.line_module_efficiency` when drawing too; the key is read
  whenever `effects.dc_link` is on. An S120 Motor Module by name switches `effects.shared_dc_link` on, an S210 off.
- The d current's setpoint and u_d use the winding's warm resistance.

- A compliant base under every machine and machine file (`effects.base_compliance`, `[base]`, off): up to six
  spring-mass directions taking the rate of change of the momentum of everything that moves on it
  (`Machine::frame_momentum`, written for every machine), the tool moving with it (`Machine::base_shift`); signals
  `base.<dof>`, its modes in `modes`. Typical frame stiffnesses as estimates in `[bounds]`.
- The URDF arms' links bend, one Euler-Bernoulli cantilever mode each (`effects.link_bending`, `[link_bending]`, off;
  `sim_components::beam`, `chain::Mechanism::flex_modes`); signals `link.<n>.bend`.
- T-gantry: the Z axis's bending (`effects.z_axis_bending`) and the X beam's sag under the carriage
  (`effects.beam_sag`, `[beam]`), both off.
- D3 and D4: the arm tube's own share of the bending modes and the elbow block's twist (`effects.arm_tube_inertia`,
  with `link_elasticity`; off).

- Arms: generic tool-space kinematics for any URDF chain of 4 to 7 joints (`kinematics.tool_axes`, damped least squares,
  warm-started from the last solution, a seven-joint arm resolved towards its home posture in the Jacobian's null
  space); example configs `config/arm5-tool.toml` and `config/arm7-tool.toml` with `urdf/five-axis.urdf` and
  `urdf/seven-axis.urdf`.
- A palletiser (`palletiser`, `urdf/palletiser.urdf`): four motors, a parallelogram keeping the flange level as
  `arm.joint_coupling` (the URDF's joints as sums of the motors'), shipped in tool space with catalogue motors.
- `arm.payload_inertia_kgm2`: the payload's own inertia; `effects.payload_swing` (`arm.payload_swing_*`): a payload
  swinging on the flange, two joints no motor drives (`chain::Mechanism::passive_joints`), signals `swing.<k>.angle`.
- Each arm joint's own motor, drive, gear and ratings (`[motor.<k>]`, `[drive.<k>]`, `[gearbox.<k>]`,
  `[strain_wave.<k>]`, `[ratings.<k>]`, `[parts.<k>]`); the shipped arms' wrists sized with smaller catalogue motors.
- `ratings.settling_tolerance_rad`, the check `settling-angle`, and the turn's own path, tracking and dwell errors
  (`path_angle_error_peak_rad`, `_rms_rad`, `tracking_angle_error_peak_rad`, `dwell_angle_error_peak_rad` in
  `sim-cli analyze` and the app).

### Changed

- A line of a tool whose axes are x, y, z, rx, ry, rz turns its orientation by slerp (`path`, `rigid::slerp`).
- The arms' orientation in tool space is the turn from the flange's orientation at zero joints (the base frame's on
  the shipped six-axis URDF): a URDF whose flange points down at zero is no longer refused everywhere.
- The six-axis arm's tool-space limits: the orientation range around pointing down, 0.9 m/s and 1.5 rad/s, so the axis
  limits ask no motor beyond its rated speed (it warned "Motor joint 5: 370.5 > 314.2" and more).
- `[strain_wave]` and `[joint]` are per-motor tables too (`catalog::PER_MOTOR_TABLES`); a config of a registered machine may
  give a motor its own tables though the default config has none for it (`sim_components::schema`).

### Fixed

- The arms in joint space leave the Coriolis and centripetal torques out of the feedforward and the time-optimal plan
  no longer; `Machine::feedforward_torque_moving`'s doc no longer calls the default exact where the motor angles are
  linear in the tool pose.
- The tool's error metric added metres and radians (the D4's path error 3.53 mm with its 90° turn, 1.53 mm without);
  the place's errors and `settling` take the axes in m only, the turn's its own in rad.
- `path::plan_time_optimal` refuses a plan of more than ten million points instead of filling the memory where the
  motors allow only a crawl (a line onto the stretched SCARA arm asked some 64 GB).
- `lossless_config` of the joint machines zeroes a joint's own gearbox damping too.

### Fixed

- A yawing gantry's frame momentum read past the tool axes, so the standard suite of the gantry machine files panicked.
- The crank-cam configs lacked keys other changes had added (gearbox drag and lost motion, motor stiction, ...).

- A drive enabled without the DC link simulated drew its winding's first L i^2 / 2 from nowhere; it is booked on the
  supply now.

### Fixed

- `sim-netlist` compiles again: the scissor's free joint is `ShaftFriction::NONE` (the literal missed the fields the
  friction branch added).

- `sim-netlist` scissor node: the free joint's shaft friction (fields added by the friction merge), so main compiles.

- sim-netlist did not compile at 04e5ecd (a `ShaftFriction` in scissor.rs without the fields the friction work added).
- A self-locking worm in a machine file holds its load: driven back the motor has to push to lower it, a lowering load
  with no torque brakes to a stop, and in the rigid model its output sticks at rest within what the worm can take
  (before, it lowered the load with no torque and crept).
- A belt effect switched on in a linkage file was silently ignored; it is refused.

### Fixed

- The D3 fails no check any more: settling 0.676 mm (FAIL against 0.5 mm) with the NRB080's 9 arcmin is 0.298 mm, and
  the gearing life no longer fails. The D2 no longer rests on an estimated 1 arcmin, and its lines planned within the
  axis limits (247 N m) stay within its gearbox's 278 N m.
- The setpoint slack of the deltas and linkages takes the gearbox's lost-motion band.

- Crank and cam mechanisms (`machine-crank-cam`): `slider-crank` (a servo press with J(θ), press force over the stroke, rod,
  guide and crank bearing loads), `rotary-knife` (cross cutter, synchronous zone and format length) and `flying-saw`
  (synchronise, cut in a window, return). An electronic cam (`sim_components::cam`: VDI 2143 laws, CSV cam tables, master
  ramp, slave limits at the master's speed) that the controller runs as the cycle with `cam.run = true`
  (`Machine::cam`); `limit-cam-speed`, `-acceleration`, `-jerk`; a mechanism's process force (`power.process`).

### Fixed

- `Aabb::gap`: a box inside another (or a point, the default collision body) had the width of the intersection, 0 for a
  point, as its depth; now it is how far it has to move to part.
- The D3's rods and upper arms were boxes up to 95 mm and 40 mm wider than they are where they slant.
- Drive loops: the position setpoint is interpolated between profile cycles (`effects.fine_interpolation`, as a SINAMICS
  drive in DSC does); a 4 ms IPO no longer doubles the peak torque (single axis 1.02 N m held, 0.507 N m interpolated,
  0.496 N m at 1 ms). The analysis measures the tool against the plan of the moment, not the setpoint held for the
  cycle. Both loops read one encoder sample per base step; the current loop's back-EMF feedforward and field weakening
  use the measured speed; the motor acceleration setpoint has the d(J^-1)/dt v term of a kinematics that is not linear.

- FMI: setting an FMU state whose simulation cannot be built again (its config file gone) left the instance in step
  mode without a simulation, refusing every later step; now the state is refused and the instance goes on.
- Python: an int beyond 64 bits set on a config became a float silently; now `OverflowError`. `run(time=1e12)` passed
  its checks and never finished; a run beyond 1e8 base steps or 2.5e8 sampled values is now refused with `ValueError`.

- The time-optimal plan holds each motor to its own drive and motor (`[drive.<id>]`, `[motor.<id>]`, `[parts.<id>]`),
  not the shared `[drive]`, and turns it up to its maximum speed along its torque-speed curve instead of stopping at
  the rated speed; above the rated speed it keeps back the same torque for friction as at a standstill.
- `check_limits` judges each motor against its maximum speed and its curve at that speed, and only warns: the
  catalogue search and the optimiser no longer use it as a screen (it ruled out 32 of 84 motors on EXCT-30 at 400 V
  that pass every verdict, 21 on the CoreXY).
- A motor's peak current is computed with its own motor and drive.
- `[bounds]` follow a part named in `[parts]` or on the command line: scaled by the part's value over the config's
  (`verdicts --bands` with a 230 V motor on EXCT-30 aborted on the braking threshold's bounds).
- `optimise` says which check the cycle as configured fails, or why it does not run.
- `search --gearboxes` keeps a motor that no gearbox of the series fits, with the config's own gearbox, and says how
  many; `search --motor-id` shows that motor's tightest check, peak torque and winding rise, and its mass with its own
  gearbox; the cost counts only the motors that take the candidate.
- The tightest check counts a failing belt-slack; a check judged from below at or below zero (a pushed belt section)
  is infinitely far over, not a margin above 100 %.

- Imported trajectories run a C2 cubic spline: the acceleration no longer steps at each pose
  (`profile.trajectory_spline`, `"hermite"` for the old curve).
- Conveyor: parts are picked during the belt's ramp; with input shaping a pass is planned for the shaped setpoint, so
  the gripper no longer closes up to a shaper period early and the tool no longer trails the part by the shaper's mean
  delay; `check_cycle` checks the passes; `optimise` no longer edits the unused `[[cycle.segment]]`.

- The search never paired the twelve SINAMICS S210 (New) converters 6SL5310 that `converters_s210.csv` has: the supplies
  `s210new-230v` and `s210new-400v` take the S210 motors with the 6SL5310 that D 32 lists beside each.

- `profile.cycle_timing = "time_optimal"`: every cycle segment timed rest to rest as fast as the motors, the gearbox,
  pulley, belt and guide ratings and the jerk limits allow (`path::plan_time_optimal`), so `analyze`, `verdicts`,
  `search` and `optimise` judge a cycle at the motors' limits. `"axis_limits"` (as before) in every shipped file.
- `profile.corner_tolerance_m`: a corner between two lines is rounded by a G2 curve within the tolerance (as a CNC's
  G642 or a robot's zone) instead of stopped at. 0 (stop) in every shipped file.
- Arcs on more than three axes (the other axes carried evenly with the distance) and splines on up to six: curves for
  the SCARA, the D4 and the arm in tool space.
- `Machine::rigid_guide_loads` for the linear delta, the linear motor axis and machine files: their guides' ratings
  limit the time-optimal plan.

### Changed

- The time-optimal plan passes a junction as fast as the junction and the speed curves beside it allow, no longer no
  faster than the slowest place of either piece, and joins the runs of a piece on the speed curve where that is
  quicker than on a cruise.
- The time-optimal plan keeps `profile.torque_reserve` of the guides' load rating, and its motors give a lossy
  gearbox's loss on top (`gearbox.efficiency` with `effects.gearbox_efficiency`).

### Fixed

- The time-optimal plan refuses a path through a singularity or one that would crawl longer than 1000 s
  (`error-path-singular`) instead of timing it on rows that are not numbers or handing on a pose per cycle without
  bound.

- A config reload (`Sim::reconfigure`) refused by a key read late (`profile.min_clearance_m`, `thermal.*`, obstacles,
  `effects.crash`, the conveyor's) no longer leaves the new controller and state beside the old machine: everything is
  checked before anything changes (also in `Controller::apply_config`, whose profile-cycle rescale ran before the
  conveyor was checked).
- Trace import: a time column without a unit whose step is a drive cycle in ms is read in ms, with a note
  (`time_unit = "s"` keeps seconds); lines of numbers above the header (metadata such as `Sample time;0,001`) are
  skipped with a note instead of being taken for data; times that do not rise are refused naming the signal and the
  row, also in a trace in the simulator's own columns; the friction fit no longer overflows on them.
- Error bands: a bounded value whose key is written as an integer no longer ends the band run with a Type error; it
  is written in the key's type (`analysis::set_bounded`), and bounds on such a key have to be whole numbers.
- The fit in the motors' coordinates on elastic gears: the six-axis arm as shipped fitted a link's factor −9.4 for
  +0.57; the load is now put where each gear's twist holds it (`Machine::twist`, `Machine::rigid_split_torque`) and the
  regressor's columns and torque are smoothed alike over ±40 ms.

- App: a run store (up to eight runs: analysed cycles and paths with their checks, a trace and its replay, the scopes'
  or the ghost's window, the cycle of any config or machine file with `--set`-style changes), overlaid per quantity
  with a difference trace against a reference and a table of key figures side by side; runs of different machines
  are aligned by motor and quantity.
- App: a light theme, one unit choice (rpm, mm) for the plots, and saving a scope, run, overlay, operating-point, path
  or effect-view plot as SVG or PNG by a right click; a fixed colour scale and a tolerance for the travelled path.

### Changed

- App: long lines are drawn with the lowest and highest sample of each stretch, so a peak one sample wide shows (the
  sizing report's plots too); the machine-derived views, the workspace map, the scopes' statistics and the trace
  overlay are worked out once per change instead of every frame; the history is one ring buffer and Freeze keeps the
  window only; the CSV exports run in the background to a file the dialog asks for.

### Fixed

- App: the travelled path's error colour measured from the plan's newest setpoint, which moves once per 1 ms profile
  cycle, and read up to speed times cycle too high (1.09 mm against a path error of 0.76 mm); it is now the distance
  from the path the plan drew, as the path error. The path and the ghost follow the scrubbed timeline; one colour per
  motor in every plot; trace and sweep files with a byte order mark are read; ticks on small plots; legends no longer
  cover the traces; the user guide's layout and `--set`.

- Browser page: machine files (the shipped `machines/*.toml`, and a TOML file opened or pasted), path runs within the
  axis limits or time-optimal, obstacles and a trail coloured by following error on a set scale in the 3D view, time
  plots of torque, speed and following error per motor with setpoints dashed and min/max decimation, operating points
  over the torque-speed curve, a frequency sweep, a mass and friction fit to a trace, every `sim-cli analyze` column in
  the sizing check, and German texts with a language switch. The module runs in Web Workers.

### Fixed

- Browser module: `frame(seconds)` with an infinite or huge time hung the page; it is refused with an error.
- FMI 2.0: the model description no longer declares the independent variable `time` (the standard then has it
  implicitly). FMIL, the FMI library of OpenModelica and other importers, reported the declared one as an error for
  want of a start value, which the standard forbids there. Tested in OpenModelica 1.27.1: its OMSimulator 2.1.3 runs
  the FMI 2.0 FMUs and agrees with `sim-cli run` to 5.0e-10.

- `sim-opcua`: Basic256Sha256 endpoints with Sign and SignAndEncrypt beside None; a self-signed certificate made in
  `--pki` on the first start; client certificates trusted from `pki/trusted` (refused ones in `pki/rejected`), or all
  with `--trust-all`; `--user NAME` with the password from `SIM_OPCUA_PASSWORD`.
- `sim-opcua`: the clients' read and write intervals (count, mean, standard deviation, largest) as `status.client_*`
  and at shutdown, to read a PLC's cycle jitter off.
- docs/plc.md: node ids with their OPC UA and IEC 61131-3 types (checked by a test), security, and a step-by-step run of
  the new `sim_cycle.st` programs for TwinCAT 3 and CODESYS against `sim-opcua` on the same PC.

- The browser page shows the selected machine in 3D running its cycle (WebGL2, orbit camera, legend with tool position and cycle time), beside the sizing check; the wasm module exports the scene per frame as a flat float array (`frame`, `frame_len`, request 3).
- `heat_color` and `part_color` moved from sim-app to `sim_core::scene`.

### Added

- Drive precontrol as commissioned on an S120/S210: `drive.torque_feedforward_model` (`rigid` or `inertia`, one
  moment of inertia per motor as p1498), friction feedforward from a characteristic (`effects.friction_feedforward`,
  p3820-p3839), balancing of the position setpoint (`drive.precontrol_balance_s`, p1429), a load-side encoder
  (`effects.load_encoder`, direct measuring system), and per motor the signals `torque_feedforward`,
  `torque_feedback` and `speed_from_position`.

- `drive.max_speed_rad_s`: the motor's highest speed, in every config (the no-load speed, [estimate], where no
  catalogue motor is named; EXCT-30 the 1FK2205-4AF's 628.3 rad/s); a motor by name sets the catalogue's. The verdict
  `motor-speed` judges the cycle's peak speed against it.

- Motion laws: sin² (Bestehorn) and the polynomial laws 3-4-5 and 4-5-6-7 of VDI 2143 beside the S-curve
  (`profile.shape`, or `shape` per `[[cycle.segment]]`), braking with a limit of its own (`profile.deceleration_ratio`),
  less acceleration upwards on a vertical axis (`profile.vertical_axis`, `up_acceleration_ratio`), and time scaling
  (`Profile::stretched`).
- Input shapers ZV, ZVD, ZVDD, EI and two-hump EI (`profile.shaper_type`, `shaper_ei_tolerance`), any number of modes
  convolved (`profile.shaper_modes`), each on its own axes (`axes`, `profile.shaper_axes`).
- Program import (`program.rs`): a G-code subset (G0-G3, F, G17-G19, G20/G21, G90/G91), robot moves as CSV (MoveL,
  MoveJ, MoveC), KUKA KRL (PTP, LIN, CIRC) and ABB RAPID (MoveL, MoveJ, MoveC) into path pieces, by extension, for
  `sim-cli --path` and the app's path field; runs at one feed planned with the axes capped at the feed.
- Conveyor examples beside the T-gantry's, D2's, D4's and linear delta's default configs.

- The catalogue has the servo motors and drives of eight more makers, from their public datasheets with page and
  table: Beckhoff AM8000/AM8500 with AX8000 and AX5000, B&R 8LS with ACOPOS P3, Kollmorgen AKM and AKM2G with AKD,
  Lenze MCS and m850 with i950, Mitsubishi HK-KT/HK-ST with MR-J5, Bosch Rexroth MS2N with ctrlX DRIVE, SEW CMP with
  MOVIDRIVE, Yaskawa SGM7J/SGM7A with SGD7S (about 1,100 motor rows, 230 drive rows). A motor is named at the supply
  `<vendor>-<volts>v`; the search pairs it with the maker's drive, and `sim-cli search --vendor NAME|all` and Python
  `sizing(vendor=...)` search across makers, with the columns `vendor` and `supply`. Schema 1 gains the optional
  columns `vendor`, `line_voltage_v`, `line_resistance_20c_ohm`, `line_inductance_h` and the drives' DC link and
  braking columns; the validator checks the new makers' physics (`vendor_motors_are_plausible_and_their_drives_exist`,
  `vendor_drives_are_plausible`).

- Several payload steps per trace (`JointFit::payload_steps`, up to eight), and payload steps on the fit per axis
  (`AxisFit::payload_steps`, `fit-axis-payload-step`, CLI rows `payload_step_s` and `payload_factor_change`).
- `Imported::notes`: how an export was read other than it says, printed by `sim-cli` (`note-import-skipped`,
  `note-import-time-ms`).

- Machine files: a gantry bridge that yaws (`machine.gantry`, `effects.gantry_yaw`): its yaw as a coordinate of its own,
  held by drives at its sides, belts that pull its ends and its joints' spring; the carriage's lever on it. Two drives
  on one axis make a dual-drive gantry (one motor more than axes) whose motors share the bridge by the lever rule;
  signals `gantry.<id>.yaw`, `.sync_error`, `.moment`, check `gantry-sync`, `ConfigMachine::racking_moment`. The H-bot,
  CoreXY and rack gantry files have it (off as shipped): the H-bot racks with the head's pull, the CoreXY's belts cancel
  it. New file `machines/dual-gantry.toml` (two racks, catalogue 1FK2103-4AH motors).
- Machine files: bodies riding on rotary axes (`offset_m`, rotary axes tilted by `incline_deg`), with their full mass
  matrix, gravity and centripetal and Coriolis forces; a tool centre point (`machine.tcp`) whose tip the path moves
  while the rotaries turn and the straight axes make up for them, with the feedforward's speed part. New files
  `machines/portal-c.toml` (a C axis at the tool) and `machines/five-axis.toml` (a fork head, A and C).

- Identification of links and of a payload picked during a trace (`identify::fit_joints`): on the URDF arm and the
  SCARA each link's mass factor and first moment where the trace tells them apart (base parameters: a value is fitted
  only where no value's variance is inflated by more than 100; the others are folded in, with their shares named),
  and a payload picked or dropped during the trace found in the torques and fitted before and after
  (`payload_step_s`). `Machine::links` and `Machine::set_link_change`. `sim-cli fit` and the app's trace panel show
  both.

### Added

- Machine files: a `linkage` node, a planar parallel linkage (two driven arms, forearm pairs, a plate that keeps its
  orientation), with inverse and forward kinematics, Jacobian, working range, condition-number check and the planar
  delta's dynamics; `machines/planar-delta.toml`, the planar delta as a file, gives the crate's signals and verdicts to
  the bit with each of its effects.

### Added

- Delta D3 (and D4): the forearm rods' spin about their own axis as the pair's plane turns, in the mass matrix and
  the velocity term with `effects.forearm_inertia` (`mass.forearm_rod_spin_inertia_kgm2`); the upper arms' bending
  out of the plane they turn in, a lateral spring and damper at each elbow with `effects.link_elasticity`
  (`upper_arm.lateral_stiffness_n_m`, `lateral_damping_n_s_m`), 6 more states; `Machine::modes` with every arm mode
  and its damping (3, 6 or 9); the upper arms as collision bodies (ten boxes each).

### Changed

- Delta D3: the modes are found by Jacobi rotations of the whole eigenproblem (`arm_modes`, in place of the inverse
  iteration `lowest_mode`); `Legs::rods` takes the elbow's move out of the arm's plane; `Legs::rod_middle` is gone
  (`Delta::load_n` builds every point mass from its Jacobian).

### Added

- `sim-cli optimise --worst` (in the app: "worst corner" beside "with error bands"): the optimiser's result judged at the
  worst corner of all bounds at once (`verdict_worst`) instead of the one-at-a-time bands, rows `worst_*`. The
  worst-corner search stops at the first failing batch of runs, starts from the previous step's worst corners, and the
  search's steps are bisected (`OptimiseOptions::worst`, `Robust::worst`). Not the default: 16 min on the default
  T-gantry.
- Lift height profiles: where two or more obstacles are in a traverse's way, the optimiser also tries a path through
  two via points per obstacle at its own height (`analysis::lift_profiles`), and takes it where it is faster.

### Changed

- `LiftChange::via` is a list of via points (`Option<Vec<Vec<f64>>>`); the CLI's `via_m` row puts `; ` between them.

### Added

- Field weakening (`effects.field_weakening`, off in the shipped configs): a d-q model of the permanent-magnet motor in
  the drive's current control, with the voltage and current circles and a negative d current above base speed; the
  torque-speed curve follows from it. New keys `motor.pole_pairs`, `motor.d_inductance_h` (set for a 1FK7 or 1FT7 by name).
- Drive overload (`effects.drive_overload`, off in the shipped configs): the drive's i²t image lowers its current limit
  to the base load current; verdict `drive-overload`. New keys `ratings.drive_base_load_current_a` (set by a drive by
  name), `drive_overload_time_constant_s`, `drive_max_current_time_s`.
- Three thermal nodes for the motor (`effects.motor_thermal_nodes`, off in the shipped configs): winding, stator and
  housing, surroundings; the one node stays the fallback. New keys `motor.winding_resistance_share`,
  `winding_time_constant_s`.
- `sim-cli analyze`: columns `housing_rise_k` and `drive_overload`; the app's motor table has both.

### Added

- `sim-app --set path=value` (repeatable) and a "Set a value: key = value" field in the app's parameter panel: any
  config key by its dotted path, refused as `sim-cli --set` refuses it (unknown key, wrong type, out of range).

### Fixed

- A path planned in the app starts at the live setpoint; on the planar delta it started 0.26 mm off it, one rest sag.

- SCARA and six-axis arm in tool space (`kinematics.tool_space`, off in the shipped configs): the axes are the
  flange's pose (SCARA x, y, z, c in closed form with `kinematics.elbow`; arm x, y, z and a rotation vector, damped
  least squares followed from `kinematics.home_joints`), so moves, paths and cycles are straight lines of the tool;
  refusals `error-arm-out-of-reach`, `error-arm-singularity` (`workspace.max_condition_number`),
  `error-arm-orientation-half-turn`; new configs `config/scara-tool.toml` and `config/arm-tool.toml` with cycles of
  straight lines. `Mechanism::condition`, `Mechanism::tool_is_joints` and `JointSpec::unit` in `chain.rs`; in tool
  space the joint machine's feedforward takes the speed terms.
- Fixed: a time-optimal path through a pose the machine cannot go to (an arm's singularity) slowed to a standstill and
  asked for unbounded memory; it is refused with `error-path-range` first.

- Picking from a moving conveyor: a `[conveyor]` table makes the cycle pick parts from a belt (intercept with the belt's
  speed, tracking during the grip, lift-off, place fixed or onto a second belt), for every Cartesian machine; picks a
  minute, the verdicts `pick-tracking` and `parts-missed`, the belt and its parts in the 3D view.
- `crates/machine-delta-d3/conveyor.toml`: the D3 picking from a belt.

### Changed

- The time-optimal plan follows the highest speed a piece allows within it, up and down (a smoothed speed curve per
  piece, runs from both ends that rise along the acceleration ceilings at the speed they reach and follow the curve),
  instead of one cruise speed per piece and 16 + 16 trial top speeds; the user guide's spline example 1.380 -> 1.349 s.
- The time-optimal plan keeps the drive's maximum current (`effects.drive_current_limit`), `profile.torque_reserve` of
  the gearbox's and the pulley's torque rating at the output, and the guides' load rating (T-gantry, single axis) at
  every planned pose. The delta's and the arm's plans are slower where their gearboxes' M2max binds (a line across the
  delta's range 0.411 -> 0.434 s). `path::plan_time_optimal` and `deviation_time_optimal` take a `path::PlanLimits`.

### Added

- `Machine::rigid_guide_loads`, and the refusal `error-path-guide` (EN/DE) for a path whose guide load at rest is
  beyond its rating.

### Added

- Machine files: `effects.belt_wrap` from the places of pulleys and idlers (`at_m`, new `clockwise` field) along the
  sections' routes; `effects.tool_flex` with a `lean` node (a body leaning on its carriage, as the T-gantry's Z axis);
  `worm` nodes (ratio, forward and back efficiency, self-locking at a back efficiency of 0 or less). The T-gantry file
  has both effects' geometry and is its crate to 1e-9 with either on.
- `sim-cli search --motor-id ID`: the catalogue search for one motor of a machine file, the others kept
  (`catalog::search_motor`, `catalog::with_motor_part`).

### Added

- `sim-opcua`: `--config FILE`, `--set PATH=VALUE` and `--trajectory FILE`, read as `sim-cli` reads them
  (`sim_opcua::configured`, `Link::run_trajectory`).
- `sim-opcua`: Aes128_Sha256_RsaOaep and Aes256_Sha256_RsaPss endpoints (Sign, SignAndEncrypt) beside Basic256Sha256;
  X.509 user tokens with `--user-cert FILE`; a warning from 30 days before the server's certificate expires and
  `--renew-certificate` (`certificate_days_left`, `renew_certificate`).

### Fixed

- `sim-opcua` PLCopen: a block started again while busy whose new inputs are refused showed Busy beside Error and then
  Done beside Error. It now shows Error alone and the axis brakes to a stop with the motion's deceleration.
- `sim-opcua` PLCopen: `Power.Error` and `Power.ErrorID` were hidden while `Power.Enable` was false, although the axis
  stays in ErrorStop until MC_Reset; they now show the axis error as State does.
- `sim-opcua`: writes of SByte, Byte, UInt16, UInt32 and UInt64 (IEC SINT, USINT, UINT, UDINT, ULINT) to numeric
  inputs were refused with BadTypeMismatch; 64-bit integers beyond 2^53 are refused now.

### Changed

- `deny.toml`: the reason for ignoring RUSTSEC-2023-0071 (rsa, Marvin) was false since the secured endpoints came; it
  now says the advisory applies, with the residual risk in docs/plc.md and SECURITY.md.
- PLC Structured Text examples: TwinCAT names checked against Beckhoff Infosys and Beckhoff's samples (attribute id,
  identifier type, session timeout, security mode and policy, user identity token, TF6100's PKI folder); CODESYS
  names aligned with the PLCopen specification v1.02.

### Added

- A Quattro-type four-arm delta, `delta-h4`: four arms at 90 degrees, a plate in two parts that slide against each
  other and turn the tool through a pinion between two racks and a gear stage (x, y, z, c; four motors). The tool's
  turn on the amplifier's spring and its backlash are effects of their own (`effects.amplifier_compliance`,
  `effects.amplifier_backlash`). Sized near the Omron Quattro s650H class with Siemens 1FK2105-6AF and NRB120-05-20;
  its cycle fails `settling` (the turn amplifies the arms' twist and backlash 30 times), a finding.
- Machine `parallel-scara` (crate `machine-parallel-scara`): a five-bar in the horizontal plane (the D2's, laid flat,
  as Mitsubishi's RP series) with an optional Z stroke on a ball screw and an optional tool turn at the plate, each with
  its own motor, gearbox, drive and ratings tables; the arms' motors carry no weight, the Z motor holds the carriage.
- Linear delta: inclined columns (`geometry.column_incline_deg`, positive with the tops towards the axis), a tripod as
  Festo's EXPT; kinematics, dynamics (the carriage's weight m g cos alpha on the belt, the rest on the guide), scene.
  Upright it is the vertical machine to the bit.
- Linear delta: guide, pulley-bearing and belt-tooth ratings of the EGC-80 from Festo's datasheet (guide 3050 N for
  5000 km, C 14157 N; estimates with bounds for the bearing and the teeth); per-carriage `guide-load` and `guide-life`
  verdicts.
- Linear delta: the guides (and gearboxes, where configured) warm with their loss (effects.part_heating, `[thermal]`), and
  with thermal_feedback each guide's friction and gearbox's efficiency follow its temperature.

### Changed

- D4: the tool turn's motor has its own tables, `[motor.4]`, `[gearbox.4]`, `[drive.4]`, `[ratings.4]` (a 1FK2104-4AF on
  an NRB060-04-8 and its own S210); `[tool_gearbox]` is now `[gearbox.4]` and `ratings.tool_gearbox_max_torque_nm` (check
  `tool-gearbox-peak`) is `ratings.4.gearbox_max_torque_nm`, judged by the common gearbox checks. Tables of an arm's own
  motor or gearbox are refused (the arms share the D3's).

### Fixed

- D4: the common gearbox checks of motor 4 judged the arms' gearbox and ratio, and its drive had the arms' motor; and
  `sim-cli search delta-d4 --motor-id 4` changed the tool's drive but not its joint.
- Linear delta: the guide load was the rods' pull at rest; it now follows the motion (the rods' pull from the plate's
  acceleration), so the verdicts judge the cycle's highest load (116 N on the default cycle, 3.4 N at rest).
- Linear delta: `ratings.pulley_max_torque_nm` is Festo's 5 N m for the EGC-80, not an estimate of 10.

## [1.0.0-rc.1] - 2026-11-14

Stages A to D of the plan's end goals, the effect views, the electrical drive and the FMI export.
Then four more delta pickers (D2, D4, linear), machine files with screws, racks and mechanisms, the warm start
and the drive's current limit, life estimates with a_ISO, a point-by-point time-optimal plan, transition curves on
three axes, a robust optimiser, modes, identification of non-linear machines and new app views.

### Added

- Four-axis delta picker D4 (`delta-d4`, crate `machine-delta-d4`): the D3 with a turning tool, driven by a fourth
  motor through a telescopic shaft with two cardan joints (the pair in phase cancels: the tool turns with the motor),
  tool pose (x, y, z, c); switches `effects.shaft_mass`, `shaft_torsion`, `telescope_friction` (on); the check
  `tool-gearbox-peak`; its default cycle (the Adept cycle with a 90 degree turn) passes every verdict. The D3 gained
  `PlatformDrag` (`Delta::set_platform_drag`), a force on its platform along a line, for the telescope's friction.
- Machine files: ball screws, racks, linear motors and rotary tables beside belts (nodes `screw`, `rack`,
  `linear_motor`, `rotary`; value tables laid out as the joint kit's `[screw]`, `[rack]`, `[linear_motor]`,
  `[strain_wave]`; a rotary axis in rad with `stroke_rad`), built with the joint kit's `RotaryJoint` and
  `transmission::Converter`, with the kit's signals and checks (`screw-speed`, `screw-dn`, `screw-buckling`,
  `screw-static`, `screw-life`, `rack-feed-force`, `strain-wave-life`). New files `machines/screw-portal.toml` (Z on a
  ball screw with a brake) and `machines/rack-gantry.toml` (3 m X on rack and pinion, Y on a belt). The JSON schema no
  longer requires `pulley`, `section`, `body` and `gearbox`. Verdicts no longer judge belt-tooth load for a motor that
  turns no pulley (it reports neither a pulley radial load nor a belt wrap).
- Delta picker D3: forearms as rigid rods with their inertia (`effects.forearm_inertia`, on; off is the lumped model),
  bending upper arms (`effects.link_elasticity`, `[upper_arm]`, off), the lowest mode with the motors held through
  `resonance_hz` and `mode_shape` (so `shaper_follows_pose` follows it), and the forearm rods as collision bodies.
- Thermal warm start (`effects.thermal_warm_start`, on in the shipped configs): the cycle analysis measures its pass
  with the windings and, with `effects.thermal_feedback`, the gearboxes and guides at the rises they settle at,
  iterated from cold to within 0.1 K (secant step, at most 4 warm passes); verdict row `thermal-warm-start`, and
  `analyze`/`verdicts` say on the error stream which start was used. Shipped verdicts move in the fourth digit (windings
  at 1 to 7 K); with the feedback on, the EXCT-30's X guide settles at 15.9 K instead of 23.7 K.
- The drive's current limit simulated (`effects.drive_current_limit`, on in the shipped configs): the torque setpoint is
  held to the torque of `ratings.drive_max_current_a` where that is below the motor's limit, with anti-windup; a cycle
  that asks more lags behind, and `drive-peak-current` judges the current asked for. Nothing changes on the shipped
  configs, whose drives give more than their motors take.
- Transition curves on three axes (the delta): with `profile.path_tolerance_m` the curves between lines and arcs are
  laid in the plane of the arc they meet, a line between arcs in two planes is shared out, and deviation, plan and
  reports hold in space; spline junctions on three axes are eased as on two. Two arcs meeting in different planes
  keep their junction.
- Transition curves: one length per arc (from its own junctions' speed and its own tolerance limit) instead of one
  for the whole path; curves at an arc fixed at one end with an arc at its other end, and at one that turns more
  than half a circle (moved by at most half the tolerance).
- Planar delta picker D2 (`delta-d2`, crate `machine-delta-d2`): two rotary arms in the x-z plane with forearm pairs
  to a plate that keeps its orientation, sized like the Codian D2-800-S020 (800 x 477 mm, 5 kg) with Siemens
  1FK2105-4AF behind ratio 20; kinematics, Jacobian and condition number, the D3's dynamics, scene, collision bodies,
  a default Adept cycle that passes its verdicts. The gearbox backlash is an estimate (1 arcmin): with the catalogue's
  9 arcmin the cycle fails settling.
- `CITATION.cff`; `deny.toml` with a cargo-deny job in CI (licences, advisories, duplicate versions, sources).
- GitHub Pages workflow (`pages.yml`) that publishes the browser sizing page: https://sparkz400.github.io/KinematicsSimulation/.
- README: an animated GIF of the T-gantry's cycle and a screenshot of the delta picker; intro, machine list, limits
  and crate table brought up to date (nine machines, machine files, FMI 3.0, Python, WebAssembly), also in German.
- Fit of a delta, SCARA or arm from a drive trace, in the motors' coordinates: the payload's mass (a factor) and per
  motor added inertia, viscous and Coulomb friction and constant torque, by least squares on the machine's own rigid
  model (`identify::fit_joints`, `Machine::rigid_motor_torque`), with the pairs the trace cannot tell apart; `sim-cli
  fit --trace` and the app's trace panel. Trace replay takes the delta.
- The belts' stiffness from an ordinary move's trace, without a sweep: `sim-cli fit --trace FILE --stiffness
  [--stiffness-key KEY]` and a checkbox in the app's trace panel (`identify::fit_move_stiffness`), refused with a
  reason where the moves do not ring the belt enough.
- Linear delta (`delta-linear`, crate `machine-delta-linear`): three vertical toothed-belt axes with parallelogram rods
  to a level plate, sized like the Festo EXPT-95 with Siemens 1FK2205-2AF motors on S210 converters. Inverse, forward
  kinematics, Jacobian, working range with the rods' tilt and the carriages' stroke, condition number; elastic belt
  axes (sections as springs, couplings, LuGre guides loaded by the rods' pull, stops, brakes) and a rigid model; its
  default Adept cycle passes every verdict, also over the estimates' bounds.
- Machine files: a machine defined in a TOML or JSON file as a netlist of components (motor, gearbox, pulley,
  belt sections, bodies, guides) with the tables of a machine config, loaded at run time by `sim-cli --machine-file`,
  the app (Open, or `sim-app --machine-file`) and `sim-opcua --machine-file`; versioned, checked with file, line and
  key in every error, with a generated JSON Schema (`schema/machine-file.schema.json`). The single axis and the
  T-gantry as machine files reproduce their crates (`machines/`, `docs/machine-files.md`).
- Machine files: a motor's own `[motor.<id>]`, `[gearbox.<id>]`, `[drive.<id>]`, `[ratings.<id>]` and `[parts.<id>]`
  over the shared tables, for its drive train, its drive and its verdicts (`catalog::motor_config`).
- Machine files: the effects frame compliance, idlers, cable chain, process force, thermal feedback, belt tooth jump and
  span vibration, with the node kinds `idler`, `frame` and `span` and an axis's `cable_chain`; tool flex stays refused.
- Machine files report the belt's lowest mode per pose (`resonance_hz`, `mode_shape`), so `shaper_follows_pose` works
  and the app shows it; the 3D view draws their belt (`route`, `at_m`).
- `sim-cli fmu --machine-file`: the FMU carries the file (`resources/machine.toml`) and builds its machine from it, FMI
  2.0 and 3.0; `tools/check_fmu.py` takes a machine file, and CI checks the H-bot's FMU.
- `machines/corexy.toml` (CoreXY) and `machines/xyz-portal.toml` (three-axis portal with a smaller Z motor).
- Licence: dual MIT OR Apache-2.0 (`LICENSE-MIT`, `LICENSE-APACHE`), and `THIRD-PARTY-LICENSES.md` generated from
  `cargo metadata` by `tools/third_party_licenses.py`.
- `CONTRIBUTING.md`, `ROADMAP.md`, this changelog.
- CI on Windows and Linux (`.github/workflows/ci.yml`): build, tests, clippy.
- App: a workspace map of the delta in the Path tab (a horizontal slice at a chosen height, coloured by the
  Jacobian's condition number; `Machine::condition`), the S1 line beside the peak torque-speed curve, the operating
  points of a path, the energy budget as a flow diagram, and the obstacles as filled translucent boxes.
- Unsigned release packages: `tools/package.ps1` (zip) and `tools/package.sh` (tar.gz) write `dist/`.
- The FMUs of both machines and of the EXCT-30 config checked with an independent tool (fmpy).
- Mechanisms and transmissions (`docs/mechanisms.md`, German `docs/de/mechanismen.md`): ball screw, rack and pinion,
  linear motor, worm and strain wave gear as components (`sim_components::transmission`), a URDF reader with
  recursive Newton-Euler dynamics (`rigid`), a machine of joints (`chain::JointMachine`), and six machines in
  `machine-joint-kit`: `screw-axis`, `rack-axis`, `linear-motor-axis`, `rotary-table`, `urdf-arm`, `scara`, with
  their own rating checks (`screw-speed`, `screw-dn`, `screw-buckling`, `screw-static`, `screw-life`,
  `rack-feed-force`, `strain-wave-life`).
- `Machine::modes`: every mode a machine knows at a pose, with its damping (T-gantry both two-mass modes, the single
  axis its carriage on the belt); `sim-cli modes` and a plot in the app's tuning panel show them over an axis's stroke.
- With `effects.shaper_follows_pose` the second input shaper follows the machine's second mode; the optimiser's second
  shaper uses it.
- `effects.belt_wrap` (off): the teeth in mesh from the belt's wrap at the pose, for the tooth-jump law and the tooth
  load.
- Life estimates: the life modification factor a_ISO of ISO 281:2007 on the pulley shaft bearings (keys
  `ratings.bearing_lubricant_viscosity_mm2_s`, `bearing_contamination_factor`, `pulley_bearing_fatigue_limit_n`,
  `pulley_bearing_mean_diameter_mm`); the gearing's fatigue above the gearbox's rated torque by Palmgren–Miner on
  Siemens' M2N and M2max figures (`gearbox-gearing-life`, key `ratings.gearbox_gearing_wohler_exponent`); the motor's
  own bearings where a pulley sits on its shaft (`motor-bearing-life`, key `ratings.motor_bearing_load_rating_n`, C
  from Siemens' allowable radial force, `catalog/siemens/motor_bearings_1fk2.csv`). `sim-cli analyze` has the columns
  `gearbox_gearing_life_h` and `motor_bearing_life_h`.
- Cycle optimiser: lifts placed over the config's obstacles (each traverse no lower than keeps the clearance with the
  machine's collision bodies, a via point over the obstacle tried too); `sim-cli optimise --pareto FILE` writes the
  front of cycle time, energy per cycle from the supply and peak motor utilisation, which the app plots below the
  optimiser's table.
- **Physics (stage A):** gearbox contact that cannot pull; the leaning Z axis (tool flex); drive computation delay,
  fieldbus delay and jitter, sensor noise; winding heating, torque saturation, a DC link with braking chopper and
  trip, shared or per drive; belt tooth stiffness, material damping, slack time, idler inertia and friction;
  cable chain, process force, hard stops, Disable / Enable and motor holding brakes on every machine.
- **Sizing (stage B):** verdicts against `[ratings]` (`sim-cli verdicts`), including gearbox input speed, radial
  shaft load, guide load and life, bearing lives and the belt's tooth load; `[bounds]` with one-at-a-time and
  sampled error bands and a worst-corner search; sensitivity ranking.
- **Vendor catalogue (stage B):** Siemens S210 and S120 motors, converters, Motor and Line Modules, braking
  resistors, NRB/NRK/NLC planetary gearboxes; Festo EXCT and Bahr belt axes; parts named in a config's `[parts]`;
  `sim-cli search` for motors and gearboxes; the Festo EXCT-30 config (`crates/machine-t-gantry/exct-30.toml`).
- **Paths (stage C):** lines, arcs and splines with look-ahead and jerk limits, transition curves within
  `profile.path_tolerance_m`, a time-optimal plan within the motors' torque-speed curves, path error, ZVD input
  shaping (fixed, following the pose, a second resonance), and a cycle optimiser.
- **Traces (stage D):** trace import and replay, a two-stage fit (masses and friction; belt stiffness from a sweep).
- **Effect views:** torque breakdown, loss budget, friction view, temperatures, belt sections, one effect on
  against off (`sim-cli compare`).
- **Electrical drive:** R-L winding with PI current control, back-EMF and the DC link voltage as the limit.
- **Tuning:** step, closed-loop frequency response and loop margins (`step`, `bode`, `tuning`, `margins`).
- **FMI export:** `sim-fmi`, an FMI 2.0 Co-Simulation FMU per machine and config (`sim-cli fmu`).
- **App:** everything the command line does, config files opened and saved, CAD meshes in the 3D view.
- **OPC UA:** paths, Disable and Enable.

### Changed

- The time-optimal plan (`--time-optimal`) reads the motors' limits point by point, every 2 mm along a piece (and
  every 0.02 rad on a curve), instead of one speed and one acceleration limit per piece from nine poses: each ramp
  accelerates by what the torque, the belt's tension and the axes' jerk allow where it is, gravity counts each way
  as it pushes, the centripetal and Coriolis torque of the speed counts, and a piece may cruise faster than its
  slowest place where its ramps pass that place more slowly. Arcs no longer share the limits 3 : 4 : 5. The user
  guide's line, arc, line takes 1.395 s instead of 1.429 s, its spline example 1.380 s instead of 1.674 s, a line
  across the delta's range 0.411 s instead of 0.429 s; the default cycles of the T-gantry, the delta and the arms
  are limited by jerk and speed and plan as before. Planning takes 1 to 21 ms instead of 0.2 to 1 ms.
- The pulley shaft bearings' life now includes a_ISO: the shipped configs' lives grow (EXCT-30 31800 h to 325800 h,
  which now passes in both band modes; it still fails at the worst corner). The delta's first arm fails the new
  gearing check (about 9000 h against 20000 h).
- `sim-cli optimise` judges its result in the error bands of `[bounds]` too and steps back along the search to the
  fastest setting that passes there (checks the configured cycle fails there already are listed, not judged);
  `--nominal` gives the old result. EXCT-30: 1.590 s instead of 1.492 s. The app does so with "error bands" ticked.

### Fixed

- Nine rounds of review by experiment; each fix has a test that was seen failing without it (PROGRESS.md,
  "Review fixes" to "Ninth review fixes").
- Two rounds of fixes after merging fifteen branches: every test of the merged code passes, and the suite runs in
  about 8 minutes again (PROGRESS.md, the sections of 14 November).

## [0.1.0] - 2026-11-11

Phases 0 to 6 of the project plan.

### Added

- **Phase 0:** Rust workspace with the layers as separate crates.
- **Phase 1:** core with fixed-step RK4 integrator, machine interface, config loading, German and English
  translations; rigid single axis and T-gantry; the standard machine test suite (round trip, static hold, energy,
  step-size convergence, determinism); dependency-direction check.
- **Phase 2:** belt sections, LuGre friction, shaft friction, ripple, gearbox with backlash and stiffness, frame
  mode, each with its own switch; a SciPy reference for the elastic T-gantry.
- **Phase 3:** cascaded drive loops, feedforward, jerk-limited profiles, the pick-and-place cycle with payload
  switching, external setpoint interpolation.
- **Phase 4:** desktop app (Bevy, egui) with 3D view, scopes, parameter and effect panels, two languages.
- **Phase 5:** cycle analysis for motor sizing (peak and RMS torque, utilisation of the torque-speed curve) and
  frequency sweeps, as CSV from `sim-cli`.
- **Phase 6:** PLC link as an OPC UA server (`sim-opcua`).
- After phase 6: winding model, corner blending, tuning help, a reworked 3D view and scopes.

[Unreleased]: https://github.com/Sparkz400/KinematicsSimulation/compare/v1.2.1...HEAD
[1.2.1]: https://github.com/Sparkz400/KinematicsSimulation/compare/v1.2.0...v1.2.1
[1.2.0]: https://github.com/Sparkz400/KinematicsSimulation/compare/v1.1.0...v1.2.0
[1.1.0]: https://github.com/Sparkz400/KinematicsSimulation/compare/v1.0.0...v1.1.0
[1.0.0]: https://github.com/Sparkz400/KinematicsSimulation/releases/tag/v1.0.0
